// Derived from RTKLIB-EX (commit 62d4677), Copyright (c) 2007-2020, T. Takasu. BSD 2-Clause license, see LICENSE.

//! The Kalman filter measurement update of the RTK engine. C: `filter` and `filter_`,
//! `src/rtkcmn.c:1459-1503`.
//!
//! The update is `K = P H (H' P H + R)^-1`, `x' = x + K v`, `P' = (I - K H') P`. It is not
//! the Joseph form. C compresses the states to those with a value that is not 0.0 and a
//! variance above 0.0 (`src/rtkcmn.c:1486`); here these are [`States::filter_keys`], in
//! the same order.
//!
//! Every sum has the loop order of the C functions `matmul`, `matmulp` and `matmulm`
//! (`src/rtkcmn.c:1203-1334`): the sum starts at 0.0, the inner index runs up, and the
//! result is then stored, added to or subtracted from the target (`coord::sum_products`).
//! A term whose factor is exactly 0.0 is skipped: for a finite other factor it is 0.0 and
//! does not change a sum that starts at 0.0. Difference from C: when the other factor is
//! infinite or NaN, C gets NaN (`0*inf`, `0*NaN`) and the port does not; this needs a `P`,
//! `H` or `v` that is not finite, or a product that overflows to infinity.
//!
//! Known difference K11: the inverse of `H' P H + R` is the LU decomposition of `nalgebra`
//! (`geometry::invert_finite`), not `matinv`; the last bits can differ.

use super::state::{StateKey, States};
use crate::coord::sum_products;
use crate::error::Error;
use crate::geometry::invert_finite;
use alloc::vec::Vec;

/// One row of the measurement: the innovation and the coefficients of the states.
/// C: one element of `v` and one column of `H` (`H[i+j*n]`, the coefficient of the state
/// `i` in the measurement `j`).
// Used first by RR-66 (the residuals) and RR-68 (the engine).
#[allow(dead_code)]
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Measurement {
    /// The innovation (measured minus modelled, m). C: `v[j]`.
    pub(crate) v: f64,
    /// The coefficients of the states. A key that is not in `States::filter_keys` is not
    /// used (C compresses `H` the same way, `src/rtkcmn.c:1492`). A key that is given
    /// twice counts once, with the last value, as a C array element does.
    pub(crate) h: Vec<(StateKey, f64)>,
}

/// A matrix of `rows` rows with the elements one column after the other, as the C arrays
/// (`mat`, `src/rtkcmn.c`): the element `(i, j)` is at `i + j * rows`.
struct Matrix {
    rows: usize,
    data: Vec<f64>,
}

impl Matrix {
    /// A matrix with the element `(i, j)` from `element`, written column by column.
    fn from_fn(rows: usize, cols: usize, element: impl Fn(usize, usize) -> f64) -> Matrix {
        // `with_capacity` and `push` give the capacity `rows * cols`, no more
        let mut data = Vec::with_capacity(rows * cols);
        for j in 0..cols {
            for i in 0..rows {
                data.push(element(i, j));
            }
        }
        Matrix { rows, data }
    }

    fn get(&self, i: usize, j: usize) -> f64 {
        self.data[i + j * self.rows]
    }
}

/// The inner loop of `matmul`, `matmulp` and `matmulm`: the sum of `a(x)*b(x)` for `x` up
/// from 0 (owner: `coord::sum_products`). A term with a factor that is exactly 0.0 is left
/// out.
fn dot(len: usize, a: impl Fn(usize) -> f64, b: impl Fn(usize) -> f64) -> f64 {
    sum_products((0..len).filter_map(|t| {
        let (p, q) = (a(t), b(t));
        (p != 0.0 && q != 0.0).then_some(p * q)
    }))
}

/// The measurement update of the states. C: `filter`, `src/rtkcmn.c:1479-1502`.
///
/// `rows` are the `m` measurements. `r` is the `m x m` covariance of the measurements with
/// the elements one column after the other (the element `(i, j)` is `r[i + j * m]`, as C
/// `R`). Only the states in [`States::filter_keys`] change, and the covariances among them.
///
/// Gives [`Error::SingularMatrix`], and changes nothing, when `H' P H + R` cannot be
/// inverted, or when its inverse has a value that is not finite (known difference K11, as
/// the single point position words it: C does not test the values, see
/// `geometry::invert_finite`). C `relpos` takes the same way: it keeps neither `x` nor `P`
/// of a failed update (`src/rtkpos.c:2106-2110`). Gives [`Error::SingularMatrix`] also when
/// `r` does not have `m * m` values. With no measurement it does nothing.
///
/// Memory: the matrices that are alive at the same time are counted in the module doc of
/// `rtk`; a buffer is dropped when its last reader is done, which changes no float
/// operation.
// Used first by RR-68 (the engine).
#[allow(dead_code)]
pub(crate) fn update(states: &mut States, rows: &[Measurement], r: &[f64]) -> Result<(), Error> {
    let m = rows.len();
    if r.len() != m * m {
        return Err(Error::SingularMatrix);
    }
    if m == 0 {
        return Ok(());
    }
    let keys = states.filter_keys();
    let n = keys.len();
    let x = Matrix::from_fn(n, 1, |i, _| states.value(keys[i]));
    let p = Matrix::from_fn(n, n, |i, j| states.covariance(keys[i], keys[j]));
    // C `H_[i+j*k]=H[ix[i]+j*n]`: the coefficients of the used states
    let h = Matrix::from_fn(n, m, |i, j| {
        rows[j]
            .h
            .iter()
            .rev()
            .find(|(key, _)| *key == keys[i])
            .map_or(0.0, |(_, coefficient)| *coefficient)
    });
    // F=P*H, `matmul("NN",n,m,n,P,H,F)`, line 1468
    let f = Matrix::from_fn(n, m, |i, j| dot(n, |t| p.get(i, t), |t| h.get(t, j)));
    // Q=R, then Q+=H'*F, `matmulp("TN",m,m,n,H,F,Q)`, lines 1466 and 1469. Q is made row
    // after row: the layout that `invert_finite` takes, with the element (i, j) at i*m+j.
    // The builder puts the call `(j, i)` at `j + i * m` and calls it with `i` outer.
    let q = Matrix::from_fn(m, m, |j, i| {
        r[i + j * m] + dot(n, |t| h.get(t, i), |t| f.get(t, j))
    });
    // `matinv(Q,m)`, line 1470; the inverse has the layout of its input
    let inverse = invert_finite(m, &q.data).ok_or(Error::SingularMatrix)?;
    drop(q);
    // K=F*Q, `matmul("NN",n,m,m,F,Q,K)`, line 1471
    let k = Matrix::from_fn(n, m, |i, j| dot(m, |t| f.get(i, t), |t| inverse[t * m + j]));
    drop(f);
    drop(inverse);
    // xp=x+K*v, `matmulp("NN",n,1,m,K,v,xp)`, lines 1467 and 1472
    let x_new = Matrix::from_fn(n, 1, |i, _| {
        x.get(i, 0) + dot(m, |t| k.get(i, t), |t| rows[t].v)
    });
    drop(x);
    // I=I-K*H', `matmulm("NT",n,n,m,K,H,I)`, line 1473
    let identity_minus = Matrix::from_fn(n, n, |i, j| {
        let one = if i == j { 1.0 } else { 0.0 };
        one - dot(m, |t| k.get(i, t), |t| h.get(j, t))
    });
    drop(h);
    drop(k);
    // Pp=I*P, `matmul("NN",n,n,n,I,P,Pp)`, line 1474
    let p_new = Matrix::from_fn(n, n, |i, j| {
        dot(n, |t| identity_minus.get(i, t), |t| p.get(t, j))
    });
    drop(identity_minus);
    drop(p);
    // copy back, lines 1497-1500
    for (key, value) in keys.iter().zip(&x_new.data) {
        states.set_value(*key, *value);
    }
    drop(x_new);
    for (j, b) in keys.iter().enumerate() {
        for (i, a) in keys.iter().enumerate() {
            states.set_covariance(*a, *b, p_new.get(i, j));
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sat::{Satellite, System};

    fn key(i: usize) -> StateKey {
        StateKey::Position(i)
    }

    fn row(v: f64, h: &[(StateKey, f64)]) -> Measurement {
        Measurement { v, h: h.to_vec() }
    }

    /// Rule 5, one state and one measurement. P=4, R=4, H=1, v=2, x=1.
    /// `Q = R + H'PH = 8`, `K = P*H/Q = 0.5`, `x' = 1 + 0.5*2 = 2`,
    /// `P' = (1 - 0.5*1)*4 = 2` (C `filter_`, 1466-1474). All values are exact in binary.
    #[test]
    fn one_state_and_one_measurement() {
        let mut s = States::new();
        s.init(key(0), 1.0, 4.0);
        update(&mut s, &[row(2.0, &[(key(0), 1.0)])], &[4.0]).unwrap();
        assert_eq!(s.value(key(0)), 2.0);
        assert_eq!(s.variance(key(0)), 2.0);
    }

    /// Rule 5, two states and a measurement on the second only. x=(1,2), P=[[4,2],[2,4]],
    /// H=(0,1), R=4, v=2. `F=P*H=(2,4)`, `Q=4+4=8`, `K=F/8=(0.25,0.5)`,
    /// `x'=(1+0.5, 2+1)=(1.5,3)`, `I-K*H'=[[1,-0.25],[0,0.5]]`,
    /// `P'=[[4-0.5, 2-1],[1,2]]=[[3.5,1],[1,2]]`: the first state changes only through the
    /// covariance.
    #[test]
    fn two_states_and_a_measurement_on_the_second() {
        let mut s = States::new();
        s.init(key(0), 1.0, 4.0);
        s.init(key(1), 2.0, 4.0);
        s.set_covariance(key(0), key(1), 2.0);
        s.set_covariance(key(1), key(0), 2.0);
        update(&mut s, &[row(2.0, &[(key(1), 1.0)])], &[4.0]).unwrap();
        assert_eq!(s.value(key(0)), 1.5);
        assert_eq!(s.value(key(1)), 3.0);
        assert_eq!(s.variance(key(0)), 3.5);
        assert_eq!(s.covariance(key(0), key(1)), 1.0);
        assert_eq!(s.covariance(key(1), key(0)), 1.0);
        assert_eq!(s.variance(key(1)), 2.0);
        // without the covariance the first state does not change
        let mut t = States::new();
        t.init(key(0), 1.0, 4.0);
        t.init(key(1), 2.0, 4.0);
        update(&mut t, &[row(2.0, &[(key(1), 1.0)])], &[4.0]).unwrap();
        assert_eq!(t.value(key(0)), 1.0);
        assert_eq!(t.variance(key(0)), 4.0);
        assert_eq!(t.value(key(1)), 3.0);
        assert_eq!(t.variance(key(1)), 2.0);
    }

    /// Rule 5 and C 1486: a state with the value 0.0 keeps its value and variance, and a
    /// coefficient on it is not used; a state with the variance 0.0 is also left out. The
    /// held state is updated as in the one-state case.
    #[test]
    fn a_state_with_the_value_zero_is_not_updated() {
        let mut s = States::new();
        let bias = StateKey::Bias(0, Satellite::new(System::Gps, 1).unwrap());
        s.init(key(0), 1.0, 4.0);
        s.init(key(1), 0.0, 9.0);
        s.init(bias, 3.0, 0.0);
        update(
            &mut s,
            &[row(2.0, &[(key(0), 1.0), (key(1), 1.0), (bias, 1.0)])],
            &[4.0],
        )
        .unwrap();
        assert_eq!(s.value(key(0)), 2.0);
        assert_eq!(s.variance(key(0)), 2.0);
        assert_eq!(s.value(key(1)), 0.0);
        assert_eq!(s.variance(key(1)), 9.0);
        assert_eq!(s.covariance(key(0), key(1)), 0.0);
        assert_eq!(s.value(bias), 3.0);
        assert_eq!(s.variance(bias), 0.0);
    }

    /// Rule 5: two equal rows with R=0 give `Q=[[1,1],[1,1]]`, which has no inverse; the
    /// error is `SingularMatrix` and the states do not change.
    #[test]
    fn a_singular_matrix_leaves_the_states_unchanged() {
        let mut s = States::new();
        s.init(key(0), 1.0, 1.0);
        s.init(key(1), 2.0, 1.0);
        let before = s.clone();
        let rows = [row(1.0, &[(key(0), 1.0)]), row(1.0, &[(key(0), 1.0)])];
        assert_eq!(update(&mut s, &rows, &[0.0; 4]), Err(Error::SingularMatrix));
        assert_eq!(s, before);
        // a wrong length of R is also an error and does not panic
        assert_eq!(update(&mut s, &rows, &[0.0; 3]), Err(Error::SingularMatrix));
        assert_eq!(s, before);
    }

    /// C `R[i+j*m]` is the element in row `i` and column `j`. One state P=1, x=1, two
    /// measurements: H=(1 on the first, 0 on the second), v=(2,4), R=[[1,2],[0,1]] (so the
    /// array is [1,0,2,1]). `F=(1,0)`, `Q=R+H'F=[[2,2],[0,1]]`, `Q^-1=[[0.5,-1],[0,1]]`,
    /// `K=F*Q^-1=(0.5,-1)`, `x'=1+0.5*2-1*4=-2`, `P'=(1-0.5*1)*1=0.5`. With the transposed
    /// R the result would be x'=2.
    #[test]
    fn the_covariance_of_the_measurements_is_read_column_by_column() {
        let mut s = States::new();
        s.init(key(0), 1.0, 1.0);
        let rows = [row(2.0, &[(key(0), 1.0)]), row(4.0, &[])];
        update(&mut s, &rows, &[1.0, 0.0, 2.0, 1.0]).unwrap();
        assert_eq!(s.value(key(0)), -2.0);
        assert_eq!(s.variance(key(0)), 0.5);
    }

    /// Without a measurement or without a used state nothing changes; an update with no
    /// used state still needs `R` to be invertible (C `filter_` inverts `Q=R`).
    #[test]
    fn the_edge_cases_do_not_change_the_states() {
        let mut s = States::new();
        s.init(key(0), 1.0, 4.0);
        let before = s.clone();
        update(&mut s, &[], &[]).unwrap();
        assert_eq!(s, before);
        let mut empty = States::new();
        update(&mut empty, &[row(1.0, &[(key(0), 1.0)])], &[4.0]).unwrap();
        assert_eq!(empty, States::new());
        assert_eq!(
            update(&mut empty, &[row(1.0, &[])], &[0.0]),
            Err(Error::SingularMatrix)
        );
    }

    /// K11: an inverse that is not finite is an error, and nothing changes. Two cases: no
    /// state is used and `R = 2.8e-309` (a subnormal), whose inverse overflows to infinity;
    /// and a used state with `Q = 1e-320` (a subnormal), whose inverse overflows too.
    #[test]
    fn an_inverse_that_is_not_finite_leaves_the_states_unchanged() {
        let mut s = States::new();
        s.init(key(0), 0.0, 9.0);
        let before = s.clone();
        let tiny = f64::MIN_POSITIVE / 8.0;
        assert_eq!(
            update(&mut s, &[row(1.0, &[(key(0), 1.0)])], &[tiny]),
            Err(Error::SingularMatrix)
        );
        assert_eq!(s, before);
        // A state that is used (value and variance above zero): `Q = 1e-160^2 = 1e-320`
        // is a subnormal number, and its inverse overflows to infinity.
        let mut s = States::new();
        s.init(key(0), 1.0, 1.0);
        let before = s.clone();
        assert_eq!(
            update(&mut s, &[row(1.0, &[(key(0), 1e-160)])], &[0.0]),
            Err(Error::SingularMatrix)
        );
        assert_eq!(s, before);
    }

    /// A key that is given twice in a row counts once, with the last value (the doc of
    /// `Measurement::h`). The result is the one of `one_state_and_one_measurement`, where
    /// the coefficient is 1; with the first value 5 it would be another.
    #[test]
    fn a_key_given_twice_uses_the_last_value() {
        let mut s = States::new();
        s.init(key(0), 1.0, 4.0);
        update(&mut s, &[row(2.0, &[(key(0), 5.0), (key(0), 1.0)])], &[4.0]).unwrap();
        assert_eq!((s.value(key(0)), s.variance(key(0))), (2.0, 2.0));
    }

    #[test]
    fn the_buffers_have_the_exact_capacity() {
        // Rule 9 (b): each buffer of `update` has the capacity of its length, and the
        // builder writes column by column.
        for (rows, cols) in [(29, 29), (29, 36), (36, 36), (3, 1)] {
            let matrix = Matrix::from_fn(rows, cols, |i, j| (i + j * rows) as f64);
            assert_eq!(matrix.data.len(), rows * cols);
            assert_eq!(matrix.data.capacity(), rows * cols);
            for (k, value) in matrix.data.iter().enumerate() {
                assert_eq!(*value, k as f64);
            }
        }
    }
}
