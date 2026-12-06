// Derived from RTKLIB-EX (commit 62d4677), Copyright (c) 2007-2020, T. Takasu. BSD 2-Clause license, see LICENSE.

//! Receiver-satellite geometry: distance and look angles.
//!
//! A value that is not finite (NaN or infinity) in the input gives a result that is
//! not finite; no function panics.

use crate::consts::{CLIGHT, OMGE, RE_WGS84};
use crate::coord::{dot2, ecef_to_enu, norm, sum_products};
use crate::math;
use alloc::vec::Vec;
use core::f64::consts::{FRAC_PI_2, TAU};

/// Smallest horizontal length squared of the unit vector for which the azimuth is
/// computed (otherwise the azimuth is 0). C: `1E-12`, `src/rtkcmn.c:3624`.
const MIN_HORIZONTAL_SQ: f64 = 1e-12;

/// Number of columns of the matrix of `dops`: three directions and the clock.
const DOPS_STATES: usize = 4;

/// Returns the geometric distance (m) from the receiver `rr` to the satellite `rs`
/// (both ECEF, m) and the unit vector from the receiver to the satellite (ECEF).
/// The distance includes the Sagnac correction `OMGE*(rs[0]*rr[1]-rs[1]*rr[0])/CLIGHT`.
///
/// C: `geodist`, `src/rtkcmn.c:3599`. Returns `None` where C returns -1: when the
/// norm of `rs` is below `RE_WGS84` (no satellite position). When `rs` and `rr` are
/// the same point the unit vector is not finite (0/0, as in C). Input that is not
/// finite gives `Some` with values that are not finite.
pub fn geometric_distance(rs: &[f64; 3], rr: &[f64; 3]) -> Option<(f64, [f64; 3])> {
    if norm(rs) < RE_WGS84 {
        return None;
    }
    let mut e = [0.0; 3];
    for (out, (s, r)) in e.iter_mut().zip(rs.iter().zip(rr)) {
        *out = s - r;
    }
    let r = norm(&e);
    for x in e.iter_mut() {
        *x /= r;
    }
    Some((r + OMGE * (rs[0] * rr[1] - rs[1] * rr[0]) / CLIGHT, e))
}

/// Returns the azimuth (rad, `0 <= az < 2*PI`, clockwise from north) and the
/// elevation (rad, `-PI/2 <= el <= PI/2`) of the receiver-to-satellite unit vector
/// `e` (ECEF) at the geodetic position `pos` (`[lat, lon, h]`).
///
/// C: `satazel`, `src/rtkcmn.c:3618`. When the height is not above `-RE_WGS84`
/// the result is `(0.0, PI/2)` for any `e`; the first iteration of the positioning
/// from the origin depends on it. When the horizontal part of `e` is almost zero
/// (squared length below `1E-12`) the azimuth is 0.
///
/// Input that is not finite: a height of NaN or `-inf` fails the test `height >
/// -RE_WGS84`, so the result is `(0.0, PI/2)`; such a satellite passes any elevation
/// mask (as in C). The height has no other use, so a height of `+inf` changes
/// nothing. A latitude, longitude or vector `e` with a NaN or infinite element gives
/// an elevation of NaN.
pub fn azimuth_elevation(pos: &[f64; 3], e: &[f64; 3]) -> (f64, f64) {
    let mut az = 0.0;
    let mut el = FRAC_PI_2;
    if pos[2] > -RE_WGS84 {
        let enu = ecef_to_enu(pos, e);
        az = if dot2(&enu, &enu) < MIN_HORIZONTAL_SQ {
            0.0
        } else {
            math::atan2(enu[0], enu[1])
        };
        if az < 0.0 {
            az += TAU;
        }
        el = math::asin(enu[2]);
    }
    (az, el)
}

/// Dilution of precision values of a set of satellites, from [`dops`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Dops {
    /// Geometric DOP.
    pub gdop: f64,
    /// Position DOP.
    pub pdop: f64,
    /// Horizontal DOP.
    pub hdop: f64,
    /// Vertical DOP.
    pub vdop: f64,
}

/// Square root that gives 0.0 for a negative number and for NaN.
/// C: the macro `SQRT`, `src/rtkcmn.c:3640` (and `src/solution.c:63`).
pub(crate) fn sqrt_or_zero(x: f64) -> f64 {
    if x < 0.0 || x.is_nan() {
        0.0
    } else {
        math::sqrt(x)
    }
}

/// Inverse of a square matrix of `n` rows (`m` holds the rows one after the other), or
/// `None` when it cannot be inverted or when `m` does not have `n * n` values. The
/// inverse has the same layout.
///
/// This is C `matinv`, `src/rtkcmn.c:1386-1400`, the build without LAPACK: the LU
/// decomposition with scaled partial pivoting `ludcmp` (line 1336) and the
/// back-substitution `lubksb` (line 1371), with the same order of every operation. Only
/// `+ - * /` and the absolute value are used, so the bits are the same on every target.
/// The work arrays are column-major as in C; the layout of `m` and of the result is by
/// rows. `None` where C returns -1: a row without a value above 0 in absolute value
/// (line 1344) or a zero pivot (line 1362). A value that is NaN or infinite in the
/// input gives values that are not finite, or `None`; the caller tests them.
pub(crate) fn invert(n: usize, m: &[f64]) -> Option<Vec<f64>> {
    if m.len() != n * n {
        return None;
    }
    // `a[i + j * n]` is the value of row i and column j, as `A[i+j*n]` in C.
    let mut a = alloc::vec![0.0; n * n];
    for i in 0..n {
        for j in 0..n {
            a[i + j * n] = m[i * n + j];
        }
    }
    let indx = lu_decompose(&mut a, n)?;
    let mut inverse = alloc::vec![0.0; n * n];
    for j in 0..n {
        inverse[j + j * n] = 1.0;
        lu_back_substitute(&a, n, &indx, &mut inverse[j * n..(j + 1) * n]);
    }
    let mut out = alloc::vec![0.0; n * n];
    for i in 0..n {
        for j in 0..n {
            out[i * n + j] = inverse[i + j * n];
        }
    }
    Some(out)
}

/// LU decomposition in place of the column-major matrix `a` (`n` rows); gives the row
/// exchanges. C: `ludcmp`, `src/rtkcmn.c:1336-1369`. The sign `d` of C has no reader here.
fn lu_decompose(a: &mut [f64], n: usize) -> Option<Vec<usize>> {
    let mut vv = alloc::vec![0.0; n];
    let mut indx = alloc::vec![0usize; n];
    for i in 0..n {
        let mut big = 0.0;
        for j in 0..n {
            let tmp = a[i + j * n].abs();
            if tmp > big {
                big = tmp;
            }
        }
        if big > 0.0 {
            vv[i] = 1.0 / big;
        } else {
            return None;
        }
    }
    // As in C, `imax` is not reset for a column.
    let mut imax = 0;
    for j in 0..n {
        for i in 0..j {
            let mut s = a[i + j * n];
            for k in 0..i {
                s -= a[i + k * n] * a[k + j * n];
            }
            a[i + j * n] = s;
        }
        let mut big = 0.0;
        for i in j..n {
            let mut s = a[i + j * n];
            for k in 0..j {
                s -= a[i + k * n] * a[k + j * n];
            }
            a[i + j * n] = s;
            let tmp = vv[i] * s.abs();
            if tmp >= big {
                big = tmp;
                imax = i;
            }
        }
        if j != imax {
            for k in 0..n {
                a.swap(imax + k * n, j + k * n);
            }
            vv[imax] = vv[j];
        }
        indx[j] = imax;
        if a[j + j * n] == 0.0 {
            return None;
        }
        if j != n - 1 {
            let tmp = 1.0 / a[j + j * n];
            for i in j + 1..n {
                a[i + j * n] *= tmp;
            }
        }
    }
    Some(indx)
}

/// Back-substitution for the right-hand side `b`, in place. C: `lubksb`,
/// `src/rtkcmn.c:1371-1384`.
fn lu_back_substitute(a: &[f64], n: usize, indx: &[usize], b: &mut [f64]) {
    // `first` is `ii` of C: the first row with a value that is not zero.
    let mut first: Option<usize> = None;
    for i in 0..n {
        let ip = indx[i];
        let mut s = b[ip];
        b[ip] = b[i];
        if let Some(ii) = first {
            for j in ii..i {
                s -= a[i + j * n] * b[j];
            }
        } else if s != 0.0 {
            first = Some(i);
        }
        b[i] = s;
    }
    for i in (0..n).rev() {
        let mut s = b[i];
        for j in i + 1..n {
            s -= a[i + j * n] * b[j];
        }
        b[i] = s / a[i + i * n];
    }
}

/// [`invert`], and `None` also when a value of the inverse is not finite.
///
/// This is the rule of known difference K11 for every caller: C `matinv`
/// (`src/rtkcmn.c:1386`) does not test the values, and a NaN or infinity would spread
/// through the later sums. Callers: the least squares of the single point position
/// (`spp`) and the measurement update of the RTK filter (`rtk::filter`).
pub(crate) fn invert_finite(n: usize, m: &[f64]) -> Option<Vec<f64>> {
    invert(n, m).filter(|inverse| inverse.iter().all(|value| value.is_finite()))
}

/// Returns the dilution of precision of the satellites with the look angles `azel`
/// (`(azimuth, elevation)`, rad) that are not below `elevation_mask` (rad).
///
/// C: `dops`, `src/rtkcmn.c:3642`. A satellite is used when its elevation is not
/// below the mask and is above 0. Gives `None` where C gives four zeros: fewer than
/// 4 used satellites, and a matrix that cannot be inverted. As in C, a value whose
/// sum is negative or NaN is 0.0 (macro `SQRT`, `src/rtkcmn.c:3640`).
///
/// C stops after `MAXSAT` satellites; this function has no limit. The inverse is C
/// `matinv`, see `invert`.
///
/// ```
/// use rtklib2_core::geometry::dops;
///
/// // Four satellites: three at 30 degrees and one in the zenith.
/// let azel = [(0.0, 0.5236), (2.0944, 0.5236), (4.1888, 0.5236), (0.0, 1.5708)];
/// let d = dops(&azel, 0.0).expect("four satellites");
/// assert!(d.gdop > d.pdop && d.pdop > d.hdop);
/// assert!(dops(&azel[..3], 0.0).is_none());
/// ```
pub fn dops(azel: &[(f64, f64)], elevation_mask: f64) -> Option<Dops> {
    let mut rows: Vec<[f64; DOPS_STATES]> = Vec::with_capacity(azel.len());
    for &(az, el) in azel {
        if el < elevation_mask || el <= 0.0 {
            continue;
        }
        let cosel = math::cos(el);
        let sinel = math::sin(el);
        rows.push([cosel * math::sin(az), cosel * math::cos(az), sinel, 1.0]);
    }
    if rows.len() < 4 {
        return None;
    }
    // Q = H*H' with the sums in the order of C `matmul("NT",...)`.
    let mut q = [0.0; DOPS_STATES * DOPS_STATES];
    for (index, out) in q.iter_mut().enumerate() {
        let (i, j) = (index / DOPS_STATES, index % DOPS_STATES);
        *out = sum_products(rows.iter().map(|h| h[i] * h[j]));
    }
    let q = invert(DOPS_STATES, &q)?;
    Some(Dops {
        gdop: sqrt_or_zero(q[0] + q[5] + q[10] + q[15]),
        pdop: sqrt_or_zero(q[0] + q[5] + q[10]),
        hdop: sqrt_or_zero(q[0] + q[5]),
        vdop: sqrt_or_zero(q[10]),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::consts::{CLIGHT, OMGE, RE_WGS84};
    use core::f64::consts::{FRAC_PI_2, PI};

    // No upstream test exists for `geodist` and `satazel`. The expected values are
    // derived in each test; the end-to-end checks are the SPP reference tests of
    // `rtklib2-formats`.

    /// Outcome rule 3 (C: `src/rtkcmn.c:3604`): a satellite below the Earth radius
    /// gives `None`; exactly the radius is still valid. The test uses the satellite
    /// norm, not the receiver norm.
    #[test]
    fn satellite_inside_earth_radius_gives_none() {
        let rr = [RE_WGS84, 0.0, 0.0];
        assert_eq!(geometric_distance(&[1.0e6, 0.0, 0.0], &rr), None);
        assert_eq!(geometric_distance(&[0.0, 0.0, 0.0], &rr), None);
        // C: `norm(rs,3)<RE_WGS84` returns -1 (`src/rtkcmn.c:3604`), so a norm of
        // exactly `RE_WGS84` is valid (the square of 6378137 is exact in f64, so
        // is its root) and `RE_WGS84 - 1e-6` (a smaller value) is not.
        assert!(geometric_distance(&[RE_WGS84, 0.0, 0.0], &[1.0, 0.0, 0.0]).is_some());
        assert_eq!(
            geometric_distance(&[RE_WGS84 - 1e-6, 0.0, 0.0], &[1.0, 0.0, 0.0]),
            None
        );
        // receiver near the centre is allowed when the satellite is high
        assert!(geometric_distance(&[2.6e7, 0.0, 0.0], &[0.0, 0.0, 0.0]).is_some());
    }

    /// Outcome rule 4: two points on the z axis have no Sagnac term, so the distance is
    /// exact and the unit vector is (0, 0, 1).
    #[test]
    fn z_axis_points_have_no_sagnac_term() {
        let (d, e) =
            geometric_distance(&[0.0, 0.0, 26_000_000.0], &[0.0, 0.0, 6_378_137.0]).unwrap();
        assert_eq!(d, 19_621_863.0);
        assert_eq!(e, [0.0, 0.0, 1.0]);
    }

    /// Derived: satellite on the x axis, receiver on the y axis. The distance is
    /// `sqrt(x^2 + y^2)` plus `OMGE * x * y / CLIGHT` (C: `src/rtkcmn.c:3608`), a
    /// positive term of about 40.5 m; the unit vector is `(x, -y, 0) / d0`.
    #[test]
    fn sagnac_term_has_the_c_sign() {
        let (x, y) = (26_000_000.0_f64, 6_400_000.0_f64);
        let d0 = (x * x + y * y).sqrt();
        let (d, e) = geometric_distance(&[x, 0.0, 0.0], &[0.0, y, 0.0]).unwrap();
        let sagnac = OMGE * x * y / CLIGHT;
        assert!((sagnac - 40.47).abs() < 0.01);
        assert!((d - (d0 + sagnac)).abs() < 1e-6);
        assert!((e[0] - x / d0).abs() < 1e-15);
        assert!((e[1] + y / d0).abs() < 1e-15);
        assert_eq!(e[2], 0.0);
        // swapped roles flip the sign of the term
        let (d2, _) = geometric_distance(&[0.0, x, 0.0], &[y, 0.0, 0.0]).unwrap();
        assert!((d2 - (d0 - sagnac)).abs() < 1e-6);
    }

    /// Outcome rule 3 (C: `src/rtkcmn.c:3620-3622`): a height of exactly `-RE_WGS84`
    /// gives azimuth 0 and elevation PI/2 for any vector.
    #[test]
    fn height_minus_earth_radius_gives_zenith() {
        assert_eq!(
            azimuth_elevation(&[0.3, 0.4, -RE_WGS84], &[0.0, 1.0, 0.0]),
            (0.0, FRAC_PI_2)
        );
        // just above the limit the vector is used
        let (az, el) = azimuth_elevation(&[0.0, 0.0, -RE_WGS84 + 1.0], &[0.0, 1.0, 0.0]);
        assert!((az - FRAC_PI_2).abs() < 1e-15 && el.abs() < 1e-15);
    }

    /// Derived at latitude 0, longitude 0 (east = y, north = z, up = x):
    /// azimuth is 0 to the north, PI/2 to the east, PI to the south and 3*PI/2 to
    /// the west (so the range is `[0, 2*PI)`); elevation is the angle above the
    /// horizon.
    #[test]
    fn azimuth_range_and_elevation() {
        let pos = [0.0, 0.0, 0.0];
        let tol = 1e-15;
        let (az, el) = azimuth_elevation(&pos, &[0.0, 0.0, 1.0]);
        assert!(az.abs() < tol && el.abs() < tol);
        let (az, el) = azimuth_elevation(&pos, &[0.0, 1.0, 0.0]);
        assert!((az - FRAC_PI_2).abs() < tol && el.abs() < tol);
        let (az, _) = azimuth_elevation(&pos, &[0.0, 0.0, -1.0]);
        assert!((az - PI).abs() < tol);
        let (az, _) = azimuth_elevation(&pos, &[0.0, -1.0, 0.0]);
        assert!((az - 3.0 * FRAC_PI_2).abs() < tol);
        // 30 degrees above the east horizon
        let (az, el) = azimuth_elevation(&pos, &[0.5, 3.0_f64.sqrt() / 2.0, 0.0]);
        assert!((az - FRAC_PI_2).abs() < tol && (el - PI / 6.0).abs() < tol);
        // straight up: the horizontal part is 0, so the azimuth is 0 (C: 3624)
        assert_eq!(azimuth_elevation(&pos, &[1.0, 0.0, 0.0]), (0.0, FRAC_PI_2));
    }

    /// Bad input must not panic. A NaN or `-inf` height gives `(0.0, PI/2)` (C:
    /// `src/rtkcmn.c:3622`), the height `+inf` is not used further.
    #[test]
    fn not_finite_input_does_not_panic() {
        let e = [0.0, 1.0, 0.0];
        assert_eq!(
            azimuth_elevation(&[0.0, 0.0, f64::NAN], &e),
            (0.0, FRAC_PI_2)
        );
        assert_eq!(
            azimuth_elevation(&[0.0, 0.0, f64::NEG_INFINITY], &e),
            (0.0, FRAC_PI_2)
        );
        assert_eq!(
            azimuth_elevation(&[0.0, 0.0, f64::INFINITY], &e),
            azimuth_elevation(&[0.0, 0.0, 0.0], &e)
        );
        for a in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let _ = geometric_distance(&[a, a, a], &[a, a, a]);
            let _ = geometric_distance(&[2.6e7, 0.0, 0.0], &[a, a, a]);
            let _ = azimuth_elevation(&[a, a, a], &[a, a, a]);
            let _ = azimuth_elevation(&[0.0, 0.0, 0.0], &[a, a, a]);
            assert!(azimuth_elevation(&[0.0, 0.0, 0.0], &[a, a, a]).1.is_nan());
            assert!(azimuth_elevation(&[a, a, 0.0], &[1.0, 0.0, 0.0]).1.is_nan());
        }
    }

    /// Five satellites of a good geometry, `(azimuth, elevation)` in degrees. The
    /// expected DOPs are the matrix formulas of `dops` (`src/rtkcmn.c:3642-3663`)
    /// computed outside the code under test: exact rational arithmetic in a Python
    /// script, rounded to f64. C has no unit test of `dops`.
    fn five_satellites() -> Vec<(f64, f64)> {
        [
            (0.0, 60.0),
            (90.0, 30.0),
            (180.0, 45.0),
            (270.0, 20.0),
            (45.0, 80.0),
        ]
        .iter()
        .map(|(az, el): &(f64, f64)| (az.to_radians(), el.to_radians()))
        .collect()
    }

    fn assert_dops(d: Dops, expected: [f64; 4]) {
        let got = [d.gdop, d.pdop, d.hdop, d.vdop];
        for (g, e) in got.iter().zip(&expected) {
            assert!((g - e).abs() < 1e-9, "{got:?} against {expected:?}");
        }
    }

    /// Values of five satellites and of the first four (see `five_satellites`).
    #[test]
    fn dops_values() {
        let azel = five_satellites();
        let d = dops(&azel, 0.0).expect("five satellites");
        assert_dops(
            d,
            [
                2.913998203448527,
                2.513442167522942,
                1.4369259705482695,
                2.0621918641693693,
            ],
        );
        let d = dops(&azel[..4], 0.0).expect("four satellites");
        assert_dops(
            d,
            [
                3.4907293772363355,
                3.043199770997237,
                1.4409908103028135,
                2.680412343431599,
            ],
        );
    }

    /// C: `n<4` returns zeros (`src/rtkcmn.c:3657`): `None` for 3 satellites, and for 4
    /// satellites of which one is below the mask. A satellite below the mask is
    /// placed where its use would change the result.
    #[test]
    fn dops_needs_four_satellites_above_the_mask() {
        let azel = five_satellites();
        assert_eq!(dops(&azel[..3], 0.0), None);
        assert_eq!(dops(&[], 0.0), None);
        // The fourth satellite (20 degrees) is below a mask of 25 degrees: 3 are left.
        assert_eq!(dops(&azel[..4], 25.0_f64.to_radians()), None);
        // A satellite below the mask is not used: the result of five satellites
        // with a sixth at 10 degrees equals the result without it.
        let mut six = azel.clone();
        six.push((135.0_f64.to_radians(), 10.0_f64.to_radians()));
        let with_mask = dops(&six, 15.0_f64.to_radians()).expect("five above the mask");
        assert_eq!(Some(with_mask), dops(&azel, 15.0_f64.to_radians()));
        assert_ne!(Some(with_mask), dops(&six, 0.0));
        // Source of the last value: the same script (gdop 2.4525571520894798).
        assert!((dops(&six, 0.0).expect("six").gdop - 2.4525571520894798).abs() < 1e-9);
    }

    /// C: `azel[1+i*2]<elmin||azel[1+i*2]<=0.0` (`src/rtkcmn.c:3649`). A satellite at
    /// exactly the mask is used; a satellite with an elevation of 0 or below is not
    /// used, also with a negative mask.
    #[test]
    fn dops_mask_boundaries() {
        let azel = five_satellites();
        let mask = azel[3].1; // the elevation of the fourth satellite
        assert!(dops(&azel[..4], mask).is_some());
        let above = f64::from_bits(mask.to_bits() + 1);
        assert_eq!(dops(&azel[..4], above), None);
        // A fifth satellite on the horizon is not used even with a mask of -1 rad.
        let mut with_horizon = azel[..4].to_vec();
        with_horizon.push((1.0, 0.0));
        assert_eq!(dops(&with_horizon, -1.0), dops(&azel[..4], -1.0));
        with_horizon[4] = (1.0, -0.1);
        assert_eq!(dops(&with_horizon, -1.0), dops(&azel[..4], -1.0));
    }

    /// Four satellites at the same place give a matrix of rank 1: no inverse.
    #[test]
    fn dops_singular_matrix_gives_none() {
        let azel = [(1.0, 0.7); 4];
        assert_eq!(dops(&azel, 0.0), None);
    }

    /// C: macro `SQRT` (`src/rtkcmn.c:3640`): 0.0 for a negative number and for NaN.
    #[test]
    fn sqrt_or_zero_follows_the_c_macro() {
        assert_eq!(sqrt_or_zero(4.0), 2.0);
        assert_eq!(sqrt_or_zero(-4.0), 0.0);
        assert_eq!(sqrt_or_zero(f64::NAN), 0.0);
        assert_eq!(sqrt_or_zero(0.0), 0.0);
        assert_eq!(sqrt_or_zero(f64::INFINITY), f64::INFINITY);
    }

    /// Input that is not finite does not panic.
    #[test]
    fn dops_not_finite_input_does_not_panic() {
        let mut azel = five_satellites();
        azel[0] = (f64::NAN, f64::NAN);
        let _ = dops(&azel, 0.0);
        azel[1] = (f64::INFINITY, f64::INFINITY);
        let _ = dops(&azel, 0.0);
        let _ = dops(&azel, f64::NAN);
    }

    fn assert_close(got: &[f64], expected: &[f64]) {
        assert_eq!(got.len(), expected.len());
        for (g, e) in got.iter().zip(expected) {
            assert!((g - e).abs() < 1e-12, "{got:?} against {expected:?}");
        }
    }

    /// The inverse of a square matrix of any size. The expected values are worked out by hand:
    /// a 1x1 matrix (1/3); a 2x2 matrix, `1/det * [[d, -b], [-c, a]]` with det 10;
    /// the 3x3 matrix with det 1 whose inverse is the textbook cofactor matrix; a 4x4 matrix
    /// of two 2x2 blocks (`[[2,1],[1,2]]` with det 3 and `[[3,1],[1,3]]` with det 8) and a
    /// diagonal 5x5 matrix.
    #[test]
    fn invert_gives_the_inverse_of_any_size() {
        assert_close(&invert(1, &[3.0]).unwrap(), &[1.0 / 3.0]);
        assert_close(
            &invert(2, &[4.0, 7.0, 2.0, 6.0]).unwrap(),
            &[0.6, -0.7, -0.2, 0.4],
        );
        // rows are not symmetric, so a transposed result differs
        assert_close(
            &invert(3, &[1.0, 2.0, 3.0, 0.0, 1.0, 4.0, 5.0, 6.0, 0.0]).unwrap(),
            &[-24.0, 18.0, 5.0, 20.0, -15.0, -4.0, -5.0, 4.0, 1.0],
        );
        let blocks = [
            2.0, 1.0, 0.0, 0.0, 1.0, 2.0, 0.0, 0.0, 0.0, 0.0, 3.0, 1.0, 0.0, 0.0, 1.0, 3.0,
        ];
        let (a, b, c) = (2.0 / 3.0, -1.0 / 3.0, 3.0 / 8.0);
        let d = -1.0 / 8.0;
        assert_close(
            &invert(4, &blocks).unwrap(),
            &[
                a, b, 0.0, 0.0, b, a, 0.0, 0.0, 0.0, 0.0, c, d, 0.0, 0.0, d, c,
            ],
        );
        let mut diagonal = [0.0; 25];
        for i in 0..5 {
            diagonal[i * 6] = (i + 1) as f64;
        }
        let inverse = invert(5, &diagonal).unwrap();
        for i in 0..5 {
            assert!((inverse[i * 6] - 1.0 / (i + 1) as f64).abs() < 1e-15);
        }
        assert_eq!(inverse.iter().filter(|v| **v != 0.0).count(), 5);
    }

    /// An inverse with a value that is not finite is refused: the inverse of the
    /// smallest-normal-over-8 1x1 matrix overflows to infinity. A normal matrix gives the
    /// inverse of `invert` (the 1/3 case of the test above).
    #[test]
    fn invert_finite_refuses_an_inverse_that_is_not_finite() {
        assert!(invert(1, &[f64::MIN_POSITIVE / 8.0]).is_some_and(|v| v[0].is_infinite()));
        assert_eq!(invert_finite(1, &[f64::MIN_POSITIVE / 8.0]), None);
        assert_eq!(invert_finite(1, &[3.0]), invert(1, &[3.0]));
        assert_eq!(invert_finite(2, &[1.0, 2.0, 2.0, 4.0]), None);
    }

    /// A matrix that cannot be inverted gives `None`: a zero pivot (rank 1 and a zero row),
    /// and a length that is not `n * n` (no panic).
    #[test]
    fn invert_refuses_a_singular_matrix_and_a_wrong_length() {
        assert_eq!(invert(2, &[1.0, 2.0, 2.0, 4.0]), None);
        assert_eq!(
            invert(3, &[1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]),
            None
        );
        assert_eq!(invert(2, &[1.0, 0.0, 0.0]), None);
        assert_eq!(invert(2, &[1.0; 5]), None);
        assert_eq!(invert(3, &[]), None);
    }

    #[test]
    fn invert_gives_a_result_of_the_exact_capacity() {
        // Rule 9 (b): the buffer of the inverse has the capacity of its length.
        let n = 36;
        let identity: Vec<f64> = (0..n * n)
            .map(|k| if k / n == k % n { 1.0 } else { 0.0 })
            .collect();
        let inverse = invert(n, &identity).unwrap();
        assert_eq!(inverse.len(), 1296);
        assert_eq!(inverse.capacity(), 1296);
    }

    /// Upstream `utest4` of `test/utest/t_matrix.c:118-130`: invert `B`, compare with `invB`
    /// within 1e-9; invert again, compare with `B`. The arrays of C are column-major; here
    /// they are written by rows.
    #[test]
    fn invert_agrees_with_the_upstream_test_of_matinv() {
        let b = [
            0.813166497303758,
            0.00986130066092356,
            0.13889088195695,
            0.202765218560273,
        ];
        let inv_b = [
            1.24006142464565,
            -0.0603092514252338,
            -0.849421938204008,
            4.97312316323555,
        ];
        let first = invert(2, &b).unwrap();
        for (got, want) in first.iter().zip(&inv_b) {
            assert!((got - want).abs() < 1e-9, "{got} {want}");
        }
        let second = invert(2, &first).unwrap();
        for (got, want) in second.iter().zip(&b) {
            assert!((got - want).abs() < 1e-9, "{got} {want}");
        }
    }

    /// Pivot rule of `ludcmp`, `src/rtkcmn.c:1343-1361`. For the rows [2, 1000] and [1, 1]
    /// the scale values are vv = [1e-3, 1]. Column 0: 1e-3 * 2 = 2e-3 is below 1 * 1, so row 1
    /// is the pivot (plain partial pivoting would take row 0). The inverse is
    /// [[-1/998, 1 + 2/998], [1/998, -2/998]]; the bits are compared with `==`.
    #[test]
    fn invert_takes_the_pivot_of_the_scaled_rows() {
        let inverse = invert(2, &[2.0, 1000.0, 1.0, 1.0]).unwrap();
        assert_eq!(
            inverse,
            [-(1.0 / 998.0), 1.0 + 2.0 / 998.0, 1.0 / 998.0, -2.0 / 998.0]
        );
    }
}
