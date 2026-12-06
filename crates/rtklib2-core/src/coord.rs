// Derived from RTKLIB-EX (commit 62d4677), Copyright (c) 2007-2020, T. Takasu. BSD 2-Clause license, see LICENSE.

//! Coordinate transforms: ECEF, geodetic (WGS84) and local east-north-up.
//!
//! Vectors are plain arrays and matrices are row-major `[[f64; 3]; 3]`. The order of
//! the floating-point operations is the one of the C code, so results agree with the
//! C library to the last bit where the platform math library agrees.
//!
//! A value that is not finite (NaN or infinity) in the input gives a result that is
//! not finite or is meaningless; no function panics.

use crate::consts::{FE_WGS84, RE_WGS84};
use crate::math;
use core::f64::consts::FRAC_PI_2;

/// Stop limit of the height iteration of `ecef_to_geodetic` (m). C: `1E-4`,
/// `src/rtkcmn.c:2126`.
const HEIGHT_ITER_TOL: f64 = 1e-4;

/// Largest horizontal distance squared (m^2) that still counts as the polar axis.
/// C: `1E-12`, `src/rtkcmn.c:2132`.
const POLAR_AXIS_R2: f64 = 1e-12;

/// Largest number of rounds of the height iteration of `ecef_to_geodetic`. The C
/// loop has no limit (`src/rtkcmn.c:2126`); this is the known difference K6 (design,
/// section 7). It keeps every input from looping without end.
///
/// Why 100 is enough from about 52 km outward: each round shrinks the step `z - zk` by a
/// factor of at most `e2 * RE_WGS84 / |r|` (the slope of the map of `z`), and the
/// first step is at most about 42.9 km (`v * e2` with `v` at most 6399594 m, the
/// radius of curvature at the pole, gives 42.84 km). For `|r|` of 52.2 km or more
/// the factor is at most 0.818 (`e2 * RE_WGS84` is 42697.7 m, divided by 52200 m),
/// and 42.9 km * 0.818^99 is 0.0989 mm, below `HEIGHT_ITER_TOL` (0.1 mm), so the C
/// loop ends within 100 rounds (a derived, sufficient bound). At the surface the
/// factor is about 0.0067 and 5 rounds are enough. Nearer to the centre of the Earth the C loop can
/// need many more rounds (about 1300 for `[43000, 0, 1]`) and the result of this
/// function can differ from C.
const MAX_HEIGHT_ITER: usize = 100;

/// Eccentricity squared of the WGS84 ellipsoid. C: `e2=FE_WGS84*(2.0-FE_WGS84)`,
/// `src/rtkcmn.c:2124` and `2146`.
const E2_WGS84: f64 = FE_WGS84 * (2.0 - FE_WGS84);

/// Sum of the products of the first two elements. C: `dot2`, `src/rtkcmn.c:1039`.
pub(crate) fn dot2(a: &[f64], b: &[f64]) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}

/// Sum of products in the order of the C `matmul`: starts at 0.0 and adds the
/// terms one by one. C: `d=0.0; d+=A[..]*B[..]`, `src/rtkcmn.c:1203-1215`.
pub(crate) fn sum_products(terms: impl Iterator<Item = f64>) -> f64 {
    let mut d = 0.0;
    for t in terms {
        d += t;
    }
    d
}

/// Euclidean norm. The sum runs from the last element to the first, as in C:
/// `dot` and `norm`, `src/rtkcmn.c:1057` and `1071`.
pub(crate) fn norm(a: &[f64]) -> f64 {
    let mut c = 0.0;
    for x in a.iter().rev() {
        c += x * x;
    }
    math::sqrt(c)
}

/// Transforms an ECEF position (m) to a geodetic position `[latitude (rad),
/// longitude (rad), ellipsoidal height (m)]` on the WGS84 ellipsoid.
///
/// C: `ecef2pos`, `src/rtkcmn.c:2122`. On the polar axis (horizontal distance
/// squared at most `1E-12`) the longitude is 0 and the latitude is `PI/2` for
/// `z > 0` and `-PI/2` otherwise. So the point `(0, 0, 0)` gives
/// `[-PI/2, 0, -RE_WGS84]`; the positioning engine starts from this point.
/// Input that is not finite gives a result that is not finite; the function does not
/// panic and always ends.
///
/// Known difference K6: the C loop (`src/rtkcmn.c:2126-2131`) has no limit on the
/// number of rounds; this function stops after 100 rounds. The result can differ from
/// C only for points nearer than about 52 km to the centre of the Earth, where no
/// receiver is. For every other point the result is the one of C.
///
/// ```
/// use rtklib2_core::coord::ecef_to_geodetic;
///
/// // A point at latitude 31.8 and longitude 130.4 degrees (t_coord.c:17 of RTKLIB).
/// let pos = ecef_to_geodetic(&[-3.5173197701E+06, 4.1316679161E+06, 3.3412651227E+06]);
/// assert!((pos[0].to_degrees() - 31.796021375).abs() < 1e-7);
/// assert!((pos[1].to_degrees() - 130.40799917).abs() < 1e-7);
/// assert!((pos[2] - 68.863206206).abs() < 1e-4);
/// ```
pub fn ecef_to_geodetic(r: &[f64; 3]) -> [f64; 3] {
    let r2 = dot2(r, r);
    let mut v = RE_WGS84;
    let mut z = r[2];
    let mut zk = 0.0;
    let mut rounds = 0;
    while (z - zk).abs() >= HEIGHT_ITER_TOL && rounds < MAX_HEIGHT_ITER {
        zk = z;
        let sinp = z / math::sqrt(r2 + z * z);
        v = RE_WGS84 / math::sqrt(1.0 - E2_WGS84 * sinp * sinp);
        z = r[2] + v * E2_WGS84 * sinp;
        rounds += 1;
    }
    let lat = if r2 > POLAR_AXIS_R2 {
        math::atan(z / math::sqrt(r2))
    } else if r[2] > 0.0 {
        FRAC_PI_2
    } else {
        -FRAC_PI_2
    };
    let lon = if r2 > POLAR_AXIS_R2 {
        math::atan2(r[1], r[0])
    } else {
        0.0
    };
    [lat, lon, math::sqrt(r2 + z * z) - v]
}

/// Transforms a geodetic position `[latitude (rad), longitude (rad), ellipsoidal
/// height (m)]` to an ECEF position (m) on the WGS84 ellipsoid.
///
/// C: `pos2ecef`, `src/rtkcmn.c:2143`. Input that is not finite gives a result that
/// is not finite; the function does not panic.
pub fn geodetic_to_ecef(pos: &[f64; 3]) -> [f64; 3] {
    let (sinp, cosp) = (math::sin(pos[0]), math::cos(pos[0]));
    let (sinl, cosl) = (math::sin(pos[1]), math::cos(pos[1]));
    let v = RE_WGS84 / math::sqrt(1.0 - E2_WGS84 * sinp * sinp);
    [
        (v + pos[2]) * cosp * cosl,
        (v + pos[2]) * cosp * sinl,
        (v * (1.0 - E2_WGS84) + pos[2]) * sinp,
    ]
}

/// Returns the matrix that turns an ECEF vector into a local vector `[east, north,
/// up]`. The rows are the east, north and up axes in ECEF. Only latitude and
/// longitude of `pos` are used.
///
/// C: `xyz2enu`, `src/rtkcmn.c:2159`; C stores the matrix column by column, this
/// function returns the same matrix by rows. Input that is not finite gives
/// elements that are not finite; the function does not panic.
pub fn enu_rotation(pos: &[f64; 3]) -> [[f64; 3]; 3] {
    let (sinp, cosp) = (math::sin(pos[0]), math::cos(pos[0]));
    let (sinl, cosl) = (math::sin(pos[1]), math::cos(pos[1]));
    [
        [-sinl, cosl, 0.0],
        [-sinp * cosl, -sinp * sinl, cosp],
        [cosp * cosl, cosp * sinl, sinp],
    ]
}

/// Transforms an ECEF vector `r` to the local tangential frame `[east, north, up]`
/// at the geodetic position `pos` (only latitude and longitude are used).
///
/// C: `ecef2enu`, `src/rtkcmn.c:2174` with `matmul("NN",3,1,3,...)`; the sums keep
/// the loop order of the C `matmul` (start at 0.0, add the products in the order of
/// the columns). Input that is not finite gives a result that is not finite; the
/// function does not panic.
pub fn ecef_to_enu(pos: &[f64; 3], r: &[f64; 3]) -> [f64; 3] {
    let m = enu_rotation(pos);
    let mut e = [0.0; 3];
    for (out, row) in e.iter_mut().zip(&m) {
        *out = sum_products(row.iter().zip(r).map(|(a, b)| a * b));
    }
    e
}

/// Transforms the covariance `p` of an ECEF vector to the local frame: `Q = E*P*E'`
/// with the matrix `E` of [`enu_rotation`]. Rows and columns of the result are east,
/// north, up. `p[i][j]` is the element in row `i` and column `j`.
///
/// C: `covenu`, `src/rtkcmn.c:2202` with `matmul("NN",3,3,3,...)` and
/// `matmul("NT",3,3,3,...)`; the loop order of the C `matmul` is kept. Input that is
/// not finite gives a result that is not finite; the function does not panic.
pub fn covariance_to_enu(pos: &[f64; 3], p: &[[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let e = enu_rotation(pos);
    // EP = E * P
    let mut ep = [[0.0; 3]; 3];
    for (ep_row, e_row) in ep.iter_mut().zip(&e) {
        for (j, out) in ep_row.iter_mut().enumerate() {
            *out = sum_products(e_row.iter().zip(p).map(|(a, p_row)| a * p_row[j]));
        }
    }
    // Q = EP * E'
    let mut q = [[0.0; 3]; 3];
    for (q_row, ep_row) in q.iter_mut().zip(&ep) {
        for (out, e_row) in q_row.iter_mut().zip(&e) {
            *out = sum_products(ep_row.iter().zip(e_row).map(|(a, b)| a * b));
        }
    }
    q
}

/// Transforms the covariance `q` of a local vector `[east, north, up]` to ECEF:
/// `P = E'*Q*E` with the matrix `E` of [`enu_rotation`]. This is the inverse of
/// [`covariance_to_enu`]. `q[i][j]` is the element in row `i` and column `j`.
///
/// C: `covecef`, `src/rtkcmn.c:2217-2224` with `matmul("TN",3,3,3,...)` and
/// `matmul("NN",3,3,3,...)`; the loop order of the C `matmul` (`src/rtkcmn.c:1203`)
/// is kept. Input that is not finite gives a result that is not finite; the function
/// does not panic.
pub fn covariance_to_ecef(pos: &[f64; 3], q: &[[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let e = enu_rotation(pos);
    // EQ = E' * Q
    let mut eq = [[0.0; 3]; 3];
    for (i, eq_row) in eq.iter_mut().enumerate() {
        for (j, out) in eq_row.iter_mut().enumerate() {
            *out = sum_products(e.iter().zip(q).map(|(e_row, q_row)| e_row[i] * q_row[j]));
        }
    }
    // P = EQ * E
    let mut p = [[0.0; 3]; 3];
    for (p_row, eq_row) in p.iter_mut().zip(&eq) {
        for (j, out) in p_row.iter_mut().enumerate() {
            *out = sum_products(eq_row.iter().zip(&e).map(|(a, e_row)| a * e_row[j]));
        }
    }
    p
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::consts::{FE_WGS84, RE_WGS84};
    use core::f64::consts::{FRAC_PI_2, PI};

    /// C: `D2R`, `src/rtklib.h:87`.
    const D2R: f64 = PI / 180.0;
    /// C: `R2D`, `src/rtklib.h:88`.
    const R2D: f64 = 180.0 / PI;

    // Source of the expected values: reference/RTKLIB-EX/test/utest/t_coord.c,
    // function and line numbers in the comments (17 values of utest1, the loop of
    // utest2, 12 values of the ecef2enu part of utest3).

    /// t_coord.c:10-40 utest1, `ecef2pos`.
    #[test]
    fn utest1_ecef_to_geodetic() {
        // r1 (line 12), lines 20-21: origin
        let pos = ecef_to_geodetic(&[0.0, 0.0, 0.0]);
        assert!(pos[2] < 0.0);
        // r2 (line 13), lines 22-23: x axis; exact zeros
        let pos = ecef_to_geodetic(&[10000000.0, 0.0, 0.0]);
        assert!(pos[0] == 0.0 && pos[1] == 0.0 && pos[2] > 0.0);
        // r3 (line 14), lines 24-25: y axis
        let pos = ecef_to_geodetic(&[0.0, 10000000.0, 0.0]);
        assert!(pos[0] == 0.0 && (pos[1] - PI / 2.0).abs() < 1e-6 && pos[2] > 0.0);
        // r4 (line 15), lines 26-27: +z axis
        let pos = ecef_to_geodetic(&[0.0, 0.0, 10000000.0]);
        assert!((pos[0] - PI / 2.0).abs() < 1e-6 && pos[2] > 0.0);
        // r5 (line 16), lines 28-29: -z axis
        let pos = ecef_to_geodetic(&[0.0, 0.0, -10000000.0]);
        assert!((pos[0] + PI / 2.0).abs() < 1e-6 && pos[2] > 0.0);
        // r6 (line 17), lines 30-33
        let pos = ecef_to_geodetic(&[-3.5173197701E+06, 4.1316679161E+06, 3.3412651227E+06]);
        assert!((pos[0] * R2D - 3.1796021375E+01).abs() < 1e-7);
        assert!((pos[1] * R2D - 1.3040799917E+02).abs() < 1e-7);
        assert!((pos[2] - 6.8863206206E+01).abs() < 1e-4);
        // r7 (line 18), lines 34-37
        let pos = ecef_to_geodetic(&[-3.5173197701E+06, 4.1316679161E+06, -3.3412651227E+06]);
        assert!((pos[0] * R2D + 3.1796021375E+01).abs() < 1e-7);
        assert!((pos[1] * R2D - 1.3040799917E+02).abs() < 1e-7);
        assert!((pos[2] - 6.8863206206E+01).abs() < 1e-4);
    }

    /// t_coord.c:42-60 utest2, `pos2ecef` then `ecef2pos` on a grid.
    #[test]
    fn utest2_geodetic_round_trip() {
        let mut count = 0;
        let mut lat = -90.0;
        while lat <= 90.0 {
            let mut lon = -180.0;
            while lon < 180.0 {
                let mut h = -10.0;
                while h < 10000.0 {
                    let r = geodetic_to_ecef(&[lat * D2R, lon * D2R, h]);
                    let posi = ecef_to_geodetic(&r);
                    let at_pole = lat == -90.0 || lat == 90.0;
                    assert!((lat - posi[0] * R2D).abs() < 1e-7, "lat {lat} {lon} {h}");
                    assert!(
                        at_pole || (lon - posi[1] * R2D).abs() < 1e-7,
                        "lon {lat} {lon} {h}"
                    );
                    assert!((h - posi[2]).abs() < 1e-4, "h {lat} {lon} {h}");
                    count += 1;
                    h += 100.0;
                }
                lon += 5.0;
            }
            lat += 5.0;
        }
        assert_eq!(count, 37 * 72 * 101);
    }

    /// t_coord.c:62-87 utest3, `ecef2enu` part (lines 64-80); `enu2ecef` is out of scope.
    #[test]
    fn utest3_ecef_to_enu() {
        let pos1 = [0.000 * D2R, 0.000 * D2R, 0.0];
        let pos2 = [35.000 * D2R, 140.000 * D2R, 0.0];
        // lines 71-76: exact values
        assert_eq!(ecef_to_enu(&pos1, &[1.0, 0.0, 0.0]), [0.0, 0.0, 1.0]);
        assert_eq!(ecef_to_enu(&pos1, &[0.0, 1.0, 0.0]), [1.0, 0.0, 0.0]);
        assert_eq!(ecef_to_enu(&pos1, &[0.0, 0.0, 1.0]), [0.0, 1.0, 0.0]);
        // lines 77-80, tolerance 1E-6
        let e = ecef_to_enu(&pos2, &[0.3, 0.4, 0.5]);
        assert!((e[0] + 0.499254).abs() < 1e-6);
        assert!((e[1] - 0.393916).abs() < 1e-6);
        assert!((e[2] - 0.309152).abs() < 1e-6);
    }

    /// Outcome rule 3 (C: `src/rtkcmn.c:2132-2134`): the origin gives latitude -PI/2,
    /// longitude 0 and height -RE_WGS84.
    #[test]
    fn origin_gives_south_pole_and_minus_radius() {
        assert_eq!(
            ecef_to_geodetic(&[0.0, 0.0, 0.0]),
            [-FRAC_PI_2, 0.0, -RE_WGS84]
        );
    }

    /// Bad input must not panic and must not loop forever.
    #[test]
    fn not_finite_input_does_not_panic() {
        let bad = [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, f64::MAX];
        for &a in &bad {
            let _ = ecef_to_geodetic(&[a, a, a]);
            let _ = ecef_to_geodetic(&[1.0, 2.0, a]);
            let _ = geodetic_to_ecef(&[a, a, a]);
            let _ = enu_rotation(&[a, a, a]);
            let _ = ecef_to_enu(&[a, a, a], &[a, a, a]);
            let _ = covariance_to_enu(&[a, a, a], &[[a; 3]; 3]);
        }
    }

    /// Outcome rule 4: rows of the rotation matrix have norm 1 and are orthogonal.
    #[test]
    fn enu_rotation_is_orthonormal() {
        for pos in [
            [0.0, 0.0, 0.0],
            [35.0 * D2R, 140.0 * D2R, 0.0],
            [-80.0 * D2R, -170.0 * D2R, 5.0],
            [PI / 2.0, 1.0, 0.0],
        ] {
            let m = enu_rotation(&pos);
            for (i, ri) in m.iter().enumerate() {
                for (j, rj) in m.iter().enumerate() {
                    let d: f64 = ri.iter().zip(rj).map(|(a, b)| a * b).sum();
                    let want = if i == j { 1.0 } else { 0.0 };
                    assert!((d - want).abs() < 1e-15, "rows {i} {j} at {pos:?}");
                }
            }
        }
    }

    /// Outcome rule 4: at latitude 0 and longitude 0, east is ECEF y, north is ECEF z
    /// and up is ECEF x.
    #[test]
    fn enu_axes_at_origin_of_angles() {
        let m = enu_rotation(&[0.0, 0.0, 0.0]);
        assert_eq!(m[0], [0.0, 1.0, 0.0]);
        assert_eq!(m[1], [0.0, 0.0, 1.0]);
        assert_eq!(m[2], [1.0, 0.0, 0.0]);
    }

    /// Outcome rule 4: the covariance of the identity is the identity.
    #[test]
    fn covariance_of_identity_is_identity() {
        let id = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        for pos in [
            [35.0 * D2R, 140.0 * D2R, 0.0],
            [-80.0 * D2R, -170.0 * D2R, 0.0],
        ] {
            let q = covariance_to_enu(&pos, &id);
            for (i, (q_row, id_row)) in q.iter().zip(&id).enumerate() {
                for (j, (a, b)) in q_row.iter().zip(id_row).enumerate() {
                    assert!((a - b).abs() < 1e-15, "{i} {j}");
                }
            }
        }
    }

    /// Derived: at latitude 0 and longitude 0 the rows are (y, z, x), so
    /// `Q[i][j] = P[perm[i]][perm[j]]` with perm = (1, 2, 0). A matrix that is not
    /// symmetric shows a swap of row and column.
    #[test]
    fn covariance_index_convention() {
        let p = [[1.0, 2.0, 3.0], [4.0, 5.0, 6.0], [7.0, 8.0, 9.0]];
        let q = covariance_to_enu(&[0.0, 0.0, 0.0], &p);
        assert_eq!(q, [[5.0, 6.0, 4.0], [8.0, 9.0, 7.0], [2.0, 3.0, 1.0]]);
    }

    /// `covecef` is the inverse of `covenu` because `E` is orthonormal: three made-up
    /// symmetric matrices at three positions, relative error below 1e-12.
    #[test]
    fn covariance_to_ecef_inverts_covariance_to_enu() {
        let matrices: [[[f64; 3]; 3]; 3] = [
            [[4.0, 1.0, 0.5], [1.0, 3.0, -0.25], [0.5, -0.25, 2.0]],
            [[100.0, -20.0, 5.0], [-20.0, 50.0, 10.0], [5.0, 10.0, 25.0]],
            [
                [0.01, 0.002, -0.003],
                [0.002, 0.04, 0.001],
                [-0.003, 0.001, 0.09],
            ],
        ];
        let positions = [
            [35.0 * D2R, 140.0 * D2R, 0.0],
            [-80.0 * D2R, -170.0 * D2R, 1000.0],
            [10.0 * D2R, 30.0 * D2R, 0.0],
        ];
        for (m, p) in matrices.iter().zip(&positions) {
            let scale = m.iter().flatten().fold(0.0_f64, |a, x| a.max(x.abs()));
            let back = covariance_to_ecef(p, &covariance_to_enu(p, m));
            for (back_row, m_row) in back.iter().zip(m) {
                for (a, b) in back_row.iter().zip(m_row) {
                    assert!((a - b).abs() <= 1e-12 * scale, "{a} {b}");
                }
            }
        }
    }

    /// `covecef` at latitude 0 and longitude 0: `E` has the rows (y, z, x) (from
    /// `xyz2enu`, `src/rtkcmn.c:2159`), so `P[i][j] = sum E[a][i]*Q[a][b]*E[b][j]`
    /// gives `P[1][1] = Q[0][0]`, `P[1][2] = Q[0][1]`, `P[2][0] = Q[1][2]` and so on.
    /// Worked out by hand for a matrix that is not symmetric.
    #[test]
    fn covariance_to_ecef_at_origin_is_a_permutation() {
        let q = [[1.0, 2.0, 3.0], [4.0, 5.0, 6.0], [7.0, 8.0, 9.0]];
        let p = covariance_to_ecef(&[0.0, 0.0, 100.0], &q);
        assert_eq!(p, [[9.0, 7.0, 8.0], [3.0, 1.0, 2.0], [6.0, 4.0, 5.0]]);
    }

    /// Derived: `geodetic_to_ecef` at known points (equator on the prime meridian,
    /// and the pole: `b = a*(1-f)`).
    #[test]
    fn geodetic_to_ecef_known_points() {
        let r = geodetic_to_ecef(&[0.0, 0.0, 100.0]);
        assert!((r[0] - (RE_WGS84 + 100.0)).abs() < 1e-9 && r[1] == 0.0 && r[2] == 0.0);
        let r = geodetic_to_ecef(&[FRAC_PI_2, 0.0, 0.0]);
        // WGS84 semi-minor axis, NIMA TR8350.2: 6356752.3142 m
        assert!((r[2] - 6356752.3142).abs() < 1e-3);
    }

    /// The C loop of `ecef2pos` without a round limit (C: `src/rtkcmn.c:2124-2134`),
    /// written here as a derivation. Returns the position and the number of rounds.
    /// A cap of one million rounds only keeps the test itself from hanging.
    fn c_ecef2pos(r: &[f64; 3]) -> ([f64; 3], usize) {
        let e2 = FE_WGS84 * (2.0 - FE_WGS84);
        let r2 = r[0] * r[0] + r[1] * r[1];
        let (mut v, mut z, mut zk, mut rounds) = (RE_WGS84, r[2], 0.0_f64, 0);
        while (z - zk).abs() >= 1e-4 && rounds < 1_000_000 {
            zk = z;
            let sinp = z / (r2 + z * z).sqrt();
            v = RE_WGS84 / (1.0 - e2 * sinp * sinp).sqrt();
            z = r[2] + v * e2 * sinp;
            rounds += 1;
        }
        let lat = if r2 > 1e-12 {
            (z / r2.sqrt()).atan()
        } else if r[2] > 0.0 {
            PI / 2.0
        } else {
            -PI / 2.0
        };
        let lon = if r2 > 1e-12 { r[1].atan2(r[0]) } else { 0.0 };
        ([lat, lon, (r2 + z * z).sqrt() - v], rounds)
    }

    /// Known difference K6 (design, section 7): the limit `MAX_HEIGHT_ITER` of rounds.
    /// Points at the surface and at 60 km from the centre need fewer rounds than the
    /// limit, so the result is exactly the one of the C loop. The point
    /// `[43000, 0, 1]` is near the centre; C needs more rounds than the limit there
    /// and the result differs.
    #[test]
    fn k6_iteration_limit() {
        let same = [
            [-3.5173197701E+06, 4.1316679161E+06, 3.3412651227E+06], // t_coord.c:17
            [4.5e6, 3.0e6, 4.5e6],   // 7.04e6 m from the centre, 5 rounds
            [30000.0, 0.0, 51961.5], // 60.0 km from the centre
        ];
        for r in same {
            let (c, rounds) = c_ecef2pos(&r);
            assert!(
                rounds > 0 && rounds < MAX_HEIGHT_ITER,
                "{r:?}: {rounds} rounds"
            );
            assert_eq!(ecef_to_geodetic(&r), c, "{r:?}");
        }
        let r = [43000.0, 0.0, 1.0];
        let (c, rounds) = c_ecef2pos(&r);
        assert!(rounds > MAX_HEIGHT_ITER, "{rounds} rounds");
        let rust = ecef_to_geodetic(&r);
        assert!(rust.iter().all(|x| x.is_finite()));
        assert_ne!(rust[0], c[0]);
    }
}
