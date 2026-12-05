// Derived from RTKLIB-EX (commit 62d4677), Copyright (c) 2007-2020, T. Takasu. BSD 2-Clause license, see LICENSE.

//! Receiver-satellite geometry: distance and look angles.
//!
//! A value that is not finite (NaN or infinity) in the input gives a result that is
//! not finite; no function panics.

use crate::consts::{CLIGHT, OMGE, RE_WGS84};
use crate::coord::{dot2, ecef_to_enu, norm};
use std::f64::consts::{FRAC_PI_2, TAU};

/// Smallest horizontal length squared of the unit vector for which the azimuth is
/// computed (otherwise the azimuth is 0). C: `1E-12`, `src/rtkcmn.c:3624`.
const MIN_HORIZONTAL_SQ: f64 = 1e-12;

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
            enu[0].atan2(enu[1])
        };
        if az < 0.0 {
            az += TAU;
        }
        el = enu[2].asin();
    }
    (az, el)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::consts::{CLIGHT, OMGE, RE_WGS84};
    use std::f64::consts::{FRAC_PI_2, PI};

    // No upstream test exists for `geodist` and `satazel`. The expected values are
    // derived in each test; end-to-end checks come with the SPP task (RR-10).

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
}
