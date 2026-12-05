// Derived from RTKLIB-EX (commit 62d4677), Copyright (c) 2007-2020, T. Takasu. BSD 2-Clause license, see LICENSE.

//! The GLONASS broadcast ephemeris record, its orbit by numerical integration and its
//! clock.

use super::SatPosition;
use crate::math;
use crate::sat::Satellite;
use crate::time::Time;

/// Radius of the earth for the GLONASS orbit (m). C: `RE_GLO`, `src/ephemeris.c:80`.
const RE_GLO: f64 = 6378136.0;

/// Gravitational constant for the GLONASS orbit (m^3/s^2). C: `MU_GLO`,
/// `src/ephemeris.c:82`.
const MU_GLO: f64 = 3.9860044E14;

/// Second zonal harmonic of the geopotential. C: `J2_GLO`, `src/ephemeris.c:85`.
const J2_GLO: f64 = 1.0826257E-3;

/// Earth angular velocity for the GLONASS orbit (rad/s). C: `OMGE_GLO`,
/// `src/ephemeris.c:87`.
const OMGE_GLO: f64 = 7.292115E-5;

/// Standard deviation of the GLONASS broadcast ephemeris (m). C: `ERREPH_GLO`,
/// `src/ephemeris.c:94`.
const ERREPH_GLO: f64 = 5.0;

/// Step of the numerical integration (s). C: `TSTEP`, `src/ephemeris.c:95`.
const TSTEP: f64 = 60.0;

/// The integration of C stops when the time left is not above this value (s). C:
/// `fabs(t)>1E-9`, `src/ephemeris.c:376`.
const TIME_LEFT_END: f64 = 1E-9;

/// Largest number of integration steps that [`GlonassEphemeris::position`] takes. This
/// is a guard of this code: C has no limit (`src/ephemeris.c:376`), and a time far from
/// `toe` keeps it busy for a very long time. 100 000 steps are 6 000 000 s, about 69 days.
const MAX_STEPS: f64 = 100_000.0;

/// Number of iterations of the clock polynomial. C: `for (i=0;i<2;i++)`,
/// `src/ephemeris.c:341`.
const CLOCK_ITERATIONS: usize = 2;

/// A GLONASS broadcast ephemeris record.
///
/// This is the C type `geph_t` (`src/rtklib.h`), with the values that C
/// `decode_geph` (`src/rinex.c:1307-1365`) sets. Times are GPS time. Position is in m,
/// velocity in m/s and acceleration in m/s^2, in the frame of the broadcast message
/// (PZ-90). The fields have the values that `decode_geph` gives them: `toe` is the time
/// of clock of the message rounded to 15 minutes and converted from UTC to GPS time,
/// `tof` is the time of the message frame converted the same way, and `iode` is the
/// index of the 15 minute interval (Tb) of the day in UTC+3 h. A field that
/// only a message of RINEX 3.05 or later has is `None` for an older file; C then leaves
/// 0 in the field.
#[derive(Clone, Debug, PartialEq)]
pub struct GlonassEphemeris {
    /// Satellite.
    pub satellite: Satellite,
    /// Index of the 15 minute interval (Tb) of the day in UTC+3 h, as C `decode_geph`
    /// computes it (`src/rinex.c:1339`).
    pub iode: i32,
    /// Frequency channel number. A value above 128 is a negative channel with 256 added
    /// by some receivers; the decoder gives the channel itself.
    pub channel: i32,
    /// Satellite health of the message; 0 is healthy.
    pub svh: u32,
    /// Accuracy index of the message (RINEX 3.05 or later).
    pub sva: Option<i32>,
    /// Age of the operation information (days).
    pub age: i32,
    /// Status flags of the message (RINEX 3.05 or later).
    pub flags: Option<i32>,
    /// Time of ephemeris (GPS time).
    pub toe: Time,
    /// Time of the message frame (GPS time).
    pub tof: Time,
    /// Position at `toe` (m).
    pub position: [f64; 3],
    /// Velocity at `toe` (m/s).
    pub velocity: [f64; 3],
    /// Acceleration at `toe` (m/s^2), as broadcast.
    pub acceleration: [f64; 3],
    /// The value of C `geph->taun`: the clock bias of the satellite is `-taun + gamn * t`
    /// (s). It is the negative of the value that the message file holds.
    pub taun: f64,
    /// Relative frequency bias of the satellite clock.
    pub gamn: f64,
    /// Time difference between the L2 and the L1 signal (s; RINEX 3.05 or later).
    pub dtaun: Option<f64>,
}

/// The time derivative of the state `x` (position and velocity) of the orbit.
///
/// C: `deq`, `src/ephemeris.c:295-311`. The order of the operations is the one of C.
/// A position of length 0 gives a derivative of zeros, as in C (`src/ephemeris.c:299`).
fn deq(x: &[f64; 6], acc: &[f64; 3]) -> [f64; 6] {
    let r2 = x[0] * x[0] + x[1] * x[1] + x[2] * x[2];
    let r3 = r2 * math::sqrt(r2);
    let omg2 = OMGE_GLO * OMGE_GLO;
    if r2 <= 0.0 {
        return [0.0; 6];
    }
    // C comments: 3/2*J2*mu*Ae^2/r^5, 5*z^2/r^2 and -mu/r^3-a(1-b) (`src/ephemeris.c:304-306`).
    let a = 1.5 * J2_GLO * MU_GLO * (RE_GLO * RE_GLO) / r2 / r3;
    let b = 5.0 * x[2] * x[2] / r2;
    let c = -MU_GLO / r3 - a * (1.0 - b);
    [
        x[3],
        x[4],
        x[5],
        (c + omg2) * x[0] + 2.0 * OMGE_GLO * x[4] + acc[0],
        (c + omg2) * x[1] - 2.0 * OMGE_GLO * x[3] + acc[1],
        (c - 2.0 * a) * x[2] + acc[2],
    ]
}

/// The state `x` moved by `k * t / divisor`. C: the three loops of `glorbit` that build
/// `w` (`src/ephemeris.c:318-320`). A divisor of 1.0 leaves the value of `k * t` as it is.
fn moved(x: &[f64; 6], k: &[f64; 6], t: f64, divisor: f64) -> [f64; 6] {
    let mut w = *x;
    for (wi, ki) in w.iter_mut().zip(k) {
        *wi += ki * t / divisor;
    }
    w
}

/// One step `t` (s) of the fourth order Runge-Kutta method for the state `x`.
///
/// C: `glorbit`, `src/ephemeris.c:313-323`.
fn glorbit(t: f64, x: &mut [f64; 6], acc: &[f64; 3]) {
    let k1 = deq(x, acc);
    let k2 = deq(&moved(x, &k1, t, 2.0), acc);
    let k3 = deq(&moved(x, &k2, t, 2.0), acc);
    let k4 = deq(&moved(x, &k3, t, 1.0), acc);
    for (i, xi) in x.iter_mut().enumerate() {
        *xi += (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]) * t / 6.0;
    }
}

impl GlonassEphemeris {
    /// Satellite clock bias (s) at `time`, as C `geph2clk` (`src/ephemeris.c:331-347`)
    /// gives it. `time` is the time by the satellite clock (GPS time).
    ///
    /// The clock bias is `-taun + gamn * t`. Here `t` starts as `time - toe` and is
    /// replaced two times by `time - toe` minus the clock bias of the current `t`, as in
    /// C. There is no relativity term. A value that is not finite in `time` or in the clock
    /// terms gives
    /// a result that is not finite; the function does not panic.
    pub fn clock_bias(&self, time: Time) -> f64 {
        let ts = time - self.toe;
        let mut t = ts;
        for _ in 0..CLOCK_ITERATIONS {
            t = ts - (-self.taun + self.gamn * t);
        }
        -self.taun + self.gamn * t
    }

    /// Satellite position, clock bias and variance at `time` (GPS time).
    ///
    /// C: `geph2pos`, `src/ephemeris.c:358-383`. The position is found by numerical
    /// integration of the orbit from `toe` to `time` with the fourth order Runge-Kutta
    /// method (`glorbit`, `deq`). The step is 60 s, and the last step is the rest of the
    /// time; the integration goes back in time when `time` is before `toe`. The clock
    /// bias is `-taun + gamn * (time - toe)` (`src/ephemeris.c:369`), not the value of
    /// [`GlonassEphemeris::clock_bias`]. The variance is the square of 5 m
    /// (`src/ephemeris.c:382`).
    ///
    /// The orbit uses only `+`, `-`, `*`, `/` and `sqrt`.
    ///
    /// Difference from C, on purpose: C integrates until the time left is 1E-9 s or less,
    /// with no limit (`src/ephemeris.c:376`), so a time far from `toe` takes C very long
    /// and a time that is NaN gives the position of `toe` back. This function gives a
    /// position with NaN values when `time - toe` is not finite or needs more than 100 000
    /// steps (about 69 days), and it never panics. A position of the record that is
    /// NaN gives NaN values, as in C. A record with the position (0, 0, 0) keeps the
    /// state (`deq` gives zeros, `src/ephemeris.c:299-302`).
    pub fn position(&self, time: Time) -> SatPosition {
        let mut t = time - self.toe;
        let clock_bias = -self.taun + self.gamn * t;
        let mut x = [0.0; 6];
        x[..3].copy_from_slice(&self.position);
        x[3..].copy_from_slice(&self.velocity);
        // The comparison is false for NaN, so NaN gives the NaN position too.
        if t.abs() <= MAX_STEPS * TSTEP {
            let mut tt = if t < 0.0 { -TSTEP } else { TSTEP };
            while t.abs() > TIME_LEFT_END {
                if t.abs() < TSTEP {
                    tt = t;
                }
                glorbit(tt, &mut x, &self.acceleration);
                t -= tt;
            }
        } else {
            x[..3].fill(f64::NAN);
        }
        SatPosition {
            position: [x[0], x[1], x[2]],
            clock_bias,
            variance: ERREPH_GLO * ERREPH_GLO,
        }
    }
}
