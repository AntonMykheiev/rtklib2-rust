// Derived from RTKLIB-EX (commit 62d4677), Copyright (c) 2007-2020, T. Takasu. BSD 2-Clause license, see LICENSE.

//! Single point positioning (SPP) with GPS pseudoranges.
//!
//! The engine follows the C functions `pntpos`, `estpos`, `rescode` and `valsol`
//! (`src/pntpos.c`) for the default options of `rnx2rtkp` with the GPS system only:
//! the L1 pseudorange, the broadcast ionosphere model, the Saastamoinen troposphere
//! model and the broadcast ephemeris. Other systems, RAIM, the velocity estimate, the
//! SNR mask and code bias files are not ported.
//!
//! The states are the receiver position and the receiver clock (m). C estimates nine
//! states, four of them and five clock offsets of other systems; with GPS only the
//! offsets are tied by constraint rows that touch no other state, so the first four
//! states and their covariance are the same.
//!
//! The group delay of a satellite is the one of the first record of the satellite in
//! the navigation data, as in C (see
//! [`SatState::group_delay`](crate::ephemeris::SatState::group_delay)).
//!
//! Known difference from C: K10 (the covariance is kept as `f64`, see
//! [`Solution::covariance`]). The other differences are named at the items:
//! [`Spp::solve`] and [`dops`].
//!
//! ```
//! use rtklib2_core::ephemeris::Navigation;
//! use rtklib2_core::obs::ObsEpoch;
//! use rtklib2_core::spp::{Spp, SppOptions};
//! use rtklib2_core::time::Time;
//! use rtklib2_core::Error;
//!
//! // One solver for one run: it keeps the last position as the start of the next epoch.
//! let mut spp = Spp::new(SppOptions::default());
//! let nav = Navigation::new(Vec::new(), None);
//! let epoch = ObsEpoch {
//!     time: Time::from_calendar([2005.0, 4.0, 2.0, 0.0, 0.0, 0.0])?,
//!     satellites: Vec::new(),
//!     code_selection: None,
//! };
//! assert_eq!(spp.solve(&epoch, &nav), Err(Error::NoObservations));
//! # Ok::<(), Error>(())
//! ```

use crate::atmos::{Klobuchar, klobuchar_delay, saastamoinen_delay};
use crate::consts::{CLIGHT, FREQL1};
use crate::coord::{covariance_to_enu, ecef_to_geodetic, norm, sum_products};
use crate::ephemeris::{GroupDelay, Navigation, SatState};
use crate::error::Error;
use crate::geometry::{azimuth_elevation, dops, geometric_distance, invert4, sqrt_or_zero};
use crate::math;
use crate::obs::ObsEpoch;
use crate::sat::{Satellite, System};
use crate::signal::Code;
use crate::time::Time;
use alloc::vec::Vec;

/// Number of estimated states: the position and the receiver clock. C: `NX` is 9
/// (4 and five clock offsets of other systems), `src/pntpos.c:36`.
const NX: usize = 4;

/// Maximum number of iterations. C: `MAXITR`, `src/pntpos.c:40`.
const MAX_ITERATIONS: usize = 10;

/// The iteration has converged when the norm of the update is below this value (m).
/// C: `1E-4`, `src/pntpos.c:439`.
const CONVERGENCE_LIMIT: f64 = 1e-4;

/// Largest GDOP of a valid solution. C: `MAX_GDOP`, `src/pntpos.c:48`.
const MAX_GDOP: f64 = 30.0;

/// Standard deviation of the Saastamoinen model error (m). C: `ERR_SAAS`,
/// `src/pntpos.c:43`.
const ERR_SAAS: f64 = 0.3;

/// Error factor of the broadcast ionosphere model. C: `ERR_BRDCI`, `src/pntpos.c:44`.
const ERR_BRDCI: f64 = 0.5;

/// Standard deviation of the code bias (m). C: `ERR_CBIAS`, `src/pntpos.c:45`.
const ERR_CBIAS: f64 = 0.3;

/// Relative humidity of the Saastamoinen model. C: `REL_HUMI`, `src/pntpos.c:46`.
const REL_HUMI: f64 = 0.7;

/// Offset in the denominator of the troposphere variance. C: `0.1`,
/// `src/pntpos.c:263`.
const TROP_VAR_SIN_OFFSET: f64 = 0.1;

/// Smallest elevation for the measurement error: 5 degrees. C: `MIN_EL`,
/// `src/pntpos.c:47`.
const MIN_ELEVATION_DEG: f64 = 5.0;

/// Largest variance of a broadcast ephemeris that is used (m2): 300 m squared.
/// C: `MAX_VAR_EPH`, `src/rtkcmn.c:165`.
const MAX_VAR_EPH: f64 = 300.0 * 300.0;

/// Default elevation mask: 15 degrees. C: `prcopt_default.elmin`, `src/rtkcmn.c:207`.
const DEFAULT_ELEVATION_MASK_DEG: f64 = 15.0;

/// Constant term of the pseudorange error (m). C: `prcopt_default.err[1]`,
/// `src/rtkcmn.c:215`.
const ERR_BASE: f64 = 0.003;

/// Elevation term of the pseudorange error (m). C: `prcopt_default.err[2]`,
/// `src/rtkcmn.c:215`.
const ERR_ELEVATION: f64 = 0.003;

/// Code error ratio. C: `prcopt_default.eratio[0]`, `src/rtkcmn.c:214`.
const CODE_ERROR_RATIO: f64 = 300.0;

/// Error factor of GPS. C: `EFACT_GPS`, `src/rtklib.h:121`.
const ERROR_FACTOR_GPS: f64 = 1.0;

/// Options of the single point positioning.
///
/// The struct is `non_exhaustive`: start from [`SppOptions::default`] and set the
/// fields.
///
/// ```
/// use rtklib2_core::spp::SppOptions;
///
/// let mut options = SppOptions::default();
/// options.elevation_mask = 10.0_f64.to_radians();
/// ```
#[non_exhaustive]
#[derive(Clone, Debug, PartialEq)]
pub struct SppOptions {
    /// Elevation mask (rad): satellites below it are not used. Default: 15 degrees.
    pub elevation_mask: f64,
}

impl Default for SppOptions {
    /// The defaults of `rnx2rtkp`: an elevation mask of 15 degrees
    /// (C: `prcopt_default`, `src/rtkcmn.c:207`, `15.0*D2R`).
    fn default() -> SppOptions {
        SppOptions {
            elevation_mask: DEFAULT_ELEVATION_MASK_DEG.to_radians(),
        }
    }
}

/// The status of a solution. C: `SOLQ_FIX` and the next ones, `src/rtklib.h:408-414`.
#[non_exhaustive]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SolutionStatus {
    /// Fixed ambiguities.
    Fix,
    /// Float ambiguities.
    Float,
    /// SBAS corrections.
    Sbas,
    /// Differential GPS.
    Dgps,
    /// Single point positioning.
    Single,
    /// Precise point positioning.
    Ppp,
}

impl SolutionStatus {
    /// The quality number Q of the C library and of the `.pos` file: 1 for `Fix` to 6
    /// for `Ppp`. C: `SOLQ_FIX` to `SOLQ_PPP`, `src/rtklib.h:409-414`.
    pub fn q(self) -> u8 {
        match self {
            SolutionStatus::Fix => 1,
            SolutionStatus::Float => 2,
            SolutionStatus::Sbas => 3,
            SolutionStatus::Dgps => 4,
            SolutionStatus::Single => 5,
            SolutionStatus::Ppp => 6,
        }
    }
}

/// A position solution of one epoch.
#[derive(Clone, Debug, PartialEq)]
pub struct Solution {
    /// Time of the solution: the observation time minus the receiver clock bias.
    pub time: Time,
    /// Receiver position in ECEF (m).
    pub position: [f64; 3],
    /// Covariance of the position in ECEF (m2). Row and column order: x, y, z.
    ///
    /// Known difference K10 from C: C stores the covariance as `float`
    /// (`src/pntpos.c:451-454`); this field is `f64`.
    pub covariance: [[f64; 3]; 3],
    /// Receiver clock bias (s).
    pub clock_bias: f64,
    /// The status of the solution.
    pub status: SolutionStatus,
    /// Number of satellites that the solution used.
    pub satellites: usize,
    /// Age of the differential correction (s); `None` for single point positioning
    /// (C prints 0).
    pub age: Option<f64>,
    /// Ambiguity ratio; `None` for single point positioning (C prints 0).
    pub ratio: Option<f64>,
}

/// The standard deviations of a solution in the local frame as the `.pos` file of
/// RTKLIB prints them, from [`Solution::enu_deviations`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EnuDeviations {
    /// Standard deviation of the north position (m).
    pub north: f64,
    /// Standard deviation of the east position (m).
    pub east: f64,
    /// Standard deviation of the up position (m).
    pub up: f64,
    /// Signed root of the north-east covariance (m).
    pub north_east: f64,
    /// Signed root of the east-up covariance (m).
    pub east_up: f64,
    /// Signed root of the up-north covariance (m).
    pub up_north: f64,
}

/// Signed square root: the root of the absolute value with the sign of the number.
/// C: `sqvar`, `src/solution.c:132`.
fn signed_sqrt(covar: f64) -> f64 {
    if covar < 0.0 {
        -math::sqrt(-covar)
    } else {
        math::sqrt(covar)
    }
}

impl Solution {
    /// The six values of the `.pos` file of RTKLIB (columns `sdn`, `sde`, `sdu`,
    /// `sdne`, `sdeu`, `sdun`) in the local frame of the solution position.
    ///
    /// C: `outpos`, `src/solution.c:1234-1268`, called by `outsols`. The covariance is
    /// turned to east, north, up at the geodetic position of the solution
    /// ([`covariance_to_enu`]). The three standard deviations are the root of a
    /// diagonal element, 0.0 for a negative number or NaN (macro `SQRT`,
    /// `src/solution.c:63`). The other three are the signed roots (`sqvar`,
    /// `src/solution.c:132`) of the elements `Q[1]`, `Q[2]` and `Q[5]` of the C matrix
    /// `Q` (column by column), that is north-east, up-east and up-north.
    pub fn enu_deviations(&self) -> EnuDeviations {
        let pos = ecef_to_geodetic(&self.position);
        let q = covariance_to_enu(&pos, &self.covariance);
        EnuDeviations {
            north: sqrt_or_zero(q[1][1]),
            east: sqrt_or_zero(q[0][0]),
            up: sqrt_or_zero(q[2][2]),
            north_east: signed_sqrt(q[1][0]),
            east_up: signed_sqrt(q[2][0]),
            up_north: signed_sqrt(q[2][1]),
        }
    }
}

/// A single point positioning engine. It keeps the position of the last converged
/// epoch, which is the start of the next epoch (C: `sol->rr`, `src/pntpos.c:413`).
///
/// Use one value for one run over the epochs in time order. The value holds no
/// global state; two values can run in two threads.
///
/// ```
/// use rtklib2_core::spp::{Spp, SppOptions};
///
/// let spp = Spp::new(SppOptions::default());
/// let _copy = spp.clone();
/// ```
#[derive(Clone, Debug)]
pub struct Spp {
    options: SppOptions,
    position: [f64; 3],
}

/// One GPS record of an epoch, with the data that `satposs` and `prange` give.
struct SatData {
    satellite: Satellite,
    /// `None`: no pseudorange or no ephemeris (C: `rs` is 0, the satellite is skipped
    /// by `geodist`).
    state: Option<SatState>,
    /// Code and pseudorange of the first frequency (C: `code[0]` and `P[0]`).
    observation: Option<(Code, f64)>,
}

/// One row of the least squares problem, from [`rescode`].
struct Row {
    /// Residual (m).
    v: f64,
    /// Design matrix row.
    h: [f64; NX],
    /// Variance of the residual (m2).
    var: f64,
}

/// Square. C: `SQR`, `src/pntpos.c:30`.
fn sqr(x: f64) -> f64 {
    x * x
}

/// Variance of the pseudorange error from the elevation (m2).
///
/// C: `varerr`, `src/pntpos.c:51-76`, for GPS with the default options. An elevation
/// below 5 degrees counts as 5 degrees. Note `/sin(el)`: C does not divide by the
/// square of the sine (`src/pntpos.c:66`).
fn pseudorange_variance(elevation: f64) -> f64 {
    let min_el = MIN_ELEVATION_DEG.to_radians();
    let mut el = elevation;
    if el < min_el {
        el = min_el;
    }
    let mut varr = sqr(ERR_BASE) + sqr(ERR_ELEVATION) / math::sin(el);
    varr *= sqr(CODE_ERROR_RATIO);
    sqr(ERROR_FACTOR_GPS) * varr
}

/// Tests if the satellite is excluded: health is not 0, or the variance of the
/// ephemeris is above the limit. C: `satexclude`, `src/rtkcmn.c:531` (the part for GPS
/// without the lists of the options).
fn is_excluded(state: &SatState) -> bool {
    state.health != 0 || state.variance > MAX_VAR_EPH
}

/// The group delay (s) that this engine takes from a state: the TGD of a GPS satellite.
///
/// C: `prange` takes `tgd[0]` for GPS, `src/pntpos.c:164-167`. The other systems are not
/// part of this engine yet, so any other kind of delay gives 0.0.
fn gps_group_delay(group_delay: GroupDelay) -> f64 {
    if let GroupDelay::Tgd(delay) = group_delay {
        delay
    } else {
        0.0
    }
}

/// The rows of one iteration and the look angles of the used satellites.
///
/// C: `rescode`, `src/pntpos.c:277-369`, for GPS only. `x` is the state (the
/// position and the receiver clock in m). `time` is the observation time. In the
/// iteration 0 the atmosphere terms and their variances are 0 (C: `iter>0`,
/// `src/pntpos.c:313`). The constraint rows of C (`src/pntpos.c:362-367`) are not
/// built: they only fix the states of other systems.
fn rescode(
    iteration: usize,
    sats: &[SatData],
    x: &[f64; NX],
    time: Time,
    klobuchar: Option<&Klobuchar>,
    elevation_mask: f64,
) -> (Vec<Row>, Vec<(f64, f64)>) {
    let rr = [x[0], x[1], x[2]];
    let dtr = x[3];
    let pos = ecef_to_geodetic(&rr);
    let mut rows = Vec::new();
    let mut azels = Vec::new();
    let mut i = 0;
    while i < sats.len() {
        let sat = &sats[i];
        // Reject duplicated observation data: when the next record has the same
        // satellite, both are skipped (C: `i++` and the loop `i++`, `src/pntpos.c:300`).
        if sats
            .get(i + 1)
            .is_some_and(|next| next.satellite == sat.satellite)
        {
            i += 2;
            continue;
        }
        i += 1;
        let Some(state) = &sat.state else {
            continue;
        };
        if is_excluded(state) {
            continue;
        }
        // geometric distance and elevation mask
        let Some((r, e)) = geometric_distance(&state.position, &rr) else {
            continue;
        };
        if r <= 0.0 {
            continue;
        }
        let (az, el) = azimuth_elevation(&pos, &e);
        if el < elevation_mask {
            continue;
        }
        let (mut dion, mut dtrp, mut vion, mut vtrp) = (0.0, 0.0, 0.0, 0.0);
        if iteration > 0 {
            // ionospheric correction, `ionocorr` with the broadcast model
            // (`src/pntpos.c:231-234`), scaled to the frequency of the code
            dion = klobuchar_delay(time, klobuchar, &pos, az, el);
            vion = sqr(dion * ERR_BRDCI);
            let Some(freq) = sat
                .observation
                .and_then(|(code, _)| code.frequency(System::Gps))
            else {
                continue;
            };
            dion *= sqr(FREQL1 / freq);
            vion *= sqr(sqr(FREQL1 / freq));
            // tropospheric correction, `tropcorr` (`src/pntpos.c:261-264`)
            dtrp = saastamoinen_delay(&pos, el, REL_HUMI);
            vtrp = sqr(ERR_SAAS / (math::sin(el) + TROP_VAR_SIN_OFFSET));
        }
        // pseudorange with the group delay (C: `prange`, `src/pntpos.c:110-191`)
        let Some((_, pr)) = sat.observation else {
            continue;
        };
        if pr == 0.0 {
            continue;
        }
        let p = pr - gps_group_delay(state.group_delay) * CLIGHT;
        if p == 0.0 {
            continue;
        }
        let vmeas = sqr(ERR_CBIAS);
        let v = p - (r + dtr - CLIGHT * state.clock_bias + dion + dtrp);
        let mut var = state.variance + vmeas + vion + vtrp;
        var += pseudorange_variance(el);
        rows.push(Row {
            v,
            h: [-e[0], -e[1], -e[2], 1.0],
            var,
        });
        azels.push((az, el));
    }
    (rows, azels)
}

impl Spp {
    /// Makes an engine. The start position is (0, 0, 0), as in C.
    pub fn new(options: SppOptions) -> Spp {
        Spp {
            options,
            position: [0.0; 3],
        }
    }

    /// Computes the position of one epoch from the L1 pseudoranges of the GPS
    /// satellites.
    ///
    /// C: `pntpos`, `src/pntpos.c:646`, with `estpos` (line 401), `rescode` and
    /// `valsol` (371). Satellites of other systems are skipped. The satellite states
    /// come from [`Navigation::satellite_state`] at the observation time with the first
    /// pseudorange (C: `satposs`, `src/ephemeris.c:781`).
    ///
    /// The iteration starts at the position of the last converged epoch (0 at the
    /// start). It ends with the update below 1e-4 m, after at most 10 iterations. At
    /// convergence the engine position is set before the geometry is checked, so a
    /// solution with a bad geometry still moves the start of the next epoch (C:
    /// `src/pntpos.c:450`).
    ///
    /// Errors: [`Error::NoObservations`] when no record of the epoch belongs to GPS
    /// (C: `n<=0`, `src/pntpos.c:659`); [`Error::TooFewSatellites`] when an iteration
    /// has fewer than 4 usable satellites (C: `nv<NX`, `src/pntpos.c:421`);
    /// [`Error::SingularMatrix`] (C: `lsq error`, line 432); [`Error::NotConverged`]
    /// (C: line 466); [`Error::BadGeometry`] when the GDOP of the used satellites is
    /// not above 0 or is above 30 (C: `valsol`, `src/pntpos.c:393-397`).
    ///
    /// The engine uses only GPS satellites in this version and takes the group delay
    /// `GroupDelay::Tgd` of the first record of the satellite; when the first record of
    /// the satellite has another kind of group delay, the satellite gets no group delay
    /// correction. A later version adds the other systems.
    ///
    /// Differences from C, besides K10:
    ///
    /// * C reads only the first 96 observations (`MAXOBS`, `src/pntpos.c:293`); this
    ///   function has no limit.
    /// * The chi-square test of `valsol` (`src/pntpos.c:382-385`) only writes a warning
    ///   in C and is not ported.
    /// * The 4 states are solved with an LU decomposition of `nalgebra` (partial
    ///   pivoting) in place of the LU of C `matinv`; the last bits can differ.
    ///   A normal matrix or an inverse with a value that is not finite gives
    ///   [`Error::SingularMatrix`].
    /// * The velocity estimate `estvel` (`src/pntpos.c:694`) is not ported.
    ///
    /// The satellites are taken in the order of `epoch.satellites`. C sorts the
    /// observations by time and satellite and removes duplicates before `pntpos`
    /// (`sortobs`, `src/rtkcmn.c:3110`, called by `readobsnav` in `src/postpos.c:782`); the
    /// RINEX reader of `rtklib2-formats` gives epochs in that order. The duplicate rule
    /// of `rescode` only sees records that stand side by side.
    ///
    /// Input that is not finite (NaN or infinity in a pseudorange or an ephemeris
    /// value) never panics; the epoch gives an error.
    pub fn solve(&mut self, epoch: &ObsEpoch, nav: &Navigation) -> Result<Solution, Error> {
        let mut sats = Vec::new();
        for obs in &epoch.satellites {
            if obs.satellite.system() != System::Gps {
                continue;
            }
            let state = obs
                .first_pseudorange()
                .and_then(|pr| nav.satellite_state(obs.satellite, epoch.time, pr));
            sats.push(SatData {
                satellite: obs.satellite,
                state,
                observation: obs.best_pseudorange(0),
            });
        }
        if sats.is_empty() {
            return Err(Error::NoObservations);
        }
        let mut x = [self.position[0], self.position[1], self.position[2], 0.0];
        for iteration in 0..MAX_ITERATIONS {
            let (rows, azels) = rescode(
                iteration,
                &sats,
                &x,
                epoch.time,
                nav.klobuchar(),
                self.options.elevation_mask,
            );
            if rows.len() < NX {
                return Err(Error::TooFewSatellites { used: rows.len() });
            }
            // weight by the standard deviation (C: `src/pntpos.c:427-430`)
            let weighted: Vec<([f64; NX], f64)> = rows
                .iter()
                .map(|row| {
                    let sig = math::sqrt(row.var);
                    (row.h.map(|h| h / sig), row.v / sig)
                })
                .collect();
            // least squares by the normal equation (C: `lsq`, `src/rtkcmn.c:1428`)
            let mut ay = [0.0; NX];
            for (i, out) in ay.iter_mut().enumerate() {
                *out = sum_products(weighted.iter().map(|(h, v)| h[i] * v));
            }
            let mut normal = [[0.0; NX]; NX];
            for (i, normal_row) in normal.iter_mut().enumerate() {
                for (j, out) in normal_row.iter_mut().enumerate() {
                    *out = sum_products(weighted.iter().map(|(h, _)| h[i] * h[j]));
                }
            }
            let q = invert4(&normal)
                .filter(|q| q.iter().flatten().all(|value| value.is_finite()))
                .ok_or(Error::SingularMatrix)?;
            let mut dx = [0.0; NX];
            for (out, q_row) in dx.iter_mut().zip(&q) {
                *out = sum_products(q_row.iter().zip(&ay).map(|(a, b)| a * b));
            }
            for (value, update) in x.iter_mut().zip(&dx) {
                *value += update;
            }
            if norm(&dx) < CONVERGENCE_LIMIT {
                // C sets the position before it validates the solution (`src/pntpos.c:450`).
                self.position = [x[0], x[1], x[2]];
                let gdop = dops(&azels, self.options.elevation_mask).map(|d| d.gdop);
                match gdop {
                    Some(g) if g > 0.0 && g <= MAX_GDOP => {}
                    _ => return Err(Error::BadGeometry { gdop }),
                }
                return Ok(Solution {
                    time: epoch.time + (-x[3] / CLIGHT),
                    position: self.position,
                    // C: `qr[3]=Q[1]`, `qr[4]=Q[2+NX]`, `qr[5]=Q[2]`, `src/pntpos.c:451-454`.
                    covariance: [
                        [q[0][0], q[1][0], q[2][0]],
                        [q[1][0], q[1][1], q[2][1]],
                        [q[2][0], q[2][1], q[2][2]],
                    ],
                    clock_bias: x[3] / CLIGHT,
                    status: SolutionStatus::Single,
                    satellites: rows.len(),
                    age: None,
                    ratio: None,
                });
            }
        }
        Err(Error::NotConverged)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::coord::geodetic_to_ecef;
    use crate::obs::{SatObs, SignalObs};
    use core::f64::consts::PI;

    // Source of the rules: `src/pntpos.c` (functions `varerr`, `rescode`, `estpos`,
    // `valsol`, `prange`), `src/rtkcmn.c` (`satexclude`, `prcopt_default`) and
    // `src/solution.c` (`outpos`, `sqvar`), at the reference commit; the C line is
    // named at each test. The C chain behind a solution of the program is `rtkpos`,
    // `pntpos`, `satposs`, `estpos`, `rescode`, `valsol` and `outsols`; the end-to-end
    // values are in `crates/rtklib2-formats/tests/spp_reference.rs`.
    // The inputs of the tests are made-up numbers; each expected value is worked out
    // from the C formula in the comment.

    fn epoch_time() -> Time {
        Time::from_gps_week(1316, 518400.0).unwrap()
    }

    fn healthy_state(position: [f64; 3]) -> SatState {
        SatState {
            transmit_time: epoch_time(),
            position,
            velocity: [0.0; 3],
            clock_bias: 0.0,
            clock_drift: 0.0,
            variance: 5.76,
            health: 0,
            group_delay: GroupDelay::Tgd(0.0),
        }
    }

    fn sat_data(prn: u8, state: Option<SatState>, pr: Option<f64>) -> SatData {
        SatData {
            satellite: Satellite::new(System::Gps, prn).unwrap(),
            state,
            observation: pr.map(|p| (Code::L1C, p)),
        }
    }

    /// The receiver of the tests (geodetic 35 N, 139 E, 70 m) and a satellite that is
    /// 20200 km above the point `(lat, lon)`.
    fn receiver() -> [f64; 3] {
        geodetic_to_ecef(&[35f64.to_radians(), 139f64.to_radians(), 70.0])
    }

    fn satellite_above(lat_deg: f64, lon_deg: f64) -> [f64; 3] {
        geodetic_to_ecef(&[lat_deg.to_radians(), lon_deg.to_radians(), 20_200_000.0])
    }

    /// The residual and the look angles of the satellite as C computes them in one
    /// `rescode` pass; `pos` is the geodetic position of the receiver.
    fn look(rr: &[f64; 3], rs: &[f64; 3]) -> (f64, f64, f64, f64) {
        let (r, e) = geometric_distance(rs, rr).unwrap();
        let pos = ecef_to_geodetic(rr);
        let (az, el) = azimuth_elevation(&pos, &e);
        (r, az, el, e[0])
    }

    const MASK: f64 = 15.0 * (PI / 180.0);

    fn one_row(iteration: usize, sat: SatData, rr: [f64; 3], dtr: f64, time: Time) -> Vec<Row> {
        let x = [rr[0], rr[1], rr[2], dtr];
        rescode(iteration, &[sat], &x, time, None, MASK).0
    }

    /// C `varerr` (`src/pntpos.c:66`): `err[1]^2 + err[2]^2/sin(el)`, then `* eratio^2`.
    /// At 30 degrees: (9e-6 + 9e-6/0.5) * 90000 = 2.43. A division by `sin(el)^2`
    /// would give (9e-6 + 9e-6/0.25) * 90000 = 4.05.
    #[test]
    fn variance_divides_by_the_sine_not_its_square() {
        let v = pseudorange_variance(30f64.to_radians());
        assert!((v - 2.43).abs() < 1e-9, "{v}");
        assert!((v - 4.05).abs() > 1.0);
    }

    /// C `varerr` (`src/pntpos.c:64`): an elevation below 5 degrees counts as 5
    /// degrees. At 5 degrees: (9e-6 + 9e-6/sin 5deg) * 90000. A value of 6 degrees
    /// differs, so the clip is not applied to every elevation.
    #[test]
    fn variance_uses_at_least_five_degrees() {
        let at_five = pseudorange_variance(5f64.to_radians());
        let expected = (9e-6 + 9e-6 / 5f64.to_radians().sin()) * 90000.0;
        assert!((at_five - expected).abs() < 1e-9);
        assert_eq!(pseudorange_variance(2f64.to_radians()), at_five);
        assert_eq!(pseudorange_variance(-1.0), at_five);
        assert!(pseudorange_variance(6f64.to_radians()) < at_five);
        assert!(pseudorange_variance(f64::NAN).is_nan());
    }

    /// Iteration 0: no atmosphere (C `iter>0`, `src/pntpos.c:313`). The residual is
    /// `P - (r + dtr - CLIGHT*dts)` and the variance is `vare + 0.3^2 + varerr`
    /// (`src/pntpos.c:335` and `:356-357`). The clock bias and the receiver clock are
    /// set so that a mistake in a sign or in `CLIGHT` shows.
    #[test]
    fn iteration_zero_has_no_atmosphere() {
        let rr = receiver();
        let rs = satellite_above(37.0, 140.0);
        let (r, _, el, _) = look(&rr, &rs);
        let mut state = healthy_state(rs);
        state.clock_bias = 1e-4; // 29979 m
        let pr = 21_000_000.0;
        let rows = one_row(
            0,
            sat_data(3, Some(state), Some(pr)),
            rr,
            1000.0,
            epoch_time(),
        );
        assert_eq!(rows.len(), 1);
        let expected_v = pr - (r + 1000.0 - CLIGHT * 1e-4);
        assert_eq!(rows[0].v, expected_v);
        let expected_var = 5.76 + 0.09 + pseudorange_variance(el);
        assert_eq!(rows[0].var, expected_var);
        // the design row is [-e, 1]
        let (_, e) = geometric_distance(&rs, &rr).unwrap();
        assert_eq!(rows[0].h, [-e[0], -e[1], -e[2], 1.0]);
    }

    /// Iteration 1: the Klobuchar delay `dion` and the Saastamoinen delay `dtrp` enter
    /// the residual, and `(0.5*dion)^2` and `(0.3/(sin(el)+0.1))^2` enter the variance
    /// (`src/pntpos.c:231-234`, `:261-264`, `:323-324`, `:335`, `:356-357`). The
    /// satellite is above the receiver at 40 degrees elevation, so `sin(el)` and its
    /// square differ.
    #[test]
    fn later_iterations_add_the_atmosphere_and_its_variances() {
        let rr = receiver();
        let rs = satellite_above(70.0, 139.0);
        let (r, az, el, _) = look(&rr, &rs);
        assert!(el > 30f64.to_radians() && el < 60f64.to_radians());
        let pos = ecef_to_geodetic(&rr);
        let dion = klobuchar_delay(epoch_time(), None, &pos, az, el);
        let dtrp = saastamoinen_delay(&pos, el, 0.7);
        assert!(dion > 1.0 && dtrp > 1.0);
        let pr = 21_000_000.0;
        let state = healthy_state(rs);
        let rows = one_row(
            1,
            sat_data(3, Some(state), Some(pr)),
            rr,
            10.0,
            epoch_time(),
        );
        assert_eq!(rows.len(), 1);
        assert_eq!(rows[0].v, pr - (r + 10.0 - CLIGHT * 0.0 + dion + dtrp));
        let vion = (dion * 0.5) * (dion * 0.5);
        let vtrp = (0.3 / (el.sin() + 0.1)) * (0.3 / (el.sin() + 0.1));
        assert_eq!(
            rows[0].var,
            5.76 + 0.09 + vion + vtrp + pseudorange_variance(el)
        );
        // The values with `sin(el)^2` or without the 0.1 are far from the right one.
        let wrong = 5.76 + 0.09 + vion + (0.3 / (el.sin() * el.sin() + 0.1)).powi(2);
        assert!((rows[0].var - wrong).abs() > 1e-3);
    }

    /// The ionosphere term uses the time that the caller passes (C: `obs[i].time`,
    /// `src/pntpos.c:295` and `:318`, the observation time, not the transmission
    /// time). Two times 6 hours apart give two delays; the difference of the
    /// residuals is the difference of the Klobuchar delays.
    #[test]
    fn ionosphere_uses_the_given_time() {
        let rr = receiver();
        let rs = satellite_above(70.0, 139.0);
        let (_, az, el, _) = look(&rr, &rs);
        let pos = ecef_to_geodetic(&rr);
        let t1 = epoch_time();
        let t2 = t1 + 21600.0;
        let d1 = klobuchar_delay(t1, None, &pos, az, el);
        let d2 = klobuchar_delay(t2, None, &pos, az, el);
        assert!((d1 - d2).abs() > 0.5);
        let state = healthy_state(rs);
        let a = one_row(1, sat_data(3, Some(state), Some(2.1e7)), rr, 0.0, t1);
        let b = one_row(1, sat_data(3, Some(state), Some(2.1e7)), rr, 0.0, t2);
        assert!(((a[0].v - b[0].v) - (d2 - d1)).abs() < 1e-9);
    }

    /// C `satazel(...)<opt->elmin` (`src/pntpos.c:311`): a satellite whose elevation is
    /// below the mask is skipped; exactly at the mask it is used. Also, from the start
    /// position (0, 0, 0) every satellite has the elevation PI/2, so none is skipped
    /// in the first iteration of the first epoch (`satazel`, `src/rtkcmn.c:3620`).
    #[test]
    fn mask_uses_the_elevation_of_the_current_position() {
        let rr = receiver();
        let rs = satellite_above(35.0, 150.0);
        let (_, _, el, _) = look(&rr, &rs);
        let state = healthy_state(rs);
        let x = [rr[0], rr[1], rr[2], 0.0];
        let sat = || sat_data(3, Some(state), Some(2.1e7));
        let run =
            |mask: f64, x: &[f64; 4]| rescode(0, &[sat()], x, epoch_time(), None, mask).0.len();
        assert_eq!(run(el, &x), 1);
        assert_eq!(run(f64::from_bits(el.to_bits() + 1), &x), 0);
        // from the origin: no mask applies
        assert_eq!(run(el, &[0.0; 4]), 1);
        assert_eq!(run(1.5, &[0.0; 4]), 1);
    }

    /// C `satexclude` (`src/rtkcmn.c:548-554`): health not 0, or a variance above
    /// 300^2. A variance of exactly 300^2 is used.
    #[test]
    fn unhealthy_and_inaccurate_satellites_are_excluded() {
        let rr = receiver();
        let rs = satellite_above(37.0, 140.0);
        let count = |state: SatState| {
            one_row(
                0,
                sat_data(3, Some(state), Some(2.1e7)),
                rr,
                0.0,
                epoch_time(),
            )
            .len()
        };
        assert_eq!(count(healthy_state(rs)), 1);
        let mut s = healthy_state(rs);
        s.health = 1;
        assert_eq!(count(s), 0);
        s.health = 0;
        s.variance = 90000.0;
        assert_eq!(count(s), 1);
        s.variance = 90000.0 + 1e-9;
        assert_eq!(count(s), 0);
    }

    /// C `prange` (`src/pntpos.c:165-166`): the pseudorange is `P1 - TGD*CLIGHT`; the
    /// group delay is not part of the satellite clock term. A TGD of 1e-8 s changes the
    /// residual by -2.99792458 m.
    #[test]
    fn group_delay_reduces_the_pseudorange() {
        let rr = receiver();
        let rs = satellite_above(37.0, 140.0);
        let row = |delay: f64| {
            let mut s = healthy_state(rs);
            s.group_delay = GroupDelay::Tgd(delay);
            one_row(0, sat_data(3, Some(s), Some(2.1e7)), rr, 0.0, epoch_time())[0].v
        };
        let diff = row(1e-8) - row(0.0);
        assert!((diff + 2.99792458).abs() < 1e-6, "{diff}");
    }

    /// C `prange` (`src/pntpos.c:123`) and `rescode` (`:332`): a pseudorange of 0 and a
    /// corrected pseudorange of 0 skip the satellite; so does a satellite without a
    /// state or without an observation.
    #[test]
    fn missing_or_zero_pseudorange_skips_the_satellite() {
        let rr = receiver();
        let rs = satellite_above(37.0, 140.0);
        let state = healthy_state(rs);
        let count = |sat: SatData| one_row(0, sat, rr, 0.0, epoch_time()).len();
        assert_eq!(count(sat_data(3, Some(state), Some(2.1e7))), 1);
        assert_eq!(count(sat_data(3, Some(state), Some(0.0))), 0);
        assert_eq!(count(sat_data(3, Some(state), None)), 0);
        assert_eq!(count(sat_data(3, None, Some(2.1e7))), 0);
        // P1 - TGD*CLIGHT == 0
        let mut s = state;
        s.group_delay = GroupDelay::Tgd(1.0 / CLIGHT);
        assert_eq!(count(sat_data(3, Some(s), Some(1.0))), 0);
        // P1 == 0 is tested before the correction (line 123): with a group delay the
        // corrected value is not 0, and the satellite is still skipped
        assert_eq!(count(sat_data(3, Some(s), Some(0.0))), 0);
    }

    /// C `rescode` (`src/pntpos.c:321`): in the iterations after 0 a code without a
    /// frequency (here `L7Q`, which has none for GPS) skips the satellite; in
    /// iteration 0 it is used because the frequency is not read there.
    #[test]
    fn code_without_frequency_is_skipped_after_iteration_zero() {
        let rr = receiver();
        let rs = satellite_above(37.0, 140.0);
        let make = || SatData {
            satellite: Satellite::new(System::Gps, 3).unwrap(),
            state: Some(healthy_state(rs)),
            observation: Some((Code::L7Q, 2.1e7)),
        };
        assert_eq!(one_row(0, make(), rr, 0.0, epoch_time()).len(), 1);
        assert_eq!(one_row(1, make(), rr, 0.0, epoch_time()).len(), 0);
    }

    /// C `rescode` (`src/pntpos.c:300-305`): when the next record has the same
    /// satellite, both records are skipped; two equal records that do not stand
    /// side by side are both used.
    #[test]
    fn adjacent_duplicate_records_are_both_skipped() {
        let rr = receiver();
        let state = healthy_state(satellite_above(37.0, 140.0));
        let other = healthy_state(satellite_above(40.0, 130.0));
        let x = [rr[0], rr[1], rr[2], 0.0];
        let count = |sats: &[SatData]| rescode(0, sats, &x, epoch_time(), None, MASK).0.len();
        let g3 = || sat_data(3, Some(state), Some(2.1e7));
        let g5 = || sat_data(5, Some(other), Some(2.2e7));
        assert_eq!(count(&[g3(), g5()]), 2);
        assert_eq!(count(&[g3(), g3(), g5()]), 1);
        assert_eq!(count(&[g5(), g3(), g3()]), 1);
        // three equal records: the first two are skipped, the third is used
        assert_eq!(count(&[g3(), g3(), g3()]), 1);
        // not side by side: both are used
        assert_eq!(count(&[g3(), g5(), g3()]), 3);
    }

    /// C: `n<=0` gives "no observation data" (`src/pntpos.c:659`). An epoch with only
    /// satellites of another system has no record of the used system.
    #[test]
    fn epoch_without_gps_records_has_no_observations() {
        let nav = Navigation::new(Vec::new(), None);
        let mut spp = Spp::new(SppOptions::default());
        let mut epoch = ObsEpoch {
            time: epoch_time(),
            satellites: Vec::new(),
            code_selection: None,
        };
        assert_eq!(spp.solve(&epoch, &nav), Err(Error::NoObservations));
        epoch.satellites.push(SatObs {
            satellite: Satellite::new(System::Galileo, 1).unwrap(),
            signals: vec![SignalObs {
                code: Code::L1C,
                pseudorange: Some(2.1e7),
                phase: None,
                doppler: None,
                snr: None,
                lli: 0,
            }],
        });
        assert_eq!(spp.solve(&epoch, &nav), Err(Error::NoObservations));
    }

    /// C: `nv<NX` gives "lack of valid sats" (`src/pntpos.c:421`). Satellites without an
    /// ephemeris are counted as not used: `used` is 0 here.
    #[test]
    fn satellites_without_ephemeris_are_not_used() {
        let nav = Navigation::new(Vec::new(), None);
        let mut spp = Spp::new(SppOptions::default());
        let signal = SignalObs {
            code: Code::L1C,
            pseudorange: Some(2.1e7),
            phase: None,
            doppler: None,
            snr: None,
            lli: 0,
        };
        let epoch = ObsEpoch {
            time: epoch_time(),
            satellites: (1..=5)
                .map(|prn| SatObs {
                    satellite: Satellite::new(System::Gps, prn).unwrap(),
                    signals: vec![signal.clone()],
                })
                .collect(),
            code_selection: None,
        };
        assert_eq!(
            spp.solve(&epoch, &nav),
            Err(Error::TooFewSatellites { used: 0 })
        );
    }

    /// Outcome rule 3: `SOLQ_SINGLE` is 5 (`src/rtklib.h:413`). All six numbers.
    #[test]
    fn status_numbers_are_those_of_c() {
        // src/rtklib.h:409-414
        assert_eq!(SolutionStatus::Fix.q(), 1);
        assert_eq!(SolutionStatus::Float.q(), 2);
        assert_eq!(SolutionStatus::Sbas.q(), 3);
        assert_eq!(SolutionStatus::Dgps.q(), 4);
        assert_eq!(SolutionStatus::Single.q(), 5);
        assert_eq!(SolutionStatus::Ppp.q(), 6);
    }

    /// The default mask is `15.0*D2R` (`src/rtkcmn.c:207`).
    #[test]
    fn default_mask_is_fifteen_degrees() {
        assert_eq!(SppOptions::default().elevation_mask, 15.0 * (PI / 180.0));
    }

    fn solution_with(position: [f64; 3], covariance: [[f64; 3]; 3]) -> Solution {
        Solution {
            time: epoch_time(),
            position,
            covariance,
            clock_bias: 0.0,
            status: SolutionStatus::Single,
            satellites: 4,
            age: None,
            ratio: None,
        }
    }

    /// C `outpos` (`src/solution.c:1262-1267`): `sdn=SQRT(Q[4])`, `sde=SQRT(Q[0])`,
    /// `sdu=SQRT(Q[8])`, `sdne=sqvar(Q[1])`, `sdeu=sqvar(Q[2])`, `sdun=sqvar(Q[5])`.
    /// At latitude 0 and longitude 0 the local axes are east = y, north = z, up = x.
    /// With xx = 9, yy = 4, zz = 1 the standard deviations are up 3, east 2, north 1.
    /// The covariances: `Q[1]` is (north, east) = zy = 0.25, `Q[2]` is (up, east) =
    /// xy = -0.5, `Q[5]` is (up, north) = xz = -0.1. A swap of two of the values shows.
    #[test]
    fn enu_deviations_follow_outpos() {
        let cov = [[9.0, -0.5, -0.1], [-0.5, 4.0, 0.25], [-0.1, 0.25, 1.0]];
        let d = solution_with([RE_WGS84, 0.0, 0.0], cov).enu_deviations();
        let tol = 1e-12;
        assert!((d.north - 1.0).abs() < tol);
        assert!((d.east - 2.0).abs() < tol);
        assert!((d.up - 3.0).abs() < tol);
        assert!((d.north_east - 0.5).abs() < tol);
        assert!((d.east_up + 0.5_f64.sqrt()).abs() < tol);
        assert!((d.up_north + 0.1_f64.sqrt()).abs() < tol);
    }

    /// C macro `SQRT` (`src/solution.c:63`): a negative diagonal element gives 0.0 and
    /// the other elements are not changed; `sqvar` (`src/solution.c:132`) keeps the
    /// sign of an element. A NaN in the covariance gives 0.0 for the three standard
    /// deviations (the product with the rotation matrix spreads it to all elements).
    #[test]
    fn enu_deviations_of_bad_variances() {
        let cov = [[-9.0, 0.0, 0.0], [0.0, 4.0, 0.0], [0.0, 0.0, 1.0]];
        let d = solution_with([RE_WGS84, 0.0, 0.0], cov).enu_deviations();
        assert_eq!(d.up, 0.0);
        assert!((d.east - 2.0).abs() < 1e-12);
        assert!((d.north - 1.0).abs() < 1e-12);
        let nan = [[9.0, 0.0, 0.0], [0.0, f64::NAN, 0.0], [0.0, 0.0, 1.0]];
        let d = solution_with([RE_WGS84, 0.0, 0.0], nan).enu_deviations();
        assert_eq!((d.north, d.east, d.up), (0.0, 0.0, 0.0));
        assert_eq!(signed_sqrt(-4.0), -2.0);
        assert_eq!(signed_sqrt(4.0), 2.0);
        assert_eq!(signed_sqrt(0.0), 0.0);
    }

    use crate::consts::RE_WGS84;
}
