// Derived from RTKLIB-EX (commit 62d4677), Copyright (c) 2007-2020, T. Takasu. BSD 2-Clause license, see LICENSE.

//! Single point positioning (SPP) with the pseudoranges of all satellite systems.
//!
//! The engine follows the C functions `pntpos`, `estpos`, `rescode`, `valsol`, `raim_fde`,
//! `estvel` and `resdop` (`src/pntpos.c`) for the default options of `rnx2rtkp`: the first
//! frequency pseudorange, the broadcast ionosphere model, the Saastamoinen troposphere model
//! and the broadcast ephemeris. Which systems are used is the option [`SppOptions::systems`].
//! The SNR mask and code bias files are not ported.
//!
//! The states are the receiver position and clock values in m. C estimates nine states: the
//! position, the clock of GPS and SBAS, and one clock offset for each of GLONASS, Galileo,
//! BeiDou, NavIC and QZSS (`src/pntpos.c:34-36`). A group of systems that has no used
//! satellite is tied by a constraint row that touches no other state (`src/pntpos.c:361-367`).
//! This engine solves only the position and the clock values of the groups that have a used
//! satellite: the same least squares problem without the constraint rows. The clock of a
//! system other than GPS and SBAS is the clock of GPS plus the time offset of the system
//! ([`Solution::time_offsets`]).
//!
//! The group delay of a satellite is the one of the first record of the satellite in
//! the navigation data, as in C (see
//! [`SatState::group_delay`](crate::ephemeris::SatState::group_delay)).
//!
//! The pseudorange of a satellite is the one of the code selection of the epoch
//! ([`ObsEpoch::code_selection`]); an epoch without a selection takes the best code of the
//! first frequency ([`SatObs::pseudorange`]).
//!
//! After a valid position the engine estimates the receiver velocity and the clock drift
//! from the Doppler measurements ([`Solution::velocity`]).
//!
//! Known differences from C: K10 (the covariances of the position and of the velocity are
//! kept as `f64`, see [`Solution::covariance`] and [`Velocity::covariance`]), K11 (the
//! reduced system in place of the nine states, and the four states of the velocity; the
//! inverse is C `matinv`, and a value of it that is not finite is an error, where C goes
//! on; the last bits can differ there), K13 (two records of one satellite side by side in a
//! RAIM trial, also for the velocity, see [`Spp::solve`]), K14 (the satellite velocity is a
//! difference over 1 ms, see [`Spp::solve`]) and D5 (no velocity where C prints 0, see
//! [`Solution::velocity`]).
//! The other differences are named at the items: [`Spp::solve`] and [`dops`].
//!
//! NavIC follows the rules of the C functions `prange`, `varerr` and `satexclude`. The
//! checks against the output of the C program have no NavIC satellite: the stored runs leave
//! NavIC out.
//!
//! [`ObsEpoch::code_selection`]: crate::obs::ObsEpoch::code_selection
//! [`SatObs::pseudorange`]: crate::obs::SatObs::pseudorange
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
use crate::consts::{CLIGHT, FREQ1_GLO, FREQ2_GLO, FREQL1, FREQL5, FREQS, OMGE};
use crate::coord::{
    covariance_to_enu, ecef_to_enu, ecef_to_geodetic, enu_rotation, norm, sum_products,
};
use crate::ephemeris::{GroupDelay, Navigation, SatState};
use crate::error::Error;
use crate::geometry::{azimuth_elevation, dops, geometric_distance, invert_finite, sqrt_or_zero};
use crate::math;
use crate::obs::ObsEpoch;
use crate::sat::{Satellite, System};
use crate::signal::Code;
use crate::time::Time;
use alloc::vec;
use alloc::vec::Vec;

/// Number of states of the C least squares problem: the position, the clock of GPS and SBAS
/// and five clock offsets of other systems. C: `NX` is `4+5` with `QZSDT`,
/// `src/pntpos.c:34-36`. The state array has this layout (as `x` in C): 0 to 2 position, 3
/// the clock of group 0, `3 + g` the clock of group `g`.
const NX: usize = 9;

/// Number of clock groups: GPS with SBAS, GLONASS, Galileo, BeiDou, NavIC and QZSS. C:
/// `NX-3`, the size of `mask`, `src/pntpos.c:285`.
const CLOCK_GROUPS: usize = NX - 3;

/// Number of position states.
const POSITION_STATES: usize = 3;

/// The systems of the clock groups 1 to 5, in the order of C `dtr[1]` to `dtr[5]`
/// (`src/pntpos.c:443-448`): GLONASS, Galileo, BeiDou, NavIC, QZSS.
const OFFSET_SYSTEMS: [System; CLOCK_GROUPS - 1] = [
    System::Glonass,
    System::Galileo,
    System::BeiDou,
    System::Navic,
    System::Qzss,
];

/// Maximum number of iterations. C: `MAXITR`, `src/pntpos.c:40`.
const MAX_ITERATIONS: usize = 10;

/// The iteration has converged when the norm of the update is below this value (m).
/// C: `1E-4`, `src/pntpos.c:439`.
const CONVERGENCE_LIMIT: f64 = 1e-4;

/// Standard deviation of the Doppler measurement (Hz). C: `opt->err[4]`, 1.0 in
/// `src/rtkcmn.c:214`, read by `estvel` in `src/pntpos.c:603`. The option `stats-errdoppler`
/// is not ported, so the branch `err<=0.0` (`src/pntpos.c:584`) cannot run.
const DOPPLER_ERROR_HZ: f64 = 1.0;

/// The velocity iteration has converged when the norm of the update is below this value
/// (m/s). C: `1E-6`, `src/pntpos.c:619`.
const VELOCITY_CONVERGENCE_LIMIT: f64 = 1e-6;

/// Number of states of the velocity estimate: the velocity and the clock drift. C: `x[4]`,
/// `src/pntpos.c:602`; fewer rows than this end the estimate (`src/pntpos.c:611`).
const VELOCITY_STATES: usize = 4;

/// Largest GDOP of a valid solution. C: `MAX_GDOP`, `src/pntpos.c:48`.
const MAX_GDOP: f64 = 30.0;

/// RAIM runs only for an epoch with at least this number of records. C: `n>=6`,
/// `src/pntpos.c:689`.
const RAIM_MIN_RECORDS: usize = 6;

/// A RAIM trial needs at least this number of used satellites. C: `nvsat<5`,
/// `src/pntpos.c:511`.
const RAIM_MIN_SATELLITES: usize = 5;

/// The rms (m) that a RAIM trial must not exceed at the start. C: `rms=100.0`,
/// `src/pntpos.c:480`.
const RAIM_START_RMS: f64 = 100.0;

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

/// Error factor of Galileo. C: `EFACT_GAL`, `src/rtklib.h:123`; the RTK `varerr` has the case
/// (`src/rtkpos.c:421`). The SPP `varerr` has no Galileo case and takes `EFACT_GPS` in its
/// default case (`src/pntpos.c:62`); the two values are equal (1.0).
const ERROR_FACTOR_GALILEO: f64 = 1.0;

/// Error factor of GLONASS. C: `EFACT_GLO`, `src/rtklib.h:122`.
const ERROR_FACTOR_GLONASS: f64 = 1.5;

/// Error factor of SBAS. C: `EFACT_SBS`, `src/rtklib.h:127`.
const ERROR_FACTOR_SBAS: f64 = 3.0;

/// Error factor of BeiDou. C: `EFACT_CMP`, `src/rtklib.h:125`.
const ERROR_FACTOR_BEIDOU: f64 = 1.0;

/// Error factor of QZSS. C: `EFACT_QZS`, `src/rtklib.h:124`.
const ERROR_FACTOR_QZSS: f64 = 1.0;

/// Error factor of NavIC. C: `EFACT_IRN`, `src/rtklib.h:126`.
const ERROR_FACTOR_NAVIC: f64 = 1.5;

/// The error factor of a system, the one table of the SPP and the RTK variance. C: the cases
/// of `varerr`, `src/pntpos.c:55-63` and `src/rtkpos.c:418-427`, with the values of
/// `src/rtklib.h:121-127`. C `pntpos` has no Galileo case and takes `EFACT_GPS`
/// (`src/pntpos.c:62`); `EFACT_GAL` has the same value, so one table serves both.
pub(crate) fn error_factor(system: System) -> f64 {
    match system {
        System::Gps => ERROR_FACTOR_GPS,
        System::Glonass => ERROR_FACTOR_GLONASS,
        System::Galileo => ERROR_FACTOR_GALILEO,
        System::Qzss => ERROR_FACTOR_QZSS,
        System::BeiDou => ERROR_FACTOR_BEIDOU,
        System::Navic => ERROR_FACTOR_NAVIC,
        System::Sbas => ERROR_FACTOR_SBAS,
    }
}

/// The health bits of QZSS that are kept: `svh&=0xFE` masks bit 0 (the LEX health). C:
/// `src/rtkcmn.c:542`.
const QZSS_HEALTH_MASK: u32 = 0xFE;

/// Health bits of GLONASS that make a satellite unhealthy at once. C: `svh & 9`,
/// `src/rtkcmn.c:544`.
const GLONASS_UNHEALTHY_BITS: u32 = 9;

/// Health bits of GLONASS that are compared with [`GLONASS_BAD_VALUE`]. C: `svh & 6`,
/// `src/rtkcmn.c:544`.
const GLONASS_VALUE_BITS: u32 = 6;

/// The value of [`GLONASS_VALUE_BITS`] that makes a GLONASS satellite unhealthy. C:
/// `(svh & 6) == 4`, `src/rtkcmn.c:544`.
const GLONASS_BAD_VALUE: u32 = 4;

/// Options of the single point positioning.
///
/// The struct is `non_exhaustive`: start from [`SppOptions::default`] and set the
/// fields.
///
/// ```
/// use rtklib2_core::sat::System;
/// use rtklib2_core::spp::SppOptions;
///
/// let mut options = SppOptions::default();
/// options.elevation_mask = 10.0_f64.to_radians();
/// options.systems = vec![System::Gps, System::Galileo];
/// ```
#[non_exhaustive]
#[derive(Clone, Debug, PartialEq)]
pub struct SppOptions {
    /// Elevation mask (rad): satellites below it are not used. Default: 15 degrees.
    pub elevation_mask: f64,
    /// The systems whose satellites are used. Default: GPS, GLONASS, Galileo and BeiDou.
    ///
    /// C: the option `navsys` of `postpos` drops the records of other systems before
    /// `pntpos` (`src/postpos.c:457-461`); the default of `rnx2rtkp` is
    /// `SYS_GPS|SYS_GLO|SYS_GAL|SYS_CMP` (`app/consapp/rnx2rtkp/rnx2rtkp.c:195-197`). The
    /// order and repeated entries have no meaning. `System::Sbas` changes nothing:
    /// [`Navigation::satellite_state`] gives no state for an SBAS satellite (the store can hold an
    /// SBAS record, but `select` finds none for SBAS, and the RINEX reader keeps none), so no
    /// SBAS satellite is used. Without GPS in the list the clock of GPS is not estimated: see
    /// [`Solution::time_offsets`].
    pub systems: Vec<System>,
    /// Receiver autonomous integrity monitoring, fault detection and exclusion (the C option
    /// `pos1-posopt5`, `posopt[4]`). Default: `false`, as in C.
    ///
    /// It runs only when the first solve of an epoch fails and the epoch has 6 or more
    /// records of [`SppOptions::systems`] (records without a satellite state count): see
    /// [`Spp::solve`]. A large chi-square value does not start it (C: the fork only writes
    /// a warning, `src/pntpos.c:382-385`).
    pub raim: bool,
}

impl Default for SppOptions {
    /// The defaults of `rnx2rtkp`: an elevation mask of 15 degrees
    /// (C: `prcopt_default`, `src/rtkcmn.c:207`, `15.0*D2R`) and the systems GPS,
    /// GLONASS, Galileo and BeiDou, with RAIM off (`prcopt_default` sets no `posopt`,
    /// `src/rtkcmn.c:204-226`).
    fn default() -> SppOptions {
        SppOptions {
            elevation_mask: DEFAULT_ELEVATION_MASK_DEG.to_radians(),
            systems: vec![
                System::Gps,
                System::Glonass,
                System::Galileo,
                System::BeiDou,
            ],
            raim: false,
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

/// The clock value of a system other than GPS and SBAS, from [`Solution::time_offsets`]: its
/// offset from the clock of GPS, or, without a used GPS or SBAS satellite in any iteration,
/// its whole receiver clock bias.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TimeOffset {
    /// The system.
    pub system: System,
    /// The value (s). C: `dtr[1]` to `dtr[5]`, `src/pntpos.c:443-448`. The residual of a
    /// satellite of this system takes [`Solution::clock_bias`] plus this value, so the value
    /// is the offset of the system from GPS. When no GPS or SBAS satellite is used in any
    /// iteration, `clock_bias` is 0.0 and this value is the whole receiver clock bias of the
    /// system.
    pub offset: f64,
}

/// The receiver velocity of one epoch, with the clock drift when it comes from the Doppler
/// measurements.
///
/// Two writers make a velocity. The single point position gives it from the Doppler
/// measurements, with a clock drift (C: `estvel`, `src/pntpos.c:598-630`; see
/// [`Solution::velocity`] for when it exists). The RTK filter ([`Rtk`](crate::rtk::Rtk)) gives
/// the velocity state of its filter, with no clock drift (C: `relpos`, `src/rtkpos.c:2201-2209`);
/// the engine gives it with dynamics when its relative step reached the float solution.
///
/// Known difference K10 extended: C stores the covariance as `float` (`src/pntpos.c:622-627`);
/// this value is `f64`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Velocity {
    /// Receiver velocity in ECEF (m/s). C: `sol->rr[3]` to `sol->rr[5]`, `src/pntpos.c:621` for
    /// the Doppler velocity and `src/rtkpos.c:2203` for the velocity of the RTK filter.
    pub ecef: [f64; 3],
    /// Covariance of the velocity in ECEF (m2/s2). Row and column order: x, y, z. C: `qv`,
    /// `src/pntpos.c:622-627` (xx, yy, zz, xy, yz, zx) for the Doppler velocity; for the velocity
    /// of the RTK filter `src/rtkpos.c:2204-2208`, the same elements of the filter covariance.
    pub covariance: [[f64; 3]; 3],
    /// Receiver clock drift (s/s): the fourth state `x[3]` of C (`src/pntpos.c:602`, in m/s)
    /// divided by the speed of light. C does not output it. `None` for a velocity of the RTK
    /// filter, which has no clock drift state (C `relpos` writes only `rr[3..5]` and `qv`,
    /// `src/rtkpos.c:2201-2209`).
    pub clock_drift: Option<f64>,
}

/// A position solution of one epoch.
#[derive(Clone, Debug, PartialEq)]
pub struct Solution {
    /// Time of the solution: the observation time minus `clock_bias`, so it is the
    /// observation time when no GPS or SBAS satellite is used in any iteration.
    ///
    /// The RTK engine ([`Rtk::solve`](crate::rtk::Rtk::solve)) gives the observation time
    /// when its single point position did not converge or was skipped.
    pub time: Time,
    /// Receiver position in ECEF (m).
    pub position: [f64; 3],
    /// Covariance of the position in ECEF (m2). Row and column order: x, y, z.
    ///
    /// Known difference K10 from C: C stores the covariance as `float`
    /// (`src/pntpos.c:451-454`); this field is `f64`.
    ///
    /// The RTK engine gives the covariance of its filter (`src/rtkpos.c:2195-2199`) when its
    /// relative step reached the float solution. Else it is the covariance that the single
    /// point position of this call left, or, when that step failed or was skipped, the one
    /// that an earlier call left (which can be the filter's).
    pub covariance: [[f64; 3]; 3],
    /// Receiver clock bias (s): the clock of GPS and SBAS. C: `dtr[0]`,
    /// `src/pntpos.c:442`. It is 0.0 when no GPS or SBAS satellite was used in any
    /// iteration: then the clock of GPS is not estimated and the whole receiver clock bias
    /// of each other system is in [`Solution::time_offsets`].
    pub clock_bias: f64,
    /// Clock values of the systems other than GPS and SBAS that have a used satellite at
    /// convergence, in the order GLONASS, Galileo, BeiDou, NavIC, QZSS. C: `dtr[1]` to
    /// `dtr[5]`, `src/pntpos.c:443-448`; C also gives the value of a system without a
    /// satellite, which is not meaningful and is not listed here. With a used GPS or SBAS
    /// satellite each value is the offset from `clock_bias`; without one in any iteration,
    /// `clock_bias` is 0.0 and each value is the whole receiver clock bias of its system (see
    /// [`TimeOffset`]).
    pub time_offsets: Vec<TimeOffset>,
    /// The status of the solution.
    pub status: SolutionStatus,
    /// Number of satellites that the solution used.
    pub satellites: usize,
    /// Age of the differential correction (s); `None` for single point positioning
    /// (C prints 0). The RTK engine ([`Rtk`](crate::rtk::Rtk)) gives `Some`: the rover time
    /// minus the base time, stored as a 32-bit value as C does (`float age`,
    /// `src/rtklib.h:934`) and widened to `f64`. It is also `Some` for a `Single` solution of
    /// the RTK engine. After an end of the engine before its age test (no base record, base
    /// position error) it is 0.0 or the value of an earlier epoch.
    pub age: Option<f64>,
    /// Ambiguity ratio; `None` for single point positioning (C prints 0) and for a float RTK
    /// solution, which has no ambiguity resolution.
    pub ratio: Option<f64>,
    /// The satellite of the record that RAIM left out, `None` when RAIM did not run.
    ///
    /// C: `sat=obs[i].sat`, `src/pntpos.c:532`, the line "excluded by raim". The accepted
    /// trial drops one record, not one satellite: the satellite can have another record in
    /// the used list (a duplicated pair is dropped by `rescode` only when both stand side
    /// by side), and the dropped record can be one that the first solve did not use (no
    /// satellite state, below the elevation mask). The other values of the solution are
    /// those of the accepted trial: `time`, `position`, `covariance`, `clock_bias`,
    /// `time_offsets`, `satellites` and `velocity`.
    pub raim_excluded: Option<Satellite>,
    /// The receiver velocity and clock drift from the Doppler measurements, or `None` when
    /// there is no estimate.
    ///
    /// The solution of the RTK engine ([`Rtk::solve`](crate::rtk::Rtk::solve)) has the
    /// velocity of its filter instead when the engine runs with dynamics and its relative
    /// step reached the float solution; that velocity has `clock_drift` `None`. After an
    /// earlier end of the step it is the single point velocity or the last one written. The
    /// rest of this text is about the single point velocity.
    ///
    /// C: `estvel`, `src/pntpos.c:693-695`, called after a valid position, also after a
    /// kept RAIM trial. It uses the records that the position of this solution used (for a
    /// kept RAIM trial the records of that trial) with their look angles of the last
    /// iteration. A record counts when it has a Doppler that is not 0.0 (see
    /// [`SatObs::doppler`](crate::obs::SatObs::doppler)), a carrier frequency for the code of
    /// its pseudorange, and a satellite velocity that is not 0 (`src/pntpos.c:565-567`).
    /// The value is `None` when fewer than 4 records count, when the normal matrix cannot be
    /// inverted or its inverse is not finite, or when the iteration does not converge in 10
    /// iterations, which a Doppler that is not finite in a counted record causes. It is also
    /// `None` when the epoch has no Doppler at all.
    ///
    /// Known difference D5: C prints a velocity 0 and the standard deviations of the `qv`
    /// that C still holds: the one of the last epoch with a velocity (`src/rtkpos.c:2374`,
    /// `src/pntpos.c:450`, `622-627`), or 0 after a kept RAIM trial (`src/pntpos.c:478`,
    /// `531`). A user cannot tell that from a result.
    pub velocity: Option<Velocity>,
}

/// The standard deviations of a solution in the local frame as the `.pos` file of
/// RTKLIB prints them, from [`Solution::enu_deviations`] (position, in m) and
/// [`Solution::velocity_enu_deviations`] (velocity, in m/s).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EnuDeviations {
    /// Standard deviation of the north component (m, or m/s for the velocity).
    pub north: f64,
    /// Standard deviation of the east component (m, or m/s for the velocity).
    pub east: f64,
    /// Standard deviation of the up component (m, or m/s for the velocity).
    pub up: f64,
    /// Signed root of the north-east covariance (m, or m/s for the velocity).
    pub north_east: f64,
    /// Signed root of the east-up covariance (m, or m/s for the velocity).
    pub east_up: f64,
    /// Signed root of the up-north covariance (m, or m/s for the velocity).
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
    /// `sdne`, `sdeu`, `sdun`) in the local frame of the solution position, in m.
    ///
    /// C: `outpos`, `src/solution.c:1243` and `1259-1263`, called by `outsols`. The
    /// covariance is turned to east, north, up at the geodetic position of the solution
    /// ([`covariance_to_enu`]). The three standard deviations are the root of a
    /// diagonal element, 0.0 for a negative number or NaN (macro `SQRT`,
    /// `src/solution.c:63`). The other three are the signed roots (`sqvar`,
    /// `src/solution.c:132`) of the elements `Q[1]`, `Q[2]` and `Q[5]` of the C matrix
    /// `Q` (column by column), that is north-east, up-east and up-north.
    pub fn enu_deviations(&self) -> EnuDeviations {
        enu_deviations_of(&self.position, &self.covariance)
    }

    /// The receiver velocity in the local frame of the solution position: east, north, up
    /// (m/s). `None` when [`Solution::velocity`] is `None`.
    ///
    /// C: `outpos`, `ecef2pos(sol->rr,pos)` (`src/solution.c:1243`) and
    /// `ecef2enu(pos,sol->rr+3,vel)` (`src/solution.c:1267`).
    pub fn velocity_enu(&self) -> Option<[f64; 3]> {
        let velocity = self.velocity?;
        let pos = ecef_to_geodetic(&self.position);
        Some(ecef_to_enu(&pos, &velocity.ecef))
    }

    /// The six standard deviations of the velocity in the local frame of the solution
    /// position, as the velocity columns of the `.pos` file of RTKLIB, in m/s. `None` when
    /// [`Solution::velocity`] is `None`. The values are built as in
    /// [`Solution::enu_deviations`], from the velocity covariance.
    ///
    /// C: `outpos`, `src/solution.c:1243` and `1268-1273`.
    pub fn velocity_enu_deviations(&self) -> Option<EnuDeviations> {
        let velocity = self.velocity?;
        Some(enu_deviations_of(&self.position, &velocity.covariance))
    }
}

/// The ENU standard deviations of a covariance at a position, for [`Solution::enu_deviations`]
/// and [`Solution::velocity_enu_deviations`] (one owner). C: `covenu` and the columns of
/// `outpos`, `src/solution.c:1245`, `1259-1263`, `1268`, `1271-1273`.
fn enu_deviations_of(position: &[f64; 3], covariance: &[[f64; 3]; 3]) -> EnuDeviations {
    let pos = ecef_to_geodetic(position);
    let q = covariance_to_enu(&pos, covariance);
    EnuDeviations {
        north: sqrt_or_zero(q[1][1]),
        east: sqrt_or_zero(q[0][0]),
        up: sqrt_or_zero(q[2][2]),
        north_east: signed_sqrt(q[1][0]),
        east_up: signed_sqrt(q[2][0]),
        up_north: signed_sqrt(q[2][1]),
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

/// One record of an epoch, with the data that `satposs` and `prange` give.
struct SatData {
    satellite: Satellite,
    /// `None`: no pseudorange or no ephemeris (C: `rs` is 0, the satellite is skipped
    /// by `geodist`).
    state: Option<SatState>,
    /// Code and pseudorange of the first frequency (C: `code[0]` and `P[0]`).
    observation: Option<(Code, f64)>,
    /// The channel of a GLONASS satellite (C: `sat2freq`, `src/rtkcmn.c:772-779`).
    channel: Option<i32>,
    /// The Doppler (Hz) of the first frequency, as stored (C: `D[0]`, `src/pntpos.c:565`),
    /// from [`SatObs::doppler`](crate::obs::SatObs::doppler).
    doppler: Option<f64>,
}

/// One row of the least squares problem, from [`rescode_with_looks`].
struct Row {
    /// Residual (m).
    v: f64,
    /// Design matrix row with the columns of C (`H` in `rescode`): the column 3 is 1.0
    /// for every row (`src/pntpos.c:340-342`); the column of the group of the row is 1.0
    /// too, when the group is not GPS and SBAS.
    h: [f64; NX],
    /// Variance of the residual (m2).
    var: f64,
    /// The clock group of the satellite, see [`clock_group`].
    group: usize,
    /// The index of the record in the list of the records (C: `i` in `rescode`).
    record: usize,
}

/// A used record of the last iteration: its index in the list of the records and its look
/// angles (azimuth, elevation, rad). C: `vsat[i]` and `azel[i*2]`, `azel[1+i*2]`
/// (`src/pntpos.c:294`, `353`).
#[derive(Clone, Copy)]
struct UsedRecord {
    record: usize,
    azel: (f64, f64),
}

/// What C keeps in `sol`, `azel`, `vsat` and `resp` after an estimate, also a failed one.
#[derive(Default)]
struct Kept {
    /// The solution that C writes at convergence, before `valsol` (`src/pntpos.c:440-456`).
    estimate: Option<Solution>,
    /// The look angles of the last `rescode` pass, one for each record.
    looks: Vec<Option<(f64, f64)>>,
    /// The used records of the last `rescode` pass with their residuals.
    rows: Vec<(usize, f64)>,
}

/// What the RTK engine reads from the SPP of its rover (C: `pntpos` with `sol`, `azel_`,
/// `vsat` and `resp`, `src/pntpos.c:646-715`). The start of the C code is `sol->rr`.
pub(crate) struct SppForRtk {
    /// What [`Spp::solve`] returns for the same epoch and start.
    pub result: Result<Solution, Error>,
    /// C `sol->time` after `pntpos`: the observation time (`src/pntpos.c:663`), or the time
    /// of the converged estimate that C keeps (`src/pntpos.c:441`). For an epoch without
    /// records C returns before line 663 (`src/pntpos.c:659-662`) and keeps the old time;
    /// here it is `epoch.time` (known difference D15 of the RTK design, the empty rover
    /// epoch).
    pub time: Time,
    /// The converged estimate that C keeps in `sol`, also when its validation failed (C
    /// writes before `valsol`, `src/pntpos.c:440-459`): the first estimate or a kept RAIM
    /// trial. `None` when none converged. The status is `Single` and the velocity `None`.
    /// `raim_excluded` is `None` here also after a kept RAIM trial (C `sol_e` has no such
    /// field); `result` has it.
    pub estimate: Option<Solution>,
    /// One entry for each record of the systems of the options, in the input order.
    pub records: Vec<RecordForRtk>,
}

/// The look angles, the use and the residual of one record, see [`SppForRtk`].
///
/// Known difference K13: when a kept RAIM trial has two records of one satellite side by
/// side, `rescode` never writes the slot of the second one (`src/pntpos.c:300-305`; `:294`
/// clears only the record that the loop reaches), and C still copies that slot
/// (`src/pntpos.c:523-528`): the angles hold 0 (`azel_e=zeros`, `:486`) or the value of an
/// earlier trial; `vsat` and `resp` hold the value of an earlier trial or memory that was
/// never set (`:487`). Here that record gives `None`, `false` and 0.0, and so does
/// the second record of such a pair when no trial is kept.
pub(crate) struct RecordForRtk {
    pub satellite: Satellite,
    /// C `azel_`: set when the record reached `satazel` in the last iteration of the
    /// estimate that C keeps (also below the mask); `None` is C 0. After a kept RAIM trial
    /// the record that the trial drops keeps the value it had before that trial: the one of
    /// the first estimate, or of an earlier kept trial (`src/pntpos.c:523-528`: a later kept
    /// trial replaces the earlier one, `:520`).
    pub azel: Option<(f64, f64)>,
    /// C `vsat`.
    pub used: bool,
    /// C `resp` of a used record, else 0.0.
    pub residual: f64,
}

/// Least squares by the normal equation. `rows` holds the design row (`n` values) and the
/// residual of each equation. Gives the update `dx` and the inverse `q` of the normal
/// matrix (rows one after the other), or `None` when the normal matrix cannot be inverted or
/// its inverse is not finite. The caller checks that there are at least `n` rows.
///
/// C: `lsq`, `src/rtkcmn.c:1428-1441`: `Ay=A*y`, `Q=A*A'`, `matinv`, `x=Q*Ay`
/// (`src/rtkcmn.c:1436-1438`). The sums keep the order of the C `matmul`. One owner for the
/// position and the velocity.
fn least_squares(rows: &[(Vec<f64>, f64)], n: usize) -> Option<(Vec<f64>, Vec<f64>)> {
    let mut ay = vec![0.0; n];
    for (i, out) in ay.iter_mut().enumerate() {
        *out = sum_products(rows.iter().map(|(h, v)| h[i] * v));
    }
    let mut normal = vec![0.0; n * n];
    for (i, normal_row) in normal.chunks_exact_mut(n).enumerate() {
        for (j, out) in normal_row.iter_mut().enumerate() {
            *out = sum_products(rows.iter().map(|(h, _)| h[i] * h[j]));
        }
    }
    let q = invert_finite(n, &normal)?;
    let mut dx = vec![0.0; n];
    for (out, q_row) in dx.iter_mut().zip(q.chunks_exact(n)) {
        *out = sum_products(q_row.iter().zip(&ay).map(|(a, b)| a * b));
    }
    Some((dx, q))
}

/// Square. C: `SQR`, `src/pntpos.c:31`.
fn sqr(x: f64) -> f64 {
    x * x
}

/// Tests if the rms of a RAIM trial is accepted: it is not above the best rms so far, so an
/// equal value replaces the earlier trial. C: `if (rms_e>rms) continue;`, `src/pntpos.c:520`.
/// A NaN is accepted, as in C.
fn is_not_worse(rms: f64, best: f64) -> bool {
    rms.partial_cmp(&best) != Some(core::cmp::Ordering::Greater)
}

/// The clock group of a system: 0 for GPS and SBAS, 1 GLONASS, 2 Galileo, 3 BeiDou, 4 NavIC,
/// 5 QZSS. C: the chain of `if` that writes `mask`, `src/pntpos.c:344-351`; the group of the
/// last `else` is 0. The order is the one of [`OFFSET_SYSTEMS`] (one owner).
fn clock_group(system: System) -> usize {
    OFFSET_SYSTEMS
        .iter()
        .position(|&offset_system| offset_system == system)
        .map_or(0, |index| index + 1)
}

/// Variance of the pseudorange error from the elevation (m2).
///
/// C: `varerr`, `src/pntpos.c:51-76`, with the default options. An elevation
/// below 5 degrees counts as 5 degrees. Note `/sin(el)`: C does not divide by the
/// square of the sine (`src/pntpos.c:66`). The error factor depends on the system
/// (`src/pntpos.c:55-63`, see [`error_factor`]); Galileo takes the default case, the factor of GPS.
fn pseudorange_variance(elevation: f64, system: System) -> f64 {
    let fact = error_factor(system);
    let min_el = MIN_ELEVATION_DEG.to_radians();
    let mut el = elevation;
    if el < min_el {
        el = min_el;
    }
    let mut varr = sqr(ERR_BASE) + sqr(ERR_ELEVATION) / math::sin(el);
    varr *= sqr(CODE_ERROR_RATIO);
    sqr(fact) * varr
}

/// Tests if the satellite is excluded by its health or the variance of its ephemeris.
///
/// C: `satexclude`, `src/rtkcmn.c:531`, without the system test (540) and without the lists
/// of the options. The caller chooses the systems: SPP uses only the records of
/// [`SppOptions::systems`]; the RTK engine drops the records outside `RtkOptions::systems`
/// before the residuals (C `src/postpos.c:457-460`). QZSS ignores the bit 0 of the health
/// (542). GLONASS is unhealthy when `(svh & 9) != 0 || (svh & 6) == 4` (543-547); every
/// other system when the health is not 0 (548-551). A variance above 300^2 excludes (552).
pub(crate) fn is_excluded(system: System, state: &SatState) -> bool {
    let mut svh = state.health;
    if system == System::Qzss {
        svh &= QZSS_HEALTH_MASK;
    }
    let unhealthy = if system == System::Glonass {
        svh & GLONASS_UNHEALTHY_BITS != 0 || svh & GLONASS_VALUE_BITS == GLONASS_BAD_VALUE
    } else {
        svh != 0
    };
    unhealthy || state.variance > MAX_VAR_EPH
}

/// The first frequency pseudorange (m) with the group delay of the satellite.
///
/// C: `prange` without the iono-free option, `src/pntpos.c:161-190`. `p1` is the
/// pseudorange and `code` the code of the slot 0 (`code[0]`). A group delay of a variant
/// that does not fit the system gives no correction.
///
/// * GPS and QZSS: `P1-b1` with the TGD (164-166).
/// * GLONASS: `P1-b1/(gamma-1.0)` with `b1` the negative `dtaun` times the speed of light
///   (the group delay of `gettgd`, 82-87) and `gamma` the square of `FREQ1_GLO/FREQ2_GLO`
///   (168-171); no `dtaun` counts as 0 (the record has no value).
/// * Galileo: `P1-b1` with the BGD E5b/E1 (173-176), because `rnx2rtkp` never selects
///   F/NAV (`getseleph` is 0).
/// * BeiDou: `P1-b1` with TGD1 for the code `L2I` (179). For another code C takes `tgd[2]`
///   (`L1P`, 180) or `tgd[2]+tgd[4]` (181), which the navigation records of this crate do
///   not have, so there is no correction (the codes `L2Q` and `L2X` of RINEX 3 get none).
/// * NavIC: `P1-gamma*b1` with `gamma` the square of `FREQs/FREQL5` (184-187).
/// * SBAS: `P1` (190).
fn corrected_pseudorange(system: System, code: Code, group_delay: GroupDelay, p1: f64) -> f64 {
    match (system, group_delay) {
        (System::Gps | System::Qzss, GroupDelay::Tgd(delay)) => p1 - delay * CLIGHT,
        (System::Glonass, GroupDelay::Glonass { dtaun }) => {
            let gamma = sqr(FREQ1_GLO / FREQ2_GLO);
            let b1 = -dtaun.unwrap_or(0.0) * CLIGHT;
            p1 - b1 / (gamma - 1.0)
        }
        (System::Galileo, GroupDelay::Galileo { e1_e5b, .. }) => p1 - e1_e5b * CLIGHT,
        (System::BeiDou, GroupDelay::BeiDou { tgd1, .. }) if code == Code::L2I => {
            p1 - tgd1 * CLIGHT
        }
        (System::Navic, GroupDelay::Tgd(delay)) => {
            let gamma = sqr(FREQS / FREQL5);
            p1 - gamma * (delay * CLIGHT)
        }
        _ => p1,
    }
}

/// The carrier frequency (Hz) of the code of a record. C: `sat2freq`,
/// `src/rtkcmn.c:766-785`: a GLONASS satellite takes the channel of its first record
/// (see [`SatData::channel`]); `None` replaces the C result 0.0. The rule is
/// [`Code::carrier_frequency`].
fn carrier_frequency(sat: &SatData, code: Code) -> Option<f64> {
    code.carrier_frequency(sat.satellite.system(), sat.channel)
}

/// [`rescode_with_looks`] without the look angles of the other records.
#[cfg(test)]
fn rescode(
    iteration: usize,
    sats: &[SatData],
    x: &[f64; NX],
    time: Time,
    klobuchar: Option<&Klobuchar>,
    elevation_mask: f64,
) -> (Vec<Row>, Vec<(f64, f64)>) {
    let mut looks = vec![None; sats.len()];
    rescode_with_looks(
        iteration,
        sats,
        x,
        time,
        klobuchar,
        elevation_mask,
        &mut looks,
    )
}

/// The rows of one iteration and the look angles of the used satellites.
///
/// C: `rescode`, `src/pntpos.c:277-369`. `x` is the state (the position and the clock
/// values in m, as `x` in C). `time` is the observation time. In the iteration 0 the
/// atmosphere terms and their variances are 0 (C: `iter>0`, `src/pntpos.c:313`). The
/// constraint rows of C (`src/pntpos.c:362-367`) are not built: they only fix the states
/// of groups without a used satellite.
///
/// It also gives the look angles of every record that reached `satazel` in this pass
/// (C: `azel`, set at `src/pntpos.c:311`, also for a record below the mask and for one that
/// a later test skips). `looks` has one place for each record, or is empty when the caller
/// does not want them. C clears the entry of each record that its loop reaches
/// (`src/pntpos.c:294`); here every place starts as `None` (C: 0), and the second record
/// of a side-by-side pair of one satellite is not reached (`:300-305`) and stays `None`.
fn rescode_with_looks(
    iteration: usize,
    sats: &[SatData],
    x: &[f64; NX],
    time: Time,
    klobuchar: Option<&Klobuchar>,
    elevation_mask: f64,
    looks: &mut [Option<(f64, f64)>],
) -> (Vec<Row>, Vec<(f64, f64)>) {
    looks.fill(None);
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
        let record = i;
        i += 1;
        let system = sat.satellite.system();
        let Some(state) = &sat.state else {
            continue;
        };
        if is_excluded(system, state) {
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
        if let Some(look) = looks.get_mut(record) {
            *look = Some((az, el));
        }
        if el < elevation_mask {
            continue;
        }
        let (mut dion, mut dtrp, mut vion, mut vtrp) = (0.0, 0.0, 0.0, 0.0);
        if iteration > 0 {
            // ionospheric correction, `ionocorr` with the broadcast model of GPS for every
            // system (`src/pntpos.c:231-234`), scaled to the frequency of the code
            dion = klobuchar_delay(time, klobuchar, &pos, az, el);
            vion = sqr(dion * ERR_BRDCI);
            let Some(freq) = sat
                .observation
                .and_then(|(code, _)| carrier_frequency(sat, code))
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
        let Some((code, pr)) = sat.observation else {
            continue;
        };
        if pr == 0.0 {
            continue;
        }
        let p = corrected_pseudorange(system, code, state.group_delay, pr);
        if p == 0.0 {
            continue;
        }
        let vmeas = sqr(ERR_CBIAS);
        let mut v = p - (r + dtr - CLIGHT * state.clock_bias + dion + dtrp);
        // design matrix and time system offset (C: `src/pntpos.c:340-350`)
        let mut h = [0.0; NX];
        for (out, e) in h.iter_mut().zip(&e) {
            *out = -e;
        }
        h[POSITION_STATES] = 1.0;
        let group = clock_group(system);
        if group > 0 {
            let column = POSITION_STATES + group;
            v -= x[column];
            h[column] = 1.0;
        }
        let mut var = state.variance + vmeas + vion + vtrp;
        var += pseudorange_variance(el, system);
        rows.push(Row {
            v,
            h,
            var,
            group,
            record,
        });
        azels.push((az, el));
    }
    (rows, azels)
}

/// The rows of one iteration of the velocity estimate: the design row and the residual of
/// each record that counts, both divided by the standard deviation of the range rate.
///
/// C: `resdop`, `src/pntpos.c:549-596`. `position` is `rr`, `enu` the matrix `E` of
/// `xyz2enu` at `rr` (rows east, north, up) and `x` the velocity and the clock drift (m/s).
fn range_rate_rows(
    sats: &[SatData],
    used: &[UsedRecord],
    position: &[f64; 3],
    enu: &[[f64; 3]; 3],
    x: &[f64; VELOCITY_STATES],
) -> Vec<(Vec<f64>, f64)> {
    let mut rows = Vec::new();
    for record in used {
        let Some(sat) = sats.get(record.record) else {
            continue;
        };
        // C: `freq=sat2freq(obs[i].sat,obs[i].code[0],nav)`, `src/pntpos.c:563`.
        let freq = sat
            .observation
            .and_then(|(code, _)| carrier_frequency(sat, code));
        let (Some(doppler), Some(freq), Some(state)) = (sat.doppler, freq, &sat.state) else {
            continue;
        };
        // C: `obs[i].D[0]==0.0||...||norm(rs+3+i*6,3)<=0.0`, `src/pntpos.c:565-567`.
        if doppler == 0.0 || norm(&state.velocity) <= 0.0 {
            continue;
        }
        // line of sight in ECEF: `a` (`src/pntpos.c:569-572`), `E'*a` (`matmul("TN",...)`,
        // `src/pntpos.c:573`)
        let (az, el) = record.azel;
        let cosel = math::cos(el);
        let a = [math::sin(az) * cosel, math::cos(az) * cosel, math::sin(el)];
        let mut e = [0.0; 3];
        for (i, out) in e.iter_mut().enumerate() {
            *out = sum_products(enu.iter().zip(&a).map(|(row, a)| row[i] * a));
        }
        // satellite velocity relative to the receiver (`src/pntpos.c:576-578`)
        let sv = &state.velocity;
        let vs = [sv[0] - x[0], sv[1] - x[1], sv[2] - x[2]];
        // range rate with the Earth rotation correction (`src/pntpos.c:580-581`)
        let sp = &state.position;
        let rate = vs[0] * e[0]
            + vs[1] * e[1]
            + vs[2] * e[2]
            + OMGE / CLIGHT
                * (sv[1] * position[0] + sp[1] * x[0] - sv[0] * position[1] - sp[0] * x[1]);
        // `sig=(err<=0.0)?1.0:err*CLIGHT/freq`, `src/pntpos.c:584`
        let sig = DOPPLER_ERROR_HZ * CLIGHT / freq;
        // range rate residual (`src/pntpos.c:587`) and design row (`src/pntpos.c:590-592`)
        let v = (-doppler * CLIGHT / freq - (rate + x[3] - CLIGHT * state.clock_drift)) / sig;
        let h = e.iter().map(|e| -e / sig).chain([1.0 / sig]).collect();
        rows.push((h, v));
    }
    rows
}

/// The receiver velocity and clock drift from the Doppler of the used records.
///
/// C: `estvel`, `src/pntpos.c:598-630`. `position` is the position of the solution (C:
/// `sol->rr`), `used` the used records of the solution with their look angles. `None` where C
/// leaves the velocity unset: fewer than 4 rows (`src/pntpos.c:611`), a failed least squares
/// (`src/pntpos.c:615`), no convergence in `MAX_ITERATIONS` iterations (`src/pntpos.c:608`).
fn estimate_velocity(
    position: &[f64; 3],
    sats: &[SatData],
    used: &[UsedRecord],
) -> Option<Velocity> {
    let enu = enu_rotation(&ecef_to_geodetic(position));
    let mut x = [0.0; VELOCITY_STATES];
    for _ in 0..MAX_ITERATIONS {
        let rows = range_rate_rows(sats, used, position, &enu, &x);
        if rows.len() < VELOCITY_STATES {
            return None;
        }
        let (dx, q) = least_squares(&rows, VELOCITY_STATES)?;
        for (state, update) in x.iter_mut().zip(&dx) {
            *state += update;
        }
        if norm(&dx) < VELOCITY_CONVERGENCE_LIMIT {
            let n = VELOCITY_STATES;
            return Some(Velocity {
                ecef: [x[0], x[1], x[2]],
                // C: `qv` from `Q[0]`, `Q[5]`, `Q[10]`, `Q[1]`, `Q[6]`, `Q[2]`,
                // `src/pntpos.c:622-627`.
                covariance: [
                    [q[0], q[n], q[2 * n]],
                    [q[n], q[n + 1], q[2 * n + 1]],
                    [q[2 * n], q[2 * n + 1], q[2 * n + 2]],
                ],
                clock_drift: Some(x[3] / CLIGHT),
            });
        }
    }
    None
}

impl Spp {
    /// Makes an engine. The start position is (0, 0, 0), as in C.
    pub fn new(options: SppOptions) -> Spp {
        Spp {
            options,
            position: [0.0; 3],
        }
    }

    /// Computes the position of one epoch from the first frequency pseudoranges of the
    /// satellites of [`SppOptions::systems`].
    ///
    /// C: `pntpos`, `src/pntpos.c:646`, with `estpos` (line 401), `rescode` and
    /// `valsol` (371). Records of other systems are dropped first (C: `postpos`,
    /// `src/postpos.c:457-461`), also before the rule for duplicated records. The satellite
    /// states come from [`Navigation::satellite_state`] at the observation time with the
    /// transmission pseudorange (C: `satposs`, `src/ephemeris.c:781`).
    ///
    /// The pseudorange of a satellite and its code are those of the slot 0, and the
    /// transmission time uses the first slot that has a value: with a code selection of the
    /// epoch ([`ObsEpoch::code_selection`], files of RINEX 2.12 and later and RINEX 3) the
    /// selected code of the first frequency ([`SatObs::pseudorange`]) and
    /// [`SatObs::transmission_pseudorange`]; a satellite whose selected code has no value is
    /// not used, even when another code of the frequency has one (C: `prange`,
    /// `src/pntpos.c:123`). Without a selection (older files, receiver decoders) the best
    /// code of the first frequency is used (see [`CodeSelection`]).
    ///
    /// The first solve of the epoch starts at the engine position (0 at the start; the
    /// position of the last converged solve, also of one with a bad geometry, or of the last
    /// accepted RAIM trial). The clock values start at 0 in each call and are kept over the
    /// iterations. It ends with the update below 1e-4 m, after at most 10 iterations. At
    /// convergence the engine position is set before the geometry is checked, so a solution
    /// with a bad geometry still moves the start of the next epoch (C: `src/pntpos.c:450`).
    ///
    /// RAIM ([`SppOptions::raim`], C: `raim_fde`, `src/pntpos.c:471-547`) runs only when the
    /// first solve fails with any error and the epoch has 6 or more records of the systems of
    /// the options (C: `src/pntpos.c:689`). The records without a satellite state count; the
    /// number 6 changes no result, because a trial has one record less and needs 5 used
    /// satellites (C: `src/pntpos.c:511`). Trial `i` solves again without the record `i`
    /// (one record, not one satellite), in the order of the records, with the same satellite
    /// states and clock values 0. The first trial starts at (0, 0, 0), and each later trial
    /// at the position of the last trial that converged, also one that was then rejected for
    /// its geometry or its number of satellites (C: `sol_e` is zero once per call,
    /// `src/pntpos.c:478`). A trial that fails with an error is skipped. A trial with fewer
    /// than 5 used satellites is skipped. Of the other trials, the one with the smallest rms
    /// of the residuals is kept: the rms is the root of the mean of the squares of the
    /// residuals after the clock values, without weights, of the used records of the last
    /// iteration of the trial, and it must not be above the best so far (100 m at the start),
    /// so an equal rms of a later trial wins (C: `src/pntpos.c:506-520`; for two records of
    /// one satellite side by side see K13 below). A trial with as many
    /// used satellites as states has residuals of about 0 and wins over every other trial (C
    /// does the same). The solution of the kept trial is returned with
    /// [`Solution::raim_excluded`] set, and the engine position is the position of that
    /// trial. When no trial is kept, the error of the first solve is returned and the engine
    /// position stays as the first solve left it (C: `msg` keeps the message of the first
    /// `estpos`, `src/pntpos.c:535`, which `rtkpos` writes, `src/rtkpos.c:2374-2375`). A
    /// solve that succeeds at first does not run RAIM, so with a valid first solution RAIM
    /// changes nothing, also when the residuals are large.
    ///
    /// The velocity ([`Solution::velocity`]) is estimated after a valid position, also after a
    /// kept RAIM trial, from the Doppler of the used records of that solution (C: `estvel`,
    /// `src/pntpos.c:598-630`, called at 693-695): four states, the velocity and the clock
    /// drift, by least squares with the standard deviation of 1 Hz for each Doppler. The
    /// Doppler of a record is [`SatObs::doppler`] of the first frequency index, and its
    /// frequency is the one of the code of the pseudorange. After a kept trial the records and
    /// look angles are those of the trial, mapped back to the list of the records (C:
    /// `src/pntpos.c:523-528`).
    ///
    /// Each iteration estimates the position, the clock of GPS and SBAS when a satellite of
    /// one of them is used, and the clock value of each other group that has a used
    /// satellite. The residual of a satellite takes the clock of GPS and SBAS and the value of
    /// its group (C: `src/pntpos.c:335` and `344-350`). When no GPS or SBAS satellite is
    /// used in any iteration, the clock of GPS is not estimated: `clock_bias` is 0.0, the
    /// time of the solution is the observation time, and each value of
    /// [`Solution::time_offsets`] is the whole receiver clock bias of its system.
    ///
    /// Errors: [`Error::NoObservations`] when no record of the epoch belongs to a system of
    /// the options (C: `n<=0`, `src/pntpos.c:659`); [`Error::TooFewSatellites`] when an
    /// iteration has fewer used satellites than 3 plus the number of groups with a used
    /// satellite (C: `nv<NX`, `src/pntpos.c:421`, where the constraint rows count);
    /// [`Error::SingularMatrix`] (C: `lsq error`, line 432); [`Error::NotConverged`]
    /// (C: line 466); [`Error::BadGeometry`] when the GDOP of the used satellites is
    /// not above 0 or is above 30 (C: `valsol`, `src/pntpos.c:393-397`).
    ///
    /// The group delay of a satellite is the one of `SatState::group_delay` (the first
    /// record, C `gettgd`); see the module text for the rules of each system. The
    /// ionosphere model is the one of GPS for every system, scaled by the frequency of the
    /// code (the GLONASS channel is the one of the first record, C `sat2freq`). NavIC is
    /// not checked against the output of the C program.
    ///
    /// Differences from C, besides K10 and K11 (K13 is the last bullet; K14 is the one before):
    ///
    /// * C reads only the first 96 observations (`MAXOBS`, `src/pntpos.c:293`; the velocity
    ///   estimate too, `resdop`, `src/pntpos.c:561`, difference D6); this function has no
    ///   limit.
    /// * The chi-square test of `valsol` (`src/pntpos.c:382-385`) only writes a warning
    ///   in C and is not ported.
    /// * The normal matrix is inverted as in C `matinv`, but with the reduced system
    ///   of the states (K11); the last bits can differ there. A normal matrix or an inverse
    ///   with a value that is not finite gives [`Error::SingularMatrix`]; C goes on.
    /// * D5: [`Solution::velocity`] is `None` where C has no velocity result (fewer than 4
    ///   rows, `src/pntpos.c:611`; a failed least squares, 615; no convergence, 608-630). C
    ///   prints a velocity 0 and the standard deviations of the `qv` that C still holds: the
    ///   one of the last epoch with a velocity, or 0 after a kept RAIM trial
    ///   (`src/pntpos.c:450`, `478`, `531`, `622-627`).
    /// * SBAS ranging is not ported: [`Navigation::satellite_state`] gives no state for SBAS.
    /// * K14: the satellite velocity and clock drift are the difference of two states 1 ms
    ///   apart, as in C (`src/ephemeris.c:554`, `588`, `589`). A difference in the last bits
    ///   of a satellite position is divided by that 1 ms in the velocity, so the receiver
    ///   velocity can differ from C by more than the last bits. The reference test compares
    ///   it within one print step of the `.pos` file.
    /// * K13: in a RAIM trial with two records of one satellite side by side, C also reads
    ///   the slot of the second record for `nvsat`, the rms, the GDOP and the velocity
    ///   (`estvel` takes `vsat` and `azel` of the kept trial, `src/pntpos.c:523-528`).
    ///   `rescode` does not write that slot (`src/pntpos.c:300-305`), so `vsat_e` and `resp_e`
    ///   hold the values of an earlier trial or were never set (`src/pntpos.c:487`,
    ///   `506-510`), and `azel_e` holds zero or the values of an earlier trial (`src/pntpos.c:486`,
    ///   `387-393`). This function uses only the rows of the trial.
    ///
    /// The satellites are taken in the order of `epoch.satellites`. C sorts the
    /// observations by time and satellite and removes duplicates before `pntpos`
    /// (`sortobs`, `src/rtkcmn.c:3110`, called by `readobsnav` in `src/postpos.c:782`); the
    /// RINEX reader of `rtklib2-formats` gives epochs in that order. The duplicate rule
    /// of `rescode` only sees records that stand side by side.
    ///
    /// Input that is not finite (NaN or infinity in a pseudorange or an ephemeris
    /// value) never panics; the epoch gives an error. A Doppler that is not finite does not
    /// change the position. In a record that the velocity uses (see [`Solution::velocity`])
    /// it gives `velocity` `None`.
    ///
    /// [`ObsEpoch::code_selection`]: crate::obs::ObsEpoch::code_selection
    /// [`SatObs::pseudorange`]: crate::obs::SatObs::pseudorange
    /// [`SatObs::doppler`]: crate::obs::SatObs::doppler
    /// [`SatObs::transmission_pseudorange`]: crate::obs::SatObs::transmission_pseudorange
    /// [`CodeSelection`]: crate::obs::CodeSelection
    pub fn solve(&mut self, epoch: &ObsEpoch, nav: &Navigation) -> Result<Solution, Error> {
        let sats = self.records(epoch, nav);
        if sats.is_empty() {
            return Err(Error::NoObservations);
        }
        self.solve_records(epoch.time, sats, nav.klobuchar())
    }

    /// The records of the systems of the options with the data that `satposs` and `prange`
    /// give, in the order of the epoch.
    fn records(&self, epoch: &ObsEpoch, nav: &Navigation) -> Vec<SatData> {
        let selection = epoch.code_selection.as_ref();
        let mut sats = Vec::new();
        for obs in &epoch.satellites {
            if !self.options.systems.contains(&obs.satellite.system()) {
                continue;
            }
            let state = obs
                .transmission_pseudorange(selection)
                .and_then(|pr| nav.satellite_state(obs.satellite, epoch.time, pr));
            sats.push(SatData {
                satellite: obs.satellite,
                state,
                observation: obs.pseudorange(0, selection),
                channel: nav.glonass_channel(obs.satellite),
                doppler: obs.doppler(0, selection).map(|(_, doppler)| doppler),
            });
        }
        sats
    }

    /// [`Spp::solve`] for the RTK engine: it sets the start position (C: `sol->rr`), runs the
    /// same solve and also gives what C keeps in `sol`, `azel_`, `vsat` and `resp` (see
    /// [`SppForRtk`]). An epoch without records of the systems gives
    /// [`Error::NoObservations`] and no records.
    pub(crate) fn solve_for_rtk(
        &mut self,
        start: [f64; 3],
        epoch: &ObsEpoch,
        nav: &Navigation,
    ) -> SppForRtk {
        self.position = start;
        let sats = self.records(epoch, nav);
        if sats.is_empty() {
            return Self::for_rtk(
                epoch.time,
                &sats,
                Err(Error::NoObservations),
                Kept::default(),
            );
        }
        self.solve_detail(epoch.time, sats, nav.klobuchar())
    }

    /// [`Spp::solve_kept`] with the data that C keeps, for [`Spp::solve_for_rtk`] (see
    /// [`SppForRtk`]).
    fn solve_detail(
        &mut self,
        time: Time,
        mut sats: Vec<SatData>,
        klobuchar: Option<&Klobuchar>,
    ) -> SppForRtk {
        let mut kept = Kept::default();
        let result = self.solve_kept(time, &mut sats, klobuchar, Some(&mut kept));
        Self::for_rtk(time, &sats, result, kept)
    }

    /// The first solve of an epoch and, when it fails and [`SppOptions::raim`] is set, the
    /// RAIM trials; see [`Spp::solve`]. `sats` are the records of the epoch in the order of
    /// the observations.
    ///
    /// C: `pntpos`, `src/pntpos.c:686-691`: `estpos`, then `raim_fde` when `estpos` failed.
    fn solve_records(
        &mut self,
        time: Time,
        mut sats: Vec<SatData>,
        klobuchar: Option<&Klobuchar>,
    ) -> Result<Solution, Error> {
        self.solve_kept(time, &mut sats, klobuchar, None)
    }

    /// [`Spp::solve_records`]. With `kept`, it also stores what C keeps in `sol`, `azel`,
    /// `vsat` and `resp` (see [`SppForRtk`]); without it nothing of that is built. After a
    /// kept RAIM trial the look angles of every record but the dropped one, and the used
    /// records, are those of the trial; the dropped record keeps the angles it had before
    /// that trial (C: `src/pntpos.c:523-534`). `sats` is the same after the call.
    fn solve_kept(
        &mut self,
        time: Time,
        sats: &mut Vec<SatData>,
        klobuchar: Option<&Klobuchar>,
        mut kept: Option<&mut Kept>,
    ) -> Result<Solution, Error> {
        let mask = self.options.elevation_mask;
        let first = Self::estimate_into(
            &mut self.position,
            mask,
            time,
            sats,
            klobuchar,
            kept.as_deref_mut(),
        );
        let error = match first {
            Ok((mut solution, _, used)) => {
                // C: `estvel` after a valid `estpos`, `src/pntpos.c:693-695`.
                solution.velocity = estimate_velocity(&solution.position, sats, &used);
                return Ok(solution);
            }
            Err(error) => error,
        };
        if !(self.options.raim && sats.len() >= RAIM_MIN_RECORDS) {
            return Err(error);
        }
        // C: `raim_fde`, `src/pntpos.c:471-547`. `sol_e` is zero once per call
        // (`src/pntpos.c:478`): the first trial starts at (0, 0, 0) and a later trial at the
        // position of the last trial that converged.
        let mut chain = [0.0; POSITION_STATES];
        let mut best: Option<(Solution, Vec<UsedRecord>)> = None;
        let mut best_rms = RAIM_START_RMS;
        for i in 0..sats.len() {
            // The trial drops the record i (`src/pntpos.c:489-499`).
            let dropped = sats.remove(i);
            let mut trial_kept = kept.is_some().then(Kept::default);
            let trial =
                Self::estimate_into(&mut chain, mask, time, sats, klobuchar, trial_kept.as_mut());
            sats.insert(i, dropped);
            let Ok((mut solution, residuals, mut used)) = trial else {
                continue;
            };
            if solution.satellites < RAIM_MIN_SATELLITES {
                continue;
            }
            // C: `rms_e` is the sum of the squares in record order, then the root of the mean
            // (`src/pntpos.c:506-516`).
            let mut sum = 0.0;
            for residual in &residuals {
                sum += sqr(*residual);
            }
            let rms = math::sqrt(sum / solution.satellites as f64);
            if !is_not_worse(rms, best_rms) {
                continue;
            }
            solution.raim_excluded = Some(sats[i].satellite);
            self.position = solution.position;
            best_rms = rms;
            // The trial list lacks the record i: the records from i on move back by one
            // place (C: the copy of `vsat_e` and `azel_e` to every record except `i`,
            // `src/pntpos.c:523-528`).
            for record in &mut used {
                if record.record >= i {
                    record.record += 1;
                }
            }
            if let (Some(kept), Some(trial_kept)) = (kept.as_deref_mut(), trial_kept) {
                kept.estimate = trial_kept.estimate;
                // C copies `azel` of every record but `i`; the record `i` keeps its angles.
                let places = (0..sats.len()).filter(|&j| j != i);
                for (place, look) in places.zip(trial_kept.looks) {
                    kept.looks[place] = look;
                }
                kept.rows = used
                    .iter()
                    .zip(&residuals)
                    .map(|(record, &residual)| (record.record, residual))
                    .collect();
            }
            best = Some((solution, used));
        }
        // C: `estvel` after the kept trial, `src/pntpos.c:693-695`.
        let (mut solution, used) = best.ok_or(error)?;
        solution.velocity = estimate_velocity(&solution.position, sats, &used);
        Ok(solution)
    }

    /// Joins the result and the kept data to the output of [`Spp::solve_for_rtk`].
    fn for_rtk(
        time: Time,
        sats: &[SatData],
        result: Result<Solution, Error>,
        kept: Kept,
    ) -> SppForRtk {
        let records = sats
            .iter()
            .zip(&kept.looks)
            .enumerate()
            .map(|(i, (sat, &azel))| {
                let row = kept.rows.iter().find(|(record, _)| *record == i);
                RecordForRtk {
                    satellite: sat.satellite,
                    azel,
                    used: row.is_some(),
                    residual: row.map_or(0.0, |&(_, residual)| residual),
                }
            });
        SppForRtk {
            result,
            time: kept
                .estimate
                .as_ref()
                .map_or(time, |solution| solution.time),
            records: records.collect(),
            estimate: kept.estimate,
        }
    }

    /// [`Spp::estimate_into`] without the data of C `sol`, `azel`, `vsat` and `resp`.
    #[cfg(test)]
    fn estimate(
        position: &mut [f64; POSITION_STATES],
        elevation_mask: f64,
        time: Time,
        sats: &[SatData],
        klobuchar: Option<&Klobuchar>,
    ) -> Result<(Solution, Vec<f64>, Vec<UsedRecord>), Error> {
        Self::estimate_into(position, elevation_mask, time, sats, klobuchar, None)
    }

    /// The iteration of C `estpos` (`src/pntpos.c:401-470`) and the check of `valsol` for the
    /// records of one epoch; see [`Spp::solve`].
    ///
    /// `position` is the start and, at convergence, the end position (C: `sol->rr`,
    /// `src/pntpos.c:413` and `450`). The second value is the residual of each used record
    /// of the last iteration, in record order (C: `resp`, `src/pntpos.c:353`). The third
    /// value lists the used records of the last iteration with their look angles, in record
    /// order (C: `vsat` and `azel`, `src/pntpos.c:294` and `353`); the velocity estimate
    /// needs them. The velocity of the returned solution is `None`.
    ///
    /// With `kept` it also stores the data that C keeps in `sol`, `azel`, `vsat` and `resp`,
    /// also when the estimate fails (see [`Kept`]); without it nothing is built for them.
    fn estimate_into(
        position: &mut [f64; POSITION_STATES],
        elevation_mask: f64,
        time: Time,
        sats: &[SatData],
        klobuchar: Option<&Klobuchar>,
        mut kept: Option<&mut Kept>,
    ) -> Result<(Solution, Vec<f64>, Vec<UsedRecord>), Error> {
        if let Some(kept) = kept.as_deref_mut() {
            *kept = Kept {
                looks: vec![None; sats.len()],
                ..Kept::default()
            };
        }
        let mut x = [0.0; NX];
        x[..POSITION_STATES].copy_from_slice(position);
        for iteration in 0..MAX_ITERATIONS {
            let (rows, azels) = rescode_with_looks(
                iteration,
                sats,
                &x,
                time,
                klobuchar,
                elevation_mask,
                kept.as_deref_mut()
                    .map_or(&mut [][..], |k| &mut k.looks[..]),
            );
            if let Some(kept) = kept.as_deref_mut() {
                kept.rows = rows.iter().map(|row| (row.record, row.v)).collect();
            }
            let mut used_groups = [false; CLOCK_GROUPS];
            for row in &rows {
                used_groups[row.group] = true;
            }
            let group_count = used_groups.iter().filter(|used| **used).count();
            if rows.len() < POSITION_STATES + group_count {
                return Err(Error::TooFewSatellites { used: rows.len() });
            }
            // The states of this iteration: the position and the clock of each group with a
            // used satellite, in the order of the columns of C.
            let mut columns: Vec<usize> = (0..POSITION_STATES).collect();
            for (group, used) in used_groups.iter().enumerate() {
                if *used {
                    columns.push(POSITION_STATES + group);
                }
            }
            let n = columns.len();
            // weight by the standard deviation (C: `src/pntpos.c:427-430`)
            let weighted: Vec<(Vec<f64>, f64)> = rows
                .iter()
                .map(|row| {
                    let sig = math::sqrt(row.var);
                    (
                        columns.iter().map(|&c| row.h[c] / sig).collect(),
                        row.v / sig,
                    )
                })
                .collect();
            let (dx, q) = least_squares(&weighted, n).ok_or(Error::SingularMatrix)?;
            for (&column, update) in columns.iter().zip(&dx) {
                x[column] += update;
            }
            if norm(&dx) < CONVERGENCE_LIMIT {
                // C sets the position before it validates the solution (`src/pntpos.c:450`).
                *position = [x[0], x[1], x[2]];
                let gdop = dops(&azels, elevation_mask).map(|d| d.gdop);
                let geometry_ok = matches!(gdop, Some(g) if g > 0.0 && g <= MAX_GDOP);
                // Without `kept` nothing reads the `Solution` on this path, so the test comes
                // first and nothing is built (before RR-64 the test came first).
                if kept.is_none() && !geometry_ok {
                    return Err(Error::BadGeometry { gdop });
                }
                let time_offsets = OFFSET_SYSTEMS
                    .iter()
                    .enumerate()
                    .filter(|(index, _)| used_groups[index + 1])
                    .map(|(index, &system)| TimeOffset {
                        system,
                        offset: x[POSITION_STATES + 1 + index] / CLIGHT,
                    })
                    .collect();
                let solution = Solution {
                    time: time + (-x[3] / CLIGHT),
                    position: *position,
                    // C: `qr[3]=Q[1]`, `qr[4]=Q[2+NX]`, `qr[5]=Q[2]`, `src/pntpos.c:451-454`.
                    covariance: [
                        [q[0], q[n], q[2 * n]],
                        [q[n], q[n + 1], q[2 * n + 1]],
                        [q[2 * n], q[2 * n + 1], q[2 * n + 2]],
                    ],
                    clock_bias: x[3] / CLIGHT,
                    time_offsets,
                    status: SolutionStatus::Single,
                    satellites: rows.len(),
                    age: None,
                    ratio: None,
                    raim_excluded: None,
                    velocity: None,
                };
                // C writes `sol` before `valsol` (`src/pntpos.c:440-456`).
                if let Some(kept) = kept.as_deref_mut() {
                    kept.estimate = Some(solution.clone());
                }
                if !geometry_ok {
                    return Err(Error::BadGeometry { gdop });
                }
                let residuals = rows.iter().map(|row| row.v).collect();
                let used = rows
                    .iter()
                    .zip(&azels)
                    .map(|(row, &azel)| UsedRecord {
                        record: row.record,
                        azel,
                    })
                    .collect();
                return Ok((solution, residuals, used));
            }
        }
        Err(Error::NotConverged)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::coord::geodetic_to_ecef;
    use crate::ephemeris::Ephemeris;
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
            channel: None,
            doppler: None,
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
        let mut x = [0.0; NX];
        x[..4].copy_from_slice(&[rr[0], rr[1], rr[2], dtr]);
        rescode(iteration, &[sat], &x, time, None, MASK).0
    }

    /// C `varerr` (`src/pntpos.c:66`): `err[1]^2 + err[2]^2/sin(el)`, then `* eratio^2`.
    /// At 30 degrees: (9e-6 + 9e-6/0.5) * 90000 = 2.43. A division by `sin(el)^2`
    /// would give (9e-6 + 9e-6/0.25) * 90000 = 4.05.
    #[test]
    fn variance_divides_by_the_sine_not_its_square() {
        let v = pseudorange_variance(30f64.to_radians(), System::Gps);
        assert!((v - 2.43).abs() < 1e-9, "{v}");
        assert!((v - 4.05).abs() > 1.0);
    }

    /// C `varerr` (`src/pntpos.c:64`): an elevation below 5 degrees counts as 5
    /// degrees. At 5 degrees: (9e-6 + 9e-6/sin 5deg) * 90000. A value of 6 degrees
    /// differs, so the clip is not applied to every elevation.
    #[test]
    fn variance_uses_at_least_five_degrees() {
        let at_five = pseudorange_variance(5f64.to_radians(), System::Gps);
        let expected = (9e-6 + 9e-6 / 5f64.to_radians().sin()) * 90000.0;
        assert!((at_five - expected).abs() < 1e-9);
        assert_eq!(
            pseudorange_variance(2f64.to_radians(), System::Gps),
            at_five
        );
        assert_eq!(pseudorange_variance(-1.0, System::Gps), at_five);
        assert!(pseudorange_variance(6f64.to_radians(), System::Gps) < at_five);
        assert!(pseudorange_variance(f64::NAN, System::Gps).is_nan());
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
        let expected_var = 5.76 + 0.09 + pseudorange_variance(el, System::Gps);
        assert_eq!(rows[0].var, expected_var);
        // the design row is [-e, 1] and 0 in the columns of the other groups
        let (_, e) = geometric_distance(&rs, &rr).unwrap();
        assert_eq!(
            rows[0].h,
            [-e[0], -e[1], -e[2], 1.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        );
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
            5.76 + 0.09 + vion + vtrp + pseudorange_variance(el, System::Gps)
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
        let mut x = [0.0; NX];
        x[..3].copy_from_slice(&rr);
        let sat = || sat_data(3, Some(state), Some(2.1e7));
        let run =
            |mask: f64, x: &[f64; NX]| rescode(0, &[sat()], x, epoch_time(), None, mask).0.len();
        assert_eq!(run(el, &x), 1);
        assert_eq!(run(f64::from_bits(el.to_bits() + 1), &x), 0);
        // from the origin: no mask applies
        assert_eq!(run(el, &[0.0; NX]), 1);
        assert_eq!(run(1.5, &[0.0; NX]), 1);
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
            channel: None,
            doppler: None,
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
        let mut x = [0.0; NX];
        x[..3].copy_from_slice(&rr);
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

    fn galileo_only_epoch() -> ObsEpoch {
        ObsEpoch {
            time: epoch_time(),
            satellites: vec![SatObs {
                satellite: Satellite::new(System::Galileo, 1).unwrap(),
                signals: vec![SignalObs {
                    code: Code::L1C,
                    pseudorange: Some(2.1e7),
                    phase: None,
                    doppler: None,
                    snr: None,
                    lli: 0,
                }],
            }],
            code_selection: None,
        }
    }

    /// C `postpos` keeps only the records of the `navsys` systems and skips an epoch
    /// with none (`src/postpos.c:457-461`): with the option `[Gps]` a Galileo-only epoch has
    /// no observation (`pntpos` gets `n<=0`, `src/pntpos.c:659`). With the default systems
    /// the Galileo record stays; the navigation data has no record for it, so `ephclk`
    /// fails (`src/ephemeris.c:818-821`), `rs` stays 0, `geodist` rejects it
    /// (`src/pntpos.c:310`) and `nv` is 6 (the constraint rows), below `NX` = 9
    /// (`src/pntpos.c:421`): no satellite is used. An empty epoch has no observation for
    /// any options.
    #[test]
    fn epoch_without_records_of_the_systems_has_no_observations() {
        let nav = Navigation::new(Vec::new(), None);
        let epoch = galileo_only_epoch();
        let options = SppOptions {
            systems: vec![System::Gps],
            ..SppOptions::default()
        };
        assert_eq!(
            Spp::new(options).solve(&epoch, &nav),
            Err(Error::NoObservations)
        );
        let options = SppOptions {
            systems: vec![System::Gps, System::Qzss],
            ..SppOptions::default()
        };
        assert_eq!(
            Spp::new(options).solve(&epoch, &nav),
            Err(Error::NoObservations)
        );
        assert_eq!(
            Spp::new(SppOptions::default()).solve(&epoch, &nav),
            Err(Error::TooFewSatellites { used: 0 })
        );
        let empty = ObsEpoch {
            satellites: Vec::new(),
            ..epoch
        };
        assert_eq!(
            Spp::new(SppOptions::default()).solve(&empty, &nav),
            Err(Error::NoObservations)
        );
    }

    /// C: `navsys` default of `rnx2rtkp` is GPS, GLONASS, Galileo and BeiDou
    /// (`app/consapp/rnx2rtkp/rnx2rtkp.c:195-197`): QZSS, NavIC and SBAS are not in it.
    #[test]
    fn default_systems_are_those_of_rnx2rtkp() {
        assert_eq!(
            SppOptions::default().systems,
            vec![
                System::Gps,
                System::Glonass,
                System::Galileo,
                System::BeiDou
            ]
        );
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
            time_offsets: Vec::new(),
            status: SolutionStatus::Single,
            satellites: 4,
            age: None,
            ratio: None,
            raim_excluded: None,
            velocity: None,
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

    // ---- rules of the systems ----

    fn code_of(system: System) -> Code {
        match system {
            System::BeiDou => Code::L2I,
            System::Navic => Code::L5A,
            _ => Code::L1C,
        }
    }

    /// A record of any system; `number` is 1 for the first satellite of the system. A GLONASS
    /// satellite has the channel 0.
    fn sat_in(system: System, number: u8, state: Option<SatState>, pr: Option<f64>) -> SatData {
        let first_prn = match system {
            System::Qzss => 193,
            System::Sbas => 120,
            _ => 1,
        };
        SatData {
            satellite: Satellite::new(system, first_prn + number - 1).unwrap(),
            state,
            observation: pr.map(|p| (code_of(system), p)),
            channel: (system == System::Glonass).then_some(0),
            doppler: None,
        }
    }

    const ALL_SYSTEMS: [System; 7] = [
        System::Gps,
        System::Glonass,
        System::Galileo,
        System::Qzss,
        System::BeiDou,
        System::Navic,
        System::Sbas,
    ];

    /// Bound for a compared sum of variances (about 8 m2): the two sums can differ in the
    /// last bits, and the elevation goes through trigonometric functions.
    const SUM_BOUND: f64 = 1e-12;

    /// C `varerr` (`src/pntpos.c:55-63`, `src/rtklib.h:121-127`): the factor is GPS 1.0,
    /// GLONASS 1.5, SBAS 3.0, BeiDou 1.0, QZSS 1.0, NavIC 1.5; Galileo has no case and takes
    /// the default, the factor of GPS (1.0). `SQR(fact)*varr` with `varr` 2.43 at 30 degrees
    /// (see `variance_divides_by_the_sine_not_its_square`): 2.43 for the factor 1.0, 2.25 *
    /// 2.43 = 5.4675 for 1.5 and 9 * 2.43 = 21.87 for 3.0.
    #[test]
    fn error_factor_depends_on_the_system() {
        let el = 30f64.to_radians();
        for (system, expected) in [
            (System::Gps, 2.43),
            (System::Glonass, 5.4675),
            (System::Galileo, 2.43),
            (System::Qzss, 2.43),
            (System::BeiDou, 2.43),
            (System::Navic, 5.4675),
            (System::Sbas, 21.87),
        ] {
            let v = pseudorange_variance(el, system);
            assert!((v - expected).abs() < 1e-9, "{system:?}: {v}");
        }
        // The row of a GLONASS satellite has the variance `vare + 0.3^2 + varerr` with the
        // factor 1.5, the row of a GPS satellite at the same place with the factor 1.0.
        let rr = receiver();
        let rs = satellite_above(37.0, 140.0);
        let (_, _, el, _) = look(&rr, &rs);
        let mut x = [0.0; NX];
        x[..3].copy_from_slice(&rr);
        let var = |system| {
            let sat = sat_in(system, 3, Some(healthy_state(rs)), Some(2.1e7));
            rescode(0, &[sat], &x, epoch_time(), None, MASK).0[0].var
        };
        let gps = var(System::Gps);
        assert_eq!(gps, 5.76 + 0.09 + pseudorange_variance(el, System::Gps));
        let glonass = var(System::Glonass);
        assert!((glonass - (5.76 + 0.09 + 2.25 * (gps - 5.76 - 0.09))).abs() < SUM_BOUND);
        assert!(var(System::Glonass) > gps + 0.1);
    }

    /// C `satexclude` (`src/rtkcmn.c:542-551`): GLONASS is unhealthy when `(svh & 9) != 0
    /// || (svh & 6) == 4`: 1 (bit 0), 8 (bit 3) and 4 are excluded; 2 and 6 are not. QZSS
    /// masks bit 0 (`svh&=0xFE`): 1 is used, 2 is excluded. Every other system is
    /// excluded by any `svh` (`else if (svh)`): GPS 1 and 2, Galileo 16 and 130 (the values of
    /// E14 and E18 in the STR1 file) and also Galileo 1, which QZSS would mask. The same
    /// value gives a different result in two systems.
    #[test]
    fn health_rule_depends_on_the_system() {
        let rr = receiver();
        let rs = satellite_above(37.0, 140.0);
        let used = |system: System, svh: u32| {
            let mut state = healthy_state(rs);
            state.health = svh;
            let mut x = [0.0; NX];
            x[..3].copy_from_slice(&rr);
            let sat = sat_in(system, 3, Some(state), Some(2.1e7));
            rescode(0, &[sat], &x, epoch_time(), None, MASK).0.len() == 1
        };
        for (svh, expected) in [
            (0, true),
            (1, false),
            (8, false),
            (4, false),
            (2, true),
            (6, true),
        ] {
            assert_eq!(used(System::Glonass, svh), expected, "GLONASS {svh}");
        }
        // 9 and 5: bits of the mask 9; 3: bit 0 and 1
        for svh in [9, 5, 3, 12] {
            assert!(!used(System::Glonass, svh), "GLONASS {svh}");
        }
        assert!(used(System::Qzss, 1));
        assert!(!used(System::Qzss, 2));
        assert!(!used(System::Qzss, 3));
        assert!(!used(System::Qzss, 130));
        for system in [System::Gps, System::Galileo, System::BeiDou, System::Navic] {
            for svh in [1, 2, 16, 130] {
                assert!(!used(system, svh), "{system:?} {svh}");
            }
            assert!(used(system, 0), "{system:?}");
        }
        // The same values with the system GLONASS: 2 is used there, not in GPS.
        assert!(used(System::Glonass, 2) && !used(System::Gps, 2));
    }

    /// C `satexclude` (`src/rtkcmn.c:552`): a variance above 300^2 excludes a satellite of
    /// every system, and exactly 300^2 does not.
    #[test]
    fn large_variance_excludes_in_every_system() {
        let rr = receiver();
        let rs = satellite_above(37.0, 140.0);
        let mut x = [0.0; NX];
        x[..3].copy_from_slice(&rr);
        for system in ALL_SYSTEMS {
            let count = |variance: f64| {
                let mut state = healthy_state(rs);
                state.variance = variance;
                let sat = sat_in(system, 3, Some(state), Some(2.1e7));
                rescode(0, &[sat], &x, epoch_time(), None, MASK).0.len()
            };
            assert_eq!(count(90000.0), 1, "{system:?}");
            assert_eq!(count(90000.0 + 1e-9), 0, "{system:?}");
        }
    }

    /// C `rescode` (`src/pntpos.c:344-350`): the row of a satellite of a group other than
    /// GPS and SBAS subtracts the state of its group and has 1.0 in its column; column 3
    /// is 1.0 in every row (`src/pntpos.c:340-342`). The five states have five different
    /// values, so a row that takes the state of another group differs.
    #[test]
    fn a_row_takes_the_clock_value_of_its_group() {
        let rr = receiver();
        let rs = satellite_above(37.0, 140.0);
        let (r, _, _, _) = look(&rr, &rs);
        let mut x = [0.0; NX];
        x[..3].copy_from_slice(&rr);
        x[3] = 100.0;
        for (column, value) in [
            (4, 1000.0),
            (5, 2000.0),
            (6, 3000.0),
            (7, 4000.0),
            (8, 5000.0),
        ] {
            x[column] = value;
        }
        let pr = 2.1e7;
        for (system, group) in [
            (System::Gps, 0),
            (System::Sbas, 0),
            (System::Glonass, 1),
            (System::Galileo, 2),
            (System::BeiDou, 3),
            (System::Navic, 4),
            (System::Qzss, 5),
        ] {
            let sat = sat_in(system, 3, Some(healthy_state(rs)), Some(pr));
            let rows = rescode(0, &[sat], &x, epoch_time(), None, MASK).0;
            assert_eq!(rows.len(), 1, "{system:?}");
            let row = &rows[0];
            assert_eq!(row.group, group, "{system:?}");
            let group_value = if group == 0 { 0.0 } else { x[3 + group] };
            assert_eq!(row.v, pr - (r + 100.0) - group_value, "{system:?}");
            let mut expected = [0.0; NX];
            let (_, e) = geometric_distance(&rs, &rr).unwrap();
            expected[..3].copy_from_slice(&[-e[0], -e[1], -e[2]]);
            expected[3] = 1.0;
            if group > 0 {
                expected[3 + group] = 1.0;
            }
            assert_eq!(row.h, expected, "{system:?}");
        }
    }

    /// C `prange` single frequency (`src/pntpos.c:161-190`). The numbers are worked out
    /// from the C lines with `CLIGHT` 299792458 and a delay of 1e-8 s, which is 2.99792458 m.
    /// Every pair of inputs that the code could mix has two different values: `tgd1` 1e-8
    /// and `tgd2` 3e-8, `e1_e5a` 1e-8 and `e1_e5b` 3e-8.
    ///
    /// * GPS and QZSS (164-166): `P1-b1`, 2.99792458 m less.
    /// * GLONASS (168-171): `b1=-dtaun*c` is -2.99792458; `gamma=(1.602/1.246)^2`, that is
    ///   `(9/7)^2 = 81/49`; `gamma-1` is 32/49; `P1-b1/(gamma-1)` is 2.99792458 * 49/32 =
    ///   4.590572 m more. No `dtaun` (a record before RINEX 3.05) gives no correction.
    /// * Galileo (173-176, no F/NAV selection): `tgd[1]`, the BGD E5b/E1: 3e-8 s is
    ///   8.99377374 m less.
    /// * BeiDou (178-182): the code `L2I` takes `tgd[0]`, TGD1: 2.99792458 m less; another code
    ///   (`L2Q`, `L2X`, `L1P`) takes `tgd[2]` or `tgd[2]+tgd[4]`, which the records do not have.
    /// * NavIC (184-187): `gamma=(2.492028/1.17645)^2` is 4.487029; `P1-gamma*b1` is
    ///   4.487029 * 2.99792458 = 13.45177 m less.
    /// * SBAS (190): `P1`.
    #[test]
    fn group_delays_follow_prange() {
        let p1 = 2.1e7;
        let unit = 2.99792458;
        let check = |system, code, delay: GroupDelay, expected: f64| {
            let got = corrected_pseudorange(system, code, delay, p1);
            assert!(
                (got - (p1 + expected)).abs() < 1e-6,
                "{system:?} {code:?}: {}",
                got - p1
            );
        };
        for system in [System::Gps, System::Qzss] {
            check(system, Code::L1C, GroupDelay::Tgd(1e-8), -unit);
            check(system, Code::L1C, GroupDelay::Tgd(0.0), 0.0);
        }
        check(
            System::Glonass,
            Code::L1C,
            GroupDelay::Glonass { dtaun: Some(1e-8) },
            unit * 49.0 / 32.0,
        );
        check(
            System::Glonass,
            Code::L1C,
            GroupDelay::Glonass { dtaun: None },
            0.0,
        );
        let galileo = GroupDelay::Galileo {
            e1_e5a: 1e-8,
            e1_e5b: 3e-8,
        };
        check(System::Galileo, Code::L1C, galileo, -3.0 * unit);
        let beidou = GroupDelay::BeiDou {
            tgd1: 1e-8,
            tgd2: 3e-8,
        };
        check(System::BeiDou, Code::L2I, beidou, -unit);
        for code in [Code::L2Q, Code::L2X, Code::L1P, Code::L1C] {
            check(System::BeiDou, code, beidou, 0.0);
        }
        check(
            System::Navic,
            Code::L5A,
            GroupDelay::Tgd(1e-8),
            -13.451774865,
        );
        check(System::Sbas, Code::L1C, GroupDelay::Tgd(1e-8), 0.0);
        // A variant that does not fit the system gives no correction.
        check(System::Gps, Code::L1C, galileo, 0.0);
        check(System::Galileo, Code::L1C, GroupDelay::Tgd(1e-8), 0.0);
        check(System::BeiDou, Code::L2I, galileo, 0.0);
    }

    /// C `sat2freq` (`src/rtkcmn.c:766-785`) and `rescode` (`src/pntpos.c:321-324`): a
    /// GLONASS satellite takes the carrier frequency of its channel, `FREQ1_GLO` plus
    /// `DFRQ1_GLO` times the channel: 1.602e9 + 0.5625e6 * (-4) = 1.59975e9 Hz for channel -4
    /// and 1.602e9 + 0.5625e6 * 2 = 1.603125e9 Hz for channel 2. The ionosphere delay and its
    /// variance scale with `(FREQL1/freq)^2` and its square. No channel gives no frequency:
    /// the satellite is skipped from the iteration 1 on, and used in the iteration 0.
    #[test]
    fn glonass_ionosphere_uses_the_channel() {
        let rr = receiver();
        let rs = satellite_above(70.0, 139.0);
        let (_, az, el, _) = look(&rr, &rs);
        let pos = ecef_to_geodetic(&rr);
        let dion = klobuchar_delay(epoch_time(), None, &pos, az, el);
        let mut x = [0.0; NX];
        x[..3].copy_from_slice(&rr);
        let row = |channel: Option<i32>, iteration: usize| {
            let mut sat = sat_in(System::Glonass, 3, Some(healthy_state(rs)), Some(2.1e7));
            sat.channel = channel;
            rescode(iteration, &[sat], &x, epoch_time(), None, MASK).0
        };
        let a = row(Some(-4), 1);
        let b = row(Some(2), 1);
        assert_eq!(a.len(), 1);
        assert_eq!(b.len(), 1);
        // 0.9698140496 and 0.9657349203 (squares of 1.57542e9 over the two frequencies)
        let expected = dion * (0.9698140496196552 - 0.9657349203871277);
        assert!(((b[0].v - a[0].v) - expected).abs() < 1e-9);
        assert!(expected.abs() > 1e-3);
        assert!((a[0].var - b[0].var).abs() > 1e-6);
        assert_eq!(row(None, 1).len(), 0);
        assert_eq!(row(None, 0).len(), 1);
        // a channel outside -7 to 6 has no frequency (`code2freq_GLO` returns -1)
        assert_eq!(row(Some(7), 1).len(), 0);
    }

    // ---- solutions of several systems ----

    /// Twelve points (latitude, longitude in degrees) near the receiver (35 N, 139 E); a
    /// satellite 20200 km above each has an elevation of more than 20 degrees.
    const POINTS: [(f64, f64); 12] = [
        (35.3, 139.2),
        (58.0, 139.0),
        (12.0, 139.0),
        (35.0, 168.0),
        (35.0, 110.0),
        (55.0, 160.0),
        (55.0, 118.0),
        (15.0, 160.0),
        (15.0, 118.0),
        (45.0, 150.0),
        (25.0, 128.0),
        (45.0, 128.0),
    ];

    /// Records of the plan `(system, point index, clock value in m)`: the state is healthy
    /// at the point, the pseudorange is the geometric distance plus the clock value (no
    /// atmosphere). A GPS value is the receiver clock; the value of another system is the
    /// receiver clock of GPS plus the time offset, here without the GPS part.
    fn synthetic(plan: &[(System, usize, f64)]) -> Vec<SatData> {
        let rr = receiver();
        plan.iter()
            .enumerate()
            .map(|(number, &(system, point, clock))| {
                let (lat, lon) = POINTS[point];
                let rs = satellite_above(lat, lon);
                let (r, _, el, _) = look(&rr, &rs);
                assert!(el > 20f64.to_radians(), "point {point}");
                let prn = u8::try_from(number + 1).unwrap();
                sat_in(system, prn, Some(healthy_state(rs)), Some(r + clock))
            })
            .collect()
    }

    fn solve_plan(plan: &[(System, usize, f64)]) -> Result<Solution, Error> {
        let sats = synthetic(plan);
        Spp::new(SppOptions::default()).solve_records(epoch_time(), sats, None)
    }

    fn distance_to_receiver(solution: &Solution) -> f64 {
        let rr = receiver();
        let d = [
            solution.position[0] - rr[0],
            solution.position[1] - rr[1],
            solution.position[2] - rr[2],
        ];
        norm(&d)
    }

    /// The pseudoranges have no atmosphere and the engine models one (a few metres), so
    /// the position and the clock values are right within 60 m. The clock values of the
    /// groups are far apart (1000 m to 5000 m), so a value taken for another group is a
    /// failure. Rule 8: the offsets are listed in the C order GLONASS, Galileo, BeiDou,
    /// NavIC, QZSS (`src/pntpos.c:443-448`); the clock of GPS is `clock_bias`.
    #[test]
    fn time_offsets_are_listed_in_the_c_order() {
        use System::{BeiDou, Galileo, Glonass, Gps, Navic, Qzss};
        let plan = [
            (Gps, 0, 300.0),
            (Gps, 1, 300.0),
            (Gps, 2, 300.0),
            (Qzss, 3, 5300.0),
            (Qzss, 4, 5300.0),
            (Glonass, 5, 1300.0),
            (Glonass, 6, 1300.0),
            (Galileo, 7, 2300.0),
            (Galileo, 8, 2300.0),
            (BeiDou, 9, 3300.0),
            (BeiDou, 10, 3300.0),
            (Navic, 11, 4300.0),
        ];
        let solution = solve_plan(&plan).expect("a solution");
        assert!(distance_to_receiver(&solution) < 60.0);
        assert_eq!(solution.satellites, 12);
        let tolerance = 60.0 / CLIGHT;
        assert!((solution.clock_bias - 300.0 / CLIGHT).abs() < tolerance);
        let systems: Vec<System> = solution.time_offsets.iter().map(|t| t.system).collect();
        assert_eq!(systems, [Glonass, Galileo, BeiDou, Navic, Qzss]);
        // The pseudorange of a satellite of another group is the clock of GPS (300 m) plus
        // the offset, so the offsets are 1000 m, 2000 m, 3000 m, 4000 m and 5000 m.
        for (offset, metres) in solution
            .time_offsets
            .iter()
            .zip([1000.0, 2000.0, 3000.0, 4000.0, 5000.0])
        {
            assert!(
                (offset.offset - metres / CLIGHT).abs() < tolerance,
                "{:?}: {}",
                offset.system,
                offset.offset * CLIGHT
            );
        }
        // the time of the solution is the epoch time minus the clock bias
        assert_eq!(solution.time, epoch_time() + (-solution.clock_bias));
    }

    /// Only the groups with a used satellite are listed, and a group without a satellite
    /// does not change the other values. Without a GPS or SBAS satellite `clock_bias` is
    /// 0.0 and the time of the solution is the observation time; the offsets are then the
    /// full clock values. C ties `x[3]` by the constraint row of column 3
    /// (`src/pntpos.c:362-367`), so its update is 0 up to rounding and nothing of it is
    /// printed; the engine does not estimate it.
    #[test]
    fn without_gps_the_clock_bias_stays_zero() {
        use System::{Galileo, Glonass, Qzss};
        let plan = [
            (Glonass, 0, 1000.0),
            (Glonass, 1, 1000.0),
            (Glonass, 2, 1000.0),
            (Qzss, 3, 2000.0),
            (Qzss, 4, 2000.0),
            (Galileo, 5, 3000.0),
            (Galileo, 6, 3000.0),
        ];
        let solution = solve_plan(&plan).expect("a solution");
        assert!(distance_to_receiver(&solution) < 60.0);
        assert_eq!(solution.clock_bias, 0.0);
        assert_eq!(solution.time, epoch_time());
        let listed: Vec<(System, f64)> = solution
            .time_offsets
            .iter()
            .map(|t| (t.system, (t.offset * CLIGHT / 100.0).round() * 100.0))
            .collect();
        assert_eq!(
            listed,
            [(Glonass, 1000.0), (Galileo, 3000.0), (Qzss, 2000.0),]
        );
        // SBAS counts with GPS: its clock is `clock_bias` (C: `else mask[0]=1`).
        let sbas = [
            (System::Sbas, 0, 700.0),
            (System::Sbas, 1, 700.0),
            (System::Sbas, 2, 700.0),
            (System::Sbas, 3, 700.0),
        ];
        let solution = solve_plan(&sbas).expect("a solution");
        assert!((solution.clock_bias * CLIGHT - 700.0).abs() < 60.0);
        assert!(solution.time_offsets.is_empty());
    }

    /// Rule 5: the least number of used satellites is 3 plus the number of groups with a
    /// used satellite (C: `nv>=NX` with the constraint rows, `used + (6 - groups) >= 9`,
    /// `src/pntpos.c:362-367` and `421`). One group: 4 give a solution, 3 do not. Two
    /// groups: 5 give a solution, 4 do not (also without GPS). Three groups: 6 and 5.
    #[test]
    fn the_least_number_of_satellites_is_three_plus_the_groups() {
        use System::{Galileo, Glonass, Gps};
        let ok = |plan: &[(System, usize, f64)]| solve_plan(plan).map(|s| s.satellites);
        let few = |used| Err(Error::TooFewSatellites { used });
        let gps = [(Gps, 0, 0.0), (Gps, 1, 0.0), (Gps, 3, 0.0), (Gps, 4, 0.0)];
        assert_eq!(ok(&gps), Ok(4));
        assert_eq!(ok(&gps[..3]), few(3));
        // two groups
        let mut two = gps.to_vec();
        two.push((Glonass, 5, 500.0));
        assert_eq!(ok(&two), Ok(5));
        assert_eq!(ok(&two[1..]), few(4));
        let no_gps = [
            (Glonass, 0, 0.0),
            (Glonass, 1, 0.0),
            (Glonass, 3, 0.0),
            (Galileo, 4, 500.0),
            (Galileo, 5, 500.0),
        ];
        assert_eq!(ok(&no_gps), Ok(5));
        assert_eq!(ok(&no_gps[1..]), few(4));
        // three groups
        let mut three = two.clone();
        three.push((Galileo, 6, 900.0));
        assert_eq!(ok(&three), Ok(6));
        assert_eq!(ok(&three[1..]), few(5));
        // A group with a satellite that is not used (no state) does not count.
        let mut with_lost = gps.to_vec();
        with_lost.push((Glonass, 5, 500.0));
        let mut sats = synthetic(&with_lost);
        sats[4].state = None;
        assert_eq!(
            Spp::new(SppOptions::default())
                .solve_records(epoch_time(), sats, None)
                .map(|s| s.satellites),
            Ok(4)
        );
    }

    /// Rule 5: a geometry with a GDOP above 30 gives `BadGeometry` (C: `valsol`,
    /// `src/pntpos.c:394-397`). Four satellites within 2 degrees of each other; the
    /// matrix is not singular but the GDOP is far above 30. With a good geometry of the
    /// same number of satellites the same code gives a solution.
    #[test]
    fn a_large_gdop_is_a_bad_geometry() {
        let rr = receiver();
        let close: Vec<SatData> = [(35.0, 139.0), (36.0, 140.0), (35.5, 139.8), (34.5, 138.4)]
            .iter()
            .enumerate()
            .map(|(number, &(lat, lon))| {
                let rs = satellite_above(lat, lon);
                let (r, _, _, _) = look(&rr, &rs);
                let prn = u8::try_from(number + 1).unwrap();
                sat_in(System::Gps, prn, Some(healthy_state(rs)), Some(r))
            })
            .collect();
        let result = Spp::new(SppOptions::default()).solve_records(epoch_time(), close, None);
        match result {
            Err(Error::BadGeometry { gdop: Some(gdop) }) => assert!(gdop > MAX_GDOP, "{gdop}"),
            other => panic!("{other:?}"),
        }
    }

    /// A GLONASS record that is far below the horizon of the receiver: the point opposite to
    /// it on the Earth (35 S, 41 W), so it is below the mask at every later position (the
    /// test result shows it). Its pseudorange is consistent with the true receiver.
    fn below_the_horizon(number: u8, clock: f64) -> SatData {
        let rr = receiver();
        let rs = satellite_above(-35.0, -41.0);
        let (r, _, el, _) = look(&rr, &rs);
        assert!(el < 0.0);
        sat_in(
            System::Glonass,
            number,
            Some(healthy_state(rs)),
            Some(r + clock),
        )
    }

    /// A group that has a row in the iteration 0 and none at convergence. The iteration starts
    /// at the origin (0, 0, 0), where every satellite has the elevation PI/2 (`satazel`,
    /// `src/rtkcmn.c:3620-3622`), so the GLONASS satellite that is below the horizon of the
    /// receiver is used in the iteration 0. From the iteration 1 on the elevation is that of
    /// the position found, below the mask (the test result shows it):
    /// `satazel(...)<opt->elmin` skips it (`src/pntpos.c:311`), so `mask[1]` stays 0 and C
    /// ties column 4 with a constraint row (`src/pntpos.c:362-367`). By hand, in the last
    /// iteration: 5 GPS rows and 5 constraint rows give `nv` = 10, not below `NX` = 9
    /// (`src/pntpos.c:421`); the count `ns` of used satellites is 5 (`src/pntpos.c:353`).
    /// The group is not in the offsets, and `satellites` is the 5 rows of the last
    /// iteration, not the 6 of the first.
    #[test]
    fn a_group_that_loses_its_only_row_is_not_listed() {
        use System::Gps;
        let mut sats = synthetic(&[
            (Gps, 0, 300.0),
            (Gps, 1, 300.0),
            (Gps, 2, 300.0),
            (Gps, 3, 300.0),
            (Gps, 4, 300.0),
        ]);
        sats.push(below_the_horizon(1, 1300.0));
        // Premise: at the origin every satellite is seen at PI/2 (`src/rtkcmn.c:3620-3622`),
        // so the mask drops no row (`src/pntpos.c:311`): 6 rows in the iteration 0.
        assert_eq!(
            rescode(0, &sats, &[0.0; NX], epoch_time(), None, MASK)
                .0
                .len(),
            6
        );
        let solution = Spp::new(SppOptions::default())
            .solve_records(epoch_time(), sats, None)
            .expect("a solution");
        assert!(solution.time_offsets.is_empty());
        assert_eq!(solution.satellites, 5);
        assert!(distance_to_receiver(&solution) < 60.0);
        assert!((solution.clock_bias * CLIGHT - 300.0).abs() < 60.0);
    }

    /// The same loss makes the rows too few in the iteration 1. Three GPS rows and one GLONASS
    /// row above the mask, plus the GLONASS satellite below the horizon: the iteration 0 has
    /// 5 rows and 2 groups, so `nv` = 5 + 4 = 9, not below `NX` (`src/pntpos.c:421`). In the
    /// iteration 1 the satellite below the horizon is skipped (`src/pntpos.c:311`): 4 rows and
    /// 2 groups give `nv` = 4 + 4 = 8 < 9, "lack of valid sats ns=8" (`src/pntpos.c:422`).
    /// The count of this port is the number of used satellites of the current iteration, 4.
    #[test]
    fn the_rows_of_the_current_iteration_decide() {
        use System::{Glonass, Gps};
        let mut sats = synthetic(&[
            (Gps, 1, 300.0),
            (Gps, 3, 300.0),
            (Gps, 4, 300.0),
            (Glonass, 2, 1300.0),
        ]);
        sats.push(below_the_horizon(2, 1300.0));
        // Premise: at the origin the mask drops no row (see the test above): 5 rows.
        assert_eq!(
            rescode(0, &sats, &[0.0; NX], epoch_time(), None, MASK)
                .0
                .len(),
            5
        );
        let result = Spp::new(SppOptions::default()).solve_records(epoch_time(), sats, None);
        assert_eq!(
            result.map(|s| s.satellites),
            Err(Error::TooFewSatellites { used: 4 })
        );
    }

    // RAIM rule tests. C: `pntpos`, `raim_fde` and `estpos` (`src/pntpos.c:401-547` and
    // `646-695`). The records are made from `synthetic` with the atmosphere of the model added
    // (see `with_model_atmosphere`), so a trial without the faulty record is consistent and
    // finds the receiver; the expected position is the one that the records are made from.

    /// An rms that counts as about 0 in the RAIM tests (m).
    const ABOUT_ZERO_RMS: f64 = 1e-3;

    /// The bound of each position axis of a RAIM solution from the receiver (m).
    const AT_RECEIVER_BOUND: f64 = 1e-4;

    const RAIM_PLAN: [(System, usize, f64); 6] = [
        (System::Gps, 0, 300.0),
        (System::Gps, 1, 300.0),
        (System::Gps, 2, 300.0),
        (System::Gps, 3, 300.0),
        (System::Gps, 4, 300.0),
        (System::Gps, 5, 300.0),
    ];

    /// Adds to each pseudorange the ionosphere and troposphere terms that `rescode` models at
    /// the position of the receiver (iteration 1, `src/pntpos.c:313-329`): the term is the
    /// distance plus the clock value minus the pseudorange plus the residual. A record
    /// without a state gets nothing.
    fn with_model_atmosphere(sats: &mut [SatData]) {
        let rr = receiver();
        let x = [rr[0], rr[1], rr[2], 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        for sat in sats.iter_mut() {
            let (Some(state), Some((code, pr))) = (&sat.state, sat.observation) else {
                continue;
            };
            let (r, _) = geometric_distance(&state.position, &rr).unwrap();
            let rows = rescode(1, core::slice::from_ref(sat), &x, epoch_time(), None, MASK).0;
            assert_eq!(rows.len(), 1);
            // v = pr - r - term (the clock group value is not in `x`)
            let term = pr - r - rows[0].v;
            sat.observation = Some((code, pr + term));
        }
    }

    fn add_error(sat: &mut SatData, metres: f64) {
        let (code, pr) = sat.observation.unwrap();
        sat.observation = Some((code, pr + metres));
    }

    fn raim_engine(raim: bool, start: [f64; 3]) -> Spp {
        let mut spp = Spp::new(SppOptions {
            raim,
            ..SppOptions::default()
        });
        spp.position = start;
        spp
    }

    fn antipode() -> [f64; 3] {
        let rr = receiver();
        [-rr[0], -rr[1], -rr[2]]
    }

    fn gps(number: u8) -> Satellite {
        Satellite::new(System::Gps, number).unwrap()
    }

    fn assert_at_receiver(solution: &Solution) {
        let rr = receiver();
        for (axis, (value, wanted)) in solution.position.iter().zip(&rr).enumerate() {
            let error = value - wanted;
            assert!(error.abs() < AT_RECEIVER_BOUND, "axis {axis}: {error}");
        }
    }

    /// The first solve at the antipode: the receiver sees no satellite there (all are below the
    /// mask), so the first solve fails in the iteration 0 with 0 used satellites.
    fn assert_first_solve_fails(sats: Vec<SatData>) {
        let result = raim_engine(false, antipode()).solve_records(epoch_time(), sats, None);
        assert_eq!(result, Err(Error::TooFewSatellites { used: 0 }));
    }

    /// The trials of `raim_fde` for the records, as (rms, used satellites) of each trial that
    /// converges: the same start chain as the engine (C: `sol_e`, `src/pntpos.c:478`).
    fn raim_trials(mut sats: Vec<SatData>) -> Vec<Option<(f64, usize)>> {
        let mut chain = [0.0; POSITION_STATES];
        let mut out = Vec::new();
        for i in 0..sats.len() {
            let dropped = sats.remove(i);
            let trial = Spp::estimate(&mut chain, MASK, epoch_time(), &sats, None);
            sats.insert(i, dropped);
            out.push(trial.ok().map(|(solution, residuals, _)| {
                let sum: f64 = residuals.iter().map(|v| v * v).sum();
                (
                    math::sqrt(sum / residuals.len() as f64),
                    solution.satellites,
                )
            }));
        }
        out
    }

    /// C `src/pntpos.c:689` and `478`: the first solve fails, 6 records, one with a blunder of
    /// 3000 m. The engine starts at the antipode, so every start that the trials could take
    /// from the engine position fails; they start at (0, 0, 0) and find the receiver. Without
    /// RAIM the error of the first solve stays. The engine position is the position of the
    /// accepted trial (`*sol=sol_e`, `src/pntpos.c:531`).
    #[test]
    fn raim_trials_start_at_the_origin() {
        let build = || {
            let mut sats = synthetic(&RAIM_PLAN);
            with_model_atmosphere(&mut sats);
            add_error(&mut sats[2], 3000.0);
            sats
        };
        assert_eq!(build().len(), 6);
        // The premise: the first solve of the tested list fails, and with RAIM off the error
        // is the result.
        assert_first_solve_fails(build());
        let mut spp = raim_engine(true, antipode());
        let solution = spp.solve_records(epoch_time(), build(), None).unwrap();
        assert_eq!(solution.raim_excluded, Some(gps(3)));
        assert_eq!(solution.satellites, 5);
        assert_at_receiver(&solution);
        assert_eq!(spp.position, solution.position);
    }

    /// C `src/pntpos.c:511-515`: a trial with fewer than 5 used satellites is skipped. 5 good
    /// records, one of them with a small error of 4 m, and the second record without a state.
    /// The trial that drops the record without a state has 5 used satellites and an rms
    /// between 0 and 100 m. A trial that drops a good record has 4 used satellites and
    /// residuals of about 0, which would win without the rule.
    #[test]
    fn raim_trial_needs_five_used_satellites() {
        let sats = synthetic_with_error_and_gap();
        assert_eq!(sats.len(), 6);
        // The premise: the trial without the record with index 1 has 5 used satellites and an
        // rms that is clearly above 0 and below 100 m; the other trials have 4 or fail.
        let trials = raim_trials(synthetic_with_error_and_gap());
        assert_eq!(trials.len(), 6);
        let (rms, used) = trials[1].unwrap();
        assert_eq!(used, 5);
        assert!(rms > 0.5 && rms < RAIM_START_RMS, "{rms}");
        // The trial without the record 0 fails (the geometry of its 4 records), the others
        // converge with 4 used satellites and an rms of about 0.
        let mut four = 0;
        for (i, trial) in trials.iter().enumerate().filter(|(i, _)| *i != 1) {
            if let Some((rms, used)) = trial {
                assert_eq!(*used, 4, "trial {i}");
                assert!(*rms < ABOUT_ZERO_RMS, "trial {i}: {rms}");
                four += 1;
            }
        }
        assert_eq!(four, 4);
        assert_first_solve_fails(synthetic_with_error_and_gap());
        let solution = raim_engine(true, antipode())
            .solve_records(epoch_time(), sats, None)
            .unwrap();
        assert_eq!(solution.raim_excluded, Some(gps(2)));
        assert_eq!(solution.satellites, 5);
    }

    fn synthetic_with_error_and_gap() -> Vec<SatData> {
        let mut sats = synthetic(&RAIM_PLAN);
        with_model_atmosphere(&mut sats);
        add_error(&mut sats[4], 4.0);
        sats[1].state = None;
        sats
    }

    /// C `src/pntpos.c:480`, `520` and `535`: two blunders (5000 m and -8000 m). The premise:
    /// every trial with 5 or more used satellites has an rms above 100 m, and one exists. Then
    /// no trial is kept, the error of the first solve is the result and the engine position
    /// stays at the start.
    #[test]
    fn raim_without_an_accepted_trial_returns_the_first_error() {
        let two_blunders = || {
            let mut sats = synthetic(&RAIM_PLAN);
            with_model_atmosphere(&mut sats);
            add_error(&mut sats[1], 5000.0);
            add_error(&mut sats[4], -8000.0);
            sats
        };
        let sats = two_blunders();
        assert_eq!(sats.len(), 6);
        let trials = raim_trials(two_blunders());
        assert_eq!(trials.len(), 6);
        // A trial counts as converged when it has 5 or more used satellites (C: `nvsat<5`,
        // `src/pntpos.c:511`); one with fewer is skipped at once.
        let mut converged = 0;
        for (i, trial) in trials.iter().enumerate() {
            if let Some((rms, used)) = trial.filter(|(_, used)| *used >= RAIM_MIN_SATELLITES) {
                assert!(rms > RAIM_START_RMS, "trial {i}: {rms} with {used} used");
                converged += 1;
            }
        }
        assert!(converged >= 1);
        let mut spp = raim_engine(true, antipode());
        let result = spp.solve_records(epoch_time(), sats, None);
        assert_eq!(result, Err(Error::TooFewSatellites { used: 0 }));
        assert_eq!(spp.position, antipode());
    }

    /// C `src/pntpos.c:489-499` and `300-305`: a trial drops one record, not one satellite.
    /// 4 good records, then the good record D and a record D' of the same satellite with a
    /// blunder of 2500 m, side by side. The trial without D' has 5 used satellites and finds
    /// the receiver. The trial without D has the blunder. A trial without a good record keeps
    /// D and D' side by side: `rescode` skips both (3 used, too few). A trial that dropped a
    /// whole satellite would have 4 rows.
    #[test]
    fn raim_drops_one_record_of_a_duplicated_pair() {
        let sats = pair_records();
        assert_eq!(sats.len(), 6);
        assert_eq!(sats[4].satellite, sats[5].satellite);
        // The premise: a trial without a good record fails (D and D' are skipped, 3 used), the
        // trial without D has 5 used satellites and a large rms, the trial without D' has 5
        // used satellites and an rms of about 0.
        let trials = raim_trials(pair_records());
        assert_eq!(trials.len(), 6);
        assert!(trials[..4].iter().all(Option::is_none));
        let (blunder_rms, used) = trials[4].unwrap();
        assert_eq!(used, 5);
        assert!(blunder_rms > RAIM_START_RMS, "{blunder_rms}");
        let (good_rms, used) = trials[5].unwrap();
        assert_eq!(used, 5);
        assert!(good_rms < ABOUT_ZERO_RMS, "{good_rms}");
        assert_first_solve_fails(pair_records());
        let solution = raim_engine(true, antipode())
            .solve_records(epoch_time(), sats, None)
            .unwrap();
        assert_eq!(solution.raim_excluded, Some(gps(5)));
        assert_eq!(solution.satellites, 5);
        assert_at_receiver(&solution);
    }

    /// 4 good records, the good record D of the satellite 5 and a record D' of the same
    /// satellite with a blunder of 2500 m.
    fn pair_records() -> Vec<SatData> {
        let mut sats = synthetic(&RAIM_PLAN[..5]);
        with_model_atmosphere(&mut sats);
        let (_, pr) = sats[4].observation.unwrap();
        let position = sats[4].state.unwrap().position;
        let mut twin = sat_in(System::Gps, 5, Some(healthy_state(position)), Some(pr));
        add_error(&mut twin, 2500.0);
        sats.push(twin);
        sats
    }

    /// C `src/pntpos.c:506-511`: a trial with 5 used satellites in two clock groups has as many
    /// satellites as states and residuals of about 0. 4 GPS records, 1 Galileo record and 1
    /// record without a state (the Galileo clock value is 900 m, the GPS value 300 m). The
    /// trial without the record with no state is the only one with 5 used satellites; the
    /// others have 4 used or too few rows for two groups.
    #[test]
    fn raim_accepts_as_many_satellites_as_states() {
        let plan = [
            (System::Gps, 0, 300.0),
            (System::Gps, 1, 300.0),
            (System::Gps, 2, 300.0),
            (System::Galileo, 3, 900.0),
            (System::Gps, 4, 300.0),
            (System::Gps, 5, 300.0),
        ];
        let build = || {
            let mut sats = synthetic(&plan);
            with_model_atmosphere(&mut sats);
            sats[5].state = None;
            sats
        };
        let trials = raim_trials(build());
        assert_eq!(trials.len(), 6);
        assert_eq!(trials[5].map(|(_, used)| used), Some(5));
        assert!(trials[5].unwrap().0 < ABOUT_ZERO_RMS);
        for trial in &trials[..5] {
            assert!(trial.is_none_or(|(_, used)| used < RAIM_MIN_SATELLITES));
        }
        assert_first_solve_fails(build());
        let solution = raim_engine(true, antipode())
            .solve_records(epoch_time(), build(), None)
            .unwrap();
        assert_eq!(solution.raim_excluded, Some(gps(6)));
        assert_eq!(solution.satellites, 5);
        assert_eq!(solution.time_offsets.len(), 1);
        assert_eq!(solution.time_offsets[0].system, System::Galileo);
    }

    /// C `src/pntpos.c:382-385` and `689`: the first solve is valid, with a blunder of 40 m
    /// absorbed by the solution (6 records, start at the origin). RAIM does not run: the
    /// solutions with and without RAIM are equal and nothing is excluded.
    #[test]
    fn raim_does_not_run_after_a_valid_first_solve() {
        let build = || {
            let mut sats = synthetic(&RAIM_PLAN);
            with_model_atmosphere(&mut sats);
            add_error(&mut sats[2], 40.0);
            sats
        };
        assert_eq!(build().len(), 6);
        let off = raim_engine(false, [0.0; 3])
            .solve_records(epoch_time(), build(), None)
            .unwrap();
        // The premise: the blunder moves the solution by more than 5 m.
        let rr = receiver();
        let moved = norm(&[
            off.position[0] - rr[0],
            off.position[1] - rr[1],
            off.position[2] - rr[2],
        ]);
        assert!(moved > 5.0, "{moved}");
        let on = raim_engine(true, [0.0; 3])
            .solve_records(epoch_time(), build(), None)
            .unwrap();
        assert_eq!(on, off);
        assert_eq!(on.raim_excluded, None);
    }

    /// C `src/pntpos.c:480` and `520`: `if (rms_e>rms) continue;`. An equal rms is accepted, so
    /// the later trial wins. 100.0 against the start value is accepted, the next value above
    /// 100.0 is not. A NaN is not above anything and is accepted.
    #[test]
    fn raim_comparison_follows_c() {
        assert!(is_not_worse(1.25, 1.25));
        assert!(is_not_worse(1.0, 1.25));
        assert!(!is_not_worse(1.5, 1.25));
        assert_eq!(RAIM_START_RMS, 100.0);
        assert!(is_not_worse(100.0, RAIM_START_RMS));
        let above = f64::from_bits(100.0_f64.to_bits() + 1);
        assert!(above > 100.0);
        assert!(!is_not_worse(above, RAIM_START_RMS));
        assert!(is_not_worse(f64::NAN, RAIM_START_RMS));
    }

    /// The records of `pair_records` and one good record F after the pair.
    fn pair_and_record_after() -> Vec<SatData> {
        let mut sats = pair_records();
        let mut records = synthetic(&RAIM_PLAN);
        with_model_atmosphere(&mut records);
        sats.push(records.pop().unwrap());
        sats
    }

    /// Known difference K13 (`src/pntpos.c:300-305`, `487`, `506-510`): the records g1 to g4,
    /// D, D' and F (D and D' of one satellite, side by side, D' with a blunder of 2500 m).
    /// Each trial of C has 6 slots; the records without the dropped one fill the slots 0 to 5
    /// in order, and `rescode` skips both records of a pair without writing the second slot.
    /// By hand:
    ///
    /// * The trials without g1 to g4 (trials 0 to 3) have D and D' at the slots 3 and 4 and
    ///   read the slot 4. No earlier trial wrote it (trials 0 to 3 skip it), so `vsat_e` of
    ///   that slot was never set (`src/pntpos.c:487`): C is not defined for these trials.
    /// * The trial without D (trial 4) has D' at the slot 4 and F at the slot 5; the trial
    ///   without D' (trial 5) has D at the slot 4 and F at the slot 5. In trial 5, F is used
    ///   with a residual of about 0.
    /// * The trial without F (trial 6) has D and D' at the slots 4 and 5 and reads the slot 5.
    ///   `rescode` does not write it, so it holds what trial 5 wrote for F. C counts 4 real
    ///   rows and that slot: 5 satellites and an rms of about 0. It keeps the trial when its
    ///   rms is not above the best rms so far, which is that of trial 5 when the trials 0 to
    ///   3 kept no smaller one (`if (rms_e>rms) continue;`, `src/pntpos.c:520`).
    ///
    /// This port counts only the real rows of a trial: the trial without F has 4 used
    /// satellites and is skipped (fewer than 5). The trial without D' has 6 used satellites
    /// and an rms of about 0 and is kept.
    #[test]
    fn raim_counts_only_the_rows_of_a_trial_with_a_pair() {
        let sats = pair_and_record_after();
        assert_eq!(sats.len(), 7);
        assert_eq!(sats[4].satellite, sats[5].satellite);
        assert_ne!(sats[6].satellite, sats[5].satellite);
        // The premise: the trial without F has the pair side by side and 4 real rows.
        let trials = raim_trials(pair_and_record_after());
        assert_eq!(trials.len(), 7);
        let (_, used) = trials[6].unwrap();
        assert_eq!(used, 4);
        // The trial without D has the blunder; the trial without D' has 6 rows and no error.
        let (blunder_rms, used) = trials[4].unwrap();
        assert_eq!(used, 6);
        assert!(blunder_rms > RAIM_START_RMS, "{blunder_rms}");
        let (good_rms, used) = trials[5].unwrap();
        assert_eq!(used, 6);
        assert!(good_rms < ABOUT_ZERO_RMS, "{good_rms}");
        assert_first_solve_fails(pair_and_record_after());
        let solution = raim_engine(true, antipode())
            .solve_records(epoch_time(), sats, None)
            .unwrap();
        assert_eq!(solution.raim_excluded, Some(gps(5)));
        assert_eq!(solution.satellites, 6);
        assert_at_receiver(&solution);
    }

    /// The satellite L of the test of the start chain: a GPS record that is far below the
    /// horizon of the receiver (the point opposite to it on the Earth) with a
    /// pseudorange that is 1.0e8 m too large.
    fn low_blunder() -> SatData {
        let rr = receiver();
        // The point opposite to the receiver: latitude negated, longitude minus 180 degrees.
        let pos = ecef_to_geodetic(&rr);
        let rs = satellite_above(-pos[0].to_degrees(), pos[1].to_degrees() - 180.0);
        let (r, _, _, _) = look(&rr, &rs);
        sat_in(System::Gps, 7, Some(healthy_state(rs)), Some(r + 1.0e8))
    }

    /// The records of the test of the start chain, in this order: L, g1 (a blunder of 3000 m),
    /// g2 to g5 and Y (good, high satellites).
    fn chain_records() -> Vec<SatData> {
        // The points of g1 to Y: g1 at the edge, g2 to Y spread around the sky and one of them
        // near the zenith, so that the 5 satellites without g1 have a good geometry.
        let plan = [
            (System::Gps, 5, 300.0),
            (System::Gps, 0, 300.0),
            (System::Gps, 1, 300.0),
            (System::Gps, 2, 300.0),
            (System::Gps, 3, 300.0),
            (System::Gps, 4, 300.0),
        ];
        let mut sats = synthetic(&plan);
        with_model_atmosphere(&mut sats);
        add_error(&mut sats[0], 3000.0);
        sats.insert(0, low_blunder());
        sats
    }

    /// C `src/pntpos.c:478` and `450`: `sol_e` is zero once per call of `raim_fde`, and `estpos`
    /// writes the position at convergence (`sol->rr`, line 450), before `valsol`, also for a
    /// trial that is not accepted. Records L, g1, g2, g3, g4, g5, Y (see `chain_records`).
    /// Trial 0 (without L) starts at (0, 0, 0), converges with the blunder of g1 and an rms
    /// above 100 m, is not accepted, and moves the chain. Trial 1 (without g1) starts there,
    /// where L is below the mask from the first iteration; its 5 good satellites give an rms
    /// of about 0: accepted. A chain that is reset for each trial, or that moves only on an
    /// accepted trial, starts trial 1 at (0, 0, 0), where L is used and breaks the trial.
    #[test]
    fn raim_chain_moves_with_every_converged_trial() {
        let sats = chain_records();
        assert_eq!(sats.len(), 7);
        let rr = receiver();
        // (p1) the first solve fails (C: the first `estpos`, `src/pntpos.c:686`): at the
        // antipode only L is above the horizon, so one satellite is used.
        let first =
            raim_engine(false, antipode()).solve_records(epoch_time(), chain_records(), None);
        assert_eq!(first, Err(Error::TooFewSatellites { used: 1 }));
        // (p4) L is below the elevation mask at the receiver (`src/pntpos.c:311`).
        let (_, _, el, _) = look(&rr, &sats[0].state.unwrap().position);
        assert!(el < MASK, "{el}");
        // (p2) the list of trial 1 (without g1) from (0, 0, 0) fails: L is used there (the
        // elevation at the origin is PI/2) and its blunder breaks the solve.
        let mut without_g1 = chain_records();
        without_g1.remove(1);
        assert_eq!(without_g1.len(), 6);
        let mut origin = [0.0; POSITION_STATES];
        let from_origin = Spp::estimate(&mut origin, MASK, epoch_time(), &without_g1, None);
        assert!(
            from_origin.is_err(),
            "{:?}",
            from_origin.map(|r| r.0.satellites)
        );
        // (p3) trial 0 (without L) from (0, 0, 0) converges with 5 or more used satellites and
        // an rms above 100 m; it is not accepted (`src/pntpos.c:520`). Trial 1 (without g1) is
        // the last accepted trial: about 0 rms with 5 used satellites; each of the trials 2
        // to 6 fails or has a larger rms (the later trials keep g1).
        let trials = raim_trials(chain_records());
        assert_eq!(trials.len(), 7);
        let (rms, used) = trials[0].unwrap();
        assert!(used >= RAIM_MIN_SATELLITES, "{used}");
        assert!(rms > RAIM_START_RMS, "{rms}");
        let (rms, used) = trials[1].unwrap();
        assert_eq!(used, 5);
        assert!(rms < ABOUT_ZERO_RMS, "{rms}");
        for (i, trial) in trials.iter().enumerate().skip(2) {
            if let Some((rms, _)) = trial {
                assert!(*rms > RAIM_START_RMS, "trial {i}: {rms}");
            }
        }
        // The position of trial 0 is the start of trial 1 (`src/pntpos.c:450`); L is below the
        // mask there.
        let mut without_l = chain_records();
        without_l.remove(0);
        let mut chain = [0.0; POSITION_STATES];
        Spp::estimate(&mut chain, MASK, epoch_time(), &without_l, None).unwrap();
        let (_, _, el_chain, _) = look(&chain, &sats[0].state.unwrap().position);
        assert!(el_chain < MASK, "{el_chain}");
        let solution = raim_engine(true, antipode())
            .solve_records(epoch_time(), sats, None)
            .unwrap();
        assert_eq!(solution.raim_excluded, Some(gps(1)));
        assert_eq!(solution.satellites, 5);
        assert_at_receiver(&solution);
    }

    use crate::consts::RE_WGS84;

    // ---- the receiver velocity ----
    //
    // The expected values come from a model of the range rate that the test writes from the
    // C lines of `resdop` (`src/pntpos.c:559-592`, printed 2026-12-06): `e` is the unit
    // vector from the receiver to the satellite (569-573), `vs` the satellite velocity minus
    // the receiver velocity (576-578), `rate` the sum of `dot3(vs,e)` and the Earth rotation
    // term (580-581), and the residual is zero (587) when
    // `-D*CLIGHT/freq = rate + x[3] - CLIGHT*dts[1+i*2]`. The receiver velocity, its clock
    // drift, the satellite velocities and the satellite clock drifts are inputs; the Doppler
    // of each record is made from them. The engine must give the receiver values back.

    use crate::consts::DFRQ1_GLO;

    /// The receiver velocity of the velocity tests in ECEF (m/s): three non-zero values that
    /// differ. It is large (a vehicle) so that the Earth rotation term of the satellite
    /// position with the receiver velocity (`rs[1+i*6]*x[0]-rs[i*6]*x[1]`, C lines 580-581) is
    /// above 10 times `VELOCITY_RULE_BOUND`.
    const RECEIVER_VELOCITY: [f64; 3] = [12.5, -19.0, 4.5];

    /// The receiver clock drift of the velocity tests (s/s).
    const RECEIVER_DRIFT: f64 = 2.5e-9;

    /// The bound of a velocity component and of the drift (m/s) in the rule tests. The model
    /// is exact; the position of the solution differs from the receiver by about 1e-4 m at
    /// most, which moves the line of sight by about 1e-11 rad.
    const VELOCITY_RULE_BOUND: f64 = 1e-6;

    /// The error that a record that must not be used gets in its Doppler (Hz): 1000 Hz is
    /// about 190 m/s at the GPS L1 frequency.
    const DOPPLER_BLUNDER_HZ: f64 = 1000.0;

    /// The GLONASS channel of the velocity tests: not 0, so that the frequency differs from
    /// `FREQ1_GLO` (C: `sat2freq`, `src/rtkcmn.c:772-779`).
    const GLONASS_TEST_CHANNEL: i32 = 5;

    /// Rule 3: each part of the Earth rotation term must be above this factor times
    /// `VELOCITY_RULE_BOUND` for at least one record.
    const EARTH_ROTATION_FACTOR: f64 = 10.0;

    /// The offset (Hz) of the Doppler of a satellite with a zero velocity from its model Doppler
    /// in T4: well above `DOPPLER_ERROR_HZ`, and below `DOPPLER_BLUNDER_HZ`.
    const ZERO_VELOCITY_DOPPLER_OFFSET_HZ: f64 = 50.0;

    /// The satellite number of the record below the mask (it differs from the plan numbers).
    const BELOW_MASK_PRN: u8 = 20;

    /// The blunder of the pseudorange of the records that RAIM must drop (m).
    const PSEUDORANGE_BLUNDER: f64 = 2500.0;

    /// The velocity of the satellite `k` of a test (m/s, ECEF): non-zero axes that differ.
    fn satellite_velocity(k: usize) -> [f64; 3] {
        let k = k as f64;
        [2100.0 + 130.0 * k, -1450.0 + 210.0 * k, 900.0 - 170.0 * k]
    }

    /// The clock drift of the satellite `k` of a test (s/s): non-zero, differs from every
    /// other satellite and from `RECEIVER_DRIFT`.
    fn satellite_drift(k: usize) -> f64 {
        1.0e-11 * (k as f64 + 1.0)
    }

    /// The carrier frequency of a record of the tests (Hz), from the constants of
    /// `src/rtklib.h:103` (`FREQL1`), `110` and `111` (`FREQ1_GLO`, `DFRQ1_GLO`): GPS L1 and
    /// GLONASS G1 with the channel.
    fn test_frequency(sat: &SatData) -> f64 {
        match sat.satellite.system() {
            System::Glonass => FREQ1_GLO + DFRQ1_GLO * f64::from(sat.channel.unwrap()),
            _ => FREQL1,
        }
    }

    /// The Doppler of the model and the two parts of its Earth rotation term (m/s).
    struct Model {
        doppler: f64,
        /// `OMGE/CLIGHT*(rs[4+i*6]*rr[0]-rs[3+i*6]*rr[1])` (C lines 580-581).
        velocity_part: f64,
        /// `OMGE/CLIGHT*(rs[1+i*6]*x[0]-rs[i*6]*x[1])` (C lines 580-581).
        position_part: f64,
    }

    /// The Doppler (Hz) of a receiver at `rr` with the velocity `vr` and the drift `drift`
    /// (s/s) for the satellite state: the solution of the residual of C line 587 for 0.
    fn model_doppler(
        rr: &[f64; 3],
        state: &SatState,
        freq: f64,
        vr: &[f64; 3],
        drift: f64,
    ) -> Model {
        let (sp, sv) = (&state.position, &state.velocity);
        let d = [sp[0] - rr[0], sp[1] - rr[1], sp[2] - rr[2]];
        let r = norm(&d);
        let e = [d[0] / r, d[1] / r, d[2] / r];
        let vs = [sv[0] - vr[0], sv[1] - vr[1], sv[2] - vr[2]];
        let velocity_part = OMGE / CLIGHT * (sv[1] * rr[0] - sv[0] * rr[1]);
        let position_part = OMGE / CLIGHT * (sp[1] * vr[0] - sp[0] * vr[1]);
        let rate = vs[0] * e[0] + vs[1] * e[1] + vs[2] * e[2] + velocity_part + position_part;
        let doppler = -(rate + drift * CLIGHT - CLIGHT * state.clock_drift) * freq / CLIGHT;
        Model {
            doppler,
            velocity_part,
            position_part,
        }
    }

    /// The model Doppler of a record at the receiver of the tests with the known velocity.
    fn known_doppler(sat: &SatData) -> Model {
        model_doppler(
            &receiver(),
            sat.state.as_ref().unwrap(),
            test_frequency(sat),
            &RECEIVER_VELOCITY,
            RECEIVER_DRIFT,
        )
    }

    /// The records of a plan with the velocities and drifts of the satellites, the GLONASS
    /// channel, pseudoranges with the model atmosphere (so the position is the receiver) and
    /// the Doppler of the model.
    fn velocity_sats(plan: &[(System, usize, f64)]) -> Vec<SatData> {
        let mut sats = synthetic(plan);
        for (k, sat) in sats.iter_mut().enumerate() {
            let state = sat.state.as_mut().unwrap();
            state.velocity = satellite_velocity(k);
            state.clock_drift = satellite_drift(k);
            if sat.satellite.system() == System::Glonass {
                sat.channel = Some(GLONASS_TEST_CHANNEL);
            }
        }
        with_model_atmosphere(&mut sats);
        for sat in &mut sats {
            sat.doppler = Some(known_doppler(sat).doppler);
        }
        sats
    }

    const GPS_PLAN_6: [(System, usize, f64); 6] = RAIM_PLAN;

    /// 6 GPS records and 1 GLONASS record (clock value 900 m).
    const MIXED_PLAN_7: [(System, usize, f64); 7] = [
        (System::Gps, 0, 300.0),
        (System::Gps, 1, 300.0),
        (System::Gps, 2, 300.0),
        (System::Gps, 3, 300.0),
        (System::Gps, 4, 300.0),
        (System::Gps, 5, 300.0),
        (System::Glonass, 6, 900.0),
    ];

    /// 8 GPS records.
    const GPS_PLAN_8: [(System, usize, f64); 8] = [
        (System::Gps, 0, 300.0),
        (System::Gps, 1, 300.0),
        (System::Gps, 2, 300.0),
        (System::Gps, 3, 300.0),
        (System::Gps, 4, 300.0),
        (System::Gps, 5, 300.0),
        (System::Gps, 6, 300.0),
        (System::Gps, 7, 300.0),
    ];

    /// 4 GPS records: the least number for a position.
    const GPS_PLAN_4: [(System, usize, f64); 4] = [
        (System::Gps, 0, 300.0),
        (System::Gps, 1, 300.0),
        (System::Gps, 2, 300.0),
        (System::Gps, 3, 300.0),
    ];

    fn solve_velocity_sats(sats: Vec<SatData>) -> Solution {
        Spp::new(SppOptions::default())
            .solve_records(epoch_time(), sats, None)
            .unwrap()
    }

    /// The velocity of the solution is the known receiver velocity and drift.
    fn assert_known_velocity(solution: &Solution) {
        let velocity = solution.velocity.expect("a velocity");
        for (axis, (got, want)) in velocity.ecef.iter().zip(&RECEIVER_VELOCITY).enumerate() {
            let error = got - want;
            assert!(error.abs() <= VELOCITY_RULE_BOUND, "axis {axis}: {error}");
        }
        let drift = velocity.clock_drift.expect("a clock drift");
        let drift_error = (drift - RECEIVER_DRIFT) * CLIGHT;
        assert!(
            drift_error.abs() <= VELOCITY_RULE_BOUND,
            "drift: {drift_error}"
        );
    }

    /// T1: the Dopplers of the model give back the velocity and the drift. 6 GPS records and
    /// 1 GLONASS record with the channel 5.
    #[test]
    fn t1_the_velocity_and_the_drift_come_back_from_the_model_dopplers() {
        let sats = velocity_sats(&MIXED_PLAN_7);
        assert_eq!(sats.len(), MIXED_PLAN_7.len());
        // Premises: the velocity axes are non-zero and differ; the satellite drifts are
        // non-zero and differ from each other and from the receiver drift.
        let mut drifts = Vec::new();
        for sat in &sats {
            let state = sat.state.as_ref().unwrap();
            let v = state.velocity;
            assert!(v.iter().all(|axis| *axis != 0.0));
            assert!(v[0] != v[1] && v[1] != v[2] && v[0] != v[2]);
            assert!(state.clock_drift != 0.0 && state.clock_drift != RECEIVER_DRIFT);
            drifts.push(state.clock_drift);
        }
        for (i, a) in drifts.iter().enumerate() {
            assert!(drifts.iter().skip(i + 1).all(|b| a != b));
        }
        // Premise: the GLONASS record has a channel other than 0 and its frequency is not
        // the base frequency.
        let glonass = sats.last().unwrap();
        assert_eq!(glonass.satellite.system(), System::Glonass);
        assert_eq!(glonass.channel, Some(GLONASS_TEST_CHANNEL));
        assert!(test_frequency(glonass) != FREQ1_GLO);
        // Premise: both parts of the Earth rotation term are above 10 times the bound for at
        // least one record, so a missing part is seen.
        let parts: Vec<Model> = sats.iter().map(known_doppler).collect();
        assert_eq!(parts.len(), sats.len());
        let wide = EARTH_ROTATION_FACTOR * VELOCITY_RULE_BOUND;
        assert!(parts.iter().any(|m| m.velocity_part.abs() > wide));
        assert!(parts.iter().any(|m| m.position_part.abs() > wide));
        let solution = solve_velocity_sats(sats);
        assert_eq!(solution.satellites, MIXED_PLAN_7.len());
        assert_at_receiver(&solution);
        assert_known_velocity(&solution);
    }

    /// T2: a used record with Doppler `None` and one with `Some(0.0)` are not used (C
    /// `obs[i].D[0]==0.0`, `src/pntpos.c:565`; a missing Doppler is `D[0]` 0).
    #[test]
    fn t2_a_missing_doppler_and_a_zero_doppler_are_not_used() {
        let mut sats = velocity_sats(&MIXED_PLAN_7);
        // Premise: the model Doppler of both records is far from 0.
        let (none_model, zero_model) = (known_doppler(&sats[1]), known_doppler(&sats[3]));
        assert!(none_model.doppler.abs() > DOPPLER_BLUNDER_HZ);
        assert!(zero_model.doppler.abs() > DOPPLER_BLUNDER_HZ);
        sats[1].doppler = None;
        sats[3].doppler = Some(0.0);
        let solution = solve_velocity_sats(sats);
        // Premise: the position uses both records.
        assert_eq!(solution.satellites, MIXED_PLAN_7.len());
        assert_known_velocity(&solution);
    }

    /// A GPS record below the elevation mask of the receiver (the point opposite to it on the
    /// Earth) with a state, a pseudorange and the known Doppler; `k` is the index in the list.
    fn below_the_mask_record(k: usize) -> SatData {
        let rr = receiver();
        let rs = satellite_above(-35.0, -41.0);
        let (r, _, el, _) = look(&rr, &rs);
        assert!(el < MASK);
        let mut state = healthy_state(rs);
        state.velocity = satellite_velocity(k);
        state.clock_drift = satellite_drift(k);
        let mut low = sat_in(System::Gps, BELOW_MASK_PRN, Some(state), Some(r + 300.0));
        low.doppler = Some(known_doppler(&low).doppler);
        low
    }

    /// T3: a record that the position does not use (below the mask) with a Doppler 1000 Hz
    /// off is not used (C `vsat[i]`, `src/pntpos.c:353` and `565`).
    #[test]
    fn t3_a_record_that_the_position_does_not_use_is_not_used() {
        let mut sats = velocity_sats(&GPS_PLAN_6);
        let mut low = below_the_mask_record(sats.len());
        low.doppler = Some(known_doppler(&low).doppler + DOPPLER_BLUNDER_HZ);
        // Premise: it has a state, a pseudorange and a Doppler.
        assert!(low.state.is_some() && low.observation.is_some() && low.doppler.is_some());
        sats.push(low);
        let solution = solve_velocity_sats(sats);
        // Premise: the position leaves it out.
        assert_eq!(solution.satellites, GPS_PLAN_6.len());
        assert_known_velocity(&solution);
    }

    /// T4: a used record whose satellite velocity is 0 is not used (C
    /// `norm(rs+3+i*6,3)<=0.0`, `src/pntpos.c:565`).
    #[test]
    fn t4_a_satellite_with_zero_velocity_is_not_used() {
        let mut sats = velocity_sats(&MIXED_PLAN_7);
        let state = sats[2].state.as_mut().unwrap();
        state.velocity = [0.0; 3];
        // Premise: its Doppler differs by more than the Doppler error of one measurement from
        // the model Doppler of the zero velocity.
        let at_zero = known_doppler(&sats[2]).doppler;
        let wrong = at_zero + ZERO_VELOCITY_DOPPLER_OFFSET_HZ;
        sats[2].doppler = Some(wrong);
        assert!((wrong - at_zero).abs() > DOPPLER_ERROR_HZ);
        let solution = solve_velocity_sats(sats);
        assert_eq!(solution.satellites, MIXED_PLAN_7.len());
        assert_known_velocity(&solution);
    }

    /// T5: 4 records with Dopplers give a velocity; with one Doppler `None` there are 3 rows
    /// and no velocity (C `nv<4`, `src/pntpos.c:611`), while the position is valid.
    #[test]
    fn t5_fewer_than_four_rows_give_no_velocity() {
        let sats = velocity_sats(&GPS_PLAN_4);
        assert_eq!(sats.len(), GPS_PLAN_4.len());
        assert!(sats.iter().all(|sat| sat.doppler.is_some()));
        let solution = solve_velocity_sats(sats);
        assert_eq!(solution.satellites, GPS_PLAN_4.len());
        assert_known_velocity(&solution);
        let mut sats = velocity_sats(&GPS_PLAN_4);
        sats[1].doppler = None;
        let solution = solve_velocity_sats(sats);
        assert_eq!(solution.satellites, GPS_PLAN_4.len());
        assert_at_receiver(&solution);
        assert_eq!(solution.velocity, None);
        assert_eq!(solution.velocity_enu(), None);
        assert_eq!(solution.velocity_enu_deviations(), None);
    }

    /// An epoch without any Doppler gives a valid position and no velocity.
    #[test]
    fn an_epoch_without_dopplers_has_no_velocity() {
        let mut sats = velocity_sats(&GPS_PLAN_6);
        assert_eq!(sats.len(), GPS_PLAN_6.len());
        for sat in &mut sats {
            sat.doppler = None;
        }
        let solution = solve_velocity_sats(sats);
        assert_eq!(solution.satellites, GPS_PLAN_6.len());
        assert_eq!(solution.velocity, None);
    }

    /// The records of T6: 6 GPS records, the record 2 (not first, not last) has a blunder in
    /// the pseudorange and a Doppler 1000 Hz off.
    fn t6_sats() -> Vec<SatData> {
        let mut sats = velocity_sats(&GPS_PLAN_6);
        add_error(&mut sats[2], PSEUDORANGE_BLUNDER);
        let model = known_doppler(&sats[2]).doppler;
        sats[2].doppler = Some(model + DOPPLER_BLUNDER_HZ);
        sats
    }

    /// T6 (RAIM): the velocity of a kept trial uses the used records of that trial, mapped back
    /// to the list (C `src/pntpos.c:523-528`, `534`, `693-695`). The record of the blunder
    /// stands in the middle of the list, so a record after it moves by one place in the trial.
    #[test]
    fn t6_the_velocity_after_raim_uses_the_records_of_the_kept_trial() {
        let sats = t6_sats();
        let k = 2;
        assert!(0 < k && k < sats.len() - 1);
        // Premise: the first solve fails.
        assert_first_solve_fails(t6_sats());
        let solution = raim_engine(true, antipode())
            .solve_records(epoch_time(), sats, None)
            .unwrap();
        // Premise: RAIM leaves out the record k.
        assert_eq!(solution.raim_excluded, Some(t6_sats()[k].satellite));
        assert_eq!(solution.satellites, GPS_PLAN_6.len() - 1);
        assert_at_receiver(&solution);
        assert_known_velocity(&solution);
    }

    /// The records of T7: 5 good records, one record B with a blunder in the pseudorange
    /// (index 2) and a pair of one satellite side by side (index 4 and 5); the Dopplers of
    /// the pair and of B are 1000 Hz off.
    fn t7_sats() -> Vec<SatData> {
        let mut sats = velocity_sats(&GPS_PLAN_8);
        add_error(&mut sats[2], PSEUDORANGE_BLUNDER);
        sats[5].satellite = sats[4].satellite;
        for index in [2, 4, 5] {
            let model = known_doppler(&sats[index]).doppler;
            sats[index].doppler = Some(model + DOPPLER_BLUNDER_HZ);
        }
        sats
    }

    /// T7 (K13): the kept trial has the pair side by side. C reads the slot of the second
    /// record of the pair, that `rescode` never writes (`src/pntpos.c:300-305`, `487`,
    /// `523-528`); this port uses only the used records, and the pair is not used.
    #[test]
    fn t7_a_pair_in_the_kept_trial_is_not_used_for_the_velocity() {
        let sats = t7_sats();
        // Premises: the pair stands side by side and B is another satellite.
        assert_eq!(sats.len(), GPS_PLAN_8.len());
        assert_eq!(sats[4].satellite, sats[5].satellite);
        assert!(sats[2].satellite != sats[4].satellite);
        // Premise: the first solve fails.
        assert_first_solve_fails(t7_sats());
        let solution = raim_engine(true, antipode())
            .solve_records(epoch_time(), sats, None)
            .unwrap();
        // Premises: the kept trial drops B, not a record of the pair; it has 5 satellites.
        assert_eq!(solution.raim_excluded, Some(t7_sats()[2].satellite));
        // The pair (2 records) and B are not used.
        assert_eq!(solution.satellites, GPS_PLAN_8.len() - 3);
        assert_at_receiver(&solution);
        assert_known_velocity(&solution);
    }

    /// T8: a Doppler that is not finite in a used record gives no velocity and no panic, and
    /// the position is valid (C: the iteration does not converge, `src/pntpos.c:608-630`). The
    /// same Doppler in a record that the velocity does not use (below the mask) changes
    /// nothing.
    #[test]
    fn t8_a_doppler_that_is_not_finite_gives_no_velocity() {
        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let mut sats = velocity_sats(&MIXED_PLAN_7);
            sats[3].doppler = Some(bad);
            let solution = solve_velocity_sats(sats);
            assert_eq!(solution.satellites, MIXED_PLAN_7.len());
            assert_at_receiver(&solution);
            assert_eq!(solution.velocity, None, "{bad}");
            // The same value in a record below the mask: the velocity does not use it.
            let mut sats = velocity_sats(&GPS_PLAN_6);
            let mut low = below_the_mask_record(sats.len());
            low.doppler = Some(bad);
            sats.push(low);
            let solution = solve_velocity_sats(sats);
            // Premise: the position leaves the record out.
            assert_eq!(solution.satellites, GPS_PLAN_6.len(), "{bad}");
            assert_known_velocity(&solution);
        }
    }

    /// C `outpos` (`src/solution.c:1243`, `1267-1273`): at latitude 0 and longitude 0 the local
    /// axes are east = y, north = z, up = x. The velocity `[1, 2, 3]` in ECEF is east 2, north
    /// 3, up 1. With the covariance xx = 9, yy = 4, zz = 1, xy = 0.5, yz = 0.25, zx = 0.125 the
    /// values are as those of `enu_deviations_follow_outpos`: up 3, east 2, north 1 and the
    /// signed roots of `Q[1]` (north-east, zy), `Q[2]` (up-east, xy) and `Q[5]` (up-north, xz).
    #[test]
    fn velocity_enu_and_its_deviations_follow_outpos() {
        let position = [crate::consts::RE_WGS84, 0.0, 0.0];
        let mut solution = solution_with(position, [[0.0; 3]; 3]);
        assert_eq!(solution.velocity_enu(), None);
        assert_eq!(solution.velocity_enu_deviations(), None);
        solution.velocity = Some(Velocity {
            ecef: [1.0, 2.0, 3.0],
            covariance: [[9.0, 0.5, 0.125], [0.5, 4.0, 0.25], [0.125, 0.25, 1.0]],
            clock_drift: None,
        });
        assert_eq!(solution.velocity_enu(), Some([2.0, 3.0, 1.0]));
        let d = solution.velocity_enu_deviations().unwrap();
        assert_eq!((d.north, d.east, d.up), (1.0, 2.0, 3.0));
        assert_eq!(d.north_east, 0.25f64.sqrt());
        assert_eq!(d.east_up, 0.5f64.sqrt());
        assert_eq!(d.up_north, 0.125f64.sqrt());
        // The position deviations of the same solution are those of the position covariance.
        assert_eq!(solution.enu_deviations().north, 0.0);
    }

    // Rule tests of the data for the RTK engine, C `pntpos`, `estpos`, `rescode` and
    // `raim_fde` (`src/pntpos.c:277-547`, `646-715`): the angles are those of `satazel`
    // (`:311`), the use and the residual those of `vsat` and `resp` (`:353`).

    fn near(angles: Option<(f64, f64)>, want: (f64, f64)) {
        let (az, el) = angles.expect("look angles");
        let turn = (az - want.0).rem_euclid(2.0 * PI);
        assert!(
            turn.min(2.0 * PI - turn) < 1e-4 && (el - want.1).abs() < 1e-4,
            "{az} {el}"
        );
    }

    /// The start is the given position, the result is the one of `solve`, and a record
    /// without a state has no angles (C: `rs` is 0, `geodist` gives -1, `:310`).
    #[test]
    fn solve_for_rtk_gives_the_result_of_solve() {
        let nav = Navigation::new(Vec::new(), None);
        let record = SatObs {
            satellite: gps(5),
            signals: Vec::new(),
        };
        let epoch = ObsEpoch {
            time: epoch_time(),
            satellites: vec![record],
            code_selection: None,
        };
        let mut spp = Spp::new(SppOptions::default());
        let out = spp.solve_for_rtk(receiver(), &epoch, &nav);
        assert_eq!(spp.position, receiver());
        assert_eq!(out.result, Err(Error::TooFewSatellites { used: 0 }));
        assert_eq!(
            out.result,
            raim_engine(false, receiver()).solve(&epoch, &nav)
        );
        assert!(out.estimate.is_none());
        assert_eq!(out.time, epoch_time());
        assert_eq!(out.records.len(), 1);
        assert!(out.records[0].azel.is_none() && !out.records[0].used);
        let empty = ObsEpoch {
            satellites: Vec::new(),
            ..epoch
        };
        let out = spp.solve_for_rtk(receiver(), &empty, &nav);
        assert_eq!(out.result, Err(Error::NoObservations));
        assert!(out.records.is_empty());
        assert_eq!(out.time, epoch_time());
    }

    /// Records below the mask have angles and are not used (`:311`); an unhealthy record
    /// (`satexclude`, `:307`) and a record without a state have none. The residual of an
    /// unused record is 0.
    #[test]
    fn angles_are_set_for_every_record_that_reaches_satazel() {
        let mut sats = synthetic(&RAIM_PLAN);
        // a satellite above the horizon but below the mask
        let low_rs = satellite_above(35.0, -139.0);
        sats.push(sat_in(
            System::Gps,
            7,
            Some(healthy_state(low_rs)),
            Some(2.1e7),
        ));
        let mut unhealthy = healthy_state(satellite_above(45.0, 150.0));
        unhealthy.health = 1;
        sats.push(sat_in(System::Gps, 8, Some(unhealthy), Some(2.1e7)));
        sats.push(sat_in(System::Gps, 9, None, Some(2.1e7)));
        let rs: Vec<_> = sats.iter().map(|s| s.state.map(|s| s.position)).collect();
        let out = raim_engine(false, receiver()).solve_detail(epoch_time(), sats, None);
        assert_eq!(out.result.map(|s| s.satellites), Ok(6));
        for (i, record) in out.records.iter().enumerate() {
            if i <= 6 {
                let want = look(&receiver(), &rs[i].unwrap());
                near(record.azel, (want.1, want.2));
                // only the record 6 is above the horizon and below the mask
                assert_eq!(record.azel.unwrap().1 < MASK, i == 6);
            } else {
                assert!(record.azel.is_none());
            }
            assert_eq!(record.used, i < 6);
            assert_eq!(record.residual != 0.0, i < 6, "{i}");
        }
    }

    /// A converged estimate whose GDOP test fails: `estpos` writes `sol` before `valsol`
    /// (`:440-459`), so the position, clock and time are the converged ones, and the start
    /// of the next epoch is that position.
    #[test]
    fn a_failed_geometry_still_gives_the_converged_estimate() {
        let rr = receiver();
        let close: Vec<SatData> = [(35.0, 139.0), (36.0, 140.0), (35.5, 139.8), (34.5, 138.4)]
            .iter()
            .zip(1..)
            .map(|(&(lat, lon), prn)| {
                let rs = satellite_above(lat, lon);
                sat_in(
                    System::Gps,
                    prn,
                    Some(healthy_state(rs)),
                    Some(look(&rr, &rs).0),
                )
            })
            .collect();
        let mut spp = Spp::new(SppOptions::default());
        let out = spp.solve_detail(epoch_time(), close, None);
        assert!(matches!(out.result, Err(Error::BadGeometry { .. })));
        let estimate = out.estimate.unwrap();
        assert_eq!(estimate.position, spp.position);
        assert_eq!(
            (estimate.satellites, estimate.status),
            (4, SolutionStatus::Single)
        );
        assert_eq!(out.time, estimate.time);
        assert_eq!(out.time, epoch_time() + (-estimate.clock_bias));
        assert!(out.records.iter().all(|r| r.used && r.azel.is_some()));
    }

    /// After a kept RAIM trial (`:523-534`) the records have the angles and the use of the
    /// trial, and the dropped record has the angles of the first estimate, which fails at the
    /// start (the antipode, where the record has another elevation) and is not used. The
    /// estimate is the one of the trial.
    #[test]
    fn a_kept_raim_trial_gives_its_records_and_the_dropped_record_keeps_its_angles() {
        let mut sats = synthetic(&RAIM_PLAN);
        with_model_atmosphere(&mut sats);
        add_error(&mut sats[2], 3000.0);
        let rs: Vec<_> = sats.iter().map(|s| s.state.unwrap().position).collect();
        let mut spp = raim_engine(true, antipode());
        let out = spp.solve_detail(epoch_time(), sats, None);
        let solution = out.result.unwrap();
        assert_eq!(solution.raim_excluded, Some(gps(3)));
        let estimate = out.estimate.unwrap();
        assert_eq!(estimate.position, solution.position);
        for (i, (record, rs)) in out.records.iter().zip(&rs).enumerate() {
            let at = if i == 2 { antipode() } else { receiver() };
            let want = look(&at, rs);
            near(record.azel, (want.1, want.2));
            assert_eq!(record.used, i != 2);
        }
        assert!(out.records[2].azel.unwrap().1 < 0.0);
    }

    /// The records of the satellite 5 in the plan, a good D and a twin D' side by side, with
    /// no RAIM: both are skipped by `rescode` (`src/pntpos.c:300-305`) and have no angles, are
    /// not used and have the residual 0; the other four records are used.
    #[test]
    fn a_side_by_side_pair_is_not_reached() {
        let mut sats = pair_records();
        sats.swap(4, 5);
        let out = raim_engine(false, receiver()).solve_detail(epoch_time(), sats, None);
        assert_eq!(out.result.map(|s| s.satellites), Ok(4));
        for (i, record) in out.records.iter().enumerate() {
            assert_eq!(record.used, i < 4, "{i}");
            assert_eq!(record.azel.is_some(), i < 4, "{i}");
            assert_eq!(record.residual != 0.0, i < 4, "{i}");
        }
    }

    /// A kept RAIM trial that drops one record of the pair, in both orders (D' with the
    /// blunder last, then first): the dropped record is not used and keeps the angles of the
    /// first estimate, which is none because the pair is skipped there (`src/pntpos.c:300-305`,
    /// `523-534`); the other record of the pair is used and has its angles.
    #[test]
    fn a_kept_trial_drops_one_record_of_the_pair() {
        for blunder_first in [false, true] {
            let mut sats = pair_records();
            if blunder_first {
                sats.swap(4, 5);
            }
            let rs = sats[4].state.unwrap().position;
            let out = raim_engine(true, antipode()).solve_detail(epoch_time(), sats, None);
            let dropped = if blunder_first { 4 } else { 5 };
            assert_eq!(out.result.map(|s| s.raim_excluded), Ok(Some(gps(5))));
            for (i, record) in out.records.iter().enumerate() {
                assert_eq!(record.used, i != dropped, "{blunder_first} {i}");
                if i == dropped {
                    assert!(record.azel.is_none() && record.residual == 0.0);
                } else if i >= 4 {
                    let want = look(&receiver(), &rs);
                    near(record.azel, (want.1, want.2));
                }
            }
        }
    }

    /// K13: the kept trial of `t7_sats` has the pair side by side. C copies the slot that
    /// `rescode` never wrote (`src/pntpos.c:300-305`, `523-528`); here both records of the
    /// pair give `None`, `false` and 0.0, and the record B that the trial drops is not used.
    #[test]
    fn k13_the_pair_in_the_kept_trial_has_no_data() {
        let out = raim_engine(true, antipode()).solve_detail(epoch_time(), t7_sats(), None);
        assert_eq!(
            out.result.map(|s| s.raim_excluded),
            Ok(Some(t7_sats()[2].satellite))
        );
        for (i, record) in out.records.iter().enumerate() {
            if i == 4 || i == 5 {
                assert!(
                    record.azel.is_none() && !record.used && record.residual == 0.0,
                    "{i}"
                );
            } else {
                assert_eq!(record.used, i != 2, "{i}");
                assert!(record.azel.is_some(), "{i}");
            }
        }
    }

    fn two_kept_records() -> Vec<SatData> {
        let mut sats = synthetic(&RAIM_PLAN);
        with_model_atmosphere(&mut sats);
        add_error(&mut sats[4], 4.0);
        sats
    }

    /// Two kept trials: with an error of 4 m on the record 4, the trials 1 and 2 are kept in
    /// turn (a later trial with an rms not above the best replaces the earlier, `src/pntpos.c:520`)
    /// and then the trial 4 (about 0). The record 4, dropped by the last kept trial, keeps the
    /// angles that the trial 2 gave it (near the receiver), not those of the first estimate (the
    /// antipode, elevation below 0).
    #[test]
    fn the_record_of_the_last_kept_trial_keeps_the_angles_of_the_earlier_one() {
        let sats = two_kept_records();
        let rs = sats[4].state.unwrap().position;
        // Premise: the trial 0 fails; the trials 1 and 2 are kept (rms below 100 m, the second
        // not above the first) and the trial 4 (about 0) is the last one that is kept.
        let trials = raim_trials(two_kept_records());
        assert!(trials[0].is_none());
        let (first, second) = (trials[1].unwrap().0, trials[2].unwrap().0);
        assert!(
            second <= first && first < RAIM_START_RMS,
            "{first} {second}"
        );
        assert!(trials[3].unwrap().0 > second && trials[4].unwrap().0 < second);
        let out = raim_engine(true, antipode()).solve_detail(epoch_time(), sats, None);
        assert_eq!(out.result.map(|s| s.raim_excluded), Ok(Some(gps(5))));
        near(out.records[4].azel, {
            let want = look(&receiver(), &rs);
            (want.1, want.2)
        });
        assert!(!out.records[4].used);
        assert!(look(&antipode(), &rs).2 < 0.0);
    }

    /// An epoch whose estimate converges: `solve_for_rtk` gives the result of `Spp::solve` on
    /// an engine in the same start state, and the estimate and the records are set. 24 GPS
    /// records with made-up orbits; the receiver is the grid point that sees most of them.
    #[test]
    fn solve_for_rtk_gives_the_result_of_solve_when_the_estimate_converges() {
        let orbit = |k: u8| {
            let angle = f64::from(k);
            Ephemeris {
                satellite: gps(k + 1),
                iode: 1,
                iodc: 0,
                sva: 0,
                svh: 0,
                week: 1316,
                code: 0,
                flag: 0,
                toe: epoch_time(),
                toc: epoch_time(),
                ttr: epoch_time(),
                a: 26_560_000.0,
                e: 0.01,
                i0: 0.9,
                omg0: angle * 0.63,
                omg: 0.6,
                m0: angle * 1.3,
                deln: 0.0,
                omgd: 0.0,
                idot: 0.0,
                crc: 0.0,
                crs: 0.0,
                cuc: 0.0,
                cus: 0.0,
                cic: 0.0,
                cis: 0.0,
                toes: 518_400.0,
                fit: 0.0,
                f0: 0.0,
                f1: 0.0,
                f2: 0.0,
                group_delay: GroupDelay::Tgd(0.0),
            }
        };
        let nav = Navigation::new((0..24).map(orbit).collect(), None);
        let positions: Vec<[f64; 3]> = (0..24)
            .map(|k| {
                nav.satellite_state(gps(k + 1), epoch_time(), 2.2e7)
                    .unwrap()
                    .position
            })
            .collect();
        let visible = |rr: &[f64; 3]| {
            let pos = ecef_to_geodetic(rr);
            let above = |rs: &&[f64; 3]| {
                geometric_distance(rs, rr)
                    .is_some_and(|(_, e)| azimuth_elevation(&pos, &e).1 > 20f64.to_radians())
            };
            positions.iter().filter(above).count()
        };
        let grid = (-8..=8).flat_map(|i| (-17..=17).map(move |j| (f64::from(i), f64::from(j))));
        let rr = grid
            .map(|(i, j)| {
                geodetic_to_ecef(&[(i * 10.0f64).to_radians(), (j * 10.0f64).to_radians(), 50.0])
            })
            .max_by_key(visible)
            .unwrap();
        assert!(visible(&rr) >= 6, "{}", visible(&rr));
        let satellites = (0..24u8)
            .map(|k| {
                let pr = geometric_distance(&positions[usize::from(k)], &rr)
                    .unwrap()
                    .0;
                SatObs {
                    satellite: gps(k + 1),
                    signals: vec![SignalObs {
                        code: Code::L1C,
                        pseudorange: Some(pr),
                        phase: None,
                        doppler: None,
                        snr: None,
                        lli: 0,
                    }],
                }
            })
            .collect();
        let epoch = ObsEpoch {
            time: epoch_time(),
            satellites,
            code_selection: None,
        };
        let solved = raim_engine(false, rr).solve(&epoch, &nav).unwrap();
        let out = raim_engine(false, [0.0; 3]).solve_for_rtk(rr, &epoch, &nav);
        assert_eq!(out.result.as_ref(), Ok(&solved));
        assert_eq!(
            out.estimate.as_ref().map(|e| e.position),
            Some(solved.position)
        );
        assert_eq!(out.records.len(), 24);
        assert_eq!(
            out.records.iter().filter(|r| r.used).count(),
            solved.satellites
        );
        assert!(
            out.records
                .iter()
                .filter(|r| r.used)
                .all(|r| r.azel.is_some() && r.residual != 0.0)
        );
    }
}
