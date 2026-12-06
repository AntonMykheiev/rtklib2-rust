// Derived from RTKLIB-EX (commit 62d4677), Copyright (c) 2007-2020, T. Takasu. BSD 2-Clause license, see LICENSE.

//! The residuals of the RTK engine: the zero-difference residuals of one receiver, the
//! satellites that rover and base have in common, the double differences with their
//! variances, and the covariance of the double differences. C: `zdres`, `zdres_sat`,
//! `selsat`, `validobs`, `ddres`, `varerr` and `ddcov` of `src/rtkpos.c`, for the float
//! solution with the model troposphere or ionosphere, or the estimated ones.
//!
//! The parts that later tasks add are named in a comment at their C place: the
//! ionosphere-free combination (S4-8c, RR-81), the baseline constraint (S4-9, RR-71). Not ported here: the antenna correction (`antmodel` gives 0
//! without antenna data, S6), the SNR mask (`testsnr`, S6), the excluded satellites of the
//! options (`exsats`, S6), the receiver standard deviation term of `varerr` (`err[7]`,
//! open question Q4 of epic RR-62), the `icbias` terms of GLONASS and SBAS (S5), and the
//! earth tide (`tidecorr`, outside milestone 1).
//!
//! # Notes on the C arrays
//!
//! * `zdres` writes the unit vector `e` through `geodist` (`src/rtkcmn.c:3599-3609`). `geodist`
//!   returns -1.0 at line 3604, before it writes `e`, when the norm of the satellite position
//!   is below `RE_WGS84`; `satposs` sets the position of a record without a satellite state
//!   to 0.0 (`src/ephemeris.c:792`), so such a record has no `e` in C (the array holds old
//!   memory) and no look angles, as here. `e` is written (3605-3607) and the record is still
//!   skipped at line 1053 only when the norm is not below `RE_WGS84` and the distance is not
//!   above 0 (the satellite is at the receiver). Then C has `e` but no `azel`; here the
//!   record has no [`Look`]. Nobody reads `e` of a record without residuals.
//! * A satellite without look angles has the elevation 0.0 in [`common_satellites`]: this is
//!   the C behaviour, the array `azel` starts with zeros (`src/rtkpos.c:1996`).

use super::atmosphere::{
    TroposphereFactors, add_ionosphere_terms, add_troposphere_terms, ionosphere_factors,
    troposphere_factors,
};
use super::filter::Measurement;
use super::slip::{LLI_HALFC, LLI_SLIP, slot_frequency, track_for, used_frequencies};
use super::state::{MAX_FREQUENCIES, ObsRecord, StateKey, States, Tracks};
use super::update::{MIN_POSITION_NORM, baseline_length};
use super::{DoubleDifference, DoubleDifferencePass, Receiver, ResidualKind, RtkEvent, RtkOptions};
use crate::atmos::{niell_mapping, saastamoinen_delay};
use crate::consts::CLIGHT;
use crate::coord::{ecef_to_geodetic, norm};
use crate::ephemeris::{Navigation, SatState};
use crate::error::Error;
use crate::geometry::{azimuth_elevation, geometric_distance};
use crate::math;
use crate::sat::{Satellite, System};
use crate::spp::{error_factor, is_excluded};
use crate::time::Time;
use alloc::vec;
use alloc::vec::Vec;
use core::f64::consts::PI;

/// Degrees to radians. C: `D2R`, `src/rtklib.h:87`.
const D2R: f64 = PI / 180.0;
/// The elevation of the zenith (rad), for the hydrostatic delay. C: `zazel[]={0.0,90.0*D2R}`,
/// `src/rtkpos.c:1028`.
const ZENITH_ELEVATION: f64 = 90.0 * D2R;
/// The humidity for the hydrostatic delay. C: `tropmodel(...,0.0)`, `src/rtkpos.c:1063`.
const DRY_HUMIDITY: f64 = 0.0;
/// The antenna correction: C `antmodel` gives 0 without antenna data (S6 adds the real
/// one), `src/rtkpos.c:1067-1069` and `dant[NFREQ]={0}`, line 1027.
const NO_ANTENNA_CORRECTION: f64 = 0.0;
/// Number of system groups of the double differences: GPS with SBAS, GLONASS, Galileo,
/// BeiDou, QZSS, NavIC. C: `m=0..5`, `src/rtkpos.c:1251`.
const SYSTEM_GROUPS: usize = 6;
/// Variance (m^2) added for a half-cycle flag. C: `src/rtkpos.c:1393-1394`.
const HALF_CYCLE_VARIANCE: f64 = 0.01;
/// Factor of the outlier limit when a phase bias was just set. C: `threshadj=10`,
/// `src/rtkpos.c:1372`.
const NEW_BIAS_LIMIT_FACTOR: f64 = 10.0;
/// Factor of the outlier limit otherwise. C: `threshadj = 1`, `src/rtkpos.c:1365`.
const NORMAL_LIMIT_FACTOR: f64 = 1.0;
/// Variance factor of a difference of two receivers. C: `2.0*(...)`, `src/rtkpos.c:434`.
const DIFFERENCE_FACTOR: f64 = 2.0;
/// Baseline length unit of the baseline term (m). C: `err[3]*bl/1E4`, `src/rtkpos.c:431`;
/// the same unit is in `std[1]*bl/1E4` and `prn[1]*bl/1E4` of `udion` (590, 596).
pub(super) const BASELINE_UNIT: f64 = 1e4;
/// Base of the SNR term. C: `pow(10,0.1*...)`, `src/rtkpos.c:437-438`.
const SNR_BASE: f64 = 10.0;
/// Exponent factor of the SNR term (per dB). C: `pow(10,0.1*...)`, `src/rtkpos.c:437-438`.
const SNR_EXPONENT: f64 = 0.1;

/// The look angles of a satellite from a receiver. C: `e` and `azel` of `zdres`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Look {
    /// The unit vector from the receiver to the satellite (ECEF). C: `e+i*3`.
    pub(crate) unit: [f64; 3],
    /// The azimuth (rad). C: `azel[0+i*2]`.
    pub(crate) azimuth: f64,
    /// The elevation (rad). C: `azel[1+i*2]`.
    pub(crate) elevation: f64,
}

/// The zero-difference result of one observation record. C: the part of `y`, `e`, `azel`
/// and `freq` of `zdres` that belongs to one record. A residual that is exactly 0.0 is
/// `None`, as C treats it as missing (`validobs`, `src/rtkpos.c:1091`).
#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct ZeroDifference {
    /// The look angles. C: written at lines 1053-1054 (also for a record below the mask);
    /// `None` when `zdres` skips the record before (no satellite state, distance not above 0).
    pub(crate) look: Option<Look>,
    /// The phase residual of each slot (m). C: `y[f+i*nf*2]`, `f` below `nf`.
    pub(crate) phase: [Option<f64>; MAX_FREQUENCIES],
    /// The code residual of each slot (m). C: `y[f+i*nf*2]`, `f` from `nf`.
    pub(crate) code: [Option<f64>; MAX_FREQUENCIES],
    /// The carrier frequency of each slot (Hz). C: `freq[i]`, `None` is 0.0.
    pub(crate) frequency: [Option<f64>; MAX_FREQUENCIES],
}

impl ZeroDifference {
    /// The residual of a slot: code or phase. `None` for a slot that does not exist.
    fn residual(&self, code: bool, slot: usize) -> Option<f64> {
        let list = if code { &self.code } else { &self.phase };
        list.get(slot).copied().flatten()
    }
}

/// A residual that is exactly 0.0 is missing. C: `y[..]!=0.0`, `src/rtkpos.c:1091`.
pub(super) fn nonzero(value: f64) -> Option<f64> {
    (value != 0.0).then_some(value)
}

/// The zero-difference residuals of the records of one receiver. C: `zdres`
/// (`src/rtkpos.c:1022-1086`) with `zdres_sat` (`961-1005`, the branch without the
/// ionosphere-free combination; that one is S4-8c (RR-81), lines 968-989).
///
/// `states[i]` is the satellite state of `records[i]` (`None` when the satellite has none);
/// `position` is the receiver position (ECEF, m); `receiver` names the receiver in the
/// error (C `base`). `nav` gives the GLONASS channel for the carrier frequency.
///
/// Gives [`Error::RoverPositionUnknown`] or [`Error::BasePositionUnknown`] when the norm of
/// `position` is not above half the earth radius (C line 1036, return 0). For each record,
/// C skips in this order, and the record keeps no residual: no state or the geometric
/// distance is not above 0 (1053, no look angles either); the elevation is below the mask
/// (1054, look angles are set); the satellite is excluded (1057, [`is_excluded`], look
/// angles are set). The range is `r - CLIGHT*dts + mapfh*zhd` (1060-1065) with the
/// Saastamoinen delay of the zenith and the dry Niell mapping. For each slot below
/// `frequencies` with a carrier frequency, the phase residual is `L*CLIGHT/freq-r-dant`
/// and the code residual `P-r-dant` (999-1000); the order of the operations is the C one.
///
/// The system test of C `satexclude` (`if (!(sys&opt->navsys)) return 1;`,
/// `src/rtkcmn.c:540`) is not made here: the caller drops the records of systems that are not
/// used before it calls this function, as C `procpos` does (`if ((satsys(obs_ptr[i].sat,NULL)
/// &popt->navsys)&&...`, `src/postpos.c:457-461`); the engine of RR-68 does it. The test of
/// [`is_excluded`] here is the health and variance test only.
pub(crate) fn zero_difference(
    receiver: Receiver,
    records: &[ObsRecord],
    states: &[Option<SatState>],
    position: &[f64; 3],
    options: &RtkOptions,
    nav: &Navigation,
) -> Result<Vec<ZeroDifference>, Error> {
    if norm(position) <= MIN_POSITION_NORM {
        return Err(match receiver {
            Receiver::Rover => Error::RoverPositionUnknown,
            Receiver::Base => Error::BasePositionUnknown,
        });
    }
    let geodetic = ecef_to_geodetic(position);
    // C computes it for each satellite; the value does not change
    let zhd = saastamoinen_delay(&geodetic, ZENITH_ELEVATION, DRY_HUMIDITY);
    let states = states.iter().copied().chain(core::iter::repeat(None));
    Ok(records
        .iter()
        .zip(states)
        .map(|(record, state)| {
            let site = Site {
                position,
                geodetic: &geodetic,
                zhd,
            };
            record_difference(record, state.as_ref(), &site, options, nav)
        })
        .collect())
}

/// What `zdres` knows about the receiver.
struct Site<'a> {
    position: &'a [f64; 3],
    geodetic: &'a [f64; 3],
    zhd: f64,
}

/// The body of the loop of `zdres` (`src/rtkpos.c:1051-1074`) for one record.
fn record_difference(
    record: &ObsRecord,
    state: Option<&SatState>,
    site: &Site,
    options: &RtkOptions,
    nav: &Navigation,
) -> ZeroDifference {
    let mut out = ZeroDifference::default();
    let Some(state) = state else { return out };
    let Some((distance, unit)) = geometric_distance(&state.position, site.position) else {
        return out;
    };
    if distance <= 0.0 {
        return out;
    }
    let (azimuth, elevation) = azimuth_elevation(site.geodetic, &unit);
    out.look = Some(Look {
        unit,
        azimuth,
        elevation,
    });
    if elevation < options.elevation_mask || is_excluded(record.satellite.system(), state) {
        return out;
    }
    let mut r = distance;
    r += -CLIGHT * state.clock_bias; // 1060
    let (mapfh, _) = niell_mapping(record.time, site.geodetic, elevation); // 1064
    r += mapfh * site.zhd; // 1065
    let dant = NO_ANTENNA_CORRECTION; // 1067-1069, S6
    // C `NF(opt)` (`src/rtkpos.c:79`, line 1029). Seam S4-8c (RR-81): with the
    // ionosphere-free combination it is 1.
    let slots = used_frequencies(options);
    // Seam S4-8c (RR-81): the ionosphere-free branch of `zdres_sat` (968-989) makes one
    // combined phase and code residual from slot 0 and a second slot, here.
    // zdres_sat, 991-1003; the SNR mask of 995-997 is S6
    let values = record.phase.iter().zip(&record.pseudorange);
    for (slot, (phase, pseudorange)) in values.enumerate().take(slots) {
        let Some(frequency) = slot_frequency(record, slot, nav) else {
            continue; // 992
        };
        out.frequency[slot] = Some(frequency);
        if let Some(l) = phase.filter(|l| *l != 0.0) {
            // C order: L*CLIGHT/freq-r-dant
            out.phase[slot] = nonzero(l * CLIGHT / frequency - r - dant);
        }
        if let Some(p) = pseudorange.filter(|p| *p != 0.0) {
            out.code[slot] = nonzero(p - r - dant);
        }
    }
    out
}

/// The satellites that the rover and the base have in common, as pairs of the index of the
/// rover record and of the base record. C: `selsat`, `src/rtkpos.c:465-481`.
///
/// Both lists are sorted by satellite number. A satellite is common when the elevation at
/// the base is not below the mask (475). `base_differences` is the result of
/// [`zero_difference`] for the base records; a record without look angles has the elevation
/// 0.0, as the C array `azel` that starts with zeros (`src/rtkpos.c:1996`).
pub(crate) fn common_satellites(
    rover: &[ObsRecord],
    base: &[ObsRecord],
    base_differences: &[ZeroDifference],
    elevation_mask: f64,
) -> Vec<(usize, usize)> {
    let (mut i, mut j) = (0, 0);
    let mut pairs = Vec::new();
    while let (Some(u), Some(r)) = (rover.get(i), base.get(j)) {
        if u.satellite < r.satellite {
            i += 1;
        } else if u.satellite > r.satellite {
            j += 1;
        } else {
            let elevation = base_differences
                .get(j)
                .and_then(|d| d.look)
                .map_or(0.0, |look| look.elevation);
            if elevation >= elevation_mask {
                pairs.push((i, j));
            }
            i += 1;
            j += 1;
        }
    }
    pairs
}

/// The group of a system in the loop of `ddres`: the position of the one `m` for which C
/// `test_sys` is true, `src/rtkpos.c:1183-1195`. GPS and SBAS share the group 0.
fn system_group(system: System) -> usize {
    match system {
        System::Gps | System::Sbas => 0,
        System::Glonass => 1,
        System::Galileo => 2,
        System::BeiDou => 3,
        System::Qzss => 4,
        System::Navic => 5,
    }
}

/// The inputs of [`measurement_variance`]. C: the arguments of `varerr`.
#[derive(Clone, Copy, Debug)]
pub(crate) struct VarianceTerms {
    /// The system of the satellite. C: `sys`.
    pub(crate) system: System,
    /// The elevation at the rover (rad). C: `el`.
    pub(crate) elevation: f64,
    /// The SNR at the rover (dB-Hz), a C `float`. C: `snr_rover`.
    pub(crate) snr_rover: f32,
    /// The SNR at the base (dB-Hz), a C `float`. C: `snr_base`.
    pub(crate) snr_base: f32,
    /// The baseline length (m). C: `bl`.
    pub(crate) baseline: f64,
    /// The time difference of base and rover (s). C: `dt`.
    pub(crate) dt: f64,
    /// The frequency index. C: `frq=f%nf`, line 411; below 4.
    pub(crate) frequency: usize,
    /// A code measurement, else a phase one. C: `code=f<nf?0:1`, line 411.
    pub(crate) code: bool,
}

/// The variance of the single difference (rover minus base) of one satellite and one
/// measurement (m^2). C: `varerr`, `src/rtkpos.c:401-447`: the factor 2.0 of line 434 and the
/// two SNR terms of lines 437-438 (rover and base) count both receivers. It is without the
/// ionosphere-free factor (445, S4-8c) and without the receiver standard deviation term
/// (440-443, `err[7]`, open question Q4).
///
/// The factor `fact` is the code error ratio of the frequency for code, and for phase the
/// ratio of the frequency to the ratio of the first frequency (413-415). The options check
/// does not reject an error ratio of 0: then C divides by it and so does this function, and
/// it reports no error. With `e0 = error_ratio[0]` and `ef = error_ratio[frequency]`:
///
/// * Phase with `e0 = 0`: `fact` is `0/0 = NaN` when `ef = 0` (so for the first frequency),
///   and `ef/0 = +inf` when `ef > 0`. A NaN `fact` gives a NaN variance whatever the error
///   terms are (`NaN*0` is NaN). An infinite `fact` gives `a = inf*phase_error` and
///   `b = inf*phase_error_elevation` (lines 429-430): the variance is `+inf` when both
///   options are above 0, and NaN when one of them is 0 (`inf*0` is NaN, and the NaN is in
///   the sum of line 434).
/// * Code with `ef = 0`, and phase with `ef = 0` and `e0 > 0`: `fact` is 0, so `a` and `b`
///   are 0 and the variance is `2.0*(c*c)+d*d` when the sine of the elevation is not 0 (at
///   the elevation 0, `b*b/sinel/sinel` is `0/0`, NaN). The SNR term (line 436,
///   `e=fact*err[6]`) is 0 too, so it adds 0.0 only while the sum of the two power terms is
///   finite (`0*inf` is NaN). Code with `ef > 0` and `e0 = 0` is not affected: code does not
///   divide (line 413).
/// * An `snr_error` of 0 skips the SNR term (line 435, `err[6]>0`).
///
/// The SNR enters as the C `float` converted to `double`. The order of the operations is the
/// one of C: `2.0*(a*a+b*b/sinel/sinel+c*c)+d*d`.
pub(crate) fn measurement_variance(options: &RtkOptions, terms: &VarianceTerms) -> f64 {
    let sinel = math::sin(terms.elevation);
    let ratio = options.error_ratio[terms.frequency];
    let mut fact = if terms.code {
        ratio // 413
    } else {
        ratio / options.error_ratio[0] // 415
    };
    fact *= error_factor(terms.system); // 418-427
    let a = fact * options.phase_error;
    let b = fact * options.phase_error_elevation;
    let c = options.phase_error_baseline * terms.baseline / BASELINE_UNIT;
    let d = CLIGHT * options.clock_stability * terms.dt;
    let mut var = DIFFERENCE_FACTOR * (a * a + b * b / sinel / sinel + c * c) + d * d;
    if options.snr_error > 0.0 {
        let e = fact * options.snr_error;
        let term = |snr: f32| {
            math::powf(
                SNR_BASE,
                SNR_EXPONENT * max_or_zero(options.snr_max - f64::from(snr)),
            )
        };
        var += e * e * (term(terms.snr_rover) + term(terms.snr_base));
    }
    // Seam S4-8c (RR-81): with the ionosphere-free combination C multiplies `var` by
    // `SQR(3.0)` here (line 445).
    var
}

/// C: `MAX(x,0)`, `src/rtkpos.c:63` (`(x)>=(y)?(x):(y)`); NaN gives 0.
fn max_or_zero(x: f64) -> f64 {
    if x >= 0.0 { x } else { 0.0 }
}

/// The covariance of the double differences, `nv x nv` with the element `(a, b)` at
/// `a + b*nv`. C: `ddcov`, `src/rtkpos.c:1101-1116`.
///
/// `group_sizes` are the numbers of the double differences of each group (C `nb`), `ri` and
/// `rj` the variances of the first and the second satellite of each double difference;
/// `nv` is `ri.len()`. In a group the element `(k+i, k+j)` is `ri[k+i]`, plus `rj[k+i]` when
/// `i == j`. Everything outside the groups is 0.0. The sum of the group sizes must not be
/// above `nv`, and `rj` has the length of `ri`.
pub(crate) fn double_difference_covariance(
    group_sizes: &[usize],
    ri: &[f64],
    rj: &[f64],
) -> Vec<f64> {
    let nv = ri.len();
    let mut r = vec![0.0; nv * nv];
    let mut k = 0;
    for &size in group_sizes {
        for i in 0..size {
            for j in 0..size {
                r[k + i + (k + j) * nv] = ri[k + i] + if i == j { rj[k + i] } else { 0.0 };
            }
        }
        k += size;
    }
    r
}

/// The inputs of [`double_differences`]. C: the arguments of `ddres` that the float path
/// reads.
pub(crate) struct DoubleDifferenceInput<'a> {
    /// The rover records (C `obs[0..nu]`).
    pub(crate) records: &'a [ObsRecord],
    /// The zero differences of the rover records, from the current rover position (C `y`,
    /// `e`, `azel`, `freq` of the rover).
    pub(crate) rover: &'a [ZeroDifference],
    /// The zero differences of the base records (C `y` of the base).
    pub(crate) base: &'a [ZeroDifference],
    /// The common satellites, as the pairs of [`common_satellites`] (C `iu`, `ir`, `sat`).
    pub(crate) pairs: &'a [(usize, usize)],
    /// The states of this pass: the position, the troposphere, the phase biases and their
    /// variances (C `x`, `P`).
    pub(crate) states: &'a States,
    /// The base position (C `rtk->rb`).
    pub(crate) base_position: &'a [f64; 3],
    /// The solution time (C `rtk->sol.time`), the time of the troposphere mapping (C
    /// `prectrop(rtk->sol.time,...)`, `src/rtkpos.c:1246-1247`). It is not the time of the
    /// records.
    pub(crate) time: Time,
    /// The time difference of base and rover (s) (C `dt`).
    pub(crate) dt: f64,
    /// The options.
    pub(crate) options: &'a RtkOptions,
}

/// The result of [`double_differences`]. C: `v`, `H`, `R`, `Ri`, `Rj`, `nb` and `nv` of
/// `ddres`.
#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct DoubleDifferences {
    /// The rows of the measurement update: the residual and the coefficients. Empty when
    /// the caller does not ask for rows (C `H` is NULL).
    pub(crate) rows: Vec<Measurement>,
    /// The number of double differences of each group, one for each `(system, frequency,
    /// kind)` that has a reference satellite (C `nb`, with `b` groups); a group can be 0.
    pub(crate) group_sizes: Vec<usize>,
    /// The variances of the reference satellites, one for each double difference (C `Ri`).
    pub(crate) reference_variances: Vec<f64>,
    /// The variances of the other satellites (C `Rj`).
    pub(crate) satellite_variances: Vec<f64>,
    /// One entry for each double difference, also in a pass without rows (the trace line
    /// of C and the input of `valpos`).
    pub(crate) trace: Vec<DoubleDifference>,
}

/// The double differences of the residuals. C: `ddres`, `src/rtkpos.c:1213-1444`, without
/// the parts of S4-8c and S4-9 (see the seam comments in the code); the ionosphere terms of
/// the estimated ionosphere (1241-1244 and 1294-1303) and the troposphere terms of the
/// estimated troposphere (1245-1248 and 1304-1312) are in.
///
/// It writes the tracks of the satellites: first all `code_residual` and `phase_residual`
/// become `None` (1235-1237); then the residual of each satellite that is the second one of
/// a double difference (1361-1362, before the outlier test); `valid` and `reject_count` as
/// the outlier test and the valid flags of C (1375-1403). `valid` is not cleared here: C
/// clears `vsat` in `relpos` (2003). An outlier pushes [`RtkEvent::OutlierRejected`].
///
/// With `pass` [`DoubleDifferencePass::PostFit`] (C `H` is NULL, the pass after the update,
/// 2118) no row of the measurement update is made; the rest, with the outlier test and the
/// counters, is the same. Every trace row carries `pass`.
///
/// The systems form groups in the order GPS with SBAS, GLONASS, Galileo, BeiDou, QZSS,
/// NavIC (1251, 1183-1195); in each group, the phase of the frequencies comes first, then
/// the code of the frequencies (1254). The reference satellite of a group is the valid
/// satellite with the highest rover elevation, not SBAS; a later satellite with the same
/// elevation replaces it; a satellite with the slip bit is not taken once a reference
/// exists, but is taken when it is the first valid one (1258-1266). A group without a
/// reference makes no entry in `group_sizes`.
///
/// For the position states the coefficient is `-e_i+e_j` of the rover unit vectors (1291);
/// a phase row has also the two phase biases, with `CLIGHT/freq` (1313-1325), and a code row
/// has none. The residual is reduced by the bias terms with the values of `states`. The
/// limit of the outlier test is `maxinno*threshadj`, with `threshadj` 10 when the variance
/// of one of the two bias states is exactly the square of `bias_std` (1365-1373; the square
/// is computed as C does, `std*std`). Note: with a `bias_std` of 0 and a bias state with the
/// variance 0.0 (also a state that is not held and has no kept variance), the variance is
/// equal to the square, as in C.
///
/// With an estimated troposphere each row, code or phase, has the troposphere terms after the
/// position coefficients (1304-1312): see [`add_troposphere_terms`]. The factors are made once
/// for all common satellites (1245-1248) with the time of the input, the solution time.
///
/// `Ri` and `Rj` come from [`measurement_variance`] with the rover elevation (1384-1391);
/// a phase row has 0.01 added to `Ri` when the rover record of the first satellite has the
/// half-cycle flag in the slot, and the same for `Rj` and the second satellite (1393-1394).
///
/// The record `input.records[iu]` is the one of the pair `(iu, ir)`; an index out of range
/// is a bug of the caller and panics.
pub(crate) fn double_differences(
    input: &DoubleDifferenceInput,
    tracks: &mut Tracks,
    events: &mut Vec<RtkEvent>,
    pass: DoubleDifferencePass,
) -> DoubleDifferences {
    let options = input.options;
    // C `NF(opt)` (`src/rtkpos.c:79`, line 1221). Seam S4-8c (RR-81): with the
    // ionosphere-free combination it is 1.
    let slots = used_frequencies(options);
    let baseline = baseline_length(input.states, input.base_position); // 1227
    for (_, track) in tracks.iter_mut() {
        track.code_residual = [None; MAX_FREQUENCIES]; // 1235-1237
        track.phase_residual = [None; MAX_FREQUENCIES];
    }
    // The ionosphere factors `im` (1241-1244); the list is empty unless the ionosphere is
    // estimated.
    let ionosphere = ionosphere_factors(input);
    // The troposphere factors `tropu`, `tropr`, `dtdxu`, `dtdxr` (1245-1248); the list is
    // empty with the model troposphere.
    let troposphere = troposphere_factors(input);
    let mut out = DoubleDifferences::default();
    for group in 0..SYSTEM_GROUPS {
        for f in 0..slots * 2 {
            let (frq, code) = (f % slots, f >= slots);
            let Some(i) = reference_index(input, tracks, group, frq, code) else {
                continue;
            };
            let group_pass = Pass {
                pass,
                baseline,
                group,
                frq,
                code,
            };
            let mut count = 0;
            for j in 0..input.pairs.len() {
                if let Some(row) = pair_row(
                    input,
                    tracks,
                    events,
                    (&group_pass, &ionosphere, &troposphere),
                    (i, j),
                ) {
                    out.reference_variances.push(row.variances.0);
                    out.satellite_variances.push(row.variances.1);
                    out.trace.push(row.trace);
                    out.rows.extend(row.measurement);
                    count += 1;
                }
            }
            out.group_sizes.push(count); // 1424 and 1426
        }
    }
    // Seam S4-9 (RR-71): the baseline length constraint `constbl` (1430-1434) adds a row and
    // a group here.
    out
}

/// The satellite of the pair `j` for the check `validobs`: rover and base residual of the
/// slot, both not 0.0. C: `validobs`, `src/rtkpos.c:1088-1092`.
fn observed(input: &DoubleDifferenceInput, j: usize, frq: usize, code: bool) -> Option<(f64, f64)> {
    let &(iu, ir) = input.pairs.get(j)?;
    let rover = input.rover.get(iu)?.residual(code, frq)?;
    let base = input.base.get(ir)?.residual(code, frq)?;
    (rover != 0.0 && base != 0.0).then_some((rover, base))
}

/// The index in `pairs` of the reference satellite of a group, if any. C: `src/rtkpos.c:1258-1266`.
fn reference_index(
    input: &DoubleDifferenceInput,
    tracks: &Tracks,
    group: usize,
    frq: usize,
    code: bool,
) -> Option<usize> {
    let elevation = |j: usize| {
        let (iu, _) = input.pairs[j];
        input.rover[iu].look.map_or(0.0, |look| look.elevation)
    };
    let mut reference: Option<usize> = None;
    for (j, &(iu, _)) in input.pairs.iter().enumerate() {
        let satellite = input.records[iu].satellite;
        let system = satellite.system();
        if system_group(system) != group || system == System::Sbas {
            continue; // 1260
        }
        if observed(input, j, frq, code).is_none() {
            continue; // 1261
        }
        let slipped = tracks
            .get(satellite)
            .is_some_and(|track| track.slip[frq] & LLI_SLIP != 0);
        if reference.is_some() && slipped {
            continue; // 1263
        }
        if reference.is_none_or(|i| elevation(j) >= elevation(i)) {
            reference = Some(j); // 1264
        }
    }
    reference
}

/// The loop variables of one `(group, slot, kind)` of `ddres`.
#[derive(Clone, Copy)]
struct Pass {
    pass: DoubleDifferencePass,
    baseline: f64,
    group: usize,
    frq: usize,
    code: bool,
}

/// One double difference as it comes out of [`pair_row`].
struct PairRow {
    measurement: Option<Measurement>,
    variances: (f64, f64),
    trace: DoubleDifference,
}

/// The body of the loop over `j` of `ddres` (`src/rtkpos.c:1269-1425`) for the reference
/// `i`, the other satellite `j`, the slot and kind, and the system group. `None` when C
/// skips the satellite or rejects the double difference.
fn pair_row(
    input: &DoubleDifferenceInput,
    tracks: &mut Tracks,
    events: &mut Vec<RtkEvent>,
    (pass, ionosphere, troposphere): (&Pass, &[f64], &[TroposphereFactors]),
    (i, j): (usize, usize),
) -> Option<PairRow> {
    let Pass {
        pass,
        baseline,
        group,
        frq,
        code,
    } = *pass;
    if i == j {
        return None; // 1270
    }
    let options = input.options;
    let ((iu_i, _), (iu_j, _)) = (input.pairs[i], input.pairs[j]);
    let (sat_i, sat_j) = (input.records[iu_i].satellite, input.records[iu_j].satellite);
    let (freq_i, freq_j) = (
        input.rover[iu_i].frequency[frq],
        input.rover[iu_j].frequency[frq],
    );
    let (Some(freq_i), Some(freq_j)) = (freq_i, freq_j) else {
        return None;
    };
    if freq_i <= 0.0 || freq_j <= 0.0 {
        return None; // 1275
    }
    if system_group(sat_j.system()) != group {
        return None; // 1276
    }
    let ((yu_i, yr_i), (yu_j, yr_j)) = (
        observed(input, i, frq, code)?,
        observed(input, j, frq, code)?, // 1277
    );
    // 1285-1286
    let mut v = (yu_i - yr_i) - (yu_j - yr_j);
    let (unit_i, unit_j) = (
        input.rover[iu_i].look.map_or([0.0; 3], |look| look.unit),
        input.rover[iu_j].look.map_or([0.0; 3], |look| look.unit),
    );
    // 1291: the coefficients of the position
    let mut h: Vec<(StateKey, f64)> = unit_i
        .iter()
        .zip(&unit_j)
        .enumerate()
        .map(|(k, (ei, ej))| (StateKey::Position(k), -ei + ej))
        .collect();
    // The ionosphere terms (1294-1303): `ionosphere` has one entry for each pair, and none
    // unless the ionosphere is estimated.
    if let (Some(&im_i), Some(&im_j)) = (ionosphere.get(i), ionosphere.get(j)) {
        add_ionosphere_terms(
            (&mut v, &mut h),
            input.states,
            (sat_i, sat_j),
            (im_i, im_j),
            (freq_i, freq_j),
            code,
        );
    }
    // The troposphere terms (1304-1312), for code and phase rows: `troposphere` has one entry
    // for each pair, and none with the model troposphere.
    if let (Some(factor_i), Some(factor_j)) = (troposphere.get(i), troposphere.get(j)) {
        add_troposphere_terms((&mut v, &mut h), options, (factor_i, factor_j));
    }
    let (key_i, key_j) = (StateKey::Bias(frq, sat_i), StateKey::Bias(frq, sat_j));
    if !code {
        // 1313-1325; the ionosphere-free branch 1326-1331 is S4-8c (RR-81)
        v -= CLIGHT / freq_i * input.states.value(key_i)
            - CLIGHT / freq_j * input.states.value(key_j);
        h.push((key_i, CLIGHT / freq_i));
        h.push((key_j, -CLIGHT / freq_j));
    }
    // 1336-1358: the GLONASS and SBAS terms subtract icbias terms that are 0.0 here (S5)
    let kind = if code {
        ResidualKind::Code
    } else {
        ResidualKind::Phase
    };
    {
        let track = track_for(tracks, sat_j, options);
        let slot = if code {
            &mut track.code_residual
        } else {
            &mut track.phase_residual
        };
        slot[frq] = nonzero(v); // 1361-1362
    }
    let std_squared = options.bias_std * options.bias_std; // SQR(std[0])
    let new_bias =
        input.states.variance(key_i) == std_squared || input.states.variance(key_j) == std_squared;
    let factor = if new_bias {
        NEW_BIAS_LIMIT_FACTOR
    } else {
        NORMAL_LIMIT_FACTOR
    };
    let limit = if code {
        options.max_innovation_code
    } else {
        options.max_innovation_phase
    };
    if v.abs() > limit * factor {
        let track = track_for(tracks, sat_j, options);
        track.valid[frq] = false; // 1376
        track.reject_count[frq] = track.reject_count[frq].wrapping_add(1); // 1377
        events.push(RtkEvent::OutlierRejected {
            reference: sat_i,
            satellite: sat_j,
            kind,
            frequency: frq,
            residual: v,
        });
        return None;
    }
    let (rover_i, rover_j) = (&input.records[iu_i], &input.records[iu_j]);
    let terms = |satellite: Satellite, index: usize, tracks: &Tracks| {
        let track = tracks.get(satellite);
        VarianceTerms {
            system: satellite.system(),
            elevation: input.rover[index].look.map_or(0.0, |look| look.elevation),
            snr_rover: track.map_or(0.0, |t| t.snr_rover[frq]),
            snr_base: track.map_or(0.0, |t| t.snr_base[frq]),
            baseline,
            dt: input.dt,
            frequency: frq,
            code,
        }
    };
    let mut ri = measurement_variance(options, &terms(sat_i, iu_i, tracks));
    let mut rj = measurement_variance(options, &terms(sat_j, iu_j, tracks));
    if !code && rover_i.lli[frq] & LLI_HALFC != 0 {
        ri += HALF_CYCLE_VARIANCE; // 1393
    }
    if !code && rover_j.lli[frq] & LLI_HALFC != 0 {
        rj += HALF_CYCLE_VARIANCE; // 1394
    }
    if !code {
        // 1397-1400: valid only with phase data
        for satellite in [sat_i, sat_j] {
            track_for(tracks, satellite, options).valid[frq] = true;
        }
    }
    let lock = tracks.get(sat_j).map_or(0, |track| track.lock[frq]);
    let trace = DoubleDifference {
        pass,
        reference: sat_i,
        satellite: sat_j,
        kind,
        frequency: frq,
        residual: v,
        reference_variance: ri,
        satellite_variance: rj,
        lock,
        bias: nonzero(input.states.value(key_j)),
        bias_variance: nonzero(input.states.variance(key_j)),
    };
    Some(PairRow {
        measurement: matches!(pass, DoubleDifferencePass::Iteration(_))
            .then_some(Measurement { v, h }),
        variances: (ri, rj),
        trace,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::atmos::ionospheric_mapping;
    use crate::consts::{FREQL1, FREQL2, RE_WGS84};
    use crate::coord::{enu_rotation, geodetic_to_ecef};
    use crate::ephemeris::GroupDelay;
    use crate::rtk::atmosphere::tests::c_prectrop;
    use crate::rtk::{RtkIonosphere, RtkTroposphere};
    use crate::signal::Code;

    fn sat(system: System, prn: u8) -> Satellite {
        Satellite::new(system, prn).unwrap()
    }

    fn g(prn: u8) -> Satellite {
        sat(System::Gps, prn)
    }

    fn epoch() -> Time {
        Time::from_gps_week(2000, 0.0).unwrap()
    }

    fn record(satellite: Satellite) -> ObsRecord {
        ObsRecord {
            satellite,
            receiver: Receiver::Rover,
            time: epoch(),
            code: [Some(Code::L1C), Some(Code::L2W), None, None],
            phase: [Some(1.0e8), Some(7.0e7), None, None],
            pseudorange: [Some(2.2e7), Some(2.2e7 + 3.0), None, None],
            doppler: [None; 4],
            snr: [None; 4],
            lli: [0; 4],
        }
    }

    // ---- zero_difference ----

    fn geodetic() -> [f64; 3] {
        [35.0 * D2R, 135.0 * D2R, 50.0]
    }

    /// A point at 2e7 m from the receiver in the direction `east*E + up*U` (ECEF, m).
    fn point(rr: &[f64; 3], east: f64, up: f64) -> [f64; 3] {
        let rotation = enu_rotation(&geodetic());
        let mut out = *rr;
        for (k, value) in out.iter_mut().enumerate() {
            *value += 2.0e7 * (east * rotation[0][k] + up * rotation[2][k]);
        }
        out
    }

    fn state(position: [f64; 3], clock_bias: f64, health: u32) -> SatState {
        SatState {
            transmit_time: epoch(),
            position,
            velocity: [0.0; 3],
            clock_bias,
            clock_drift: 0.0,
            variance: 1.0,
            health,
            group_delay: GroupDelay::Tgd(0.0),
        }
    }

    fn options() -> RtkOptions {
        RtkOptions {
            elevation_mask: 15.0 * D2R,
            ..RtkOptions::default()
        }
    }

    fn nav() -> Navigation {
        Navigation::new(Vec::new(), None)
    }

    /// The range of C `zdres` for a record, with the owners of the single steps.
    fn expected_range(rr: &[f64; 3], state: &SatState) -> f64 {
        let (distance, unit) = geometric_distance(&state.position, rr).unwrap();
        let geodetic = ecef_to_geodetic(rr);
        let (_, elevation) = azimuth_elevation(&geodetic, &unit);
        let zhd = saastamoinen_delay(&geodetic, 90.0 * D2R, 0.0);
        let (mapfh, _) = niell_mapping(epoch(), &geodetic, elevation);
        let mut r = distance;
        r += -CLIGHT * state.clock_bias; // 1060
        r += mapfh * zhd; // 1065
        r
    }

    /// Rule 1, C 1036: a position with a norm up to `RE_WGS84/2` is not a position.
    #[test]
    fn a_receiver_at_the_origin_gives_an_error() {
        let (records, states) = (vec![record(g(1))], vec![None]);
        let run = |receiver, position: [f64; 3]| {
            zero_difference(receiver, &records, &states, &position, &options(), &nav())
        };
        assert_eq!(
            run(Receiver::Rover, [0.0; 3]),
            Err(Error::RoverPositionUnknown)
        );
        assert_eq!(
            run(Receiver::Base, [0.0; 3]),
            Err(Error::BasePositionUnknown)
        );
        let half = RE_WGS84 / 2.0;
        assert!(run(Receiver::Rover, [half, 0.0, 0.0]).is_err()); // `<=`
        assert!(run(Receiver::Rover, [half + 1.0, 0.0, 0.0]).is_ok());
    }

    /// Rule 1, C 1053: no state, a state with a norm below `RE_WGS84`, and a distance that
    /// is 0 (the satellite is at the receiver) give no look angles and no residuals.
    #[test]
    fn a_record_without_state_or_distance_has_nothing() {
        let rr = [RE_WGS84 + 1000.0, 0.0, 0.0];
        let records = vec![record(g(1)), record(g(2)), record(g(3))];
        let states = vec![
            None,
            Some(state([1.0e6, 0.0, 0.0], 0.0, 0)),
            Some(state(rr, 0.0, 0)),
        ];
        let out =
            zero_difference(Receiver::Rover, &records, &states, &rr, &options(), &nav()).unwrap();
        assert_eq!(out, vec![ZeroDifference::default(); 3]);
    }

    /// Rule 1, C 1054: below the mask the look angles are set and nothing else.
    #[test]
    fn a_record_below_the_mask_has_look_angles_only() {
        let rr = geodetic_to_ecef(&geodetic());
        let low = state(point(&rr, 0.95, 0.05), 0.0, 0);
        let out = zero_difference(
            Receiver::Rover,
            &[record(g(1))],
            &[Some(low)],
            &rr,
            &options(),
            &nav(),
        )
        .unwrap();
        let look = out[0].look.unwrap();
        assert!(look.elevation > 0.0 && look.elevation < 15.0 * D2R);
        assert_eq!(out[0].phase, [None; 4]);
        assert_eq!(out[0].code, [None; 4]);
        assert_eq!(out[0].frequency, [None; 4]);
    }

    /// Rule 1, C 1057: an unhealthy satellite has the look angles and nothing else.
    #[test]
    fn an_unhealthy_record_has_look_angles_only() {
        let rr = geodetic_to_ecef(&geodetic());
        let high = point(&rr, 0.0, 1.0);
        let states = [Some(state(high, 0.0, 1)), Some(state(high, 0.0, 0))];
        let records = [record(g(1)), record(g(2))];
        let out =
            zero_difference(Receiver::Rover, &records, &states, &rr, &options(), &nav()).unwrap();
        assert!(out[0].look.is_some());
        assert_eq!((out[0].phase[0], out[0].code[0]), (None, None));
        assert!(out[1].phase[0].is_some() && out[1].code[0].is_some());
    }

    /// Rule 1, C 992: a slot without a carrier frequency has no residual; a slot at or
    /// above `frequencies` is not looked at (the loop of 991); GLONASS band 1 without a
    /// channel has no frequency (`code2freq_GLO`, `src/rtkcmn.c:629`).
    #[test]
    fn a_slot_without_a_carrier_frequency_has_no_residual() {
        let rr = geodetic_to_ecef(&geodetic());
        let high = Some(state(point(&rr, 0.0, 1.0), 0.0, 0));
        let mut no_code = record(g(1));
        no_code.code[1] = None;
        let glonass = record(sat(System::Glonass, 1));
        let records = [no_code, glonass, record(g(2))];
        let states = [high, high, high];
        let mut two = options();
        two.frequencies = 2;
        let out = zero_difference(Receiver::Rover, &records, &states, &rr, &two, &nav()).unwrap();
        assert_eq!(out[0].frequency, [Some(FREQL1), None, None, None]);
        assert!(out[0].phase[0].is_some() && out[0].phase[1].is_none());
        assert!(out[0].code[1].is_none());
        assert_eq!(out[1].frequency, [None; 4]); // 992
        assert_eq!(out[2].frequency, [Some(FREQL1), Some(FREQL2), None, None]);
        let mut one = options();
        one.frequencies = 1;
        let out = zero_difference(Receiver::Rover, &records, &states, &rr, &one, &nav()).unwrap();
        assert_eq!(out[2].frequency, [Some(FREQL1), None, None, None]);
        assert_eq!(out[2].phase[1], None);
    }

    /// Rule 1, C 999-1000 and 1060-1065: `L*CLIGHT/freq-r-dant` and `P-r-dant` with
    /// `r = geodist - CLIGHT*dts + mapfh*zhd`. The bits are equal: the test makes the C
    /// operations in the C order with the owners of the single steps.
    #[test]
    fn residuals_follow_the_c_formula() {
        let rr = geodetic_to_ecef(&geodetic());
        let high = state(point(&rr, 0.2, 0.8), 1.0e-4, 0);
        let r = expected_range(&rr, &high);
        let record = record(g(1));
        let out = zero_difference(
            Receiver::Rover,
            core::slice::from_ref(&record),
            &[Some(high)],
            &rr,
            &options(),
            &nav(),
        )
        .unwrap();
        let (l, p) = (record.phase[0].unwrap(), record.pseudorange[0].unwrap());
        let dant = 0.0;
        assert_eq!(out[0].phase[0], Some(l * CLIGHT / FREQL1 - r - dant));
        assert_eq!(out[0].code[0], Some(p - r - dant));
        let (l2, p2) = (record.phase[1].unwrap(), record.pseudorange[1].unwrap());
        assert_eq!(out[0].phase[1], Some(l2 * CLIGHT / FREQL2 - r - dant));
        assert_eq!(out[0].code[1], Some(p2 - r - dant));
        // the clock term and the troposphere term are in r: the range is not the distance
        let (distance, _) = geometric_distance(&high.position, &rr).unwrap();
        assert!((r - distance - (-CLIGHT * 1.0e-4)).abs() > 1.0);
    }

    /// Rule 1, C 999-1000 and 1091: a phase or code value of 0.0 gives no residual, and a
    /// residual that is exactly 0.0 counts as missing.
    #[test]
    fn a_zero_value_or_a_zero_residual_is_missing() {
        let rr = geodetic_to_ecef(&geodetic());
        let high = state(point(&rr, 0.2, 0.8), 0.0, 0);
        let r = expected_range(&rr, &high);
        let mut zero_phase = record(g(1));
        zero_phase.phase[0] = Some(0.0);
        let mut exact = record(g(2));
        exact.pseudorange[0] = Some(r); // `P-r-dant` is exactly 0.0
        let mut no_code = record(g(3));
        no_code.pseudorange[0] = None;
        let records = [zero_phase, exact, no_code];
        let states = [Some(high); 3];
        let out =
            zero_difference(Receiver::Rover, &records, &states, &rr, &options(), &nav()).unwrap();
        assert_eq!((out[0].phase[0], out[0].code[0].is_some()), (None, true));
        assert_eq!((out[1].code[0], out[1].phase[0].is_some()), (None, true));
        assert_eq!((out[2].code[0], out[2].phase[0].is_some()), (None, true));
    }

    // ---- common_satellites ----

    fn look(elevation: f64) -> ZeroDifference {
        ZeroDifference {
            look: Some(Look {
                unit: [0.0; 3],
                azimuth: 0.0,
                elevation,
            }),
            ..ZeroDifference::default()
        }
    }

    /// Rule 2, C 472-479: two sorted lists with gaps on both sides; the common satellites
    /// come in order with both indexes. The base elevation of G02 is above the mask, of G04
    /// equal to it, of G06 one bit below; E01 is above.
    #[test]
    fn common_satellites_are_found_in_order_with_the_mask() {
        let mask = 15.0 * D2R;
        let rover: Vec<_> = [g(1), g(2), g(4), g(6), sat(System::Galileo, 1)]
            .map(record)
            .into();
        let base: Vec<_> = [
            g(2),
            g(3),
            g(4),
            g(5),
            g(6),
            sat(System::Galileo, 1),
            sat(System::Galileo, 3),
        ]
        .map(record)
        .into();
        let below = f64::from_bits(mask.to_bits() - 1);
        let elevations = [0.5, 0.5, mask, 0.5, below, 0.5, 0.5];
        let differences: Vec<_> = elevations.map(look).into();
        assert_eq!(
            common_satellites(&rover, &base, &differences, mask),
            vec![(1, 0), (2, 2), (4, 5)]
        );
        assert_eq!(common_satellites(&rover, &base, &differences, 0.75), vec![]);
        assert_eq!(common_satellites(&rover, &[], &[], mask), vec![]);
    }

    /// Rule 2, C 475 and 1996: a base record without look angles has the elevation 0.0 (the
    /// array `azel` starts with zeros), so a mask of 0.0 takes it and a mask above does not.
    #[test]
    fn a_base_record_without_look_angles_has_the_elevation_zero() {
        let rover = [record(g(1))];
        let base = [record(g(1))];
        let none = [ZeroDifference::default()];
        assert_eq!(common_satellites(&rover, &base, &none, 0.0), vec![(0, 0)]);
        assert_eq!(common_satellites(&rover, &base, &none, 0.1), vec![]);
    }

    // ---- measurement_variance ----

    fn variance_options() -> RtkOptions {
        RtkOptions {
            phase_error: 0.5,
            phase_error_elevation: 0.25,
            phase_error_baseline: 0.5,
            clock_stability: 0.0,
            error_ratio: [300.0, 600.0, 300.0, 300.0],
            ..RtkOptions::default()
        }
    }

    fn terms(system: System, frequency: usize, code: bool) -> VarianceTerms {
        VarianceTerms {
            system,
            elevation: 90.0 * D2R, // sin is exactly 1.0
            snr_rover: 0.0,
            snr_base: 0.0,
            baseline: 0.0,
            dt: 0.0,
            frequency,
            code,
        }
    }

    /// Rule 4, C 413-415 and 434: phase `fact=eratio[frq]/eratio[0]`, code `fact=eratio[frq]`,
    /// `var=2.0*(a*a+b*b/sinel/sinel+c*c)+d*d` with powers of two, so the tolerance is 0.
    /// GPS phase: a=0.5, b=0.25: 2*(0.25+0.0625). Phase on frequency 2: fact 2. Code on
    /// frequency 2: fact 600, a=300, b=150. GLONASS phase: fact 1.5, a=0.75, b=0.375.
    #[test]
    fn variances_of_gps_and_glonass_are_exact() {
        let o = variance_options();
        let var = |s, f, c| measurement_variance(&o, &terms(s, f, c));
        assert_eq!(var(System::Gps, 0, false), 0.625);
        assert_eq!(var(System::Gps, 1, false), 2.5);
        assert_eq!(var(System::Gps, 1, true), 225000.0);
        assert_eq!(var(System::Glonass, 0, false), 1.40625);
    }

    /// Rule 4, C 418-427: the factor of each system (`src/rtklib.h:121-127`), phase on
    /// frequency 1 with `b=0`: `2*(fact*0.5)^2`.
    #[test]
    fn each_system_has_its_error_factor() {
        let o = RtkOptions {
            phase_error_elevation: 0.0,
            ..variance_options()
        };
        let var = |s| measurement_variance(&o, &terms(s, 0, false));
        assert_eq!(var(System::Gps), 0.5);
        assert_eq!(var(System::Glonass), 1.125);
        assert_eq!(var(System::Galileo), 0.5);
        assert_eq!(var(System::Qzss), 0.5);
        assert_eq!(var(System::BeiDou), 0.5);
        assert_eq!(var(System::Navic), 1.125);
        assert_eq!(var(System::Sbas), 4.5);
    }

    fn close(value: f64, expected: f64) {
        assert!(
            (value - expected).abs() <= 1e-15 * expected.abs(),
            "{value} against {expected}"
        );
    }

    /// Rule 4, C 429-434 with `dt` and `bl` not 0 and the elevation of 30 degrees. The
    /// expected numbers come from the C formula worked out in double precision outside the
    /// code: GLONASS code on frequency 2 (fact 900, a=450, b=225, c=0.5*10000/1e4,
    /// d=CLIGHT*1e-9*2) and GPS code on frequency 1 (fact 300).
    #[test]
    fn variances_with_baseline_clock_and_elevation() {
        let o = RtkOptions {
            clock_stability: 1e-9,
            ..variance_options()
        };
        let all = VarianceTerms {
            elevation: 30.0 * D2R,
            baseline: 10000.0,
            dt: 2.0,
            ..terms(System::Glonass, 1, true)
        };
        close(measurement_variance(&o, &all), 810000.8595020716);
        let plain = VarianceTerms {
            elevation: 30.0 * D2R,
            ..terms(System::Gps, 0, true)
        };
        let o = RtkOptions {
            phase_error_baseline: 0.0,
            ..variance_options()
        };
        close(measurement_variance(&o, &plain), 90000.00000000001);
    }

    /// Rule 4, C 435-439: the SNR term for `err[6]>0`, with the SNR as a C `float` (40.3 is
    /// 40.29999923706055 in `double`). Rover 40.3 and base 60 (above `err[5]`, the maximum
    /// is 0 dB: the factor is 1); and rover 40.3 and base 45.7. The numbers are worked out
    /// in double precision outside the code. With `err[6]` of 0 there is no term.
    #[test]
    fn the_snr_term_uses_the_float_values() {
        let o = RtkOptions {
            snr_error: 0.5,
            snr_max: 52.0,
            ..variance_options()
        };
        let with = |rover, base| VarianceTerms {
            snr_rover: rover,
            snr_base: base,
            ..terms(System::Gps, 0, false)
        };
        close(
            measurement_variance(&o, &with(40.3, 60.0)),
            4.572771620020209,
        );
        close(
            measurement_variance(&o, &with(40.3, 45.7)),
            5.389220229677626,
        );
        let off = RtkOptions {
            snr_error: 0.0,
            ..o
        };
        assert_eq!(measurement_variance(&off, &with(40.3, 45.7)), 0.625);
    }

    /// Rule 4 and the fact of RR-65: `validate` does not reject an error ratio of 0, so
    /// `varerr` runs with it (C 413-415). Phase with `eratio[0]` of 0: `0/0` is NaN for the
    /// first frequency, and another ratio above 0 divided by 0 is infinity (the variance
    /// is infinity, or NaN with an error term of 0 since `inf*0` is NaN); code with a ratio
    /// of 0 has the factor 0 and keeps the baseline and clock terms.
    #[test]
    fn an_error_ratio_of_zero_does_what_c_does() {
        let o = RtkOptions {
            error_ratio: [0.0, 300.0, 300.0, 300.0],
            ..variance_options()
        };
        assert!(RtkOptions::validate(&o).is_ok());
        assert!(measurement_variance(&o, &terms(System::Gps, 0, false)).is_nan());
        assert_eq!(
            measurement_variance(&o, &terms(System::Gps, 1, false)),
            f64::INFINITY
        );
        let no_error = RtkOptions {
            phase_error: 0.0,
            phase_error_elevation: 0.0,
            ..o.clone()
        };
        assert!(measurement_variance(&no_error, &terms(System::Gps, 1, false)).is_nan());
        let with_baseline = VarianceTerms {
            baseline: 10000.0,
            ..terms(System::Gps, 0, true)
        };
        // fact 0: a=b=0; c=0.5, so 2*(0+0+0.25)
        assert_eq!(measurement_variance(&o, &with_baseline), 0.5);
    }

    // ---- double_difference_covariance ----

    /// Rule 5, C 1101-1116: two groups of 2 and 1 rows. The element `(k+i, k+j)` is
    /// `Ri[k+i]` plus `Rj[k+i]` on the diagonal; the others are 0.0. The matrix, with the
    /// element `(a, b)` at `a + b*3`, is [[11, 1, 0], [2, 22, 0], [0, 0, 33]]. An empty
    /// group changes nothing.
    #[test]
    fn the_covariance_is_the_c_block_matrix() {
        let (ri, rj) = ([1.0, 2.0, 3.0], [10.0, 20.0, 30.0]);
        let expected = vec![11.0, 2.0, 0.0, 1.0, 22.0, 0.0, 0.0, 0.0, 33.0];
        assert_eq!(double_difference_covariance(&[2, 1], &ri, &rj), expected);
        assert_eq!(double_difference_covariance(&[2, 0, 1], &ri, &rj), expected);
        assert_eq!(double_difference_covariance(&[], &[], &[]), vec![]);
    }

    // ---- double_differences ----

    /// Satellites with the rover elevation (degrees); index `k` of the list gives the unit
    /// vector `[0.5k, 0.25, 0.125k]`, the rover phase `10+0.25k` and code `20+0.25k`, the
    /// base phase 10 and code 20, the carrier frequency CLIGHT (so `CLIGHT/freq` is 1.0) and
    /// bias states with the value 0 and the variance 1. The double difference of the
    /// reference `i` and the satellite `j` is then `0.25*(k_i-k_j)` for phase and code.
    struct Case {
        records: Vec<ObsRecord>,
        rover: Vec<ZeroDifference>,
        base: Vec<ZeroDifference>,
        states: States,
        options: RtkOptions,
        tracks: Tracks,
        events: Vec<RtkEvent>,
        base_position: [f64; 3],
        dt: f64,
    }

    fn unit(k: usize) -> [f64; 3] {
        [0.5 * k as f64, 0.25, 0.125 * k as f64]
    }

    impl Case {
        fn new(list: &[(Satellite, f64)]) -> Case {
            let mut states = States::new();
            for (k, value) in [3.0, 4.0, 0.0].into_iter().enumerate() {
                states.init(StateKey::Position(k), value, 1.0);
            }
            let (mut records, mut rover, mut base) = (Vec::new(), Vec::new(), Vec::new());
            for (k, (satellite, degrees)) in list.iter().enumerate() {
                let rover_offset = 0.25 * k as f64;
                records.push(record(*satellite));
                rover.push(ZeroDifference {
                    look: Some(Look {
                        unit: unit(k),
                        azimuth: 0.0,
                        elevation: degrees * D2R,
                    }),
                    phase: [Some(10.0 + rover_offset), None, None, None],
                    code: [Some(20.0 + rover_offset), None, None, None],
                    frequency: [Some(CLIGHT), None, None, None],
                });
                base.push(ZeroDifference {
                    phase: [Some(10.0), None, None, None],
                    code: [Some(20.0), None, None, None],
                    ..ZeroDifference::default()
                });
                states.init(StateKey::Bias(0, *satellite), 0.0, 1.0);
            }
            let options = RtkOptions {
                frequencies: 1,
                phase_error: 0.5,
                phase_error_elevation: 0.0,
                phase_error_baseline: 0.0,
                clock_stability: 0.0,
                ..RtkOptions::default()
            };
            Case {
                records,
                rover,
                base,
                states,
                options,
                tracks: Tracks::new(),
                events: Vec::new(),
                base_position: [0.0; 3],
                dt: 0.0,
            }
        }

        fn track(&mut self, satellite: Satellite) -> &mut super::super::state::SatTrack {
            self.tracks.track_mut(satellite, 1, 20, 0)
        }

        /// A pass of the iteration loop (`true`, `Iteration(0)`) or the pass after the update
        /// (`false`, `PostFit`).
        fn run(&mut self, build_rows: bool) -> DoubleDifferences {
            let pass = if build_rows {
                DoubleDifferencePass::Iteration(0)
            } else {
                DoubleDifferencePass::PostFit
            };
            self.run_pass(pass)
        }

        fn run_pass(&mut self, pass: DoubleDifferencePass) -> DoubleDifferences {
            let pairs: Vec<_> = (0..self.records.len()).map(|k| (k, k)).collect();
            let input = DoubleDifferenceInput {
                records: &self.records,
                rover: &self.rover,
                base: &self.base,
                pairs: &pairs,
                states: &self.states,
                base_position: &self.base_position,
                time: epoch(),
                dt: self.dt,
                options: &self.options,
            };
            double_differences(&input, &mut self.tracks, &mut self.events, pass)
        }
    }

    /// The reference, the satellite and the kind of each trace row.
    fn trace(out: &DoubleDifferences) -> Vec<(Satellite, Satellite, ResidualKind)> {
        let list = out.trace.iter();
        list.map(|row| (row.reference, row.satellite, row.kind))
            .collect()
    }

    use ResidualKind::{Code as P, Phase as L};

    /// Rule 3, C 1258-1266 and 1269-1425: the reference is the satellite with the highest
    /// rover elevation (G02); phase rows come before code rows; a phase row has the
    /// coefficients `-e_i+e_j` (1291) and the two biases with `CLIGHT/freq` of 1 and -1
    /// (1320-1323); a code row has the position only (1313); `Ri` and `Rj` are the variances
    /// of `varerr` (phase `2*0.5^2`, code `2*(300*0.5)^2`); the residuals of the satellites
    /// are saved (1361-1362) after all were cleared (1235-1237); the trace row has the lock
    /// of the satellite, the value and the variance of its bias state (1418-1420); the
    /// valid flags are set for phase only (1399).
    #[test]
    fn the_reference_has_the_highest_elevation_and_the_rows_are_built() {
        let mut case = Case::new(&[(g(1), 30.0), (g(2), 60.0), (g(3), 45.0)]);
        case.track(g(10)).code_residual[0] = Some(7.0);
        case.track(g(3)).lock[0] = 5;
        let out = case.run(true);
        assert_eq!(
            trace(&out),
            [
                (g(2), g(1), L),
                (g(2), g(3), L),
                (g(2), g(1), P),
                (g(2), g(3), P)
            ]
        );
        assert_eq!(out.group_sizes, [2, 2]);
        assert_eq!(out.reference_variances, [0.5, 0.5, 45000.0, 45000.0]);
        assert_eq!(out.satellite_variances, out.reference_variances);
        let pos = StateKey::Position;
        let bias = |s| StateKey::Bias(0, s);
        let first = &out.rows[0]; // G02 (k=1) against G01 (k=0)
        assert_eq!(first.v, 0.25);
        assert_eq!(
            first.h,
            [
                (pos(0), -0.5),
                (pos(1), 0.0),
                (pos(2), -0.125),
                (bias(g(2)), 1.0),
                (bias(g(1)), -1.0)
            ]
        );
        assert_eq!(out.rows[1].v, -0.25); // against G03 (k=2)
        assert_eq!(out.rows[2].h, first.h[..3]);
        assert_eq!(out.rows.len(), 4);
        let row = &out.trace[1];
        assert_eq!((row.residual, row.lock), (-0.25, 5));
        assert_eq!((row.bias, row.bias_variance), (None, Some(1.0)));
        assert_eq!((row.reference_variance, row.satellite_variance), (0.5, 0.5));
        let t = |s| case.tracks.get(s).unwrap().clone();
        assert_eq!(t(g(1)).phase_residual[0], Some(0.25));
        assert_eq!(t(g(3)).code_residual[0], Some(-0.25));
        assert_eq!(t(g(2)).phase_residual[0], None); // the reference
        assert_eq!(t(g(10)).code_residual[0], None);
        assert!(t(g(1)).valid[0] && t(g(2)).valid[0] && t(g(3)).valid[0]);
        assert!(case.events.is_empty());
    }

    /// Rule 3, C 1264: a later satellite with the same elevation replaces the reference
    /// (`>=`); a lower one does not.
    #[test]
    fn a_later_satellite_with_equal_elevation_becomes_the_reference() {
        let mut case = Case::new(&[(g(1), 60.0), (g(2), 60.0), (g(3), 30.0)]);
        let out = case.run(true);
        assert_eq!(trace(&out)[..2], [(g(2), g(1), L), (g(2), g(3), L)]);
    }

    /// Rule 3, C 1263-1264: a satellite with the slip bit is not taken as the reference
    /// once a reference exists (a: G02 is higher but slipped); it is taken when it is the
    /// first valid one (b: G01 is slipped and first, G02 is lower) and a later higher
    /// satellite replaces it (c); only bit 0 of `slip` counts (d: the saved LLI bits 7-6).
    #[test]
    fn a_slipped_satellite_is_not_a_reference_unless_it_is_the_first() {
        let reference = |list: &[(Satellite, f64)], slipped: &[(Satellite, u8)]| {
            let mut case = Case::new(list);
            for (satellite, bits) in slipped {
                case.track(*satellite).slip[0] = *bits;
            }
            trace(&case.run(true))[0].0
        };
        assert_eq!(reference(&[(g(1), 40.0), (g(2), 80.0)], &[(g(2), 1)]), g(1)); // a
        assert_eq!(reference(&[(g(1), 40.0), (g(2), 30.0)], &[(g(1), 1)]), g(1)); // b
        assert_eq!(reference(&[(g(1), 40.0), (g(2), 50.0)], &[(g(1), 1)]), g(2)); // c
        assert_eq!(
            reference(&[(g(1), 40.0), (g(2), 80.0)], &[(g(2), 0x10)]),
            g(2)
        ); // d
    }

    /// Rule 3, C 1260: SBAS is never the reference but is a satellite of the group of GPS.
    /// Without a GPS satellite there is no reference and no row.
    #[test]
    fn sbas_is_never_the_reference() {
        let sbas = |prn| sat(System::Sbas, prn);
        let mut case = Case::new(&[(g(1), 40.0), (sbas(120), 80.0)]);
        let out = case.run(true);
        assert_eq!(trace(&out), [(g(1), sbas(120), L), (g(1), sbas(120), P)]);
        assert_eq!(out.reference_variances, [0.5, 45000.0]);
        assert_eq!(out.satellite_variances, [4.5, 405000.0]); // SBAS factor 3
        let mut case = Case::new(&[(sbas(120), 80.0), (sbas(121), 40.0)]);
        let out = case.run(true);
        assert_eq!((out.rows.len(), out.group_sizes.len()), (0, 0));
    }

    /// Rule 3, C 1251 and 1183-1195: the systems form separate groups in the order GPS,
    /// GLONASS, Galileo, BeiDou, QZSS, NavIC, whatever the order of the input. In each
    /// group the phase comes before the code. The second satellite of each system is the
    /// higher one, so it is the reference; the variance has the factor of the system
    /// (GLONASS and NavIC 1.5).
    #[test]
    fn systems_form_separate_groups_in_the_c_order() {
        let order = [
            System::Qzss,
            System::Gps,
            System::Navic,
            System::Galileo,
            System::Glonass,
            System::BeiDou,
        ];
        let prns = |system: System| match system {
            System::Qzss => (193, 194),
            _ => (1, 2),
        };
        let list: Vec<_> = order
            .iter()
            .flat_map(|s| {
                let (a, b) = prns(*s);
                [(sat(*s, a), 30.0), (sat(*s, b), 50.0)]
            })
            .collect();
        let mut case = Case::new(&list);
        let out = case.run(true);
        let expected: Vec<_> = [
            System::Gps,
            System::Glonass,
            System::Galileo,
            System::BeiDou,
            System::Qzss,
            System::Navic,
        ]
        .iter()
        .flat_map(|s| {
            let (a, b) = prns(*s);
            [(sat(*s, b), sat(*s, a), L), (sat(*s, b), sat(*s, a), P)]
        })
        .collect();
        assert_eq!(trace(&out), expected);
        assert_eq!(out.group_sizes, [1; 12]);
        let phase: Vec<_> = out.reference_variances.iter().step_by(2).collect();
        assert_eq!(phase, [&0.5, &1.125, &0.5, &0.5, &0.5, &1.125]);
    }

    /// Rule 3, C 1320: the bias terms. G02 (reference, k=1) has the bias 3 and the
    /// frequency CLIGHT; G01 has the bias 1 and the frequency CLIGHT/2. `CLIGHT/freq` is 1
    /// and 2: `v = 0.25 - (1*3 - 2*1) = -0.75`, `H` has 1 and -2 for the two biases.
    #[test]
    fn the_bias_terms_change_the_residual_and_the_coefficients() {
        let mut case = Case::new(&[(g(1), 30.0), (g(2), 60.0)]);
        case.rover[0].frequency[0] = Some(CLIGHT / 2.0);
        case.states.init(StateKey::Bias(0, g(2)), 3.0, 1.0);
        case.states.init(StateKey::Bias(0, g(1)), 1.0, 1.0);
        let out = case.run(true);
        assert_eq!(out.rows[0].v, -0.75);
        assert_eq!(
            out.rows[0].h[3..],
            [
                (StateKey::Bias(0, g(2)), 1.0),
                (StateKey::Bias(0, g(1)), -2.0)
            ]
        );
        assert_eq!(
            (out.trace[0].bias, out.trace[0].bias_variance),
            (Some(1.0), Some(1.0))
        );
        assert_eq!(out.rows[1].v, 0.25); // code: no bias
    }

    /// Rule 3, C 1375-1381 and 1399: a phase residual of 7.75 (limit 5) is rejected: no row
    /// and no trace row, the group has size 0, the residual is saved (1362), the valid flag
    /// of the satellite is false, `reject_count` is 1, one event is pushed, and the
    /// reference is not valid (no accepted phase row). A code residual of 19.75 passes
    /// (limit 30), one of 40.25 is rejected and also clears the valid flag that the phase
    /// row set (1376: C `vsat=0` for code too).
    #[test]
    fn a_large_residual_is_rejected() {
        let mut case = Case::new(&[(g(1), 30.0), (g(2), 60.0)]);
        case.rover[0].phase[0] = Some(2.5); // v = 0.25 - (2.5 - 10) = 7.75
        let out = case.run(true);
        assert_eq!(trace(&out), [(g(2), g(1), P)]);
        assert_eq!(out.group_sizes, [0, 1]);
        let t = case.tracks.get(g(1)).unwrap();
        assert_eq!((t.valid[0], t.reject_count[0]), (false, 1));
        assert_eq!(t.phase_residual[0], Some(7.75));
        assert!(case.tracks.get(g(2)).is_none_or(|t| !t.valid[0]));
        assert_eq!(
            case.events,
            [RtkEvent::OutlierRejected {
                reference: g(2),
                satellite: g(1),
                kind: L,
                frequency: 0,
                residual: 7.75
            }]
        );
        let mut case = Case::new(&[(g(1), 30.0), (g(2), 60.0)]);
        case.rover[0].code[0] = Some(0.5); // v = 0.25 - (0.5 - 20) = 19.75
        assert_eq!(case.run(true).rows.len(), 2);
        assert!(case.events.is_empty());
        case.rover[0].code[0] = Some(-20.0); // v = 40.25
        let out = case.run(true);
        assert_eq!(trace(&out), [(g(2), g(1), L)]);
        let t = case.tracks.get(g(1)).unwrap();
        assert_eq!((t.valid[0], t.reject_count[0]), (false, 1));
        assert!(matches!(
            case.events[..],
            [RtkEvent::OutlierRejected { kind: P, residual, .. }] if residual == 40.25
        ));
    }

    /// Rule 3, C 1365-1373: with the variance of a bias state exactly `bias_std^2` (4*4,
    /// computed as `SQR(std[0])`) the limit is 10 times larger: 7.75 passes (limit 50); for
    /// the second satellite and for the reference. With a variance one bit above it is
    /// rejected again, and one bit below too.
    #[test]
    fn a_new_bias_opens_the_outlier_limit() {
        let key = |s| StateKey::Bias(0, s);
        let run = |satellite: Satellite, variance: f64| {
            let mut case = Case::new(&[(g(1), 30.0), (g(2), 60.0)]);
            case.options.bias_std = 4.0;
            case.rover[0].phase[0] = Some(2.5); // v = 7.75
            case.states.init(key(satellite), 0.0, variance);
            (case.run(true).rows.len(), case.events.len())
        };
        assert_eq!(run(g(1), 16.0), (2, 0)); // the second satellite
        assert_eq!(run(g(2), 16.0), (2, 0)); // the reference
        let above = f64::from_bits(16.0f64.to_bits() + 1);
        let below = f64::from_bits(16.0f64.to_bits() - 1);
        assert_eq!(run(g(1), above), (1, 1));
        assert_eq!(run(g(1), below), (1, 1));
    }

    /// Rule 3, C 1393-1394 (and the correction of the record): for a phase row `Ri` gets
    /// 0.01 when the rover record of the reference has the half-cycle bit (0x02) in the slot
    /// and `Rj` gets it when the rover record of the other satellite has it; the code row
    /// gets nothing; bit 0 alone gets nothing.
    #[test]
    fn the_half_cycle_flag_adds_to_the_phase_variance() {
        let mut case = Case::new(&[(g(1), 30.0), (g(2), 60.0)]);
        case.records[1].lli[0] = 0x02; // the reference G02
        let out = case.run(true);
        assert_eq!(out.reference_variances, [0.5 + 0.01, 45000.0]);
        assert_eq!(out.satellite_variances, [0.5, 45000.0]);
        case.records[1].lli[0] = 0x01;
        case.records[0].lli[0] = 0x03; // the other satellite G01
        let out = case.run(true);
        assert_eq!(out.reference_variances, [0.5, 45000.0]);
        assert_eq!(out.satellite_variances, [0.5 + 0.01, 45000.0]);
    }

    /// Rule 3, C 2118: with no rows requested (the pass after the update) the trace, the
    /// variances and the counters are made as before, and the outlier test still rejects.
    #[test]
    fn the_pass_without_rows_still_rejects() {
        let mut case = Case::new(&[(g(1), 30.0), (g(2), 60.0)]);
        case.rover[0].phase[0] = Some(2.5);
        let out = case.run(false);
        assert!(out.rows.is_empty());
        assert_eq!(trace(&out), [(g(2), g(1), P)]);
        assert_eq!(out.reference_variances, [45000.0]);
        assert_eq!(case.events.len(), 1);
        assert_eq!(case.tracks.get(g(1)).unwrap().reject_count[0], 1);
        let mut full = Case::new(&[(g(1), 30.0), (g(2), 60.0)]);
        let out = full.run(false);
        assert!(out.rows.is_empty() && out.trace.len() == 2);
        assert!(full.tracks.get(g(1)).unwrap().valid[0]);
    }

    /// RR-75: every trace row carries the pass of the call (C 2096 and 2118). A pass of the
    /// iteration loop also makes the rows of the measurement update, one for each trace row
    /// here (no row is rejected); the pass after the update makes none.
    #[test]
    fn every_row_carries_its_pass() {
        let mut case = Case::new(&[(g(1), 30.0), (g(2), 60.0), (g(3), 45.0)]);
        let pass = DoubleDifferencePass::Iteration(2);
        let out = case.run_pass(pass);
        assert!(!out.trace.is_empty());
        assert!(out.trace.iter().all(|row| row.pass == pass));
        assert_eq!(out.rows.len(), out.trace.len());
        let out = case.run_pass(DoubleDifferencePass::PostFit);
        assert!(!out.trace.is_empty());
        assert!(
            out.trace
                .iter()
                .all(|row| row.pass == DoubleDifferencePass::PostFit)
        );
        assert!(out.rows.is_empty());
    }

    /// Rule 3, C 1399: `valid` is set for phase rows only. Without a rover phase residual
    /// the code row exists and no flag is set.
    #[test]
    fn valid_is_set_by_phase_rows_only() {
        let mut case = Case::new(&[(g(1), 30.0), (g(2), 60.0)]);
        case.rover[0].phase[0] = None;
        let out = case.run(true);
        assert_eq!(trace(&out), [(g(2), g(1), P)]);
        assert!(!case.tracks.get(g(1)).unwrap().valid[0]);
        assert!(case.tracks.get(g(2)).is_none_or(|t| !t.valid[0]));
    }

    /// C 1261, 1275 and 1277 (`validobs`): a satellite without a base residual, with a
    /// residual of exactly 0.0, or with a carrier frequency of 0 has no row.
    #[test]
    fn a_satellite_without_valid_data_has_no_row() {
        let list = [
            (g(1), 30.0),
            (g(2), 60.0),
            (g(3), 40.0),
            (g(4), 20.0),
            (g(5), 10.0),
        ];
        let mut case = Case::new(&list);
        case.base[0].phase[0] = None; // G01 without a base phase residual
        case.rover[2].phase[0] = Some(0.0); // G03: exactly 0.0
        case.rover[3].frequency[0] = Some(0.0); // G04: frequency not above 0
        let out = case.run(true);
        let phase: Vec<_> = trace(&out).into_iter().filter(|r| r.2 == L).collect();
        assert_eq!(phase, [(g(2), g(5), L)]);
    }

    /// Rule 3, C 1227 and 1384-1391: the baseline length (3, 4, 0 against the base at the
    /// origin: 5 m) with `err[3]` of 10000 gives `c=5`; `dt` of 2 s with a clock stability of
    /// 1e-9 gives `d=CLIGHT*1e-9*2`; the SNR of the track of each satellite (rover 40.3 and
    /// base 45.7 as C `float` for G02, none for G01) gives the SNR term with `err[6]` 0.5 and
    /// `err[5]` 52. The reference G02 (60 degrees) has `Ri` 55.62372230117235 and G01 has
    /// `Rj` 79295.5191251272 (the SNR 0.0 gives a large term). Both numbers are the C formula
    /// of lines 429-438 worked out in double precision outside the code.
    #[test]
    fn baseline_time_difference_and_snr_reach_the_variance() {
        let mut case = Case::new(&[(g(1), 30.0), (g(2), 60.0)]);
        case.options.phase_error_baseline = 10000.0;
        case.options.clock_stability = 1e-9;
        case.options.snr_error = 0.5;
        case.dt = 2.0;
        case.track(g(2)).snr_rover[0] = 40.3;
        case.track(g(2)).snr_base[0] = 45.7;
        let out = case.run(true);
        close(out.reference_variances[0], 55.62372230117235);
        close(out.satellite_variances[0], 79295.5191251272);
    }

    /// C 1384-1391 and 434: `Ri` uses the rover elevation of the reference i (60 degrees) and
    /// `Rj` that of the other satellite j (30 degrees) with `err[2]` of 0.25. Phase:
    /// `2*(0.5^2 + 0.25^2/sin^2)`: 0.6666666666666667 at 60 degrees (`sin^2` is 0.75) and
    /// 1.0000000000000002 at 30 degrees; code (fact 300): 60000.0 and 90000.00000000001.
    /// The numbers are worked out in double precision outside the code.
    #[test]
    fn each_variance_uses_the_elevation_of_its_own_satellite() {
        let mut case = Case::new(&[(g(1), 30.0), (g(2), 60.0)]);
        case.options.phase_error_elevation = 0.25;
        let out = case.run(true);
        close(out.reference_variances[0], 0.6666666666666667);
        close(out.satellite_variances[0], 1.0000000000000002);
        close(out.reference_variances[1], 60000.0);
        close(out.satellite_variances[1], 90000.00000000001);
    }

    /// The second frequency: `frequencies` 2 with `error_ratio` 300 and 150. Slot 1 has the
    /// rover phase `30+0.5k`, the code `40+0.5k`, the base 30 and 40, and the frequency
    /// CLIGHT/2, so `CLIGHT/freq` is 2.0; the bias states of slot 1 have the value 0 and the
    /// variance 1. The double difference of the reference i and j in slot 1 is
    /// `0.5*(k_i-k_j)`. Phase `fact` of slot 1 is 150/300 = 0.5: `Ri = 2*(0.5*0.5)^2 =
    /// 0.125`; code `fact` 150: `Ri = 2*(150*0.5)^2 = 11250`.
    fn two_frequencies(list: &[(Satellite, f64)]) -> Case {
        let mut case = Case::new(list);
        case.options.frequencies = 2;
        case.options.error_ratio = [300.0, 150.0, 300.0, 300.0];
        for (k, (satellite, _)) in list.iter().enumerate() {
            let offset = 0.5 * k as f64;
            case.rover[k].phase[1] = Some(30.0 + offset);
            case.rover[k].code[1] = Some(40.0 + offset);
            case.rover[k].frequency[1] = Some(CLIGHT / 2.0);
            case.base[k].phase[1] = Some(30.0);
            case.base[k].code[1] = Some(40.0);
            case.states.init(StateKey::Bias(1, *satellite), 0.0, 1.0);
        }
        case
    }

    fn track_two(case: &mut Case, satellite: Satellite) -> &mut super::super::state::SatTrack {
        case.tracks.track_mut(satellite, 2, 20, 0)
    }

    /// B1, C 1254-1255 and 1313-1325: with two frequencies the rows of a group are phase
    /// slot 0, phase slot 1, code slot 0, code slot 1 (not L1, P1, L2, P2). The slot-1 phase
    /// row has the keys `Bias(1,i)` and `Bias(1,j)` with `CLIGHT/freq` of slot 1 (2 and -2),
    /// and `v = 0.5 - (2*1 - 2*0.5) = -0.5` with the biases 1 and 0.5 of slot 1 (G03 has 0: `-0.5 - 2 = -2.5`) (the biases of
    /// slot 0 are 0, so slot 0 does not change). `Ri` follows the slot: 0.5, 0.125, 45000,
    /// 11250. The lock and the bias state of the trace row are those of slot 1.
    #[test]
    fn two_frequencies_make_rows_in_the_c_order_with_the_slot_data() {
        let mut case = two_frequencies(&[(g(1), 30.0), (g(2), 60.0), (g(3), 45.0)]);
        case.states.init(StateKey::Bias(1, g(2)), 1.0, 1.0);
        case.states.init(StateKey::Bias(1, g(1)), 0.5, 2.0);
        track_two(&mut case, g(1)).lock = [5, 7, 0, 0];
        let out = case.run(true);
        let slots =
            |kind, frequency| [(g(2), g(1), kind, frequency), (g(2), g(3), kind, frequency)];
        let expected: Vec<_> = [(L, 0), (L, 1), (P, 0), (P, 1)]
            .into_iter()
            .flat_map(|(kind, frequency)| slots(kind, frequency))
            .collect();
        let seen: Vec<_> = out
            .trace
            .iter()
            .map(|r| (r.reference, r.satellite, r.kind, r.frequency))
            .collect();
        assert_eq!(seen, expected);
        assert_eq!(out.group_sizes, [2, 2, 2, 2]);
        let ri = [0.5, 0.5, 0.125, 0.125, 45000.0, 45000.0, 11250.0, 11250.0];
        assert_eq!(out.reference_variances, ri);
        // slot 1 phase row of G01: rows[2]
        let row = &out.rows[2];
        assert_eq!(row.v, -0.5);
        assert_eq!(out.rows[3].v, -2.5);
        assert_eq!(
            row.h[3..],
            [
                (StateKey::Bias(1, g(2)), 2.0),
                (StateKey::Bias(1, g(1)), -2.0)
            ]
        );
        assert_eq!((out.trace[2].lock, out.trace[0].lock), (7, 5));
        assert_eq!(
            (out.trace[2].bias, out.trace[2].bias_variance),
            (Some(0.5), Some(2.0))
        );
        assert_eq!(out.rows[0].v, 0.25); // slot 0 has the biases 0
        assert_eq!(out.rows[6].v, 0.5); // slot 1 code: no bias term
        assert_eq!(out.rows[6].h.len(), 3);
        let t = case.tracks.get(g(1)).unwrap();
        assert_eq!(t.phase_residual[..2], [Some(0.25), Some(-0.5)]);
        assert_eq!(t.code_residual[..2], [Some(0.25), Some(0.5)]);
        assert_eq!(t.valid[..2], [true, true]);
    }

    /// B1, C 1393: the half-cycle bit only in slot 1 of the reference record adds 0.01 to the
    /// slot-1 phase `Ri` only (0.125 + 0.01); slot 0 phase and both code rows stay.
    #[test]
    fn a_half_cycle_flag_in_slot_1_changes_the_slot_1_phase_variance_only() {
        let mut case = two_frequencies(&[(g(1), 30.0), (g(2), 60.0)]);
        case.records[1].lli[1] = 0x02;
        let out = case.run(true);
        assert_eq!(
            out.reference_variances,
            [0.5, 0.125 + 0.01, 45000.0, 11250.0]
        );
        assert_eq!(out.satellite_variances, [0.5, 0.125, 45000.0, 11250.0]);
    }

    /// B1, C 1394: the half-cycle bit only in slot 1 of the rover record of the other satellite
    /// (G01, the second satellite j) adds 0.01 to the slot-1 phase `Rj` only (0.125 + 0.01);
    /// `Ri` and the rows of slot 0 and of both code rows stay.
    #[test]
    fn a_half_cycle_flag_in_slot_1_of_the_second_satellite_changes_rj_only() {
        let mut case = two_frequencies(&[(g(1), 30.0), (g(2), 60.0)]);
        case.records[0].lli[1] = 0x02;
        let out = case.run(true);
        assert_eq!(
            out.satellite_variances,
            [0.5, 0.125 + 0.01, 45000.0, 11250.0]
        );
        assert_eq!(out.reference_variances, [0.5, 0.125, 45000.0, 11250.0]);
    }

    /// B1, C 1263-1264: a slip bit only in slot 1 of G02 (80 degrees, the highest) changes
    /// the reference of slot 1 to G01 (the first valid one, 40 degrees) for phase and code;
    /// slot 0 keeps G02.
    #[test]
    fn a_slip_bit_in_slot_1_changes_the_slot_1_reference_only() {
        let mut case = two_frequencies(&[(g(1), 40.0), (g(2), 80.0)]);
        track_two(&mut case, g(2)).slip[1] = 1;
        let out = case.run(true);
        let seen: Vec<_> = out
            .trace
            .iter()
            .map(|r| (r.kind, r.frequency, r.reference))
            .collect();
        assert_eq!(
            seen,
            [(L, 0, g(2)), (L, 1, g(1)), (P, 0, g(2)), (P, 1, g(1))]
        );
    }

    /// B1, C 1375-1381: a slot-1 phase residual of 8.5 (`0.5 - (22 - 30)`, limit 5) is
    /// rejected; only `valid[1]`, `reject_count[1]` and `phase_residual[1]` of the other
    /// satellite change; slot 0 and the slot-1 code row are as without the outlier.
    #[test]
    fn an_outlier_in_slot_1_writes_slot_1_only() {
        let mut case = two_frequencies(&[(g(1), 30.0), (g(2), 60.0)]);
        case.rover[0].phase[1] = Some(22.0);
        let out = case.run(true);
        assert_eq!(out.group_sizes, [1, 0, 1, 1]);
        let t = case.tracks.get(g(1)).unwrap();
        assert_eq!(t.reject_count[..2], [0, 1]);
        assert_eq!(t.valid[..2], [true, false]);
        assert_eq!(t.phase_residual[..2], [Some(0.25), Some(8.5)]);
        assert_eq!(t.code_residual[..2], [Some(0.25), Some(0.5)]);
        assert_eq!(
            case.events,
            [RtkEvent::OutlierRejected {
                reference: g(2),
                satellite: g(1),
                kind: L,
                frequency: 1,
                residual: 8.5
            }]
        );
    }

    /// N6, C 766-785 and 623-635: a GLONASS satellite with a record of the navigation data
    /// has the channel of the first record (`fcn=nav->geph[i].frq`, line 778). Channel 3 gives
    /// G1 `1.602e9 + 0.5625e6*3 = 1603687500` Hz and G2 `1.246e9 + 0.4375e6*3 = 1247312500`
    /// Hz (`FREQ1_GLO`, `DFRQ1_GLO`, `FREQ2_GLO`, `DFRQ2_GLO`, `src/rtklib.h:110-113`).
    #[test]
    fn a_glonass_channel_from_the_navigation_data_gives_the_fdma_frequency() {
        use crate::ephemeris::GlonassEphemeris;
        let rr = geodetic_to_ecef(&geodetic());
        let high = state(point(&rr, 0.2, 0.8), 0.0, 0);
        let satellite = sat(System::Glonass, 5);
        let mut navigation = nav();
        navigation.insert_glonass(GlonassEphemeris {
            satellite,
            iode: 1,
            channel: 3,
            svh: 0,
            sva: None,
            age: 0,
            flags: None,
            toe: epoch(),
            tof: epoch(),
            position: [0.0; 3],
            velocity: [0.0; 3],
            acceleration: [0.0; 3],
            taun: 0.0,
            gamn: 0.0,
            dtaun: None,
        });
        let mut glonass = record(satellite);
        glonass.code = [Some(Code::L1C), Some(Code::L2P), None, None];
        let mut two = options();
        two.frequencies = 2;
        let out = zero_difference(
            Receiver::Rover,
            core::slice::from_ref(&glonass),
            &[Some(high)],
            &rr,
            &two,
            &navigation,
        )
        .unwrap();
        let r = expected_range(&rr, &high);
        let (f1, f2) = (1_603_687_500.0, 1_247_312_500.0);
        assert_eq!(out[0].frequency, [Some(f1), Some(f2), None, None]);
        assert_eq!(out[0].phase[0], Some(1.0e8 * CLIGHT / f1 - r - 0.0));
        assert_eq!(out[0].phase[1], Some(7.0e7 * CLIGHT / f2 - r - 0.0));
    }

    // ---- the troposphere terms (RR-70) ----

    /// Two GPS satellites, G01 first with the rover elevation 60 degrees, a rover and a base
    /// on the earth and other look angles for each receiver, no phase bias state with a value.
    fn two_receiver_case() -> Case {
        let mut case = Case::new(&[(g(1), 60.0), (g(2), 30.0)]);
        let rover_position = geodetic_to_ecef(&geodetic());
        for (k, value) in rover_position.into_iter().enumerate() {
            case.states.init(StateKey::Position(k), value, 1.0);
        }
        case.base_position = geodetic_to_ecef(&[35.001 * D2R, 135.0 * D2R, 60.0]);
        for (zero_difference, azimuth) in case.rover.iter_mut().zip([1.25, 2.5]) {
            if let Some(look) = zero_difference.look.as_mut() {
                look.azimuth = azimuth;
            }
        }
        for (zero_difference, (azimuth, elevation)) in
            case.base.iter_mut().zip([(0.5, 1.0), (3.0, 0.5)])
        {
            zero_difference.look = Some(Look {
                unit: [0.0; 3],
                azimuth,
                elevation,
            });
        }
        case
    }

    /// The case of two receivers with the troposphere option and its states.
    fn troposphere_case(troposphere: RtkTroposphere) -> Case {
        let mut case = two_receiver_case();
        case.options.troposphere = troposphere;
        if troposphere != RtkTroposphere::Model {
            let values = [
                (Receiver::Rover, [0.125, 0.0625, -0.03125]),
                (Receiver::Base, [0.25, 0.03125, -0.0625]),
            ];
            let held = if troposphere == RtkTroposphere::Estimate {
                1
            } else {
                3
            };
            for (receiver, x) in values {
                for (k, value) in x.into_iter().enumerate().take(held) {
                    case.states
                        .init(StateKey::Troposphere(receiver, k), value, 1.0);
                }
            }
        }
        case
    }

    fn troposphere_entries(row: &Measurement) -> Vec<(StateKey, f64)> {
        row.h
            .iter()
            .copied()
            .filter(|(key, _)| matches!(key, StateKey::Troposphere(..)))
            .collect()
    }

    /// RR-70, rule R4, C 1229, 1241-1248 and 1304-1312: with an estimated troposphere the
    /// phase row and the code row of the second satellite have `v` of the model case minus
    /// `(tropu[i]-tropu[j])-(tropr[i]-tropr[j])` and the coefficients `dtdxu[k+i*3]-dtdxu[k+j*3]`
    /// of the rover and the negative of the base ones, 1 per receiver with `Estimate` and 3
    /// with `EstimateGradient`. The rover delays use the geodetic position of the states and
    /// the rover look angles, the base ones the base position and the base look angles. With
    /// `Model` no row has a troposphere key and the other coefficients do not change.
    #[test]
    fn the_troposphere_terms_change_the_residual_and_the_coefficients() {
        let mut model = troposphere_case(RtkTroposphere::Model);
        let model_out = model.run(true);
        assert_eq!(model_out.rows.len(), 2);
        assert!(
            model_out
                .rows
                .iter()
                .all(|r| troposphere_entries(r).is_empty())
        );
        let rover = ecef_to_geodetic(&geodetic_to_ecef(&geodetic()));
        let base = ecef_to_geodetic(&geodetic_to_ecef(&[35.001 * D2R, 135.0 * D2R, 60.0]));
        // rover look (azimuth, elevation) of G01 and G02, base look of G01 and G02
        let rover_look = [(1.25, 60.0 * D2R), (2.5, 30.0 * D2R)];
        let base_look = [(0.5, 1.0), (3.0, 0.5)];
        let rover_x = [0.125, 0.0625, -0.03125];
        let base_x = [0.25, 0.03125, -0.0625];
        for (troposphere, count) in [
            (RtkTroposphere::Estimate, 1),
            (RtkTroposphere::EstimateGradient, 3),
        ] {
            let gradients = troposphere == RtkTroposphere::EstimateGradient;
            let mut case = troposphere_case(troposphere);
            let out = case.run(true);
            assert_eq!(out.rows.len(), 2, "{troposphere:?}");
            let delay = |geodetic, look: [(f64, f64); 2], x, k| {
                c_prectrop(epoch(), geodetic, look[k], x, gradients)
            };
            let (tu_i, du_i) = delay(&rover, rover_look, rover_x, 0);
            let (tu_j, du_j) = delay(&rover, rover_look, rover_x, 1);
            let (tr_i, dr_i) = delay(&base, base_look, base_x, 0);
            let (tr_j, dr_j) = delay(&base, base_look, base_x, 1);
            // the terms are not 0.0 and the two receivers differ
            assert!((tu_i - tu_j) - (tr_i - tr_j) != 0.0);
            let mut expected_h = Vec::new();
            for k in 0..count {
                expected_h.push((StateKey::Troposphere(Receiver::Rover, k), du_i[k] - du_j[k]));
            }
            for k in 0..count {
                expected_h.push((
                    StateKey::Troposphere(Receiver::Base, k),
                    -(dr_i[k] - dr_j[k]),
                ));
            }
            for (row, model_row) in out.rows.iter().zip(&model_out.rows) {
                assert_eq!(row.v, model_row.v - ((tu_i - tu_j) - (tr_i - tr_j)));
                assert_eq!(troposphere_entries(row), expected_h, "{troposphere:?}");
                // the other coefficients are those of the model case
                let others = |r: &Measurement| -> Vec<(StateKey, f64)> {
                    r.h.iter()
                        .copied()
                        .filter(|(key, _)| !matches!(key, StateKey::Troposphere(..)))
                        .collect()
                };
                assert_eq!(others(row), others(model_row));
            }
        }
    }

    /// RR-70, rule R4, C 1306 and `H` NULL (2118): the pass after the update has no rows and
    /// its residuals carry the troposphere term, equal to the `v` of the first pass.
    #[test]
    fn the_post_fit_pass_has_the_troposphere_term_in_the_residual() {
        let mut case = troposphere_case(RtkTroposphere::EstimateGradient);
        let first = case.run(true);
        let mut case = troposphere_case(RtkTroposphere::EstimateGradient);
        let post = case.run(false);
        assert!(post.rows.is_empty());
        assert_eq!(post.trace.len(), 2);
        let first_v: Vec<f64> = first.rows.iter().map(|r| r.v).collect();
        let post_v: Vec<f64> = post.trace.iter().map(|t| t.residual).collect();
        assert_eq!(post_v, first_v);
        let mut model = troposphere_case(RtkTroposphere::Model);
        let model_v: Vec<f64> = model.run(false).trace.iter().map(|t| t.residual).collect();
        assert_ne!(post_v, model_v);
    }

    // ---- the ionosphere terms (RR-80) ----

    /// The case of two receivers with the rover frequency of both satellites `FREQL2` (so
    /// `(FREQL1/f)^2` is neither 1 nor `FREQL1/f`) and the ionosphere option; with `Estimate`
    /// the states of G01 and G02 are 0.125 and -0.0625.
    fn ionosphere_case(ionosphere: RtkIonosphere) -> Case {
        let mut case = two_receiver_case();
        case.options.ionosphere = ionosphere;
        for zero_difference in case.rover.iter_mut() {
            zero_difference.frequency = [Some(FREQL2), None, None, None];
        }
        if ionosphere == RtkIonosphere::Estimate {
            for (k, value) in [0.125, -0.0625].into_iter().enumerate() {
                case.states
                    .init(StateKey::Ionosphere(g(1 + k as u8)), value, 1.0);
            }
        }
        case
    }

    fn ionosphere_entries(row: &Measurement) -> Vec<(StateKey, f64)> {
        row.h
            .iter()
            .copied()
            .filter(|(key, _)| matches!(key, StateKey::Ionosphere(_)))
            .collect()
    }

    /// The mapping factors of G01 and G02 for the given base elevations, worked out from
    /// `ionospheric_mapping` (checked by the tests of `atmos`): C 1243,
    /// `(ionmapf(posu,azel+iu*2)+ionmapf(posr,azel+ir*2))/2.0`.
    fn c_ionosphere_factors(base_elevation: [f64; 2]) -> [f64; 2] {
        let rover = ecef_to_geodetic(&geodetic_to_ecef(&geodetic()));
        let base = ecef_to_geodetic(&geodetic_to_ecef(&[35.001 * D2R, 135.0 * D2R, 60.0]));
        let rover_elevation = [60.0 * D2R, 30.0 * D2R];
        [0, 1].map(|k| {
            (ionospheric_mapping(&rover, rover_elevation[k])
                + ionospheric_mapping(&base, base_elevation[k]))
                / 2.0
        })
    }

    /// RR-80, rule R5, C 1229, 1241-1244 and 1294-1303: with the estimated ionosphere the
    /// phase row and the code row of the second satellite have `v` of the case without it
    /// minus `didxi*x[II(i)]-didxj*x[II(j)]` with `didx=(code?-1:1)*im*SQR(FREQL1/freq)` and
    /// the coefficients `didxi` and `-didxj`. With `Off` no row has an ionosphere key. A
    /// base look of G02 that is missing gives the base elevation 0.0 (the zeros of 1996).
    #[test]
    fn the_ionosphere_terms_change_the_residual_and_the_coefficients() {
        let mut off = ionosphere_case(RtkIonosphere::Off);
        let off_out = off.run(true);
        assert_eq!(off_out.rows.len(), 2);
        assert!(
            off_out
                .rows
                .iter()
                .all(|r| ionosphere_entries(r).is_empty())
        );
        let others = |r: &Measurement| -> Vec<(StateKey, f64)> {
            r.h.iter()
                .copied()
                .filter(|(key, _)| !matches!(key, StateKey::Ionosphere(_)))
                .collect()
        };
        let squared = (FREQL1 / FREQL2) * (FREQL1 / FREQL2);
        for (base_elevation, look_missing) in [([1.0, 0.5], false), ([1.0, 0.0], true)] {
            let mut case = ionosphere_case(RtkIonosphere::Estimate);
            if look_missing {
                case.base[1].look = None;
            }
            let out = case.run(true);
            assert_eq!(out.rows.len(), 2);
            let im = c_ionosphere_factors(base_elevation);
            assert!(im[0] != im[1] && im[0] > 1.0);
            // rows[0] is the phase row, rows[1] the code row
            for (row, (off_row, sign)) in out.rows.iter().zip(off_out.rows.iter().zip([1.0, -1.0]))
            {
                let didx_i = sign * im[0] * squared;
                let didx_j = sign * im[1] * squared;
                assert_eq!(row.v, off_row.v - (didx_i * 0.125 - didx_j * -0.0625));
                assert_eq!(
                    ionosphere_entries(row),
                    [
                        (StateKey::Ionosphere(g(1)), didx_i),
                        (StateKey::Ionosphere(g(2)), -didx_j)
                    ]
                );
                assert_eq!(others(row), others(off_row));
            }
        }
    }

    /// RR-80, rule R5, C 1298 and `H` NULL (2118): the pass after the update has no rows and
    /// its residuals carry the ionosphere term, equal to the `v` of the first pass.
    #[test]
    fn the_post_fit_pass_has_the_ionosphere_term_in_the_residual() {
        let mut case = ionosphere_case(RtkIonosphere::Estimate);
        let first = case.run(true);
        let mut case = ionosphere_case(RtkIonosphere::Estimate);
        let post = case.run(false);
        assert!(post.rows.is_empty());
        assert_eq!(post.trace.len(), 2);
        let first_v: Vec<f64> = first.rows.iter().map(|r| r.v).collect();
        let post_v: Vec<f64> = post.trace.iter().map(|t| t.residual).collect();
        assert_eq!(post_v, first_v);
        let mut off = ionosphere_case(RtkIonosphere::Off);
        let off_v: Vec<f64> = off.run(false).trace.iter().map(|t| t.residual).collect();
        assert_ne!(post_v, off_v);
    }
}
