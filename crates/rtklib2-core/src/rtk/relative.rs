// Derived from RTKLIB-EX (commit 62d4677), Copyright (c) 2007-2020, T. Takasu. BSD 2-Clause license, see LICENSE.

//! One epoch of the RTK engine. C: `rtkpos` (`src/rtkpos.c:2346-2457`) and `relpos`
//! (`src/rtkpos.c:1977-2234`), float solution only, forward run.
//!
//! The functions here work on the private parts of [`Rtk`]. The order of the steps is the C
//! order. The solution that C keeps in `rtk->sol` between the epochs is a private copy of
//! the fields that the float engine writes ([`SolutionCopy`]): the single point position
//! writes some of them, `relpos` writes the others, and a later epoch reads what an earlier
//! one left (for example the start position of the single point position and the time
//! difference `tt`).
//!
//! Not ported here, with its owner: the static start (`src/rtkpos.c:2386-2394`) and the
//! ambiguity resolution (2139-2191, S5, the fields `nfix` and `fix` stay 0), the base
//! interpolation (2022-2024, task RR-71), the epoch counter (2453, read only by `intpres`,
//! task RR-71), the status output (`outsolstat`, S6), the moving base and the single and PPP
//! modes (`src/rtkpos.c:2397-2410` and `2417-2449`, out of milestone 1).

use super::filter;
use super::residuals::{
    DoubleDifferenceInput, common_satellites, double_difference_covariance, double_differences,
    nonzero, zero_difference,
};
use super::slip::{LLI_SLIP, receiver_index, track_for, used_frequencies};
use super::state::{MAX_FREQUENCIES, ObsRecord, StateKey, States};
use super::update::{POSITION_STATES, TimeUpdate, position, update_states};
use super::{DoubleDifference, DoubleDifferencePass, Receiver, Rtk, RtkEvent, RtkOptions};
use crate::ephemeris::{Navigation, SatState};
use crate::error::Error;
use crate::geometry::sqrt_or_zero;
use crate::obs::{ObsEpoch, SatObs};
use crate::sat::{Satellite, System};
use crate::spp::{Solution, SolutionStatus, TimeOffset, Velocity};
use crate::time::Time;
use alloc::vec::Vec;
use core::array;

/// The threshold of the post-fit residual test (`valpos`, called with 4.0). C:
/// `src/rtkpos.c:2121`.
const POST_FIT_THRESHOLD: f64 = 4.0;
/// The single point position is skipped when the variance of the first position state is
/// not 0.0 and not above this value (a negative variance, or NaN, or between 0.0 and the
/// value). C: `STD_PREC_VAR_THRESH`, `src/rtkpos.c:54`; the test is in 2373.
const STD_PREC_VAR_THRESH: f64 = 0.0;
/// The least number of double differences of an iteration. C: `nv<4`, `src/rtkpos.c:2096`.
const MIN_DOUBLE_DIFFERENCES: usize = 4;
/// The least number of satellites with a valid phase for a `Float` solution; below it the
/// status is `Dgps`. C: `rtk->sol.ns<4`, `src/rtkpos.c:2135`.
const MIN_VALID_SATELLITES: usize = 4;
/// The index of the first velocity state: C `x[3..5]`, `src/rtkpos.c:2203`.
const VELOCITY_STATE: usize = POSITION_STATES;
/// The element `yz` of the position block: `P[1+2*nx]`, `src/rtkpos.c:2198`.
const POSITION_YZ: (usize, usize) = (1, 2);
/// The element `yz` of the velocity block: `P[5+4*nx]`, `src/rtkpos.c:2207`.
const VELOCITY_YZ: (usize, usize) = (2, 1);

/// Which code wrote `rr[3..5]` of the C solution last. C writes it in three places: `estpos`
/// (zeros, `src/pntpos.c:450`), `estvel` (`src/pntpos.c:621`) and `relpos` (the filter
/// velocity, `src/rtkpos.c:2203`).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(super) enum VelocityWriter {
    /// Nothing wrote it yet: C holds 0 from `rtkinit`; there is no velocity.
    #[default]
    Nothing,
    /// `estpos` wrote zeros: there is no velocity.
    Zero,
    /// `estvel` wrote this velocity.
    SinglePoint(Velocity),
    /// `relpos` wrote the filter velocity and its covariance.
    Filter,
}

/// The fields of the C solution `rtk->sol` (`sol_t`, `src/rtklib.h:921-940`) that the float
/// engine writes or reads. `None` for `time` is the C time 0 of `rtkinit`
/// (`src/rtkpos.c:2241-2273`), and `None` for `status` is `SOLQ_NONE`. The covariances are
/// `f64` (known difference K10); C stores `float`. The age is `f32` as in C
/// (`src/rtklib.h:934`).
#[derive(Clone, Debug, Default, PartialEq)]
pub(super) struct SolutionCopy {
    /// C `time`.
    time: Option<Time>,
    /// C `rr[0..5]`: the position and the velocity (ECEF).
    rr: [f64; 6],
    /// C `qr`: the position covariance.
    covariance: [[f64; 3]; 3],
    /// C `qv`: the velocity covariance.
    velocity_covariance: [[f64; 3]; 3],
    /// Which code wrote `rr[3..5]` and `qv` last.
    writer: VelocityWriter,
    /// C `dtr[0]`.
    clock_bias: f64,
    /// C `dtr[1..5]`.
    time_offsets: Vec<TimeOffset>,
    /// C `ns`.
    ns: usize,
    /// C `age`, a `float`.
    age: f32,
    /// C `stat`.
    status: Option<SolutionStatus>,
    /// The satellite that RAIM left out in this epoch. `None` when RAIM did not run, when the
    /// single point position failed, and when it was skipped (a port-only field: C has no such
    /// value).
    raim_excluded: Option<Satellite>,
}

impl SolutionCopy {
    /// The solution that C prints: `Some` exactly when the status is not `SOLQ_NONE` (C
    /// `outsols` writes nothing for it, `src/solution.c:1745`, `src/postpos.c:467-480`).
    fn to_solution(&self) -> Option<Solution> {
        let status = self.status?;
        let time = self.time?;
        let velocity = match self.writer {
            VelocityWriter::Nothing | VelocityWriter::Zero => None,
            VelocityWriter::SinglePoint(velocity) => Some(velocity),
            VelocityWriter::Filter => Some(Velocity {
                ecef: [self.rr[3], self.rr[4], self.rr[5]],
                covariance: self.velocity_covariance,
                clock_drift: None,
            }),
        };
        Some(Solution {
            time,
            position: [self.rr[0], self.rr[1], self.rr[2]],
            covariance: self.covariance,
            clock_bias: self.clock_bias,
            time_offsets: self.time_offsets.clone(),
            status,
            satellites: self.ns,
            age: Some(f64::from(self.age)),
            ratio: None,
            raim_excluded: self.raim_excluded,
            velocity,
        })
    }
}

/// A copy of the epoch for the engine: the records of the systems of `systems` only, sorted
/// by satellite, one record for each satellite. C: `procpos` drops the records of other
/// systems (`src/postpos.c:457-460`) and `sortobs` sorts by time, receiver and satellite and
/// drops a record that equals the one before in these three (`src/rtkcmn.c:3110-3136`).
/// C `qsort` is not stable, so C keeps one of two records of a satellite without a fixed
/// rule; the port keeps the first (the sort is stable).
fn prepare(epoch: &ObsEpoch, systems: &[System]) -> ObsEpoch {
    let mut satellites: Vec<SatObs> = epoch
        .satellites
        .iter()
        .filter(|sat| systems.contains(&sat.satellite.system()))
        .cloned()
        .collect();
    satellites.sort_by_key(|sat| sat.satellite);
    satellites.dedup_by_key(|sat| sat.satellite);
    ObsEpoch {
        time: epoch.time,
        satellites,
        code_selection: epoch.code_selection,
    }
}

/// The records of an epoch in the C slot layout (C `obsd_t`, `src/rtklib.h:588-603`). The
/// code of a slot is the code of its pseudorange (C `decode_obsdata`, `src/rinex.c:916-917`:
/// the code is written only with the pseudorange).
fn records(epoch: &ObsEpoch, receiver: Receiver) -> Vec<ObsRecord> {
    let selection = epoch.code_selection.as_ref();
    epoch
        .satellites
        .iter()
        .map(|sat| ObsRecord {
            satellite: sat.satellite,
            receiver,
            time: epoch.time,
            code: array::from_fn(|f| sat.pseudorange(f, selection).map(|(code, _)| code)),
            phase: array::from_fn(|f| sat.phase(f, selection).map(|(_, value)| value)),
            pseudorange: array::from_fn(|f| sat.pseudorange(f, selection).map(|(_, value)| value)),
            doppler: array::from_fn(|f| sat.doppler(f, selection).map(|(_, value)| value as f32)),
            snr: array::from_fn(|f| sat.snr(f, selection).map(|(_, value)| value as f32)),
            lli: array::from_fn(|f| sat.lli(f, selection)),
        })
        .collect()
}

/// The satellite states of the records of an epoch. C: `satposs`, `src/ephemeris.c:781`; the
/// record of the ephemeris is chosen with `selection_time`, the time of the first rover
/// observation (`src/ephemeris.c:818` and `825`), the transmission time comes from the first
/// pseudorange of the record (797-804).
fn satellite_states(
    epoch: &ObsEpoch,
    selection_time: Time,
    nav: &Navigation,
) -> Vec<Option<SatState>> {
    let selection = epoch.code_selection.as_ref();
    epoch
        .satellites
        .iter()
        .map(|sat| {
            sat.transmission_pseudorange(selection)
                .and_then(|pseudorange| {
                    nav.satellite_state_at(sat.satellite, selection_time, epoch.time, pseudorange)
                })
        })
        .collect()
}

/// One epoch. C: `rtkpos`, `src/rtkpos.c:2346-2457`. See [`Rtk::solve`] for the rules of the
/// result.
pub(super) fn solve(
    rtk: &mut Rtk,
    rover: &ObsEpoch,
    base: &ObsEpoch,
    base_position: &[f64; 3],
    nav: &Navigation,
) -> Result<Solution, Error> {
    rtk.events.clear();
    rtk.double_differences.clear();
    // `procpos` and `sortobs`; an epoch without records is skipped (D15, `src/postpos.c:461`)
    let rover = prepare(rover, &rtk.options.systems);
    if rover.satellites.is_empty() {
        return Err(Error::NoObservations);
    }
    let base = prepare(base, &rtk.options.systems);
    let mut obs = records(&rover, Receiver::Rover);
    let rover_count = obs.len();
    obs.extend(records(&base, Receiver::Base));

    let previous = rtk.solution.time; // 2369
    // 2373: the position is skipped when the variance of the first position state is neither
    // 0.0 nor above the threshold (negative or NaN); the time is the observation time (2382).
    let variance = rtk.states.variance(StateKey::Position(0));
    let mut failure = if variance == 0.0 || variance > STD_PREC_VAR_THRESH {
        single_point(rtk, &rover, &base, &obs[..rover_count], nav)
    } else {
        rtk.solution.time = Some(rover.time);
        rtk.solution.raim_excluded = None;
        None
    };
    if let Some(error) = &failure {
        rtk.events.push(RtkEvent::PointPositionFailed {
            error: error.clone(),
        }); // 2375
        if !rtk.options.dynamics {
            return Err(error.clone()); // 2377-2380
        }
    }
    if let (Some(previous), Some(time)) = (previous, rtk.solution.time) {
        rtk.tt = time - previous; // 2383
    }
    // The static start (2386-2394) is not ported (slice S5). With `RtkMode::Static` the time
    // update of the position keeps the position (`update_position`).
    if !rtk.options.output_single {
        rtk.solution.status = None; // 2402-2404
    }
    if base.satellites.is_empty() {
        rtk.events.push(RtkEvent::NoBaseObservations); // 2413
        failure = Some(Error::NoBaseObservations);
    } else if let Err(error) =
        relative_position(rtk, (&rover, &base), &obs, rover_count, base_position, nav)
    {
        failure = Some(error);
    }
    debug_assert!(
        rtk.states.keys().iter().all(|key| match key {
            StateKey::Bias(_, satellite) => rtk.tracks.get(*satellite).is_some(),
            _ => true,
        }),
        "a held bias state has no track"
    );
    // C prints a line exactly when the status is not `SOLQ_NONE` (`src/postpos.c:467-480`).
    // The status is `None` only after a failed step: `relpos` sets it when it ends well, and
    // the other paths that end without the call of `relpos` have an error.
    match (rtk.solution.to_solution(), failure) {
        (Some(solution), _) => Ok(solution),
        (None, Some(error)) => Err(error),
        (None, None) => {
            debug_assert!(false, "no solution and no failed step");
            Err(Error::NoObservations)
        }
    }
}

/// The single point position of the rover (C `pntpos`, `src/rtkpos.c:2374`,
/// `src/pntpos.c:646-715`), and the writes that C makes into `rtk->sol` and `rtk->ssat`.
/// Gives the error of the position, `None` when it is valid.
fn single_point(
    rtk: &mut Rtk,
    rover: &ObsEpoch,
    base: &ObsEpoch,
    rover_records: &[ObsRecord],
    nav: &Navigation,
) -> Option<Error> {
    let Rtk {
        options,
        spp,
        tracks,
        solution,
        ..
    } = rtk;
    let start = [solution.rr[0], solution.rr[1], solution.rr[2]];
    let result = spp.solve_for_rtk(start, rover, nav);
    solution.status = None; // 657
    solution.time = Some(result.time); // 663 and 441
    if let Some(estimate) = &result.estimate {
        // `estpos` at convergence, also when `valsol` rejects it (440-456)
        solution.rr = [
            estimate.position[0],
            estimate.position[1],
            estimate.position[2],
            0.0,
            0.0,
            0.0,
        ];
        solution.covariance = estimate.covariance;
        solution.clock_bias = estimate.clock_bias;
        solution.time_offsets = estimate.time_offsets.clone();
        solution.ns = estimate.satellites;
        solution.age = 0.0;
        solution.writer = VelocityWriter::Zero;
    }
    let mut failure = None;
    match &result.result {
        Ok(single) => {
            solution.status = Some(SolutionStatus::Single); // 459-460
            solution.raim_excluded = single.raim_excluded;
            if let Some(velocity) = single.velocity {
                // `estvel`, 693-695
                solution.rr[VELOCITY_STATE..].copy_from_slice(&velocity.ecef);
                solution.velocity_covariance = velocity.covariance;
                solution.writer = VelocityWriter::SinglePoint(velocity);
            }
        }
        Err(error) => {
            solution.raim_excluded = None;
            failure = Some(error.clone());
        }
    }
    // the tracks of every satellite of both epochs exist from now on
    for sat in rover.satellites.iter().chain(&base.satellites) {
        track_for(tracks, sat.satellite, options);
    }
    for (_, track) in tracks.iter_mut() {
        track.snr_rover[0] = 0.0; // 671-672
        track.snr_base[0] = 0.0;
        track.spp_valid = false; // 701-703
        track.azel = None;
        track.code_residual[0] = None;
        track.phase_residual[0] = None;
    }
    for record in rover_records {
        let track = track_for(tracks, record.satellite, options);
        track.snr_rover[0] = record.snr[0].unwrap_or(0.0); // 674-675
    }
    for record in &result.records {
        let track = track_for(tracks, record.satellite, options);
        if let Some((azimuth, elevation)) = record.azel {
            track.azel = Some([azimuth, elevation]); // 706-707
        }
        if record.used {
            track.spp_valid = true; // 709
            track.code_residual[0] = nonzero(record.residual); // 710
        }
    }
    failure
}

/// The 3 by 3 block of the covariance of the states `first` to `first + 2`, in the order of
/// C `qr` and `qv`: the three variances, then the elements `xy`, `yz` and `zx`. `P(i, j)` is
/// row `i`, column `j` (C `P[i+j*nx]`) and the matrix is not bit-symmetric, so each block
/// names its elements. Position (`src/rtkpos.c:2195-2199`): `xy` is `P[1]` = `(1,0)`, `yz`
/// is `P[1+2*nx]` = `(1,2)` (line 2198), `zx` is `P[2]` = `(2,0)`. Velocity (2204-2208):
/// `xy` is `P[4+3*nx]` = `(4,3)`, `yz` is `P[5+4*nx]` = `(5,4)` (line 2207), `zx` is
/// `P[5+3*nx]` = `(5,3)`. `yz` is the pair `(row, column)` in the block, `(1, 2)` for the
/// position and `(2, 1)` for the velocity.
fn covariance_block(states: &States, first: usize, yz: (usize, usize)) -> [[f64; 3]; 3] {
    let p = |a: usize, b: usize| {
        states.covariance(StateKey::Position(first + a), StateKey::Position(first + b))
    };
    let (xy, yz, zx) = (p(1, 0), p(yz.0, yz.1), p(2, 0));
    [[p(0, 0), xy, zx], [xy, p(1, 1), yz], [zx, yz, p(2, 2)]]
}

/// The relative positioning of one epoch. C: `relpos`, `src/rtkpos.c:1977-2234`, float
/// branch. Gives the error of the step that ended the epoch; the status of the solution is
/// then not changed by the step (it stays as the single point position left it), except
/// where C writes the float solution after a failed iteration (2192-2231).
fn relative_position(
    rtk: &mut Rtk,
    (rover, base): (&ObsEpoch, &ObsEpoch),
    obs: &[ObsRecord],
    rover_count: usize,
    base_position: &[f64; 3],
    nav: &Navigation,
) -> Result<(), Error> {
    let Rtk {
        options,
        states,
        tracks,
        solution,
        tt,
        events,
        double_differences: trace,
        ..
    } = rtk;
    let options: &RtkOptions = options;
    let nf = used_frequencies(options);
    let (rover_records, base_records) = obs.split_at(rover_count);
    for (_, track) in tracks.iter_mut() {
        track.valid = [false; MAX_FREQUENCIES]; // 2003
        track.snr_rover = [0.0; MAX_FREQUENCIES]; // 2004
        track.snr_base = [0.0; MAX_FREQUENCIES]; // 2005
    }
    // 2009: both epochs select the ephemeris with the time of the first rover observation
    let rover_states = satellite_states(rover, rover.time, nav);
    let base_states = satellite_states(base, rover.time, nav);
    let base_differences = match zero_difference(
        Receiver::Base,
        base_records,
        &base_states,
        base_position,
        options,
        nav,
    ) {
        Ok(differences) => differences,
        Err(error) => {
            events.push(RtkEvent::BasePositionError); // 2016
            return Err(error);
        }
    };
    // Seam RR-71: with `interpolate_base` C interpolates the base residuals here (2022-2024).
    let dt = rover.time - base.time; // 2025
    solution.age = dt as f32; // 2030
    if f64::from(solution.age).abs() > options.max_age {
        let age = f64::from(solution.age);
        events.push(RtkEvent::AgeOfDifferential { age }); // 2032
        return Err(Error::AgeOfDifferential { age });
    }
    let pairs = common_satellites(
        rover_records,
        base_records,
        &base_differences,
        options.elevation_mask,
    );
    if pairs.is_empty() {
        events.push(RtkEvent::NoCommonSatellite); // 2039
        return Err(Error::NoCommonSatellites);
    }
    debug_assert!(
        pairs
            .iter()
            .all(|&(u, r)| rover_records[u].satellite == base_records[r].satellite),
        "a pair has two satellites"
    );
    let rover_index: Vec<usize> = pairs.iter().map(|&(u, _)| u).collect();
    let base_index: Vec<usize> = pairs.iter().map(|&(_, r)| rover_count + r).collect();
    update_states(
        states,
        tracks,
        &TimeUpdate {
            tt: *tt,
            solution: &solution.rr,
            base_position,
            obs,
            rover: &rover_index,
            base: &base_index,
            nav,
            options,
        },
        events,
    ); // 2046
    for &(u, r) in &pairs {
        let track = track_for(tracks, rover_records[u].satellite, options);
        for f in 0..nf {
            track.snr_rover[f] = rover_records[u].snr[f].unwrap_or(0.0); // 2052
            track.snr_base[f] = base_records[r].snr[f].unwrap_or(0.0); // 2053
        }
    }
    // C `rtk->sol.time`: `solve` sets it before this function in both branches (the single
    // point position, `src/pntpos.c:441` and `663`, or the observation time,
    // `src/rtkpos.c:2382`). The rover time is the fallback of an unset time; it cannot be
    // reached.
    let solution_time = solution.time.unwrap_or(rover.time);
    let mut xp = states.clone(); // 2057-2059
    let mut stat = Some(SolutionStatus::Float); // 1985
    let mut failure = None;
    for iteration in 0..options.iterations {
        let rover_differences = match zero_difference(
            Receiver::Rover,
            rover_records,
            &rover_states,
            &position(&xp),
            options,
            nav,
        ) {
            Ok(differences) => differences,
            Err(error) => {
                events.push(RtkEvent::RoverPositionError); // 2080
                failure = Some(error);
                stat = None;
                break;
            }
        };
        let dd = double_differences(
            &DoubleDifferenceInput {
                records: rover_records,
                rover: &rover_differences,
                base: &base_differences,
                pairs: &pairs,
                states: &xp,
                base_position,
                time: solution_time,
                dt,
                options,
            },
            tracks,
            events,
            DoubleDifferencePass::Iteration(iteration),
        );
        trace.extend(dd.trace);
        let count = dd.rows.len();
        if count < MIN_DOUBLE_DIFFERENCES {
            events.push(RtkEvent::TooFewDoubleDifferences { count }); // 2097
            failure = Some(Error::TooFewDoubleDifferences { count });
            stat = None;
            break;
        }
        let r = double_difference_covariance(
            &dd.group_sizes,
            &dd.reference_variances,
            &dd.satellite_variances,
        );
        if let Err(error) = filter::update(&mut xp, &dd.rows, &r) {
            events.push(RtkEvent::FilterError); // 2107
            failure = Some(error);
            stat = None;
            break;
        }
    }
    // 2115: the zero differences again, with the updated position
    let post_fit = stat.and_then(|_| {
        zero_difference(
            Receiver::Rover,
            rover_records,
            &rover_states,
            &position(&xp),
            options,
            nav,
        )
        .ok()
    });
    if let Some(rover_differences) = post_fit {
        let dd = double_differences(
            &DoubleDifferenceInput {
                records: rover_records,
                rover: &rover_differences,
                base: &base_differences,
                pairs: &pairs,
                states: &xp,
                base_position,
                time: solution_time,
                dt,
                options,
            },
            tracks,
            events,
            DoubleDifferencePass::PostFit,
        ); // 2118
        post_fit_test(&dd.trace, events); // 2121
        trace.extend(dd.trace);
        // `valpos` always gives 1, so the line 2137 (`stat=SOLQ_NONE`) can not be reached
        *states = xp; // 2124-2125
        solution.ns = 0; // 2128
        for &(u, _) in &pairs {
            let track = track_for(tracks, rover_records[u].satellite, options);
            for f in 0..nf {
                if !track.valid[f] {
                    continue; // 2130
                }
                track.outage[f] = 0; // 2131
                if f == 0 {
                    solution.ns += 1; // 2132
                }
            }
        }
        if solution.ns < MIN_VALID_SATELLITES {
            stat = Some(SolutionStatus::Dgps); // 2135
        }
    }
    // the float solution, also when `stat` is `None` (2192-2209)
    solution.rr[..POSITION_STATES].copy_from_slice(&position(states)); // 2194
    solution.covariance = covariance_block(states, 0, POSITION_YZ);
    if options.dynamics {
        for (i, out) in solution.rr[VELOCITY_STATE..].iter_mut().enumerate() {
            *out = states.value(StateKey::Position(VELOCITY_STATE + i)); // 2203
        }
        solution.velocity_covariance = covariance_block(states, VELOCITY_STATE, VELOCITY_YZ);
        solution.writer = VelocityWriter::Filter;
    }
    // 2214-2218: save the phases
    for record in obs {
        let track = track_for(tracks, record.satellite, options);
        let receiver = receiver_index(record.receiver);
        for (f, phase) in record.phase.iter().enumerate().take(nf) {
            if let Some(phase) = phase.filter(|phase| *phase != 0.0) {
                track.phase_time[receiver][f] = Some(record.time);
                track.phase[receiver][f] = phase;
            }
        }
    }
    // 2219-2227
    for (_, track) in tracks.iter_mut() {
        for f in 0..nf {
            if track.slip[f] & LLI_SLIP != 0 {
                track.slip_count[f] = track.slip_count[f].wrapping_add(1); // 2222
            }
            if track.valid[f] && track.lock[f] < 0 {
                track.lock[f] += 1; // 2224-2226, `nfix` is 0
            }
        }
    }
    if let Some(stat) = stat {
        solution.status = Some(stat); // 2231
    }
    failure.map_or(Ok(()), Err)
}

/// The post-fit residual test. C: `valpos`, `src/rtkpos.c:1948-1969`: for each double
/// difference with `v*v > thres*thres * R[i+i*nv]`, the message "large residual". `R` on
/// the diagonal is the variance of the first satellite plus the one of the second
/// (`ddcov`, 1112). It always gives 1.
fn post_fit_test(trace: &[DoubleDifference], events: &mut Vec<RtkEvent>) {
    let fact = POST_FIT_THRESHOLD * POST_FIT_THRESHOLD; // 1951
    for row in trace {
        let variance = row.reference_variance + row.satellite_variance;
        if row.residual * row.residual <= fact * variance {
            continue; // 1959
        }
        // `SQRT` of `src/rtkpos.c:61` is `<=0.0`; `sqrt_or_zero` is `<0.0` (`src/rtkcmn.c:3640`).
        // They differ only for -0.0 (sqrt gives -0.0, not 0.0). The variance is a sum of two
        // values of `measurement_variance`: squares times non-negative factors, so it is
        // never -0.0. A negative value and NaN give 0.0 in both rules.
        events.push(RtkEvent::LargeResidual {
            reference: Some(row.reference),
            satellite: Some(row.satellite),
            kind: row.kind,
            frequency: row.frequency,
            residual: row.residual,
            sigma: sqrt_or_zero(variance), // 1965-1966
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::obs::SignalObs;
    use crate::signal::Code;

    fn sat(system: System, prn: u8) -> Satellite {
        Satellite::new(system, prn).unwrap()
    }

    fn record(satellite: Satellite, pseudorange: f64) -> SatObs {
        SatObs {
            satellite,
            signals: alloc::vec![SignalObs {
                code: Code::L1C,
                pseudorange: Some(pseudorange),
                phase: None,
                doppler: None,
                snr: None,
                lli: 0,
            }],
        }
    }

    fn epoch(time: Time, satellites: Vec<SatObs>) -> ObsEpoch {
        ObsEpoch {
            time,
            satellites,
            code_selection: None,
        }
    }

    fn start() -> Time {
        Time::from_gps_week(2000, 100.0).unwrap()
    }

    /// Options for GPS only.
    fn gps_only() -> RtkOptions {
        RtkOptions {
            systems: alloc::vec![System::Gps],
            ..RtkOptions::default()
        }
    }

    /// A base position with a norm above half of the earth radius.
    const BASE: [f64; 3] = [4.0e6, 3.0e6, 3.0e6];

    fn empty_nav() -> Navigation {
        Navigation::new(Vec::new(), None)
    }

    /// `procpos` drops the records of other systems (`src/postpos.c:457-460`), `sortobs`
    /// sorts by satellite and drops the second of two records of a satellite (3118-3128).
    /// The records of the epoch: G07, E05, G03 (twice, with different pseudoranges).
    #[test]
    fn prepare_drops_other_systems_sorts_and_keeps_the_first_of_a_pair() {
        let epoch = epoch(
            start(),
            alloc::vec![
                record(sat(System::Gps, 7), 1.0),
                record(sat(System::Galileo, 5), 2.0),
                record(sat(System::Gps, 3), 3.0),
                record(sat(System::Gps, 3), 4.0),
            ],
        );
        let prepared = prepare(&epoch, &[System::Gps]);
        let kept: Vec<(Satellite, Option<f64>)> = prepared
            .satellites
            .iter()
            .map(|sat| (sat.satellite, sat.signals[0].pseudorange))
            .collect();
        assert_eq!(
            kept,
            alloc::vec![
                (sat(System::Gps, 3), Some(3.0)),
                (sat(System::Gps, 7), Some(1.0))
            ]
        );
        assert_eq!(prepared.time, epoch.time);
    }

    /// 461 (`procpos`): an epoch without a record of the systems is skipped. The rover epoch
    /// has only a Galileo record and the systems are GPS: `Err(NoObservations)`, no event.
    /// A call before it left events: they are cleared (the clear is step 1).
    #[test]
    fn a_rover_epoch_without_records_of_the_systems_gives_no_observations() {
        let mut rtk = Rtk::new(gps_only()).unwrap();
        let gps_epoch = epoch(start(), alloc::vec![record(sat(System::Gps, 3), 2.0e7)]);
        let galileo_epoch = epoch(start(), alloc::vec![record(sat(System::Galileo, 5), 2.0e7)]);
        let nav = empty_nav();
        // a call that leaves events: the single point position fails, the base has no record
        let result = rtk.solve(&gps_epoch, &galileo_epoch, &BASE, &nav);
        assert_eq!(result, Err(Error::NoBaseObservations));
        assert!(!rtk.events().is_empty());
        let result = rtk.solve(&galileo_epoch, &gps_epoch, &BASE, &nav);
        assert_eq!(result, Err(Error::NoObservations));
        assert!(rtk.events().is_empty());
    }

    /// D15: a rover epoch with no record at all gives `Err(NoObservations)` and no event.
    #[test]
    fn a_rover_epoch_without_any_record_gives_no_observations() {
        let mut rtk = Rtk::new(gps_only()).unwrap();
        let empty = epoch(start(), Vec::new());
        let result = rtk.solve(&empty, &empty, &BASE, &empty_nav());
        assert_eq!(result, Err(Error::NoObservations));
        assert!(rtk.events().is_empty());
    }

    /// 2373-2380 and 2412-2416: with dynamics a failed single point position does not end the
    /// call; a base epoch with no record of the systems gives the event and the error of
    /// `nr==0`. The events are in the C order: "point pos error", then "no base station
    /// observation data for rtk".
    #[test]
    fn an_empty_base_epoch_gives_no_base_observations() {
        let mut rtk = Rtk::new(gps_only()).unwrap();
        let rover = epoch(start(), alloc::vec![record(sat(System::Gps, 3), 2.0e7)]);
        let base = epoch(start(), alloc::vec![record(sat(System::Galileo, 5), 2.0e7)]);
        let result = rtk.solve(&rover, &base, &BASE, &empty_nav());
        assert_eq!(result, Err(Error::NoBaseObservations));
        let events = rtk.events();
        assert_eq!(events.len(), 2);
        assert!(matches!(events[0], RtkEvent::PointPositionFailed { .. }));
        assert_eq!(events[1], RtkEvent::NoBaseObservations);
    }

    /// `src/rtkpos.c:2194-2208`: each off-diagonal element of the position and velocity blocks
    /// is read from the row and column of C (`P[i+j*nx]` is row i, column j). The matrix has
    /// `P(i, j) = 100 + 10 * i + j`, so `P(i, j) != P(j, i)`. Expected values from the C index
    /// rule, written by hand: position `xy` = P(1,0) = 110, `yz` = P(1,2) = 112, `zx` = P(2,0)
    /// = 120; velocity `xy` = P(4,3) = 143, `yz` = P(5,4) = 154, `zx` = P(5,3) = 153.
    #[test]
    fn the_covariance_blocks_read_the_elements_of_c() {
        let mut states = States::new();
        for i in 0..9 {
            let diagonal = 100.0 + 11.0 * i as f64;
            states.init(StateKey::Position(i), 1.0, diagonal);
        }
        for i in 0..9 {
            for j in (0..9).filter(|j| *j != i) {
                let value = 100.0 + 10.0 * i as f64 + j as f64;
                assert!(states.set_covariance(StateKey::Position(i), StateKey::Position(j), value));
            }
        }
        assert_eq!(
            covariance_block(&states, 0, POSITION_YZ),
            [
                [100.0, 110.0, 120.0],
                [110.0, 111.0, 112.0],
                [120.0, 112.0, 122.0]
            ]
        );
        assert_eq!(
            covariance_block(&states, VELOCITY_STATE, VELOCITY_YZ),
            [
                [133.0, 143.0, 153.0],
                [143.0, 144.0, 154.0],
                [153.0, 154.0, 155.0]
            ]
        );
    }

    /// The skip of the single point position (2373-2382) leaves no RAIM exclusion of an earlier
    /// epoch in the result: `raim_excluded` is `None`, as after a failed single point position.
    #[test]
    fn a_skipped_single_point_position_clears_the_raim_exclusion() {
        let mut rtk = Rtk::new(gps_only()).unwrap();
        rtk.states.init(StateKey::Position(0), 1.0, -1.0);
        rtk.solution.raim_excluded = Some(sat(System::Gps, 7));
        let rover = epoch(start(), alloc::vec![record(sat(System::Gps, 3), 2.0e7)]);
        let base = epoch(start(), alloc::vec![record(sat(System::Galileo, 5), 2.0e7)]);
        let result = rtk.solve(&rover, &base, &BASE, &empty_nav());
        assert_eq!(result, Err(Error::NoBaseObservations));
        assert_eq!(rtk.solution.raim_excluded, None);
    }

    /// 2373 and 2382: the single point position is skipped when the variance of position
    /// state 0 is negative or NaN; then there is no `PointPositionFailed` event and the solution
    /// time is the rover time. The input is that of the test of the empty base epoch (with
    /// "always" the event would be there).
    #[test]
    fn a_negative_or_nan_position_variance_skips_the_single_point_position() {
        for variance in [-1.0, f64::NAN] {
            let mut rtk = Rtk::new(gps_only()).unwrap();
            rtk.states.init(StateKey::Position(0), 1.0, variance);
            let rover = epoch(start(), alloc::vec![record(sat(System::Gps, 3), 2.0e7)]);
            let base = epoch(start(), alloc::vec![record(sat(System::Galileo, 5), 2.0e7)]);
            let result = rtk.solve(&rover, &base, &BASE, &empty_nav());
            assert_eq!(result, Err(Error::NoBaseObservations));
            assert_eq!(rtk.events(), [RtkEvent::NoBaseObservations]);
            assert_eq!(rtk.solution.time, Some(rover.time));
        }
    }

    /// 2377-2380: without dynamics a failed single point position ends the call with its
    /// error, before the test of the base records.
    #[test]
    fn without_dynamics_a_failed_single_point_position_ends_the_call() {
        let options = RtkOptions {
            dynamics: false,
            ..gps_only()
        };
        let mut rtk = Rtk::new(options).unwrap();
        let rover = epoch(start(), alloc::vec![record(sat(System::Gps, 3), 2.0e7)]);
        let base = epoch(start(), Vec::new());
        let result = rtk.solve(&rover, &base, &BASE, &empty_nav());
        assert_eq!(result, Err(Error::TooFewSatellites { used: 0 }));
        assert_eq!(rtk.events().len(), 1);
        assert!(matches!(
            rtk.events()[0],
            RtkEvent::PointPositionFailed { .. }
        ));
    }

    /// 2030-2031: C stores the age in a `float` and tests the stored value. The base epoch is
    /// 0.005 s before the rover epoch; `max_age` is the `f64` value of the `f32` 0.005. The
    /// `f32` age equals it, so there is no age event (the call goes on and ends with "no
    /// common satellite"); the `f64` time difference is above it (the test asserts that, so
    /// that a test of the `f64` difference would fail here). With `max_age` 0.0049 the age
    /// event is the last event and the error has the `f32` value.
    #[test]
    fn the_age_test_uses_the_float_value_of_c() {
        let base = epoch(start(), alloc::vec![record(sat(System::Gps, 3), 2.0e7)]);
        let rover = epoch(
            start() + 0.005,
            alloc::vec![record(sat(System::Gps, 3), 2.0e7)],
        );
        let age = f64::from((rover.time - base.time) as f32);
        assert!((rover.time - base.time) > f64::from(0.005_f32));
        // the limit equals the `f32` age: no age error
        let options = RtkOptions {
            max_age: f64::from(0.005_f32),
            ..gps_only()
        };
        let mut rtk = Rtk::new(options).unwrap();
        let result = rtk.solve(&rover, &base, &BASE, &empty_nav());
        assert_eq!(result, Err(Error::NoCommonSatellites));
        assert_eq!(rtk.events().last(), Some(&RtkEvent::NoCommonSatellite));
        assert!(
            !rtk.events()
                .iter()
                .any(|event| matches!(event, RtkEvent::AgeOfDifferential { .. }))
        );
        // a smaller limit: the age error with the `f32` value
        let options = RtkOptions {
            max_age: 0.0049,
            ..gps_only()
        };
        let mut rtk = Rtk::new(options).unwrap();
        let result = rtk.solve(&rover, &base, &BASE, &empty_nav());
        assert_eq!(result, Err(Error::AgeOfDifferential { age }));
        assert_eq!(
            rtk.events().last(),
            Some(&RtkEvent::AgeOfDifferential { age })
        );
        assert_eq!(age, f64::from(0.005_f32));
    }
}
