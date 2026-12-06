// Derived from RTKLIB-EX (commit 62d4677), Copyright (c) 2007-2020, T. Takasu. BSD 2-Clause license, see LICENSE.

//! The time update of the states of the RTK engine. C: `udpos`, `udbias` and `udstate`,
//! `src/rtkpos.c:483-569`, `805-928` and `930-959`.
//!
//! [`update_position`] moves the position, velocity and acceleration states to the new
//! epoch (or sets them from the single point solution). [`update_biases`] detects the
//! cycle slips (the module `slip`), adds the process noise to the phase biases, resets
//! them after a slip, an outlier or an outage, corrects the common offset of the biases
//! and starts the biases of new satellites. [`update_states`] calls them in the C order, with
//! the ionosphere update (C `udion`) and the troposphere update (C `udtrop`) of `atmosphere`
//! between them when the ionosphere or the troposphere is estimated.
//!
//! Not ported here, with its owner: the fixed mode (`src/rtkpos.c:491-494`) and the moving
//! base, out of milestone 1; the ionosphere-free combination in `udbias`
//! (`src/rtkpos.c:865-868` and `891-905`), task S4-8c (RR-81); the receiver bias of GLONASS
//! (`udrcvbias`, `src/rtkpos.c:952-954`), the instantaneous ambiguity resolution and
//! `icbias` (`src/rtkpos.c:846-848`, `873-875`), slice S5.
//!
//! # Structural changes with equal results
//!
//! These are no known differences: the results are equal to C. The reasons:
//!
//! * C loops over all satellites (842-858). The port loops over the existing tracks
//!   ([`Tracks`]). A held bias always has a track, because a bias starts only in
//!   `update_biases` for a common satellite and its track is made first. A satellite
//!   without a track has the counters that `Tracks::track_mut` gives when the track is
//!   made, the same as C has for a satellite that never had a bias.
//! * C adds the offset to every state `x[IB]!=0.0` of a frequency (912-916). The port
//!   loops over the held keys of the frequency with a value that is not 0.0: the same
//!   states. A state with the value 0.0 keeps its variance in the store, so the code
//!   tests the value where C tests `x[j]!=0.0`.
//! * The transition (550-559) writes back only the entries that touch a position state.
//!   The other entries are sums of one term `1*P` and terms `0*P` in C, equal to the input
//!   for a finite `P`.

use super::atmosphere::{update_ionosphere, update_troposphere};
use super::slip::{
    LLI_HALFC, LLI_SLIP, detect_code_change, detect_doppler, detect_geometry_free,
    detect_loss_of_lock, single_difference, slot_frequency, track_for, used_frequencies,
};
use super::state::{ObsRecord, StateKey, States, Tracks};
use super::{RtkEvent, RtkIonosphere, RtkMode, RtkOptions, RtkTroposphere};
use crate::consts::{CLIGHT, RE_WGS84};
use crate::coord::{covariance_to_ecef, ecef_to_geodetic, norm, sum_products};
use crate::ephemeris::Navigation;
use crate::sat::Satellite;
use alloc::vec::Vec;

/// A position with a norm up to this value (m) is not set: half of the earth radius. C:
/// `RE_WGS84/2` in `udpos` (`src/rtkpos.c:496`, `norm(rtk->x, 3) <= RE_WGS84 / 2`) and in
/// `zdres` (`src/rtkpos.c:1036`, `norm(rr, 3) <= RE_WGS84/2`).
pub(super) const MIN_POSITION_NORM: f64 = RE_WGS84 / 2.0;
/// Initial variance of the receiver position (m^2). C: `VAR_POS`, `src/rtkpos.c:66`.
const VAR_POS: f64 = 30.0 * 30.0;
/// Initial variance of the receiver velocity ((m/s)^2). C: `VAR_VEL`, `src/rtkpos.c:68`.
const VAR_VEL: f64 = 10.0 * 10.0;
/// Initial variance of the receiver acceleration ((m/s^2)^2). C: `VAR_ACC`,
/// `src/rtkpos.c:69`.
const VAR_ACC: f64 = 10.0 * 10.0;
/// Initial value of the acceleration (m/s^2). C: `1E-6`, `src/rtkpos.c:501` and `520`.
const INITIAL_ACCELERATION: f64 = 1E-6;
/// Number of the position states (C `i<3`), of the velocity states ends at 6 and of the
/// acceleration states at 9 (`src/rtkpos.c:498-501`).
pub(super) const POSITION_STATES: usize = 3;
const VELOCITY_END: usize = 6;
const ACCELERATION_END: usize = 9;
/// The mean variance of the position is the sum of 3 variances divided by 3.0. C:
/// `var/=3.0`, `src/rtkpos.c:514`.
const POSITION_VARIANCE_COUNT: f64 = 3.0;
/// Clears `LLI_SLIP` and `LLI_HALFC` and keeps the saved LLI bits. C: `&=0xFC`,
/// `src/rtkpos.c:815`.
const CLEAR_SLIP_MASK: u8 = !(LLI_SLIP | LLI_HALFC);
/// A phase bias is reset after a slip or after this number of rejected double differences.
/// C: `rejc<2`, `src/rtkpos.c:869`.
const MAX_REJECTS: u32 = 2;

/// The inputs of the time update of one epoch (C `udstate`, `src/rtkpos.c:930`).
pub(super) struct TimeUpdate<'a> {
    /// Time since the last epoch (s), negative in a backward run. C: `rtk->tt`.
    pub(super) tt: f64,
    /// The single point solution of the rover, position then velocity (ECEF). C: `sol.rr`.
    pub(super) solution: &'a [f64; 6],
    /// The base position (ECEF). C: `rtk->rb`.
    pub(super) base_position: &'a [f64; 3],
    /// The observation records of the rover and the base. C: `obs`.
    pub(super) obs: &'a [ObsRecord],
    /// The index in `obs` of the rover record of each common satellite. C: `iu`.
    pub(super) rover: &'a [usize],
    /// The index in `obs` of the base record of each common satellite, in the same order.
    /// C: `ir`.
    pub(super) base: &'a [usize],
    /// The navigation data (the GLONASS channels). C: `nav`.
    pub(super) nav: &'a Navigation,
    /// The options. C: `rtk->opt`.
    pub(super) options: &'a RtkOptions,
}

impl TimeUpdate<'_> {
    /// The satellites of the common satellites: the satellite of the rover record of each, in
    /// order. C: the list `sat` of `udstate` (`src/rtkpos.c:930-950`).
    pub(super) fn satellites(&self) -> Vec<Satellite> {
        self.rover.iter().map(|&u| self.obs[u].satellite).collect()
    }
}

/// The key of the phase bias of a frequency and a satellite. C: `IB(s,f)`,
/// `src/rtkpos.c:92`.
fn bias_key(frequency: usize, satellite: Satellite) -> StateKey {
    StateKey::Bias(frequency, satellite)
}

/// The position states. C: `rtk->x[0..2]`.
pub(super) fn position(states: &States) -> [f64; 3] {
    [0, 1, 2].map(|i| states.value(StateKey::Position(i)))
}

/// The length of the baseline from the position states to the base position (m). C:
/// `baseline`, `src/rtkpos.c:449-454`.
pub(super) fn baseline_length(states: &States, base_position: &[f64; 3]) -> f64 {
    let mut diff = [0.0; 3];
    for (out, (x, rb)) in diff
        .iter_mut()
        .zip(position(states).iter().zip(base_position))
    {
        *out = x - rb; // 451
    }
    norm(&diff) // 453
}

/// Sets the position from the single point solution. C: `initx(...,sol.rr[i],VAR_POS,i)`
/// for `i<3`, `src/rtkpos.c:498`, `509`, `518`.
fn set_position(states: &mut States, solution: &[f64; 6]) {
    for (i, value) in solution.iter().enumerate().take(POSITION_STATES) {
        states.init(StateKey::Position(i), *value, VAR_POS);
    }
}

/// Sets the velocity from the single point solution and the acceleration to 1E-6. C:
/// `src/rtkpos.c:500-501` and `519-520`.
fn set_motion(states: &mut States, solution: &[f64; 6]) {
    for (i, value) in solution.iter().enumerate().skip(POSITION_STATES) {
        states.init(StateKey::Position(i), *value, VAR_VEL);
    }
    for i in VELOCITY_END..ACCELERATION_END {
        states.init(StateKey::Position(i), INITIAL_ACCELERATION, VAR_ACC);
    }
}

/// The columns of the row `key` of the transition matrix `F`, in the order of the columns:
/// `F[i,i]=1`, `F[i,i+3]=tt` for `i<6`, `F[i,i+6]=a` for `i<3` with the acceleration term.
/// C: `eye(nx)` (531), `F[i,i+3]=tt` (533-535), `F[i,i+6]=a` (537-541). Only these entries
/// are listed. The other entries of `F` are exactly 0.0, and the port skips their terms
/// in the sums: for a finite `P` and `x` such a term is `0.0*p`, which is +0.0 or -0.0 and
/// does not change a sum that starts at +0.0, so the bits of the result are equal to C.
fn transition_row(key: StateKey, tt: f64, acceleration_term: Option<f64>) -> Vec<(StateKey, f64)> {
    let mut row = alloc::vec![(key, 1.0)];
    if let StateKey::Position(i) = key {
        if i < VELOCITY_END {
            row.push((StateKey::Position(i + POSITION_STATES), tt)); // 533-535
        }
        if let Some(a) = acceleration_term.filter(|_| i < POSITION_STATES) {
            row.push((StateKey::Position(i + VELOCITY_END), a)); // 537-541
        }
    }
    row
}

/// Time update of the position, velocity and acceleration. C: `udpos` (`src/rtkpos.c:483`)
/// without the fixed mode.
///
/// With the first call (the norm of the position state is at most half of the earth radius,
/// 496) the position is set from `solution` with the variance `VAR_POS`, and with dynamics
/// the velocity and the acceleration too. A static solution returns then (505); a kinematic
/// one without dynamics sets the position again at every call (508-511). With dynamics the
/// states are reset when the mean variance of the position is above `VAR_POS` (516-523;
/// event `PositionReset`), else the transition `x=F*x`, `P=F*P*F'` runs with the added
/// process noise of the acceleration (550-567).
pub(super) fn update_position(
    states: &mut States,
    tt: f64,
    solution: &[f64; 6],
    options: &RtkOptions,
    events: &mut Vec<RtkEvent>,
) {
    // initialize the position for the first epoch, 496-503
    if norm(&position(states)) <= MIN_POSITION_NORM {
        set_position(states, solution);
        if options.dynamics {
            set_motion(states, solution);
        }
    }
    // static mode, 505
    if options.mode == RtkMode::Static {
        return;
    }
    // kinematic mode without dynamics, 508-511
    if !options.dynamics {
        set_position(states, solution);
        return;
    }
    // check the variance of the estimated position, 513-514
    let mut var = 0.0;
    for i in 0..POSITION_STATES {
        var += states.variance(StateKey::Position(i));
    }
    var /= POSITION_VARIANCE_COUNT;
    if var > VAR_POS {
        // reset the position with a large variance, 516-523
        set_position(states, solution);
        set_motion(states, solution);
        events.push(RtkEvent::PositionReset { variance: var });
        return;
    }
    // the valid states, 525-529; the keys are in the C index order
    let keys = states.transition_keys(ACCELERATION_END);
    // the acceleration term only when the filter is converged, 537-541; C order:
    // (tt>=0?1:-1)*SQR(tt)/2.0
    let acceleration_term = (var < options.acceleration_variance_limit).then(|| {
        let sign = if tt >= 0.0 { 1.0 } else { -1.0 };
        sign * (tt * tt) / 2.0
    });
    // the rows of F as terms with the index of the column in `keys`
    let rows: Vec<Vec<(usize, f64)>> = keys
        .iter()
        .map(|key| {
            transition_row(*key, tt, acceleration_term)
                .into_iter()
                .filter_map(|(k, c)| keys.binary_search(&k).ok().map(|col| (col, c)))
                .collect()
        })
        .collect();
    let n = keys.len();
    let x: Vec<f64> = keys.iter().map(|k| states.value(*k)).collect();
    // x=F*x (550): xp[i] = sum_k F[i,k]*x[k]
    let xp: Vec<f64> = rows
        .iter()
        .map(|row| sum_products(row.iter().map(|(k, c)| c * x[*k])))
        .collect();
    // FP=F*P (551): FP[i,j] = sum_k F[i,k]*P[k,j]; for the position rows this is
    // ((1*P[i,j])+tt*P[i+3,j])+a*P[i+6,j] in the C order of the terms
    let p = |a: usize, b: usize| states.covariance(keys[a], keys[b]);
    let fp: Vec<f64> = (0..n * n)
        .map(|ij| {
            let (i, j) = (ij / n, ij % n);
            sum_products(rows[i].iter().map(|(k, c)| c * p(*k, j)))
        })
        .collect();
    // P=FP*F' (552): P[i,j] = sum_k FP[i,k]*F[j,k], the same order of the terms
    let pn: Vec<f64> = (0..n * n)
        .map(|ij| {
            let (i, j) = (ij / n, ij % n);
            sum_products(rows[j].iter().map(|(k, c)| fp[i * n + *k] * c))
        })
        .collect();
    // write back (553-559). A row and column outside the position states is the identity
    // in F and does not change: only entries that touch a position state are written.
    let is_position = |key: &StateKey| matches!(key, StateKey::Position(_));
    for (i, key_i) in keys.iter().enumerate() {
        if is_position(key_i) {
            states.set_value(*key_i, xp[i]);
        }
        for (j, key_j) in keys.iter().enumerate() {
            if is_position(key_i) || is_position(key_j) {
                states.set_covariance(*key_i, *key_j, pn[i * n + j]);
            }
        }
    }
    // process noise added to only the acceleration, P=P+Q, 560-567
    let q_horizontal =
        options.acceleration_noise_horizontal * options.acceleration_noise_horizontal * tt.abs();
    let q_vertical =
        options.acceleration_noise_vertical * options.acceleration_noise_vertical * tt.abs();
    let q = [
        [q_horizontal, 0.0, 0.0],
        [0.0, q_horizontal, 0.0],
        [0.0, 0.0, q_vertical],
    ];
    let pos = ecef_to_geodetic(&position(states));
    let qv = covariance_to_ecef(&pos, &q);
    for (i, row) in qv.iter().enumerate() {
        for (j, noise) in row.iter().enumerate() {
            let a = StateKey::Position(VELOCITY_END + i);
            let b = StateKey::Position(VELOCITY_END + j);
            states.set_covariance(a, b, states.covariance(a, b) + noise);
        }
    }
}

/// Time update of the phase biases and the cycle slip detection. C: `udbias`
/// (`src/rtkpos.c:805`) without the ionosphere-free combination and the ambiguity
/// resolution.
///
/// For every common satellite the slip bits 0-1 are cleared (813-816) and the detectors run
/// (819-838). Then, for each frequency: the outage counter of every satellite grows and a
/// held bias is removed above `max_outage` (event `OutageReset`, 842-858); the process noise
/// is added to the bias of every common satellite and the bias is reset after a slip or two
/// rejected double differences (861-876); an approximate bias from phase minus code is
/// estimated for each common satellite (880-905); the held biases are moved by the mean
/// offset (906-916); a new bias is started where there is none (918-925). At its end the
/// call counter of the tracks grows by 1.
pub(super) fn update_biases(
    states: &mut States,
    tracks: &mut Tracks,
    input: &TimeUpdate,
    events: &mut Vec<RtkEvent>,
) {
    let options = input.options;
    // C uses `opt.nf` at 815 and in the detectors, and `NF(opt)` at 835 and 840. They are
    // equal without the ionosphere-free combination (`NF` is 1 with it). Seam for S4-8c
    // (task RR-81): there the loops of 835 and 840 take 1 and the others stay.
    let nf = used_frequencies(options);
    let tt = input.tt;
    let pairs: Vec<(&ObsRecord, &ObsRecord)> = input
        .rover
        .iter()
        .zip(input.base)
        .map(|(u, r)| (&input.obs[*u], &input.obs[*r]))
        .collect();
    let satellites = input.satellites();
    // clear the cycle slips, 813-816 (`opt.nf`, 815)
    for satellite in &satellites {
        let track = track_for(tracks, *satellite, options);
        for slip in track.slip.iter_mut().take(nf) {
            *slip &= CLEAR_SLIP_MASK;
        }
    }
    // detect a cycle slip by the Doppler and the phase difference, 819-820
    detect_doppler(tracks, input.obs, input.rover, options, events);
    detect_doppler(tracks, input.obs, input.base, options, events);
    for (rover, base) in &pairs {
        let track = track_for(tracks, rover.satellite, options);
        // by the code change, 824-825
        detect_code_change(track, rover, options, events);
        detect_code_change(track, base, options, events);
        // by the loss of lock indicator, 828-829
        detect_loss_of_lock(track, rover, tt, options, events);
        detect_loss_of_lock(track, base, tt, options, events);
        // by the geometry-free phase jump, 832
        detect_geometry_free(track, rover, base, input.nav, options, events);
        // update the half-cycle valid flag, 835-838 (`NF(opt)`)
        for (k, half) in track.half.iter_mut().enumerate().take(nf) {
            *half = (rover.lli[k] | base.lli[k]) & LLI_HALFC == 0;
        }
    }
    // 840: `NF(opt)`
    for k in 0..nf {
        // expire the outage counter, 842-858 (the instantaneous AR of 846-848 is S5)
        for (satellite, track) in tracks.iter_mut() {
            track.outage[k] = track.outage[k].wrapping_add(1);
            let reset = track.outage[k] > options.max_outage; // 844
            let key = bias_key(k, *satellite);
            if reset && states.value(key) != 0.0 {
                states.init(key, 0.0, 0.0);
                events.push(RtkEvent::OutageReset {
                    satellite: *satellite,
                    frequency: k,
                    count: track.outage[k],
                });
                track.outage[k] = 0;
            }
            if reset {
                track.lock[k] = options.min_lock.saturating_neg(); // 855-857
            }
        }
        // update the phase bias noise and check for cycle slips, 860-877
        for satellite in &satellites {
            let key = bias_key(k, *satellite);
            // C order: prn[0]*prn[0]*fabs(tt), 862
            states.add_variance(key, options.bias_noise * options.bias_noise * tt.abs());
            let track = track_for(tracks, *satellite, options);
            // the ionosphere-free combination adds the slip of the second frequency (865-868,
            // S4-8c)
            if track.slip[k] & LLI_SLIP == 0 && track.reject_count[k] < MAX_REJECTS {
                continue; // 869
            }
            // reset the bias after a slip or an outlier: the value is 0.0, the variance stays
            states.set_zero(key); // 871
            track.reject_count[k] = 0;
            track.lock[k] = options.min_lock.saturating_neg();
            // C clears `icbias` here for a satellite that is not GLONASS (873-875, S5)
        }
        // estimate the approximate phase bias by the phase difference minus the code
        // difference, 879-905 (the ionosphere-free combination is S4-8c)
        let mut bias = alloc::vec![0.0_f64; pairs.len()];
        let mut offset = 0.0;
        let mut j = 0_u32;
        for (b, (rover, base)) in bias.iter_mut().zip(&pairs) {
            // phase difference between rover and base in cycles, 883
            let cp = single_difference(rover.phase[k], base.phase[k]);
            // pseudorange difference between rover and base in m, 885
            let pr = single_difference(rover.pseudorange[k], base.pseudorange[k]);
            let Some(freqi) = slot_frequency(rover, k, input.nav) else {
                continue; // 887: the frequency is 0.0
            };
            if cp == 0.0 || pr == 0.0 {
                continue;
            }
            // estimate the bias in cycles: cp-pr*freqi/CLIGHT, 889
            *b = cp - pr * freqi / CLIGHT;
            let x = states.value(bias_key(k, rover.satellite));
            if x != 0.0 {
                offset += *b - x; // 907
                j += 1;
            }
        }
        // correct the offset of the phase biases to keep the phase-code coherency, 911-916;
        // this moves every held bias of the frequency, also of a satellite that is not common
        if j > 0 {
            let held: Vec<StateKey> = states
                .keys()
                .iter()
                .copied()
                .filter(|key| matches!(key, StateKey::Bias(f, _) if *f == k))
                .filter(|key| states.value(*key) != 0.0)
                .collect();
            for key in held {
                states.add_value(key, offset / f64::from(j)); // 914
            }
        }
        // set the initial states of the phase biases, 917-925
        for ((rover, _), b) in pairs.iter().zip(&bias) {
            let key = bias_key(k, rover.satellite);
            if *b == 0.0 || states.value(key) != 0.0 {
                continue; // 919
            }
            states.init(key, *b, options.bias_std * options.bias_std); // 920: SQR(std[0])
            track_for(tracks, rover.satellite, options).lock[k] = options.min_lock.saturating_neg();
        }
    }
    tracks.add_call();
}

/// Time update of the states. C: `udstate` (`src/rtkpos.c:930-959`): the position, then,
/// with an estimated ionosphere, the ionosphere (943-945), then, with an estimated
/// troposphere, the troposphere (947-949), then the phase biases (`mode>PMODE_DGPS` always
/// holds in the RTK engine, 956).
pub(super) fn update_states(
    states: &mut States,
    tracks: &mut Tracks,
    input: &TimeUpdate,
    events: &mut Vec<RtkEvent>,
) {
    // temporal update of the position, velocity and acceleration, 936-939
    update_position(states, input.tt, input.solution, input.options, events);
    // the update of the ionosphere (`udion`, 943-945) with the baseline `bl` of 942, which
    // C computes after `udpos` from the position states and the base position; then the
    // update of the troposphere (`udtrop`, 947-949), which does not read `bl` (603). The
    // update of the receiver bias of GLONASS (`udrcvbias`, 952-954) is S5.
    if input.options.ionosphere == RtkIonosphere::Estimate {
        let baseline = baseline_length(states, input.base_position);
        update_ionosphere(
            states,
            tracks,
            &input.satellites(),
            input.tt,
            baseline,
            input.options,
        );
    }
    if input.options.troposphere != RtkTroposphere::Model {
        update_troposphere(states, input.tt, input.options);
    }
    update_biases(states, tracks, input, events);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rtk::Receiver;
    use crate::rtk::state::SatTrack;
    use crate::sat::System;
    use crate::signal::Code;
    use crate::time::Time;

    // Expected values are worked out from the C formulas of `src/rtkpos.c` at the reference
    // commit (the lines are named at each test) with exact binary numbers, or with a dense
    // matrix product that has the loops of the C `matmul`.

    const GPS_L1: f64 = 1.57542E9; // `Code::L1C` of GPS
    const GPS_L2: f64 = 1.2276E9; // `Code::L2W` of GPS

    fn gps(prn: u8) -> Satellite {
        Satellite::new(System::Gps, prn).unwrap()
    }

    fn pos(i: usize) -> StateKey {
        StateKey::Position(i)
    }

    /// A rover position with a norm above half of the earth radius.
    const START: [f64; 6] = [4.0e6, 3.0e6, 2.0e6, 1.0, 2.0, 3.0];
    /// A base position that is not `START` and not the origin (m).
    const BASE: [f64; 3] = [4.0e6 + 100.0, 3.0e6 - 200.0, 2.0e6 + 50.0];

    /// The value and variance of the state `i` after the first set (497-503): the position
    /// with `VAR_POS`, the velocity with `VAR_VEL`, the acceleration 1E-6 with `VAR_ACC`.
    fn initial_state(solution: &[f64; 6], i: usize) -> (f64, f64) {
        match i {
            0..=2 => (solution[i], 900.0),
            3..=5 => (solution[i], 100.0),
            _ => (1E-6, 100.0),
        }
    }

    /// Sets the 9 states as `udpos` does at its first call, with the given position.
    fn nine_states(position: [f64; 3]) -> States {
        let mut states = States::new();
        let solution = [position[0], position[1], position[2], 1.0, 2.0, 3.0];
        set_position(&mut states, &solution);
        set_motion(&mut states, &solution);
        states
    }

    fn no_noise() -> RtkOptions {
        RtkOptions {
            acceleration_noise_horizontal: 0.0,
            acceleration_noise_vertical: 0.0,
            ..RtkOptions::default()
        }
    }

    /// 496-503: the first call sets the position (3 values, `VAR_POS`), with dynamics the
    /// velocity (`VAR_VEL`) and the acceleration 1E-6 (`VAR_ACC`); with `tt=0` the transition
    /// that follows does not change them (`F` is the identity, `Q` is 0).
    #[test]
    fn the_first_call_sets_nine_states_with_the_c_variances() {
        let mut states = States::new();
        let mut events = Vec::new();
        update_position(
            &mut states,
            0.0,
            &START,
            &RtkOptions::default(),
            &mut events,
        );
        assert_eq!(states.keys().len(), 9);
        for i in 0..9 {
            assert_eq!(
                (states.value(pos(i)), states.variance(pos(i))),
                initial_state(&START, i)
            );
        }
        assert_eq!(states.covariance(pos(0), pos(3)), 0.0);
        assert!(events.is_empty());
    }

    /// 508-511: kinematic without dynamics has 3 states and sets them again at every call.
    #[test]
    fn without_dynamics_the_position_is_set_at_every_call() {
        let options = RtkOptions {
            dynamics: false,
            ..RtkOptions::default()
        };
        let mut states = States::new();
        let mut events = Vec::new();
        update_position(&mut states, 30.0, &START, &options, &mut events);
        assert_eq!(states.keys().len(), 3);
        let second = [4.0e6 + 8.0, 3.0e6 + 4.0, 2.0e6 + 2.0, 0.0, 0.0, 0.0];
        states.set_covariance(pos(0), pos(1), 5.0);
        update_position(&mut states, 30.0, &second, &options, &mut events);
        assert_eq!(states.keys().len(), 3);
        for (i, value) in second.iter().enumerate().take(3) {
            assert_eq!(
                (states.value(pos(i)), states.variance(pos(i))),
                (*value, 900.0)
            );
        }
        // `initx` clears the row and the column
        assert_eq!(states.covariance(pos(0), pos(1)), 0.0);
        assert!(events.is_empty());
    }

    /// 505: static mode sets the states at the first call and returns; later calls change
    /// nothing, also not by the transition (the velocity would move the position).
    #[test]
    fn static_mode_returns_after_the_first_set() {
        let options = RtkOptions {
            mode: RtkMode::Static,
            ..RtkOptions::default()
        };
        let mut states = States::new();
        let mut events = Vec::new();
        update_position(&mut states, 30.0, &START, &options, &mut events);
        assert_eq!(states.keys().len(), 9);
        assert_eq!(states.value(pos(0)), 4.0e6);
        let before = states.clone();
        let other = [5.0e6, 3.0e6, 2.0e6, 0.0, 0.0, 0.0];
        update_position(&mut states, 30.0, &other, &options, &mut events);
        assert_eq!(states, before);
        // static without dynamics: 3 states
        let options = RtkOptions {
            dynamics: false,
            ..options
        };
        let mut states = States::new();
        update_position(&mut states, 30.0, &START, &options, &mut events);
        assert_eq!(states.keys().len(), 3);
        assert!(events.is_empty());
    }

    /// The states with the variance `variance` for the three position states.
    fn states_with_variance(variance: f64) -> States {
        let mut states = nine_states([4.0e6, 3.0e6, 2.0e6]);
        for (i, value) in START.iter().enumerate().take(3) {
            states.init(pos(i), *value, variance);
        }
        states
    }

    /// 513-523: the mean variance 900.0 (`VAR_POS`) does not reset (`var>VAR_POS`); the next
    /// value up does, gives one `PositionReset` with `var`, and sets the 9 states from the
    /// solution without a transition.
    #[test]
    fn a_mean_variance_above_the_limit_resets_the_position() {
        let options = RtkOptions::default();
        let other = [5.0e6, 3.0e6, 2.0e6, 4.0, 5.0, 6.0];
        // 900.0: no reset; the transition runs and moves the position by the velocity
        let mut states = states_with_variance(900.0);
        let mut events = Vec::new();
        update_position(&mut states, 30.0, &other, &options, &mut events);
        assert!(events.is_empty());
        assert_eq!(states.value(pos(0)), 4.0e6 + 30.0 * 1.0);
        // the next value up (the same sum and division as C)
        let above = 900.0_f64.next_up();
        let var = ((0.0 + above) + above + above) / 3.0;
        assert!(var > 900.0);
        let mut states = states_with_variance(above);
        update_position(&mut states, 30.0, &other, &options, &mut events);
        assert_eq!(events, [RtkEvent::PositionReset { variance: var }]);
        for i in 0..9 {
            assert_eq!(
                (states.value(pos(i)), states.variance(pos(i))),
                initial_state(&other, i)
            );
        }
    }

    /// 537-541, 550: with `var<thresar[1]` the acceleration term `a=SQR(tt)/2` is used;
    /// `x'=((1*x)+tt*v)+a*acc`. Position 4e6, velocity 1, acceleration 0.5 and `tt=30` give
    /// 4000000+30+450*0.5 = 4000255; with `var` equal to the limit (0.25) the term is not
    /// used (`<`): 4000030; with `tt=-30` the term is -450 and `F[i,i+3]` is -30:
    /// 4000000 - 30 - 225 = 3999745.
    #[test]
    fn the_acceleration_term_follows_the_limit_and_the_sign_of_tt() {
        let options = no_noise();
        let run = |variance: f64, tt: f64| {
            let mut states = nine_states([4.0e6, 3.0e6, 2.0e6]);
            for (i, value) in START.iter().enumerate().take(3) {
                states.init(pos(i), *value, variance);
            }
            for i in 6..9 {
                states.init(pos(i), 0.5, 100.0);
            }
            let mut events = Vec::new();
            update_position(&mut states, tt, &START, &options, &mut events);
            (
                states.value(pos(0)),
                states.value(pos(3)),
                states.value(pos(6)),
            )
        };
        assert_eq!(run(0.0625, 30.0), (4000255.0, 1.0 + 30.0 * 0.5, 0.5));
        assert_eq!(run(0.25, 30.0), (4000030.0, 1.0 + 30.0 * 0.5, 0.5));
        // 4e6 + (-30)*1 + (-450)*0.5 = 3999745
        assert_eq!(run(0.0625, -30.0), (3999745.0, 1.0 - 30.0 * 0.5, 0.5));
    }

    /// The position, velocity and acceleration of the 10 states of the dense test, and a
    /// phase bias of the satellite 5 with the value 7.0.
    fn dense_states() -> (States, Vec<StateKey>) {
        let mut states = States::new();
        let mut keys: Vec<StateKey> = (0..9).map(pos).collect();
        keys.push(StateKey::Bias(0, gps(5)));
        let values = [4.0e6, 3.0e6, 2.0e6, 1.0, 2.0, 3.0, 0.5, 0.25, 0.125, 7.0];
        for (key, value) in keys.iter().zip(values) {
            states.init(*key, value, 1.0);
        }
        for (i, a) in keys.iter().enumerate() {
            for (j, b) in keys.iter().enumerate() {
                // a symmetric matrix with numbers that are not exact in binary
                let p = ((i + j + 1) as f64 + (i * j) as f64 * 0.1) / 14.6;
                states.set_covariance(*a, *b, p);
            }
        }
        (states, keys)
    }

    /// `A*B` with the loops of the C `matmul("NN")`: the sum starts at 0.0 and runs over all
    /// `k` in order, also over the terms that are 0.
    fn matmul_nn(a: &[Vec<f64>], b: &[Vec<f64>]) -> Vec<Vec<f64>> {
        a.iter()
            .map(|row| {
                (0..b[0].len())
                    .map(|j| sum_products(row.iter().zip(b).map(|(x, b_row)| x * b_row[j])))
                    .collect()
            })
            .collect()
    }

    /// `A*B'` with the loops of the C `matmul("NT")`.
    fn matmul_nt(a: &[Vec<f64>], b: &[Vec<f64>]) -> Vec<Vec<f64>> {
        a.iter()
            .map(|row| {
                b.iter()
                    .map(|b_row| sum_products(row.iter().zip(b_row).map(|(x, y)| x * y)))
                    .collect()
            })
            .collect()
    }

    /// The dense matrix `F` of 10 states: `eye`, `F[i,i+3]=tt` for `i<6`, `F[i,i+6]=a` for
    /// `i<3` when `a` is given (533-541).
    fn dense_f(tt: f64, a: Option<f64>) -> Vec<Vec<f64>> {
        let mut f: Vec<Vec<f64>> = (0..10)
            .map(|i| (0..10).map(|j| f64::from(u8::from(i == j))).collect())
            .collect();
        for (i, row) in f.iter_mut().enumerate().take(6) {
            row[i + 3] = tt;
        }
        if let Some(a) = a {
            for (i, row) in f.iter_mut().enumerate().take(3) {
                row[i + 6] = a;
            }
        }
        f
    }

    /// 550-552: `x=F*x`, `P=F*P*F'` with the order of the C terms, for 9 states and a held
    /// bias (value 7.0, which is not changed but has covariance with the position). The
    /// reference is the dense product (`matmul NN`, then `NT`) of the whole `F`; the result
    /// must be equal bit by bit, with and without the acceleration term (537).
    #[test]
    fn the_transition_equals_f_p_f_transposed_in_the_c_order() {
        for (limit, tt, a) in [
            (0.25, 30.0, Some(450.0)),
            (0.1, 30.0, None),
            (0.25, -30.0, Some(-450.0)),
        ] {
            let (mut states, keys) = dense_states();
            // the diagonal of the three position states: the mean is 0.1333, above 0.1
            // and below 0.25
            for i in 0..3 {
                let variance = 0.2_f64 * (i + 1) as f64 / 3.0;
                states.set_covariance(pos(i), pos(i), variance);
            }
            let var = (0..3).fold(0.0, |s, i| s + states.variance(pos(i))) / 3.0;
            assert!(var < 0.25 && (var < limit) == a.is_some());
            let p: Vec<Vec<f64>> = keys
                .iter()
                .map(|a| keys.iter().map(|b| states.covariance(*a, *b)).collect())
                .collect();
            let x: Vec<Vec<f64>> = keys.iter().map(|k| vec![states.value(*k)]).collect();
            let f = dense_f(tt, a);
            let fp = matmul_nn(&f, &p);
            let expected_p = matmul_nt(&fp, &f);
            let expected_x = matmul_nn(&f, &x);
            let options = RtkOptions {
                acceleration_variance_limit: limit,
                ..no_noise()
            };
            let mut events = Vec::new();
            update_position(&mut states, tt, &START, &options, &mut events);
            for (i, a) in keys.iter().enumerate() {
                assert_eq!(states.value(*a), expected_x[i][0], "x {i}");
                for (j, b) in keys.iter().enumerate() {
                    assert_eq!(states.covariance(*a, *b), expected_p[i][j], "P {i} {j}");
                }
            }
            // the bias keeps its value (its row of `F` is the identity)
            assert_eq!(states.value(keys[9]), 7.0);
            assert!(events.is_empty());
        }
    }

    /// 526-529: a held bias with the value 0.0 (a reset bias that keeps its variance) is
    /// not in the transition: its value, variance and covariance do not change.
    #[test]
    fn a_bias_with_the_value_zero_is_not_transformed() {
        let mut states = nine_states([4.0e6, 3.0e6, 2.0e6]);
        let key = StateKey::Bias(0, gps(5));
        states.init(key, 0.0, 4.0);
        // covariance with the position and the velocity, in both directions; inside the
        // transition P[pos0,key] would be (1*2)+30*3 = 92 (550-552)
        for (other, value) in [(pos(0), 2.0), (pos(3), 3.0)] {
            states.set_covariance(key, other, value);
            states.set_covariance(other, key, value);
        }
        assert!(states.contains(key) && states.variance(key) == 4.0);
        let mut events = Vec::new();
        update_position(&mut states, 30.0, &START, &no_noise(), &mut events);
        assert_eq!(
            (
                states.value(key),
                states.variance(key),
                states.covariance(key, pos(0)),
                states.covariance(pos(0), key),
                states.covariance(key, pos(3)),
                states.covariance(pos(3), key),
            ),
            (0.0, 4.0, 2.0, 2.0, 3.0, 3.0)
        );
        // the position states moved: the transition ran
        assert_eq!(states.value(pos(0)), 4.0e6 + 30.0);
    }

    /// 561-567: the noise `Q=diag(prn3^2*|tt|, prn3^2*|tt|, prn4^2*|tt|)` (east, north, up)
    /// is transformed by `covecef` at the position after the transition (563 reads `x` after
    /// the write-back of 554-559) and added to the acceleration block. The rover moves along
    /// the y axis with 1000 m/s and `tt=-30`: the position after the transition is
    /// (RE+1000, 0+(-30)*1000, 0) = (RE+1000, -30000, 0), by hand. All 9 entries of the block
    /// are compared with `covariance_to_ecef` at that position; at the old position the
    /// result differs. The compare is exact on the `std` and the `libm` path: the test and
    /// the code call the same functions of `crate::math`.
    #[test]
    fn the_acceleration_noise_is_added_in_ecef() {
        let mut states = States::new();
        let height = 6378137.0 + 1000.0;
        let solution = [height, 0.0, 0.0, 0.0, 1000.0, 0.0];
        set_position(&mut states, &solution);
        set_motion(&mut states, &solution);
        let mut events = Vec::new();
        update_position(
            &mut states,
            -30.0,
            &solution,
            &RtkOptions::default(),
            &mut events,
        );
        assert_eq!(states.value(pos(0)), height);
        assert_eq!(states.value(pos(1)), -30000.0);
        assert_eq!(states.value(pos(2)), 0.0);
        let horizontal = (0.1 * 0.1) * 30.0;
        let vertical = (0.01 * 0.01) * 30.0;
        let q = [
            [horizontal, 0.0, 0.0],
            [0.0, horizontal, 0.0],
            [0.0, 0.0, vertical],
        ];
        let moved = covariance_to_ecef(&ecef_to_geodetic(&[height, -30000.0, 0.0]), &q);
        let old = covariance_to_ecef(&ecef_to_geodetic(&[height, 0.0, 0.0]), &q);
        assert_ne!(moved, old);
        for (i, row) in moved.iter().enumerate() {
            for (j, noise) in row.iter().enumerate() {
                // the acceleration block is 100 on the diagonal and 0 elsewhere before
                let before = if i == j { 100.0 } else { 0.0 };
                assert_eq!(
                    states.covariance(pos(6 + i), pos(6 + j)),
                    before + noise,
                    "{i} {j}"
                );
            }
        }
        assert!(events.is_empty());
    }

    /// 496-503, 513-514, 550-552: a first call with dynamics and `tt=30` sets the 9 states
    /// and goes on into the transition (the block of 496 does not return). Position
    /// variance 900, velocity variance 100: `var=900` is not above `VAR_POS` and not below
    /// 0.25, so there is no acceleration term. By hand: `x'=x+30*v` (4000030, 3000060,
    /// 2000090), `v'=v+30*acc` (row 3 of `F` has `tt` in the column 6),
    /// `P[0,0]=900+30*(30*100)=90900`, `P[0,3]=30*100=3000`,
    /// `P[3,3]=100+30*(30*100)=90100`; the acceleration states keep 1E-6 and 100 (the noise
    /// is 0 here).
    #[test]
    fn a_first_call_with_dynamics_goes_on_into_the_transition() {
        let mut states = States::new();
        let mut events = Vec::new();
        update_position(&mut states, 30.0, &START, &no_noise(), &mut events);
        let moved = [
            4000030.0,
            3000060.0,
            2000090.0,
            1.0 + 30.0 * 1E-6,
            2.0 + 30.0 * 1E-6,
            3.0 + 30.0 * 1E-6,
            1E-6,
            1E-6,
            1E-6,
        ];
        for (i, value) in moved.iter().enumerate() {
            assert_eq!(states.value(pos(i)), *value, "x {i}");
        }
        assert_eq!(states.variance(pos(0)), 90900.0);
        assert_eq!(states.covariance(pos(0), pos(3)), 3000.0);
        assert_eq!(states.covariance(pos(3), pos(0)), 3000.0);
        assert_eq!(states.variance(pos(3)), 90100.0);
        assert_eq!(states.variance(pos(6)), 100.0);
        assert!(events.is_empty());
    }

    // ---- update_biases ----

    fn nav() -> Navigation {
        Navigation::new(Vec::new(), None)
    }

    /// The rover and the base record of one satellite with the codes L1C and L2W.
    fn pair(prn: u8) -> (ObsRecord, ObsRecord) {
        let t = Time::from_gps_week(2000, 100.0).unwrap();
        let make = |receiver, shift: f64| ObsRecord {
            satellite: gps(prn),
            receiver,
            time: t,
            code: [Some(Code::L1C), Some(Code::L2W), None, None],
            phase: [
                Some(100000.25 + 1000.0 * f64::from(prn) + shift),
                Some(80000.5 + 1000.0 * f64::from(prn) + shift),
                None,
                None,
            ],
            pseudorange: [
                Some(21000000.0 + 100.0 * f64::from(prn) + 4.0 * shift),
                Some(21000050.0 + 100.0 * f64::from(prn) + 4.0 * shift),
                None,
                None,
            ],
            doppler: [None; 4],
            snr: [None; 4],
            lli: [0; 4],
        };
        (make(Receiver::Rover, 0.0), make(Receiver::Base, 3.0))
    }

    /// The expected bias of a phase and code difference (889).
    fn bias_of(rover: &ObsRecord, base: &ObsRecord, k: usize, freq: f64) -> f64 {
        let cp = rover.phase[k].unwrap() - base.phase[k].unwrap();
        let pr = rover.pseudorange[k].unwrap() - base.pseudorange[k].unwrap();
        cp - pr * freq / CLIGHT
    }

    struct Setup {
        states: States,
        tracks: Tracks,
        events: Vec<RtkEvent>,
        options: RtkOptions,
    }

    impl Setup {
        fn new() -> Setup {
            Setup {
                states: States::new(),
                tracks: Tracks::new(),
                events: Vec::new(),
                options: RtkOptions::default(),
            }
        }

        /// One call of `update_biases` with the pairs of the given records.
        fn call(&mut self, tt: f64, pairs: &[(ObsRecord, ObsRecord)]) {
            let obs: Vec<ObsRecord> = pairs
                .iter()
                .map(|p| p.0.clone())
                .chain(pairs.iter().map(|p| p.1.clone()))
                .collect();
            let rover: Vec<usize> = (0..pairs.len()).collect();
            let base: Vec<usize> = (pairs.len()..2 * pairs.len()).collect();
            let nav = nav();
            let input = TimeUpdate {
                tt,
                solution: &START,
                base_position: &BASE,
                obs: &obs,
                rover: &rover,
                base: &base,
                nav: &nav,
                options: &self.options,
            };
            update_biases(&mut self.states, &mut self.tracks, &input, &mut self.events);
        }

        fn key(&self, k: usize, prn: u8) -> StateKey {
            StateKey::Bias(k, gps(prn))
        }

        fn track(&mut self, prn: u8) -> &mut SatTrack {
            self.tracks.track_mut(gps(prn), 2, 20, 0)
        }
    }

    /// 879-925: the first call starts a bias per satellite and frequency with
    /// `bias=cp-pr*freqi/CLIGHT` (cycles) and the variance `SQR(std[0])`; `lock` becomes
    /// `-minlock`. A missing phase or pseudorange on either side, or a slot without a
    /// code, gives no bias.
    #[test]
    fn a_new_bias_has_the_estimate_and_the_start_variance() {
        let mut s = Setup::new();
        s.options.min_lock = 7;
        let (r1, b1) = pair(1);
        let (mut r2, b2) = pair(2);
        let (r3, mut b3) = pair(3);
        let (mut r4, b4) = pair(4);
        r2.pseudorange[1] = None; // no code on L2 of the rover
        b3.phase[0] = None; // no phase on L1 of the base
        r4.code[1] = None; // no frequency on L2
        s.call(
            30.0,
            &[(r1.clone(), b1.clone()), (r2, b2), (r3, b3), (r4, b4)],
        );
        let expected = |k: usize, freq: f64| bias_of(&r1, &b1, k, freq);
        assert_eq!(s.states.value(s.key(0, 1)), expected(0, GPS_L1));
        assert_eq!(s.states.value(s.key(1, 1)), expected(1, GPS_L2));
        assert_eq!(s.states.variance(s.key(0, 1)), 900.0);
        let held: Vec<StateKey> = s.states.keys().to_vec();
        assert_eq!(
            held,
            [
                s.key(0, 1),
                s.key(0, 2),
                s.key(0, 4),
                s.key(1, 1),
                s.key(1, 3),
            ]
        );
        assert_eq!(s.track(1).lock, [-7, -7, 0, 0]);
        assert_eq!(s.track(2).lock, [-7, 0, 0, 0]);
        // the call counter grew by 1 (the end of `udbias`)
        assert_eq!(s.tracks.calls(), 1);
    }

    /// 813-816, 862: only the bits 0-1 of `slip` are cleared for `k<nf` and the satellites
    /// of the epoch; the noise `prn[0]^2*|tt|` is added also to a key without a value (here
    /// no bias can be estimated); a slot above `nf` and a satellite that is not common stay.
    #[test]
    fn the_slip_bits_are_cleared_and_the_noise_is_added_to_a_key_without_value() {
        let mut s = Setup::new();
        s.track(1).slip = [0xFF; 4];
        s.track(2).slip = [0xFF; 4];
        let (mut r1, mut b1) = pair(1);
        for r in [&mut r1, &mut b1] {
            r.phase = [None; 4]; // nothing to detect, no bias
            r.pseudorange = [None; 4];
        }
        s.call(-30.0, &[(r1, b1)]);
        assert_eq!(s.track(1).slip, [0xFC, 0xFC, 0xFF, 0xFF]);
        assert_eq!(s.track(2).slip, [0xFF; 4]);
        // the two codes of the first record are stored: no slip
        let noise = (1e-4 * 1e-4) * 30.0;
        assert_eq!(s.states.variance(s.key(0, 1)), noise);
        assert_eq!(s.states.variance(s.key(1, 1)), noise);
        assert_eq!(s.states.value(s.key(0, 1)), 0.0);
        assert!(!s.states.contains(s.key(0, 1)));
        // the next call (no phase and no pseudorange again, so no bias starts) adds the noise
        // to the kept variance (862): the sum is exact
        let (mut r1, mut b1) = pair(1);
        for r in [&mut r1, &mut b1] {
            r.phase = [None; 4];
            r.pseudorange = [None; 4];
        }
        s.call(-30.0, &[(r1, b1)]);
        assert_eq!(s.states.variance(s.key(0, 1)), noise + noise);
        assert!(!s.states.contains(s.key(0, 1)));
    }

    /// 842-858: a satellite that is not common for `max_outage+1` calls loses its bias: the
    /// state is removed, one `OutageReset` with the count `max_outage+1` is pushed for each
    /// frequency, the counter is 0 and `lock` is `-minlock`. Before that the bias stays.
    #[test]
    fn an_outage_removes_a_held_bias() {
        let mut s = Setup::new();
        s.options.max_outage = 2;
        s.options.min_lock = 5;
        s.call(30.0, &[pair(1)]);
        assert!(s.states.contains(s.key(0, 1)) && s.states.contains(s.key(1, 1)));
        // the engine sets `outc=0` for a satellite that was used (`relpos`, task RR-68)
        s.track(1).outage = [0; 4];
        // a lock count that only the reset (855-857) can change to `-minlock`
        s.track(1).lock = [11; 4];
        s.call(30.0, &[]);
        s.call(30.0, &[]);
        assert_eq!(s.track(1).outage[..2], [2, 2]);
        assert_eq!(s.track(1).lock[..2], [11, 11]);
        assert!(s.states.contains(s.key(0, 1)) && s.events.is_empty());
        s.call(30.0, &[]);
        assert!(!s.states.contains(s.key(0, 1)) && !s.states.contains(s.key(1, 1)));
        assert_eq!(s.states.value(s.key(0, 1)), 0.0);
        assert_eq!(s.track(1).outage[..2], [0, 0]);
        assert_eq!(s.track(1).lock[..2], [-5, -5]);
        let reset = |frequency| RtkEvent::OutageReset {
            satellite: gps(1),
            frequency,
            count: 3,
        };
        assert_eq!(s.events, [reset(0), reset(1)]);
    }

    /// 842-858: a satellite that has no track is made as C has it: after `N` calls its
    /// counter is `N` before the call (`N+1` after it), and `lock` is `-minlock` when the
    /// counter is above `max_outage`.
    #[test]
    fn a_satellite_first_seen_after_n_calls_has_the_counter_n() {
        let mut s = Setup::new();
        s.options.max_outage = 2;
        s.options.min_lock = 5;
        for _ in 0..4 {
            s.call(30.0, &[]);
        }
        s.call(30.0, &[pair(9)]);
        // 4 calls before, then the increment of this call
        assert_eq!(s.track(9).outage[..2], [5, 5]);
        assert_eq!(s.track(9).lock[..2], [-5, -5]);
        // and a bias is started: it is not removed (the counter is above the limit, but the
        // bias did not exist when the counter was checked, 849)
        assert!(s.states.contains(s.key(0, 9)));
        let mut s = Setup::new();
        for _ in 0..2 {
            s.call(30.0, &[]);
        }
        s.call(30.0, &[pair(9)]);
        assert_eq!(s.track(9).outage[..2], [3, 3]);
        assert_eq!(s.track(9).lock[..2], [0, 0]);
    }

    /// 862-876: after a slip the value is 0.0 and the variance stays (old variance plus the
    /// noise); `rejc` is 0 and `lock` is `-minlock`. A bias is not started again without a
    /// pseudorange. With `rejc=2` the reset is the same, with `rejc=1` there is none.
    #[test]
    fn a_slip_or_two_rejects_reset_the_bias_and_keep_the_variance() {
        let noise = (1e-4 * 1e-4) * 30.0;
        // a slip by the LLI of the rover; no pseudorange, so no new bias
        let mut s = Setup::new();
        s.options.min_lock = 3;
        s.states.init(s.key(0, 1), 5.0, 4.0);
        s.track(1).reject_count[0] = 1;
        let (mut r1, b1) = pair(1);
        r1.lli[0] = 1;
        r1.pseudorange = [None; 4];
        s.call(30.0, &[(r1, b1)]);
        assert_eq!(s.states.value(s.key(0, 1)), 0.0);
        assert_eq!(s.states.variance(s.key(0, 1)), 4.0 + noise);
        assert_eq!(s.track(1).reject_count[0], 0);
        assert_eq!(s.track(1).lock[0], -3);
        // the next call without a slip and without a pseudorange: the noise is added to the
        // kept variance (862); no bias starts (880-890) and the value stays 0.0
        let (mut r1, b1) = pair(1);
        r1.pseudorange = [None; 4];
        s.call(30.0, &[(r1, b1)]);
        assert_eq!(s.states.value(s.key(0, 1)), 0.0);
        assert_eq!(s.states.variance(s.key(0, 1)), (4.0 + noise) + noise);
        // two rejects reset; one reject does not
        for (rejects, reset) in [(2, true), (1, false)] {
            let mut s = Setup::new();
            s.states.init(s.key(0, 1), 5.0, 4.0);
            s.track(1).reject_count[0] = rejects;
            s.track(1).lock[0] = 11;
            let (mut r1, b1) = pair(1);
            r1.pseudorange = [None; 4];
            s.call(30.0, &[(r1, b1)]);
            assert_eq!(s.states.value(s.key(0, 1)) == 0.0, reset);
            assert_eq!(s.track(1).reject_count[0], if reset { 0 } else { rejects });
            assert_eq!(s.track(1).lock[0], if reset { 0 } else { 11 });
            assert_eq!(s.states.variance(s.key(0, 1)), 4.0 + noise);
        }
    }

    /// 918-925: after a slip with a valid pseudorange the bias is started again with the
    /// new estimate and the variance `SQR(std[0])` (the old variance is cleared by `initx`).
    #[test]
    fn a_bias_is_started_again_after_a_slip_with_a_valid_code() {
        let mut s = Setup::new();
        s.states.init(s.key(0, 1), 5.0, 4.0);
        let (mut r1, b1) = pair(1);
        r1.lli[0] = 1;
        s.call(30.0, &[(r1.clone(), b1.clone())]);
        // the offset correction (906-916) does not apply: the held bias was reset first
        assert_eq!(s.states.value(s.key(0, 1)), bias_of(&r1, &b1, 0, GPS_L1));
        assert_eq!(s.states.variance(s.key(0, 1)), 900.0);
        assert_eq!(s.track(1).lock[0], 0);
    }

    /// 906-916: `offset=sum(bias-x)` over the common held biases and `j` their number; every
    /// held bias of the frequency moves by `offset/j`, also one of a satellite that is not
    /// common now. A held key with the value 0.0 is not counted and not moved.
    #[test]
    fn the_offset_correction_moves_every_held_bias_of_the_frequency() {
        let mut s = Setup::new();
        s.options.frequencies = 1;
        let (r1, b1) = pair(1);
        let (r2, b2) = pair(2);
        let (r3, b3) = pair(3);
        s.states.init(s.key(0, 1), 100.0, 4.0);
        s.states.init(s.key(0, 2), 200.0, 5.0);
        s.states.init(s.key(0, 8), 300.0, 6.0); // not common
        s.states.init(s.key(0, 9), 0.0, 7.0); // value 0.0: not held as a bias in use
        s.states.init(s.key(1, 8), 400.0, 8.0); // another frequency
        let e1 = bias_of(&r1, &b1, 0, GPS_L1);
        let e2 = bias_of(&r2, &b2, 0, GPS_L1);
        let e3 = bias_of(&r3, &b3, 0, GPS_L1);
        s.call(30.0, &[(r1, b1), (r2, b2), (r3, b3)]);
        // C order: offset += bias-x for the satellites 1 and 2, j=2
        let mut offset = 0.0;
        offset += e1 - 100.0;
        offset += e2 - 200.0;
        let correction = offset / 2.0;
        assert_eq!(s.states.value(s.key(0, 1)), 100.0 + correction);
        assert_eq!(s.states.value(s.key(0, 2)), 200.0 + correction);
        assert_eq!(s.states.value(s.key(0, 8)), 300.0 + correction);
        assert_eq!(s.states.value(s.key(0, 9)), 0.0);
        assert_eq!(s.states.value(s.key(1, 8)), 400.0);
        // the satellite 3 has no bias yet: it starts with its estimate, not corrected
        assert_eq!(s.states.value(s.key(0, 3)), e3);
        assert_eq!(s.states.variance(s.key(0, 3)), 900.0);
        // the variance of a held bias is not changed except by the noise
        assert_eq!(s.states.variance(s.key(0, 1)), 4.0 + (1e-4 * 1e-4) * 30.0);
    }

    /// 930-959: `update_states` runs `udpos`, then `udbias`; with the model troposphere and
    /// without an ionosphere option no other state is made.
    #[test]
    fn update_states_sets_the_position_and_the_biases_only() {
        let mut s = Setup::new();
        let (r1, b1) = pair(1);
        let obs = [r1.clone(), b1.clone()];
        let nav = nav();
        let input = TimeUpdate {
            tt: 0.0,
            solution: &START,
            base_position: &BASE,
            obs: &obs,
            rover: &[0],
            base: &[1],
            nav: &nav,
            options: &s.options,
        };
        update_states(&mut s.states, &mut s.tracks, &input, &mut s.events);
        let mut expected: Vec<StateKey> = (0..9).map(pos).collect();
        expected.extend([s.key(0, 1), s.key(1, 1)]);
        assert_eq!(s.states.keys(), expected);
        assert_eq!(s.states.value(pos(0)), START[0]);
        assert_eq!(s.states.value(s.key(1, 1)), bias_of(&r1, &b1, 1, GPS_L2));
        assert_eq!(s.tracks.calls(), 1);
        assert!(s.events.is_empty());
    }

    /// RR-70, rule R5, 941-950: with an estimated troposphere `update_states` runs `udpos`,
    /// then `udtrop` (both zenith wet delays start with `INIT_ZWD` 0.15, with `SQR(std[2])`;
    /// the gradients with `EstimateGradient`), then `udbias`; with `Model` no troposphere key
    /// is held.
    #[test]
    fn update_states_starts_the_troposphere_only_with_an_estimate() {
        let (r1, b1) = pair(1);
        let obs = [r1.clone(), b1.clone()];
        let nav = nav();
        let run = |troposphere: RtkTroposphere| {
            let mut s = Setup::new();
            s.options.troposphere = troposphere;
            let input = TimeUpdate {
                tt: 0.0,
                solution: &START,
                base_position: &BASE,
                obs: &obs,
                rover: &[0],
                base: &[1],
                nav: &nav,
                options: &s.options,
            };
            update_states(&mut s.states, &mut s.tracks, &input, &mut s.events);
            s.states
        };
        let held = |states: &States| -> Vec<StateKey> {
            states
                .keys()
                .iter()
                .copied()
                .filter(|key| matches!(key, StateKey::Troposphere(..)))
                .collect()
        };
        let states = run(RtkTroposphere::Model);
        assert!(held(&states).is_empty());
        let states = run(RtkTroposphere::Estimate);
        let zenith = |receiver| StateKey::Troposphere(receiver, 0);
        assert_eq!(
            held(&states),
            [zenith(Receiver::Rover), zenith(Receiver::Base)]
        );
        for receiver in [Receiver::Rover, Receiver::Base] {
            assert_eq!(states.value(zenith(receiver)), 0.15);
            assert_eq!(states.variance(zenith(receiver)), 0.3 * 0.3);
        }
        let states = run(RtkTroposphere::EstimateGradient);
        assert_eq!(held(&states).len(), 6);
        // the position block and the bias are made as without the troposphere
        assert!((0..9).all(|k| states.contains(pos(k))));
        assert!(states.contains(StateKey::Bias(1, r1.satellite)));
    }

    /// RR-80, rule R4, 938-945: with `Estimate` the first call of `update_states` runs `udpos`,
    /// then `udion`: the common satellite gets the value 1E-6 and the variance
    /// `SQR(std[1]*bl/1E4)`, `bl` being the norm of the position after `udpos` minus the base
    /// position (942); then `udbias`. The keys are in the C index order. With `Off` no
    /// ionosphere key is held.
    #[test]
    fn update_states_starts_the_ionosphere_only_with_an_estimate() {
        let (r1, b1) = pair(1);
        let obs = [r1.clone(), b1.clone()];
        let nav = nav();
        let run = |ionosphere: RtkIonosphere| {
            let mut s = Setup::new();
            s.options.ionosphere = ionosphere;
            let input = TimeUpdate {
                tt: 0.0,
                solution: &START,
                base_position: &BASE,
                obs: &obs,
                rover: &[0],
                base: &[1],
                nav: &nav,
                options: &s.options,
            };
            update_states(&mut s.states, &mut s.tracks, &input, &mut s.events);
            s.states
        };
        let states = run(RtkIonosphere::Estimate);
        let ionosphere = StateKey::Ionosphere(r1.satellite);
        let mut expected: Vec<StateKey> = (0..9).map(pos).collect();
        expected.extend([
            ionosphere,
            StateKey::Bias(0, r1.satellite),
            StateKey::Bias(1, r1.satellite),
        ]);
        assert_eq!(states.keys(), expected);
        // 942: `baseline` of the position after `udpos` (the single point solution) and `rb`
        let diff: [f64; 3] = core::array::from_fn(|k| START[k] - BASE[k]);
        let bl = norm(&diff);
        assert_eq!(states.value(ionosphere), 1e-6);
        assert_eq!(
            states.variance(ionosphere),
            (0.03 * bl / 1E4) * (0.03 * bl / 1E4)
        );
        let states = run(RtkIonosphere::Off);
        assert!(
            !states
                .keys()
                .iter()
                .any(|key| matches!(key, StateKey::Ionosphere(_)))
        );
    }
}
