// Derived from RTKLIB-EX (commit 62d4677), Copyright (c) 2007-2020, T. Takasu. BSD 2-Clause license, see LICENSE.

//! The four cycle slip detectors of the RTK engine. C: `detslp_code`, `detslp_ll`,
//! `detslp_gf` and `detslp_dop`, `src/rtkpos.c:655-803`.
//!
//! A detector sets the bit `LLI_SLIP` in `SatTrack::slip` and pushes an [`RtkEvent`]. The
//! saved loss of lock indicator (LLI) of the last epoch is kept in the high bits of
//! `slip`, as C does: the rover in the bits 7-6, the base in the bits 5-4. C `getbitu` and
//! `setbitu` count from the most significant bit (`src/rtkcmn.c:848-877`), so the position
//! 0 of length 2 is the bits 7-6 and the position 2 of length 2 is the bits 5-4. The two
//! low bits are `LLI_SLIP` and `LLI_HALFC`; `udbias` clears them with `&=0xFC` and leaves
//! the saved bits (`src/rtkpos.c:815`).
//!
//! # Known differences from C
//!
//! D14: the port reads only the bits 0 and 1 of the LLI of a record (`LLI&3`). C uses the
//! whole LLI byte of a decoder, which can have `LLI_BOCTRK` (0x04), `LLI_HALFA` (0x40) and
//! `LLI_HALFS` (0x80) (`src/rtklib.h:530-532`), in these places of `detslp_ll`: the skip
//! test `obs[i].LLI[f]==0` (`src/rtkpos.c:684`), the value printed in the messages (696
//! and 711), `slip=obs[i].LLI[f]` (698) and the OR into `slip[f]` (719). So C puts a bit
//! 0x40 or 0x80 of a rover or base record into the saved rover LLI at the bits 7-6, and only
//! by this OR. `setbitu` (715-716) writes only the low 2 bits of its data
//! (`src/rtkcmn.c:869-876`), so these two lines save `LLI&3`; the bits 0x40 and 0x80 enter
//! the saved rover field only by the OR of 719. The line 698 is the branch of a forward run
//! (`tt>=0.0`, 693); in a backward run (700) `slip` is `LLI`, the saved 2-bit value (705),
//! so the bits 0x40 and 0x80 enter the saved rover field only in a forward run. RINEX input
//! is equal: the C reader keeps only the bits 0 and 1 (`src/rinex.c:834`).
//!
//! A threshold of the option that is `Some(0.0)` turns the test off, as the C value 0 does
//! (`thresslip==0`, `src/rtkpos.c:733`; `thresdop<=0`, `src/rtkpos.c:762`).

use super::state::{MAX_FREQUENCIES, ObsRecord, SatTrack, Tracks};
use super::{Receiver, RtkEvent, RtkOptions};
use crate::consts::CLIGHT;
use crate::ephemeris::Navigation;
use crate::sat::Satellite;
use alloc::vec::Vec;

/// Tolerance of a time difference (s). C: `DTTOL`, `src/rtklib.h:260`.
pub(super) const DTTOL: f64 = 0.025;
/// LLI bit: cycle slip. C: `LLI_SLIP`, `src/rtklib.h:528`.
pub(super) const LLI_SLIP: u8 = 0x01;
/// LLI bit: half cycle not resolved. C: `LLI_HALFC`, `src/rtklib.h:529`.
pub(super) const LLI_HALFC: u8 = 0x02;
/// The bits of the LLI that the port reads (known difference D14).
const LLI_READ_MASK: u8 = LLI_SLIP | LLI_HALFC;
/// Shift of the saved LLI of the rover in `slip`: C `getbitu(slip,0,2)`, the bits 7-6
/// (`src/rtkpos.c:689`, `715`).
const SAVED_LLI_SHIFT_ROVER: u32 = 6;
/// Shift of the saved LLI of the base in `slip`: C `getbitu(slip,2,2)`, the bits 5-4
/// (`src/rtkpos.c:690`, `716`).
const SAVED_LLI_SHIFT_BASE: u32 = 4;
/// An outlier of the Doppler test has `|dopdif|` of at least this factor times the
/// threshold; it does not enter the mean. C: `3*thresdop`, `src/rtkpos.c:780`.
const DOPPLER_OUTLIER_FACTOR: f64 = 3.0;

/// The number of frequency slots in use: C `opt.nf`, at most `NFREQ`. The detectors use it
/// as C does. In `udbias` C uses `NF(opt)` at 835 and 840, which is equal without the
/// ionosphere-free combination. The other C places that use `NF(opt)` (`src/rtkpos.c:79`,
/// for example 409, 809, 966, 1029 and 1221) call this function too; S4-8c (task RR-81)
/// adds the `NF` function next to it.
pub(super) fn used_frequencies(options: &RtkOptions) -> usize {
    options.frequencies.min(MAX_FREQUENCIES)
}

/// The track of a satellite, made with the C counters of a new satellite when it is missing
/// ([`Tracks::track_mut`]).
pub(super) fn track_for<'a>(
    tracks: &'a mut Tracks,
    satellite: Satellite,
    options: &RtkOptions,
) -> &'a mut SatTrack {
    tracks.track_mut(
        satellite,
        used_frequencies(options),
        options.max_outage,
        options.min_lock,
    )
}

/// The index of a receiver in the arrays of [`SatTrack`]: C `rcv-1`.
pub(super) fn receiver_index(receiver: Receiver) -> usize {
    match receiver {
        Receiver::Rover => 0,
        Receiver::Base => 1,
    }
}

/// The shift of the saved LLI of a receiver in `slip`.
fn saved_lli_shift(receiver: Receiver) -> u32 {
    match receiver {
        Receiver::Rover => SAVED_LLI_SHIFT_ROVER,
        Receiver::Base => SAVED_LLI_SHIFT_BASE,
    }
}

/// The saved LLI of a receiver (2 bits). C: `getbitu(slip,0,2)` or `getbitu(slip,2,2)`,
/// `src/rtkpos.c:689-690`.
pub(super) fn saved_lli(slip: u8, receiver: Receiver) -> u8 {
    (slip >> saved_lli_shift(receiver)) & LLI_READ_MASK
}

/// Writes the LLI of a receiver into its 2 bits of `slip` and keeps the other bits. C:
/// `setbitu(slip,0,2,LLI)` or `setbitu(slip,2,2,LLI)`, `src/rtkpos.c:715-716`; `setbitu`
/// writes the low 2 bits of its data (`src/rtkcmn.c:869-876`).
pub(super) fn save_lli(slip: &mut u8, receiver: Receiver, lli: u8) {
    let shift = saved_lli_shift(receiver);
    *slip = (*slip & !(LLI_READ_MASK << shift)) | ((lli & LLI_READ_MASK) << shift);
}

/// Difference of two observations of the rover and the base; 0.0 when one is 0.0 or
/// missing. C: `sdobs`, `src/rtkpos.c:382-387` (rover minus base).
pub(super) fn single_difference(rover: Option<f64>, base: Option<f64>) -> f64 {
    let pi = rover.unwrap_or(0.0);
    let pj = base.unwrap_or(0.0);
    if pi == 0.0 || pj == 0.0 { 0.0 } else { pi - pj }
}

/// The carrier frequency (Hz) of the code of a slot of a record; `None` is the C value 0.0.
/// C: `sat2freq`, `src/rtkcmn.c:766-785`.
pub(super) fn slot_frequency(record: &ObsRecord, slot: usize, nav: &Navigation) -> Option<f64> {
    record.code[slot]?.carrier_frequency(
        record.satellite.system(),
        nav.glonass_channel(record.satellite),
    )
}

/// Detects a slip by a change of the code of a signal. C: `detslp_code`,
/// `src/rtkpos.c:655-673`. The first code of a slot is stored and gives no slip.
pub(super) fn detect_code_change(
    track: &mut SatTrack,
    record: &ObsRecord,
    options: &RtkOptions,
    events: &mut Vec<RtkEvent>,
) {
    let rcv = receiver_index(record.receiver);
    let nf = used_frequencies(options);
    for (f, code) in record.code.iter().enumerate().take(nf) {
        let Some(code) = *code else { continue }; // 660-661
        let ccode = track.code[f][rcv];
        if ccode != Some(code) {
            track.code[f][rcv] = Some(code);
            // 665-666: no slip and no message at the first code
            if let Some(from) = ccode {
                track.slip[f] |= LLI_SLIP;
                events.push(RtkEvent::SlipCodeChange {
                    satellite: record.satellite,
                    receiver: record.receiver,
                    frequency: f,
                    from,
                    to: code,
                });
            }
        }
    }
}

/// Detects a slip by the loss of lock indicator. C: `detslp_ll`, `src/rtkpos.c:675-722`.
/// `tt` is the time step of the epoch (C `rtk->tt`, 693): forward with `tt>=0`.
pub(super) fn detect_loss_of_lock(
    track: &mut SatTrack,
    record: &ObsRecord,
    tt: f64,
    options: &RtkOptions,
    events: &mut Vec<RtkEvent>,
) {
    let receiver = record.receiver;
    let rcv = receiver_index(receiver);
    let nf = used_frequencies(options);
    for (f, observed) in record.lli.iter().enumerate().take(nf) {
        let lli = *observed & LLI_READ_MASK; // known difference D14
        let no_phase = record.phase[f].unwrap_or(0.0) == 0.0;
        let same_time = track.phase_time[rcv][f].is_some_and(|pt| (record.time - pt).abs() < DTTOL);
        if (no_phase && lli == 0) || same_time {
            continue; // 684-687
        }
        // restore the previous LLI, 689-690
        let previous = saved_lli(track.slip[f], receiver);
        // detect a slip by the flag in the LLI, 693-706
        let mut slip;
        if tt >= 0.0 {
            if lli & LLI_SLIP != 0 {
                events.push(RtkEvent::SlipLossOfLock {
                    satellite: record.satellite,
                    receiver,
                    frequency: f,
                    lli,
                    backward: false,
                });
            }
            slip = lli;
        } else {
            if previous & LLI_SLIP != 0 {
                events.push(RtkEvent::SlipLossOfLock {
                    satellite: record.satellite,
                    receiver,
                    frequency: f,
                    lli: previous,
                    backward: true,
                });
            }
            slip = previous;
        }
        // detect a slip by the change of the half cycle flag, 707-713
        if (previous & LLI_HALFC != 0) != (lli & LLI_HALFC != 0) {
            events.push(RtkEvent::SlipHalfCycle {
                satellite: record.satellite,
                receiver,
                frequency: f,
                previous,
                current: lli,
            });
            slip |= LLI_SLIP;
        }
        // save the current LLI, 715-716
        save_lli(&mut track.slip[f], receiver, lli);
        // save the slip and the half cycle valid flag, 719-720
        track.slip[f] |= slip;
        track.half[f] = lli & LLI_HALFC == 0;
    }
}

/// The single difference of the geometry-free combination of the phase of the slot 0 and
/// the slot `k`, in m; 0.0 when a part is missing. C: `gfobs`, `src/rtkpos.c:389-399`.
fn geometry_free(rover: &ObsRecord, base: &ObsRecord, k: usize, nav: &Navigation) -> f64 {
    let l1 = single_difference(rover.phase[0], base.phase[0]);
    let l2 = single_difference(rover.phase[k], base.phase[k]);
    match (slot_frequency(rover, 0, nav), slot_frequency(rover, k, nav)) {
        (Some(freq1), Some(freq2)) if l1 != 0.0 && l2 != 0.0 => {
            // the C order: (L1*CLIGHT)/freq1 - (L2*CLIGHT)/freq2 (398)
            l1 * CLIGHT / freq1 - l2 * CLIGHT / freq2
        }
        _ => 0.0,
    }
}

/// Detects a slip by a jump of the geometry-free phase. C: `detslp_gf`,
/// `src/rtkpos.c:724-751`. The test is off without `slip_threshold_gf` or with 0.
pub(super) fn detect_geometry_free(
    track: &mut SatTrack,
    rover: &ObsRecord,
    base: &ObsRecord,
    nav: &Navigation,
    options: &RtkOptions,
    events: &mut Vec<RtkEvent>,
) {
    let Some(threshold) = options.slip_threshold_gf.filter(|t| *t != 0.0) else {
        return; // 733
    };
    let nf = used_frequencies(options);
    // 734-735: a slip is already set
    if track.slip.iter().take(nf).any(|s| s & LLI_SLIP != 0) {
        return;
    }
    for k in 1..nf {
        // 739: the single difference of the geometry-free phase
        let gf1 = geometry_free(rover, base, k, nav);
        if gf1 == 0.0 {
            continue;
        }
        // 741-742: the stored value is replaced
        let gf0 = core::mem::replace(&mut track.gf[k - 1], gf1);
        if gf0 != 0.0 && (gf1 - gf0).abs() > threshold {
            track.slip[0] |= LLI_SLIP;
            track.slip[k] |= LLI_SLIP;
            events.push(RtkEvent::SlipGeometryFree {
                satellite: rover.satellite,
                frequency: k,
                jump: gf0 - gf1,
            });
        }
    }
}

/// Detects a slip by the difference of the Doppler and the phase rate. C: `detslp_dop`,
/// `src/rtkpos.c:753-803`, for the records `obs[index[i]]` of one receiver. The test is off
/// without `slip_threshold_doppler` or with a value of 0 or less (762).
pub(super) fn detect_doppler(
    tracks: &mut Tracks,
    obs: &[ObsRecord],
    index: &[usize],
    options: &RtkOptions,
    events: &mut Vec<RtkEvent>,
) {
    let Some(threshold) = options.slip_threshold_doppler.filter(|t| *t > 0.0) else {
        return;
    };
    let nf = used_frequencies(options);
    // dopdif and tt of C, declared at 759 and set to 0 at 770; a value 0.0 is "no value"
    let mut dopdif = alloc::vec![[0.0_f64; MAX_FREQUENCIES]; index.len()];
    let mut interval = alloc::vec![[0.0_f64; MAX_FREQUENCIES]; index.len()];
    let mut mean_dop = 0.0;
    let mut ndop = 0_u32;
    // the Doppler differences of all satellites and frequencies, 766-784
    for ((&ii, dif), tts) in index.iter().zip(&mut dopdif).zip(&mut interval) {
        let record = &obs[ii];
        let rcv = receiver_index(record.receiver);
        let Some(track) = tracks.get(record.satellite) else {
            continue; // no saved phase: C `ph` is 0.0
        };
        let observed = record.doppler.iter().zip(&record.phase).enumerate();
        for (f, (doppler, phase)) in observed.take(nf) {
            let doppler = doppler.map_or(0.0, f64::from); // C `float`
            let phase = phase.unwrap_or(0.0);
            let saved_phase = track.phase[rcv][f];
            if phase == 0.0 || doppler == 0.0 || saved_phase == 0.0 {
                continue; // 771
            }
            // a saved phase has its time: C `pt`
            let Some(saved_time) = track.phase_time[rcv][f] else {
                continue;
            };
            tts[f] = record.time - saved_time;
            if tts[f].abs() < DTTOL {
                continue; // 772
            }
            // 775-777: the C order, (L-ph)/tt - (-D)
            let dph = (phase - saved_phase) / tts[f];
            let dpt = -doppler;
            dif[f] = dph - dpt;
            // 780-783: an outlier does not enter the mean
            if dif[f].abs() < DOPPLER_OUTLIER_FACTOR * threshold {
                mean_dop += dif[f];
                ndop += 1;
            }
        }
    }
    // 787-788: no mean
    if ndop == 0 {
        return;
    }
    mean_dop /= f64::from(ndop);
    // 791-802: a slip when the difference without the mean is above the threshold
    for ((&ii, dif), tts) in index.iter().zip(&dopdif).zip(&interval) {
        let record = &obs[ii];
        let track = track_for(tracks, record.satellite, options);
        for (f, d) in dif.iter().enumerate().take(nf) {
            if *d == 0.0 {
                continue; // 795
            }
            if (*d - mean_dop).abs() > threshold {
                track.slip[f] |= LLI_SLIP;
                events.push(RtkEvent::SlipDoppler {
                    satellite: record.satellite,
                    receiver: record.receiver,
                    frequency: f,
                    difference: *d - mean_dop,
                    offset: mean_dop,
                    interval: tts[f],
                });
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sat::{Satellite, System};
    use crate::signal::Code;
    use crate::time::Time;

    // Expected values are worked out from the C formulas of `src/rtkpos.c` at the reference
    // commit; the lines are named at each test.

    fn gps(prn: u8) -> Satellite {
        Satellite::new(System::Gps, prn).unwrap()
    }

    fn at(tow: f64) -> Time {
        Time::from_gps_week(2000, tow).unwrap()
    }

    fn record(prn: u8, receiver: Receiver, tow: f64) -> ObsRecord {
        ObsRecord {
            satellite: gps(prn),
            receiver,
            time: at(tow),
            code: [None; MAX_FREQUENCIES],
            phase: [None; MAX_FREQUENCIES],
            pseudorange: [None; MAX_FREQUENCIES],
            doppler: [None; MAX_FREQUENCIES],
            snr: [None; MAX_FREQUENCIES],
            lli: [0; MAX_FREQUENCIES],
        }
    }

    fn new_tracks() -> Tracks {
        Tracks::new()
    }

    fn track_of(tracks: &mut Tracks, prn: u8) -> &mut SatTrack {
        tracks.track_mut(gps(prn), 2, 20, 0)
    }

    /// 668-669: the first code of a slot is stored without a slip or a message; a code that
    /// differs from the stored one gives a slip on that slot and one event; the rover and
    /// the base have their own stored codes (`code[f][rcv-1]`).
    #[test]
    fn a_code_change_gives_a_slip_and_the_first_code_gives_none() {
        let options = RtkOptions::default();
        let mut tracks = new_tracks();
        let track = track_of(&mut tracks, 5);
        let mut events = Vec::new();
        let mut rover = record(5, Receiver::Rover, 100.0);
        rover.code[1] = Some(Code::L2W);
        detect_code_change(track, &rover, &options, &mut events);
        assert_eq!(track.code[1][0], Some(Code::L2W));
        assert_eq!(track.code[1][1], None);
        assert_eq!((track.slip, events.len()), ([0; 4], 0));
        // the same code again: nothing
        detect_code_change(track, &rover, &options, &mut events);
        assert_eq!((track.slip, events.len()), ([0; 4], 0));
        // the base has its own first code: nothing
        let mut base = record(5, Receiver::Base, 100.0);
        base.code[1] = Some(Code::L2C);
        detect_code_change(track, &base, &options, &mut events);
        assert_eq!((track.slip, events.len()), ([0; 4], 0));
        // a new code of the rover
        rover.code[1] = Some(Code::L2C);
        detect_code_change(track, &rover, &options, &mut events);
        assert_eq!(track.slip, [0, LLI_SLIP, 0, 0]);
        assert_eq!(track.code[1][0], Some(Code::L2C));
        assert_eq!(
            events,
            [RtkEvent::SlipCodeChange {
                satellite: gps(5),
                receiver: Receiver::Rover,
                frequency: 1,
                from: Code::L2W,
                to: Code::L2C,
            }]
        );
    }

    /// 660-661: a slot without a code is skipped, also when the stored code is set.
    #[test]
    fn a_slot_without_a_code_is_skipped() {
        let options = RtkOptions::default();
        let mut tracks = new_tracks();
        let track = track_of(&mut tracks, 5);
        track.code[0][0] = Some(Code::L1C);
        let mut events = Vec::new();
        detect_code_change(
            track,
            &record(5, Receiver::Rover, 1.0),
            &options,
            &mut events,
        );
        assert_eq!(
            (track.code[0][0], track.slip, events.len()),
            (Some(Code::L1C), [0; 4], 0)
        );
    }

    /// 693-699, 715-720: forward (`tt>=0`) the LLI 1 of the observation gives an event and
    /// `slip=LLI`; the rover LLI is saved in the bits 7-6 (`getbitu(...,0,2)`), the base
    /// LLI in the bits 5-4 (`getbitu(...,2,2)`); `half` is valid without `LLI_HALFC`.
    #[test]
    fn a_forward_lli_slip_is_saved_in_the_high_bits() {
        let options = RtkOptions::default();
        let mut tracks = new_tracks();
        let track = track_of(&mut tracks, 7);
        let mut events = Vec::new();
        let mut rover = record(7, Receiver::Rover, 100.0);
        rover.phase[0] = Some(1000.5);
        rover.lli[0] = 1;
        detect_loss_of_lock(track, &rover, 30.0, &options, &mut events);
        // 0x41: slip bit 0 and the saved LLI 1 at bit 6
        assert_eq!(track.slip, [0x41, 0, 0, 0]);
        assert!(track.half[0]);
        assert_eq!(
            events,
            [RtkEvent::SlipLossOfLock {
                satellite: gps(7),
                receiver: Receiver::Rover,
                frequency: 0,
                lli: 1,
                backward: false,
            }]
        );
        let mut base = record(7, Receiver::Base, 100.0);
        base.phase[0] = Some(900.5);
        base.lli[0] = 1;
        detect_loss_of_lock(track, &base, 30.0, &options, &mut events);
        // the base LLI 1 is at bit 4; the rover bit 6 stays
        assert_eq!(track.slip[0], 0x41 | 0x10);
        assert_eq!(events.len(), 2);
    }

    /// 813-816, 689-690: `&=0xFC` clears only the bits 0-1; the saved LLI of the rover (bits
    /// 7-6) and of the base (bits 5-4) stay and are read back as the previous LLI.
    #[test]
    fn the_saved_lli_survives_the_clearing_of_the_slip_bits() {
        let mut slip = 0;
        save_lli(&mut slip, Receiver::Rover, 3);
        save_lli(&mut slip, Receiver::Base, 2);
        slip |= LLI_SLIP | LLI_HALFC;
        assert_eq!(slip, 0xC0 | 0x20 | 0x03);
        slip &= 0xFC;
        assert_eq!(slip, 0xE0);
        assert_eq!(saved_lli(slip, Receiver::Rover), 3);
        assert_eq!(saved_lli(slip, Receiver::Base), 2);
        // `setbitu` writes only its own two bits and replaces the old ones
        save_lli(&mut slip, Receiver::Rover, 1);
        assert_eq!(slip, 0x40 | 0x20);
        // only the low 2 bits of the data are written (`src/rtkcmn.c:869-876`)
        save_lli(&mut slip, Receiver::Base, 0xFD);
        assert_eq!(slip, 0x40 | 0x10);
    }

    /// 700-706 and 719: backward (`tt<0`) the previous (saved) LLI decides: an event with
    /// the saved LLI and `slip=LLI`; the observed LLI is saved instead.
    #[test]
    fn a_backward_run_uses_the_saved_lli() {
        let options = RtkOptions::default();
        let mut tracks = new_tracks();
        let track = track_of(&mut tracks, 7);
        track.slip[0] = 0x40; // the rover LLI 1 was saved
        let mut rover = record(7, Receiver::Rover, 100.0);
        rover.phase[0] = Some(1000.5);
        rover.lli[0] = 0; // no flag now: a forward run would give no slip
        let mut events = Vec::new();
        detect_loss_of_lock(track, &rover, -30.0, &options, &mut events);
        // the saved bits are replaced by the observed 0; `slip=LLI=1` is added
        assert_eq!(track.slip[0], 0x01);
        assert_eq!(
            events,
            [RtkEvent::SlipLossOfLock {
                satellite: gps(7),
                receiver: Receiver::Rover,
                frequency: 0,
                lli: 1,
                backward: true,
            }]
        );
        // `tt=0` is forward (693: `tt>=0.0`)
        let mut tracks = new_tracks();
        let track = track_of(&mut tracks, 7);
        track.slip[0] = 0x40;
        let mut events = Vec::new();
        detect_loss_of_lock(track, &rover, 0.0, &options, &mut events);
        assert_eq!((track.slip[0], events.len()), (0x00, 0));
    }

    /// 707-713: a change of bit 1 between the saved and the observed LLI gives
    /// `SlipHalfCycle` and `LLI_SLIP`, in both directions; `half` follows 720.
    #[test]
    fn a_change_of_the_half_cycle_bit_gives_a_slip() {
        let options = RtkOptions::default();
        let mut tracks = new_tracks();
        let track = track_of(&mut tracks, 9);
        let mut rover = record(9, Receiver::Rover, 100.0);
        rover.phase[0] = Some(1000.5);
        rover.lli[0] = 2;
        let mut events = Vec::new();
        detect_loss_of_lock(track, &rover, 30.0, &options, &mut events);
        // slip=LLI=2, then |1; the saved LLI 2 is at the bits 7-6 (0x80)
        assert_eq!(track.slip[0], 0x80 | 0x03);
        assert!(!track.half[0]);
        assert_eq!(
            events,
            [RtkEvent::SlipHalfCycle {
                satellite: gps(9),
                receiver: Receiver::Rover,
                frequency: 0,
                previous: 0,
                current: 2,
            }]
        );
        // the next epoch: the saved LLI 2 and the observed 0
        track.slip[0] &= 0xFC;
        rover.time = at(130.0);
        rover.lli[0] = 0;
        let mut events = Vec::new();
        detect_loss_of_lock(track, &rover, 30.0, &options, &mut events);
        assert_eq!(track.slip[0], 0x01);
        assert!(track.half[0]);
        assert_eq!(
            events,
            [RtkEvent::SlipHalfCycle {
                satellite: gps(9),
                receiver: Receiver::Rover,
                frequency: 0,
                previous: 2,
                current: 0,
            }]
        );
        // the same bit twice: no slip
        rover.time = at(160.0);
        rover.lli[0] = 2;
        track.slip[0] = 0x80;
        let mut events = Vec::new();
        detect_loss_of_lock(track, &rover, 30.0, &options, &mut events);
        assert_eq!((track.slip[0], events.len()), (0x80 | 0x02, 0));
    }

    /// 684-687: a record within `DTTOL` of the saved phase time, and a record without phase
    /// and LLI, change nothing; a record outside `DTTOL` is used.
    #[test]
    fn a_skipped_record_changes_nothing() {
        let options = RtkOptions::default();
        let mut tracks = new_tracks();
        let track = track_of(&mut tracks, 7);
        track.phase_time[0][0] = Some(at(100.0));
        track.slip[0] = 0x40;
        track.half[0] = false;
        let before = track.clone();
        let mut rover = record(7, Receiver::Rover, 100.01); // 0.01 s, below 0.025 s
        rover.phase[0] = Some(1.0);
        rover.lli[0] = 1;
        let mut events = Vec::new();
        detect_loss_of_lock(track, &rover, 0.01, &options, &mut events);
        assert_eq!((*track == before, events.len()), (true, 0));
        // no phase and no LLI
        let mut tracks = new_tracks();
        let track = track_of(&mut tracks, 7);
        track.half[0] = false;
        let before = track.clone();
        detect_loss_of_lock(
            track,
            &record(7, Receiver::Rover, 5.0),
            30.0,
            &options,
            &mut events,
        );
        assert_eq!((*track == before, events.len()), (true, 0));
        // 0.05 s is outside the tolerance
        let mut tracks = new_tracks();
        let track = track_of(&mut tracks, 7);
        track.phase_time[0][0] = Some(at(100.0));
        rover.time = at(100.05);
        detect_loss_of_lock(track, &rover, 0.05, &options, &mut events);
        assert_eq!((track.slip[0], events.len()), (0x41, 1));
    }

    /// An observation with an LLI but no phase is used (684: only `L==0 && LLI==0` skips).
    /// The bits above bit 1 are not read (known difference D14): with the LLI 0x81 (the
    /// slip bit and `LLI_HALFS`) C gives `slip=0x81` (698) and the message prints 81 (696),
    /// so the saved rover LLI is 2 bits at 7-6 (`setbitu` writes 01) and the OR of 719 puts
    /// 0x81 on top: 0xC1. The port reads `0x81&3=1`: the slip is 0x41 and the event has `lli` 1.
    #[test]
    fn an_lli_without_a_phase_is_used_and_only_two_bits_are_read() {
        let options = RtkOptions::default();
        let mut tracks = new_tracks();
        let track = track_of(&mut tracks, 7);
        let mut rover = record(7, Receiver::Rover, 100.0);
        rover.lli[0] = 0x81; // LLI_HALFS (0x80) and LLI_SLIP: only bit 0 is read
        let mut events = Vec::new();
        detect_loss_of_lock(track, &rover, 30.0, &options, &mut events);
        assert_eq!(track.slip[0], 0x41); // C: 0xC1
        assert_eq!(
            events,
            [RtkEvent::SlipLossOfLock {
                satellite: gps(7),
                receiver: Receiver::Rover,
                frequency: 0,
                lli: 1, // C prints 81
                backward: false,
            }]
        );
    }

    fn gf_records(rover_l: [f64; 2], base_l: [f64; 2]) -> (ObsRecord, ObsRecord) {
        let mut rover = record(3, Receiver::Rover, 100.0);
        let mut base = record(3, Receiver::Base, 100.0);
        rover.code[0] = Some(Code::L1C);
        rover.code[1] = Some(Code::L2W);
        rover.phase = [Some(rover_l[0]), Some(rover_l[1]), None, None];
        base.phase = [Some(base_l[0]), Some(base_l[1]), None, None];
        (rover, base)
    }

    /// The C value of `gfobs` (398) for the single differences `l1`, `l2` of GPS L1 and L2.
    fn gf_value(l1: f64, l2: f64) -> f64 {
        const FREQ1: f64 = 1.57542E9;
        const FREQ2: f64 = 1.2276E9;
        l1 * CLIGHT / FREQ1 - l2 * CLIGHT / FREQ2
    }

    /// 739-749: the first value is stored without a test; a jump above `thresslip` sets
    /// `LLI_SLIP` on the slot 0 and the slot k with one event (`dGF=gf0-gf1`); a jump equal
    /// to the threshold does not (`>`, 744); the stored value is replaced in both cases.
    #[test]
    fn a_geometry_free_jump_above_the_threshold_sets_both_slots() {
        let nav = Navigation::new(Vec::new(), None);
        let mut options = RtkOptions::default();
        let first = gf_records([1000.0, 800.0], [900.0, 700.0]);
        let gf0 = gf_value(1000.0 - 900.0, 800.0 - 700.0);
        let second = gf_records([1000.0, 800.5], [900.0, 700.0]);
        let gf1 = gf_value(1000.0 - 900.0, 800.5 - 700.0);
        let jump = (gf1 - gf0).abs();
        assert!(jump > 0.05);
        // exactly at the threshold: no slip
        options.slip_threshold_gf = Some(jump);
        let mut tracks = new_tracks();
        let track = track_of(&mut tracks, 3);
        let mut events = Vec::new();
        detect_geometry_free(track, &first.0, &first.1, &nav, &options, &mut events);
        assert_eq!((track.gf[0], track.slip, events.len()), (gf0, [0; 4], 0));
        detect_geometry_free(track, &second.0, &second.1, &nav, &options, &mut events);
        assert_eq!((track.gf[0], track.slip, events.len()), (gf1, [0; 4], 0));
        // just below the jump: a slip
        options.slip_threshold_gf = Some(jump.next_down());
        let mut tracks = new_tracks();
        let track = track_of(&mut tracks, 3);
        detect_geometry_free(track, &first.0, &first.1, &nav, &options, &mut events);
        detect_geometry_free(track, &second.0, &second.1, &nav, &options, &mut events);
        assert_eq!(track.slip, [LLI_SLIP, LLI_SLIP, 0, 0]);
        assert_eq!(track.gf[0], gf1);
        assert_eq!(
            events,
            [RtkEvent::SlipGeometryFree {
                satellite: gps(3),
                frequency: 1,
                jump: gf0 - gf1
            }]
        );
    }

    /// 733-735, 739: the test is off without a threshold and with 0 (`thresslip==0`); it
    /// returns when a slip is set on any slot, without storing; a part that is missing gives
    /// no value and keeps the stored one.
    #[test]
    fn the_geometry_free_test_has_its_off_cases() {
        let nav = Navigation::new(Vec::new(), None);
        let (rover, base) = gf_records([1000.0, 800.0], [900.0, 700.0]);
        for threshold in [None, Some(0.0)] {
            let options = RtkOptions {
                slip_threshold_gf: threshold,
                ..RtkOptions::default()
            };
            let mut tracks = new_tracks();
            let track = track_of(&mut tracks, 3);
            let mut events = Vec::new();
            detect_geometry_free(track, &rover, &base, &nav, &options, &mut events);
            assert_eq!((track.gf[0], events.len()), (0.0, 0));
        }
        let options = RtkOptions::default();
        // a slip on the slot 1 (not 0) is also seen
        let mut tracks = new_tracks();
        let track = track_of(&mut tracks, 3);
        track.slip[1] = LLI_SLIP;
        let mut events = Vec::new();
        detect_geometry_free(track, &rover, &base, &nav, &options, &mut events);
        assert_eq!(track.gf[0], 0.0);
        // a missing phase of the base gives no value: the stored value stays
        let mut tracks = new_tracks();
        let track = track_of(&mut tracks, 3);
        track.gf[0] = 5.0;
        let mut base_missing = base.clone();
        base_missing.phase[1] = None;
        detect_geometry_free(track, &rover, &base_missing, &nav, &options, &mut events);
        assert_eq!((track.gf[0], track.slip, events.len()), (5.0, [0; 4], 0));
        // a slot without a code gives no frequency
        let mut no_code = rover.clone();
        no_code.code[1] = None;
        detect_geometry_free(track, &no_code, &base, &nav, &options, &mut events);
        assert_eq!((track.gf[0], events.len()), (5.0, 0));
    }

    /// A tracks set with five satellites that have a saved phase of 1000.0 cycles at the
    /// tow 100.0; the rover epoch is 1.0 s later.
    fn doppler_setup() -> (Tracks, Vec<ObsRecord>) {
        let mut tracks = new_tracks();
        let mut obs = Vec::new();
        for prn in 1..=5 {
            let track = track_of(&mut tracks, prn);
            track.phase[0][0] = 1000.0;
            track.phase_time[0][0] = Some(at(100.0));
            obs.push(record(prn, Receiver::Rover, 101.0));
        }
        (tracks, obs)
    }

    fn set_doppler(record: &mut ObsRecord, rate: f64, doppler: f32) {
        record.phase[0] = Some(1000.0 + rate);
        record.doppler[0] = Some(doppler);
    }

    /// 775-800: `dopdif=(L-ph)/tt-(-D)`; a value of at least `3*thresdop` does not enter
    /// the mean (780, `<`); only a satellite with `|dopdif-mean|>thresdop` gets a slip.
    /// With `thresdop=1` and D=-3, the phase rates 3.5, 3.5, 5.5, 103 and 6 cycles/s give
    /// 0.5, 0.5, 2.5, 100 and 3.0; the last two are not below 3 and stay out of the mean
    /// (0.5+0.5+2.5)/3. The satellites 3, 4 and 5 are more than 1 away from the mean.
    #[test]
    fn the_doppler_test_sets_only_the_satellite_with_a_jump() {
        let options = RtkOptions {
            slip_threshold_doppler: Some(1.0),
            ..RtkOptions::default()
        };
        let (mut tracks, mut obs) = doppler_setup();
        for (record, rate) in obs.iter_mut().zip([3.5, 3.5, 5.5, 103.0, 6.0]) {
            set_doppler(record, rate, -3.0);
        }
        let mean = (0.5 + 0.5 + 2.5) / 3.0;
        let mut events = Vec::new();
        detect_doppler(&mut tracks, &obs, &[0, 1, 2, 3, 4], &options, &mut events);
        let slips: Vec<[u8; 4]> = (1..=5).map(|p| track_of(&mut tracks, p).slip).collect();
        assert_eq!(
            slips,
            [[0; 4], [0; 4], [1, 0, 0, 0], [1, 0, 0, 0], [1, 0, 0, 0]]
        );
        let expected = |prn, dif: f64| RtkEvent::SlipDoppler {
            satellite: gps(prn),
            receiver: Receiver::Rover,
            frequency: 0,
            difference: dif - mean,
            offset: mean,
            interval: 1.0,
        };
        assert_eq!(
            events,
            [expected(3, 2.5), expected(4, 100.0), expected(5, 3.0)]
        );
        // only the three values below 3 give the mean: a mean of all five would differ
        assert_ne!(mean, (0.5 + 0.5 + 2.5 + 100.0 + 3.0) / 5.0);
    }

    /// One satellite with a jump among three that agree: only it has a slip.
    #[test]
    fn the_doppler_test_flags_one_of_three() {
        let options = RtkOptions {
            slip_threshold_doppler: Some(1.0),
            ..RtkOptions::default()
        };
        let (mut tracks, mut obs) = doppler_setup();
        for (record, rate) in obs.iter_mut().zip([3.5, 3.5, 5.5]) {
            set_doppler(record, rate, -3.0);
        }
        let mut events = Vec::new();
        detect_doppler(&mut tracks, &obs, &[0, 1, 2], &options, &mut events);
        let slips: Vec<u8> = (1..=3).map(|p| track_of(&mut tracks, p).slip[0]).collect();
        assert_eq!(slips, [0, 0, 1]);
        assert_eq!(events.len(), 1);
    }

    /// 776: the Doppler `D` is a C `float` (`src/rtklib.h:596`) and enters as `-D` in `dpt`:
    /// the values 0.1 and 0.5 of `f32` give the differences 0.1f32, 0.1f32 and 0.5, and the
    /// mean is not the mean of the `f64` 0.1.
    #[test]
    fn the_doppler_enters_as_a_float() {
        let options = RtkOptions {
            slip_threshold_doppler: Some(0.2),
            ..RtkOptions::default()
        };
        let (mut tracks, mut obs) = doppler_setup();
        set_doppler(&mut obs[0], 0.0, 0.1);
        set_doppler(&mut obs[1], 0.0, 0.1);
        set_doppler(&mut obs[2], 0.0, 0.5);
        let a = f64::from(0.1_f32);
        assert_ne!(a, 0.1);
        let mean = (a + a + 0.5) / 3.0;
        assert_ne!(mean, (0.1 + 0.1 + 0.5) / 3.0);
        let mut events = Vec::new();
        detect_doppler(&mut tracks, &obs, &[0, 1, 2], &options, &mut events);
        // dopdif = (L-ph)/tt - (-D) = D; the satellite 3 is 0.2667 from the mean
        assert_eq!(
            events,
            [RtkEvent::SlipDoppler {
                satellite: gps(3),
                receiver: Receiver::Rover,
                frequency: 0,
                difference: 0.5 - mean,
                offset: mean,
                interval: 1.0,
            }]
        );
    }

    /// 771-772, 775-800 for the base (`rcv=2`): the base uses `ph[1]` and `pt[1]`. The saved
    /// phase and time of the rover are made wrong on purpose (5000 cycles at 50 s): with
    /// them every base record would be a jump. The base records have the rates 3.5, 3.5,
    /// 5.5 and D=-3, so only the third is more than 1 from the mean; the event has the
    /// receiver `Base`.
    #[test]
    fn the_doppler_test_of_the_base_reads_the_saved_phase_of_the_base() {
        let options = RtkOptions {
            slip_threshold_doppler: Some(1.0),
            ..RtkOptions::default()
        };
        let mut tracks = new_tracks();
        let mut obs = Vec::new();
        for prn in 1..=3 {
            let track = track_of(&mut tracks, prn);
            track.phase[0][0] = 5000.0;
            track.phase_time[0][0] = Some(at(50.0));
            track.phase[1][0] = 1000.0;
            track.phase_time[1][0] = Some(at(100.0));
            obs.push(record(prn, Receiver::Base, 101.0));
        }
        for (record, rate) in obs.iter_mut().zip([3.5, 3.5, 5.5]) {
            set_doppler(record, rate, -3.0);
        }
        let mean = (0.5 + 0.5 + 2.5) / 3.0;
        let mut events = Vec::new();
        detect_doppler(&mut tracks, &obs, &[0, 1, 2], &options, &mut events);
        assert_eq!(
            events,
            [RtkEvent::SlipDoppler {
                satellite: gps(3),
                receiver: Receiver::Base,
                frequency: 0,
                difference: 2.5 - mean,
                offset: mean,
                interval: 1.0,
            }]
        );
        let slips: Vec<u8> = (1..=3).map(|p| track_of(&mut tracks, p).slip[0]).collect();
        assert_eq!(slips, [0, 0, 1]);
    }

    /// 684-687 for the base: the skip reads `pt[1]`. The base time of the saved phase is 0.01 s
    /// before the record, the rover time is 100.01 s before: the base record is skipped. A rover
    /// field in the code would not skip it and give a slip.
    #[test]
    fn the_time_skip_of_the_loss_of_lock_test_reads_the_base_time() {
        let options = RtkOptions::default();
        let mut tracks = new_tracks();
        let track = track_of(&mut tracks, 7);
        track.phase_time[0][0] = Some(at(0.0));
        track.phase_time[1][0] = Some(at(100.0));
        let mut base = record(7, Receiver::Base, 100.01);
        base.phase[0] = Some(1.0);
        base.lli[0] = 1;
        let before = track.clone();
        let mut events = Vec::new();
        detect_loss_of_lock(track, &base, 0.01, &options, &mut events);
        assert_eq!((*track == before, events.len()), (true, 0));
    }

    /// 684-687 for the base, the other way: the rover time is 0.01 s before the record, the
    /// base time is 100.01 s before: the base record is not skipped; its LLI is saved in the base
    /// field (bits 5-4).
    #[test]
    fn a_rover_time_within_the_tolerance_does_not_skip_a_base_record() {
        let options = RtkOptions::default();
        let mut tracks = new_tracks();
        let track = track_of(&mut tracks, 7);
        track.phase_time[0][0] = Some(at(100.0));
        track.phase_time[1][0] = Some(at(0.0));
        let mut base = record(7, Receiver::Base, 100.01);
        base.phase[0] = Some(1.0);
        base.lli[0] = 1;
        let mut events = Vec::new();
        detect_loss_of_lock(track, &base, 100.01, &options, &mut events);
        assert_eq!((track.slip[0], events.len()), (0x11, 1));
    }

    /// 762, 771-772, 787: the test is off without a threshold and with 0 or less; a record
    /// without phase or Doppler, with a saved phase of 0, or within `DTTOL` gives no value
    /// and no slip. The satellite 5 agrees with its own mean (dopdif 0.5), so a mean
    /// exists; if a skip were missing, its record would be flagged (an outlier is flagged
    /// too, 796).
    #[test]
    fn the_doppler_test_has_its_off_and_skip_cases() {
        for threshold in [None, Some(0.0)] {
            let options = RtkOptions {
                slip_threshold_doppler: threshold,
                ..RtkOptions::default()
            };
            let (mut tracks, mut obs) = doppler_setup();
            set_doppler(&mut obs[0], 5.0, -3.0);
            set_doppler(&mut obs[1], 9.0, -3.0);
            let mut events = Vec::new();
            detect_doppler(&mut tracks, &obs, &[0, 1], &options, &mut events);
            assert_eq!(events.len(), 0);
        }
        let options = RtkOptions {
            slip_threshold_doppler: Some(1.0),
            ..RtkOptions::default()
        };
        let (mut tracks, mut obs) = doppler_setup();
        obs[0].phase[0] = Some(1005.0); // no Doppler
        obs[1].doppler[0] = Some(-3.0); // no phase
        set_doppler(&mut obs[2], 50.0, -3.0);
        track_of(&mut tracks, 3).phase[0][0] = 0.0; // saved phase 0
        set_doppler(&mut obs[3], 50.0, -3.0);
        obs[3].time = at(100.01); // within DTTOL
        set_doppler(&mut obs[4], 3.5, -3.0); // dopdif 0.5: the only value, the mean is 0.5
        let mut events = Vec::new();
        detect_doppler(&mut tracks, &obs, &[0, 1, 2, 3, 4], &options, &mut events);
        assert_eq!(events.len(), 0);
        for prn in 1..=5 {
            assert_eq!(track_of(&mut tracks, prn).slip, [0; 4]);
        }
    }
}
