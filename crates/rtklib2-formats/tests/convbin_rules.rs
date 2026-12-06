//! CI tests of the C rules of convbin and of the parsers of the 2.11 observation file, of
//! the 2.11 GPS navigation file, of the 2.11 GLONASS navigation file and of the Galileo,
//! BeiDou and QZSS records of the 3.04 navigation file (`tests/convbin/mod.rs`, task RR-29,
//! stages 2 and 3, task RR-30, task RR-31 and task RR-32).
//! They use made-up data that each test builds and never read the local test data
//! folder.
//!
//! The source of each expected value is named at the test: a C line of the reference
//! commit 62d4677 (`reference/RTKLIB-EX`) worked by hand, the templates (a), (b), (e) and
//! (f) of section 10 of `testdata/reference/commands.txt`, or the formula of a C
//! function. No expected value comes from the code under test.

mod common;
mod convbin;

use common::PosLine;
use convbin::{
    DTTOL, GNAV_RECORD_VALUES, SppCounts, SppRule, WrittenSat, bdt_ttr_value, compare_spp_run,
    epochs_apart, glonass_health_kept, gps_index0_is_l1c, options_of, parse_nav_304,
    qzss_fit_value, round_ephemeris, round_epoch_time, round_klobuchar, round_obs_value, run_spp,
    same_code_choice, same_solution_time, sfrbx_premises, sisa_value, spp_epoch,
    unique_glonass_toe, unique_gps_toe,
};
use convbin::{
    ION_DIGITS, MAXOBS, NAV_DIGITS, NFREQ, NavValue, RINEX_VERSION, SECOND_DECIMALS, SLOTS, TTOL,
    VALUE_DECIMALS, WrittenEpoch, c_nav_text, c_round_nav, c_slot, c_slots, decode_ubx_log,
    gnav_tof_value, nav_value_matches, parse_gnav_211, parse_nav_211, parse_nav_value,
    parse_obs_211, print_bound, rinex2_slot, ttr_value, written_epochs,
};
use convbin::{
    OBS_MODULUS, RINEX_VERSION_304, RINEX_VERSION_305, VERSION_3_FIRST, VERSION_4_FIRST,
    parse_obs_304, printed_lli, printed_value_matches, rinex3_slot, scanned_types_304,
    signal_kind_value, version_3_digit, version_3_takes, written_epochs_304,
};
use convbin::{RUN_4_SYSTEMS, RUN_5_SYSTEMS, glonass_file_svh, gps_options};
use rtklib2_core::Error;
use rtklib2_core::atmos::Klobuchar;
use rtklib2_core::ephemeris::{Ephemeris, GlonassEphemeris, GroupDelay, Navigation};
use rtklib2_core::obs::{CodeSelection, ObsEpoch, SatObs, SignalObs};
use rtklib2_core::sat::{Satellite, System};
use rtklib2_core::signal::Code;
use rtklib2_core::spp::{Solution, SppOptions};
use rtklib2_core::time::Time;
use rtklib2_formats::navmsg::NavEvent;
use rtklib2_formats::rinex::{read_nav_file, read_obs_file};
use std::panic::catch_unwind;

fn satellite(system: System, prn: u8) -> Satellite {
    Satellite::new(system, prn).expect("a valid made-up satellite")
}

fn signal(code: Code, pseudorange: Option<f64>, phase: Option<f64>, lli: u8) -> SignalObs {
    SignalObs {
        code,
        pseudorange,
        phase,
        doppler: None,
        snr: None,
        lli,
    }
}

/// A signal with a pseudorange, no phase and no LLI.
fn range_only(code: Code) -> SignalObs {
    signal(code, Some(21_000_000.5), None, 0)
}

fn sat_obs(system: System, prn: u8, signals: Vec<SignalObs>) -> SatObs {
    SatObs {
        satellite: satellite(system, prn),
        signals,
    }
}

fn epoch(tow: f64, satellites: Vec<SatObs>) -> ObsEpoch {
    ObsEpoch {
        time: Time::from_gps_week(2000, tow).expect("a valid made-up time"),
        satellites,
        code_selection: None,
    }
}

fn types(list: &[&str]) -> Vec<String> {
    list.iter().map(|name| (*name).to_string()).collect()
}

/// The PRN of each written satellite, for each written epoch.
fn prns(written: &[WrittenEpoch]) -> Vec<Vec<u8>> {
    written
        .iter()
        .map(|epoch| epoch.satellites.iter().map(|s| s.satellite.prn()).collect())
        .collect()
}

/// The code of each slot, from the pairs (slot, code).
fn codes(pairs: &[(usize, Code)]) -> [Option<Code>; SLOTS] {
    let mut slots = [None; SLOTS];
    for (slot, code) in pairs {
        slots[*slot] = Some(*code);
    }
    slots
}

const G: System = System::Gps;
const R: System = System::Glonass;
const E: System = System::Galileo;
const J: System = System::Qzss;
const C: System = System::BeiDou;
const S: System = System::Sbas;
const I: System = System::Navic;

// ---------------------------------------------------------------------------------
// c_slot, c_slots
// ---------------------------------------------------------------------------------

/// Source: `sig_idx`, `src/rcv/ublox.c:284-300`, with `code2idx` of
/// `src/rtkcmn.c:722-736` (the bands of `code2freq_GPS`, `code2freq_GAL`,
/// `code2freq_QZS` and `code2freq_BDS`, `src/rtkcmn.c:611-694`). `NFREQ` is 4.
#[test]
fn c_slot_follows_sig_idx() {
    assert_eq!(NFREQ, 4);
    // GPS: band 1 is index 0, band 2 index 1, band 5 index 2 (`src/rtkcmn.c:616-618`);
    // L2 CM goes to slot NFREQ (`src/rcv/ublox.c:289`).
    assert_eq!(c_slot(G, Code::L1C), Some(0));
    assert_eq!(c_slot(G, Code::L2L), Some(1));
    assert_eq!(c_slot(G, Code::L2S), Some(4));
    assert_eq!(c_slot(G, Code::L5Q), Some(2));
    // Galileo: E1 index 0, E5b (band 7) index 1, E5a (band 5) index 2
    // (`src/rtkcmn.c:648-650`); E1 B goes to NFREQ and E5b I to NFREQ+1
    // (`src/rcv/ublox.c:292-293`).
    assert_eq!(c_slot(E, Code::L1C), Some(0));
    assert_eq!(c_slot(E, Code::L1B), Some(4));
    assert_eq!(c_slot(E, Code::L7I), Some(5));
    assert_eq!(c_slot(E, Code::L7Q), Some(1));
    assert_eq!(c_slot(E, Code::L5Q), Some(2));
    // QZSS: L2 CM goes to NFREQ and L1 S to NFREQ+1 (`src/rcv/ublox.c:296-297`).
    assert_eq!(c_slot(J, Code::L2S), Some(4));
    assert_eq!(c_slot(J, Code::L1Z), Some(5));
    assert_eq!(c_slot(J, Code::L1C), Some(0));
    // BeiDou band 1 is index 4 (`src/rtkcmn.c:690`), not below NFREQ: -1
    // (`src/rcv/ublox.c:299`).
    assert_eq!(c_slot(C, Code::L1P), None);
    assert_eq!(c_slot(C, Code::L2I), Some(0));
    // A band that the system has not got: `code2freq_GPS` returns -1 for band 7
    // (`src/rtkcmn.c:620`).
    assert_eq!(c_slot(G, Code::L7Q), None);
    // The special cases are for their own system only: GLONASS L2 CM-like codes use
    // the table (`code2freq_GLO` band 2 is index 1, `src/rtkcmn.c:632-635`).
    assert_eq!(c_slot(R, Code::L2C), Some(1));
    assert_eq!(c_slot(E, Code::L2S), None);
}

/// Source: `src/rcv/ublox.c:534-541` writes the slot of each measurement again, so the
/// later one stays. The expected slots come from `sig_idx` (GPS L5 I and L5 Q are both
/// band 5, `src/rtkcmn.c:618`, slot 2).
#[test]
fn c_slots_gives_the_later_signal_of_a_shared_slot() {
    let signals = [range_only(Code::L5I), range_only(Code::L5Q)];
    let (slots, shared) = c_slots(G, &signals);
    assert!(shared);
    assert_eq!(slots[2], Some(1));
    assert_eq!(slots.iter().flatten().count(), 1);

    // Two signals of different slots, and a BeiDou signal that has no slot.
    let signals = [range_only(Code::L1C), range_only(Code::L2S)];
    let (slots, shared) = c_slots(G, &signals);
    assert!(!shared);
    assert_eq!(slots[0], Some(0));
    assert_eq!(slots[4], Some(1));
    let (slots, shared) = c_slots(C, &[range_only(Code::L1P), range_only(Code::L2I)]);
    assert!(!shared);
    assert_eq!(slots[0], Some(1));
    assert_eq!(slots.iter().flatten().count(), 1);
}

// ---------------------------------------------------------------------------------
// rinex2_slot
// ---------------------------------------------------------------------------------

/// Source: `obsindex`, `src/rinex.c:2388-2391`: `C1` of GPS, GLONASS, QZSS, SBAS and
/// BeiDou takes only `CODE_L1C`; the other codes give -1 (no fall through).
#[test]
fn rinex2_slot_c1_takes_only_l1c_for_five_systems() {
    for system in [G, R, J, S, C] {
        assert_eq!(
            rinex2_slot(RINEX_VERSION, system, &codes(&[(0, Code::L1C)]), "C1"),
            Some(0)
        );
        // L1 W is not taken by `C1` (it is the code of `P1`).
        assert_eq!(
            rinex2_slot(RINEX_VERSION, system, &codes(&[(0, Code::L1W)]), "C1"),
            None
        );
    }
    // The empty slot before is skipped (`src/rinex.c:2382`).
    assert_eq!(
        rinex2_slot(RINEX_VERSION, G, &codes(&[(3, Code::L1C)]), "C1"),
        Some(3)
    );
}

/// Source: `src/rinex.c:2388` lists no Galileo and no NavIC for `C1`, so these systems
/// go on to the last `else` (`src/rinex.c:2425-2428`): the first character of
/// `code2obs` must equal `tobs[1]`, which is `1`. So Galileo `C1` with only E1 B in slot
/// 4 gives 4, and with only E5a Q gives -1.
#[test]
fn rinex2_slot_c1_of_galileo_and_navic_uses_the_band() {
    assert_eq!(
        rinex2_slot(RINEX_VERSION, E, &codes(&[(4, Code::L1B)]), "C1"),
        Some(4)
    );
    assert_eq!(
        rinex2_slot(RINEX_VERSION, E, &codes(&[(2, Code::L5Q)]), "C1"),
        None
    );
    assert_eq!(
        rinex2_slot(RINEX_VERSION, I, &codes(&[(2, Code::L1X)]), "C1"),
        Some(2)
    );
}

/// Source: `src/rinex.c:2392-2395`: `P1` takes L1 P, W, Y and N and nothing else.
#[test]
fn rinex2_slot_p1() {
    for code in [Code::L1P, Code::L1W, Code::L1Y, Code::L1N] {
        assert_eq!(
            rinex2_slot(RINEX_VERSION, G, &codes(&[(0, code)]), "P1"),
            Some(0)
        );
    }
    assert_eq!(
        rinex2_slot(RINEX_VERSION, G, &codes(&[(0, Code::L1C)]), "P1"),
        None
    );
}

/// Source: `src/rinex.c:2396-2399` (`C2` of GPS and QZSS: L2 S, L, X) and
/// `src/rinex.c:2400-2402` (`C2` of GLONASS: L2 C only). Two slots fit: the first wins
/// (the loop of `src/rinex.c:2380` returns at the first hit).
#[test]
fn rinex2_slot_c2() {
    // GPS: L2L in slot 1 and L2S in slot 4 both fit; slot 1 wins.
    let both = codes(&[(1, Code::L2L), (4, Code::L2S)]);
    assert_eq!(rinex2_slot(RINEX_VERSION, G, &both, "C2"), Some(1));
    // L2S alone is in the extra slot 4.
    assert_eq!(
        rinex2_slot(RINEX_VERSION, G, &codes(&[(4, Code::L2S)]), "C2"),
        Some(4)
    );
    assert_eq!(
        rinex2_slot(RINEX_VERSION, J, &codes(&[(1, Code::L2X)]), "C2"),
        Some(1)
    );
    // L2 W is the code of `P2`, not of `C2`.
    assert_eq!(
        rinex2_slot(RINEX_VERSION, G, &codes(&[(1, Code::L2W)]), "C2"),
        None
    );
    // GLONASS: L2 C only (L2 P gives -1; the branch does not fall through).
    assert_eq!(
        rinex2_slot(RINEX_VERSION, R, &codes(&[(1, Code::L2C)]), "C2"),
        Some(1)
    );
    assert_eq!(
        rinex2_slot(RINEX_VERSION, R, &codes(&[(1, Code::L2P)]), "C2"),
        None
    );
}

/// Source: `src/rinex.c:2403-2406`: `P2` takes L2 P, W, Y, N and D, for every system.
#[test]
fn rinex2_slot_p2() {
    for code in [Code::L2P, Code::L2W, Code::L2Y, Code::L2N, Code::L2D] {
        assert_eq!(
            rinex2_slot(RINEX_VERSION, R, &codes(&[(1, code)]), "P2"),
            Some(1)
        );
    }
    assert_eq!(
        rinex2_slot(RINEX_VERSION, G, &codes(&[(1, Code::L2C)]), "P2"),
        None
    );
}

/// Source: `src/rinex.c:2407-2420`: the branches `tobs[1]` is `A`, `B`, `C` and `D` need
/// `rnxver>=212`. For 211 the type goes on to the last `else`, where `tobs[1]` (a
/// letter) never equals a band digit: -1.
#[test]
fn rinex2_slot_version_212_branches() {
    let v212 = 212;
    // `A`: L1 C/A (`src/rinex.c:2407-2409`).
    assert_eq!(
        rinex2_slot(v212, G, &codes(&[(0, Code::L1C)]), "CA"),
        Some(0)
    );
    assert_eq!(rinex2_slot(v212, G, &codes(&[(0, Code::L1X)]), "CA"), None);
    // `B`: L1C, codes S, L, X (`src/rinex.c:2410-2413`).
    assert_eq!(
        rinex2_slot(v212, G, &codes(&[(2, Code::L1L)]), "LB"),
        Some(2)
    );
    assert_eq!(rinex2_slot(v212, G, &codes(&[(2, Code::L1C)]), "LB"), None);
    // `C`: L2C, codes S, L, X (`src/rinex.c:2414-2417`).
    assert_eq!(
        rinex2_slot(v212, G, &codes(&[(4, Code::L2S)]), "DC"),
        Some(4)
    );
    assert_eq!(rinex2_slot(v212, G, &codes(&[(1, Code::L2W)]), "DC"), None);
    // `D`: GLONASS L2 C/A only (`src/rinex.c:2418-2420`).
    assert_eq!(
        rinex2_slot(v212, R, &codes(&[(1, Code::L2C)]), "CD"),
        Some(1)
    );
    assert_eq!(rinex2_slot(v212, G, &codes(&[(1, Code::L2C)]), "CD"), None);
    // The same types with version 211: -1.
    assert_eq!(
        rinex2_slot(RINEX_VERSION, G, &codes(&[(0, Code::L1C)]), "CA"),
        None
    );
    assert_eq!(
        rinex2_slot(RINEX_VERSION, R, &codes(&[(1, Code::L2C)]), "CD"),
        None
    );
}

/// Source: `src/rinex.c:2421-2424`: for BeiDou `tobs[1]` is `2` takes L2 I, Q and X.
/// `C2` of BeiDou is not in the branches of `C2` (GPS, QZSS, GLONASS), so it reaches this
/// one.
#[test]
fn rinex2_slot_beidou_b1() {
    for code in [Code::L2I, Code::L2Q, Code::L2X] {
        assert_eq!(
            rinex2_slot(RINEX_VERSION, C, &codes(&[(0, code)]), "C2"),
            Some(0)
        );
    }
    assert_eq!(
        rinex2_slot(RINEX_VERSION, C, &codes(&[(1, Code::L7I)]), "L2"),
        None
    );
}

/// Source: `src/rinex.c:2425-2428`: any other type takes the first slot whose code has
/// the band digit `tobs[1]`.
#[test]
fn rinex2_slot_generic_band() {
    assert_eq!(
        rinex2_slot(RINEX_VERSION, G, &codes(&[(0, Code::L1C)]), "L1"),
        Some(0)
    );
    assert_eq!(
        rinex2_slot(RINEX_VERSION, G, &codes(&[(1, Code::L2L)]), "D2"),
        Some(1)
    );
    // `S5` with a GPS L5 Q in slot 2 and nothing of band 5 elsewhere.
    assert_eq!(
        rinex2_slot(
            RINEX_VERSION,
            G,
            &codes(&[(0, Code::L1C), (2, Code::L5Q)]),
            "S5"
        ),
        Some(2)
    );
    assert_eq!(
        rinex2_slot(RINEX_VERSION, G, &codes(&[(0, Code::L1C)]), "L2"),
        None
    );
    // No code at all.
    assert_eq!(rinex2_slot(RINEX_VERSION, G, &codes(&[]), "L1"), None);
}

/// The version 3 branch is not ported (`src/rinex.c:2430-2433`), so a version above 299
/// panics and does not give a wrong slot.
#[test]
fn rinex2_slot_panics_for_version_3() {
    let result = catch_unwind(|| rinex2_slot(300, G, &codes(&[(0, Code::L1C)]), "C1"));
    assert!(result.is_err());
}

// ---------------------------------------------------------------------------------
// written_epochs
// ---------------------------------------------------------------------------------

/// The made-up types of the tests of `written_epochs`: `C1` takes GPS L1 C, and `L1` takes
/// any band 1 code.
fn c1_l1() -> Vec<String> {
    types(&["C1", "L1"])
}

/// Source: `src/convrnx.c:1046`: an epoch with no observation returns before anything
/// changes, so it does not set the time of the last epoch (`src/convrnx.c:1052`). The
/// epoch of 150 s is after the epoch of 100 s and is written. If the empty epoch of
/// 200 s had set the time of the last epoch, the epoch of 150 s would be 50 s before it
/// and would be dropped (`src/convrnx.c:1051`).
#[test]
fn written_epochs_step_1_an_empty_epoch_changes_nothing() {
    let epochs = [
        epoch(100.0, vec![sat_obs(G, 1, vec![range_only(Code::L1C)])]),
        epoch(200.0, vec![]),
        epoch(150.0, vec![sat_obs(G, 2, vec![range_only(Code::L1C)])]),
    ];
    let (written, shared) = written_epochs(&epochs, &c1_l1());
    assert_eq!(prns(&written), [vec![1], vec![2]]);
    assert_eq!(shared, 0);
}

/// Source: `src/convrnx.c:1051-1052`: an epoch with `timediff(time,*tend) < -ttol` is
/// dropped and the time of the last epoch is not changed; otherwise it becomes the last.
/// `ttol` is 0.005 s (`app/consapp/convbin/convbin.c:436`).
///
/// * 100.0 s: written (the first epoch has no last time).
/// * 99.99 s: 0.01 s before 100.0, below -0.005: dropped.
/// * 99.994 s: 0.006 s before 100.0, dropped. It would pass against 99.99 s (+0.004), so
///   it shows that a dropped epoch does not become the last one.
/// * 99.996 s: 0.004 s before 100.0, not below -0.005: written, and it becomes the last.
/// * 99.997 s: 0.001 s after the last: written.
#[test]
fn written_epochs_step_2_time_order_with_ttol() {
    assert_eq!(TTOL, 0.005);
    let one = |tow: f64, prn: u8| epoch(tow, vec![sat_obs(G, prn, vec![range_only(Code::L1C)])]);
    let epochs = [
        one(100.0, 1),
        one(99.99, 2),
        one(99.994, 3),
        one(99.996, 4),
        one(99.997, 5),
    ];
    let (written, _) = written_epochs(&epochs, &c1_l1());
    assert_eq!(prns(&written), [vec![1], vec![4], vec![5]]);
}

/// Source: `save_slips` and `rest_slips`, `src/convrnx.c:1000-1020`. Satellite G01 has L1 C
/// in slot 0 and L2 L in slot 1.
///
/// * Epoch 1: slot 0 has the slip bit and no phase. `save_slips` sets the flag
///   (`src/convrnx.c:1006`); `rest_slips` does not touch it, because `L[0]` is 0.0
///   (`src/convrnx.c:1015`).
/// * Epoch 2: slot 0 has a phase and no slip bit. The flag is set, so the bit is added
///   and the flag is cleared (`src/convrnx.c:1016-1017`). Slot 1 has no flag and stays
///   0.
/// * Epoch 3: the flag is cleared, so the bit is 0.
#[test]
fn written_epochs_step_3_slip_of_a_slot_without_a_phase_is_carried_once() {
    let sat = |l1: SignalObs| {
        vec![sat_obs(
            G,
            1,
            vec![l1, signal(Code::L2L, Some(2e7), Some(5.0), 0)],
        )]
    };
    let epochs = [
        epoch(100.0, sat(signal(Code::L1C, Some(2e7), None, 1))),
        epoch(101.0, sat(signal(Code::L1C, Some(2e7), Some(1e8), 0))),
        epoch(102.0, sat(signal(Code::L1C, Some(2e7), Some(1e8), 0))),
    ];
    let (written, _) = written_epochs(&epochs, &c1_l1());
    let lli = |epoch: usize, slot: usize| {
        written[epoch].satellites[0].slots[slot]
            .as_ref()
            .map(|s| s.lli)
    };
    assert_eq!(written.len(), 3);
    assert_eq!(lli(0, 0), Some(1));
    assert_eq!(lli(1, 0), Some(1));
    assert_eq!(lli(1, 1), Some(0));
    assert_eq!(lli(2, 0), Some(0));
}

/// Source: `src/convrnx.c:1015`: a phase of 0.0 does not restore the flag, so a
/// `Some(0.0)` phase is as no phase. Epoch 1 sets the flag, epoch 2 has the phase 0.0
/// (LLI stays 0), epoch 3 has a phase (LLI 1).
#[test]
fn written_epochs_step_3_a_zero_phase_does_not_restore_the_slip() {
    let one = |tow: f64, phase: Option<f64>, lli: u8| {
        epoch(
            tow,
            vec![sat_obs(
                G,
                1,
                vec![signal(Code::L1C, Some(2e7), phase, lli)],
            )],
        )
    };
    let epochs = [
        one(100.0, None, 1),
        one(101.0, Some(0.0), 0),
        one(102.0, Some(7.0), 0),
    ];
    let (written, _) = written_epochs(&epochs, &c1_l1());
    let lli = |epoch: usize| {
        written[epoch].satellites[0].slots[0]
            .as_ref()
            .map(|s| s.lli)
    };
    assert_eq!(lli(1), Some(0));
    assert_eq!(lli(2), Some(1));
}

/// Source: `src/convrnx.c:1005-1020`: a slot with a slip bit and a phase in the same
/// epoch sets the flag (`src/convrnx.c:1006`) and clears it at once
/// (`src/convrnx.c:1015-1017`), so the next epoch has no carried slip.
#[test]
fn written_epochs_step_3_a_slip_with_a_phase_is_not_carried() {
    let one = |tow: f64, lli: u8| {
        epoch(
            tow,
            vec![sat_obs(
                G,
                1,
                vec![signal(Code::L1C, Some(2e7), Some(9.0), lli)],
            )],
        )
    };
    let (written, _) = written_epochs(&[one(100.0, 1), one(101.0, 0)], &c1_l1());
    let lli = |epoch: usize| {
        written[epoch].satellites[0].slots[0]
            .as_ref()
            .map(|s| s.lli)
    };
    assert_eq!(lli(0), Some(1));
    assert_eq!(lli(1), Some(0));
}

/// Source: `src/convrnx.c:1051` returns before `save_slips` (`src/convrnx.c:1055`), so
/// the slip of an epoch that is dropped by the time order is not kept. Epoch 2 (99 s,
/// 1 s before epoch 1) is dropped; epoch 3 has a phase and must have no slip bit. If the
/// slips were saved before the time order, epoch 3 would get the bit.
#[test]
fn written_epochs_step_3_a_slip_of_a_skipped_epoch_is_not_kept() {
    let one = |tow: f64, phase: Option<f64>, lli: u8| {
        epoch(
            tow,
            vec![sat_obs(
                G,
                1,
                vec![signal(Code::L1C, Some(2e7), phase, lli)],
            )],
        )
    };
    let epochs = [
        one(100.0, Some(5.0), 0),
        one(99.0, None, 1),
        one(101.0, Some(5.0), 0),
    ];
    let (written, _) = written_epochs(&epochs, &c1_l1());
    assert_eq!(written.len(), 2);
    assert_eq!(
        written[1].satellites[0].slots[0].as_ref().map(|s| s.lli),
        Some(0)
    );
}

/// Source: `src/convrnx.c:1480` (version 2.11 keeps GPS, GLONASS, SBAS and Galileo) and
/// `src/rinex.c:2485` (`sys&opt->navsys`). Each made-up satellite has an L1 C signal. The
/// type `C1` takes it for every system (`src/rinex.c:2388-2391` for GPS, GLONASS, QZSS,
/// SBAS and BeiDou; the band digit of `src/rinex.c:2425-2428` for Galileo and NavIC). So
/// only the system keeps QZSS, BeiDou and NavIC out. The order of the epoch is kept.
#[test]
fn written_epochs_step_4_systems_not_in_the_file_are_not_written() {
    let l1c = || vec![range_only(Code::L1C)];
    let epoch1 = epoch(
        100.0,
        vec![
            sat_obs(J, 193, l1c()),
            sat_obs(G, 7, l1c()),
            sat_obs(C, 1, l1c()),
            sat_obs(R, 3, l1c()),
            sat_obs(I, 2, l1c()),
            sat_obs(E, 4, l1c()),
            sat_obs(S, 120, l1c()),
        ],
    );
    let (written, _) = written_epochs(&[epoch1], &c1_l1());
    let systems: Vec<System> = written[0]
        .satellites
        .iter()
        .map(|s| s.satellite.system())
        .collect();
    assert_eq!(systems, [G, R, E, S]);
    assert_eq!(prns(&written), [vec![7, 3, 4, 120]]);
}

/// Source: `src/rinex.c:2499-2502`: a satellite with no header type that has a slot is
/// dropped. The types are `C1` and `L1`. G02 has only L5 Q (band 5), so no type takes it.
/// An epoch of only such satellites is not written (`src/rinex.c:2505`).
#[test]
fn written_epochs_step_4_and_5_a_satellite_that_no_type_takes() {
    let epochs = [
        epoch(
            100.0,
            vec![
                sat_obs(G, 1, vec![range_only(Code::L1C)]),
                sat_obs(G, 2, vec![range_only(Code::L5Q)]),
            ],
        ),
        epoch(101.0, vec![sat_obs(G, 2, vec![range_only(Code::L5Q)])]),
    ];
    let (written, _) = written_epochs(&epochs, &c1_l1());
    assert_eq!(prns(&written), [vec![1]]);
}

/// Source: `src/convrnx.c:1055` runs `save_slips` before the output, and
/// `src/rinex.c:2505` returns without a flag change, so the flags of an epoch that is not
/// written stay. G05 has only L5 Q in epoch 1 (the types `C1` and `L1` take nothing, no
/// epoch is written) with the slip bit and no phase. In epoch 2 G05 has L1 C and L5 Q with
/// phases: the flag of slot 2 is restored there.
#[test]
fn written_epochs_step_5_the_flags_of_an_epoch_that_is_not_written_stay() {
    let epochs = [
        epoch(
            100.0,
            vec![sat_obs(G, 5, vec![signal(Code::L5Q, Some(2e7), None, 1)])],
        ),
        epoch(
            101.0,
            vec![sat_obs(
                G,
                5,
                vec![
                    signal(Code::L1C, Some(2e7), Some(3.0), 0),
                    signal(Code::L5Q, Some(2e7), Some(4.0), 0),
                ],
            )],
        ),
    ];
    let (written, _) = written_epochs(&epochs, &c1_l1());
    assert_eq!(written.len(), 1);
    let slots = &written[0].satellites[0].slots;
    assert_eq!(slots[2].as_ref().map(|s| s.lli), Some(1));
    assert_eq!(slots[0].as_ref().map(|s| s.lli), Some(0));
}

/// Source: `src/rinex.c:2483`: the loop stops when `ns` reaches `MAXOBS` (96), and a
/// satellite that is skipped does not count. The epoch has a QZSS satellite first (not in
/// the file), then 32 GPS, 27 GLONASS, 36 Galileo and 2 SBAS satellites: 97 that C keeps.
/// The 96 first of them are written, the last (SBAS 121) is not.
#[test]
fn written_epochs_step_4_stops_at_maxobs() {
    assert_eq!(MAXOBS, 96);
    let l1c = || vec![range_only(Code::L1C)];
    let mut satellites = vec![sat_obs(J, 193, l1c())];
    satellites.extend((1..=32).map(|prn| sat_obs(G, prn, l1c())));
    satellites.extend((1..=27).map(|prn| sat_obs(R, prn, l1c())));
    satellites.extend((1..=36).map(|prn| sat_obs(E, prn, l1c())));
    satellites.extend([sat_obs(S, 120, l1c()), sat_obs(S, 121, l1c())]);
    assert_eq!(satellites.len(), 98);
    let (written, _) = written_epochs(&[epoch(100.0, satellites)], &c1_l1());
    let kept = &written[0].satellites;
    assert_eq!(kept.len(), 96);
    assert_eq!(kept[0].satellite, satellite(G, 1));
    assert_eq!(kept[95].satellite, satellite(S, 120));
}

/// Source: `sig_idx`, `src/rcv/ublox.c:299`: GPS L5 I and L5 Q share slot 2. The count K1
/// is the number of satellites with a shared slot, over all given epochs, also those that
/// are dropped.
#[test]
fn written_epochs_counts_the_shared_slots() {
    let shared = || {
        sat_obs(
            G,
            1,
            vec![
                range_only(Code::L1C),
                range_only(Code::L5I),
                range_only(Code::L5Q),
            ],
        )
    };
    let epochs = [
        epoch(100.0, vec![shared()]),
        epoch(99.0, vec![shared()]),
        epoch(101.0, vec![sat_obs(G, 2, vec![range_only(Code::L1C)])]),
    ];
    let (written, count) = written_epochs(&epochs, &c1_l1());
    assert_eq!(count, 2);
    assert_eq!(written.len(), 2);
    // The later signal of the shared slot is the one that is kept (slot 2).
    assert_eq!(
        written[0].satellites[0].slots[2].as_ref().map(|s| s.code),
        Some(Code::L5Q)
    );
}

// ---------------------------------------------------------------------------------
// print_bound
// ---------------------------------------------------------------------------------

/// Source: D12 of the record of RR-29 (comment 19248): the bound of a printed value is
/// `0.51 u` with `u` the last printed digit: 0.001 for `%14.3f` (`src/rinex.c:2363`) and
/// 1e-7 s for `%010.7f` (`src/rinex.c:2513`). The expected values are the literals
/// written here, with the same bits on every platform.
#[test]
fn print_bound_is_a_fixed_multiple_of_the_last_digit() {
    assert_eq!(print_bound(VALUE_DECIMALS), 0.51 * 0.001);
    assert_eq!(print_bound(SECOND_DECIMALS), 0.51 * 1e-7);
}

// ---------------------------------------------------------------------------------
// decode_ubx_log
// ---------------------------------------------------------------------------------

/// A UBX frame of class 0x02 (RXM) with the given id and payload.
fn rxm_frame(id: u8, payload: Vec<u8>) -> Vec<u8> {
    rtklib2_formats::ubx::Frame::new(0x02, id, payload)
        .expect("a valid made-up frame")
        .to_bytes()
}

/// A RAWX payload with no measurement: time of week, week, leap seconds 18, no
/// measurement, no status, version 1, 2 reserved bytes (3.17.6 of UBX-22008968).
fn rawx_payload(tow: f64, week: u16) -> Vec<u8> {
    let mut payload = tow.to_le_bytes().to_vec();
    payload.extend(week.to_le_bytes());
    payload.extend([18, 0, 0, 1, 0, 0]);
    payload
}

/// Source for the layout: 3.17.6 (RAWX) and 3.17.9.1 (SFRBX). The log has bytes that are
/// no frame, a GLONASS SFRBX with 0 words before the first epoch (a decoder error, as C
/// returns -1 for fewer than 4 words, `src/rcv/ublox.c:1119-1122`; `decode_ubx_log` skips
/// it, so no navigation event and none before the first epoch), a RAWX of week 0 (no
/// epoch), a frame with a bad checksum (skipped) and two RAWX with no measurement (two
/// epochs, no satellite, in log order).
#[test]
fn decode_ubx_log_keeps_the_epochs_in_log_order() {
    let mut log = vec![0x00, 0xb5, 0x01];
    log.extend(rxm_frame(0x13, vec![6, 1, 0, 8, 0, 0, 2, 0]));
    log.extend(rxm_frame(0x15, rawx_payload(100.0, 0)));
    let mut bad = rxm_frame(0x15, rawx_payload(50.0, 2000));
    let last = bad.len() - 1;
    bad[last] ^= 0xff;
    log.extend(bad);
    log.extend(rxm_frame(0x15, rawx_payload(100.0, 2000)));
    log.extend(rxm_frame(0x15, rawx_payload(101.0, 2000)));
    let decoded = decode_ubx_log(&log);
    assert!(decoded.nav.is_empty());
    assert_eq!(decoded.nav_before_first_epoch, 0);
    let times: Vec<(i32, f64)> = decoded
        .epochs
        .iter()
        .map(|epoch| epoch.time.to_gps_week())
        .collect();
    assert_eq!(times, [(2000, 100.0), (2000, 101.0)]);
    assert!(
        decoded
            .epochs
            .iter()
            .all(|epoch| epoch.satellites.is_empty())
    );
}

/// The 240 data bits of one GPS LNAV subframe, as the layout of IS-GPS-200 (and of C
/// `decode_frame_eph`, `src/rcvraw.c:1023-1067`) numbers them: a field is given by the
/// word (1 to 10) and the first bit (1 to 24) inside the word.
struct SubframeBits([bool; 240]);

impl SubframeBits {
    /// A subframe with its handover word: the 17-bit truncated time of week count in
    /// bits 1 to 17 of word 2 and the subframe id in bits 20 to 22 (`src/rcvraw.c:1024-1025`).
    fn new(tow_count: u32, id: u32) -> SubframeBits {
        let mut bits = SubframeBits([false; 240]);
        bits.put(2, 1, 17, tow_count);
        bits.put(2, 20, 3, id);
        bits
    }

    fn put(&mut self, word: usize, first: usize, width: usize, value: u32) {
        let start = (word - 1) * 24 + first - 1;
        for k in 0..width {
            self.0[start + k] = (value >> (width - 1 - k)) & 1 == 1;
        }
    }

    /// The 10 words of an SFRBX message: the 24 data bits in bits 6 to 29 and 6 parity
    /// bits of 0 (the decoder does not check them, `src/rcv/ublox.c:892-924`).
    fn words(&self) -> [u32; 10] {
        let mut words = [0; 10];
        for (n, word) in words.iter_mut().enumerate() {
            let data = self.0[n * 24..(n + 1) * 24]
                .iter()
                .fold(0_u32, |acc, bit| (acc << 1) | u32::from(*bit));
            *word = data << 6;
        }
        words
    }
}

/// The SFRBX frame of a GPS satellite (3.17.9.1 of UBX-22008968): `gnssId` 0, the
/// `svId`, `sigId` 0, `freqId` 0, 10 words, `chn` 7, version 2, one reserved byte, then
/// the words (little-endian).
fn sfrbx_gps_frame(sv_id: u8, words: [u32; 10]) -> Vec<u8> {
    let mut payload = vec![0, sv_id, 0, 0, 10, 7, 2, 0];
    for word in words {
        payload.extend(word.to_le_bytes());
    }
    rxm_frame(0x13, payload)
}

/// The three subframes of an ephemeris with the made-up integers that the test below
/// lists: the time of week count 1000 (6000 s), the week bits 976, the IODC of
/// `iodc_high` in its two top bits and `iode` in its low byte, `toc` and `toe` raw 1000
/// (16000 s). All other fields are 0.
fn ephemeris_frames(sv_id: u8, iode: u32, iodc_high: u32) -> Vec<u8> {
    let mut sf1 = SubframeBits::new(1000, 1);
    sf1.put(3, 1, 10, 976);
    sf1.put(3, 23, 2, iodc_high);
    sf1.put(8, 1, 8, iode);
    sf1.put(8, 9, 16, 1000);
    let mut sf2 = SubframeBits::new(1001, 2);
    sf2.put(3, 1, 8, iode);
    sf2.put(10, 1, 16, 1000);
    let mut sf3 = SubframeBits::new(1002, 3);
    sf3.put(10, 1, 8, iode);
    let mut bytes = sfrbx_gps_frame(sv_id, sf1.words());
    bytes.extend(sfrbx_gps_frame(sv_id, sf2.words()));
    bytes.extend(sfrbx_gps_frame(sv_id, sf3.words()));
    bytes
}

/// The ionosphere page (subframe 4, page SV id 56, data id 2): alpha 0 is the raw
/// `alpha0` in bits 9 to 16 of word 3 and beta 0 is the raw `beta0` in bits 17 to 24 of
/// word 4 (`src/rcvraw.c:1224-1232`).
fn ion_frame(sv_id: u8, alpha0: u32, beta0: u32) -> Vec<u8> {
    let mut page = SubframeBits::new(1003, 4);
    page.put(3, 1, 2, 2);
    page.put(3, 3, 6, 56);
    page.put(3, 9, 8, alpha0);
    page.put(4, 17, 8, beta0);
    sfrbx_gps_frame(sv_id, page.words())
}

/// Notes 1 and 2 of the review of stage 2 (RR-29, comment 19278).
///
/// Note 1: GPS subframes come before the first RAWX. In C, `raw.time` of the conversion
/// pass starts as `str->tstart` (`src/convrnx.c:322`, `src/convrnx.c:1357`; `tstart` is
/// the time of the first message that has a time, `src/convrnx.c:298-300`), the time of
/// the first epoch. But `raw.time` never enters a C GPS ephemeris: `decode_eph` and
/// `decode_frame_eph` do not read it (`src/rcv/ublox.c:855-872`,
/// `src/rcvraw.c:1015-1092`; only `adj_utcweek` of the UTC values does,
/// `src/rcv/ublox.c:880`). The C week comes from the computer clock. The Rust decoder has
/// no clock, so the time of the first epoch is its stand-in (`full_week` in
/// `src/navmsg/gps_lnav.rs`). So the decoder here must keep the early frames and use the
/// time of the first epoch for them, not the time of a later epoch, and not drop them.
///
/// Note 2: C sets the week of an ephemeris with `adjgpsweek` and the clock of the
/// computer (`src/rcvraw.c:1084`, `src/rtkcmn.c:2029-2035`), and the Rust decoder uses
/// the time of the epoch. The same formula, `week + (w - week + 1) / 1024 * 1024` with C
/// integer division, gives the full week; the two agree only when the clock and the
/// epoch are in the same window of 1024 weeks (section 10 of
/// `testdata/reference/commands.txt` gives the window of the real run). Without a clock
/// the test asserts what the formula gives for the time of the epoch: the week bits 976
/// with `w` = 2000 give 976 + (2000 - 976 + 1) / 1024 * 1024 = 976 + 1024 = 2000, and with
/// `w` = 3100 they give 976 + (3100 - 976 + 1) / 1024 * 1024 = 976 + 2048 = 3024. So the
/// first group of frames (before the first epoch, week 2000) must give week 2000, and the
/// second group (after the epoch of week 3100) week 3024.
///
/// The events: group 1 has IODE 49 and IODC 0x131 (305: the high bits 1, low byte 49)
/// for G05 and an ionosphere page; group 2 has IODE 50 and IODC 50. `ttr` is the time of
/// week count 1000 times 6 s = 6000 s, `toe` and `toc` are 1000 times 16 s = 16000 s,
/// in the week of the event (16000 is within half a week of 6000, so the week does not
/// move, `src/rcvraw.c:1086-1087`).
///
/// M2: the log has two ionosphere pages, one before the first epoch and one at the end,
/// with other values. C prints the last GPS ION (`decode_ionutc` overwrites,
/// `src/rcv/ublox.c:886`, and the header is written again at the close of the files,
/// `src/convrnx.c:1426`), so `last_klobuchar` must give the second page, not the first.
#[test]
fn decode_ubx_log_decodes_gps_subframes_before_the_first_epoch() {
    let mut log = ephemeris_frames(5, 49, 1);
    log.extend(ion_frame(5, 8, 3));
    log.extend(rxm_frame(0x15, rawx_payload(100.0, 2000)));
    log.extend(rxm_frame(0x15, rawx_payload(200.0, 3100)));
    log.extend(ephemeris_frames(5, 50, 0));
    log.extend(ion_frame(5, 16, 5));
    let decoded = decode_ubx_log(&log);
    // the ephemeris and the ionosphere page before the first epoch are the first two
    // events
    assert_eq!(decoded.nav_before_first_epoch, 2);
    let events = decoded.gps_ephemerides();
    assert_eq!(events.len(), 2);
    let expected = [(49, 305, 2000), (50, 50, 3024)];
    for (eph, (iode, iodc, week)) in events.iter().zip(expected) {
        assert_eq!(eph.satellite, satellite(System::Gps, 5));
        assert_eq!((eph.iode, eph.iodc, eph.week), (iode, iodc, week));
        assert_eq!(eph.toes, 16000.0);
        assert_eq!(eph.ttr.to_gps_week(), (week, 6000.0));
        assert_eq!(eph.toe.to_gps_week(), (week, 16000.0));
        assert_eq!(eph.toc.to_gps_week(), (week, 16000.0));
        assert_eq!(eph.svh, 0);
    }
    // The ionosphere pages: alpha 0 is the raw times 2^-30 and beta 0 is the raw times
    // 2^11 (`src/rcvraw.c:1225` and `src/rcvraw.c:1229`), the other values are 0. Page 1:
    // 8 * 2^-30 = 2^-27 and 3 * 2^11 = 6144. Page 2: 16 * 2^-30 = 2^-26 and
    // 5 * 2^11 = 10240.
    let pages: Vec<_> = decoded
        .nav
        .iter()
        .filter_map(|event| match event {
            NavEvent::Klobuchar(klobuchar) => Some(klobuchar),
            _ => None,
        })
        .collect();
    assert_eq!(pages.len(), 2);
    assert_eq!(pages[0].alpha, [2.0_f64.powi(-27), 0.0, 0.0, 0.0]);
    assert_eq!(pages[0].beta, [6144.0, 0.0, 0.0, 0.0]);
    let last = decoded.last_klobuchar().expect("a Klobuchar event");
    assert_eq!(last.alpha, [2.0_f64.powi(-26), 0.0, 0.0, 0.0]);
    assert_eq!(last.beta, [10240.0, 0.0, 0.0, 0.0]);
}

// ---------------------------------------------------------------------------------
// parse_obs_211
// ---------------------------------------------------------------------------------

/// A header line: the text in columns 1 to 60 and the label from column 61
/// (`%-60s%-20s`, `src/rinex.c:2354`).
fn header(content: &str, label: &str) -> String {
    format!("{content:<60}{label}\n")
}

/// An observation field: `%14.3f` text right aligned in 14 columns, the LLI and the
/// deviation column (template (b), `src/rinex.c:2357-2372`).
fn field(value: &str, lli: char, deviation: char) -> String {
    format!("{value:>14}{lli}{deviation}")
}

/// The header of the made-up file: a line that the parser ignores, then 10 types on two
/// lines (`%6d` and `%6s`, 9 per line, `src/rinex.c:2099-2110`), then the end.
fn made_up_header() -> String {
    let mut text = header(
        "     2.11           OBSERVATION DATA    M",
        "RINEX VERSION / TYPE",
    );
    text += &header(
        "    10    C1    L1    D1    S1    C2    L2    D2    S2    P2",
        "# / TYPES OF OBSERV",
    );
    text += &header("          L5", "# / TYPES OF OBSERV");
    text += &header("", "END OF HEADER");
    text
}

/// The made-up epoch of 13 satellites (template (a): 12 codes on the first line, 1 on the
/// next, which starts with 32 blanks, `src/rinex.c:2513-2518`) and one more epoch of
/// 1 satellite. Each satellite has 2 data lines for the 10 types (template (b)).
fn made_up_file() -> String {
    let mut text = made_up_header();
    text += " 21 03 04 05 06 07.5000000  0 13G01G02G03G05R01R02E03E04S20G07G08G09\n";
    text += &format!("{}G10\n", " ".repeat(32));
    // G01: C1, L1 with LLI 1, D1, S1, C2 on line 1; a blank L2 with LLI 2 and D2, S2, P2,
    // L5 on line 2.
    text += &format!(
        "{}{}{}{}{}\n",
        field("21000123.456", ' ', ' '),
        field("110000000.250", '1', ' '),
        field("-1500.500", ' ', ' '),
        field("42.000", ' ', ' '),
        field("", ' ', ' '),
    );
    text += &format!(
        "{}{}{}{}{}\n",
        field("", '2', ' '),
        field("-0.500", ' ', '3'),
        field("", ' ', ' '),
        field("20999999.999", ' ', ' '),
        field("5.000", '4', ' '),
    );
    // The 12 other satellites: line 1 is short (only C1), line 2 is empty.
    for _ in 0..12 {
        text += &format!("{}\n\n", field("22000000.000", ' ', ' ').trim_end());
    }
    text += " 99 01 02 03 04 05.0000000  0  1G05\n";
    text += &format!("{}\n{}\n", " ".repeat(80), " ".repeat(80));
    text
}

fn text_of(file: &str) -> convbin::ObsText {
    parse_obs_211(file).unwrap_or_else(|error| panic!("the made-up file must parse: {error}"))
}

/// Source: templates (a) and (b) of section 10 of `testdata/reference/commands.txt`, and
/// `str2time` (`src/rtkcmn.c:1610`: a year below 80 is 20yy, else 19yy), for the file of
/// `made_up_file`. The expected values are the ones that the text above writes.
#[test]
fn parse_obs_211_reads_types_epochs_satellites_and_fields() {
    let parsed = text_of(&made_up_file());
    assert_eq!(
        parsed.types,
        ["C1", "L1", "D1", "S1", "C2", "L2", "D2", "S2", "P2", "L5"]
    );
    assert_eq!(parsed.epochs.len(), 2);

    let first = &parsed.epochs[0];
    assert_eq!(first.calendar, [2021.0, 3.0, 4.0, 5.0, 6.0, 7.5]);
    let expected: Vec<Satellite> = [
        (G, 1),
        (G, 2),
        (G, 3),
        (G, 5),
        (R, 1),
        (R, 2),
        (E, 3),
        (E, 4),
        (S, 120),
        (G, 7),
        (G, 8),
        (G, 9),
        (G, 10),
    ]
    .iter()
    .map(|(system, prn)| satellite(*system, *prn))
    .collect();
    assert_eq!(first.satellites, expected);
    assert_eq!(first.fields.len(), 13);
    assert!(first.fields.iter().all(|fields| fields.len() == 10));

    let g01 = &first.fields[0];
    let seen: Vec<(Option<f64>, Option<u8>, bool)> = g01
        .iter()
        .map(|f| (f.value, f.lli, f.deviation_blank))
        .collect();
    assert_eq!(
        seen,
        [
            (Some(21000123.456), None, true),
            (Some(110000000.25), Some(1), true),
            (Some(-1500.5), None, true),
            (Some(42.0), None, true),
            (None, None, true),
            (None, Some(2), true),
            (Some(-0.5), None, false),
            (None, None, true),
            (Some(20999999.999), None, true),
            (Some(5.0), Some(4), true),
        ]
    );

    // A short line and an empty line give blank fields.
    let g02 = &first.fields[1];
    assert_eq!(g02[0].value, Some(22000000.0));
    assert!(
        g02[1..]
            .iter()
            .all(|f| f.value.is_none() && f.lli.is_none())
    );
    assert!(g02.iter().all(|f| f.deviation_blank));

    let second = &parsed.epochs[1];
    assert_eq!(second.calendar, [1999.0, 1.0, 2.0, 3.0, 4.0, 5.0]);
    assert_eq!(second.satellites, [satellite(G, 5)]);
}

/// A CR before each LF is removed (the plan: one CR at the end of a line).
#[test]
fn parse_obs_211_accepts_crlf_line_ends() {
    let crlf = made_up_file().replace('\n', "\r\n");
    let parsed = text_of(&crlf);
    assert_eq!(parsed.epochs.len(), 2);
    assert_eq!(parsed.types.len(), 10);
}

/// A file with no epoch is a valid file.
#[test]
fn parse_obs_211_accepts_a_file_with_no_epoch() {
    let parsed = text_of(&made_up_header());
    assert!(parsed.epochs.is_empty());
}

fn error_of(text: &str) -> String {
    match parse_obs_211(text) {
        Ok(_) => panic!("the made-up text must not parse"),
        Err(error) => error,
    }
}

/// The text of `made_up_file` with one change; the change must match exactly once.
fn changed(old: &str, new: &str) -> String {
    let file = made_up_file();
    assert_eq!(file.matches(old).count(), 1, "the change must match once");
    file.replacen(old, new, 1)
}

/// Checks that the text fails with the rule `rule` and ends with the fixed reason
/// `reason` of the check. The reason text proves that the case reaches the check that
/// it names and does not fail an earlier one.
#[track_caller]
fn assert_rule(text: &str, rule: &str, reason: &str) {
    check_rule(&error_of(text), rule, reason);
}

/// The check of `assert_rule` for an error text that is already there: the one owner for
/// the parser of the 2.11 file and the parser of the 3.04 file.
#[track_caller]
fn check_rule(error: &str, rule: &str, reason: &str) {
    assert!(
        error.starts_with(&format!("{rule} line ")),
        "expected {rule}, got {error}"
    );
    assert!(
        error.ends_with(reason),
        "expected the reason {reason:?}, got {error}"
    );
}

const V1_BYTE: &str = "byte outside 0x20 to 0x7E, LF and CR LF";
const V1_LF: &str = "the text does not end with LF";

/// Rule V1: a byte outside the printable range (a tab), a CR that is not before an LF,
/// and a text that does not end with LF.
#[test]
fn parse_obs_211_v1_bytes_and_line_ends() {
    assert_rule(&changed("21 03", "21\t03"), "V1", V1_BYTE);
    assert_rule(&changed("G10\n", "G10\r"), "V1", V1_BYTE);
    let file = made_up_file();
    assert_rule(file.trim_end_matches('\n'), "V1", V1_LF);
}

/// Rule V2: the type list. No list, a count that is not a number, a count that is not
/// the listed number, a continuation line that has a count, and a type with a blank
/// inside.
#[test]
fn parse_obs_211_v2_type_list() {
    let no_list = header("", "END OF HEADER");
    assert_rule(&no_list, "V2", "no type list before the end of the header");
    assert_rule(
        &changed("    10    C1", "    1x    C1"),
        "V2",
        "the type count is not a number",
    );
    let wrong_count = "the type count is 0 or not the listed number";
    assert_rule(&changed("    10    C1", "    11    C1"), "V2", wrong_count);
    assert_rule(
        &changed("    10    C1", "     9    C1"),
        "V2",
        "more types than the count",
    );
    assert_rule(
        &changed("          L5", "     3    L5"),
        "V2",
        "a continuation line has a count",
    );
    // The type `L 1`: a blank inside a type.
    assert_rule(
        &changed("    C1    L1", "    C1   L 1"),
        "V2",
        "a type has a blank inside",
    );
}

/// Rule V3: no line `END OF HEADER`.
#[test]
fn parse_obs_211_v3_end_of_header() {
    assert_rule(
        &changed("END OF HEADER", "END OF HEADEX"),
        "V3",
        "no END OF HEADER",
    );
}

/// Rule V4: the epoch line. A separator that is not blank, a time field that is not 2
/// digits, a second that is not `dd.ddddddd`, a time that is no calendar time, a line
/// with fewer than 32 columns (the length check before the fields), and a count that is
/// not a number.
#[test]
fn parse_obs_211_v4_epoch_line() {
    assert_rule(
        &changed(" 21 03 04 05 06 07.5", " 21-03 04 05 06 07.5"),
        "V4",
        "a separator column is not blank",
    );
    assert_rule(
        &changed(" 21 03 04 05 06 07.5", " 2x 03 04 05 06 07.5"),
        "V4",
        "a date or time field is not 2 digits",
    );
    let bad_second = "the second is not dd.ddddddd";
    assert_rule(&changed("07.5000000", "07.500000x"), "V4", bad_second);
    assert_rule(&changed("07.5000000", "7.50000000"), "V4", bad_second);
    assert_rule(
        &changed(" 21 03 04", " 21 13 04"),
        "V4",
        "the time is not a calendar time",
    );
    let bad_count = "the satellite count is not a number";
    // The count columns hold the start of the first code: not a number.
    assert_rule(
        &changed("05 06 07.5000000  0 13", "05 06 07.5000000  0"),
        "V4",
        bad_count,
    );
    assert_rule(&changed("  0 13G01", "  0 xxG01"), "V4", bad_count);
    let short = "the epoch line is short";
    // A line of 26 columns: the length check, not the count check.
    assert_rule(
        &changed(
            " 99 01 02 03 04 05.0000000  0  1G05\n",
            " 99 01 02 03 04 05.0000000\n",
        ),
        "V4",
        short,
    );
}

/// Rule V5: the event flag must be 0 (`src/rinex.c:2514`).
#[test]
fn parse_obs_211_v5_event_flag() {
    assert_rule(
        &changed("5000000  0 13", "5000000  1 13"),
        "V5",
        "the event flag is not 0",
    );
}

/// Rule V6: the satellite codes. A count of 0, a count that is not the number of codes,
/// a code that is not a satellite, a continuation line that does not start with blanks,
/// a continuation line with fewer than 32 columns, and a file that ends inside the
/// codes.
#[test]
fn parse_obs_211_v6_satellite_codes() {
    assert_rule(
        &changed("  0 13G01", "  0  0G01"),
        "V6",
        "the satellite count is 0",
    );
    let other_number = "a code line has another number of codes";
    assert_rule(&changed("  0 13G01", "  0 11G01"), "V6", other_number);
    assert_rule(&changed("  0 13G01", "  0 14G01"), "V6", other_number);
    let not_satellite = "a satellite code is not a satellite";
    assert_rule(&changed("G01G02", "X01G02"), "V6", not_satellite);
    assert_rule(&changed("G01G02", "G1 G02"), "V6", not_satellite);
    assert_rule(&changed("G01G02", "G00G02"), "V6", not_satellite);
    assert_rule(
        &changed(
            &format!("{}G10", " ".repeat(32)),
            &format!("{}G10", " ".repeat(31) + "x"),
        ),
        "V6",
        "a continuation line does not start with blanks",
    );
    // A continuation line of 3 columns: the length check before the blank check.
    assert_rule(
        &changed(&format!("{}G10", " ".repeat(32)), "G10"),
        "V6",
        "a code line is short",
    );
    // The text ends after the first code line of an epoch with 13 codes.
    let mut short = made_up_header();
    short += " 21 03 04 05 06 07.5000000  0 13G01G02G03G05R01R02E03E04S20G07G08G09\n";
    assert_rule(&short, "V6", "the file ends inside the satellite codes");
}

/// Rule V7: the data lines. A value that does not parse, a value with 2 or 4 decimals
/// (the 3-decimal check; the blank case is rejected earlier as no digits), an LLI
/// character that is no digit from 1 to 7, a deviation character that is no digit from 1
/// to 9 or a blank, a line that is too long, and a file that ends inside the data lines.
#[test]
fn parse_obs_211_v7_data_lines() {
    let bad_field = "a field is not a value, an LLI and a deviation";
    assert_rule(&changed("21000123.456", "2100012x.456"), "V7", bad_field);
    // 2 and 4 decimals: the digits are fine, the number of decimals is not 3.
    assert_rule(&changed("21000123.456", " 21000123.45"), "V7", bad_field);
    assert_rule(&changed("21000123.456", "2100012.3456"), "V7", bad_field);
    // A blank inside the fraction: not digits.
    assert_rule(&changed("21000123.456", "21000123.45 "), "V7", bad_field);
    assert_rule(&changed("110000000.250", "110000000.25 "), "V7", bad_field);
    assert_rule(
        &changed("110000000.2501", "110000000.2509"),
        "V7",
        bad_field,
    );
    assert_rule(
        &changed("110000000.2501", "110000000.2500"),
        "V7",
        bad_field,
    );
    assert_rule(&changed("-0.500 3", "-0.500 x"), "V7", bad_field);
    assert_rule(&changed("-0.500 3", "-0.500 0"), "V7", bad_field);
    // A data line of the second epoch with a 17th column of text in its first field.
    let too_long = changed(
        &format!("{}\n{}\n", " ".repeat(80), " ".repeat(80)),
        &format!("{}x\n{}\n", " ".repeat(80), " ".repeat(80)),
    );
    assert_rule(&too_long, "V7", "a data line is too long");
    // The file ends after the first data line of the last satellite.
    let mut cut = made_up_header();
    cut += " 99 01 02 03 04 05.0000000  0  1G05\n";
    cut += &format!("{}\n", " ".repeat(80));
    assert_rule(&cut, "V7", "the file ends inside the data lines");
}

/// The error text names the rule and a line number and holds nothing of the line (the
/// privacy rule D5 of the record).
#[test]
fn parse_obs_211_error_text_holds_no_text_of_the_line() {
    let error = error_of(&changed("21000123.456", "2100012x.456"));
    assert!(!error.contains("2100012x"));
    assert!(!error.contains("G01"));
    assert!(error.starts_with("V7 line "));
}

// ---------------------------------------------------------------------------------
// c_nav_text
// ---------------------------------------------------------------------------------

/// Source: `src/rinex.c:2598-2601`. `e` is 0 for a value below 1e-99 in magnitude, else
/// `floor(log10(|v|)+1)`. The text is `" %s.%0*.0f%s%+03.0f"`: a blank, `-` or a blank,
/// `.`, the digits `|v|/10^(e-n)` with 0 decimals and at least `n` digits, `D`, and `e`
/// with a sign and 2 digits. So a positive value has 2 blanks before the point.
#[test]
fn c_nav_text_zero_and_tiny_values() {
    // 0.0: e = 0, digits 0 / 10^-12 = 0, printed with 12 digits.
    assert_eq!(c_nav_text(0.0, NAV_DIGITS), "  .000000000000D+00");
    // 1e-100 is below 1e-99: e = 0 (`src/rinex.c:2598`), digits 1e-100 * 1e12 = 0.
    assert_eq!(c_nav_text(1e-100, NAV_DIGITS), "  .000000000000D+00");
    // The sign comes from `value<0.0` (`src/rinex.c:2600`), also for a tiny value.
    assert_eq!(c_nav_text(-1e-100, NAV_DIGITS), " -.000000000000D+00");
}

/// Source: `src/rinex.c:2598-2601`, worked by hand with n = 12.
#[test]
fn c_nav_text_twelve_digits() {
    // 12345.678: log10 = 4.09, +1 = 5.09, floor 5 = e. digits = 12345.678 / 10^-7
    // = 123456780000 (12 digits). Text `  .123456780000D+05`.
    assert_eq!(c_nav_text(12345.678, NAV_DIGITS), "  .123456780000D+05");
    // -0.0123: log10 = -1.91, +1 = -0.91, floor -1 = e. digits = 0.0123 / 10^-13
    // = 123000000000. Text ` -.123000000000D-01`.
    assert_eq!(c_nav_text(-0.0123, NAV_DIGITS), " -.123000000000D-01");
    // 100.0: log10 = 2 exactly, +1 = 3, floor 3 = e. digits = 100 / 10^-9 =
    // 100000000000. The value is 0.1 * 10^3, so the text has `.1` and `D+03`.
    assert_eq!(c_nav_text(100.0, NAV_DIGITS), "  .100000000000D+03");
}

/// Source: `src/rinex.c:2598-2601`, worked by hand with n = 4 (the ION values).
#[test]
fn c_nav_text_four_digits() {
    // 2.5e-7: log10 = -6.6, +1 = -5.6, floor -6 = e. digits = 2.5e-7 / 10^-10 = 2500.
    assert_eq!(c_nav_text(2.5e-7, ION_DIGITS), "  .2500D-06");
    // -131072: log10 = 5.117, +1 = 6.117, floor 6 = e. digits = 131072 / 10^2 =
    // 1310.72, which rounds to 1311 (the dropped part .72 is not a half).
    assert_eq!(c_nav_text(-131072.0, ION_DIGITS), " -.1311D+06");
}

/// Source: `src/rinex.c:2600` and template (e) of section 10: when the rounded digits are
/// 10^n, `%0*.0f` prints n+1 digits.
#[test]
fn c_nav_text_digits_that_round_up_to_a_power_of_ten() {
    // 0.99996: log10 = -1.7e-5, +1 = 0.99998, floor 0 = e. digits = 0.99996 / 10^-4 =
    // 9999.6, which rounds to 10000: 5 digits.
    assert_eq!(c_nav_text(0.99996, ION_DIGITS), "  .10000D+00");
    // The same with n = 12: 0.9999999999996 gives digits 999999999999.6, which rounds
    // to 10^12: 13 digits.
    assert_eq!(
        c_nav_text(0.9999999999996, NAV_DIGITS),
        "  .1000000000000D+00"
    );
}

// ---------------------------------------------------------------------------------
// parse_nav_value
// ---------------------------------------------------------------------------------

/// Source: template (e) of section 10 (`[-].<digits>D<sign><2 digits>`) and `str2num`
/// (`src/rtkcmn.c:1576-1591`: `D` is read as `E`, then `strtod`). Each expected value is
/// the decimal of the token, written as a Rust literal.
#[test]
fn parse_nav_value_reads_value_and_exponent() {
    let cases: [(&str, f64, i32); 6] = [
        (".123456789012D+05", 12345.6789012, 5),
        ("-.5000D-07", -0.5e-7, -7),
        (".000000000000D+00", 0.0, 0),
        (".1000000000000D+01", 1.0, 1),
        ("-.250000000000D+00", -0.25, 0),
        (".2500D-06", 2.5e-7, -6),
    ];
    for (token, value, exponent) in cases {
        let parsed = parse_nav_value(token).expect("a value token");
        assert_eq!(parsed.value, value);
        assert_eq!(parsed.exponent, exponent);
    }
}

/// Source: template (e): a token needs the `.`, the digits, the letter `D`, the sign and
/// exactly 2 exponent digits.
#[test]
fn parse_nav_value_rejects_other_forms() {
    for token in [
        ".5000E+01",  // the letter E, not D
        ".5000d+01",  // a small d
        "5000D+01",   // no point
        ".D+01",      // no digits
        ".5000D+1",   // one exponent digit
        ".5000D+001", // three exponent digits
        ".5000D01",   // no sign
        ".5000D+0x",  // not a digit
        ".50x0D+01",  // not a digit in the mantissa
        "--.5D+01",   // two signs
        "",
        "-",
    ] {
        assert!(parse_nav_value(token).is_none(), "token {token}");
    }
}

// ---------------------------------------------------------------------------------
// nav_value_matches
// ---------------------------------------------------------------------------------

/// Source: the rule of 19147 and D9 of 19248: `|x - p| <= 0.51 * 10^(E - n)`.
#[test]
fn nav_value_matches_uses_the_printed_exponent() {
    // E = 0, n = 12: the unit is 1e-12 and the bound 0.51e-12.
    let p = NavValue {
        value: 0.25,
        exponent: 0,
    };
    assert!(nav_value_matches(0.25 + 0.5e-12, &p, NAV_DIGITS));
    assert!(!nav_value_matches(0.25 + 0.6e-12, &p, NAV_DIGITS));
    // E = 5, n = 12: the unit is 1e-7 and the bound 0.51e-7.
    let p = NavValue {
        value: 12345.0,
        exponent: 5,
    };
    assert!(nav_value_matches(12345.0 - 0.5e-7, &p, NAV_DIGITS));
    assert!(!nav_value_matches(12345.0 + 0.6e-7, &p, NAV_DIGITS));
    // E = 6, n = 4: the unit is 100 and the bound 51.
    let p = NavValue {
        value: -131100.0,
        exponent: 6,
    };
    assert!(nav_value_matches(-131050.0, &p, ION_DIGITS));
    assert!(!nav_value_matches(-131152.0, &p, ION_DIGITS));
}

/// M1, source: `src/rinex.c:2598`: C prints zero digits only for a value below 1e-99 in
/// size, so a printed zero means the C value is 0, and the decoded value must be below
/// 1e-99 in size. Without this rule the printed zero has the exponent 0 and the bound
/// 0.51e-12 (n = 12) or 0.51e-4 (n = 4), and a value of one least significant bit of
/// `af2` (2^-55, about 2.8e-17) or of an ION alpha value (2^-30, about 9.3e-10) would
/// pass.
#[test]
fn nav_value_matches_a_printed_zero_needs_a_decoded_zero() {
    let zero = NavValue {
        value: 0.0,
        exponent: 0,
    };
    assert!(nav_value_matches(0.0, &zero, NAV_DIGITS));
    assert!(nav_value_matches(-0.0, &zero, NAV_DIGITS));
    assert!(nav_value_matches(1e-100, &zero, NAV_DIGITS));
    assert!(!nav_value_matches(2.0_f64.powi(-55), &zero, NAV_DIGITS));
    assert!(!nav_value_matches(2.0_f64.powi(-30), &zero, ION_DIGITS));
    // A printed minus zero (`-.000D+00`) is also a zero.
    let minus_zero = parse_nav_value("-.0000D+00").expect("a value token");
    assert!(nav_value_matches(0.0, &minus_zero, ION_DIGITS));
    assert!(!nav_value_matches(
        2.0_f64.powi(-30),
        &minus_zero,
        ION_DIGITS
    ));
    // A printed value that is not zero keeps the bound of the printed exponent: 5e-18 is
    // 0.5 * 10^-17, so E = -17 and the unit is 10^(-17-12) = 1e-29 and the bound 0.51e-29.
    let small = NavValue {
        value: 5e-18,
        exponent: -17,
    };
    assert!(nav_value_matches(5e-18 + 0.5e-29, &small, NAV_DIGITS));
    assert!(!nav_value_matches(5e-18 + 0.6e-29, &small, NAV_DIGITS));
}

// ---------------------------------------------------------------------------------
// ttr_value
// ---------------------------------------------------------------------------------

/// Source: `src/rinex.c:2874-2880`: `ttr` is the time of week of `eph->ttr` and the value
/// is `ttr+(week-eph->week)*604800.0`, where `week` is the week of `eph->ttr` and
/// `eph->week` the week of the record.
#[test]
fn ttr_value_adds_the_weeks_after_the_week_of_the_record() {
    let same_week = Time::from_gps_week(2000, 123.5).expect("a made-up time");
    assert_eq!(ttr_value(same_week, 2000), 123.5);
    // One week after: 100 + 1 * 604800.
    let next_week = Time::from_gps_week(2001, 100.0).expect("a made-up time");
    assert_eq!(ttr_value(next_week, 2000), 604_900.0);
    // One week before: 123.5 - 604800.
    assert_eq!(ttr_value(same_week, 2001), 123.5 - 604_800.0);
}

// ---------------------------------------------------------------------------------
// parse_nav_211
// ---------------------------------------------------------------------------------

/// Six exact values that the made-up records use: the token, its value and its
/// exponent. Each value is the decimal of its token.
const NAV_PICK: [(&str, f64, i32); 6] = [
    (".250000000000D+00", 0.25, 0),
    ("-.750000000000D+00", -0.75, 0),
    (".125000000000D+01", 1.25, 1),
    (".100000000000D+03", 100.0, 3),
    ("-.500000000000D-01", -0.05, -1),
    (".000000000000D+00", 0.0, 0),
];

/// The text of a value as `outnavf_n` prints it: a blank, then the sign or a blank, then
/// the token without its sign (`src/rinex.c:2600`).
fn nav_field_text(token: &str) -> String {
    if token.starts_with('-') {
        format!(" {token}")
    } else {
        format!("  {token}")
    }
}

/// The 8 lines of a record (template (f)): line 1 is the PRN field (`%2d`), a blank, the
/// time of clock (19 columns) and 3 values; lines 2 to 8 are 3 blanks and 4 values (line
/// 8: 2 values), each value as `nav_field_text` gives it (`src/rinex.c:2808-2893`).
fn nav_record(prn: &str, toc: &str, tokens: &[&str]) -> Vec<String> {
    assert_eq!(tokens.len(), 29);
    let mut lines = Vec::new();
    let mut tokens = tokens.iter();
    for (line, count) in [3, 4, 4, 4, 4, 4, 4, 2].into_iter().enumerate() {
        let mut text = if line == 0 {
            format!("{prn} {toc}")
        } else {
            "   ".to_string()
        };
        for token in tokens.by_ref().take(count) {
            text += &nav_field_text(token);
        }
        lines.push(text);
    }
    lines
}

/// The tokens of a made-up record: the picks, starting at `shift`.
fn nav_tokens(shift: usize) -> Vec<&'static str> {
    (0..29).map(|k| NAV_PICK[(k + shift) % 6].0).collect()
}

/// A header line of the ION kind as `out_iono_sys` writes it (`src/rinex.c:2617-2623`):
/// 2 blanks, each value as a blank and then `nav_field_text` gives it, then 10 blanks and
/// the label (`%-20s`, so trailing blanks pad it to 20 columns). The label is at column
/// 61 when every value has 4 digits, and one column later for each 5-digit value.
fn ion_line(tokens: &[&str], label: &str) -> String {
    let mut line = "  ".to_string();
    for token in tokens {
        line += " ";
        line += &nav_field_text(token);
    }
    format!("{line}{}{label:<20}", " ".repeat(10))
}

/// A header line without its LF.
fn header_line(content: &str, label: &str) -> String {
    header(content, label).trim_end_matches('\n').to_string()
}

/// The fourth alpha value has 5 digits, as `outnavf_n` prints digits that round up to
/// 10^4 (`src/rinex.c:2600`); the label then moves one column. A GPS value never needs
/// this (see `parse_nav_header`), but C can write the line.
const ALPHA_TOKENS: [&str; 4] = [".2500D-06", "-.1311D+06", ".5000D+00", ".10000D+01"];
const BETA_TOKENS: [&str; 4] = [".0000D+00", "-.2500D-01", ".7500D+02", ".1250D+01"];
/// The values and exponents of `ALPHA_TOKENS` and `BETA_TOKENS`, by hand.
const ION_EXPECTED: [(f64, i32); 8] = [
    (2.5e-7, -6),
    (-131100.0, 6),
    (0.5, 0),
    (1.0, 1),
    (0.0, 0),
    (-0.025, -1),
    (75.0, 2),
    (1.25, 1),
];

/// The lines of the made-up file: the version line, the two ION lines, the end of the
/// header, then 2 records. Record 2 has a 13-digit value as the first value of line 3.
fn made_up_nav_lines() -> Vec<String> {
    let mut lines = vec![
        header_line(
            "     2.11           N: GPS NAV DATA",
            "RINEX VERSION / TYPE",
        ),
        ion_line(&ALPHA_TOKENS, "ION ALPHA"),
        ion_line(&BETA_TOKENS, "ION BETA"),
        header_line("", "END OF HEADER"),
    ];
    lines.extend(nav_record(" 5", "21 03 04 05 06 00.0", &nav_tokens(0)));
    let mut second = nav_tokens(1);
    second[7] = ".1000000000000D+01";
    lines.extend(nav_record("12", "99 12 31 23 59 44.0", &second));
    lines
}

fn nav_text(lines: &[String]) -> String {
    lines.join("\n") + "\n"
}

/// Source: templates (e) and (f) of section 10. Two ION lines (the alpha line has a
/// 5-digit value, the beta line a zero) and two records: record 1 has the picks from 0;
/// record 2 has the picks from 1, the year 99 (19yy, `src/rtkcmn.c:1610`) and a 13-digit
/// value (value 7, the first of line 3) that moves the later columns of its line.
#[test]
fn parse_nav_211_reads_ion_lines_and_records() {
    let parsed = parse_nav_211(&nav_text(&made_up_nav_lines())).expect("a made-up file");
    assert_eq!(parsed.ion_alpha_lines, 1);
    assert_eq!(parsed.ion_beta_lines, 1);
    assert_eq!(parsed.ion.len(), 8);
    for (value, (expected, exponent)) in parsed.ion.iter().zip(ION_EXPECTED) {
        assert_eq!(value.value, expected);
        assert_eq!(value.exponent, exponent);
    }
    assert_eq!(parsed.lines_left, 0);
    assert_eq!(parsed.records.len(), 2);
    let first = &parsed.records[0];
    assert_eq!(first.prn, 5);
    assert_eq!(first.toc, [2021.0, 3.0, 4.0, 5.0, 6.0, 0.0]);
    assert_eq!(first.values.len(), 29);
    for (k, value) in first.values.iter().enumerate() {
        assert_eq!(
            (value.value, value.exponent),
            (NAV_PICK[k % 6].1, NAV_PICK[k % 6].2)
        );
    }
    let second = &parsed.records[1];
    assert_eq!(second.prn, 12);
    assert_eq!(second.toc, [1999.0, 12.0, 31.0, 23.0, 59.0, 44.0]);
    assert_eq!(second.values.len(), 29);
    for (k, value) in second.values.iter().enumerate() {
        let expected = if k == 7 {
            (1.0, 1)
        } else {
            (NAV_PICK[(k + 1) % 6].1, NAV_PICK[(k + 1) % 6].2)
        };
        assert_eq!((value.value, value.exponent), expected);
    }
}

/// Source: the record script of section 10 (N06): `lines_left` is the number of body
/// lines modulo 8. 9 body lines are 1 record and 1 line left; the extra line is not read.
/// A header with no ION line (C writes none when all 8 values are 0, `src/rinex.c:2614`)
/// and no record gives no value and no record.
#[test]
fn parse_nav_211_counts_the_lines_that_are_left() {
    let mut lines = made_up_nav_lines();
    lines.truncate(12);
    lines.push("not a record line".to_string());
    let parsed = parse_nav_211(&nav_text(&lines)).expect("a made-up file");
    assert_eq!(parsed.records.len(), 1);
    assert_eq!(parsed.lines_left, 1);

    let mut lines = made_up_nav_lines();
    lines.truncate(4);
    lines.remove(1);
    lines.remove(1);
    let parsed = parse_nav_211(&nav_text(&lines)).expect("a made-up file");
    assert_eq!(parsed.ion_alpha_lines, 0);
    assert_eq!(parsed.ion_beta_lines, 0);
    assert!(parsed.ion.is_empty());
    assert!(parsed.records.is_empty());
    assert_eq!(parsed.lines_left, 0);
}

/// Checks that the text fails with the rule and ends with the fixed reason.
#[track_caller]
fn assert_nav_rule(lines: &[String], rule: &str, reason: &str) {
    let error = match parse_nav_211(&nav_text(lines)) {
        Ok(_) => panic!("the made-up text must not parse"),
        Err(error) => error,
    };
    assert!(
        error.starts_with(&format!("{rule} line ")),
        "expected {rule}, got {error}"
    );
    assert!(
        error.ends_with(reason),
        "expected the reason {reason:?}, got {error}"
    );
}

/// The made-up lines with the line `index` replaced.
fn with_line(index: usize, text: &str) -> Vec<String> {
    let mut lines = made_up_nav_lines();
    lines[index] = text.to_string();
    lines
}

/// Index of the first line of record 1 in `made_up_nav_lines`.
const FIRST_RECORD_LINE: usize = 4;

/// Rules V1 and F2 and F3: bytes, an ION line, the end of the header.
#[test]
fn parse_nav_211_header_errors() {
    let mut tab = made_up_nav_lines();
    tab[0] = tab[0].replace("2.11", "2\t11");
    assert_nav_rule(&tab, "V1", "byte outside 0x20 to 0x7E, LF and CR LF");
    assert_nav_rule(
        &with_line(
            1,
            &ion_line(&[".2500D-06", ".5000D+00", ".1250D+01"], "ION ALPHA"),
        ),
        "F2",
        "an ION line does not hold 4 values",
    );
    let bad_beta = ion_line(
        &[".0000D+00", ".0000D+00", ".0000D+00", ".1250E+01"],
        "ION BETA",
    );
    assert_nav_rule(
        &with_line(2, &bad_beta),
        "F2",
        "an ION value does not parse",
    );
    // The label must follow exactly 10 blanks (`src/rinex.c:2623`): 9 and 11 blanks fail.
    let nine = ion_line(&ALPHA_TOKENS, "ION ALPHA").replacen("          ION", "         ION", 1);
    assert_nav_rule(
        &with_line(1, &nine),
        "F2",
        "an ION label does not follow 10 blanks",
    );
    let eleven = ion_line(&BETA_TOKENS, "ION BETA").replacen("          ION", "           ION", 1);
    assert_nav_rule(
        &with_line(2, &eleven),
        "F2",
        "an ION label does not follow 10 blanks",
    );
    assert_nav_rule(
        &with_line(3, &header_line("", "END OF HEADEX")),
        "F3",
        "no END OF HEADER",
    );
}

/// Rule F4: line 1 of a record.
#[test]
fn parse_nav_211_record_line_1_errors() {
    let tokens = nav_tokens(0);
    let with_first = |prn: &str, toc: &str| {
        let mut lines = made_up_nav_lines();
        let record = nav_record(prn, toc, &tokens);
        lines[FIRST_RECORD_LINE] = record[0].clone();
        lines
    };
    assert_nav_rule(
        &with_line(FIRST_RECORD_LINE, " 5 21 03 04"),
        "F4",
        "the first line is short",
    );
    let bad_prn = "the PRN is not a number from 1 to 99";
    assert_nav_rule(&with_first("xx", "21 03 04 05 06 00.0"), "F4", bad_prn);
    assert_nav_rule(&with_first(" 0", "21 03 04 05 06 00.0"), "F4", bad_prn);
    let mut lines = made_up_nav_lines();
    lines[FIRST_RECORD_LINE].replace_range(2..3, "x");
    assert_nav_rule(&lines, "F4", "the column after the PRN is not blank");
    assert_nav_rule(
        &with_first(" 5", "21 03 04 05 06     "),
        "F4",
        "the time of clock has not 6 fields",
    );
    assert_nav_rule(
        &with_first(" 5", "2x 03 04 05 06 00.0"),
        "F4",
        "a time field is not 2 digits",
    );
    assert_nav_rule(
        &with_first(" 5", "21 03 04 05 06 0x.0"),
        "F4",
        "the second is not dd.d",
    );
    let mut two_values = made_up_nav_lines();
    let cut = two_values[FIRST_RECORD_LINE].len() - 19;
    two_values[FIRST_RECORD_LINE].truncate(cut);
    assert_nav_rule(&two_values, "F4", "line 1 does not hold 3 values");
    let mut bad_value = made_up_nav_lines();
    bad_value[FIRST_RECORD_LINE] = bad_value[FIRST_RECORD_LINE].replacen("D+00", "E+00", 1);
    assert_nav_rule(&bad_value, "F4", "a value of line 1 does not parse");
}

/// Rule F5: lines 2 to 8 of a record.
#[test]
fn parse_nav_211_record_value_line_errors() {
    let mut indent = made_up_nav_lines();
    indent[FIRST_RECORD_LINE + 1].replace_range(2..3, "x");
    assert_nav_rule(&indent, "F5", "a value line does not start with 3 blanks");
    // M3: a line shorter than 3 columns (an empty line, and one of 2 blanks) has no room
    // for the indent; the length check also keeps the slice `line[..3]` from a panic.
    let no_indent = "a value line does not start with 3 blanks";
    let mut empty = made_up_nav_lines();
    empty[FIRST_RECORD_LINE + 2] = String::new();
    assert_nav_rule(&empty, "F5", no_indent);
    let mut two_blanks = made_up_nav_lines();
    two_blanks[FIRST_RECORD_LINE + 2] = "  ".to_string();
    assert_nav_rule(&two_blanks, "F5", no_indent);
    let other = "a value line has another number of values";
    // Line 2 with 3 values, and line 8 (2 values) with 4.
    let mut three = made_up_nav_lines();
    let cut = three[FIRST_RECORD_LINE + 1].len() - 19;
    three[FIRST_RECORD_LINE + 1].truncate(cut);
    assert_nav_rule(&three, "F5", other);
    let mut four = made_up_nav_lines();
    four[FIRST_RECORD_LINE + 7] += &nav_field_text(NAV_PICK[0].0);
    four[FIRST_RECORD_LINE + 7] += &nav_field_text(NAV_PICK[0].0);
    assert_nav_rule(&four, "F5", other);
    let mut bad = made_up_nav_lines();
    bad[FIRST_RECORD_LINE + 3] = bad[FIRST_RECORD_LINE + 3].replacen("D+00", "D+0", 1);
    assert_nav_rule(&bad, "F5", "a value does not parse");
}

/// The error text names the rule and a line number and holds nothing of the line (the
/// privacy rule D5 of the record).
#[test]
fn parse_nav_211_error_text_holds_no_text_of_the_line() {
    let mut lines = made_up_nav_lines();
    lines[FIRST_RECORD_LINE + 1] = lines[FIRST_RECORD_LINE + 1].replacen(".250000", ".25zz00", 1);
    let error = parse_nav_211(&nav_text(&lines)).err().expect("an error");
    assert!(!error.contains("25zz00"));
    assert!(error.starts_with("F5 line 6: "));
}

// ---------------------------------------------------------------------------------
// parse_gnav_211, gnav_tof_value, glonass_ephemerides (task RR-30)
// ---------------------------------------------------------------------------------

/// The 15 values of a made-up GLONASS record in the order of template (g), all exact in
/// binary and in 12 digits.
const GNAV_VALUES: [f64; GNAV_RECORD_VALUES] = [
    0.375, -0.75, 1.5, 3.0, -6.0, 12.0, 24.0, -48.0, 96.0, 0.0, 0.0625, -0.03125, 7.5, 15.0, -30.0,
];

/// The 4 lines of a GLONASS record of version 2.11 (template (g), `src/rinex.c:2957-2987`):
/// line 1 is the slot (`%2d`), a blank, the time of ephemeris (19 columns) and 3 values;
/// lines 2 to 4 are 3 blanks and 4 values. Each value is the text of `c_nav_text`.
fn gnav_record(slot: &str, toe: &str, values: &[f64]) -> Vec<String> {
    assert_eq!(values.len(), GNAV_RECORD_VALUES);
    let mut lines = Vec::new();
    let mut values = values.iter();
    for (line, count) in [3, 4, 4, 4].into_iter().enumerate() {
        let mut text = if line == 0 {
            format!("{slot} {toe}")
        } else {
            "   ".to_string()
        };
        for value in values.by_ref().take(count) {
            text += &c_nav_text(*value, NAV_DIGITS);
        }
        lines.push(text);
    }
    lines
}

/// The made-up GLONASS file: the header of `outrnxgnavh` for version 2 (the version line
/// and the end; the other lines are not read), then 2 records (`src/rinex.c:2903-2931`).
fn made_up_gnav_lines() -> Vec<String> {
    let mut lines = vec![
        header_line(
            "     2.11           GLONASS NAV DATA",
            "RINEX VERSION / TYPE",
        ),
        header_line("", "END OF HEADER"),
    ];
    lines.extend(gnav_record(" 5", "21 03 04 05 06 00.0", &GNAV_VALUES));
    let mut second = GNAV_VALUES;
    second.reverse();
    lines.extend(gnav_record("24", "26 12 05 11 45 00.0", &second));
    lines
}

/// Index of the first line of record 1 in `made_up_gnav_lines`.
const GNAV_FIRST_RECORD_LINE: usize = 2;

/// Source: template (g) and `src/rinex.c:2957-2987`: the 4 lines of a record hold 3, 4,
/// 4 and 4 values (15), line 1 starts with the slot and the time of ephemeris in UTC. The
/// values are the ones that `c_nav_text` wrote, so the number rule holds for each. The
/// extra line after the last record is not read and is counted in `lines_left`.
#[test]
fn parse_gnav_211_reads_records_of_four_lines() {
    let mut lines = made_up_gnav_lines();
    lines.push("not a record line".to_string());
    let parsed = parse_gnav_211(&nav_text(&lines)).expect("a made-up file");
    assert_eq!(parsed.records.len(), 2);
    assert_eq!(parsed.lines_left, 1);
    let first = &parsed.records[0];
    assert_eq!(first.prn, 5);
    assert_eq!(first.toc, [2021.0, 3.0, 4.0, 5.0, 6.0, 0.0]);
    let second = &parsed.records[1];
    assert_eq!(second.prn, 24);
    assert_eq!(second.toc, [2026.0, 12.0, 5.0, 11.0, 45.0, 0.0]);
    let mut reversed = GNAV_VALUES;
    reversed.reverse();
    for (record, expected) in [(first, GNAV_VALUES), (second, reversed)] {
        assert_eq!(record.values.len(), GNAV_RECORD_VALUES);
        for (value, x) in record.values.iter().zip(expected) {
            assert!(nav_value_matches(x, value, NAV_DIGITS));
        }
    }
    // no extra line: nothing is left
    let parsed = parse_gnav_211(&nav_text(&made_up_gnav_lines())).expect("a made-up file");
    assert_eq!(parsed.lines_left, 0);
    // a GPS record of 8 lines is two GLONASS records of 4 lines: the parser takes the
    // number of lines from its own table
    let mut eight = made_up_gnav_lines();
    eight.truncate(GNAV_FIRST_RECORD_LINE);
    eight.extend(nav_record(" 5", "21 03 04 05 06 00.0", &nav_tokens(0)));
    assert!(parse_gnav_211(&nav_text(&eight)).is_err());
}

/// Checks that the GLONASS text fails with the rule and ends with the fixed reason.
#[track_caller]
fn assert_gnav_rule(lines: &[String], rule: &str, reason: &str) {
    let error = match parse_gnav_211(&nav_text(lines)) {
        Ok(_) => panic!("the made-up text must not parse"),
        Err(error) => error,
    };
    assert!(
        error.starts_with(&format!("{rule} line ")),
        "expected {rule}, got {error}"
    );
    assert!(
        error.ends_with(reason),
        "expected the reason {reason:?}, got {error}"
    );
}

/// Rules F4 and F5 for the GLONASS file: a cut line 1 is too short for the time of
/// ephemeris (11 columns, the check is `len <= 22`); a value line cut by one value
/// (19 columns) keeps its 3 blanks and holds 3 values, so it fails the count and not the
/// indent check.
#[test]
fn parse_gnav_211_errors() {
    let mut short = made_up_gnav_lines();
    short[GNAV_FIRST_RECORD_LINE] = " 5 21 03 04".to_string();
    assert_gnav_rule(&short, "F4", "the first line is short");
    let mut three = made_up_gnav_lines();
    let cut = three[GNAV_FIRST_RECORD_LINE + 2].len() - 19;
    three[GNAV_FIRST_RECORD_LINE + 2].truncate(cut);
    assert_gnav_rule(&three, "F5", "a value line has another number of values");
    let mut no_end = made_up_gnav_lines();
    no_end[1] = header_line("", "END OF HEADEX");
    assert_gnav_rule(&no_end, "F3", "no END OF HEADER");
}

/// Source: `src/rinex.c:2950-2951`: `tof` is the time of week of the UTC time, and for
/// version 2 its remainder by 86400. Cases by hand with 18 leap seconds (`src/rtkcmn.c:172`):
/// 2026-12-05 11:30:18 GPS time is 11:30:00 UTC, 11 h 30 min of the day; 00:05:48.5 on
/// 2026-12-06 is 00:05:30.5 UTC, 5 min 30.5 s; 23:59:59 on 2026-12-03 is 23:59:41 UTC,
/// 23 h 59 min 41 s.
#[test]
fn gnav_tof_value_is_the_utc_time_of_day() {
    let at = |cal: [f64; 6]| Time::from_calendar(cal).expect("a made-up time");
    assert_eq!(
        gnav_tof_value(at([2026.0, 12.0, 5.0, 11.0, 30.0, 18.0])),
        11.0 * 3600.0 + 30.0 * 60.0
    );
    let half = at([2026.0, 12.0, 6.0, 0.0, 5.0, 48.0]) + 0.5;
    assert_eq!(gnav_tof_value(half), 5.0 * 60.0 + 30.5);
    assert_eq!(
        gnav_tof_value(at([2026.0, 12.0, 3.0, 23.0, 59.0, 59.0])),
        23.0 * 3600.0 + 59.0 * 60.0 + 41.0
    );
}

/// A made-up GLONASS ephemeris of the slot 7.
fn made_up_glonass() -> GlonassEphemeris {
    GlonassEphemeris {
        satellite: satellite(System::Glonass, 7),
        iode: 13,
        channel: -3,
        svh: 0,
        sva: Some(1),
        age: 2,
        flags: Some(3),
        toe: week_time(99, 1.0),
        tof: week_time(99, 2.0),
        position: [1.0, 2.0, 3.0],
        velocity: [4.0, 5.0, 6.0],
        acceleration: [7.0, 8.0, 9.0],
        taun: 0.5,
        gamn: 0.25,
        dtaun: Some(0.125),
    }
}

/// `glonass_ephemerides` keeps the GLONASS events in log order and skips the others (a GPS
/// event and a Klobuchar event between them).
#[test]
fn glonass_ephemerides_keeps_the_glonass_events_in_log_order() {
    let mut second = made_up_glonass();
    second.satellite = satellite(System::Glonass, 9);
    let log = convbin::UbxLog {
        epochs: Vec::new(),
        nav: vec![
            NavEvent::GlonassEphemeris(made_up_glonass()),
            NavEvent::Ephemeris(made_up_ephemeris()),
            NavEvent::Klobuchar(Klobuchar {
                alpha: [0.0; 4],
                beta: [0.0; 4],
            }),
            NavEvent::GlonassEphemeris(second.clone()),
        ],
        nav_before_first_epoch: 0,
    };
    let found = log.glonass_ephemerides();
    assert_eq!(found, [&made_up_glonass(), &second]);
    // the GPS list holds only the GPS event
    assert_eq!(log.gps_ephemerides().len(), 1);
}

// ---------------------------------------------------------------------------------
// parse_nav_304, sisa_value, galileo_ephemerides, sfrbx_premises (task RR-31), and the C and J
// records, ephemerides_of, bdt_ttr_value, qzss_fit_value (task RR-32)
// ---------------------------------------------------------------------------------

/// The 29 values of a made-up Galileo record in the order of template (h): `0.125 * (k + 1)`
/// for k = 0 to 28, all exact in binary and in 12 digits. The value 4 is negative.
fn e_values() -> Vec<f64> {
    (0..29)
        .map(|k| 0.125 * f64::from(k + 1) * if k == 4 { -1.0 } else { 1.0 })
        .collect()
}

/// A record of the 3.04 file (template (h), `src/rinex.c:2799-2893`): line 1 is the code
/// (`%-3s`), a blank, the time of clock (19 columns) and 3 values; the other lines are 4
/// blanks and the values of `per_line`. Each value is the text of `c_nav_text`.
fn nav304_record(code: &str, toc: &str, values: &[f64], per_line: &[usize]) -> Vec<String> {
    assert_eq!(values.len(), per_line.iter().sum::<usize>());
    let mut values = values.iter();
    per_line
        .iter()
        .enumerate()
        .map(|(line, count)| {
            let mut text = if line == 0 {
                format!("{code} {toc}")
            } else {
                "    ".to_string()
            };
            for value in values.by_ref().take(*count) {
                text += &c_nav_text(*value, NAV_DIGITS);
            }
            text
        })
        .collect()
}

/// The values per line of a GPS or Galileo record, and of a GLONASS or SBAS record.
const LINES_8: [usize; 8] = [3, 4, 4, 4, 4, 4, 4, 2];
const LINES_4: [usize; 4] = [3, 4, 4, 4];

/// The made-up 3.04 file: the header (the version line, a `GAL` ionosphere line that the
/// parser skips, the end), then the records G (8 lines), R (4), E (8), S (4) and E (8). The
/// second E record has a value of 13 digits as its value 7.
fn made_up_nav304_lines() -> Vec<String> {
    let mut lines = vec![
        header_line(
            "     3.04           N: GNSS NAV DATA    M: MIXED",
            "RINEX VERSION / TYPE",
        ),
        header_line("GAL    .1234D+03 .5678D-01 .9000D+00", "IONOSPHERIC CORR"),
        header_line("", "END OF HEADER"),
    ];
    let values = e_values();
    lines.extend(nav304_record(
        "G05",
        "2021 03 04 05 06 00",
        &values,
        &LINES_8,
    ));
    lines.extend(nav304_record(
        "R07",
        "2021 03 04 05 15 00",
        &values[..15],
        &LINES_4,
    ));
    lines.extend(nav304_record(
        "E05",
        "2026 12 06 07 10 00",
        &values,
        &LINES_8,
    ));
    lines.extend(nav304_record(
        "S20",
        "2026 12 06 08 00 00",
        &values[..15],
        &LINES_4,
    ));
    let mut second = values;
    second[7] = 0.999_999_999_999_9;
    lines.extend(nav304_record(
        "E36",
        "1999 12 31 23 59 44",
        &second,
        &LINES_8,
    ));
    lines
}

/// Index of the first line of the first E record in `made_up_nav304_lines`: 3 header lines,
/// then G (8 lines) and R (4 lines).
const FIRST_E_LINE: usize = 15;

/// The expected exponent of `0.125 * (k + 1)`: 0 below 1 and 1 from 1 to below 10.
fn e_exponent(value: f64) -> i32 {
    if value.abs() < 1.0 { 0 } else { 1 }
}

/// Source: template (h) and `src/rinex.c:2799-2893`. The letters of the records in file
/// order, the 2 Galileo records with their PRN, 6 time fields and 29 values with their
/// printed exponents (one negative value; one of 13 digits, which the parser reads as
/// written).
#[test]
fn parse_nav_304_reads_the_letters_and_the_galileo_records() {
    let parsed = parse_nav_304(&nav_text(&made_up_nav304_lines())).expect("a made-up file");
    assert_eq!(parsed.letters, ['G', 'R', 'E', 'S', 'E']);
    assert_eq!(parsed.galileo.len(), 2);
    let first = &parsed.galileo[0];
    assert_eq!(first.prn, 5);
    assert_eq!(first.toc, [2026.0, 12.0, 6.0, 7.0, 10.0, 0.0]);
    let second = &parsed.galileo[1];
    assert_eq!(second.prn, 36);
    assert_eq!(second.toc, [1999.0, 12.0, 31.0, 23.0, 59.0, 44.0]);
    for (record, thirteen_digits) in [(first, false), (second, true)] {
        assert_eq!(record.values.len(), 29);
        for (k, (value, x)) in record.values.iter().zip(e_values()).enumerate() {
            if thirteen_digits && k == 7 {
                // the digits round up to 10^12: `.1000000000000D+00`, read as written
                assert_eq!((value.value, value.exponent), (0.1, 0), "k {k}");
            } else {
                assert_eq!((value.value, value.exponent), (x, e_exponent(x)), "k {k}");
            }
        }
    }
}

/// Checks that the 3.04 text fails with the rule and ends with the fixed reason (as
/// `assert_nav_rule`; the reason proves that the case reaches the check that it names).
#[track_caller]
fn assert_304_rule(lines: &[String], rule: &str, reason: &str) {
    let error = match parse_nav_304(&nav_text(lines)) {
        Ok(_) => panic!("the made-up text must not parse"),
        Err(error) => error,
    };
    assert!(
        error.starts_with(&format!("{rule} line ")),
        "expected {rule}, got {error}"
    );
    assert!(
        error.ends_with(reason),
        "expected the reason {reason:?}, got {error}"
    );
}

/// The made-up 3.04 lines with the line `index` replaced.
fn with_304_line(index: usize, text: &str) -> Vec<String> {
    let mut lines = made_up_nav304_lines();
    lines[index] = text.to_string();
    lines
}

/// Rules V1 and F3 (the header parser is the one of the 2.11 files).
#[test]
fn parse_nav_304_header_errors() {
    let mut tab = made_up_nav304_lines();
    tab[0] = tab[0].replace("3.04", "3\t04");
    assert_304_rule(&tab, "V1", "byte outside 0x20 to 0x7E, LF and CR LF");
    assert_304_rule(
        &with_304_line(2, &header_line("", "END OF HEADEX")),
        "F3",
        "no END OF HEADER",
    );
}

/// Rule F6: the structure of the body.
#[test]
fn parse_nav_304_body_errors() {
    // a body that starts with a blank line
    let mut lines = made_up_nav304_lines();
    lines.insert(3, "    ".to_string());
    assert_304_rule(&lines, "F6", "a record starts with a blank line");
    // a letter outside G R E S J C I (`sat2code`, `src/rinex.c:188-202`)
    let first = made_up_nav304_lines()[3].replacen('G', "X", 1);
    assert_304_rule(
        &with_304_line(3, &first),
        "F6",
        "the first letter of a record is not G R E S J C I",
    );
    // an E record of 7 lines, and of 9 lines
    let mut seven = made_up_nav304_lines();
    seven.remove(FIRST_E_LINE + 7);
    assert_304_rule(&seven, "F6", "an E record has not 8 lines");
    let mut nine = made_up_nav304_lines();
    nine.insert(FIRST_E_LINE + 8, "    ".to_string());
    assert_304_rule(&nine, "F6", "an E record has not 8 lines");
}

/// Rule F7: line 1 of an E record. The changes keep the columns of the line where the check
/// that they name reads them.
#[test]
fn parse_nav_304_record_line_1_errors() {
    let line = made_up_nav304_lines()[FIRST_E_LINE].clone();
    assert!(line.starts_with("E05 2026 12 06 07 10 00"));
    let with = |old: &str, new: &str| {
        assert_eq!(line.matches(old).count(), 1);
        with_304_line(FIRST_E_LINE, &line.replacen(old, new, 1))
    };
    assert_304_rule(
        &with_304_line(FIRST_E_LINE, "E05 2026 12 06"),
        "F7",
        "the first line is short",
    );
    let bad_prn = "the PRN is not 2 digits from 1 to 99";
    assert_304_rule(&with("E05", "Ex5"), "F7", bad_prn);
    assert_304_rule(&with("E05", "E 5"), "F7", bad_prn);
    assert_304_rule(&with("E05", "E00"), "F7", bad_prn);
    assert_304_rule(
        &with("E05 2026", "E05x2026"),
        "F7",
        "the column after the code is not blank",
    );
    assert_304_rule(
        &with("2026 12", "  26 12"),
        "F7",
        "the year is not 4 digits",
    );
    assert_304_rule(
        &with("2026 12", "2026 1x"),
        "F7",
        "a time field is not 2 digits",
    );
    assert_304_rule(
        &with("2026 12 06 07 10 00", "2026 12 06 07 10 0."),
        "F7",
        "the second is not 2 digits",
    );
    assert_304_rule(
        &with("2026 12 06 07 10 00", "2026 12 06 07 10   "),
        "F7",
        "the time of clock has not 6 fields",
    );
    let mut two_values = made_up_nav304_lines();
    let cut = two_values[FIRST_E_LINE].len() - 19;
    two_values[FIRST_E_LINE].truncate(cut);
    assert_304_rule(&two_values, "F7", "line 1 does not hold 3 values");
    let mut bad_value = made_up_nav304_lines();
    bad_value[FIRST_E_LINE] = bad_value[FIRST_E_LINE].replacen("D+00", "E+00", 1);
    assert_304_rule(&bad_value, "F7", "a value of line 1 does not parse");
}

/// Rule F8: the value lines of an E record.
#[test]
fn parse_nav_304_record_value_line_errors() {
    let mut indent = made_up_nav304_lines();
    indent[FIRST_E_LINE + 1].replace_range(3..4, "x");
    let no_indent = "a value line does not start with 4 blanks";
    assert_304_rule(&indent, "F8", no_indent);
    let mut empty = made_up_nav304_lines();
    empty[FIRST_E_LINE + 2] = "  ".to_string();
    assert_304_rule(&empty, "F8", no_indent);
    let other = "a value line has another number of values";
    // line 2 with 3 values, and line 8 (2 values) with 3
    let mut three = made_up_nav304_lines();
    let cut = three[FIRST_E_LINE + 1].len() - 19;
    three[FIRST_E_LINE + 1].truncate(cut);
    assert_304_rule(&three, "F8", other);
    let mut long = made_up_nav304_lines();
    long[FIRST_E_LINE + 7] += &c_nav_text(0.5, NAV_DIGITS);
    assert_304_rule(&long, "F8", other);
    let mut bad = made_up_nav304_lines();
    bad[FIRST_E_LINE + 3] = bad[FIRST_E_LINE + 3].replacen("D+01", "D+1", 1);
    assert_304_rule(&bad, "F8", "a value does not parse");
}

/// The error text names the rule and a line number and holds nothing of the line (the
/// privacy rule D5 of the record of RR-29).
#[test]
fn parse_nav_304_error_text_holds_no_text_of_the_line() {
    let mut lines = made_up_nav304_lines();
    lines[FIRST_E_LINE + 1] = lines[FIRST_E_LINE + 1].replacen(".500000", ".5zz000", 1);
    let error = parse_nav_304(&nav_text(&lines)).err().expect("an error");
    assert!(!error.contains("5zz000"));
    assert!(error.starts_with("F8 line 17: "));
}

/// Source: `src/rinex.c:216-224` worked by hand: index 0 to 49 is index * 0.01 m, 50 to 74 is
/// 0.5 + (index - 50) * 0.02, 75 to 99 is 1 + (index - 75) * 0.04, 100 to 125 is
/// 2 + (index - 100) * 0.16; the others are -1.0.
#[test]
fn sisa_value_follows_the_ranges_of_c() {
    for (index, value) in [
        (0, 0.0),
        (49, 0.49),
        (50, 0.5),
        (74, 0.98),
        (75, 1.0),
        (99, 1.96),
        (100, 2.0),
        (107, 3.12),
        (125, 6.0),
    ] {
        assert!((sisa_value(index) - value).abs() < 1e-12, "index {index}");
    }
    for index in [126, 254, 255] {
        assert_eq!(sisa_value(index), -1.0);
    }
}

/// A made-up Galileo ephemeris of the PRN 7 with the IODnav `iode`.
fn made_up_galileo(iode: i32) -> Ephemeris {
    let mut eph = made_up_ephemeris();
    eph.satellite = satellite(System::Galileo, 7);
    eph.iode = iode;
    eph.group_delay = GroupDelay::Galileo {
        e1_e5a: 0.5,
        e1_e5b: 0.25,
    };
    eph
}

/// `galileo_ephemerides` keeps the Galileo events in log order and skips the others (a GPS
/// and a GLONASS event between them); `gps_ephemerides` holds only the GPS event.
#[test]
fn galileo_ephemerides_keeps_the_galileo_events_in_log_order() {
    let first = made_up_galileo(21);
    let second = made_up_galileo(22);
    let log = convbin::UbxLog {
        epochs: Vec::new(),
        nav: vec![
            NavEvent::Ephemeris(first.clone()),
            NavEvent::Ephemeris(made_up_ephemeris()),
            NavEvent::GlonassEphemeris(made_up_glonass()),
            NavEvent::Ephemeris(second.clone()),
        ],
        nav_before_first_epoch: 0,
    };
    assert_eq!(log.galileo_ephemerides(), [&first, &second]);
    assert_eq!(log.gps_ephemerides(), [&made_up_ephemeris()]);
}

/// The bytes of a UBX frame of class 0x02, id 0x13 (RXM-SFRBX) with no words for `gnss_id`
/// and `sig_id`.
fn sfrbx_frame(gnss_id: u8, sig_id: u8) -> Vec<u8> {
    let payload = vec![gnss_id, 1, sig_id, 0, 0, 0, 2, 0];
    rtklib2_formats::ubx::Frame::new(0x02, 0x13, payload)
        .expect("a frame")
        .to_bytes()
}

/// `sfrbx_premises` counts the Galileo SFRBX frames with `sigId` 3 and the TRK-SFRBX frames
/// (class 0x03, id 0x0F; `src/rcv/ublox.c:96`) and no other frame: a Galileo frame of
/// `sigId` 1, a GPS frame of `sigId` 3 and a frame of another message do not count.
#[test]
fn sfrbx_premises_counts_fnav_pages_and_trk_sfrbx_frames() {
    let mut bytes = Vec::new();
    bytes.extend(sfrbx_frame(2, 3));
    bytes.extend(sfrbx_frame(2, 1));
    bytes.extend(sfrbx_frame(0, 3));
    for id in [0x0F, 0x10] {
        bytes.extend(
            rtklib2_formats::ubx::Frame::new(0x03, id, vec![0; 13])
                .expect("a frame")
                .to_bytes(),
        );
    }
    let premises = sfrbx_premises(&bytes);
    assert_eq!(premises.fnav_pages, 1);
    assert_eq!(premises.trk_sfrbx_frames, 1);
    assert_eq!(premises.beidou_geo_utc_pages, 0);
    let none = sfrbx_premises(&sfrbx_frame(2, 1));
    assert_eq!((none.fnav_pages, none.trk_sfrbx_frames), (0, 0));
}

/// The bytes of a UBX-RXM-SFRBX frame with the words: `gnss_id`, `sv_id`, `sig_id`, and the
/// words as the 4 bytes each, little-endian (3.17.9.1).
fn sfrbx_frame_with(gnss_id: u8, sv_id: u8, sig_id: u8, words: &[u32]) -> Vec<u8> {
    let mut payload = vec![gnss_id, sv_id, sig_id, 0, words.len() as u8, 0, 2, 0];
    for word in words {
        payload.extend_from_slice(&word.to_le_bytes());
    }
    rtklib2_formats::ubx::Frame::new(0x02, 0x13, payload)
        .expect("a frame")
        .to_bytes()
}

/// The first two words of a BeiDou subframe that has the subframe id `id` and the page number
/// `page`, by hand from `decode_cnav` (`src/rcv/ublox.c:1058-1061`, `1091`): the 30 bits of a
/// word are the low bits of the `u32`, the id is the bits 15 to 17 of the subframe (bits 14, 13
/// and 12 of the first `u32`, because bit `b` of a 30-bit word is bit `29 - b` of the `u32`), and
/// the page number is the 7 bits from bit 43, which is bit 13 of the second word: bits 16 to 10
/// of the `u32`.
fn beidou_words(id: u32, page: u32, count: usize) -> Vec<u32> {
    let mut words = vec![0_u32; count];
    words[0] = id << 12;
    words[1] = page << 10;
    words
}

/// Premise B0C: `sfrbx_premises` counts the BeiDou frames of a GEO satellite with the subframe
/// 5, the page 102, on a signal that C decodes and with 10 words, and no other frame. The cases
/// that do not count: the page 101, the subframe 4, a satellite of the PRN 6 and 58 (not GEO),
/// the signals 6 and 8, 9 words, a GPS frame with the same words and a Galileo frame. The cases
/// that count: the PRN 1, 5 and 59 (`prn<=5||prn>=59`, `src/rcv/ublox.c:495`), and 11 words.
#[test]
fn sfrbx_premises_counts_the_beidou_geo_utc_pages() {
    let count = |bytes: Vec<u8>| sfrbx_premises(&bytes).beidou_geo_utc_pages;
    let utc = |sv_id, sig_id, count_of_words| {
        sfrbx_frame_with(3, sv_id, sig_id, &beidou_words(5, 102, count_of_words))
    };
    assert_eq!(count(utc(3, 0, 10)), 1);
    assert_eq!(count(utc(3, 2, 10)), 1);
    assert_eq!(count(utc(1, 0, 10)), 1);
    assert_eq!(count(utc(5, 0, 10)), 1);
    assert_eq!(count(utc(59, 0, 10)), 1);
    assert_eq!(count(utc(3, 0, 11)), 1);
    let mut two = utc(3, 0, 10);
    two.extend(utc(4, 1, 10));
    assert_eq!(count(two), 2);
    // page 101 and the subframe 4 do not count
    for words in [beidou_words(5, 101, 10), beidou_words(4, 102, 10)] {
        assert_eq!(count(sfrbx_frame_with(3, 3, 0, &words)), 0);
    }
    // a satellite that is not GEO, the signals that C does not decode, 9 words
    assert_eq!(count(utc(6, 0, 10)), 0);
    assert_eq!(count(utc(58, 0, 10)), 0);
    assert_eq!(count(utc(3, 6, 10)), 0);
    assert_eq!(count(utc(3, 8, 10)), 0);
    assert_eq!(count(utc(3, 0, 9)), 0);
    // the same words of another system
    for gnss_id in [0, 2, 5] {
        let words = beidou_words(5, 102, 10);
        assert_eq!(count(sfrbx_frame_with(gnss_id, 3, 0, &words)), 0);
    }
}

/// The lines of `made_up_nav304_cj_lines` before the first C record: 3 header lines and the G
/// record (8 lines).
const FIRST_C_LINE: usize = 11;
/// The index of the first line of the J record: after the C record (8 lines) and the R record
/// (4 lines).
const FIRST_J_LINE: usize = 23;

/// The 29 values `0.125 * (k + 1 + offset)` of a made-up record; the value 4 is negative. All
/// are exact in binary and in 12 digits, and below 10.
fn values_from(offset: i32) -> Vec<f64> {
    (0..29)
        .map(|k| 0.125 * f64::from(k + 1 + offset) * if k == 4 { -1.0 } else { 1.0 })
        .collect()
}

/// A made-up 3.04 file with the records G (8 lines), C (8), R (4), J (8), E (8), S (4) and C
/// (8): the BeiDou records have the PRN 6 and 38, the QZSS record the number 2 (the PRN 194).
fn made_up_nav304_cj_lines() -> Vec<String> {
    let mut lines = vec![
        header_line(
            "     3.04           N: GNSS NAV DATA    M: MIXED",
            "RINEX VERSION / TYPE",
        ),
        header_line("GAL    .1234D+03 .5678D-01 .9000D+00", "IONOSPHERIC CORR"),
        header_line("", "END OF HEADER"),
    ];
    for (code, toc, values, per_line) in [
        ("G05", "2026 12 06 07 10 00", values_from(0), &LINES_8[..]),
        ("C06", "2026 12 06 08 00 00", values_from(10), &LINES_8[..]),
        (
            "R07",
            "2026 12 06 09 15 00",
            values_from(0)[..15].to_vec(),
            &LINES_4[..],
        ),
        ("J02", "2026 12 06 10 00 00", values_from(20), &LINES_8[..]),
        ("E05", "2026 12 06 11 10 00", values_from(0), &LINES_8[..]),
        (
            "S20",
            "2026 12 06 12 00 00",
            values_from(0)[..15].to_vec(),
            &LINES_4[..],
        ),
        ("C38", "2026 12 06 13 00 00", values_from(30), &LINES_8[..]),
    ] {
        lines.extend(nav304_record(code, toc, &values, per_line));
    }
    lines
}

/// Source: template (h) and `src/rinex.c:2799-2894`. The letters of the records in file order,
/// the 2 BeiDou records and the 1 QZSS record with their PRN (the number of the code), 6 time
/// fields and 29 values with their printed exponents; the Galileo record is still parsed.
#[test]
fn parse_nav_304_reads_the_beidou_and_qzss_records() {
    let parsed = parse_nav_304(&nav_text(&made_up_nav304_cj_lines())).expect("a made-up file");
    assert_eq!(parsed.letters, ['G', 'C', 'R', 'J', 'E', 'S', 'C']);
    assert_eq!(parsed.galileo.len(), 1);
    assert_eq!(parsed.beidou.len(), 2);
    assert_eq!(parsed.qzss.len(), 1);
    let cases = [
        (&parsed.beidou[0], 6, [2026.0, 12.0, 6.0, 8.0, 0.0, 0.0], 10),
        (
            &parsed.beidou[1],
            38,
            [2026.0, 12.0, 6.0, 13.0, 0.0, 0.0],
            30,
        ),
        (&parsed.qzss[0], 2, [2026.0, 12.0, 6.0, 10.0, 0.0, 0.0], 20),
        (
            &parsed.galileo[0],
            5,
            [2026.0, 12.0, 6.0, 11.0, 10.0, 0.0],
            0,
        ),
    ];
    for (record, prn, toc, offset) in cases {
        assert_eq!(record.prn, prn);
        assert_eq!(record.toc, toc);
        assert_eq!(record.values.len(), 29);
        for (k, (value, x)) in record.values.iter().zip(values_from(offset)).enumerate() {
            assert_eq!((value.value, value.exponent), (x, e_exponent(x)), "k {k}");
        }
    }
}

/// Rule F6 for the C and J records: each has its own text. A C record of 7 lines and of 9
/// lines, and a J record of 7 lines, fail; the text of the E record is the old one.
#[test]
fn parse_nav_304_beidou_and_qzss_records_need_8_lines() {
    let mut seven = made_up_nav304_cj_lines();
    seven.remove(FIRST_C_LINE + 7);
    assert_304_rule(&seven, "F6", "a C record has not 8 lines");
    let mut nine = made_up_nav304_cj_lines();
    nine.insert(FIRST_C_LINE + 8, "    ".to_string());
    assert_304_rule(&nine, "F6", "a C record has not 8 lines");
    let mut seven = made_up_nav304_cj_lines();
    seven.remove(FIRST_J_LINE + 7);
    assert_304_rule(&seven, "F6", "a J record has not 8 lines");
    // a J record of 9 lines too
    let mut nine = made_up_nav304_cj_lines();
    nine.insert(FIRST_J_LINE + 8, "    ".to_string());
    assert_304_rule(&nine, "F6", "a J record has not 8 lines");
    // the errors of line 1 and of the value lines are those of the other letters
    let mut bad = made_up_nav304_cj_lines();
    bad[FIRST_C_LINE] = bad[FIRST_C_LINE].replacen("C06", "Cx6", 1);
    assert_304_rule(&bad, "F7", "the PRN is not 2 digits from 1 to 99");
    let mut bad = made_up_nav304_cj_lines();
    bad[FIRST_J_LINE + 3] = bad[FIRST_J_LINE + 3].replacen("D+01", "D+1", 1);
    assert_304_rule(&bad, "F8", "a value does not parse");
}

/// A made-up ephemeris of one system.
fn made_up_of(system: System, prn: u8, iode: i32) -> Ephemeris {
    let mut eph = made_up_ephemeris();
    eph.satellite = satellite(system, prn);
    eph.iode = iode;
    eph
}

/// `ephemerides_of` keeps the events of one system in log order and skips the others: a log of
/// BeiDou, GPS, QZSS, BeiDou gives 2 BeiDou events in order and 1 QZSS event; the GPS list is
/// the old one.
#[test]
fn ephemerides_of_keeps_the_events_of_one_system_in_log_order() {
    let first = made_up_of(System::BeiDou, 8, 1);
    let gps = made_up_of(System::Gps, 5, 2);
    let qzss = made_up_of(System::Qzss, 193, 3);
    let second = made_up_of(System::BeiDou, 9, 4);
    let log = convbin::UbxLog {
        epochs: Vec::new(),
        nav: vec![
            NavEvent::Ephemeris(first.clone()),
            NavEvent::Ephemeris(gps.clone()),
            NavEvent::Ephemeris(qzss.clone()),
            NavEvent::Ephemeris(second.clone()),
        ],
        nav_before_first_epoch: 0,
    };
    assert_eq!(log.ephemerides_of(System::BeiDou), [&first, &second]);
    assert_eq!(log.ephemerides_of(System::Qzss), [&qzss]);
    assert_eq!(log.ephemerides_of(System::Glonass).len(), 0);
    assert_eq!(log.gps_ephemerides(), [&gps]);
}

/// `bdt_ttr_value`, by hand from `src/rinex.c:2878-2880` (`time2bdt(gpst2bdt(ttr))`,
/// `src/rtkcmn.c:1747-1755` and `1948-1951`): BDT is GPS time minus 14 s, and the BDT week
/// is the GPS week minus 1356 (9492 days from 1980-01-06 to 2006-01-01, `src/rtkcmn.c:167`,
/// `169`; 9492 = 1356 * 7).
///
/// - The GPS time week 1396, 1014 s is BDT week 40, 1000 s: the value is 1000 for the week
///   40, 1000 + 604800 for the week 39 and 1000 - 604800 for the week 41.
/// - The GPS time week 1397, 19 s is BDT week 41, 5 s: for the week 40 the value is
///   5 + 604800.
/// - The GPS time week 1396, 14 s is the start of the BDT week 40: 0.
/// - The GPS time week 1396, 13 s is the last second of the BDT week 39 (604799 s): for the
///   week 40 the value is 604799 - 604800 = -1.
#[test]
fn bdt_ttr_value_is_the_time_of_week_in_bdt_with_the_weeks_of_the_record() {
    let at = |week, tow| Time::from_gps_week(week, tow).expect("a made-up time");
    assert_eq!(bdt_ttr_value(at(1396, 1014.0), 40), 1000.0);
    assert_eq!(bdt_ttr_value(at(1396, 1014.0), 39), 605_800.0);
    assert_eq!(bdt_ttr_value(at(1396, 1014.0), 41), -603_800.0);
    assert_eq!(bdt_ttr_value(at(1397, 19.0), 40), 604_805.0);
    assert_eq!(bdt_ttr_value(at(1396, 14.0), 40), 0.0);
    assert_eq!(bdt_ttr_value(at(1396, 13.0), 40), -1.0);
}

/// `qzss_fit_value`, `src/rinex.c:2886` (`fit>2?1.0:0.0`): the fit 4 h gives 1, and the fit 2 h
/// and 0 give 0.
#[test]
fn qzss_fit_value_is_one_above_two_hours() {
    assert_eq!(qzss_fit_value(4.0), 1.0);
    assert_eq!(qzss_fit_value(2.0), 0.0);
    assert_eq!(qzss_fit_value(0.0), 0.0);
}

// ---------------------------------------------------------------------------------
// The inputs of the SPP run (stage 4, rules R11a to R11h)
// ---------------------------------------------------------------------------------

/// A made-up time: the week 99 or 100 and a time of week.
fn week_time(week: i32, tow: f64) -> Time {
    Time::from_gps_week(week, tow).expect("a valid made-up time")
}

/// Whether two times differ by less than `bound` s.
fn near(first: Time, second: Time, bound: f64) -> bool {
    (first - second).abs() < bound
}

/// R11a, the tie rule. Source: `src/rinex.c:2363` prints `%14.3f`. Each case is an exact
/// half in binary (1/16 and 3/16), so the print is an exact tie. C `printf` rounds a
/// binary value to decimal correctly, and an exact tie goes to the even digit in the
/// default mode (IEEE 754-2008 clause 5.12.2 and C11 F.5): 0.0625 gives 0.062 (2 is
/// even) and 0.1875 gives 0.188 (8 is even).
#[test]
fn round_obs_value_ties_go_to_the_even_digit() {
    assert_eq!(round_obs_value(0.0625), 0.062);
    assert_eq!(round_obs_value(0.1875), 0.188);
    assert_eq!(round_obs_value(-0.0625), -0.062);
}

/// R11b. Source: `src/rinex.c:2363`: `%14.3f` of `fmod(obs,1e9)`. A value with 5
/// decimals gives 3; a value of 1e9 or more gives its remainder; the sign of the
/// remainder is the sign of the value (`fmod`).
#[test]
fn round_obs_value_keeps_three_decimals_of_the_remainder() {
    assert_eq!(round_obs_value(12.34567), 12.346);
    assert_eq!(round_obs_value(12.34549), 12.345);
    // 2.5e9 + 0.1234: `fmod` gives 5e8 + 0.1234 (the nearest double is 5e8 + 0.12339997).
    assert_eq!(round_obs_value(2_500_000_000.123_4), 500_000_000.123);
    assert_eq!(round_obs_value(-2_500_000_000.5), -500_000_000.5);
    assert_eq!(round_obs_value(0.0), 0.0);
}

/// R11c. Source: `time2epoch_n` with 7 decimals (`src/rtkcmn.c:1660-1665`: the time
/// moves to the next whole second when `1.0-t.sec` is below `0.5/pow(10.0,7)`), the
/// print `%010.7f` (`src/rinex.c:2513`) and `str2time` (`src/rtkcmn.c:1600-1613`).
#[test]
fn round_epoch_time_follows_time2epoch_n() {
    let at = |seconds: f64| Time::from_calendar([2021.0, 3.0, 4.0, 5.0, 6.0, seconds]);
    let rounded = |seconds: f64| round_epoch_time(at(seconds).expect("a made-up time"));
    // 1 - 0.99999996 = 4e-8 is below 5e-8: the next whole second.
    let up = rounded(7.99999996).expect("a time");
    assert!(near(up, at(8.0).expect("a time"), 1e-12));
    // The same at the end of a minute.
    let up = rounded(59.99999996).expect("a time");
    let next_minute = Time::from_calendar([2021.0, 3.0, 4.0, 5.0, 7.0, 0.0]);
    assert!(near(up, next_minute.expect("a time"), 1e-12));
    // 7.12345674 prints as 7.1234567 and 7.12345676 as 7.1234568.
    let down = rounded(7.12345674).expect("a time");
    assert!(near(down, at(7.1234567).expect("a time"), 1e-12));
    let up = rounded(7.12345676).expect("a time");
    assert!(near(up, at(7.1234568).expect("a time"), 1e-12));
    // A whole second stays.
    let same = rounded(7.0).expect("a time");
    assert!(near(same, at(7.0).expect("a time"), 1e-12));
}

/// The made-up ephemeris of R11d. Each of the 18 values k = 1 to 18 of the list of
/// `round_ephemeris` is `k + 0.123456789098765`.
fn made_up_ephemeris() -> Ephemeris {
    let value = |k: f64| k + 0.123456789098765;
    Ephemeris {
        satellite: satellite(System::Gps, 5),
        iode: 12,
        iodc: 34,
        sva: 2,
        svh: 0,
        week: 99,
        code: 1,
        flag: 0,
        toe: week_time(99, 1.0),
        toc: week_time(99, 10.26),
        ttr: week_time(99, 20.5),
        a: 7.0,
        e: value(8.0),
        i0: value(14.0),
        omg0: value(12.0),
        omg: value(16.0),
        m0: value(6.0),
        deln: value(5.0),
        omgd: value(17.0),
        idot: value(18.0),
        crc: value(15.0),
        crs: value(4.0),
        cuc: value(7.0),
        cus: value(9.0),
        cic: value(11.0),
        cis: value(13.0),
        toes: value(10.0),
        fit: 4.0,
        f0: value(1.0),
        f1: value(2.0),
        f2: value(3.0),
        group_delay: GroupDelay::Tgd(0.123456789098765e-7),
    }
}

/// R11d, the values. Source: `src/rinex.c:2598-2601` (`outnavf_n` with n = 12) by hand.
/// `k + 0.123456789098765` for k = 1 to 9 has the exponent 1: the digits are the value
/// times 1e11, `k12345678909.8765`, which prints as `k12345678910`, so the value read
/// back is `k.1234567891`. For k = 10 to 18 the exponent is 2: the digits are the value
/// times 1e10, `kk1234567890.98765`, which prints as `kk1234567891`, so the value read
/// back is `kk.1234567891`. No case is an exact half. `a` is the square of the 12-digit
/// `sqrt(a)` (`src/rinex.c:2829`, `src/rinex.c:1220`): `sqrt(7)` is 2.6457513110645..., the
/// exponent is 1, the digits are the value times 1e11, `264575131106.45...`, which prints
/// as `264575131106`, so the root read back is 2.64575131106. The TGD 1.23456789098765e-8
/// has the exponent -7: the digits are the value times 1e19, `123456789098.765`, which
/// prints as `123456789099`. `toc` has 1 decimal (`src/rinex.c:2808`): the seconds 10.26
/// print as 10.3. `ttr` 20.5 prints as `.205000000000D+02` and reads back as 20.5. The
/// whole numbers stay.
#[test]
fn round_ephemeris_rounds_every_value_to_twelve_digits() {
    let eph = made_up_ephemeris();
    let rounded = round_ephemeris(&eph).expect("a rounded record");
    assert_eq!(rounded.f0, 1.1234567891);
    assert_eq!(rounded.f1, 2.1234567891);
    assert_eq!(rounded.f2, 3.1234567891);
    assert_eq!(rounded.crs, 4.1234567891);
    assert_eq!(rounded.deln, 5.1234567891);
    assert_eq!(rounded.m0, 6.1234567891);
    assert_eq!(rounded.cuc, 7.1234567891);
    assert_eq!(rounded.e, 8.1234567891);
    assert_eq!(rounded.cus, 9.1234567891);
    assert_eq!(rounded.toes, 10.1234567891);
    assert_eq!(rounded.cic, 11.1234567891);
    assert_eq!(rounded.omg0, 12.1234567891);
    assert_eq!(rounded.cis, 13.1234567891);
    assert_eq!(rounded.i0, 14.1234567891);
    assert_eq!(rounded.crc, 15.1234567891);
    assert_eq!(rounded.omg, 16.1234567891);
    assert_eq!(rounded.omgd, 17.1234567891);
    assert_eq!(rounded.idot, 18.1234567891);
    assert_eq!(
        rounded.group_delay,
        GroupDelay::Tgd(0.123456789099e-7),
        "the TGD"
    );
    let root = 2.64575131106_f64;
    assert_eq!(rounded.a, root * root);
    assert!(rounded.a != eph.a);
    // toc 10.26 prints as 10.3; toe is the week 99 and the rounded time of week.
    assert!(near(rounded.toc, week_time(99, 10.3), 1e-9));
    assert!(near(rounded.toe, week_time(99, 10.1234567891), 1e-9));
    assert!(near(rounded.ttr, week_time(99, 20.5), 1e-9));
    // The fields that stay.
    assert_eq!(rounded.satellite, eph.satellite);
    assert_eq!(
        (rounded.iode, rounded.iodc, rounded.sva, rounded.svh),
        (12, 34, 2, 0)
    );
    assert_eq!((rounded.week, rounded.code, rounded.flag), (99, 1, 0));
    assert_eq!(rounded.fit, 4.0);
}

/// R11d, the weeks. Source: `src/rinex.c:1230-1231` (`adjweek` of `gpst2time(week,data)`
/// with `toc`) and `src/rinex.c:2874-2880` (the printed transmission time is the time of
/// week of `ttr` plus (week of `ttr` minus `week`) times 604800). The record has the week
/// 99 and `toc` 80 s before the end of week 99 (`WEEK_SECONDS - 80`). `toes` 20 gives
/// `gpst2time(99,20)`, `WEEK_SECONDS - 100` s before `toc`: more than half a week, so
/// `adjweek` adds a week: the week 100 and 20 s. `ttr` is 30 s of week 100: the printed
/// value is 30 + 604800 (`WEEK_SECONDS`), and `gpst2time(99,604800+30)` is 110 s after
/// `toc`, so it stays: the week 100 and 30 s.
#[test]
fn round_ephemeris_puts_toe_and_ttr_in_the_week_of_toc() {
    let toc = convbin::WEEK_SECONDS - 80.0;
    let mut eph = made_up_ephemeris();
    eph.toc = week_time(99, toc);
    eph.toes = 20.0;
    eph.ttr = week_time(100, 30.0);
    let rounded = round_ephemeris(&eph).expect("a rounded record");
    assert!(near(rounded.toe, week_time(100, 20.0), 1e-9));
    assert!(near(rounded.ttr, week_time(100, 30.0), 1e-9));
    assert!(near(rounded.toc, week_time(99, toc), 1e-9));
    assert_eq!(rounded.week, 99);
}

/// R11d, `ttr` that `adjweek` moves (`src/rinex.c:1231`). The record has the week 99 and
/// `toc` 80 s before the end of week 99. `ttr` is 20 s of week 99, which is
/// `WEEK_SECONDS - 100` s before `toc`: more than half a week. The printed value is 20
/// (the same week, `src/rinex.c:2874-2880`), `gpst2time(99,20)` is more than half a week
/// before `toc`, so `adjweek` adds a week: the week 100 and 20 s.
#[test]
fn round_ephemeris_moves_a_ttr_that_is_half_a_week_before_toc() {
    let mut eph = made_up_ephemeris();
    eph.toc = week_time(99, convbin::WEEK_SECONDS - 80.0);
    eph.ttr = week_time(99, 20.0);
    let rounded = round_ephemeris(&eph).expect("a rounded record");
    assert!(near(rounded.ttr, week_time(100, 20.0), 1e-9));
    assert!(!near(rounded.ttr, eph.ttr, 1.0));
}

/// M2, the two edge cases of `outnavf_n` (`src/rinex.c:2598-2601`), by hand. 0.9999999999996:
/// `e = floor(log10(v)+1)` is 0 (log10 is about -1.7e-13), the digits are `v * 1e12 =
/// 999999999999.6`, which prints as `1000000000000` (13 digits) with the exponent 0, so C
/// reads `.1000000000000E+00`, which is 0.1. 5e-100 is below 1e-99 (`src/rinex.c:2598`):
/// `e` is 0, the digits are `5e-100 * 1e12`, which prints as 0, so C reads 0.
#[test]
fn c_round_nav_edge_cases_of_outnavf_n() {
    assert_eq!(c_round_nav(0.9999999999996, NAV_DIGITS), 0.1);
    assert_eq!(c_round_nav(5e-100, NAV_DIGITS), 0.0);
}

/// A group delay that is not a GPS TGD gives no rounded record.
#[test]
fn round_ephemeris_needs_a_gps_group_delay() {
    let mut eph = made_up_ephemeris();
    eph.group_delay = GroupDelay::Glonass { dtaun: None };
    assert!(round_ephemeris(&eph).is_none());
}

/// R11e. Source: `src/rinex.c:2596-2602` with n = 4 (`src/rinex.c:2621`), by hand: the
/// digits are the value divided by `10^(e-4)` with `e = floor(log10(|v|)+1)`.
/// 0.12345678: e 0, 1234.5678 prints 1235, so 0.1235. -7.654321e-8: e -7, 7654.321
/// prints 7654, so -7.654e-8. 5.5555555e-7: e -6, 5555.5555 prints 5556, so 5.556e-7.
/// 0 stays 0. 98765.4321: e 5, 9876.54321 prints 9877, so 98770. -131072.9: e 6,
/// 1310.729 prints 1311, so -131100. 65536: e 5, 6553.6 prints 6554, so 65540.
/// -0.00123456: e -2, 1234.56 prints 1235, so -1.235e-3.
#[test]
fn round_klobuchar_keeps_four_digits() {
    let made_up = Klobuchar {
        alpha: [0.12345678, -7.654321e-8, 5.5555555e-7, 0.0],
        beta: [98765.4321, -131072.9, 65536.0, -0.00123456],
    };
    let rounded = round_klobuchar(&made_up);
    assert_eq!(rounded.alpha, [0.1235, -7.654e-8, 5.556e-7, 0.0]);
    assert_eq!(rounded.beta, [98770.0, -131100.0, 65540.0, -1.235e-3]);
}

fn written_sat(prn: u8, system: System, slots: Vec<(usize, SignalObs)>) -> WrittenSat {
    let mut all: [Option<SignalObs>; SLOTS] = Default::default();
    for (index, signal) in slots {
        all[index] = Some(signal);
    }
    WrittenSat {
        satellite: satellite(system, prn),
        slots: all,
    }
}

fn full_signal(
    code: Code,
    pseudorange: f64,
    phase: f64,
    doppler: f64,
    snr: f64,
    lli: u8,
) -> SignalObs {
    SignalObs {
        code,
        pseudorange: Some(pseudorange),
        phase: Some(phase),
        doppler: Some(doppler),
        snr: Some(snr),
        lli,
    }
}

/// R11f. Source: the rules of the list of `spp_epoch` (D13 of the record): all written
/// satellites stay, sorted by satellite (`src/postpos.c:782`, `src/rtkcmn.c:3097-3104`:
/// GPS 3, 7 and 11 before the GLONASS satellite); only the slots that a header type of
/// their kind takes (`src/rinex.c:2388-2428`; the types `C1`, `L1` and `S1` take the L1C
/// slot 0 and give the pseudorange, the phase and the strength; no `D1`, so no Doppler;
/// no type of the band 2, so the signal of slot 1 has no value and is left out); the values
/// as the file prints them (`%14.3f`, `src/rinex.c:2363`); the LLI as written;
/// `code_selection` is `None`; the time of 7.12345674 s prints as 7.1234567
/// (`src/rinex.c:2513`). By hand: 21.12345 prints 21.123; 11.98765 prints 11.988 (the next
/// digits 65 are above the half); 20.4994 prints 20.499; 19.0004 prints 19.000.
/// GPS 11 (M1): a phase of -0.0004 prints `-0.000` and a strength of 0.0004 prints
/// `0.000`; C reads both as 0.0 (`src/rtkcmn.c:1576-1591`, `strtod`), which is no value
/// (a pseudorange of 0 makes no row, `src/pntpos.c:123`), so both are `None`.
#[test]
fn spp_epoch_keeps_the_values_that_a_type_takes_and_rounds_them() {
    let types: Vec<String> = ["C1", "L1", "S1"].iter().map(|t| t.to_string()).collect();
    let written = WrittenEpoch {
        time: Time::from_calendar([2021.0, 3.0, 4.0, 5.0, 6.0, 7.12345674]).expect("a time"),
        satellites: vec![
            written_sat(
                7,
                System::Gps,
                vec![
                    (
                        0,
                        full_signal(Code::L1C, 21.123_45, 11.987_65, 12.5678, 45.5, 3),
                    ),
                    (1, full_signal(Code::L2L, 22.5, 12.5, 90.5, 40.5, 0)),
                ],
            ),
            written_sat(
                3,
                System::Gps,
                vec![(0, full_signal(Code::L1C, 20.499_4, 0.0, 0.0, 0.0, 0))],
            ),
            written_sat(
                11,
                System::Gps,
                vec![(0, full_signal(Code::L1C, 20.5, -0.000_4, 0.0, 0.000_4, 0))],
            ),
            written_sat(
                5,
                System::Glonass,
                vec![(0, full_signal(Code::L1C, 19.000_4, 1.5, 2.5, 30.25, 1))],
            ),
        ],
    };
    let epoch = spp_epoch(&written, &types).expect("an epoch");
    let at = Time::from_calendar([2021.0, 3.0, 4.0, 5.0, 6.0, 7.1234567]).expect("a time");
    assert!(near(epoch.time, at, 1e-12));
    assert!(epoch.code_selection.is_none());
    let order: Vec<(System, u8)> = epoch
        .satellites
        .iter()
        .map(|sat| (sat.satellite.system(), sat.satellite.prn()))
        .collect();
    assert_eq!(
        order,
        [
            (System::Gps, 3),
            (System::Gps, 7),
            (System::Gps, 11),
            (System::Glonass, 5)
        ]
    );
    // GPS 3: a zero phase, Doppler and strength are no values.
    let g3 = &epoch.satellites[0].signals;
    assert_eq!(g3.len(), 1);
    assert_eq!(g3[0].pseudorange, Some(20.499));
    assert_eq!((g3[0].phase, g3[0].doppler, g3[0].snr), (None, None, None));
    // GPS 7: slot 0 only, no Doppler, the LLI as written.
    let g7 = &epoch.satellites[1].signals;
    assert_eq!(g7.len(), 1);
    assert_eq!(g7[0].code, Code::L1C);
    assert_eq!(g7[0].pseudorange, Some(21.123));
    assert_eq!(g7[0].phase, Some(11.988));
    assert_eq!(g7[0].doppler, None);
    assert_eq!(g7[0].snr, Some(45.5));
    assert_eq!(g7[0].lli, 3);
    // GPS 11: a value that prints as 0.000 is no value (M1).
    let g11 = &epoch.satellites[2].signals;
    assert_eq!(g11.len(), 1);
    assert_eq!(g11[0].pseudorange, Some(20.5));
    assert_eq!((g11[0].phase, g11[0].snr), (None, None));
    // GLONASS 5: the digits after the third decimal (0.0004) are below the half.
    let r5 = &epoch.satellites[3].signals;
    assert_eq!(r5[0].pseudorange, Some(19.0));
    assert_eq!(r5[0].phase, Some(1.5));
    assert_eq!(r5[0].snr, Some(30.25));
}

fn gps_obs(signals: Vec<SignalObs>) -> ObsEpoch {
    epoch(0.0, vec![sat_obs(System::Gps, 4, signals)])
}

/// R11g, P-S1. Source: the rule of the premise (D14): the only GPS signal of index 0 is
/// `L1C`, which C reads from the type `C1` as `C1C` (the reader `convcode`,
/// `src/rinex.c:278-280`; the writer puts `L1C` into `C1`, `src/rinex.c:2388-2391`).
#[test]
fn premise_gps_index0_is_l1c() {
    assert!(gps_index0_is_l1c(&gps_obs(vec![range_only(Code::L1C)])));
    // L2L has the index 1: it does not compete.
    assert!(gps_index0_is_l1c(&gps_obs(vec![
        range_only(Code::L1C),
        range_only(Code::L2L)
    ])));
    // Two signals of index 0.
    assert!(!gps_index0_is_l1c(&gps_obs(vec![
        range_only(Code::L1C),
        range_only(Code::L1W)
    ])));
    // One signal of index 0 that is not L1C.
    assert!(!gps_index0_is_l1c(&gps_obs(vec![range_only(Code::L1W)])));
    // Only GPS counts: a Galileo satellite with two signals of index 0.
    let galileo = epoch(
        0.0,
        vec![
            sat_obs(
                System::Galileo,
                4,
                vec![range_only(Code::L1C), range_only(Code::L1X)],
            ),
            sat_obs(System::Gps, 4, vec![range_only(Code::L1C)]),
        ],
    );
    assert!(gps_index0_is_l1c(&galileo));
}

fn at_time(time: Time) -> ObsEpoch {
    ObsEpoch {
        time,
        satellites: Vec::new(),
        code_selection: None,
    }
}

/// R11g, P-S2. Source: `nextobsf` keeps a record with a difference of at most `DTTOL` in
/// the epoch (`src/postpos.c:202`, `src/rtklib.h:260`), so the epochs are apart only
/// when each difference is greater than `DTTOL`. The time of the second epoch is made with
/// `first + DTTOL`, whose difference to the first is exactly `DTTOL`.
#[test]
fn premise_epochs_apart() {
    let first = week_time(99, 10.0);
    assert!(epochs_apart(&[at_time(first), at_time(first + 0.026)]));
    assert!(!epochs_apart(&[at_time(first), at_time(first + DTTOL)]));
    assert!(!epochs_apart(&[at_time(first), at_time(first - 0.026)]));
    assert!(!epochs_apart(&[at_time(first), at_time(first)]));
    // One pair in the middle is too close.
    assert!(!epochs_apart(&[
        at_time(first),
        at_time(first + 1.0),
        at_time(first + 1.01)
    ]));
    assert!(epochs_apart(&[]));
    assert!(epochs_apart(&[at_time(first)]));
}

/// R11g, P-S3. Source: the rule of the premise (D14): no two records of one satellite
/// have the same whole seconds of `toe` (so `uniqeph` removes none and no two sort keys
/// are equal).
#[test]
fn premise_unique_gps_toe() {
    let with_toe = |prn: u8, tow: f64| {
        let mut eph = made_up_ephemeris();
        eph.satellite = satellite(System::Gps, prn);
        eph.toe = week_time(99, tow);
        eph
    };
    assert!(unique_gps_toe(&[with_toe(5, 10.0), with_toe(5, 20.0)]));
    assert!(unique_gps_toe(&[with_toe(5, 10.0), with_toe(6, 10.0)]));
    assert!(!unique_gps_toe(&[with_toe(5, 10.0), with_toe(5, 10.0)]));
    // The same whole second, another fraction.
    assert!(!unique_gps_toe(&[with_toe(5, 10.0), with_toe(5, 10.4)]));
    assert!(unique_gps_toe(&[]));
}

fn line_at(week: i32, tow: f64) -> PosLine {
    PosLine {
        week,
        tow,
        latitude: 0.0,
        longitude: 0.0,
        height: 0.0,
        q: 5,
        ns: 0,
        sdn: 0.0,
        sde: 0.0,
        sdu: 0.0,
        sdne: 0.0,
        sdeu: 0.0,
        sdun: 0.0,
        age: 0.0,
        ratio: 0.0,
    }
}

/// R11h. Source: `outsols` prints the next week and the time of week 0.000 when less
/// than 0.0005 s is left in the week (`src/solution.c:1757-1760`), and the time of week
/// with 3 decimals (`src/solution.c:1761`). So the test is on the whole GPS time with
/// the bound of `TIME_BOUND` (0.0005 s and a margin).
#[test]
fn same_solution_time_compares_the_whole_time() {
    // 0.0003 s before the end of week 99, printed as week 100, time of week 0.0.
    let end = week_time(99, convbin::WEEK_SECONDS - 0.0003);
    assert!(same_solution_time(end, &line_at(100, 0.0)));
    // The same time against the time of week 0.001 of week 100: 0.0013 s apart.
    assert!(!same_solution_time(end, &line_at(100, 0.001)));
    let time = week_time(99, 10.0004);
    assert!(same_solution_time(time, &line_at(99, 10.0)));
    let time = week_time(99, 10.0006);
    assert!(!same_solution_time(time, &line_at(99, 10.0)));
    // The same time of week in another week.
    assert!(!same_solution_time(time, &line_at(100, 10.0)));
    // A line that is not a time.
    assert!(!same_solution_time(time, &line_at(99, f64::NAN)));
}

// ---------------------------------------------------------------------------------
// The control of `compare_spp_run` on public data (R11i)
// ---------------------------------------------------------------------------------

/// The counts that a run has, from the lines and the number of epochs: they are found at
/// run time, as the record counts of a local run are.
fn counts_of(epochs: usize, lines: &[PosLine]) -> SppCounts {
    let mut per_q = [0; convbin::Q_VALUES];
    for (index, count) in per_q.iter_mut().enumerate() {
        *count = lines
            .iter()
            .filter(|line| usize::from(line.q) == index + 1)
            .count() as u64;
    }
    SppCounts {
        epochs: epochs as u64,
        solutions: lines.len() as u64,
        without_solution: (epochs - lines.len()) as u64,
        per_q,
    }
}

/// The positive control: the public GPS data of RR-10 and its C output
/// `spp_gps_0759.pos` (the run `rnx2rtkp -p 0 -sys G`, `testdata/reference/commands.txt`).
struct Control {
    results: Vec<Result<Solution, Error>>,
    lines: Vec<PosLine>,
    counts: SppCounts,
}

fn control() -> Control {
    let rinex = common::testdata("rinex");
    let epochs = read_obs_file(rinex.join("07590920.05o"))
        .expect("stored observation file")
        .epochs;
    let nav = read_nav_file(rinex.join("07590920.05n")).expect("stored navigation file");
    let results = run_spp(SppOptions::default(), &epochs, &nav);
    let lines = common::read_pos_lines();
    let counts = counts_of(epochs.len(), &lines);
    Control {
        results,
        lines,
        counts,
    }
}

#[test]
fn compare_spp_run_accepts_the_public_run() {
    let control = control();
    assert!(control.counts.solutions > 0);
    assert!(control.counts.without_solution > 0);
    assert!(matches!(
        compare_spp_run(&control.results, &control.lines, &control.counts),
        Ok(())
    ));
}

/// One change of the control gives its rule. Each case changes one thing, so the rule that
/// the check returns is the first one that the change breaks (the order of D15).
#[test]
fn compare_spp_run_names_the_rule_that_a_change_breaks() {
    let control = control();
    let run =
        |lines: &[PosLine], counts: &SppCounts| compare_spp_run(&control.results, lines, counts);
    let counts = |change: &dyn Fn(&mut SppCounts)| {
        let mut counts = counts_of(control.results.len(), &control.lines);
        change(&mut counts);
        counts
    };
    let lines = |change: &dyn Fn(&mut Vec<PosLine>)| {
        let mut lines = control.lines.clone();
        change(&mut lines);
        lines
    };
    // S1.
    assert!(matches!(
        run(&control.lines, &counts(&|c| c.epochs += 1)),
        Err(SppRule::Epochs)
    ));
    assert!(matches!(
        run(&lines(&|l| l.truncate(l.len() - 1)), &control.counts),
        Err(SppRule::Lines)
    ));
    let mut more = control.lines.clone();
    more.push(more[more.len() - 1].clone());
    assert!(matches!(
        run(&more, &counts(&|c| c.solutions += 1)),
        Err(SppRule::Solutions)
    ));
    assert!(matches!(
        run(&control.lines, &counts(&|c| c.without_solution += 1)),
        Err(SppRule::WithoutSolution)
    ));
    // S2, one change of the first line each.
    let first = |change: &dyn Fn(&mut PosLine)| lines(&|l| change(&mut l[0]));
    assert!(matches!(
        run(&first(&|l| l.tow += 0.001), &control.counts),
        Err(SppRule::Time)
    ));
    // 2e-9 deg of latitude is about 2.2e-4 m.
    assert!(matches!(
        run(&first(&|l| l.latitude += 2e-9), &control.counts),
        Err(SppRule::Position)
    ));
    assert!(matches!(
        run(&first(&|l| l.q = 1), &control.counts),
        Err(SppRule::Q)
    ));
    assert!(matches!(
        run(&first(&|l| l.ns += 1), &control.counts),
        Err(SppRule::Ns)
    ));
    assert!(matches!(
        run(&first(&|l| l.sdn += 0.001), &control.counts),
        Err(SppRule::Deviation)
    ));
    assert!(matches!(
        run(&first(&|l| l.age = 1.0), &control.counts),
        Err(SppRule::AgeRatio)
    ));
    // S3: the count of Q 5 moves to Q 1.
    assert!(matches!(
        run(
            &control.lines,
            &counts(&|c| {
                c.per_q[0] += c.per_q[4];
                c.per_q[4] = 0;
            })
        ),
        Err(SppRule::PerQ)
    ));
}

/// `Empty`: one epoch with no satellite gives `Err`, no line, and the counts 1, 0 and 1.
#[test]
fn compare_spp_run_needs_a_solution() {
    let nav = Navigation::new(Vec::new(), None);
    let empty = at_time(week_time(99, 10.0));
    let results = run_spp(SppOptions::default(), &[empty], &nav);
    assert!(results[0].is_err());
    let counts = SppCounts {
        epochs: 1,
        solutions: 0,
        without_solution: 1,
        per_q: [0; convbin::Q_VALUES],
    };
    assert!(matches!(
        compare_spp_run(&results, &[], &counts),
        Err(SppRule::Empty)
    ));
}

/// `Raim`: the public data of RR-55 (`testdata/rinex/str1_raim_fault.rnx` with the
/// navigation file, the systems of section 11 of `testdata/reference/commands.txt`). With
/// RAIM on, C excludes a satellite (`excluded by raim` in
/// `spp_raim_on_fault_trace.txt`), so the solutions of the library carry the excluded
/// satellite and the rule `Raim` fires. With RAIM off the same data and
/// `spp_raim_off_fault.pos` pass.
#[test]
fn compare_spp_run_names_raim() {
    let rinex = common::testdata("rinex");
    let epochs = read_obs_file(rinex.join("str1_raim_fault.rnx"))
        .expect("stored fault file")
        .epochs;
    let nav = read_nav_file(rinex.join("STR100AUS_R_20263000000_01D_MN.rnx"))
        .expect("stored navigation file");
    let run = |raim: bool, pos: &str| {
        let mut options = SppOptions::default();
        options.systems = vec![
            System::Gps,
            System::Glonass,
            System::Galileo,
            System::Qzss,
            System::BeiDou,
        ];
        options.raim = raim;
        let results = run_spp(options, &epochs, &nav);
        let text = std::fs::read_to_string(common::testdata("reference").join(pos))
            .expect("stored solution file");
        let lines = common::parse_pos_lines(&text);
        let counts = counts_of(epochs.len(), &lines);
        compare_spp_run(&results, &lines, &counts)
    };
    assert!(matches!(
        run(true, "spp_raim_on_fault.pos"),
        Err(SppRule::Raim)
    ));
    assert!(matches!(run(false, "spp_raim_off_fault.pos"), Ok(())));
}

// ---------------------------------------------------------------------------------
// version_3_digit, version_3_takes (task RR-72)
// ---------------------------------------------------------------------------------

/// Source: the rows of `ver3code`, `src/convrnx.c:101-107`; the code of each column is
/// in the comment lines `src/convrnx.c:99-100`. Each list is the set of codes that the
/// decoder can give for the system (`ubx_sig`, `src/rcv/ublox.c:178-229`, and
/// `src/rcv/ublox.c:482`), written by hand, with the digit of its row.
#[test]
fn version_3_digit_follows_the_rows_of_ver3code() {
    let rows: [(System, &[Code], u32); 8] = [
        (
            G,
            &[Code::L1C, Code::L2L, Code::L2S, Code::L5I, Code::L5Q],
            0,
        ),
        (R, &[Code::L1C, Code::L2C], 0),
        (
            E,
            &[
                Code::L1C,
                Code::L1B,
                Code::L1X,
                Code::L5I,
                Code::L5Q,
                Code::L7I,
                Code::L7Q,
                Code::L6B,
                Code::L6C,
                Code::L6A,
            ],
            0,
        ),
        (
            J,
            &[
                Code::L1C,
                Code::L1Z,
                Code::L2S,
                Code::L2L,
                Code::L5I,
                Code::L5Q,
            ],
            2,
        ),
        (S, &[Code::L1C], 0),
        (C, &[Code::L2I, Code::L7I, Code::L6I], 1),
        (C, &[Code::L1P, Code::L1D, Code::L5P, Code::L5D], 4),
        (I, &[Code::L5A], 3),
    ];
    for (system, codes, digit) in rows {
        for code in codes {
            assert_eq!(
                version_3_digit(system, *code),
                Some(digit),
                "{} {}",
                system.letter(),
                code.rinex()
            );
        }
    }
    // NavIC L1 C has the character `.` in `src/convrnx.c:107`: convbin never writes it
    // in version 3. A code that the decoder never gives is not in the table (the limit
    // L2 of the record): GPS L1 W has the digit 0 in C, and the table gives `None`.
    assert_eq!(version_3_digit(I, Code::L1C), None);
    assert_eq!(version_3_digit(G, Code::L1W), None);
}

/// Source: `src/convrnx.c:422-428`: the code is taken when its digit is at most
/// `rnxver-300`. BeiDou L5 P has the digit 4, QZSS L1 C has the digit 2 and GPS L1 C the
/// digit 0 (`src/convrnx.c:101`, `src/convrnx.c:104`, `src/convrnx.c:106`).
#[test]
fn version_3_takes_compares_the_digit_with_the_version() {
    assert!(version_3_takes(RINEX_VERSION_304, C, Code::L5P));
    assert!(!version_3_takes(RINEX_VERSION_304 - 1, C, Code::L5P));
    assert!(version_3_takes(RINEX_VERSION_304 - 2, J, Code::L1C));
    assert!(!version_3_takes(RINEX_VERSION_304 - 3, J, Code::L1C));
    assert!(version_3_takes(VERSION_3_FIRST, G, Code::L1C));
    assert!(!version_3_takes(RINEX_VERSION_304, I, Code::L1C));
}

/// Source: `src/convrnx.c:415-421`: from `rnxver` 400 C reads `ver4code`, which is not
/// ported, so the function refuses the version and does not give a wrong answer. The
/// versions below the bound answer.
#[test]
fn version_3_takes_refuses_a_version_of_four_or_more() {
    let below = catch_unwind(|| version_3_takes(VERSION_4_FIRST - 1, G, Code::L1C));
    assert_eq!(below.ok(), Some(true));
    let at = catch_unwind(|| version_3_takes(VERSION_4_FIRST, G, Code::L1C));
    assert!(at.is_err());
}

// ---------------------------------------------------------------------------------
// rinex3_slot
// ---------------------------------------------------------------------------------

/// Source: `src/rinex.c:2430-2433`: `strcmp(code2obs(c), tobs+1)`, so the kind letter of
/// the type is not compared; `src/rinex.c:2382`: an empty slot is skipped.
#[test]
fn rinex3_slot_compares_the_code_without_the_kind() {
    let two = codes(&[(0, Code::L1C), (1, Code::L2L)]);
    assert_eq!(rinex3_slot(&two, "C2L"), Some(1));
    assert_eq!(rinex3_slot(&two, "S2L"), Some(1));
    assert_eq!(rinex3_slot(&two, "L1C"), Some(0));
    assert_eq!(rinex3_slot(&two, "C2S"), None);
    // The hit is behind two empty slots.
    let late = codes(&[(2, Code::L5Q)]);
    assert_eq!(rinex3_slot(&late, "D5Q"), Some(2));
    assert_eq!(rinex3_slot(&codes(&[]), "C1C"), None);
    // The first slot in slot order wins.
    let twice = codes(&[(1, Code::L2L), (3, Code::L2L)]);
    assert_eq!(rinex3_slot(&twice, "C2L"), Some(1));
}

// ---------------------------------------------------------------------------------
// scanned_types_304
// ---------------------------------------------------------------------------------

/// A signal with a made-up value of each of the four kinds and no LLI.
fn all_four(code: Code) -> SignalObs {
    full_signal(code, 21_000_000.5, 110_000_000.25, -1500.5, 42.0, 0)
}

/// The scanned types of a system, sorted (the set order).
fn scanned_of(
    result: &[(System, std::collections::BTreeSet<String>)],
    system: System,
) -> Vec<&str> {
    result
        .iter()
        .find(|(listed, _)| *listed == system)
        .map(|(_, set)| set.iter().map(String::as_str).collect())
        .unwrap_or_default()
}

/// Source: `src/convrnx.c:798-803` and `src/convrnx.c:430-435`: each kind with a value
/// gives a type, in the kinds `CLDS`.
#[test]
fn scanned_types_304_gives_each_kind_with_a_value() {
    let epochs = [epoch(100.0, vec![sat_obs(G, 1, vec![all_four(Code::L1C)])])];
    let result = scanned_types_304(&epochs);
    assert_eq!(scanned_of(&result, G), ["C1C", "D1C", "L1C", "S1C"]);
}

/// Source: `src/convrnx.c:799-800`: a pseudorange of 0.0 and a phase that is not there
/// set no bit, so there is no `C` and no `L` type. The Doppler lists the code.
#[test]
fn scanned_types_304_a_zero_value_sets_no_bit() {
    let signal = SignalObs {
        code: Code::L1C,
        pseudorange: Some(0.0),
        phase: None,
        doppler: Some(-1500.5),
        snr: None,
        lli: 0,
    };
    let result = scanned_types_304(&[epoch(100.0, vec![sat_obs(G, 1, vec![signal])])]);
    assert_eq!(scanned_of(&result, G), ["D1C"]);
}

/// Source: `src/convrnx.c:798-803`: a kind that first comes in a later epoch is added.
/// `src/convrnx.c:779-804`: the scan is its own pass, so an epoch 10 s before the one
/// before it (which `convobs` would skip, `src/convrnx.c:1051`) still adds its types.
#[test]
fn scanned_types_304_adds_a_later_kind_and_reads_every_epoch() {
    let range = || vec![sat_obs(G, 1, vec![range_only(Code::L1C)])];
    let phase = vec![sat_obs(
        G,
        1,
        vec![signal(Code::L1C, None, Some(110_000_000.25), 0)],
    )];
    let doppler = SignalObs {
        code: Code::L1C,
        pseudorange: None,
        phase: None,
        doppler: Some(-1500.5),
        snr: None,
        lli: 0,
    };
    let early = vec![sat_obs(G, 1, vec![doppler])];
    let result = scanned_types_304(&[
        epoch(100.0, range()),
        epoch(101.0, phase),
        epoch(90.0, early),
    ]);
    assert_eq!(scanned_of(&result, G), ["C1C", "D1C", "L1C"]);
}

/// Source: BeiDou L1 P has no slot (`src/rcv/ublox.c:299`) and BeiDou L2 I has the
/// digit 1 (`src/convrnx.c:106`): only the types of L2 I are listed. NavIC L1 C has the
/// character `.` (`src/convrnx.c:107`) and NavIC L5 A has the digit 3. QZSS L1 S (`1Z`)
/// is in the extra slot and has the digit 2 (`src/rcv/ublox.c:297`, `src/convrnx.c:104`).
#[test]
fn scanned_types_304_beidou_navic_and_qzss() {
    let epochs = [epoch(
        100.0,
        vec![
            sat_obs(C, 6, vec![all_four(Code::L1P), all_four(Code::L2I)]),
            sat_obs(I, 2, vec![range_only(Code::L1C), range_only(Code::L5A)]),
            sat_obs(J, 193, vec![range_only(Code::L1Z)]),
        ],
    )];
    let result = scanned_types_304(&epochs);
    assert_eq!(scanned_of(&result, C), ["C2I", "D2I", "L2I", "S2I"]);
    assert_eq!(scanned_of(&result, I), ["C5A"]);
    assert_eq!(scanned_of(&result, J), ["C1Z"]);
}

/// Source: `src/rcv/ublox.c:534-541`: L5 I and L5 Q of one satellite share slot 2 and the
/// later one wins, so only the types of L5 Q are listed (L5 I has a phase here and would
/// add `L5I`).
#[test]
fn scanned_types_304_a_shared_slot_lists_the_later_code_only() {
    let both = vec![
        signal(Code::L5I, Some(21_000_000.5), Some(110_000_000.25), 0),
        range_only(Code::L5Q),
    ];
    let result = scanned_types_304(&[epoch(100.0, vec![sat_obs(G, 1, both)])]);
    assert_eq!(scanned_of(&result, G), ["C5Q"]);
}

/// Source: `syscodes`, `src/rinex.c:137`: the systems come in the order G R E J S C I; a
/// system with no type (SBAS here) is not in the result.
#[test]
fn scanned_types_304_orders_the_systems_as_the_header() {
    let one = |system: System, prn: u8, code: Code| sat_obs(system, prn, vec![range_only(code)]);
    let epochs = [epoch(
        100.0,
        vec![
            one(I, 2, Code::L5A),
            one(C, 6, Code::L2I),
            one(J, 193, Code::L1C),
            one(E, 4, Code::L1C),
            one(R, 1, Code::L1C),
            one(G, 1, Code::L1C),
        ],
    )];
    let result = scanned_types_304(&epochs);
    let order: Vec<System> = result.iter().map(|(system, _)| *system).collect();
    assert_eq!(order, [G, R, E, J, C, I]);
}

// ---------------------------------------------------------------------------------
// written_epochs_304
// ---------------------------------------------------------------------------------

/// The made-up lists: the types of one system.
fn list(system: System, names: &[&str]) -> (System, Vec<String>) {
    (system, types(names))
}

/// Source: `src/rinex.c:2497-2504`: a satellite is written when the list of its system
/// has a type with a slot. BeiDou, QZSS and NavIC satellites are written; SBAS has no
/// list, so S120 is not written.
#[test]
fn written_epochs_304_writes_the_systems_whose_list_takes_a_code() {
    let lists = [list(J, &["C1C"]), list(C, &["C2I"]), list(I, &["C5A"])];
    let epochs = [epoch(
        100.0,
        vec![
            sat_obs(C, 6, vec![range_only(Code::L2I)]),
            sat_obs(S, 120, vec![range_only(Code::L1C)]),
            sat_obs(J, 193, vec![range_only(Code::L1C)]),
            sat_obs(I, 2, vec![range_only(Code::L5A)]),
        ],
    )];
    let (written, shared) = written_epochs_304(&epochs, &lists);
    assert_eq!(prns(&written), [vec![6, 193, 2]]);
    assert_eq!(shared, 0);
}

/// Source: `src/rinex.c:2497-2498`: the list is the one of the system of the satellite.
/// The list of Galileo has `C1C`, and a GPS satellite with L1 C is not taken by it.
#[test]
fn written_epochs_304_a_list_is_not_used_for_another_system() {
    let lists = [list(E, &["C1C"])];
    let epochs = [epoch(
        100.0,
        vec![
            sat_obs(G, 1, vec![range_only(Code::L1C)]),
            sat_obs(E, 4, vec![range_only(Code::L1C)]),
        ],
    )];
    let (written, _) = written_epochs_304(&epochs, &lists);
    assert_eq!(prns(&written), [vec![4]]);
}

/// Source: `src/rinex.c:2499-2502` and `src/rinex.c:2505`: a satellite whose codes no
/// type of its list takes is not written, and an epoch of only such satellites is not
/// written. The list of GPS has `C1C`; G02 has only L5 Q.
#[test]
fn written_epochs_304_a_satellite_that_no_type_takes() {
    let lists = [list(G, &["C1C"])];
    let epochs = [
        epoch(
            100.0,
            vec![
                sat_obs(G, 1, vec![range_only(Code::L1C)]),
                sat_obs(G, 2, vec![range_only(Code::L5Q)]),
            ],
        ),
        epoch(101.0, vec![sat_obs(G, 2, vec![range_only(Code::L5Q)])]),
    ];
    let (written, _) = written_epochs_304(&epochs, &lists);
    assert_eq!(prns(&written), [vec![1]]);
}

/// Source: `src/rinex.c:2483`: the loop stops when `MAXOBS` satellites are kept. A QZSS
/// satellite with no list is first and does not count; then 32 GPS, 27 GLONASS, 36
/// Galileo and 2 BeiDou satellites: 97 that C keeps. The first 96 are written.
#[test]
fn written_epochs_304_stops_at_maxobs() {
    let lists = [
        list(G, &["C1C"]),
        list(R, &["C1C"]),
        list(E, &["C1C"]),
        list(C, &["C2I"]),
    ];
    let l1c = || vec![range_only(Code::L1C)];
    let mut satellites = vec![sat_obs(J, 193, l1c())];
    satellites.extend((1..=32).map(|prn| sat_obs(G, prn, l1c())));
    satellites.extend((1..=27).map(|prn| sat_obs(R, prn, l1c())));
    satellites.extend((1..=36).map(|prn| sat_obs(E, prn, l1c())));
    satellites.extend([
        sat_obs(C, 6, vec![range_only(Code::L2I)]),
        sat_obs(C, 7, vec![range_only(Code::L2I)]),
    ]);
    let (written, _) = written_epochs_304(&[epoch(100.0, satellites)], &lists);
    let kept = &written[0].satellites;
    assert_eq!(kept.len(), MAXOBS);
    assert_eq!(kept[0].satellite, satellite(G, 1));
    assert_eq!(kept[MAXOBS - 1].satellite, satellite(C, 6));
}

/// Source: `save_slips` and `rest_slips`, `src/convrnx.c:1000-1020`, as the test of step 3
/// for GPS: a BeiDou satellite with the slip bit and no phase in epoch 1, and a phase in
/// epoch 2: the bit is carried to epoch 2 (`src/convrnx.c:1016-1017`).
#[test]
fn written_epochs_304_carries_a_slip_of_a_beidou_satellite() {
    let lists = [list(C, &["C2I", "L2I"])];
    let one = |tow: f64, phase: Option<f64>, lli: u8| {
        epoch(
            tow,
            vec![sat_obs(
                C,
                6,
                vec![signal(Code::L2I, Some(2e7), phase, lli)],
            )],
        )
    };
    let epochs = [one(100.0, None, 1), one(101.0, Some(7.0), 0)];
    let (written, _) = written_epochs_304(&epochs, &lists);
    assert_eq!(written.len(), 2);
    let lli = |index: usize| {
        written[index].satellites[0].slots[0]
            .as_ref()
            .map(|s| s.lli)
    };
    assert_eq!(lli(0), Some(1));
    assert_eq!(lli(1), Some(1));
}

// ---------------------------------------------------------------------------------
// parse_obs_304
// ---------------------------------------------------------------------------------

/// The version line of a 3.04 file: `%9.2f%-11s%-20s%-20s%-20s`, `src/rinex.c:2299-2300`.
fn version_line_304() -> String {
    header(
        "     3.04           OBSERVATION DATA    M",
        "RINEX VERSION / TYPE",
    )
}

/// A type list line: the text in columns 1 to 60 and the label `SYS / # / OBS TYPES`
/// (`src/rinex.c:2124-2141`).
fn list_line(content: &str) -> String {
    header(content, "SYS / # / OBS TYPES")
}

/// The header of the made-up 3.04 file: the version line, a line that the parser ignores,
/// the lists of G (4 types), J (3 types) and C (14 types: 13 on the first line and 1 on
/// the next), in the order of `syscodes` (`src/rinex.c:137`), and the end.
fn made_up_header_304() -> String {
    let mut text = version_line_304();
    text += &header("made up", "COMMENT");
    text += &list_line("G    4 C1C L1C D1C S1C");
    text += &list_line("J    3 C1C L1C S1C");
    text += &list_line("C   14 C2I L2I D2I S2I C7I L7I D7I S7I C6I L6I D6I S6I C5P");
    text += &list_line("       L5P");
    text += &header("", "END OF HEADER");
    text
}

/// An epoch line of template (c): `"> %04.0f %02.0f %02.0f %02.0f %02.0f %010.7f  %d%3d%21s"`
/// for the made-up date 2021-03-04 05:06.
fn epoch_line_304(second: &str, count: usize) -> String {
    format!("> 2021 03 04 05 06 {second}  0{count:3}{:21}\n", "")
}

/// A record line of template (d): the code and the fields.
fn record_line(code: &str, fields: &[String]) -> String {
    format!("{code}{}\n", fields.concat())
}

/// A blank field: 16 blanks.
fn blank_field() -> String {
    field("", ' ', ' ')
}

/// The made-up file: epoch 1 with G01, J01 and C05 and epoch 2 with G03. G01 has the
/// values of the 2.11 test with the LLI 1 on the phase. J01 has the LLI 2 on its phase.
/// C05 has blank fields except the first and the last, which has the LLI 3 and a negative
/// value.
fn made_up_file_304() -> String {
    let mut text = made_up_header_304();
    text += &epoch_line_304("07.5000000", 3);
    text += &record_line(
        "G01",
        &[
            field("21000123.456", ' ', ' '),
            field("110000000.250", '1', ' '),
            field("-1500.500", ' ', ' '),
            blank_field(),
        ],
    );
    text += &record_line(
        "J01",
        &[
            field("20999999.999", ' ', ' '),
            field("-0.500", '2', ' '),
            field("42.000", ' ', ' '),
        ],
    );
    let mut c05 = vec![field("21000123.456", ' ', ' ')];
    c05.extend((0..12).map(|_| blank_field()));
    c05.push(field("-0.500", '3', ' '));
    text += &record_line("C05", &c05);
    text += &epoch_line_304("37.5000000", 1);
    text += &record_line(
        "G03",
        &[
            blank_field(),
            blank_field(),
            blank_field(),
            field("42.000", ' ', ' '),
        ],
    );
    text
}

fn text_304(file: &str) -> convbin::Obs304Text {
    match parse_obs_304(file) {
        Ok(parsed) => parsed,
        Err(_) => panic!("the made-up text must parse"),
    }
}

fn error_304(text: &str) -> String {
    match parse_obs_304(text) {
        Ok(_) => panic!("the made-up text must not parse"),
        Err(error) => error,
    }
}

/// The text of `made_up_file_304` with one change; the change must match exactly once.
fn changed_304(old: &str, new: &str) -> String {
    let file = made_up_file_304();
    assert_eq!(file.matches(old).count(), 1, "the change must match once");
    file.replacen(old, new, 1)
}

#[track_caller]
fn assert_rule_304(text: &str, rule: &str, reason: &str) {
    check_rule(&error_304(text), rule, reason);
}

/// The made-up header lines `lines`, the version line before them and the end after them,
/// then `body`: for the cases of the rules W2 and W3.
fn file_with_lists(lines: &[&str], body: &str) -> String {
    let mut text = version_line_304();
    for line in lines {
        text += &list_line(line);
    }
    text += &header("", "END OF HEADER");
    text + body
}

/// Source: templates (c), (d) and (b) of section 10 of `testdata/reference/commands.txt`
/// and the header lines of `src/rinex.c:2124-2141`, written by hand. J01 is the first
/// QZSS satellite code (PRN 193 in the library) and C05 is BeiDou PRN 5.
#[test]
fn parse_obs_304_reads_types_epochs_satellites_and_fields() {
    let parsed = text_304(&made_up_file_304());
    // The lists in the order of the file; the 14 types of C come from two lines.
    let order: Vec<System> = parsed.types.iter().map(|(system, _)| *system).collect();
    assert_eq!(order, [G, J, C]);
    assert_eq!(parsed.types_of(G), ["C1C", "L1C", "D1C", "S1C"]);
    assert_eq!(parsed.types_of(J), ["C1C", "L1C", "S1C"]);
    assert_eq!(
        parsed.types_of(C),
        [
            "C2I", "L2I", "D2I", "S2I", "C7I", "L7I", "D7I", "S7I", "C6I", "L6I", "D6I", "S6I",
            "C5P", "L5P"
        ]
    );
    assert!(parsed.types_of(R).is_empty());
    // Calendars and satellites.
    assert_eq!(parsed.epochs.len(), 2);
    assert_eq!(parsed.epochs[0].calendar, [2021.0, 3.0, 4.0, 5.0, 6.0, 7.5]);
    assert_eq!(
        parsed.epochs[1].calendar,
        [2021.0, 3.0, 4.0, 5.0, 6.0, 37.5]
    );
    assert_eq!(
        parsed.epochs[0].satellites,
        [satellite(G, 1), satellite(J, 193), satellite(C, 5)]
    );
    assert_eq!(parsed.epochs[1].satellites, [satellite(G, 3)]);
    // Fields of G01: value, LLI, blank.
    let g01 = &parsed.epochs[0].fields[0];
    assert_eq!(g01.len(), 4);
    assert_eq!((g01[0].value, g01[0].lli), (Some(21000123.456), None));
    assert_eq!((g01[1].value, g01[1].lli), (Some(110000000.25), Some(1)));
    assert_eq!((g01[2].value, g01[2].lli), (Some(-1500.5), None));
    assert_eq!((g01[3].value, g01[3].lli), (None, None));
    assert!(g01.iter().all(|f| f.deviation_blank));
    // J01: the LLI 2 on the phase, a negative value.
    let j01 = &parsed.epochs[0].fields[1];
    assert_eq!((j01[1].value, j01[1].lli), (Some(-0.5), Some(2)));
    assert_eq!((j01[2].value, j01[2].lli), (Some(42.0), None));
    // C05: 14 fields, the first has a value, the last has the LLI 3 and a negative value.
    let c05 = &parsed.epochs[0].fields[2];
    assert_eq!(c05.len(), 14);
    assert_eq!((c05[0].value, c05[0].lli), (Some(21000123.456), None));
    assert!(
        c05[1..13]
            .iter()
            .all(|f| f.value.is_none() && f.lli.is_none())
    );
    assert_eq!((c05[13].value, c05[13].lli), (Some(-0.5), Some(3)));
    // Epoch 2: G03 has only the last field.
    let g03 = &parsed.epochs[1].fields[0];
    assert_eq!(g03[3].value, Some(42.0));
    assert!(g03[..3].iter().all(|f| f.value.is_none()));
}

/// CR LF line ends give the same result (rule V1), and a file with no epoch is a file.
#[test]
fn parse_obs_304_accepts_crlf_and_a_file_with_no_epoch() {
    let file = made_up_file_304();
    let plain = text_304(&file);
    let crlf = text_304(&file.replace('\n', "\r\n"));
    assert_eq!(crlf.epochs.len(), plain.epochs.len());
    assert_eq!(crlf.epochs[0].satellites, plain.epochs[0].satellites);
    assert_eq!(crlf.types_of(C), plain.types_of(C));
    assert!(text_304(&made_up_header_304()).epochs.is_empty());
}

/// Rule V1 (the same function as for the 2.11 file): a byte outside the printable range
/// and a text that does not end with LF.
#[test]
fn parse_obs_304_v1_bytes_and_line_ends() {
    assert_rule_304(&changed_304("G01", "G\t1"), "V1", V1_BYTE);
    let file = made_up_file_304();
    assert_rule_304(file.trim_end_matches('\n'), "V1", V1_LF);
}

/// Rule W1: the label and the version (`src/rinex.c:2299-2300`).
#[test]
fn parse_obs_304_w1_version_line() {
    assert_rule_304(
        &changed_304("RINEX VERSION / TYPE", "RINEX VERSION / TYPO"),
        "W1",
        "line 1 has no version label",
    );
    assert_rule_304(
        &changed_304("     3.04  ", "     3.02  "),
        "W1",
        "the version is not 3.04",
    );
    // The version text is right aligned in 9 columns: no blank, no match.
    assert_rule_304(
        &changed_304("     3.04  ", "3.04       "),
        "W1",
        "the version is not 3.04",
    );
}

/// Rule W2: the type lists (`src/rinex.c:2121-2142`), one case for each check.
#[test]
fn parse_obs_304_w2_type_lists() {
    let case = |lines: &[&str], reason: &str| {
        assert_rule_304(&file_with_lists(lines, ""), "W2", reason);
    };
    case(&["       C1C"], "a continuation line has no open type list");
    case(
        &[
            "G   14 C1C L1C D1C S1C C2L L2L D2L S2L C5Q L5Q D5Q S5Q C1W",
            "J    1 C1C",
        ],
        "a type list starts while another list is open",
    );
    case(
        &["G    1 C1C", "G    1 L1C"],
        "the system already has a type list",
    );
    case(
        &["J    1 C1C", "G    1 C1C"],
        "the system is out of the order of the lists",
    );
    case(&["X    1 C1C"], "the system letter is not one of the file");
    case(
        &["Gx   1 C1C"],
        "columns 2 and 3 of a list start are not blank",
    );
    case(
        &["G    x C1C"],
        "the type count is not a number of 1 or more",
    );
    case(&["G    0"], "the type count is not a number of 1 or more");
    case(
        &["G    4 C1C L1C D1C"],
        "the line has fewer types than it should",
    );
    case(
        &["G    3 C1C L1C D1C S1C"],
        "the line has more types than it should",
    );
    case(&["G    1C1C"], "a type is not in its columns");
    case(
        &["G    1 X1C"],
        "a type is not a kind, a digit and an upper case letter",
    );
    case(
        &["G    1 C1c"],
        "a type is not a kind, a digit and an upper case letter",
    );
    case(
        &["G    1 C1 "],
        "a type is not a kind, a digit and an upper case letter",
    );
    case(&["G    2 C1C C1C"], "a type is listed twice");
    case(
        &[
            "G   14 C1C L1C D1C S1C C2L L2L D2L S2L C5Q L5Q D5Q S5Q C1W",
            "  x    L1W",
        ],
        "a continuation line does not start with 6 blanks",
    );
    // A continuation line with 2 types where only 1 is missing, and a continuation line
    // that repeats a type of the first line.
    case(
        &[
            "G   14 C1C L1C D1C S1C C2L L2L D2L S2L C5Q L5Q D5Q S5Q C1W",
            "       L1W D1W",
        ],
        "the line has more types than it should",
    );
    case(
        &[
            "G   14 C1C L1C D1C S1C C2L L2L D2L S2L C5Q L5Q D5Q S5Q C1W",
            "       C1C",
        ],
        "a type is listed twice",
    );
}

/// Rule W3: the end of the header.
#[test]
fn parse_obs_304_w3_end_of_header() {
    let no_end = version_line_304() + &list_line("G    1 C1C");
    assert_rule_304(&no_end, "W3", "no END OF HEADER");
    assert_rule_304(
        &file_with_lists(
            &["G   14 C1C L1C D1C S1C C2L L2L D2L S2L C5Q L5Q D5Q S5Q C1W"],
            "",
        ),
        "W3",
        "a type list is open at the end of the header",
    );
    assert_rule_304(
        &file_with_lists(&[], ""),
        "W3",
        "no type list before the end of the header",
    );
}

/// Rule W4: the epoch line (template (c)), one case for each check.
#[test]
fn parse_obs_304_w4_epoch_line() {
    let line = "> 2021 03 04 05 06 07.5000000  0  3";
    assert_rule_304(
        &changed_304(line, "> 2021 03 04 05 06 07.5000000  0  3 "),
        "W4",
        "the epoch line is not 56 columns",
    );
    assert_rule_304(
        &changed_304(line, "* 2021 03 04 05 06 07.5000000  0  3"),
        "W4",
        "the epoch line does not start with >",
    );
    assert_rule_304(
        &changed_304(line, ">-2021 03 04 05 06 07.5000000  0  3"),
        "W4",
        "a separator column is not blank",
    );
    assert_rule_304(
        &changed_304(line, "> 2021 03 04 05 06 07.5000000 x0  3"),
        "W4",
        "a separator column is not blank",
    );
    assert_rule_304(
        &changed_304(line, "> 20x1 03 04 05 06 07.5000000  0  3"),
        "W4",
        "a date or time field is not all digits",
    );
    let bad_second = "the second is not dd.ddddddd";
    assert_rule_304(
        &changed_304(line, "> 2021 03 04 05 06 07.500000x  0  3"),
        "W4",
        bad_second,
    );
    assert_rule_304(
        &changed_304(line, "> 2021 03 04 05 06 7.50000000  0  3"),
        "W4",
        bad_second,
    );
    assert_rule_304(
        &changed_304(line, "> 2021 13 04 05 06 07.5000000  0  3"),
        "W4",
        "the time is not a calendar time",
    );
    let bad_count = "the satellite count is not a number of 1 or more";
    assert_rule_304(
        &changed_304(line, "> 2021 03 04 05 06 07.5000000  0  0"),
        "W4",
        bad_count,
    );
    assert_rule_304(
        &changed_304(line, "> 2021 03 04 05 06 07.5000000  0  x"),
        "W4",
        bad_count,
    );
}

/// Rule W5: the event flag must be 0 (`src/rinex.c:2522`).
#[test]
fn parse_obs_304_w5_event_flag() {
    assert_rule_304(
        &changed_304("07.5000000  0  3", "07.5000000  1  3"),
        "W5",
        "the event flag is not 0",
    );
}

/// Rule W6: the record lines (template (d)), one case for each check.
#[test]
fn parse_obs_304_w6_record_lines() {
    // The count says 2 lines of epoch 2, but the file ends after 1.
    assert_rule_304(
        &changed_304("37.5000000  0  1", "37.5000000  0  2"),
        "W6",
        "the file ends inside the record lines",
    );
    assert_rule_304(
        &changed_304("\nG03", "\nG0x"),
        "W6",
        "a record line does not start with a satellite code",
    );
    // An SBAS satellite: the file has no list for SBAS.
    assert_rule_304(
        &changed_304("\nG03", "\nS20"),
        "W6",
        "the system of a record line has no type list",
    );
    // A line one column short, and one column long.
    let last = made_up_file_304();
    let short = last
        .strip_suffix(" \n")
        .expect("the last field ends with blanks");
    assert_rule_304(
        &format!("{short}\n"),
        "W6",
        "a record line has another number of columns",
    );
    assert_rule_304(
        &format!("{}  \n", last.trim_end_matches('\n')),
        "W6",
        "a record line has another number of columns",
    );
}

/// Rule W7: each field of a record line passes `parse_field` (template (b)).
#[test]
fn parse_obs_304_w7_fields() {
    let bad_field = "a field is not a value, an LLI and a deviation";
    // A value with 2 decimals, an LLI of 8 and a deviation of 0.
    assert_rule_304(
        &changed_304("G01  21000123.456", "G01  21000123.45 "),
        "W7",
        bad_field,
    );
    assert_rule_304(
        &changed_304(
            &field("110000000.250", '1', ' '),
            &field("110000000.250", '8', ' '),
        ),
        "W7",
        bad_field,
    );
    assert_rule_304(&changed_304("-1500.500  ", "-1500.500 0"), "W7", bad_field);
}

/// The error text names the rule and a line number and holds nothing of the line (the
/// privacy rule D5 of the record of RR-29).
#[test]
fn parse_obs_304_error_text_holds_no_text_of_the_line() {
    let error = error_304(&changed_304("G01  21000123.456", "G01  2100012x.456"));
    assert!(!error.contains("2100012x"));
    assert!(!error.contains("G01"));
    assert!(error.starts_with("W7 line "));
    let error = error_304(&changed_304("\nG03", "\nGzz"));
    assert!(!error.contains("Gzz"));
    assert!(error.starts_with("W6 line "));
}

// ---------------------------------------------------------------------------------
// signal_kind_value, printed_value_matches, printed_lli
// ---------------------------------------------------------------------------------

/// Source: the switch of `src/rinex.c:2553-2569`: `C` and `P` give the pseudorange (the
/// cases at `src/rinex.c:2554-2555`), `L` the phase, `D` the Doppler, `S` the strength.
/// A value of 0.0 is no value (`src/rinex.c:2359-2361`), and so is a missing value.
#[test]
fn signal_kind_value_follows_the_switch_of_outrnxobsb() {
    let signal = all_four(Code::L1C);
    assert_eq!(signal_kind_value(&signal, 'C'), Some(21_000_000.5));
    assert_eq!(signal_kind_value(&signal, 'P'), Some(21_000_000.5));
    assert_eq!(signal_kind_value(&signal, 'L'), Some(110_000_000.25));
    assert_eq!(signal_kind_value(&signal, 'D'), Some(-1500.5));
    assert_eq!(signal_kind_value(&signal, 'S'), Some(42.0));
    // Another letter is no kind of the file.
    assert_eq!(signal_kind_value(&signal, 'X'), None);
    // 0.0 and a missing value are no value, for each kind.
    let zero = full_signal(Code::L1C, 0.0, 0.0, 0.0, 0.0, 0);
    let missing = SignalObs {
        code: Code::L1C,
        pseudorange: None,
        phase: None,
        doppler: None,
        snr: None,
        lli: 0,
    };
    for kind in ['C', 'P', 'L', 'D', 'S'] {
        assert_eq!(signal_kind_value(&zero, kind), None);
        assert_eq!(signal_kind_value(&missing, kind), None);
    }
}

/// Source: `src/rinex.c:2363`: C prints `fmod(obs,1e9)` with 3 decimals, so the printed
/// value is the remainder to within 0.51 of the last digit. `fmod` keeps the sign of the
/// dividend. The value is a multiple of 1e9 plus 21.5.
#[test]
fn printed_value_matches_compares_the_remainder_to_the_last_digit() {
    let value = OBS_MODULUS + 21.5;
    assert!(printed_value_matches(value, 21.5));
    assert!(printed_value_matches(value, 21.5 + 0.0005));
    assert!(!printed_value_matches(value, 21.5 + 0.0006));
    assert!(!printed_value_matches(value, 21.5 - 0.0006));
    // The remainder of a negative value is negative.
    assert!(printed_value_matches(-value, -21.5));
    assert!(!printed_value_matches(-value, 21.5));
    // A value below 1e9 is printed as it is.
    assert!(printed_value_matches(21.5, 21.5));
    assert!(!printed_value_matches(21.5, value));
}

/// Source: `src/rinex.c:2565`: only a phase field passes the LLI; `src/rinex.c:2559`,
/// `src/rinex.c:2568-2569`: the other kinds pass -1, which gives a blank
/// (`src/rinex.c:2365-2370`). The digit is `lli & 7` and a 0 is a blank. The LLI 13 has
/// the bits 1, 4 and 8, and the bit 8 is not kept.
#[test]
fn printed_lli_is_the_masked_digit_of_a_phase_field_only() {
    let with_lli = |lli: u8| signal(Code::L1C, Some(2e7), Some(3.0), lli);
    let five = with_lli(5);
    assert_eq!(printed_lli(Some(&five), 'L'), Some(5));
    for kind in ['C', 'P', 'D', 'S'] {
        assert_eq!(printed_lli(Some(&five), kind), None);
    }
    assert_eq!(printed_lli(Some(&with_lli(13)), 'L'), Some(5));
    assert_eq!(printed_lli(Some(&with_lli(8)), 'L'), None);
    assert_eq!(printed_lli(Some(&with_lli(0)), 'L'), None);
    assert_eq!(printed_lli(None, 'L'), None);
}

// ---------------------------------------------------------------------------------
// The options of runs 4 and 5 and the premises of the live inputs (task RR-35)
// ---------------------------------------------------------------------------------

/// A4. The expected systems are written by hand from the letters of `-sys`:
/// `G,R,E` and `G,R,E,J,C` (`app/consapp/rnx2rtkp/rnx2rtkp.c:145-149`). The other options
/// are the library defaults (`src/rtkcmn.c:204-226`).
#[test]
fn options_of_runs_4_and_5() {
    let defaults = SppOptions::default();
    let run_4 = options_of(&RUN_4_SYSTEMS);
    let run_5 = options_of(&RUN_5_SYSTEMS);
    assert_eq!(
        run_4.systems,
        [System::Gps, System::Glonass, System::Galileo]
    );
    assert_eq!(
        run_5.systems,
        [
            System::Gps,
            System::Glonass,
            System::Galileo,
            System::Qzss,
            System::BeiDou
        ]
    );
    for options in [&run_4, &run_5] {
        assert_eq!(options.elevation_mask, defaults.elevation_mask);
        assert_eq!(options.raim, defaults.raim);
    }
    assert_eq!(gps_options().systems, [System::Gps]);
}

/// A5. The selection is made from the list `[L1B, L1C]` for Galileo, so the list order is
/// not the priority: Galileo `CABXZ` (`src/rtkcmn.c:273`) puts `C` first, as `set_index`
/// does (`src/rinex.c:1026-1036`). SPP reads slot 0 only (`src/pntpos.c:118`).
#[test]
fn same_code_choice_rules() {
    let mut selection = CodeSelection::default();
    selection.select(System::Galileo, &[Code::L1B, Code::L1C]);
    selection.select(System::Gps, &[Code::L1C]);
    let range = |code: Code, value: f64| signal(code, Some(value), None, 0);
    let both = sat_obs(
        System::Galileo,
        5,
        vec![range(Code::L1B, 2.0e7), range(Code::L1C, 2.1e7)],
    );
    let only_b = sat_obs(System::Galileo, 5, vec![range(Code::L1B, 2.0e7)]);
    let only_c = sat_obs(System::Galileo, 5, vec![range(Code::L1C, 2.1e7)]);
    let gps = sat_obs(System::Gps, 3, vec![range(Code::L1C, 2.2e7)]);
    let check = |obs: &SatObs, systems: &[System]| {
        same_code_choice(&epoch(1.0, vec![obs.clone()]), &selection, systems)
    };
    let all = [System::Gps, System::Galileo];
    assert!(check(&both, &all));
    assert!(!check(&only_b, &all));
    assert!(check(&only_c, &all));
    assert!(check(&only_b, &[System::Gps]));
    assert!(check(&gps, &all));
}

/// A6. The source is `satexclude` for GLONASS: out when `(svh & 9) != 0` or
/// `(svh & 6) == 4` (`src/rtkcmn.c:543-547`), applied to `svh` and to `svh & 1`, the part
/// that the writer keeps in a file below version 3.05 (`src/rinex.c:2975`). `svh` 0 is
/// healthy both ways; 1 and 9 are out both ways; 8 is out live and healthy in the file; 4
/// is out live (`(4 & 6) == 4`) and healthy in the file; 2 is healthy both ways (`(2 & 6)`
/// is 2).
#[test]
fn glonass_health_kept_rules() {
    let with_svh = |svh: u32| GlonassEphemeris {
        svh,
        ..made_up_glonass()
    };
    for (svh, kept) in [
        (0, true),
        (1, true),
        (9, true),
        (2, true),
        (8, false),
        (4, false),
    ] {
        assert_eq!(glonass_health_kept(&[&with_svh(svh)]), kept, "svh {svh}");
    }
    let (first, second, third) = (with_svh(0), with_svh(8), with_svh(0));
    assert!(!glonass_health_kept(&[&first, &second, &third]));
    assert!(glonass_health_kept(&[&first, &third]));
    assert!(glonass_health_kept(&[]));
}

/// A7. The source is the whole seconds of `toe` in `uniqgeph` (`src/rtkcmn.c:3027-3029`).
#[test]
fn unique_glonass_toe_rules() {
    let with = |prn: u8, tow: f64| GlonassEphemeris {
        satellite: satellite(System::Glonass, prn),
        toe: week_time(99, tow),
        ..made_up_glonass()
    };
    assert!(!unique_glonass_toe(&[with(7, 10.0), with(7, 10.0)]));
    assert!(unique_glonass_toe(&[with(7, 10.0), with(7, 40.0)]));
    assert!(unique_glonass_toe(&[with(7, 10.0), with(8, 10.0)]));
    // The same whole second, another fraction.
    assert!(!unique_glonass_toe(&[with(7, 10.0), with(7, 10.5)]));
    assert!(unique_glonass_toe(&[]));
}

/// A8. The source is the writer of the GLONASS record: line 2 keeps `svh & 1`
/// (`src/rinex.c:2975`, read back at `:1348`); a file of version 3.05 or later also keeps
/// `(svh >> 1) & 7` in line 5 (`src/rinex.c:2994`), which the reader puts back with `<< 1`
/// (`src/rinex.c:1356`), so bits 0 to 3 stay and bit 4 and above are lost. The expected
/// values are written by hand from these lines. `RINEX_VERSION` (211) and
/// `RINEX_VERSION_304` are below 305.
#[test]
fn glonass_file_svh_rules() {
    assert_eq!(RINEX_VERSION_305, 305);
    let cases: [(u32, u32, u32); 9] = [
        // (svh, kept below 3.05, kept from 3.05)
        (0, 0, 0),
        (1, 1, 1),
        (2, 0, 2),
        (4, 0, 4),
        (8, 0, 8),
        (9, 1, 9),
        (15, 1, 15),
        (16, 0, 0),
        (17, 1, 1),
    ];
    for (svh, below, from) in cases {
        assert_eq!(
            glonass_file_svh(svh, RINEX_VERSION),
            below,
            "svh {svh} 2.11"
        );
        assert_eq!(
            glonass_file_svh(svh, RINEX_VERSION_304),
            below,
            "svh {svh} 3.04"
        );
        assert_eq!(
            glonass_file_svh(svh, RINEX_VERSION_305),
            from,
            "svh {svh} 3.05"
        );
    }
}
