//! CI tests of the C rules of convbin and of the parser of the 2.11 observation file
//! (`tests/convbin/mod.rs`, task RR-29, stage 2). They use made-up data that each test
//! builds and never read the local test data folder.
//!
//! The source of each expected value is named at the test: a C line of the reference
//! commit 62d4677 (`reference/RTKLIB-EX`) worked by hand, or the templates (a) and (b)
//! of section 10 of `testdata/reference/commands.txt`. No expected value comes from the
//! code under test.

mod convbin;

use convbin::{
    MAXOBS, NFREQ, RINEX_VERSION, SECOND_DECIMALS, SLOTS, TTOL, VALUE_DECIMALS, WrittenEpoch,
    c_slot, c_slots, decode_ubx_log, parse_obs_211, print_bound, rinex2_slot, written_epochs,
};
use rtklib2_core::obs::{ObsEpoch, SatObs, SignalObs};
use rtklib2_core::sat::{Satellite, System};
use rtklib2_core::signal::Code;
use rtklib2_core::time::Time;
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
/// no frame, a GLONASS SFRBX before the first epoch (no navigation event, no error), a
/// RAWX of week 0 (no epoch), a frame with a bad checksum (skipped) and two RAWX with no
/// measurement (two epochs, no satellite, in log order).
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
    let error = error_of(text);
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
