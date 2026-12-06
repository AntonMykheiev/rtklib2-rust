//! The RTK reference tests of slice S4 (epic RR-62): what the engine gets as input, and
//! later what it gives, against the stored output of the C program `rnx2rtkp` built from the
//! reference commit.
//!
//! Source of every expected value: the stored C output of task RR-63 under
//! `testdata/reference/` (`.pos` files and trace extracts), described in
//! `testdata/reference/commands.txt`, sections 13 to 15, and the counts named in the record
//! of task RR-74. A test here is a rule (an assert) or information (a print); the comment of
//! each test says which. RR-68 adds the end-to-end test of the engine to this file.

mod common;

mod rtk_harness;

use common::{RTK_RUNS, parse_pos_lines, parse_rtk_trace_extract, read_rtk_run_file};
use rtk_harness::{RtkRun, navsys_systems, pair_base_epochs, read_rtk_run};
use rtklib2_core::obs::ObsEpoch;
use rtklib2_core::sat::System;
use rtklib2_core::time::Time;

/// Number of epochs of every run and of every trace extract (RR-63, `commands.txt`,
/// section 14).
const EPOCHS: usize = 120;

/// The number of records of `epoch` of the systems `systems`.
fn records_in(epoch: &ObsEpoch, systems: &[System]) -> usize {
    epoch
        .satellites
        .iter()
        .filter(|sat| systems.contains(&sat.satellite.system()))
        .count()
}

/// Rule. Source: the line `3 rtkpos  : time=%s n=%d` of each stored trace extract (C
/// `src/rtkpos.c:2355`), written after C dropped the records of other systems
/// (`src/postpos.c:457-460`). The rover epoch count, the time text and the record count of
/// rover and paired base epoch equal the extract, for each of the 20 runs.
#[test]
fn rover_epochs_and_records_equal_the_trace_extract_of_every_run() {
    for run_name in RTK_RUNS {
        let run = read_rtk_run(run_name);
        let trace = parse_rtk_trace_extract(&read_rtk_run_file(run_name, "_trace.txt"));
        assert_eq!(trace.len(), EPOCHS, "{run_name}: epochs of the extract");
        assert_eq!(run.rover.len(), trace.len(), "{run_name}: rover epochs");
        for (index, (epoch, expected)) in run.rover.iter().zip(&trace).enumerate() {
            assert_eq!(
                epoch.time.format(3),
                expected.time,
                "{run_name}: time of epoch {index}"
            );
            let base_records = run
                .base_epoch(index)
                .map_or(0, |base| records_in(base, &run.systems));
            assert_eq!(
                records_in(epoch, &run.systems) + base_records,
                expected.records,
                "{run_name}: records of epoch {index}"
            );
        }
    }
}

/// Rule. Source: planner count (RR-74, F7) on the stored files: in `gps_intp` the last
/// rover epoch has no base epoch left (C `src/postpos.c:276-283`, then no base record,
/// 298-299; without dynamics (RR-76) the extract has only the message `point pos error`
/// in that epoch, because `rtkpos` returns at `src/rtkpos.c:2379` before the test of the
/// base records at line 2412); in the other 19 runs every rover epoch has a base epoch.
#[test]
fn only_the_last_epoch_of_gps_intp_has_no_base_epoch() {
    for run_name in RTK_RUNS {
        let run = read_rtk_run(run_name);
        let last = run.rover.len() - 1;
        assert_eq!(run.pairs.len(), run.rover.len(), "{run_name}: pairs");
        for (index, pair) in run.pairs.iter().enumerate() {
            let expected_none = run_name == "gps_intp" && index == last;
            assert_eq!(
                pair.is_none(),
                expected_none,
                "{run_name}: pair of epoch {index}"
            );
        }
    }
}

/// The age text of one epoch, from the difference rover minus base. C stores the `double`
/// difference in a `float` field (`rtk->sol.age=dt;`, `src/rtkpos.c:2030`; `float age`,
/// `src/rtklib.h:934`) and prints it with `%6.2f` (`src/solution.c:1260`, the argument at
/// 1263). The test compares the text without the padding of `%6.2f`. Returns two texts of
/// the same difference: the first is made from the `f32` value (as C), the second from the
/// `f64` value.
fn age_text(run: &RtkRun, index: usize) -> (String, String) {
    let base = run.base_epoch(index).expect("base epoch");
    let dt = run.rover[index].time - base.time;
    (format!("{:.2}", f64::from(dt as f32)), format!("{dt:.2}"))
}

/// Rule: the age column of each of the 120 lines of `rtk_gps_kin.pos` equals the text of
/// the `f32` difference. Information (printed, not asserted): the number of lines where the
/// text of the `f64` difference differs. 7 epochs have a rover minus base time of 0.005 s.
/// With the time difference of the port (`Time - Time`) the `f64` value is above 0.005 on 4
/// of them and below on 3, so the `f64` text differs on 4 lines (measured by this test,
/// 2026-12-06). The `f32` value gives the text of the C file on all 120 lines.
#[test]
fn age_of_gps_kin_is_the_float_difference() {
    let run = read_rtk_run("gps_kin");
    let lines = parse_pos_lines(&read_rtk_run_file("gps_kin", ".pos"));
    assert_eq!(lines.len(), EPOCHS);
    assert_eq!(run.rover.len(), EPOCHS);
    let mut double_differences = 0;
    for (index, line) in lines.iter().enumerate() {
        let (float_text, double_text) = age_text(&run, index);
        assert_eq!(
            float_text,
            format!("{:.2}", line.age),
            "age of line {index}"
        );
        if double_text != float_text {
            double_differences += 1;
        }
    }
    println!("lines where the f64 age text differs from the f32 text: {double_differences}");
}

/// A time of the unit tests: `seconds` of the week 2000.
fn at(seconds: f64) -> Time {
    Time::from_gps_week(2000, 0.0).expect("time") + seconds
}

fn times(seconds: &[f64]) -> Vec<Time> {
    seconds.iter().map(|&s| at(s)).collect()
}

/// Rule. Source: C `src/postpos.c:284-296`: the base epoch is the closest one, and a tie
/// (`dt_next>dt` is false) moves forward.
#[test]
fn closest_base_epoch_moves_forward_on_a_tie() {
    let base = times(&[9.0, 11.0, 30.0]);
    assert_eq!(
        pair_base_epochs(&times(&[10.0]), &base, false),
        vec![Some(1)]
    );
}

/// Rule. Source: C `src/postpos.c:284-296`: the base index of the last epoch is kept and
/// moves forward only; the closest epoch of the three is found step by step.
#[test]
fn closest_base_epoch_picks_the_nearest_and_never_moves_back() {
    let base = times(&[0.0, 30.0, 60.0]);
    assert_eq!(
        pair_base_epochs(&times(&[1.0, 28.0, 59.0]), &base, false),
        vec![Some(0), Some(1), Some(2)]
    );
    // The list of rover times is not sorted on purpose (the harness asks for sorted lists):
    // "never moves back" can only be seen with it. The second rover time (1 s) is closer to
    // the first base epoch, but the index stays. C 286-295 gives the same: `iobsr` is only
    // set forward.
    assert_eq!(
        pair_base_epochs(&times(&[59.0, 1.0]), &base, false),
        vec![Some(2), Some(2)]
    );
    assert_eq!(
        pair_base_epochs(&times(&[59.0, 1.0]), &base, true),
        vec![Some(2), Some(2)]
    );
}

/// Rule. Source: C `src/postpos.c:275-300`: with no base record the epoch has none.
#[test]
fn empty_base_list_gives_no_pair() {
    let rover = times(&[1.0, 2.0]);
    assert_eq!(pair_base_epochs(&rover, &[], false), vec![None, None]);
    assert_eq!(pair_base_epochs(&rover, &[], true), vec![None, None]);
}

/// Rule. Source: C `src/postpos.c:280`: with time interpolation the first base epoch with
/// `timediff(base,rover)>-DTTOL` is taken, `DTTOL` = 0.025 s. A base epoch 0.02 s before the
/// rover is taken; one 0.03 s before is not (no base epoch is left).
#[test]
fn interpolation_takes_the_first_base_epoch_after_rover_minus_tolerance() {
    let base = times(&[100.0]);
    assert_eq!(
        pair_base_epochs(&times(&[100.02]), &base, true),
        vec![Some(0)]
    );
    assert_eq!(pair_base_epochs(&times(&[100.03]), &base, true), vec![None]);
}

/// Rule. Source: C `src/postpos.c:279-283`: the interpolation index moves forward past
/// earlier base epochs; when none is left the entry is `None`.
#[test]
fn interpolation_gives_no_pair_when_no_base_epoch_is_left() {
    assert_eq!(
        pair_base_epochs(&times(&[10.0, 20.0, 30.0]), &times(&[10.0, 20.0]), true),
        vec![Some(0), Some(1), None]
    );
}

/// Rule. Source: C `src/rtklib.h:130-136`: the bits of `pos1-navsys` in the order of the
/// bits; the stored option files have 1 (GPS) and 61 (GPS, GLONASS, Galileo, QZSS, BeiDou;
/// RR-74, F4).
#[test]
fn navsys_bits_give_the_systems_in_the_order_of_the_bits() {
    assert_eq!(navsys_systems(1), vec![System::Gps]);
    assert_eq!(
        navsys_systems(61),
        vec![
            System::Gps,
            System::Glonass,
            System::Galileo,
            System::Qzss,
            System::BeiDou
        ]
    );
    assert_eq!(
        navsys_systems(0x7f),
        vec![
            System::Gps,
            System::Sbas,
            System::Glonass,
            System::Galileo,
            System::Qzss,
            System::BeiDou,
            System::Navic
        ]
    );
    assert!(navsys_systems(0).is_empty());
}
