//! The RTK reference tests of slice S4 (epic RR-62): what the engine gets as input, and
//! later what it gives, against the stored output of the C program `rnx2rtkp` built from the
//! reference commit.
//!
//! Source of every expected value: the stored C output of task RR-63 under
//! `testdata/reference/` (`.pos` files and trace extracts), described in
//! `testdata/reference/commands.txt`, sections 13 to 15, and the counts named in the record
//! of task RR-74. A test here is a rule (an assert) or information (a print); the comment of
//! each test says which. The end-to-end test of the engine (RR-68) compares the `.pos` file
//! of the run `rtk_gps_kin`.

mod common;

mod rtk_harness;

use common::{
    Largest, PosDifference, RTK_RUNS, assert_rtk_pos_line, compare_pos_line, conf_value,
    parse_pos_lines, parse_rtk_trace_extract, print_largest, read_rtk_run_file,
};
use rtk_harness::{RtkRun, navsys_systems, pair_base_epochs, read_rtk_run};
use rtklib2_core::obs::ObsEpoch;
use rtklib2_core::rtk::{Rtk, RtkEvent, RtkMode, RtkOptions};
use rtklib2_core::sat::System;
use rtklib2_core::spp::Solution;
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
/// 298-299; the trace has one message `no base station observation data`); in the other 19
/// runs every rover epoch has a base epoch.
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

/// The options of the engine for a stored run of GPS only with the C defaults, with a check
/// of each key of the stored option file that a field stands for. The value of each key is
/// the one that the C program ran with; the field is named in the comment.
fn gps_kin_options(run: &RtkRun) -> RtkOptions {
    let conf = |key: &str| conf_value(&run.conf, key).trim();
    assert_eq!(conf("pos1-posmode"), "kinematic"); // mode
    assert_eq!(conf("pos1-frequency"), "l1+l2"); // frequencies
    assert_eq!(conf("pos1-soltype"), "forward"); // the engine runs forward
    assert_eq!(conf("pos1-elmask"), "15"); // elevation_mask (15 degrees)
    assert_eq!(conf("pos1-dynamics"), "on"); // dynamics
    assert_eq!(conf("pos1-ionoopt"), "brdc"); // ionosphere (Off)
    assert_eq!(conf("pos1-tropopt"), "saas"); // troposphere (Model)
    assert_eq!(conf("pos1-posopt5"), "off"); // raim
    assert_eq!(conf("pos1-navsys"), "1"); // systems (GPS)
    assert_eq!(conf("pos2-armode"), "off"); // no ambiguity resolution
    assert_eq!(conf("pos2-arthres1"), "0.25"); // acceleration_variance_limit
    assert_eq!(conf("pos2-arlockcnt"), "0"); // min_lock
    assert_eq!(conf("pos2-aroutcnt"), "20"); // max_outage
    assert_eq!(conf("pos2-maxage"), "30"); // max_age
    assert_eq!(conf("pos2-slipthres"), "0.05"); // slip_threshold_gf
    assert_eq!(conf("pos2-dopthres"), "0"); // slip_threshold_doppler (None)
    assert_eq!(conf("pos2-rejphase"), "5"); // max_innovation_phase
    assert_eq!(conf("pos2-rejcode"), "30"); // max_innovation_code
    assert_eq!(conf("pos2-niter"), "1"); // iterations
    assert_eq!(conf("pos2-baselen"), "0"); // baseline (None)
    assert_eq!(conf("pos2-basesig"), "0"); // baseline (None)
    assert_eq!(conf("out-outsingle"), "off"); // output_single
    assert_eq!(conf("misc-timeinterp"), "off"); // interpolate_base
    for key in [
        "stats-eratio1",
        "stats-eratio2",
        "stats-eratio5",
        "stats-eratio6",
    ] {
        assert_eq!(conf(key), "300"); // error_ratio
    }
    assert_eq!(conf("stats-errphase"), "0.003"); // phase_error
    assert_eq!(conf("stats-errphaseel"), "0.003"); // phase_error_elevation
    assert_eq!(conf("stats-errphasebl"), "0"); // phase_error_baseline
    assert_eq!(conf("stats-snrmax"), "52"); // snr_max
    assert_eq!(conf("stats-errsnr"), "0"); // snr_error
    assert_eq!(conf("stats-stdbias"), "30"); // bias_std
    assert_eq!(conf("stats-stdiono"), "0.03"); // ionosphere_std
    assert_eq!(conf("stats-stdtrop"), "0.3"); // troposphere_std
    assert_eq!(conf("stats-prnaccelh"), "0.1"); // acceleration_noise_horizontal
    assert_eq!(conf("stats-prnaccelv"), "0.01"); // acceleration_noise_vertical
    assert_eq!(conf("stats-prnbias"), "0.0001"); // bias_noise
    assert_eq!(conf("stats-prniono"), "0.001"); // ionosphere_noise
    assert_eq!(conf("stats-prntrop"), "0.0001"); // troposphere_noise
    assert_eq!(conf("stats-clkstab"), "5e-12"); // clock_stability
    assert_eq!(run.systems, vec![System::Gps]);
    let mut options = RtkOptions::default();
    options.systems = run.systems.clone();
    assert_eq!(options.mode, RtkMode::Kinematic);
    options
}

/// The number of events of the kinds that the stored trace extract counts (RR-68 F7): point
/// position errors, rejected outliers, large residuals, position resets and outage resets.
fn event_counts(events: &[RtkEvent], counts: &mut [usize; 5]) {
    for event in events {
        let index = match event {
            RtkEvent::PointPositionFailed { .. } => 0,
            RtkEvent::OutlierRejected { .. } => 1,
            RtkEvent::LargeResidual { .. } => 2,
            RtkEvent::PositionReset { .. } => 3,
            RtkEvent::OutageReset { .. } => 4,
            _ => continue,
        };
        counts[index] += 1;
    }
}

/// The index of the largest value of a column and the value.
fn largest_at(
    differences: &[PosDifference],
    column: impl Fn(&PosDifference) -> f64,
) -> (usize, f64) {
    differences
        .iter()
        .enumerate()
        .map(|(index, d)| (index, column(d)))
        .fold(
            (0, 0.0),
            |best, item| if item.1 > best.1 { item } else { best },
        )
}

/// Rule and information. Source: the 120 lines of the stored `rtk_gps_kin.pos` (RR-63; C
/// `rtkpos`, `relpos` and `outsols`, `src/solution.c:1725`). Rule: `solve` gives `Ok` for each
/// of the 120 rover epochs (the file has 120 lines); the line `k` belongs to the epoch `k`
/// and has the same week, Q, ns and age text and the ratio 0.0; time, position and the six
/// deviations are within the bounds of `common/mod.rs` (start values for RTK, not tested
/// before this test). Information (printed, not asserted): the largest difference of each
/// column and its epoch, the number of lines of each Q, and the number of events of the kinds
/// that the trace extract counts.
#[test]
fn rtk_gps_kin_agrees_with_the_c_program() {
    let run = read_rtk_run("gps_kin");
    let lines = parse_pos_lines(&read_rtk_run_file("gps_kin", ".pos"));
    assert_eq!(lines.len(), EPOCHS);
    assert_eq!(run.rover.len(), EPOCHS);
    let mut rtk = Rtk::new(gps_kin_options(&run)).expect("valid options");
    let mut results: Vec<Result<Solution, rtklib2_core::Error>> = Vec::new();
    let mut counts = [0; 5];
    for (index, epoch) in run.rover.iter().enumerate() {
        let base = run.base_epoch(index).expect("a base epoch for every epoch");
        results.push(rtk.solve(epoch, base, &run.base_position, &run.nav));
        event_counts(rtk.events(), &mut counts);
    }
    // information
    let differences: Vec<PosDifference> = results
        .iter()
        .zip(&lines)
        .filter_map(|(result, line)| result.as_ref().ok().map(|s| compare_pos_line(s, line)))
        .collect();
    let columns: [(&str, Box<dyn Fn(&PosDifference) -> f64>); 10] = [
        ("time", Box::new(|d| d.time)),
        ("north", Box::new(|d| d.position[0])),
        ("east", Box::new(|d| d.position[1])),
        ("up", Box::new(|d| d.position[2])),
        ("sdn", Box::new(|d| d.deviations[0])),
        ("sde", Box::new(|d| d.deviations[1])),
        ("sdu", Box::new(|d| d.deviations[2])),
        ("sdne", Box::new(|d| d.deviations[3])),
        ("sdeu", Box::new(|d| d.deviations[4])),
        ("sdun", Box::new(|d| d.deviations[5])),
    ];
    for (name, column) in &columns {
        let (index, value) = largest_at(&differences, column);
        println!("largest difference of {name}: {value:.3e} at epoch {index}");
    }
    let mut status_counts = [0; 7];
    for solution in results.iter().flatten() {
        status_counts[usize::from(solution.status.q())] += 1;
    }
    println!(
        "epochs with a solution: {}; lines of Q 2: {}, Q 4: {}, Q 5: {}",
        results.iter().filter(|r| r.is_ok()).count(),
        status_counts[2],
        status_counts[4],
        status_counts[5]
    );
    println!(
        "events: point position error {}, outlier rejected {}, large residual {}, \
         position reset {}, outage reset {}",
        counts[0], counts[1], counts[2], counts[3], counts[4]
    );
    // rule
    let mut largest = Largest::default();
    for (index, (result, line)) in results.iter().zip(&lines).enumerate() {
        let solution = result
            .as_ref()
            .unwrap_or_else(|error| panic!("epoch {index}: {error}"));
        assert_rtk_pos_line("", index, solution, line, &mut largest);
    }
    print_largest(&largest);
}
