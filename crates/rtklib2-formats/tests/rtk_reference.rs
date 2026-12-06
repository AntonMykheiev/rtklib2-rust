//! The RTK reference tests of slice S4 (epic RR-62): what the engine gets as input, and
//! later what it gives, against the stored output of the C program `rnx2rtkp` built from the
//! reference commit.
//!
//! Source of every expected value: the stored C output of tasks RR-63 and RR-76 under
//! `testdata/reference/` (`.pos` files and trace extracts), described in
//! `testdata/reference/commands.txt`, sections 13 to 15, and the counts named in the record
//! of task RR-74. A test here is a rule (an assert) or information (a print); the comment of
//! each test says which. The end-to-end tests of the engine (RR-68) compare the `.pos` files
//! of the runs `rtk_gps_nodyn` and `rtk_gps_static` (all epochs) and `rtk_gps_kin` (epoch 0).

mod common;

mod rtk_harness;

use std::collections::BTreeMap;

use common::{
    DEVIATION_BOUND, Largest, POSITION_BOUND, PointErrorMessage, PosDifference,
    RTK_KINEMATIC_DEVIATION_BOUND, RTK_RUNS, RtkMessage, RtkTraceEpoch, RtkTraceLine, TIME_BOUND,
    assert_rtk_pos_line, compare_pos_line, conf_value, parse_pos_lines, parse_rtk_trace_extract,
    print_largest, read_rtk_run_file,
};
use rtk_harness::{RtkRun, navsys_systems, pair_base_epochs, read_rtk_run};
use rtklib2_core::Error;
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

/// The options of the engine for a stored run of GPS only with the C defaults, with a check
/// of each key of the stored option file that a field stands for. The value of each key is
/// the one that the C program ran with; the field is named in the comment. Two keys are read:
/// `pos1-posmode` (`kinematic` or `static`, field `mode`) and `pos1-dynamics` (`on` or `off`,
/// field `dynamics`).
fn gps_pair_options(run: &RtkRun) -> RtkOptions {
    let conf = |key: &str| conf_value(&run.conf, key).trim();
    let mode = match conf("pos1-posmode") {
        "kinematic" => RtkMode::Kinematic,
        "static" => RtkMode::Static,
        other => panic!("pos1-posmode {other:?}"),
    };
    let dynamics = match conf("pos1-dynamics") {
        "on" => true,
        "off" => false,
        other => panic!("pos1-dynamics {other:?}"),
    };
    assert_eq!(conf("pos1-frequency"), "l1+l2"); // frequencies
    assert_eq!(conf("pos1-soltype"), "forward"); // the engine runs forward
    assert_eq!(conf("pos1-elmask"), "15"); // elevation_mask (15 degrees)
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
    options.mode = mode;
    options.dynamics = dynamics;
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

/// A column of the comparison: its name and the difference of one line.
type Column = (&'static str, fn(&PosDifference) -> f64);

/// What the engine gave for each epoch of a run.
struct Outcome {
    results: Vec<Result<Solution, Error>>,
    /// The events of each call.
    events: Vec<Vec<RtkEvent>>,
    /// The event counts of the whole run, see [`event_counts`].
    counts: [usize; 5],
}

/// Runs a new engine over the rover epochs of a run, each with its paired base epoch.
fn run_engine(run: &RtkRun, options: RtkOptions) -> Outcome {
    let mut rtk = Rtk::new(options).expect("valid options");
    let mut outcome = Outcome {
        results: Vec::new(),
        events: Vec::new(),
        counts: [0; 5],
    };
    for (index, epoch) in run.rover.iter().enumerate() {
        let base = run.base_epoch(index).expect("a base epoch for every epoch");
        outcome
            .results
            .push(rtk.solve(epoch, base, &run.base_position, &run.nav));
        event_counts(rtk.events(), &mut outcome.counts);
        outcome.events.push(rtk.events().to_vec());
    }
    outcome
}

/// The counts of the C trace extract of a run, in the order of [`event_counts`].
fn trace_counts(trace: &[RtkTraceEpoch]) -> [usize; 5] {
    let mut counts = [0; 5];
    for line in trace.iter().flat_map(|epoch| &epoch.lines) {
        let index = match line {
            RtkTraceLine::Message {
                message: RtkMessage::PointPositionError(_),
                ..
            } => 0,
            RtkTraceLine::Message {
                message: RtkMessage::OutlierRejected { .. },
                ..
            } => 1,
            RtkTraceLine::Message {
                message: RtkMessage::LargeResidual { .. },
                ..
            } => 2,
            RtkTraceLine::PositionReset { .. } => 3,
            RtkTraceLine::OutageReset { .. } => 4,
            _ => continue,
        };
        counts[index] += 1;
    }
    counts
}

/// The message `point pos error` of each epoch of the C trace extract, `None` for an epoch
/// without it.
fn point_errors(trace: &[RtkTraceEpoch]) -> Vec<Option<PointErrorMessage>> {
    trace
        .iter()
        .map(|epoch| {
            epoch.lines.iter().find_map(|line| match line {
                RtkTraceLine::Message {
                    message: RtkMessage::PointPositionError(message),
                    ..
                } => Some(message.clone()),
                _ => None,
            })
        })
        .collect()
}

/// The columns of the comparison.
const COLUMNS: [Column; 10] = [
    ("time", |d| d.time),
    ("north", |d| d.position[0]),
    ("east", |d| d.position[1]),
    ("up", |d| d.position[2]),
    ("sdn", |d| d.deviations[0]),
    ("sde", |d| d.deviations[1]),
    ("sdu", |d| d.deviations[2]),
    ("sdne", |d| d.deviations[3]),
    ("sdeu", |d| d.deviations[4]),
    ("sdun", |d| d.deviations[5]),
];

/// Prints the information of a run: the largest difference of each column and its epoch (over
/// the epochs in `differences`, given with their epoch index), and the event counts of the
/// engine and of C.
fn print_information(
    name: &str,
    differences: &[(usize, PosDifference)],
    counts: [usize; 5],
    c_counts: [usize; 5],
) {
    for (column, get) in COLUMNS {
        let (at, value) =
            differences
                .iter()
                .map(|(epoch, d)| (*epoch, get(d)))
                .fold(
                    (0, 0.0),
                    |best, item| if item.1 > best.1 { item } else { best },
                );
        println!("{name}: largest difference of {column}: {value:.3e} at epoch {at}");
    }
    println!(
        "{name}: events (point position error, outlier rejected, large residual, position \
         reset, outage reset): port {counts:?}, C {c_counts:?}"
    );
}

/// The rules of a pair of rover and base epochs of a stored run of GPS only (tests A and B).
/// Source: the stored `.pos` file, its trace extract and its option file of the run.
///
/// 1. Without dynamics (C `src/rtkpos.c:2377`) an epoch with a `point pos error` message of
///    the trace gives `Err(BadGeometry)` with the GDOP of the message at one decimal, and
///    the events have `PointPositionFailed`; every other epoch gives `Ok`. With dynamics every
///    epoch gives `Ok`, and an epoch with the message has the event. The number of `Ok`
///    epochs equals the number of lines of the `.pos` file.
/// 2. Each `Ok` epoch is compared with the next line: week, Q, ns, age text and ratio.
/// 3. Time, position and the six deviations are within `TIME_BOUND`, `POSITION_BOUND` and
///    `deviation_bound`.
///
/// Information (printed): the largest difference of each column with its epoch and the event
/// counts of the port and of C.
fn check_pair_run(name: &str, deviation_bound: f64) {
    let run = read_rtk_run(name);
    let lines = parse_pos_lines(&read_rtk_run_file(name, ".pos"));
    let trace = parse_rtk_trace_extract(&read_rtk_run_file(name, "_trace.txt"));
    assert_eq!(trace.len(), EPOCHS);
    assert_eq!(run.rover.len(), EPOCHS);
    let options = gps_pair_options(&run);
    let dynamics = options.dynamics;
    let outcome = run_engine(&run, options);
    let errors = point_errors(&trace);
    let mut next_line = 0;
    let mut differences = Vec::new();
    let mut largest = Largest::default();
    for (index, (result, expected)) in outcome.results.iter().zip(&errors).enumerate() {
        let failed = outcome.events[index]
            .iter()
            .any(|event| matches!(event, RtkEvent::PointPositionFailed { .. }));
        assert_eq!(failed, expected.is_some(), "{name}: epoch {index}: event");
        match (result, expected) {
            (
                Err(Error::BadGeometry { gdop: Some(got) }),
                Some(PointErrorMessage::GdopError { gdop, .. }),
            ) if !dynamics => {
                assert_eq!(
                    format!("{got:.1}"),
                    format!("{gdop:.1}"),
                    "{name}: epoch {index}: gdop"
                );
            }
            (Ok(solution), _) if dynamics || expected.is_none() => {
                let line = lines
                    .get(next_line)
                    .unwrap_or_else(|| panic!("{name}: epoch {index}: no line is left"));
                next_line += 1;
                let d = assert_rtk_pos_line(
                    &format!("{name}: "),
                    index,
                    solution,
                    line,
                    &mut largest,
                    deviation_bound,
                );
                differences.push((index, d));
            }
            _ => panic!("{name}: epoch {index}: {result:?} where C has {expected:?}"),
        }
    }
    assert_eq!(next_line, lines.len(), "{name}: lines of the .pos file");
    print_information(name, &differences, outcome.counts, trace_counts(&trace));
    print_largest(&largest);
}

/// Test A, rule (see [`check_pair_run`]) and information: the run `gps_nodyn` (kinematic, no
/// dynamics): 115 `Ok` epochs and 5 `Err` epochs of C. The bound of the deviations is
/// `RTK_KINEMATIC_DEVIATION_BOUND`.
#[test]
fn rtk_gps_nodyn_agrees_with_the_c_program() {
    check_pair_run("gps_nodyn", RTK_KINEMATIC_DEVIATION_BOUND);
}

/// Test B, rule (see [`check_pair_run`]) and information: the run `gps_static` (static, with
/// dynamics on): 120 `Ok` epochs, the 5 epochs of the message have the event. The bound of the
/// deviations is `DEVIATION_BOUND`.
#[test]
fn rtk_gps_static_agrees_with_the_c_program() {
    check_pair_run("gps_static", DEVIATION_BOUND);
}

/// Test C. Source: the 120 lines of the stored `rtk_gps_kin.pos` (kinematic, dynamics on).
/// Rule: epoch 0 is `Ok` and its line passes the checks of `check_pair_run` with
/// `DEVIATION_BOUND`. Why only epoch 0: with dynamics on and 30 s between the epochs the C
/// filter of this run is ill-conditioned (condition number 2e13 at epoch 2), 69 of its 120 lines
/// print a deviation 0.0000 (a negative variance), and a last bit of the input changes the later
/// epochs. Information (printed, not asserted): the number of `Ok` and `Err` epochs with the
/// kinds of error, the first epoch with a value outside the bounds, the largest difference of
/// each column over the `Ok` epochs 1 to 119 with its epoch, and the event counts.
#[test]
fn rtk_gps_kin_agrees_at_the_first_epoch() {
    let run = read_rtk_run("gps_kin");
    let lines = parse_pos_lines(&read_rtk_run_file("gps_kin", ".pos"));
    let trace = parse_rtk_trace_extract(&read_rtk_run_file("gps_kin", "_trace.txt"));
    assert_eq!(lines.len(), EPOCHS);
    assert_eq!(run.rover.len(), EPOCHS);
    let options = gps_pair_options(&run);
    assert_eq!(options.mode, RtkMode::Kinematic);
    assert!(options.dynamics);
    let outcome = run_engine(&run, options);
    // information
    let mut kinds: BTreeMap<String, usize> = BTreeMap::new();
    let mut differences = Vec::new();
    let mut first_outside = None;
    for (index, (result, line)) in outcome.results.iter().zip(&lines).enumerate() {
        match result {
            Ok(solution) => {
                let d = compare_pos_line(solution, line);
                let outside = d.time > TIME_BOUND
                    || d.position.iter().any(|v| *v > POSITION_BOUND)
                    || d.deviations.iter().any(|v| *v > DEVIATION_BOUND)
                    || !d.same_week
                    || !d.same_q
                    || !d.same_satellites;
                if outside && first_outside.is_none() {
                    first_outside = Some(index);
                }
                if index >= 1 {
                    differences.push((index, d));
                }
            }
            Err(error) => *kinds.entry(format!("{error:?}")).or_default() += 1,
        }
    }
    println!(
        "gps_kin: Ok epochs {}, Err epochs {}: {kinds:?}",
        outcome.results.iter().filter(|r| r.is_ok()).count(),
        outcome.results.iter().filter(|r| r.is_err()).count(),
    );
    println!("gps_kin: first epoch with a value outside the bounds: {first_outside:?}");
    print_information(
        "gps_kin",
        &differences,
        outcome.counts,
        trace_counts(&trace),
    );
    // rule
    let solution = outcome.results[0]
        .as_ref()
        .unwrap_or_else(|error| panic!("epoch 0: {error}"));
    let mut largest = Largest::default();
    assert_rtk_pos_line(
        "gps_kin: ",
        0,
        solution,
        &lines[0],
        &mut largest,
        DEVIATION_BOUND,
    );
    print_largest(&largest);
}
