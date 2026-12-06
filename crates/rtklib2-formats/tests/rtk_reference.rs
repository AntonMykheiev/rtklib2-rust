//! The RTK reference tests of slice S4 (epic RR-62): what the engine gets as input, and
//! later what it gives, against the stored output of the C program `rnx2rtkp` built from the
//! reference commit.
//!
//! Source of every expected value: the stored C output of tasks RR-63 and RR-76 under
//! `testdata/reference/` (`.pos` files, status files and trace extracts), described in
//! `testdata/reference/commands.txt`, sections 13 to 15, and the counts of those files named in the
//! records of tasks RR-74, RR-75, RR-69, RR-70 and RR-80. A test here is a rule (an assert) or information
//! (a print); the comment of each test says which. The end-to-end tests of the engine (RR-68)
//! compare the `.pos` files of the runs `rtk_gps_nodyn` and `rtk_gps_static` (all epochs) and
//! `rtk_gps_kin` (epoch 0).

mod common;

mod rtk_harness;

use std::collections::BTreeMap;

use common::{
    DEVIATION_BOUND, Largest, POSITION_BOUND, PointErrorMessage, PosDifference,
    RTK_KINEMATIC_DEVIATION_BOUND, RTK_RUNS, RtkMessage, RtkTraceEpoch, RtkTraceLine, StatEpoch,
    TIME_BOUND, assert_rtk_pos_line, compare_pos_line, conf_value, parse_pos_lines,
    parse_rtk_trace_extract, parse_stat, print_largest, read_rtk_run_file, satellite_of_c_number,
};
use rtk_harness::{
    FieldLargest, RtkRun, assert_double_differences, assert_events, assert_status_views,
    navsys_systems, pair_base_epochs, pos_solution_lines, pos_solution_text_lines, read_rtk_run,
    solution_from_pos_line,
};
use rtklib2_core::Error;
use rtklib2_core::coord::{ecef_to_geodetic, enu_rotation};
use rtklib2_core::obs::ObsEpoch;
use rtklib2_core::rtk::{
    DoubleDifferencePass, ResidualKind, Rtk, RtkEvent, RtkIonosphere, RtkMode, RtkOptions,
    RtkTroposphere,
};
use rtklib2_core::sat::{Satellite, System};
use rtklib2_core::spp::{Solution, SolutionStatus, Spp, SppOptions};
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
/// the one that the C program ran with; the field is named in the comment. These keys are
/// read and give a field: `pos1-posmode` (`mode`), `pos1-dynamics` (`dynamics`),
/// `pos1-frequency` (`frequencies`), `pos1-elmask` (`elevation_mask`), `pos2-aroutcnt`
/// (`max_outage`), `pos2-maxage` (`max_age`), `pos2-slipthres` (`slip_threshold_gf`),
/// `pos2-rejphase` (`max_innovation_phase`), `pos2-rejcode` (`max_innovation_code`),
/// `pos2-niter` (`iterations`), `pos1-tropopt` (`troposphere`: `saas` is `Model`, `est-ztd`
/// is `Estimate`, `est-ztdgrad` is `EstimateGradient`), `pos1-ionoopt` (`ionosphere`: `brdc` is
/// `Off`, `est-stec` is `Estimate`) and `out-outsingle` (`output_single`).
/// Any other text of them panics. The keys asserted below have the value that the default of
/// `RtkOptions` stands for, except `pos1-navsys` (1: GPS only, field `systems`), and `pos1-soltype`
/// (forward) and `pos2-armode` (off), which have no field (the engine runs forward and has no
/// ambiguity resolution). The other keys of the file are not checked here.
fn gps_pair_options(run: &RtkRun) -> RtkOptions {
    let conf = |key: &str| conf_value(&run.conf, key).trim();
    let number = |key: &str| -> f64 {
        conf(key)
            .parse()
            .unwrap_or_else(|_| panic!("{key} {:?} is not a number", conf(key)))
    };
    let flag = |key: &str| match conf(key) {
        "on" => true,
        "off" => false,
        other => panic!("{key} {other:?}"),
    };
    let mode = match conf("pos1-posmode") {
        "kinematic" => RtkMode::Kinematic,
        "static" => RtkMode::Static,
        other => panic!("pos1-posmode {other:?}"),
    };
    let troposphere = match conf("pos1-tropopt") {
        "saas" => RtkTroposphere::Model,
        "est-ztd" => RtkTroposphere::Estimate,
        "est-ztdgrad" => RtkTroposphere::EstimateGradient,
        other => panic!("pos1-tropopt {other:?}"),
    };
    let ionosphere = match conf("pos1-ionoopt") {
        "brdc" => RtkIonosphere::Off,
        "est-stec" => RtkIonosphere::Estimate,
        other => panic!("pos1-ionoopt {other:?}"),
    };
    let frequencies = match conf("pos1-frequency") {
        "l1" => 1,
        "l1+l2" => 2,
        other => panic!("pos1-frequency {other:?}"),
    };
    // the same bits as the default of `SppOptions` (`spp.rs:281`): degrees to radians
    let elevation_mask = number("pos1-elmask").to_radians();
    let count = |key: &str| -> u32 {
        conf(key)
            .parse()
            .unwrap_or_else(|_| panic!("{key} {:?} is not a count", conf(key)))
    };
    assert_eq!(conf("pos1-soltype"), "forward"); // the engine runs forward
    assert_eq!(conf("pos1-posopt5"), "off"); // raim
    assert_eq!(conf("pos1-navsys"), "1"); // systems (GPS)
    assert_eq!(conf("pos2-armode"), "off"); // no ambiguity resolution
    assert_eq!(conf("pos2-arthres1"), "0.25"); // acceleration_variance_limit
    assert_eq!(conf("pos2-arlockcnt"), "0"); // min_lock
    assert_eq!(conf("pos2-dopthres"), "0"); // slip_threshold_doppler (None)
    assert_eq!(conf("pos2-baselen"), "0"); // baseline (None)
    assert_eq!(conf("pos2-basesig"), "0"); // baseline (None)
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
    options.dynamics = flag("pos1-dynamics");
    options.frequencies = frequencies;
    options.troposphere = troposphere;
    options.ionosphere = ionosphere;
    options.elevation_mask = elevation_mask;
    options.max_outage = count("pos2-aroutcnt");
    options.max_age = number("pos2-maxage");
    options.slip_threshold_gf = Some(number("pos2-slipthres"));
    options.max_innovation_phase = number("pos2-rejphase");
    options.max_innovation_code = number("pos2-rejcode");
    options.iterations = count("pos2-niter");
    options.output_single = flag("out-outsingle");
    options
}

/// The number of events of the kinds that the stored trace extract counts (RR-68 F7, RR-69):
/// point position errors, rejected outliers, large residuals, position resets, outage resets,
/// ages of differential and geometry-free slips, in this order of the 7 slots.
fn event_counts(events: &[RtkEvent], counts: &mut [usize; 7]) {
    for event in events {
        let index = match event {
            RtkEvent::PointPositionFailed { .. } => 0,
            RtkEvent::OutlierRejected { .. } => 1,
            RtkEvent::LargeResidual { .. } => 2,
            RtkEvent::PositionReset { .. } => 3,
            RtkEvent::OutageReset { .. } => 4,
            RtkEvent::AgeOfDifferential { .. } => 5,
            RtkEvent::SlipGeometryFree { .. } => 6,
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
    counts: [usize; 7],
}

/// Runs a new engine over the rover epochs of a run, each with its paired base epoch.
fn run_engine(run: &RtkRun, options: RtkOptions) -> Outcome {
    let mut rtk = Rtk::new(options).expect("valid options");
    let mut outcome = Outcome {
        results: Vec::new(),
        events: Vec::new(),
        counts: [0; 7],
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
fn trace_counts(trace: &[RtkTraceEpoch]) -> [usize; 7] {
    let mut counts = [0; 7];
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
            RtkTraceLine::Message {
                message: RtkMessage::AgeOfDifferentialError { .. },
                ..
            } => 5,
            RtkTraceLine::Message {
                message: RtkMessage::SlipGeometryFree { .. },
                ..
            } => 6,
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
    counts: [usize; 7],
    c_counts: [usize; 7],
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
         reset, outage reset, age of differential, geometry-free slip): port {counts:?}, \
         C {c_counts:?}"
    );
}

/// Information (S-R21), printed and never asserted: the number of stored solution lines of
/// the `.pos` file of `name` whose whole text equals the `PosWriter` text of the `Ok`
/// solutions, in order (helper `pos_solution_lines`). The debug build does not reproduce the
/// C text (K15), so this number is not a rule.
fn print_text_information(name: &str, solutions: &[&Solution]) {
    let text = read_rtk_run_file(name, ".pos");
    let stored = pos_solution_text_lines(&text);
    let written = pos_solution_lines(solutions);
    let equal = written
        .iter()
        .zip(&stored)
        .filter(|(a, b)| a.as_str() == **b)
        .count();
    println!(
        "{name}: .pos lines with the whole C text (information, S-R21): {equal} of {}",
        stored.len()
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
    let oks: Vec<&Solution> = outcome.results.iter().flatten().collect();
    print_text_information(name, &oks);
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

/// Rule R2 (RR-69), the form of test A for the run `gps_l1` (kinematic, no dynamics, frequency `l1`
/// (one frequency)): 115 `Ok` epochs (all Q2) and 5 `Err` epochs of C; 1 outage reset. The rules
/// and the information are those of [`check_pair_run`]; the bound of the deviations is
/// `RTK_KINEMATIC_DEVIATION_BOUND`. Source: the stored `rtk_gps_l1.pos` (115 lines, all Q2), its
/// trace extract (5 "point pos error", 1 outage line) and its option file (`commands.txt`, section
/// 14).
#[test]
fn rtk_gps_l1_agrees_with_the_c_program() {
    check_pair_run("gps_l1", RTK_KINEMATIC_DEVIATION_BOUND);
}

/// Rule R2 (RR-69), the form of test A for the run `gps_age` (kinematic, no dynamics, `pos2-maxage`
/// 0.005, `out-outsingle` on): 115 `Ok` epochs (73 Q2 and 42 Q5, the single point solution of C
/// 2402-2404 after the age error of C 2030-2034) and 5 `Err` epochs of C. The rules and the
/// information are those of [`check_pair_run`]; the bound of the deviations is
/// `RTK_KINEMATIC_DEVIATION_BOUND`. Source: the stored `rtk_gps_age.pos` (115 lines), its trace
/// extract (42 messages "age of differential error", 5 "point pos error") and its option file
/// (`commands.txt`, section 14).
#[test]
fn rtk_gps_age_agrees_with_the_c_program() {
    check_pair_run("gps_age", RTK_KINEMATIC_DEVIATION_BOUND);
}

/// Rule R2 (RR-69), the form of test A for the run `gps_outage` (kinematic, no dynamics,
/// `pos2-aroutcnt` 2): 115 `Ok` epochs (Q2) and 5 `Err` epochs of C; 2 outage resets. The rules and
/// the information are those of [`check_pair_run`]; the bound of the deviations is
/// `RTK_KINEMATIC_DEVIATION_BOUND`. Source: the stored `rtk_gps_outage.pos` (115 lines), its trace
/// extract (5 "point pos error", 2 outage lines) and its option file (`commands.txt`, section 14).
#[test]
fn rtk_gps_outage_agrees_with_the_c_program() {
    check_pair_run("gps_outage", RTK_KINEMATIC_DEVIATION_BOUND);
}

/// Rule R2 (RR-69), the form of test A for the run `gps_reject` (kinematic, no dynamics,
/// `pos2-rejphase` 0.02, `pos2-rejcode` 2): 115 `Ok` epochs (37 Q2 and 78 Q4, C 2128-2135) and 5
/// `Err` epochs of C. The rules and the information are those of [`check_pair_run`]; the bound of
/// the deviations is `DEVIATION_BOUND`. Source: the stored `rtk_gps_reject.pos` (115 lines), its
/// trace extract (1751 "outlier rejected" and 160 "large residual" messages) and its option file
/// (`commands.txt`, section 14).
#[test]
fn rtk_gps_reject_agrees_with_the_c_program() {
    check_pair_run("gps_reject", DEVIATION_BOUND);
}

/// Rule R2 (RR-69), the form of test A for the run `gps_gf` (kinematic, no dynamics,
/// `pos2-slipthres` 0.01): 115 `Ok` epochs (Q2) and 5 `Err` epochs of C; 28 geometry-free slips.
/// The rules and the information are those of [`check_pair_run`]; the bound of the deviations is
/// `RTK_KINEMATIC_DEVIATION_BOUND`. Source: the stored `rtk_gps_gf.pos` (115 lines), its trace
/// extract (28 "GF jump" messages, 5 "point pos error") and its option file (`commands.txt`,
/// section 14).
#[test]
fn rtk_gps_gf_agrees_with_the_c_program() {
    check_pair_run("gps_gf", RTK_KINEMATIC_DEVIATION_BOUND);
}

/// Rule R2 (RR-69), the form of test A for the run `gps_mask` (kinematic, no dynamics,
/// `pos1-elmask` 30): 92 `Ok` epochs (Q2) and 28 `Err` epochs of C (all "gdop error"). The rules
/// and the information are those of [`check_pair_run`]; the bound of the deviations is
/// `RTK_KINEMATIC_DEVIATION_BOUND`. Source: the stored `rtk_gps_mask.pos` (92 lines), its trace
/// extract (28 "point pos error", all "gdop error") and its option file (`commands.txt`, section
/// 14).
#[test]
fn rtk_gps_mask_agrees_with_the_c_program() {
    check_pair_run("gps_mask", RTK_KINEMATIC_DEVIATION_BOUND);
}

/// Rule R2 (RR-69), the form of test A for the run `gps_niter` (kinematic, no dynamics,
/// `pos2-niter` 3): 115 `Ok` epochs (Q2) and 5 `Err` epochs of C. The rules and the information are
/// those of [`check_pair_run`]; the bound of the deviations is `RTK_KINEMATIC_DEVIATION_BOUND`.
/// Source: the stored `rtk_gps_niter.pos` (115 lines), its trace extract (5 "point pos error") and
/// its option file (`commands.txt`, section 14).
#[test]
fn rtk_gps_niter_agrees_with_the_c_program() {
    check_pair_run("gps_niter", RTK_KINEMATIC_DEVIATION_BOUND);
}

/// Rule R9 (RR-80), the form of test A for the run `gps_iono` (kinematic, no dynamics,
/// `pos1-ionoopt` `est-stec`: `RtkIonosphere::Estimate`): 115 `Ok` epochs (Q2) and 5 `Err`
/// epochs of C; 2 outage resets (filter A). The rules and the information are those of
/// [`check_pair_run`]. Source: the stored `rtk_gps_iono.pos` (115 lines), its trace extract
/// (5 "point pos error") and its option file (`commands.txt`, section 14, lines 1878-1898).
/// The six deviations are a rule, within `RTK_KINEMATIC_DEVIATION_BOUND`: outcome G1 of the
/// one-unit gate (rule G of RR-70, applied by RR-80). D, the largest of the six deviation
/// differences, is 8.460e-5 in the debug build, 4.999e-5 in the release build, 8.859e-5 in the
/// debug build with the probe (each diagonal value of `R` times `1 + 2^-52`) and 8.791e-5 in the
/// release build with the probe (macOS ARM64); D is not above half the bound (5.0e-4) in any of
/// the four builds.
#[test]
fn rtk_gps_iono_agrees_with_the_c_program() {
    check_pair_run("gps_iono", RTK_KINEMATIC_DEVIATION_BOUND);
}

/// Rule R9 (RR-70), the form of test A for the run `gps_ztd` (kinematic, no dynamics,
/// `pos1-tropopt` `est-ztd`: `RtkTroposphere::Estimate`): 115 `Ok` epochs (Q2) and 5 `Err` epochs
/// of C; 2 outage resets, no `3 sat=` line (filter A). The rules and the information are those of
/// [`check_pair_run`]. Source: the stored `rtk_gps_ztd.pos` (115 lines), its trace extract
/// (5 "point pos error") and its option file (`commands.txt`, section 14, lines 1900-1920).
/// The six deviations are a rule, within `RTK_KINEMATIC_DEVIATION_BOUND`: outcome G1 of the
/// one-unit gate (rule G of RR-70). D, the largest of the six deviation differences, is 1.346e-4
/// in the debug build, 4.997e-5 in the release build, 8.762e-5 in the debug build with the probe
/// (each diagonal value of `R` times `1 + 2^-52`) and 1.079e-4 in the release build with the
/// probe (macOS ARM64); D is not above half the bound (5.0e-4) in any of the four builds.
#[test]
fn rtk_gps_ztd_agrees_with_the_c_program() {
    check_pair_run("gps_ztd", RTK_KINEMATIC_DEVIATION_BOUND);
}

/// Rule R9 (RR-70), the form of test A for the run `gps_ztdgrad` (kinematic, no dynamics,
/// `pos1-tropopt` `est-ztdgrad`: `RtkTroposphere::EstimateGradient`): 115 `Ok` epochs (Q2) and 5
/// `Err` epochs of C; 2 outage resets, no `3 sat=` line (filter A). The rules and the information
/// are those of [`check_pair_run`]. Source: the stored `rtk_gps_ztdgrad.pos` (115 lines), its
/// trace extract (5 "point pos error") and its option file (`commands.txt`, section 14, lines
/// 1922-1942). The six deviations are a rule, within `RTK_KINEMATIC_DEVIATION_BOUND`: outcome G1
/// of the one-unit gate (rule G of RR-70). D, the largest of the six deviation differences, is
/// 1.682e-4 in the debug build, 5.000e-5 in the release build, 1.838e-4 in the debug build with
/// the probe (each diagonal value of `R` times `1 + 2^-52`) and 1.430e-4 in the release build
/// with the probe (macOS ARM64); D is not above half the bound (5.0e-4) in any of the four
/// builds.
#[test]
fn rtk_gps_ztdgrad_agrees_with_the_c_program() {
    check_pair_run("gps_ztdgrad", RTK_KINEMATIC_DEVIATION_BOUND);
}

/// Test C. Source: the 120 lines of the stored `rtk_gps_kin.pos` (kinematic, dynamics on), and the
/// first epoch of `rtk_gps_kin.pos.stat` and of `rtk_gps_kin_trace.txt`. Rules: epoch 0 is `Ok` and
/// its line passes the checks of `check_pair_run` with `DEVIATION_BOUND`; at epoch 0 (rule R6 of
/// RR-69) the solution pairs with the first status epoch (`assert_status_pairing`: week, time of
/// week within `TIME_BOUND`, status) and the views agree with it (`assert_status_views`), the 48
/// double differences (24 of `Iteration(0)`, 24 of `PostFit`) agree with the `3 sat=` lines of
/// epoch 0 (`assert_double_differences`), and the engine has no event, as the trace has no message
/// line (`assert_events`). Why only epoch 0: with dynamics on and 30 s between the epochs the C
/// filter of this run is ill-conditioned (condition number 2e13 at epoch 2), 69 of its 120 lines
/// print a deviation 0.0000 (a negative variance), and a last bit of the input changes the later
/// epochs. Information (printed, not asserted): the number of `Ok` and `Err` epochs with the kinds
/// of error, the first epoch with a value outside the bounds, the largest difference of each column
/// over the `Ok` epochs 1 to 119 with its epoch, and the event counts.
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
    let oks: Vec<&Solution> = outcome.results.iter().flatten().collect();
    print_text_information("gps_kin", &oks);
    // rule R6 (RR-69): the views, the double differences and the events of epoch 0
    let stat = parse_stat(&read_rtk_run_file("gps_kin", ".pos.stat"));
    let mut rtk = Rtk::new(gps_pair_options(&run)).expect("valid options");
    let base = run.base_epoch(0).expect("a base epoch");
    let solution = rtk
        .solve(&run.rover[0], base, &run.base_position, &run.nav)
        .expect("epoch 0");
    let mut largest = FieldLargest::default();
    assert_status_pairing("gps_kin", 0, &solution, &stat[0], &mut largest);
    assert_status_views("gps_kin: ", 0, &rtk, &solution, &stat[0], &mut largest);
    let iterations = rtk.options().iterations;
    assert_eq!(iterations, 1);
    let rows = rtk.double_differences();
    assert_eq!(rows.len(), FIRST_EPOCH_TRACE_LINES);
    let in_pass = |pass| rows.iter().filter(|row| row.pass == pass).count();
    assert_eq!(in_pass(DoubleDifferencePass::Iteration(0)), 24);
    assert_eq!(in_pass(DoubleDifferencePass::PostFit), 24);
    assert_double_differences("gps_kin: ", 0, rows, iterations, &trace[0], &mut largest);
    assert!(rtk.events().is_empty(), "gps_kin: epoch 0 has no event");
    assert_events("gps_kin: ", 0, rtk.events(), &trace[0], &mut largest);
    largest.print("gps_kin epoch 0");
}

/// The options of the run `gps_kin` (kinematic, dynamics on), for the rule tests below.
fn kinematic_options() -> (RtkRun, RtkOptions) {
    let run = read_rtk_run("gps_kin");
    let options = gps_pair_options(&run);
    (run, options)
}

/// The single point position of the engine: `Spp::new` with the three fields that `Rtk::new`
/// takes from the options (`rtk.rs:198-202`) and the default of the rest.
fn engine_spp(options: &RtkOptions, rover: &ObsEpoch, run: &RtkRun) -> Result<Solution, Error> {
    let mut spp = SppOptions::default();
    spp.elevation_mask = options.elevation_mask;
    spp.systems = options.systems.clone();
    spp.raim = options.raim;
    Spp::new(spp).solve(rover, &run.nav)
}

/// The pairing of a solution with a status epoch: C prints `time2gpst(rtk->sol.time)` with `%.3f`
/// (C 230, 239) and the status of the solution (C 240), and writes no status epoch for the status
/// `SOLQ_NONE` (C 219). The week and the status are equal, and the time of week is within
/// `TIME_BOUND` (information: `largest` gets it as `$POS time`). Panics on a difference.
fn assert_status_pairing(
    name: &str,
    index: usize,
    solution: &Solution,
    c: &StatEpoch,
    largest: &mut FieldLargest,
) {
    let (week, tow) = solution.time.to_gps_week();
    assert_eq!(week, c.week, "{name}: epoch {index}: week");
    let difference = (tow - c.tow).abs();
    largest.add("$POS time", index, difference);
    assert!(
        difference <= TIME_BOUND,
        "{name}: epoch {index}: time {difference}"
    );
    assert_eq!(c.stat, solution.status.q(), "{name}: epoch {index}: stat"); // C 240
}

/// The runs of test T1 with their count of status epochs (`$POS` lines of `rtk_<run>.pos.stat`,
/// counted in the stored files, `commands.txt`, section 14), then the counts of the target
/// cases of section 14: the solutions with the status `Single` (Q5), the solutions with the
/// status `Dgps` (Q4) and the `$SAT` entries with a reject count of 2 or more (`rejc`, C 864-873).
const STATUS_RUNS: [(&str, usize, usize, usize, usize); 12] = [
    ("gps_static", 120, 0, 0, 0),
    ("gps_nodyn", 115, 0, 0, 0),
    ("gps_l1", 115, 0, 0, 0),
    ("gps_age", 115, 42, 0, 0),
    ("gps_outage", 115, 0, 0, 0),
    ("gps_reject", 115, 0, 78, 764),
    ("gps_gf", 115, 0, 0, 0),
    ("gps_mask", 92, 0, 0, 0),
    ("gps_niter", 115, 0, 0, 0),
    ("gps_iono", 115, 0, 0, 0),
    ("gps_ztd", 115, 0, 0, 0),
    ("gps_ztdgrad", 115, 0, 0, 0),
];

/// Test T1, rule R1 (RR-75), rule R3 (RR-69), rule R9 (RR-70) and rules R7 and R9 (RR-80): the
/// views of the engine against the status file of the twelve sound runs of [`STATUS_RUNS`] (`gps_static` and `gps_nodyn` as in
/// RR-75; for every run the status epochs are the `Ok` epochs, in order). Source of the expected
/// values: the stored `rtk_<run>.pos.stat` (C `rtkoutstat`, `src/rtkpos.c:217-323`), the identities
/// of C 501, 2194 and 2203, and the bounds of `tests/common/mod.rs` (one print step of each C
/// format). The fields are those of `assert_status_pairing` and `assert_status_views`. The test
/// also asserts the counts of [`STATUS_RUNS`], so that the comparison is not empty for the target
/// cases: `gps_age` has 42 `Single` solutions and `gps_reject` has 78 `Dgps` solutions and 764
/// `$SAT` entries with a reject count of 2 or more. Information: the largest difference of each
/// field with its epoch.
#[test]
fn rtk_views_agree_with_the_c_status_file() {
    for (name, epochs, singles, dgps, rejects) in STATUS_RUNS {
        let run = read_rtk_run(name);
        let stat = parse_stat(&read_rtk_run_file(name, ".pos.stat"));
        assert_eq!(stat.len(), epochs, "{name}: status epochs");
        let mut rtk = Rtk::new(gps_pair_options(&run)).expect("valid options");
        let mut largest = FieldLargest::default();
        let mut next = 0;
        let (mut single_count, mut dgps_count, mut reject_count) = (0, 0, 0);
        for (index, rover) in run.rover.iter().enumerate() {
            let base = run.base_epoch(index).expect("a base epoch");
            let Ok(solution) = rtk.solve(rover, base, &run.base_position, &run.nav) else {
                continue;
            };
            let c = stat
                .get(next)
                .unwrap_or_else(|| panic!("{name}: no status epoch is left"));
            next += 1;
            assert_status_pairing(name, index, &solution, c, &mut largest);
            assert_status_views(
                &format!("{name}: "),
                index,
                &rtk,
                &solution,
                c,
                &mut largest,
            );
            single_count += usize::from(solution.status == SolutionStatus::Single);
            dgps_count += usize::from(solution.status == SolutionStatus::Dgps);
            reject_count += rtk
                .satellites()
                .iter()
                .filter(|view| view.spp_valid)
                .flat_map(|view| &view.frequencies)
                .filter(|status| status.reject_count >= 2)
                .count();
        }
        assert_eq!(next, epochs, "{name}: Ok epochs");
        assert_eq!(single_count, singles, "{name}: Single solutions");
        assert_eq!(dgps_count, dgps, "{name}: Dgps solutions");
        assert_eq!(
            reject_count, rejects,
            "{name}: entries with 2 or more rejects"
        );
        largest.print(name);
    }
}

/// Test T2, rule R2 (RR-75), rule R4 (RR-69) and rule R9 (RR-80): the double differences of
/// `gps_nodyn`, of `gps_niter` (`pos2-niter` 3) and of `gps_iono` against the `3 sat=` lines of `rtk_<run>_trace.txt` (C
/// `src/rtkpos.c:1418-1420`): the count, the keys, the lock, the pass split (`n` rows of each
/// `Iteration(k)`, then `n` of `PostFit`: the C order, `commands.txt` (t); helper
/// `assert_double_differences`, unchanged), and the numbers within the `TRACE_*` bounds. The
/// sums of the rows per pass label are the counts of the stored files: `gps_nodyn` 2440 and
/// 2440 (record of RR-75, F9), `gps_niter` 2440 for each of `Iteration(0)`, `Iteration(1)`,
/// `Iteration(2)` and `PostFit` (9760 lines, record of RR-69, F1 and F6), `gps_iono` 2440 and
/// 2440 (`commands.txt` 1896-1897; record of RR-80, D4). Information: the largest difference of
/// each field.
#[test]
fn rtk_double_differences_agree_with_the_c_trace() {
    let runs: [(&str, &[usize]); 3] = [
        ("gps_nodyn", &[2440, 2440]),
        ("gps_niter", &[2440; 4]),
        ("gps_iono", &[2440, 2440]),
    ];
    for (name, sums) in runs {
        let run = read_rtk_run(name);
        let trace = parse_rtk_trace_extract(&read_rtk_run_file(name, "_trace.txt"));
        assert_eq!(trace.len(), EPOCHS);
        assert_eq!(run.rover.len(), EPOCHS, "{name}: rover epochs");
        let mut rtk = Rtk::new(gps_pair_options(&run)).expect("valid options");
        let iterations = rtk.options().iterations;
        assert_eq!(iterations as usize + 1, sums.len(), "{name}: iterations");
        let mut largest = FieldLargest::default();
        let mut counts = vec![0; sums.len()];
        for (index, (rover, c)) in run.rover.iter().zip(&trace).enumerate() {
            let base = run.base_epoch(index).expect("a base epoch");
            let _ = rtk.solve(rover, base, &run.base_position, &run.nav);
            let rows = rtk.double_differences();
            assert_double_differences(
                &format!("{name}: "),
                index,
                rows,
                iterations,
                c,
                &mut largest,
            );
            let passes = (0..iterations)
                .map(DoubleDifferencePass::Iteration)
                .chain([DoubleDifferencePass::PostFit]);
            for (count, pass) in counts.iter_mut().zip(passes) {
                *count += rows.iter().filter(|row| row.pass == pass).count();
            }
        }
        assert_eq!(counts, sums, "{name}: rows per pass");
        largest.print(name);
    }
}

/// The event totals of the twelve sound runs of test T10 in the order of the 7 slots of
/// [`event_counts`]: point position error, outlier rejected, large residual, position reset,
/// outage reset, age of differential, geometry-free slip. Source: the counts of the stored trace
/// extracts in `commands.txt`, section 14 (point pos error, outlier rejected, large residual,
/// "2 reset" (0 in all twelve runs), udbias, age of differential error and GF jump lines of each
/// run), counted again on the stored files with `grep -c '<message text>'
/// testdata/reference/rtk_<run>_trace.txt` (the text of each kind, for example `outlier
/// rejected`; for the position reset `reset rtk position`).
const EVENT_TOTALS: [(&str, [usize; 7]); 12] = [
    ("gps_static", [5, 0, 0, 0, 2, 0, 0]),
    ("gps_nodyn", [5, 0, 0, 0, 2, 0, 0]),
    ("gps_l1", [5, 0, 0, 0, 1, 0, 0]),
    ("gps_age", [5, 0, 0, 0, 2, 42, 0]),
    ("gps_outage", [5, 0, 0, 0, 2, 0, 0]),
    ("gps_reject", [5, 1751, 160, 0, 2, 0, 0]),
    ("gps_gf", [5, 0, 0, 0, 2, 0, 28]),
    ("gps_mask", [28, 0, 0, 0, 2, 0, 0]),
    ("gps_niter", [5, 0, 0, 0, 2, 0, 0]),
    ("gps_iono", [5, 0, 0, 0, 2, 0, 0]),
    ("gps_ztd", [5, 0, 0, 0, 2, 0, 0]),
    ("gps_ztdgrad", [5, 0, 0, 0, 2, 0, 0]),
];

/// Test T10, rule R5 (RR-69), rule R9 (RR-70) and rule R9 (RR-80): the events of every call (`Ok`
/// or `Err`) of the twelve sound runs (helper `run_engine`) against the message, reset and udbias lines of the same
/// epoch of the stored trace extract (helper `assert_events`: kind, order, satellites, frequency,
/// numbers), and the totals of each run equal [`EVENT_TOTALS`]. The totals follow from the
/// per-epoch pairs; they show that each kind except the position reset (0 in the twelve runs) is in
/// the compared data. Source: the stored `rtk_<run>_trace.txt` and `commands.txt`, section 14.
/// Information: the largest difference of each field.
#[test]
fn rtk_events_agree_with_the_c_trace_messages() {
    for (name, expected) in EVENT_TOTALS {
        let run = read_rtk_run(name);
        let trace = parse_rtk_trace_extract(&read_rtk_run_file(name, "_trace.txt"));
        assert_eq!(trace.len(), EPOCHS);
        assert_eq!(run.rover.len(), EPOCHS);
        let outcome = run_engine(&run, gps_pair_options(&run));
        let mut largest = FieldLargest::default();
        for (index, (events, c)) in outcome.events.iter().zip(&trace).enumerate() {
            assert_events(&format!("{name}: "), index, events, c, &mut largest);
        }
        assert_eq!(outcome.counts, expected, "{name}: event totals");
        largest.print(name);
    }
}

/// Test T3, rule R3 (RR-75; C 2374-2382, 2402-2404, 2412-2416): `output_single` on, a base
/// epoch without records: the solution is the single point solution of the engine's `Spp`
/// (`==`), with the age 0 (C `src/pntpos.c:456`), the event `NoBaseObservations`, no double
/// difference, and no state. The tracks are the 8 GPS satellites of the rover epoch (7 used).
#[test]
fn rtk_without_base_records_gives_the_single_point_position() {
    let (run, mut options) = kinematic_options();
    options.output_single = true;
    let mut rtk = Rtk::new(options.clone()).expect("valid options");
    let rover = &run.rover[0];
    let mut base = run.base_epoch(0).expect("a base epoch").clone();
    base.satellites.clear();
    let solution = rtk
        .solve(rover, &base, &run.base_position, &run.nav)
        .expect("a single point solution");
    let single = engine_spp(&options, rover, &run).expect("a single point position");
    assert_eq!(solution.status, SolutionStatus::Single);
    assert_eq!(rtk.events(), [RtkEvent::NoBaseObservations]);
    assert_eq!(solution.time, single.time);
    assert_eq!(solution.position, single.position);
    assert_eq!(solution.covariance, single.covariance);
    assert_eq!(solution.clock_bias, single.clock_bias);
    assert_eq!(solution.time_offsets, single.time_offsets);
    assert_eq!(solution.satellites, single.satellites);
    assert_eq!(solution.velocity, single.velocity);
    assert_eq!(solution.raim_excluded, single.raim_excluded);
    assert_eq!((solution.age, solution.ratio), (Some(0.0), None));
    assert!(rtk.double_differences().is_empty());
    let states = rtk.states();
    assert_eq!(
        (states.position, states.velocity, states.acceleration),
        (None, None, None)
    );
    assert_eq!(states.troposphere, [None, None]);
    let mut expected: Vec<Satellite> = rover.satellites.iter().map(|sat| sat.satellite).collect();
    expected.sort();
    expected.dedup();
    let views = rtk.satellites();
    let listed: Vec<Satellite> = views.iter().map(|view| view.satellite).collect();
    assert_eq!(listed, expected);
    assert_eq!(
        views.iter().filter(|view| view.spp_valid).count(),
        solution.satellites
    );
}

/// Test T4, rule R4 (RR-75; C 1036, 2014-2019): the base position `[0, 0, 0]` gives
/// `BasePositionUnknown` and the event `BasePositionError`; no double difference; the time
/// update did not run, so no state.
#[test]
fn rtk_with_a_zero_base_position_gives_base_position_unknown() {
    let (run, options) = kinematic_options();
    let mut rtk = Rtk::new(options).expect("valid options");
    let base = run.base_epoch(0).expect("a base epoch");
    let result = rtk.solve(&run.rover[0], base, &[0.0; 3], &run.nav);
    assert_eq!(result, Err(Error::BasePositionUnknown));
    assert_eq!(rtk.events(), [RtkEvent::BasePositionError]);
    assert!(rtk.double_differences().is_empty());
    let states = rtk.states();
    assert_eq!(
        (states.position, states.velocity, states.acceleration),
        (None, None, None)
    );
}

/// Test T5, rule R5 (RR-75; C 2374-2381, 496-503, 1036, 2079-2082): a rover epoch without
/// pseudoranges. The single point position fails (the error of the engine's `Spp` on the same
/// epoch), the dynamics let the call go on, the states come from the zero solution of
/// `rtkinit` (C `initx` from `sol.rr`), and `RoverPositionUnknown` comes before the first
/// `ddres`.
#[test]
fn rtk_without_rover_pseudoranges_gives_rover_position_unknown() {
    let (run, options) = kinematic_options();
    let mut rover = run.rover[0].clone();
    for signal in rover.satellites.iter_mut().flat_map(|sat| &mut sat.signals) {
        signal.pseudorange = None;
    }
    let error = engine_spp(&options, &rover, &run).expect_err("no pseudorange");
    let mut rtk = Rtk::new(options).expect("valid options");
    let base = run.base_epoch(0).expect("a base epoch");
    let result = rtk.solve(&rover, base, &run.base_position, &run.nav);
    assert_eq!(result, Err(Error::RoverPositionUnknown));
    let failed = RtkEvent::PointPositionFailed { error };
    assert_eq!(rtk.events(), [failed, RtkEvent::RoverPositionError]);
    let states = rtk.states();
    assert_eq!(states.position, Some([0.0; 3]));
    assert_eq!(states.velocity, Some([0.0; 3]));
    assert_eq!(states.acceleration, Some([1e-6; 3])); // C 501
    assert!(rtk.double_differences().is_empty());
}

/// Test T6, rule R6 (RR-75; C 2096-2099; rule 10 of comment 19564): a base epoch with only
/// the record of G11 leaves no common double difference: `TooFewDoubleDifferences` with count
/// 0 and its event. The pass `Iteration(0)` made no row.
#[test]
fn rtk_with_one_common_satellite_gives_too_few_double_differences() {
    let (run, options) = kinematic_options();
    let mut rtk = Rtk::new(options).expect("valid options");
    let g11 = satellite_of_c_number(11).expect("G11");
    let mut base = run.base_epoch(0).expect("a base epoch").clone();
    base.satellites.retain(|sat| sat.satellite == g11);
    assert_eq!(base.satellites.len(), 1);
    let result = rtk.solve(&run.rover[0], &base, &run.base_position, &run.nav);
    assert_eq!(result, Err(Error::TooFewDoubleDifferences { count: 0 }));
    assert_eq!(
        rtk.events(),
        [RtkEvent::TooFewDoubleDifferences { count: 0 }]
    );
    assert!(rtk.double_differences().is_empty());
}

/// The `3 sat=` lines of the epoch 0 of `rtk_gps_kin_trace.txt` as (reference, satellite, code,
/// frequency from 1), in the file order.
fn first_pass_keys() -> Vec<(u8, u8, bool, u8)> {
    let trace = parse_rtk_trace_extract(&read_rtk_run_file("gps_kin", "_trace.txt"));
    trace[0]
        .lines
        .iter()
        .filter_map(|line| match line {
            RtkTraceLine::DoubleDifference(line) => {
                Some((line.reference, line.satellite, line.code, line.frequency))
            }
            _ => None,
        })
        .collect()
}

/// The number of `3 sat=` lines of epoch 0 of `rtk_gps_kin_trace.txt`: 24 double differences
/// in each of the two passes of `ddres` (C 2096 and 2118), counted in the stored file.
const FIRST_EPOCH_TRACE_LINES: usize = 48;

/// Test T7, rule R7 (RR-75; C 1985, 496-511, 1036, 2065-2113, 2115, 2121, 2124-2125, 2192-2199,
/// 2231), for the options of `gps_kin` with huge innovation limits (A) and the same without
/// dynamics (B). The pseudoranges of the base epoch are moved by `-(u . p)`: `p` is the float
/// position of a helper engine on the same epochs, `u` the unit vector to the satellite from
/// the angles of its `satellites()`. The double differences then move the updated position
/// close to the center of the earth (probe: its norm is about 97 km, not above
/// `RE_WGS84/2`), so the zero differences of the rover after the update fail (C 2115 with the
/// test of 1036, `norm(rr) <= RE_WGS84/2`): `valpos` (2121) and the copy (2124-2125) are not
/// reached, and the states stay as the time update left them. Expected: `Float` (C 1985,
/// written at 2231) and no event (with these limits the outlier test of 1375 rejects nothing,
/// and the path of 2115 writes no message: `valpos` with its message of 1965 is not
/// reached); the rows of the first C pass of epoch 0 (keys from the stored trace of
/// `gps_kin`: half of its 48 lines) and no `PostFit` row (2118 not reached); the position of
/// the engine's `Spp` (C 498 and 509 set it from `sol.rr`, which `pntpos` wrote); the
/// covariance `VAR_POS` (C 66, 498) on the diagonal and 0 elsewhere (`initx` clears the row
/// and the column, 459-462; with dynamics `tt` is 0 at the first epoch, so `F` is I, 533-535;
/// without dynamics 509 sets the position again); the satellite count of that `Spp` (2128-2133
/// not reached); and the position state equal to the solution position (C 2194; with the
/// position of the `Spp` above, this shows that 2124-2125 did not copy `xp`).
#[test]
fn rtk_with_failed_post_fit_residuals_keeps_the_predicted_states() {
    let (run, mut options) = kinematic_options();
    options.max_innovation_code = 1e9;
    options.max_innovation_phase = 1e9;
    let mut without_dynamics = options.clone();
    without_dynamics.dynamics = false;
    for options in [options, without_dynamics] {
        let rover = &run.rover[0];
        let base = run.base_epoch(0).expect("a base epoch");
        let mut helper = Rtk::new(options.clone()).expect("valid options");
        let first = helper
            .solve(rover, base, &run.base_position, &run.nav)
            .expect("first");
        let views = helper.satellites();
        let p = first.position;
        let east_north_up = enu_rotation(&ecef_to_geodetic(&p));
        let mut moved = base.clone();
        for record in &mut moved.satellites {
            let Some(view) = views.iter().find(|view| view.satellite == record.satellite) else {
                continue;
            };
            let (Some(az), Some(el)) = (view.azimuth, view.elevation) else {
                continue;
            };
            let local = [az.sin() * el.cos(), az.cos() * el.cos(), el.sin()];
            // the unit vector to the satellite: E' * local
            let unit: Vec<f64> = (0..3)
                .map(|k| {
                    east_north_up
                        .iter()
                        .zip(&local)
                        .map(|(row, l)| row[k] * l)
                        .sum()
                })
                .collect();
            let delta = -unit.iter().zip(&p).map(|(u, p)| u * p).sum::<f64>();
            for range in record
                .signals
                .iter_mut()
                .filter_map(|s| s.pseudorange.as_mut())
            {
                *range += delta;
            }
        }
        let mut rtk = Rtk::new(options.clone()).expect("valid options");
        let solution = rtk
            .solve(rover, &moved, &run.base_position, &run.nav)
            .expect("a float solution");
        let single = engine_spp(&options, rover, &run).expect("a single point position");
        let context = format!("dynamics {}", options.dynamics);
        assert_eq!(solution.status, SolutionStatus::Float, "{context}");
        assert_eq!(rtk.events(), [], "{context}");
        let rows = rtk.double_differences();
        let keys = first_pass_keys();
        assert_eq!(keys.len(), FIRST_EPOCH_TRACE_LINES, "{context}");
        assert_eq!(rows.len(), keys.len() / 2, "{context}");
        for (row, key) in rows.iter().zip(&keys[..rows.len()]) {
            assert_eq!(row.pass, DoubleDifferencePass::Iteration(0), "{context}");
            let kind = if key.2 {
                ResidualKind::Code
            } else {
                ResidualKind::Phase
            };
            assert_eq!(
                Some(row.reference),
                satellite_of_c_number(key.0),
                "{context}"
            );
            assert_eq!(
                Some(row.satellite),
                satellite_of_c_number(key.1),
                "{context}"
            );
            assert_eq!(
                (row.kind, row.frequency + 1),
                (kind, usize::from(key.3)),
                "{context}"
            );
        }
        assert_eq!(solution.position, single.position, "{context}");
        let var_pos = 900.0; // C `VAR_POS` (66): 30 m squared
        let diagonal = [
            [var_pos, 0.0, 0.0],
            [0.0, var_pos, 0.0],
            [0.0, 0.0, var_pos],
        ];
        assert_eq!(solution.covariance, diagonal, "{context}");
        assert_eq!(solution.satellites, single.satellites, "{context}");
        assert_eq!(rtk.states().position, Some(solution.position), "{context}");
    }
}

/// Test T8, rule R8 (RR-75; `src/postpos.c:461`, D15): a rover epoch without records after a
/// good epoch gives `NoObservations`, clears the double differences and keeps the satellites
/// and the states.
#[test]
fn rtk_without_rover_records_keeps_the_views() {
    let (run, options) = kinematic_options();
    let mut rtk = Rtk::new(options).expect("valid options");
    let base = run.base_epoch(0).expect("a base epoch");
    rtk.solve(&run.rover[0], base, &run.base_position, &run.nav)
        .expect("epoch 0");
    assert!(!rtk.double_differences().is_empty());
    let (satellites, states) = (rtk.satellites(), rtk.states());
    let mut rover = run.rover[1].clone();
    rover.satellites.clear();
    let base = run.base_epoch(1).expect("a base epoch");
    let result = rtk.solve(&rover, base, &run.base_position, &run.nav);
    assert_eq!(result, Err(Error::NoObservations));
    assert!(rtk.double_differences().is_empty());
    assert_eq!(rtk.satellites(), satellites);
    assert_eq!(rtk.states(), states);
}

/// Test T9, rule R9 (RR-75; `src/solution.c:132-134`, `outpos` 1259-1263): for each of the
/// 20 runs, `PosWriter` writes the solution lines of the stored `.pos` file byte for byte
/// when its input is built from the line itself (helpers `solution_from_pos_line` and
/// `pos_solution_lines`). The header is not compared: the RTK header has the line `% ref pos`
/// that `PosWriter` does not write (S6). The round trip changes each value by about 1e-15 of
/// its size, far below half a print step, so the text does not depend on the last bits of the
/// math library; this is not a byte rule on the output of the engine (K15). 2307 lines.
#[test]
fn pos_writer_writes_every_c_line_of_the_rtk_runs() {
    let mut total = 0;
    for name in RTK_RUNS {
        let text = read_rtk_run_file(name, ".pos");
        let solutions: Vec<Solution> = parse_pos_lines(&text)
            .iter()
            .map(solution_from_pos_line)
            .collect();
        let references: Vec<&Solution> = solutions.iter().collect();
        let written = pos_solution_lines(&references);
        let stored = pos_solution_text_lines(&text);
        assert_eq!(written.len(), stored.len(), "{name}: lines");
        for (number, (mine, c)) in written.iter().zip(&stored).enumerate() {
            assert_eq!(mine, c, "{name}: line {number}");
        }
        total += stored.len();
    }
    assert_eq!(total, 2307);
}
