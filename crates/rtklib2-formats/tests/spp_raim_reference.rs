//! Comparison of the RAIM fault detection and exclusion of `rtklib2-core` with the stored
//! output of the C program `rnx2rtkp` built from the reference commit (task RR-55).
//!
//! Source of the expected values: `testdata/reference/spp_raim_off_fault.pos` and
//! `spp_raim_on_fault.pos` (the solution lines), `spp_raim_off_fault_trace.txt` and
//! `spp_raim_on_fault_trace.txt` (the lines `3 satposs :`, `3 raim_fde:`, `excluded by raim`
//! and `point pos error`) and `spp_multi_str1.pos` (the clean hour). The C call chain is
//! `procpos` and `inputobs` (`src/postpos.c`), `rtkpos` (`src/rtkpos.c:2374-2375`), `pntpos`
//! (`src/pntpos.c:646`) with `satposs`, `estpos` (`:401`), `raim_fde` (`:472`), `rescode`
//! (`:277`) and `valsol` (`:371`), and `outsols` (`src/solution.c:1725`). The runs, the
//! fault file and the line kinds are in `testdata/reference/commands.txt`, section 11.
//!
//! The fault file `testdata/rinex/str1_raim_fault.rnx` has 20 epochs. In the epochs 6 to 15
//! the pseudorange of G12 is 1.0e8 m too large.

mod common;

use common::{
    GDOP_BOUND, Largest, PointErrorMessage, PosLine, RaimEpochBlock, RaimTrialOutcome,
    TRACE_TIME_BOUND, assert_pos_line, parse_pos_lines, print_largest, read_raim_trace_extract,
    satellite_of_c_number, testdata, trace_seconds,
};
use rtklib2_core::Error;
use rtklib2_core::ephemeris::Navigation;
use rtklib2_core::obs::ObsEpoch;
use rtklib2_core::sat::{Satellite, System};
use rtklib2_core::spp::{Solution, Spp, SppOptions};
use rtklib2_formats::rinex::{read_nav_file, read_obs_file};
use std::sync::OnceLock;

/// Number of epochs of the fault file.
const FAULT_EPOCHS: usize = 20;

/// Number of epochs of the clean hour.
const CLEAN_EPOCHS: usize = 120;

/// The epochs (0 based, from epoch 6 to epoch 15) in which the fault is injected, and in which
/// the first solve of C fails and RAIM runs (`commands.txt`, section 11).
const FAULT_RANGE: std::ops::RangeInclusive<usize> = 5..=14;

/// The satellite with the fault: G12.
const FAULT_PRN: u8 = 12;

/// The systems of the runs: `-sys G,R,E,J,C`.
const SYSTEMS: [System; 5] = [
    System::Gps,
    System::Glonass,
    System::Galileo,
    System::Qzss,
    System::BeiDou,
];

/// The first characters of a solution line that the runs are compared on: the 15 fields,
/// 132 characters (`commands.txt`, section 9, run `spp_vel_str1`).
const FIELD_CHARACTERS: usize = 132;

/// The epochs 1 to 5 of the fault runs: before the fault.
const EPOCHS_BEFORE_FAULT: usize = 5;

/// The number `i` in the C message `iteration divergent i=<i>`: the loop ends at `MAXITR`,
/// `src/pntpos.c:40`.
const C_MAX_ITERATIONS: usize = 10;

fn nav() -> &'static Navigation {
    static NAV: OnceLock<Navigation> = OnceLock::new();
    NAV.get_or_init(|| {
        read_nav_file(testdata("rinex").join("STR100AUS_R_20263000000_01D_MN.rnx"))
            .expect("stored navigation file")
    })
}

fn fault_epochs() -> &'static [ObsEpoch] {
    static EPOCHS: OnceLock<Vec<ObsEpoch>> = OnceLock::new();
    EPOCHS.get_or_init(|| {
        read_obs_file(testdata("rinex").join("str1_raim_fault.rnx"))
            .expect("stored fault file")
            .epochs
    })
}

fn clean_epochs() -> &'static [ObsEpoch] {
    static EPOCHS: OnceLock<Vec<ObsEpoch>> = OnceLock::new();
    EPOCHS.get_or_init(|| {
        read_obs_file(testdata("rinex").join("STR100AUS_R_20263000000_01H_30S_MO.rnx"))
            .expect("stored observation file")
            .epochs
    })
}

fn pos_text(name: &str) -> String {
    let path = testdata("reference").join(name);
    std::fs::read_to_string(&path)
        .unwrap_or_else(|error| panic!("cannot read {}: {error}", path.display()))
}

fn pos_lines(name: &str) -> Vec<PosLine> {
    parse_pos_lines(&pos_text(name))
}

/// One `Spp` with the systems of the runs over the epochs in order.
fn run(raim: bool, epochs: &[ObsEpoch]) -> Vec<Result<Solution, Error>> {
    let mut options = SppOptions::default();
    options.systems = SYSTEMS.to_vec();
    options.raim = raim;
    let mut spp = Spp::new(options);
    epochs.iter().map(|epoch| spp.solve(epoch, nav())).collect()
}

/// Time of day (s) of the observation time of an epoch.
fn epoch_seconds(epoch: &ObsEpoch) -> f64 {
    let calendar = epoch.time.to_calendar();
    calendar[3] * 3600.0 + calendar[4] * 60.0 + calendar[5]
}

fn gps(prn: u8) -> Satellite {
    Satellite::new(System::Gps, prn).expect("valid satellite")
}

/// The records of an epoch of the systems of the runs, as C `postpos` keeps them
/// (`src/postpos.c:457-461`).
fn records(epoch: &ObsEpoch) -> Vec<Satellite> {
    epoch
        .satellites
        .iter()
        .map(|sat| sat.satellite)
        .filter(|satellite| SYSTEMS.contains(&satellite.system()))
        .collect()
}

/// Rule 1 (b) and (c), and rule 2: every C solution line has one Rust solution at its epoch and
/// none is extra; Q, ns and the bounds of R16 hold; every Rust error has a line `point pos
/// error` in its epoch block, of the mapped kind, with the time and the GDOP within the
/// bounds, and every such line has a Rust error. Returns the number of errors.
fn compare_with_c(
    name: &str,
    epochs: &[ObsEpoch],
    results: &[Result<Solution, Error>],
    lines: &[PosLine],
    blocks: &[RaimEpochBlock],
) -> usize {
    assert_eq!(results.len(), epochs.len());
    assert_eq!(
        blocks.len(),
        epochs.len(),
        "{name}: one block for each epoch"
    );
    let context = format!("{name}: ");
    let mut largest = Largest::default();
    let mut line_index = 0;
    let mut errors = 0;
    for (index, ((result, block), epoch)) in results.iter().zip(blocks).zip(epochs).enumerate() {
        // The block is the one of this epoch: `teph` of C is the observation time.
        let teph_seconds = trace_seconds(&block.teph[11..]);
        assert!(
            (teph_seconds - epoch_seconds(epoch)).abs() < 1e-3,
            "{name}: epoch {index}: teph {}",
            block.teph
        );
        match result {
            Ok(solution) => {
                assert!(
                    block.error.is_none(),
                    "{name}: epoch {index}: C has an error line {:?}, Rust a solution",
                    block.error
                );
                let line = lines
                    .get(line_index)
                    .unwrap_or_else(|| panic!("{name}: epoch {index}: more solutions than lines"));
                line_index += 1;
                assert_pos_line(&context, index, solution, line, &mut largest);
            }
            Err(error) => {
                errors += 1;
                let (time, message) = block
                    .error
                    .as_ref()
                    .unwrap_or_else(|| panic!("{name}: epoch {index}: {error:?}, no C line"));
                compare_error(name, index, error, message);
                let difference = (epoch_seconds(epoch) - trace_seconds(time)).abs();
                assert!(
                    difference <= TRACE_TIME_BOUND,
                    "{name}: epoch {index}: time of day {} against {time}",
                    epoch_seconds(epoch)
                );
            }
        }
    }
    assert_eq!(
        line_index,
        lines.len(),
        "{name}: C lines without a solution"
    );
    println!("{name}: compared solutions: {line_index}, errors: {errors}");
    print_largest(&largest);
    errors
}

/// The Rust error against the message of C. The kinds are compared; `nv` of C counts the
/// constraint rows and `used` of Rust does not, so both are printed.
fn compare_error(name: &str, index: usize, error: &Error, message: &PointErrorMessage) {
    match (error, message) {
        (Error::TooFewSatellites { used }, PointErrorMessage::LackOfValidSats { nv }) => {
            println!(
                "{name}: epoch {}: lack of valid sats: Rust used {used}, C ns={nv}",
                index + 1
            );
        }
        (Error::NotConverged, PointErrorMessage::IterationDivergent { iterations }) => {
            assert_eq!(*iterations, C_MAX_ITERATIONS);
        }
        (Error::SingularMatrix, PointErrorMessage::LsqError { .. }) => {}
        (
            Error::BadGeometry { gdop: Some(gdop) },
            PointErrorMessage::GdopError { gdop: c_gdop, .. },
        ) => {
            assert!(
                (gdop - c_gdop).abs() <= GDOP_BOUND,
                "{name}: epoch {index}: GDOP {gdop} against {c_gdop}"
            );
        }
        other => panic!(
            "{name}: epoch {index}: Rust {:?} against C {:?}",
            other.0, other.1
        ),
    }
}

/// Rule 1 (a) and (d) to (f) for the run with RAIM on: the lines `excluded by raim`, the
/// field `raim_excluded`, the lines of the trials and the print of the rms values.
fn compare_raim_lines(
    epochs: &[ObsEpoch],
    results: &[Result<Solution, Error>],
    blocks: &[RaimEpochBlock],
) {
    assert_eq!(epochs.len(), blocks.len());
    assert_eq!(results.len(), blocks.len());
    for (index, ((epoch, result), block)) in epochs.iter().zip(results).zip(blocks).enumerate() {
        let in_range = FAULT_RANGE.contains(&index);
        // (a) the line (r5) of the faulty satellite in each of the epochs 6 to 15, and no
        // other line (r1) to (r5) in the other epochs.
        assert_eq!(
            block.raim_records.is_some(),
            in_range,
            "epoch {index}: (r1)"
        );
        assert_eq!(block.excluded.is_some(), in_range, "epoch {index}: (r5)");
        if in_range {
            let (_, satellite) = block.excluded.as_ref().expect("a line (r5)");
            assert_eq!(*satellite, gps(FAULT_PRN), "epoch {index}: (r5)");
        } else {
            assert!(block.trials.is_empty(), "epoch {index}: trial lines");
        }
        // (d) `raim_excluded` is the satellite of the line (r5), and `None` without one.
        let solution = result
            .as_ref()
            .unwrap_or_else(|error| panic!("epoch {index}: {error:?}"));
        assert_eq!(
            solution.raim_excluded,
            block.excluded.as_ref().map(|(_, satellite)| *satellite),
            "epoch {index}: raim_excluded"
        );
        // (e) the line (r1) has the number of records of the epoch, and the epoch block has one
        // trial line for each record, in the order of the records.
        let Some(n) = block.raim_records else {
            continue;
        };
        let expected = records(epoch);
        assert_eq!(n, expected.len(), "epoch {index}: n of (r1)");
        assert_eq!(
            block.records,
            expected.len(),
            "epoch {index}: n of `3 satposs`"
        );
        assert_eq!(
            block.trials.len(),
            expected.len(),
            "epoch {index}: trial lines"
        );
        for (position, (trial, satellite)) in block.trials.iter().zip(&expected).enumerate() {
            assert_eq!(
                satellite_of_c_number(trial.exsat),
                Some(*satellite),
                "epoch {index}: trial {position}"
            );
        }
        // (f) the number of lines (r4) and the two smallest rms values.
        let mut rms: Vec<f64> = block
            .trials
            .iter()
            .filter_map(|trial| match trial.outcome {
                RaimTrialOutcome::Rms(value) => Some(value),
                _ => None,
            })
            .collect();
        rms.sort_by(f64::total_cmp);
        match rms.as_slice() {
            [] => println!("epoch {}: no line (r4)", index + 1),
            [only] => println!(
                "epoch {}: 1 line (r4), rms {only:.3}, no second value",
                index + 1
            ),
            [first, second, ..] => println!(
                "epoch {}: {} lines (r4), smallest rms {first:.3} and {second:.3}, gap {:.3}",
                index + 1,
                rms.len(),
                second - first
            ),
        }
    }
}

/// Rule 1: the fault file with `raim = true`. The solution lines, the errors, the lines of
/// RAIM and `raim_excluded` agree with `spp_raim_on_fault.pos` and its trace extract.
#[test]
fn raim_on_agrees_with_the_c_program() {
    let epochs = fault_epochs();
    assert_eq!(epochs.len(), FAULT_EPOCHS);
    let lines = pos_lines("spp_raim_on_fault.pos");
    let blocks = read_raim_trace_extract("spp_raim_on_fault_trace.txt");
    let results = run(true, epochs);
    // The premise of the data: the first solve of C fails in the epochs 6 to 15, so RAIM runs
    // there and nowhere else; the epochs 1 to 5 and 16 to 20 have a first solution.
    assert_eq!(lines.len(), FAULT_EPOCHS);
    assert_eq!(
        blocks.iter().filter(|b| b.raim_records.is_some()).count(),
        FAULT_RANGE.count()
    );
    let errors = compare_with_c("spp_raim_on_fault", epochs, &results, &lines, &blocks);
    assert_eq!(errors, 0);
    compare_raim_lines(epochs, &results, &blocks);
}

/// Rule 2: the same file with `raim = false`: the epochs 6 to 15 have no solution in C and
/// an error in Rust; no line (r1) to (r5); `raim_excluded` is `None` everywhere.
#[test]
fn raim_off_agrees_with_the_c_program() {
    let epochs = fault_epochs();
    assert_eq!(epochs.len(), FAULT_EPOCHS);
    let lines = pos_lines("spp_raim_off_fault.pos");
    let blocks = read_raim_trace_extract("spp_raim_off_fault_trace.txt");
    let results = run(false, epochs);
    assert_eq!(lines.len(), FAULT_EPOCHS - FAULT_RANGE.count());
    for (index, block) in blocks.iter().enumerate() {
        assert!(block.raim_records.is_none(), "epoch {index}: (r1)");
        assert!(block.trials.is_empty(), "epoch {index}: trial lines");
        assert!(block.excluded.is_none(), "epoch {index}: (r5)");
        assert_eq!(
            block.error.is_some(),
            FAULT_RANGE.contains(&index),
            "epoch {index}: (e)"
        );
    }
    let errors = compare_with_c("spp_raim_off_fault", epochs, &results, &lines, &blocks);
    assert_eq!(errors, FAULT_RANGE.count());
    for (index, result) in results.iter().enumerate() {
        if let Ok(solution) = result {
            assert_eq!(solution.raim_excluded, None, "epoch {index}");
        }
    }
}

/// Rule 3: the clean hour with `raim = true`: all 120 epochs agree with `spp_multi_str1.pos`
/// and nothing is excluded (C never calls `raim_fde` here, `commands.txt`, section 11).
#[test]
fn raim_changes_nothing_on_the_clean_hour() {
    let epochs = clean_epochs();
    assert_eq!(epochs.len(), CLEAN_EPOCHS);
    let lines = pos_lines("spp_multi_str1.pos");
    assert_eq!(lines.len(), CLEAN_EPOCHS);
    let results = run(true, epochs);
    assert_eq!(results.len(), lines.len());
    let mut largest = Largest::default();
    for (index, (result, line)) in results.iter().zip(&lines).enumerate() {
        let solution = result
            .as_ref()
            .unwrap_or_else(|error| panic!("epoch {index}: {error:?}"));
        assert_pos_line(
            "clean hour with RAIM: ",
            index,
            solution,
            line,
            &mut largest,
        );
        assert_eq!(solution.raim_excluded, None, "epoch {index}");
    }
    println!(
        "clean hour with RAIM on: compared epochs: {}",
        results.len()
    );
    print_largest(&largest);
}

/// The solution lines of a `.pos` text without CR, each cut to the 15 fields.
fn field_lines(name: &str) -> Vec<String> {
    pos_text(name)
        .lines()
        .map(|line| line.trim_end_matches('\r'))
        .filter(|line| !line.starts_with('%') && !line.trim().is_empty())
        .map(|line| {
            assert!(line.len() >= FIELD_CHARACTERS, "{line:?}");
            line[..FIELD_CHARACTERS].to_string()
        })
        .collect()
}

/// Rule 4: the stored C files differ only by the option file before the first fault: the
/// first 132 characters of the solution lines of the epochs 1 to 5 are byte equal.
#[test]
fn stored_runs_agree_before_the_fault() {
    let off = field_lines("spp_raim_off_fault.pos");
    let on = field_lines("spp_raim_on_fault.pos");
    assert!(off.len() >= EPOCHS_BEFORE_FAULT);
    assert!(on.len() >= EPOCHS_BEFORE_FAULT);
    for (index, (off_line, on_line)) in off.iter().zip(&on).take(EPOCHS_BEFORE_FAULT).enumerate() {
        assert_eq!(off_line, on_line, "epoch {}", index + 1);
    }
    // Without the rule the test would pass on two equal files: the lines after the fault are
    // different in the number of lines (10 and 20).
    assert_ne!(off.len(), on.len());
}
