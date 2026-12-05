//! Comparison of the multi-system single point positioning of `rtklib2-core` with the
//! stored output of the C program `rnx2rtkp` built from the reference commit.
//!
//! Source of the expected values: `testdata/reference/spp_multi_str1.pos` (run
//! `-sys G,R,E,J,C`), `testdata/reference/spp_nogps_str1.pos` (run `-sys R,E,J,C`) and
//! `testdata/reference/spp_multi_str1_trace.txt` (the lines `3 satposs` and `4 satposs`).
//! The C call chain is `procpos` and `inputobs` (`src/postpos.c`), `rtkpos`, `pntpos`
//! (`src/pntpos.c:646`) with `satposs` (`src/ephemeris.c:781`), `estpos` (`src/pntpos.c:401`),
//! `rescode` (`:277`), `prange` (`:110`) and `valsol` (`:371`), `satexclude`
//! (`src/rtkcmn.c:531`), and `outsols` (`src/solution.c:1725`) with `outpos`. The runs are
//! described in `testdata/reference/commands.txt`, sections 8 and 9. The data is the station
//! STR1: `testdata/rinex/STR100AUS_R_20263000000_01H_30S_MO.rnx` and
//! `testdata/rinex/STR100AUS_R_20263000000_01D_MN.rnx`.
//!
//! The rule tests at the end change copies of the navigation data and of the epochs and
//! compare the engine with the stored C solutions or with itself; each says which C line
//! defines the rule.

mod common;

use common::{
    DEVIATION_BOUND, MultiTraceExtract, POSITION_BOUND, PosDifference, PosLine, TIME_BOUND,
    compare_pos_line, parse_pos_lines, read_multi_trace_extract, satellite_of_c_number, testdata,
};
use rtklib2_core::Error;
use rtklib2_core::ephemeris::{Ephemeris, GroupDelay, Navigation};
use rtklib2_core::obs::ObsEpoch;
use rtklib2_core::sat::{Satellite, System};
use rtklib2_core::signal::Code;
use rtklib2_core::spp::{Solution, Spp, SppOptions};
use rtklib2_formats::rinex::{read_nav_file, read_obs_file};
use std::sync::OnceLock;

/// Number of epochs of the observation file (the trace has 120 `3 satposs` lines).
const EPOCHS: usize = 120;

/// The systems of the run `spp_multi_str1`: `-sys G,R,E,J,C`.
const SYSTEMS_WITH_GPS: [System; 5] = [
    System::Gps,
    System::Glonass,
    System::Galileo,
    System::Qzss,
    System::BeiDou,
];

/// The systems of the run `spp_nogps_str1`: `-sys R,E,J,C`.
const SYSTEMS_WITHOUT_GPS: [System; 4] = [
    System::Glonass,
    System::Galileo,
    System::Qzss,
    System::BeiDou,
];

fn epochs() -> &'static [ObsEpoch] {
    static EPOCHS: OnceLock<Vec<ObsEpoch>> = OnceLock::new();
    EPOCHS.get_or_init(|| {
        read_obs_file(testdata("rinex").join("STR100AUS_R_20263000000_01H_30S_MO.rnx"))
            .expect("stored observation file")
            .epochs
    })
}

fn nav() -> &'static Navigation {
    static NAV: OnceLock<Navigation> = OnceLock::new();
    NAV.get_or_init(|| {
        read_nav_file(testdata("rinex").join("STR100AUS_R_20263000000_01D_MN.rnx"))
            .expect("stored navigation file")
    })
}

fn trace() -> &'static MultiTraceExtract {
    static TRACE: OnceLock<MultiTraceExtract> = OnceLock::new();
    TRACE.get_or_init(read_multi_trace_extract)
}

fn pos_lines(name: &str) -> Vec<PosLine> {
    let path = testdata("reference").join(name);
    let text = std::fs::read_to_string(&path)
        .unwrap_or_else(|error| panic!("cannot read {}: {error}", path.display()));
    parse_pos_lines(&text)
}

fn options(systems: &[System]) -> SppOptions {
    let mut options = SppOptions::default();
    options.systems = systems.to_vec();
    options
}

/// One `Spp` over the epochs in order.
fn run(systems: &[System], epochs: &[ObsEpoch], nav: &Navigation) -> Vec<Result<Solution, Error>> {
    let mut spp = Spp::new(options(systems));
    epochs.iter().map(|epoch| spp.solve(epoch, nav)).collect()
}

/// Largest difference of each column, for the print.
#[derive(Default)]
struct Largest {
    time: f64,
    position: [f64; 3],
    deviations: [f64; 6],
}

impl Largest {
    fn add(&mut self, d: &PosDifference) {
        self.time = self.time.max(d.time);
        for (m, v) in self.position.iter_mut().zip(&d.position) {
            *m = m.max(*v);
        }
        for (m, v) in self.deviations.iter_mut().zip(&d.deviations) {
            *m = m.max(*v);
        }
    }
}

/// Rule 1 and the common part of rule 2: every C line has one solution at its epoch and
/// none is extra; Q and ns are equal; time, position and the six standard deviations are
/// within the bounds of the S2 tests (R16). Returns the solutions.
fn compare_run(name: &str, systems: &[System]) -> Vec<Solution> {
    let epochs = epochs();
    assert_eq!(epochs.len(), EPOCHS);
    let lines = pos_lines(name);
    assert_eq!(lines.len(), EPOCHS, "{name}: one line for each epoch");
    let results = run(systems, epochs, nav());
    assert_eq!(results.len(), lines.len());
    let mut largest = Largest::default();
    let mut solutions = Vec::new();
    for (index, (result, line)) in results.iter().zip(&lines).enumerate() {
        let solution = result
            .as_ref()
            .unwrap_or_else(|error| panic!("{name}: epoch {index}: {error:?}"));
        let d = compare_pos_line(solution, line);
        largest.add(&d);
        assert!(d.same_week, "{name}: epoch {index}: week");
        assert!(
            d.time <= TIME_BOUND,
            "{name}: epoch {index}: time {}",
            d.time
        );
        for (axis, value) in d.position.iter().enumerate() {
            assert!(
                *value <= POSITION_BOUND,
                "{name}: epoch {index}: position axis {axis} differs by {value}"
            );
        }
        assert!(d.same_q, "{name}: epoch {index}: Q {:?}", solution.status);
        assert!(
            d.same_satellites,
            "{name}: epoch {index}: ns {} against {}",
            solution.satellites, line.ns
        );
        for (column, value) in d.deviations.iter().enumerate() {
            assert!(
                *value <= DEVIATION_BOUND,
                "{name}: epoch {index}: deviation {column} differs by {value}"
            );
        }
        assert!(d.age_ratio_none, "{name}: epoch {index}: age and ratio");
        solutions.push(solution.clone());
    }
    println!("{name}: compared epochs: {}", solutions.len());
    println!("largest time of week difference: {:.3e} s", largest.time);
    println!(
        "largest position difference north, east, up: {:.3e} {:.3e} {:.3e} m",
        largest.position[0], largest.position[1], largest.position[2]
    );
    println!(
        "largest deviation difference sdn, sde, sdu, sdne, sdeu, sdun: \
         {:.3e} {:.3e} {:.3e} {:.3e} {:.3e} {:.3e} m",
        largest.deviations[0],
        largest.deviations[1],
        largest.deviations[2],
        largest.deviations[3],
        largest.deviations[4],
        largest.deviations[5]
    );
    let counts: Vec<usize> = solutions.iter().map(|s| s.satellites).collect();
    println!(
        "ns from {} to {}",
        counts.iter().min().unwrap(),
        counts.iter().max().unwrap()
    );
    solutions
}

/// Rule 1: `spp_multi_str1.pos`, the systems of `-sys G,R,E,J,C`.
#[test]
fn five_systems_agree_with_the_c_program() {
    let solutions = compare_run("spp_multi_str1.pos", &SYSTEMS_WITH_GPS);
    // The groups of the used satellites: the offsets are listed in the C order.
    let first = &solutions[0];
    let systems: Vec<System> = first.time_offsets.iter().map(|t| t.system).collect();
    assert_eq!(
        systems,
        [
            System::Glonass,
            System::Galileo,
            System::BeiDou,
            System::Qzss
        ]
    );
    println!("time offsets of epoch 0 (ns):");
    for offset in &first.time_offsets {
        println!("{:?}: {:.3}", offset.system, offset.offset * 1e9);
    }
}

/// Rule 2: `spp_nogps_str1.pos`, the systems of `-sys R,E,J,C`: no GPS satellite, so the
/// clock of GPS is not estimated: `clock_bias` is 0.0 (C ties `x[3]` by the constraint row
/// of column 3, `src/pntpos.c:362-367`, so its update is 0 up to rounding and nothing of it
/// is printed; the engine does not estimate it) and the time of the solution is the
/// observation time (`src/pntpos.c:441`).
#[test]
fn four_systems_without_gps_agree_with_the_c_program() {
    let solutions = compare_run("spp_nogps_str1.pos", &SYSTEMS_WITHOUT_GPS);
    assert_eq!(solutions.len(), epochs().len());
    for (index, (solution, epoch)) in solutions.iter().zip(epochs()).enumerate() {
        assert_eq!(solution.clock_bias, 0.0, "epoch {index}");
        assert_eq!(solution.time, epoch.time, "epoch {index}");
    }
    println!("clock_bias is 0.0 and time is the observation time in {EPOCHS} epochs");
}

/// A copy of the navigation data with a change in each Kepler record (the GLONASS records
/// and the ionosphere parameters stay). The change does not touch the sort key or the key of
/// the duplicate rule (`satellite`, `toe`, `iode`, `ttr`, `code`), so all records stay in the
/// same order.
fn changed_nav(change: impl Fn(&mut Ephemeris)) -> Navigation {
    let nav = nav();
    let mut records = nav.ephemerides().to_vec();
    for record in &mut records {
        change(record);
    }
    let mut copy = Navigation::new(records, nav.klobuchar().cloned());
    for record in nav.glonass_ephemerides() {
        copy.insert_glonass(record.clone());
    }
    assert_eq!(copy.ephemerides().len(), nav.ephemerides().len());
    copy
}

fn satellite(system: System, prn: u8) -> Satellite {
    Satellite::new(system, prn).expect("a valid satellite")
}

/// The satellite `Jnn` of QZSS.
fn qzss(number: u8) -> Satellite {
    format!("J{number:02}")
        .parse()
        .expect("a valid QZSS satellite id")
}

/// The C satellite number of a satellite, found in the table of `satellite_of_c_number`
/// (R17), so that the test has no number of its own.
fn c_number_of(satellite: Satellite) -> u8 {
    (1..=u8::MAX)
        .find(|number| satellite_of_c_number(*number) == Some(satellite))
        .expect("a C number")
}

/// The distance of the position of a solution from the position of a `.pos` line (m, local
/// north, east, up).
fn distance_to_line(solution: &Solution, line: &PosLine) -> f64 {
    let d = compare_pos_line(solution, line).position;
    (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt()
}

/// Rule 3: C takes the group delay of the first record of a satellite (`gettgd`,
/// `src/pntpos.c:89-92`, which does not call `seleph`). In a copy of the navigation data
/// every Galileo record gets the group delay of the record that `select` gives for the
/// first epoch (the rule of the selected record). Then the first-epoch position differs
/// from the C line by more than `10 * POSITION_BOUND`, and the first-record rule of the
/// engine (rule 1) is the one that matches C. Satellites without a selected record keep
/// their records.
#[test]
fn the_group_delay_of_the_selected_record_does_not_match_c() {
    let time = epochs()[0].time;
    let reference = nav();
    let copy = changed_nav(|record| {
        if record.satellite.system() == System::Galileo
            && let Some(selected) = reference.select(record.satellite, time)
        {
            record.group_delay = selected.group_delay;
        }
    });
    let mut changed = 0;
    for (old, new) in reference.ephemerides().iter().zip(copy.ephemerides()) {
        if old.group_delay != new.group_delay {
            changed += 1;
        }
    }
    let lines = pos_lines("spp_multi_str1.pos");
    let own = Spp::new(options(&SYSTEMS_WITH_GPS))
        .solve(&epochs()[0], reference)
        .expect("first epoch");
    let moved = Spp::new(options(&SYSTEMS_WITH_GPS))
        .solve(&epochs()[0], &copy)
        .expect("first epoch with the changed delays");
    let own_distance = distance_to_line(&own, &lines[0]);
    let moved_distance = distance_to_line(&moved, &lines[0]);
    println!(
        "records with another group delay: {changed}; distance to the C line: \
         {own_distance:.6} m (first record), {moved_distance:.6} m (selected record); \
         bound {:.6} m",
        10.0 * POSITION_BOUND
    );
    assert!(changed > 0);
    assert!(own_distance <= POSITION_BOUND);
    assert!(
        moved_distance > 10.0 * POSITION_BOUND,
        "distance {moved_distance}"
    );
}

/// The epochs where the trace has a `4 satposs` line of the C satellite number. The trace
/// has one block for each epoch.
fn epochs_with_trace_line(number: u8) -> Vec<bool> {
    let blocks = &trace().extract.epochs;
    assert_eq!(blocks.len(), EPOCHS);
    blocks
        .iter()
        .map(|epoch| epoch.satellites.iter().any(|line| line.sat == number))
        .collect()
}

/// Rule 4 (a): J02, J03 and J07 have `svh` 1 in the file. `satexclude` masks the bit 0 of
/// QZSS (`svh&=0xFE`, `src/rtkcmn.c:542`), so C uses them; with `svh` 0 the solutions are
/// the same to the last bit. A rule `svh != 0` for QZSS would drop three satellites in the
/// original data and give another `ns`.
#[test]
fn qzss_health_bit_zero_changes_nothing() {
    let numbers = [2, 3, 7];
    let wanted: Vec<Satellite> = numbers.iter().map(|n| qzss(*n)).collect();
    let healthy = changed_nav(|record| {
        if wanted.contains(&record.satellite) {
            assert_eq!(record.svh, 1, "{}", record.satellite);
            record.svh = 0;
        }
    });
    let original = run(&SYSTEMS_WITH_GPS, epochs(), nav());
    let changed = run(&SYSTEMS_WITH_GPS, epochs(), &healthy);
    assert_eq!(original.len(), EPOCHS);
    assert_eq!(original, changed);
    // C has a satellite state for the three satellites in every epoch (a `4 satposs` line
    // is written before `satexclude` and the mask, `src/ephemeris.c:839`).
    for satellite in &wanted {
        let seen = epochs_with_trace_line(c_number_of(*satellite));
        assert_eq!(seen.len(), EPOCHS);
        assert!(seen.iter().all(|seen| *seen), "{satellite}");
    }
}

/// Rule 4 (b): E14 (C number 73) has `svh` 16 in the file, so C excludes it (`svh!=0`,
/// `src/rtkcmn.c:548-551`). With `svh` 0 in all its records it is used in the epochs where
/// the trace has a `4 satposs` line of it, so `ns` is larger by 1 there, and the same in
/// the other epochs. The test prints the count of the epochs.
#[test]
fn an_unhealthy_galileo_satellite_is_used_when_it_is_healthy() {
    const E14_C_NUMBER: u8 = 73;
    let e14 = satellite_of_c_number(E14_C_NUMBER).expect("number 73");
    assert_eq!(e14, satellite(System::Galileo, 14));
    let healthy = changed_nav(|record| {
        if record.satellite == e14 {
            record.svh = 0;
        }
    });
    let original = run(&SYSTEMS_WITH_GPS, epochs(), nav());
    let changed = run(&SYSTEMS_WITH_GPS, epochs(), &healthy);
    let seen = epochs_with_trace_line(E14_C_NUMBER);
    assert_eq!(original.len(), EPOCHS);
    assert_eq!(changed.len(), EPOCHS);
    assert_eq!(seen.len(), EPOCHS);
    let mut plus_one = 0;
    for (index, ((a, b), line)) in original.iter().zip(&changed).zip(&seen).enumerate() {
        let a = a.as_ref().expect("original solution");
        let b = b.as_ref().expect("changed solution");
        if *line {
            assert_eq!(b.satellites, a.satellites + 1, "epoch {index}");
            plus_one += 1;
        } else {
            assert_eq!(b.satellites, a.satellites, "epoch {index}");
        }
    }
    println!("epochs with ns larger by 1: {plus_one} (epochs with a trace line of E14)");
    assert_eq!(plus_one, seen.iter().filter(|seen| **seen).count());
    assert!(plus_one > 0);
}

/// The copy of the epochs without the code selection (RINEX 2.11 rule: the best code).
fn without_selection() -> Vec<ObsEpoch> {
    epochs()
        .iter()
        .map(|epoch| ObsEpoch {
            code_selection: None,
            ..epoch.clone()
        })
        .collect()
}

/// Rule 4 (c): J04, J08 and J09 have no `C1C` (the selected code of index 0 for QZSS) but
/// another code of index 0 has a value. With the selection of the reader C does not use
/// them (`P[0]` is 0, `prange`, `src/pntpos.c:123`), so `svh` 0 changes nothing, to the
/// last bit. Without a selection the best code is the pseudorange: then J08 (16.9 degrees)
/// and J09 (36.5 degrees) are above the mask and a copy with `svh` 0 has a larger `ns` than
/// the unchanged data (where C excludes them as unhealthy) in at least one epoch.
#[test]
fn a_blank_selected_code_is_not_used_but_the_best_code_is() {
    let numbers = [4, 8, 9];
    let wanted: Vec<Satellite> = numbers.iter().map(|n| qzss(*n)).collect();
    let healthy = changed_nav(|record| {
        if wanted.contains(&record.satellite) {
            record.svh = 0;
        }
    });
    // With the reader's selection nothing changes.
    let original = run(&SYSTEMS_WITH_GPS, epochs(), nav());
    let changed = run(&SYSTEMS_WITH_GPS, epochs(), &healthy);
    assert_eq!(original.len(), EPOCHS);
    assert_eq!(original, changed);
    // The precondition: in epoch 0 the selected code of J09 has no value and another code
    // of the same frequency has one.
    let epoch = &epochs()[0];
    let selection = epoch.code_selection.as_ref().expect("RINEX 3 selection");
    let selected = selection.code(System::Qzss, 0).expect("a selected code");
    assert_eq!(selected, Code::L1C);
    let j09 = epoch
        .satellites
        .iter()
        .find(|sat| sat.satellite == qzss(9))
        .expect("J09 in epoch 0");
    assert!(
        j09.signals
            .iter()
            .all(|s| s.code != selected || s.pseudorange.is_none())
    );
    assert!(j09.pseudorange(0, Some(selection)).is_none());
    assert!(j09.best_pseudorange(0).is_some());
    // Without the selection.
    let plain = without_selection();
    let original = run(&SYSTEMS_WITH_GPS, &plain, nav());
    let changed = run(&SYSTEMS_WITH_GPS, &plain, &healthy);
    assert_eq!(original.len(), EPOCHS);
    assert_eq!(changed.len(), EPOCHS);
    // epoch 0 is the epoch of the precondition above
    let (first_original, first_changed) = (original[0].as_ref(), changed[0].as_ref());
    assert!(
        first_changed.expect("changed").satellites > first_original.expect("original").satellites
    );
    let mut larger = 0;
    for (index, (a, b)) in original.iter().zip(&changed).enumerate() {
        let (a, b) = (a.as_ref().expect("original"), b.as_ref().expect("changed"));
        assert!(b.satellites >= a.satellites, "epoch {index}");
        if b.satellites > a.satellites {
            larger += 1;
        }
    }
    println!("without the selection, epochs with a larger ns: {larger} of {EPOCHS}");
    assert!(larger >= 1);
}

/// A rule test of the option `systems`: a satellite of a system that is not in the list is
/// not used, placed where its row changes the solution (the satellites of the system are
/// used in the C runs of rule 1), and the order and repeats of the list have no meaning. The
/// C line is `postpos`, `src/postpos.c:457-461`.
#[test]
fn a_system_that_is_not_in_the_list_is_not_used() {
    let epoch = &epochs()[0];
    let nav = nav();
    let solve = |systems: &[System], epoch: &ObsEpoch| {
        Spp::new(options(systems))
            .solve(epoch, nav)
            .expect("a solution")
    };
    let only_gps = solve(&[System::Gps], epoch);
    for system in [
        System::Glonass,
        System::Galileo,
        System::Qzss,
        System::BeiDou,
    ] {
        // the epoch with the satellites of this system removed gives the same solution
        let mut reduced = epoch.clone();
        reduced
            .satellites
            .retain(|sat| sat.satellite.system() != system);
        assert!(reduced.satellites.len() < epoch.satellites.len());
        assert_eq!(solve(&[System::Gps], &reduced), only_gps, "{system:?}");
        // the system in the list changes the solution
        let with = solve(&[System::Gps, system], epoch);
        assert!(with.satellites > only_gps.satellites, "{system:?}");
        assert_ne!(with.position, only_gps.position, "{system:?}");
        assert_eq!(with.time_offsets.len(), 1, "{system:?}");
        assert_eq!(with.time_offsets[0].system, system);
    }
    // order and repeats
    let a = solve(&[System::Gps, System::Galileo], epoch);
    let b = solve(&[System::Galileo, System::Gps, System::Galileo], epoch);
    assert_eq!(a, b);
}

/// The group delay of every kind is a variant that fits the system of the record.
#[test]
fn stored_group_delays_fit_their_systems() {
    for record in nav().ephemerides() {
        let fits = matches!(
            (record.satellite.system(), record.group_delay),
            (
                System::Gps | System::Qzss | System::Navic,
                GroupDelay::Tgd(_)
            ) | (System::Galileo, GroupDelay::Galileo { .. })
                | (System::BeiDou, GroupDelay::BeiDou { .. })
        );
        assert!(fits, "{}: {:?}", record.satellite, record.group_delay);
    }
}
