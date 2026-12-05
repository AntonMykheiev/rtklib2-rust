//! Comparison of the single point positioning of `rtklib2-core` with the stored output
//! of the C program `rnx2rtkp` built from the reference commit.
//!
//! Source of the expected values: `testdata/reference/spp_gps_0759.pos` (the solution
//! lines) and `testdata/reference/spp_gps_0759_trace.txt` (the `gdop error` lines). The
//! C call chain that gives them is `procpos` and `inputobs` (`src/postpos.c`), `rtkpos`
//! (`src/rtkpos.c:2346`), `pntpos` (`src/pntpos.c:646`) with `satposs`
//! (`src/ephemeris.c:781`), `estpos` (`src/pntpos.c:401`), `rescode` (`:277`) and
//! `valsol` (`:371`), and `outsols` (`src/solution.c:1745`) with `outpos`. The run is
//! `rnx2rtkp -p 0 -sys G`, see `testdata/reference/commands.txt`.

mod common;

use common::{
    DEVIATION_BOUND, PosDifference, compare_pos_line, read_pos_lines, read_trace_extract, testdata,
};
use rtklib2_core::Error;
use rtklib2_core::coord::{ecef_to_geodetic, geodetic_to_ecef};
use rtklib2_core::ephemeris::{GroupDelay, Navigation};
use rtklib2_core::geometry::{azimuth_elevation, geometric_distance};
use rtklib2_core::obs::{ObsEpoch, SatObs, SignalObs};
use rtklib2_core::sat::{Satellite, System};
use rtklib2_core::signal::Code;
use rtklib2_core::spp::{Solution, Spp, SppOptions};
use rtklib2_formats::rinex::{read_nav_file, read_obs_file};

/// Start value of the bound of the time of week (s): the `.pos` file prints 3 decimals
/// (at most 0.0005); 1e-6 is a float margin. `untested`.
const TIME_BOUND: f64 = 0.0005 + 1e-6;

/// Bound of one position axis in local metres (m). The `.pos` file prints the latitude
/// and longitude with 9 decimals and the height with 4 decimals, so a printed value is
/// off by at most half a print step: 5e-10 deg of latitude is 5.57e-5 m (5e-10 *
/// PI/180 * RE_WGS84), 5e-10 deg of longitude is 4.55e-5 m at the latitude 35.16 deg
/// (times its cosine), and 5e-5 m of height. The measured largest differences of this
/// head are 5.55e-5, 4.53e-5 and 4.98e-5 m (north, east, up), that is the print
/// rounding. The bound is 1e-4 m, a little below twice the largest print rounding. The
/// old start value of the record was 0.001 m. `untested`.
const POSITION_BOUND: f64 = 1e-4;

/// Start value of the bound of the GDOP of a rejected epoch: the trace prints 1
/// decimal (at most 0.05). `untested`.
const GDOP_BOUND: f64 = 0.05 + 1e-6;

/// Start value of the bound of the time of day of a rejected epoch (s): the trace
/// prints the time of the solution with 2 decimals; the receiver clock bias of this
/// data set is about 5 ms. `untested`.
const TRACE_TIME_BOUND: f64 = 0.02;

/// Number of epochs of the observation file (trace: 120 `satposs` blocks).
const EPOCHS: usize = 120;

/// Number of solution lines of the `.pos` file.
const SOLUTIONS: usize = 115;

fn gps(prn: u8) -> Satellite {
    Satellite::new(System::Gps, prn).expect("valid satellite")
}

fn stored_epochs() -> Vec<ObsEpoch> {
    read_obs_file(testdata("rinex").join("07590920.05o"))
        .expect("stored observation file")
        .epochs
}

fn stored_nav() -> Navigation {
    read_nav_file(testdata("rinex").join("07590920.05n")).expect("stored navigation file")
}

/// The result of one run of one `Spp` with the default options over all epochs.
fn run(epochs: &[ObsEpoch], nav: &Navigation) -> Vec<Result<Solution, Error>> {
    let mut spp = Spp::new(SppOptions::default());
    epochs.iter().map(|epoch| spp.solve(epoch, nav)).collect()
}

/// Time of day (s) of a trace time text `hh:mm:ss.ss`.
fn trace_seconds(text: &str) -> f64 {
    let parts: Vec<f64> = text
        .split(':')
        .map(|p| p.parse().expect("number in the time text"))
        .collect();
    parts[0] * 3600.0 + parts[1] * 60.0 + parts[2]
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

/// Source: the 115 solution lines of the stored `.pos` file and the 5 `gdop error`
/// lines of the stored trace. Outcome rule 2 of RR-10.
#[test]
fn reference_run_agrees_with_the_c_program() {
    let epochs = stored_epochs();
    assert_eq!(epochs.len(), EPOCHS);
    let lines = read_pos_lines();
    assert_eq!(lines.len(), SOLUTIONS);
    let trace = read_trace_extract();
    assert_eq!(trace.epochs.len(), EPOCHS);

    let results = run(&epochs, &stored_nav());

    let mut line_index = 0;
    let mut largest = Largest::default();
    let mut ok_count = 0;
    let mut rejected: Vec<usize> = Vec::new();
    for (index, result) in results.iter().enumerate() {
        match result {
            Ok(solution) => {
                ok_count += 1;
                let line = lines
                    .get(line_index)
                    .unwrap_or_else(|| panic!("epoch {index}: more solutions than lines"));
                line_index += 1;
                let d = compare_pos_line(solution, line);
                largest.add(&d);
                assert!(d.same_week, "epoch {index}: week");
                assert!(d.time <= TIME_BOUND, "epoch {index}: time {}", d.time);
                for (axis, value) in d.position.iter().enumerate() {
                    assert!(
                        *value <= POSITION_BOUND,
                        "epoch {index}: position axis {axis} differs by {value}"
                    );
                }
                assert!(d.same_q, "epoch {index}: Q {:?}", solution.status);
                assert!(
                    d.same_satellites,
                    "epoch {index}: ns {} against {}",
                    solution.satellites, line.ns
                );
                for (column, value) in d.deviations.iter().enumerate() {
                    assert!(
                        *value <= DEVIATION_BOUND,
                        "epoch {index}: deviation {column} differs by {value}"
                    );
                }
                assert!(d.age_ratio_none, "epoch {index}: age and ratio");
            }
            Err(_) => rejected.push(index),
        }
    }
    assert_eq!(ok_count, SOLUTIONS);
    assert_eq!(line_index, SOLUTIONS);

    // The last five epochs have no solution: `gdop error` in the trace.
    assert_eq!(rejected, (SOLUTIONS..EPOCHS).collect::<Vec<_>>());
    assert_eq!(trace.point_errors.len(), rejected.len());
    let mut largest_gdop: f64 = 0.0;
    let mut largest_trace_time: f64 = 0.0;
    for (index, point_error) in rejected.iter().zip(&trace.point_errors) {
        assert_eq!(point_error.after_epoch, *index);
        let Err(Error::BadGeometry { gdop: Some(gdop) }) = &results[*index] else {
            panic!("epoch {index}: {:?}", results[*index]);
        };
        let difference = (gdop - point_error.gdop).abs();
        assert!(
            difference <= GDOP_BOUND,
            "epoch {index}: GDOP {gdop} against {}",
            point_error.gdop
        );
        largest_gdop = largest_gdop.max(difference);
        let calendar = epochs[*index].time.to_calendar();
        let seconds = calendar[3] * 3600.0 + calendar[4] * 60.0 + calendar[5];
        let time_difference = (seconds - trace_seconds(&point_error.time)).abs();
        assert!(
            time_difference <= TRACE_TIME_BOUND,
            "epoch {index}: time of day {seconds} against {}",
            point_error.time
        );
        largest_trace_time = largest_trace_time.max(time_difference);
        println!(
            "rejected epoch {index}: gdop {gdop:.3} (trace {}), time of day {seconds:.3} (trace {})",
            point_error.gdop, point_error.time
        );
    }

    println!("Ok: {ok_count}, rejected: {}", rejected.len());
    println!("largest time of week difference: {:.3e} s", largest.time);
    println!(
        "largest position difference north, east, up: {:.3e} {:.3e} {:.3e} m",
        largest.position[0], largest.position[1], largest.position[2]
    );
    println!(
        "largest deviation difference sdn, sde, sdu, sdne, sdeu, sdun: {:.3e} {:.3e} {:.3e} {:.3e} {:.3e} {:.3e} m",
        largest.deviations[0],
        largest.deviations[1],
        largest.deviations[2],
        largest.deviations[3],
        largest.deviations[4],
        largest.deviations[5]
    );
    println!(
        "largest gdop difference: {largest_gdop:.3e}, largest trace time difference: {largest_trace_time:.3e} s"
    );
}

// The tests below take their inputs from the first epoch of the stored data (2005/04/02
// 00:00:00 GPST). The C result of this epoch is the first line of the `.pos` file: ns
// is 7. G03 is the one satellite of the epoch below the 15 degree mask. Source: the
// satellite positions `rs` of the epoch in the stored C trace
// (`testdata/reference/spp_gps_0759_trace.txt`) and the C position of line 1 of
// `testdata/reference/spp_gps_0759.pos`; the test `g03_is_below_the_mask_in_the_c_data`
// computes the elevations (G03 about 9.7 degrees, the next lowest about 16.2 degrees).
// The rule tests compare the engine with itself on changed inputs; each test says
// which C line defines the rule.

/// The satellite of the first epoch that is below the elevation mask.
const MASKED_PRN: u8 = 3;

fn solve_first(epoch: &ObsEpoch, nav: &Navigation) -> Result<Solution, Error> {
    Spp::new(SppOptions::default()).solve(epoch, nav)
}

fn without(epoch: &ObsEpoch, prns: &[u8]) -> ObsEpoch {
    let mut e = epoch.clone();
    e.satellites.retain(|s| !prns.contains(&s.satellite.prn()));
    e
}

fn only(epoch: &ObsEpoch, prns: &[u8]) -> ObsEpoch {
    let mut e = epoch.clone();
    e.satellites.retain(|s| prns.contains(&s.satellite.prn()));
    e
}

fn signal(pseudorange: Option<f64>) -> SignalObs {
    SignalObs {
        code: Code::L1C,
        pseudorange,
        phase: None,
        doppler: None,
        snr: None,
        lli: 0,
    }
}

/// Distance between two solutions (m).
fn distance(a: &Solution, b: &Solution) -> f64 {
    a.position
        .iter()
        .zip(&b.position)
        .map(|(x, y)| (x - y) * (x - y))
        .sum::<f64>()
        .sqrt()
}

/// The TGD (s) of a GPS record.
fn gps_delay_of(group_delay: GroupDelay) -> f64 {
    match group_delay {
        GroupDelay::Tgd(delay) => delay,
        other => panic!("a GPS record has a TGD, not {other:?}"),
    }
}

/// Outcome rule 8 of RR-50: C `gettgd` (`src/pntpos.c:78-94`, called by `prange`,
/// `src/pntpos.c:165`) takes the TGD of the first record of the satellite in the whole
/// sorted list, not of the record that `seleph` chose. The engine does the same
/// (`SatState::group_delay`). A record of G11 one day earlier with another TGD sorts
/// first in the list (`uniqeph` sorts by `ttr`, `src/rtkcmn.c:2972`) but is not
/// selected for the epoch. The C result is worked out here by giving the selected record
/// the TGD that C would take.
#[test]
fn group_delay_comes_from_the_first_record() {
    let epochs = stored_epochs();
    let nav = stored_nav();
    let epoch = &epochs[0];
    let g11 = gps(11);
    let reference = solve_first(epoch, &nav).expect("first epoch");

    // On the reference data C and this engine use the same TGD in every epoch: for each
    // observed satellite the selected record has the TGD of the first record of the
    // satellite. The file has two satellites with two TGD values in their records, G15
    // (not observed) and G24 (observed): the early G24 records have -1.397e-9 s and
    // the later ones -9.313e-10 s. The stored epochs (00:00 to 00:59)
    // select only records of the first value, so the group delay of the first record
    // changes no result there.
    let mut observed: Vec<Satellite> = epochs
        .iter()
        .flat_map(|e| e.satellites.iter().map(|s| s.satellite))
        .collect();
    observed.sort();
    observed.dedup();
    assert!(!observed.contains(&gps(15)) && observed.contains(&gps(24)));
    let first_delay = |sat: Satellite| {
        nav.ephemerides()
            .iter()
            .find(|e| e.satellite == sat)
            .map(|e| gps_delay_of(e.group_delay))
            .expect("a record")
    };
    for epoch in &epochs {
        for obs in &epoch.satellites {
            let sat = obs.satellite;
            let selected = nav.select(sat, epoch.time).expect("a record");
            assert_eq!(
                gps_delay_of(selected.group_delay),
                first_delay(sat),
                "{sat} at {}",
                epoch.time.format(0)
            );
        }
    }
    assert!(
        nav.ephemerides()
            .iter()
            .any(|e| e.satellite == gps(24) && gps_delay_of(e.group_delay) != first_delay(gps(24)))
    );

    let selected = nav
        .select(g11, epoch.time)
        .expect("a record for G11")
        .clone();
    let other_delay = gps_delay_of(selected.group_delay) + 1.0e-8; // 3 m
    let mut earlier = selected.clone();
    earlier.toe = earlier.toe - 86400.0;
    earlier.toc = earlier.toc - 86400.0;
    earlier.ttr = earlier.ttr - 86400.0;
    earlier.group_delay = GroupDelay::Tgd(other_delay);
    let mut records = nav.ephemerides().to_vec();
    records.push(earlier);
    let with_earlier = Navigation::new(records, nav.klobuchar().copied());
    // C takes the TGD of the first record of G11: the earlier one. The earlier record is
    // not selected for the epoch.
    let first_of_g11 = with_earlier
        .ephemerides()
        .iter()
        .find(|e| e.satellite == g11)
        .unwrap();
    assert_eq!(first_of_g11.group_delay, GroupDelay::Tgd(other_delay));
    assert_eq!(
        with_earlier.select(g11, epoch.time).unwrap().group_delay,
        selected.group_delay
    );
    let state = with_earlier
        .satellite_state(g11, epoch.time, 2.0e7)
        .expect("a state for G11");
    assert_eq!(state.group_delay, GroupDelay::Tgd(other_delay));

    // What C computes: the selected record with the TGD of the first record. The
    // engine gives this solution to the last bit with the earlier record in the list.
    let mut records = nav.ephemerides().to_vec();
    for record in records.iter_mut().filter(|e| e.satellite == g11) {
        record.group_delay = GroupDelay::Tgd(other_delay);
    }
    let as_in_c = Navigation::new(records, nav.klobuchar().copied());
    let c_solution = solve_first(epoch, &as_in_c).expect("solution with the other TGD");
    assert_eq!(solve_first(epoch, &with_earlier), Ok(c_solution.clone()));
    assert!(
        distance(&c_solution, &reference) > 10.0 * POSITION_BOUND,
        "a TGD change of 3 m moved the position by {} m",
        distance(&c_solution, &reference)
    );
}

/// Outcome rule 3: an empty epoch gives `NoObservations` (C: `n<=0`,
/// `src/pntpos.c:659`).
#[test]
fn empty_epoch_gives_no_observations() {
    let epochs = stored_epochs();
    let mut empty = epochs[0].clone();
    empty.satellites.clear();
    assert_eq!(
        solve_first(&empty, &stored_nav()),
        Err(Error::NoObservations)
    );
}

/// Outcome rule 3: three usable satellites give `TooFewSatellites { used: 3 }` (C:
/// `nv<NX`, `src/pntpos.c:421`, with the constraint rows of `rescode` that add 5 to
/// the 3 used satellites: 8 rows are fewer than 9 states). The fourth satellite is in
/// the epoch, so its presence would change the result: it is below the mask (G03), or
/// unhealthy (a record with `svh` 1: `satexclude`, `src/rtkcmn.c:548`), or its
/// pseudorange is 0 (`src/pntpos.c:123`).
#[test]
fn three_usable_satellites_are_too_few() {
    let epochs = stored_epochs();
    let nav = stored_nav();
    let epoch = &epochs[0];
    let too_few = Err(Error::TooFewSatellites { used: 3 });

    // control: four used satellites do not give this error
    let four = only(epoch, &[8, 11, 19, 20]);
    assert!(!matches!(
        solve_first(&four, &nav),
        Err(Error::TooFewSatellites { .. })
    ));
    // G03 is below the mask at the solution but not at the start (0, 0, 0), where the
    // elevation of every satellite is PI/2 (`satazel`, `src/rtkcmn.c:3620`); the
    // count of the later iteration decides, so it is not 4.
    let masked = only(epoch, &[8, 11, 19, MASKED_PRN]);
    assert_eq!(masked.satellites.len(), 4);
    assert!(matches!(
        solve_first(&masked, &nav),
        Err(Error::TooFewSatellites { used }) if used < 4
    ));

    // the fourth one is unhealthy
    let mut records = nav.ephemerides().to_vec();
    for record in records.iter_mut().filter(|e| e.satellite == gps(20)) {
        record.svh = 1;
    }
    let unhealthy = Navigation::new(records, nav.klobuchar().copied());
    assert_eq!(solve_first(&four, &unhealthy), too_few);

    // the fourth one has a pseudorange of 0 in the L1 code
    let mut zero = four.clone();
    for obs in zero
        .satellites
        .iter_mut()
        .filter(|s| s.satellite.prn() == 20)
    {
        obs.signals = vec![signal(Some(0.0))];
    }
    assert_eq!(solve_first(&zero, &nav), too_few);
}

/// Outcome rule 3: a Galileo satellite in the epoch changes nothing (C: `navsys`
/// removes it before `pntpos`, and the design keeps GPS only in S2). It stands at the
/// start, in the middle and at the end, with the PRN of a used GPS satellite (so a
/// test of the PRN alone would see a duplicate) and with the PRN of the satellite
/// next to it.
#[test]
fn a_galileo_satellite_changes_nothing() {
    let epochs = stored_epochs();
    let nav = stored_nav();
    let epoch = &epochs[0];
    let reference = solve_first(epoch, &nav).expect("first epoch");
    for position in [0, 3, epoch.satellites.len()] {
        for prn in [7, 8, 30] {
            let mut with_galileo = epoch.clone();
            with_galileo.satellites.insert(
                position,
                SatObs {
                    satellite: Satellite::new(System::Galileo, prn).unwrap(),
                    signals: vec![signal(Some(21_000_000.0))],
                },
            );
            assert_eq!(
                solve_first(&with_galileo, &nav),
                Ok(reference.clone()),
                "position {position}, E{prn}"
            );
        }
    }
    // a Galileo-only epoch has no observation of the used system
    let mut galileo_only = epoch.clone();
    galileo_only.satellites = vec![SatObs {
        satellite: Satellite::new(System::Galileo, 7).unwrap(),
        signals: vec![signal(Some(21_000_000.0))],
    }];
    assert_eq!(solve_first(&galileo_only, &nav), Err(Error::NoObservations));
}

/// A GPS record without a signal, or without a pseudorange, is not used (C:
/// `satposs` finds no pseudorange, `src/ephemeris.c:797-801`, and `rescode` skips it).
/// It stands before, between and after the used satellites.
#[test]
fn a_record_without_pseudorange_changes_nothing() {
    let epochs = stored_epochs();
    let nav = stored_nav();
    let epoch = &epochs[0];
    let reference = solve_first(epoch, &nav).expect("first epoch");
    for signals in [vec![], vec![signal(None)]] {
        for position in [0, 4, epoch.satellites.len()] {
            let mut changed = epoch.clone();
            changed.satellites.insert(
                position,
                SatObs {
                    satellite: gps(31),
                    signals: signals.clone(),
                },
            );
            assert_eq!(solve_first(&changed, &nav), Ok(reference.clone()));
        }
    }
}

/// C `rescode` (`src/pntpos.c:300-305`): a record whose successor has the same
/// satellite is skipped together with its successor; two records that do not stand
/// side by side are both used.
#[test]
fn duplicate_records_follow_rescode() {
    let epochs = stored_epochs();
    let nav = stored_nav();
    let epoch = &epochs[0];
    let index = epoch
        .satellites
        .iter()
        .position(|s| s.satellite.prn() == 11)
        .unwrap();
    // G11 twice side by side: both are skipped, as if G11 were not there
    let mut twice = epoch.clone();
    twice
        .satellites
        .insert(index, epoch.satellites[index].clone());
    assert_eq!(
        solve_first(&twice, &nav),
        solve_first(&without(epoch, &[11]), &nav)
    );
    // G11 twice, not side by side: both are used
    let mut apart = epoch.clone();
    apart.satellites.push(epoch.satellites[index].clone());
    let used_twice = solve_first(&apart, &nav).expect("solution");
    assert_ne!(
        Ok(used_twice.clone()),
        solve_first(epoch, &nav),
        "the second record must change the solution"
    );
    assert_eq!(used_twice.satellites, 8);
}

/// Bad input must not panic: a pseudorange of NaN or infinity gives an error (no
/// solution), also with the same epoch time twice.
#[test]
fn not_finite_pseudorange_gives_an_error() {
    let epochs = stored_epochs();
    let nav = stored_nav();
    let epoch = &epochs[0];
    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        for prn in [3, 11] {
            let mut changed = epoch.clone();
            for obs in changed
                .satellites
                .iter_mut()
                .filter(|s| s.satellite.prn() == prn)
            {
                obs.signals = vec![signal(Some(bad))];
            }
            assert!(solve_first(&changed, &nav).is_err(), "{bad} on G{prn:02}");
        }
        let mut all = epoch.clone();
        for obs in all.satellites.iter_mut() {
            obs.signals = vec![signal(Some(bad))];
        }
        assert!(solve_first(&all, &nav).is_err());
    }
    // the same epoch twice in a row, with one solver
    let mut spp = Spp::new(SppOptions::default());
    let first = spp.solve(epoch, &nav);
    let second = spp.solve(epoch, &nav);
    assert!(first.is_ok() && second.is_ok());
}

/// C `estpos` starts at `sol->rr`, the position of the last converged epoch
/// (`src/pntpos.c:413`), and sets it before `valsol` (`:450`). An epoch with a bad
/// geometry (the last epoch, GDOP 47.5) moves the start of the next solution: the
/// solution of the first epoch after it is not bit for bit the one of a new solver, but
/// stays within the position bound of it.
#[test]
fn the_position_of_a_bad_geometry_epoch_is_the_next_start() {
    let epochs = stored_epochs();
    let nav = stored_nav();
    let bad = &epochs[EPOCHS - 1];
    let mut carried = Spp::new(SppOptions::default());
    assert!(matches!(
        carried.solve(bad, &nav),
        Err(Error::BadGeometry { .. })
    ));
    let after = carried.solve(&epochs[0], &nav).expect("first epoch");
    let fresh = solve_first(&epochs[0], &nav).expect("first epoch");
    assert_ne!(after, fresh, "the start position must differ");
    assert!(distance(&after, &fresh) < POSITION_BOUND);
    // an epoch that fails before convergence does not move it: no ephemeris data
    // (it fails at iteration 0)
    let mut spp = Spp::new(SppOptions::default());
    let empty = Navigation::new(Vec::new(), None);
    assert!(spp.solve(&epochs[0], &empty).is_err());
    assert_eq!(spp.solve(&epochs[0], &nav), Ok(fresh.clone()));
    // An epoch that fails at a later iteration does not move it either. Fact about this
    // input (found with a print of the row count): the satellites G08, G11, G19 and G03
    // give 4 rows at iteration 0 (every elevation is PI/2 at the start) and 1 row at
    // iteration 1, so `solve` gives `TooFewSatellites` after one update (the count of
    // the error comes from the engine; the test asserts only `used < 4`).
    let mut spp = Spp::new(SppOptions::default());
    let late = only(&epochs[0], &[8, 11, 19, MASKED_PRN]);
    assert!(matches!(
        spp.solve(&late, &nav),
        Err(Error::TooFewSatellites { used }) if used < 4
    ));
    assert_eq!(spp.solve(&epochs[0], &nav), Ok(fresh));
}

/// Elevation of each satellite of the first epoch, from the `rs` values of the stored C
/// trace and the position of line 1 of the stored `.pos` file (both from the C run).
/// G03 is below the 15 degree mask, the others are above it. The azimuth and elevation
/// functions are the ones checked against C in RR-5/RR-6.
#[test]
fn g03_is_below_the_mask_in_the_c_data() {
    let line = &read_pos_lines()[0];
    let rr = geodetic_to_ecef(&[
        line.latitude.to_radians(),
        line.longitude.to_radians(),
        line.height,
    ]);
    let pos = ecef_to_geodetic(&rr);
    let trace = read_trace_extract();
    let mask = SppOptions::default().elevation_mask;
    let mut below = Vec::new();
    for sat in &trace.epochs[0].satellites {
        let (_, e) = geometric_distance(&sat.rs, &rr).expect("a satellite position");
        let (_, el) = azimuth_elevation(&pos, &e);
        println!("G{:02} elevation {:.1} deg", sat.sat, el.to_degrees());
        if el < mask {
            below.push(sat.sat);
        }
    }
    assert_eq!(below, vec![MASKED_PRN]);
}
