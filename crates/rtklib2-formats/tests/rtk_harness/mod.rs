//! The one reader of a stored RTK run (slice S4 of milestone 1, task RR-74).
//!
//! A run is one of the 20 names of `RTK_RUNS` (`testdata/reference/commands.txt`, section
//! 14). [`read_rtk_run`] reads its option file, its three input files, the base position
//! and the base epoch that C gives to `rtkpos` with each rover epoch ([`pair_base_epochs`]).
//! The tests that compare the RTK engine with the stored C output use this module and
//! extend it: RR-68 (the engine), RR-75 (views and rule tests), RR-69 to RR-71 (the other
//! runs). A test file uses it as `mod common; mod rtk_harness;` and reaches the shared
//! helpers as `crate::common`.

// Each test crate uses a part of this module.
#![allow(dead_code)]

use std::collections::BTreeMap;

use crate::common::{
    NANO, PointErrorMessage, PosLine, RTK_RUNS, RtkMessage, RtkTraceEpoch, RtkTraceLine,
    STAT_ACCELERATION_BOUND, STAT_ANGLE_BOUND, STAT_ATMOSPHERE_BOUND, STAT_BIAS_BOUND,
    STAT_CLOCK_BOUND, STAT_POSITION_BOUND, STAT_RESIDUAL_BOUND, STAT_VARIANCE_BOUND,
    STAT_VELOCITY_BOUND, StatEpoch, TRACE_RESIDUAL_BOUND, TRACE_STATE_BOUND, TRACE_VARIANCE_BOUND,
    conf_entries, conf_value, read_rtk_run_file, satellite_of_c_number, testdata,
};
use rtklib2_core::Error;
use rtklib2_core::coord::{covariance_to_ecef, ecef_to_enu, ecef_to_geodetic, geodetic_to_ecef};
use rtklib2_core::ephemeris::Navigation;
use rtklib2_core::obs::ObsEpoch;
use rtklib2_core::rtk::{
    DoubleDifference, DoubleDifferencePass, ResidualKind, Rtk, RtkEvent, RtkIonosphere, RtkMode,
    RtkTroposphere,
};
use rtklib2_core::sat::{Satellite, System};
use rtklib2_core::spp::{Solution, SolutionStatus};
use rtklib2_core::time::Time;
use rtklib2_formats::pos::{PosHeader, PosWriter};
use rtklib2_formats::rinex::{read_nav_file, read_obs_file};

/// Tolerance of a time difference (s). C: `DTTOL`, `src/rtklib.h:260` (0.005 only with
/// `OBS_100HZ`, `src/rtklib.h:257-258`; the stored runs do not use it). The same value as
/// `DTTOL` in `rtk/slip.rs`, which is crate-private.
const DTTOL: f64 = 0.025;

/// The system bits of `pos1-navsys`, in the order of the bits. C: `SYS_GPS` to `SYS_IRN`,
/// `src/rtklib.h:130-136`. C also has `SYS_LEO` (0x80, line 137): no stored run uses it and
/// `System` has no such system, so the bit is ignored.
const NAVSYS_BITS: [(u32, System); 7] = [
    (0x01, System::Gps),     // SYS_GPS, `src/rtklib.h:130`
    (0x02, System::Sbas),    // SYS_SBS, 131
    (0x04, System::Glonass), // SYS_GLO, 132
    (0x08, System::Galileo), // SYS_GAL, 133
    (0x10, System::Qzss),    // SYS_QZS, 134
    (0x20, System::BeiDou),  // SYS_CMP, 135
    (0x40, System::Navic),   // SYS_IRN, 136
];

/// The three input files of a run, as paths below `testdata/` (the argument of
/// `common::testdata`), in the order rover, base, navigation. Source: `commands.txt`,
/// section 14.
///
/// Panics when `run` is not a name of `RTK_RUNS`.
pub fn rtk_run_inputs(run: &str) -> [&'static str; 3] {
    assert!(RTK_RUNS.contains(&run), "not a run of RTK_RUNS: {run:?}");
    if run == "gps_intp" {
        [
            "rinex/07590920.05o",
            "rinex/30400920_60s.05o",
            "rinex/07590920.05n",
        ]
    } else if run.starts_with("gps_") {
        [
            "rinex/07590920.05o",
            "rinex/30400920.05o",
            "rinex/07590920.05n",
        ]
    } else {
        [
            "rinex/STR100AUS_R_20263000000_01H_30S_MO.rnx",
            "rinex/STR200AUS_R_20263000000_01H_30S_MO.rnx",
            "rinex/STR100AUS_R_20263000000_01D_MN.rnx",
        ]
    }
}

/// The systems of the bit mask `pos1-navsys`, in the order of the bits (see `NAVSYS_BITS`).
pub fn navsys_systems(mask: u32) -> Vec<System> {
    NAVSYS_BITS
        .iter()
        .filter(|(bit, _)| mask & bit != 0)
        .map(|&(_, system)| system)
        .collect()
}

/// The index of the base epoch that C gives to each rover epoch, for a forward run: one
/// entry per rover epoch, `None` when C has no base record for it. C: `inputobs`,
/// `src/postpos.c:255-316`, forward branch 270-301; the base epochs are the groups of
/// `nextobsf` (194-205).
///
/// * Without `interpolate` (C `popt->intpref` 0, lines 284-296): C keeps the base index of
///   the last epoch and moves it forward while the next base epoch is not farther from the
///   rover time (`if (dt_next>dt) break;`, 290), so a tie moves forward. The index never
///   moves back. The search starts at the first base epoch. With a base list that is not
///   empty every entry is `Some`.
/// * With `interpolate` (C `misc-timeinterp` on, lines 276-283): C takes the first base
///   epoch whose time is later than the rover time minus `DTTOL`
///   (`timediff(base,rover)>-DTTOL`, 280); the index never moves back. When no base epoch is
///   left, the entry is `None` (C adds no base record, 298-299), also for every later epoch.
///
/// Known limit (without `interpolate`, first rover epoch only): in C the base index `iobsr`
/// starts at 0 (`src/postpos.c:67`, `1155`) and the first `dt` is taken from
/// `obss.data[iobsr]` (286), the first record of the sorted observation list. `cmpobs`
/// (`src/rtkcmn.c:3097-3104`) sorts by time only when the times differ by more than `DTTOL`
/// (3101), then by receiver (3102). So that first record is a rover record exactly when the
/// first rover epoch is not more than `DTTOL` after the first base epoch. Then `dt` is 0 (286),
/// the search stops at 290, and 298 takes the first base epoch. The second base epoch could be
/// closer only when it is less than `2 * DTTOL` after the first. The harness always starts
/// with a normal closest search. In the 20 stored runs rover and base start at the same time,
/// and every step between base epochs is within 1 ms of 30 s or of 60 s (counted over the
/// whole stored files, 2026-12-06), so the harness gives the base epoch of C. Rule 3 of
/// `rtk_reference.rs` checks the epoch for `gps_kin` (a wrong epoch would give an age of
/// about 30 s).
///
/// Each list is sorted by time. The command line tool of S6 moves this rule into the
/// library; the harness then calls it.
pub fn pair_base_epochs(rover: &[Time], base: &[Time], interpolate: bool) -> Vec<Option<usize>> {
    let mut index = 0;
    rover
        .iter()
        .map(|&time| {
            if interpolate {
                while index < base.len() && base[index] - time <= -DTTOL {
                    index += 1;
                }
            } else if let Some(&first) = base.get(index) {
                let mut best = (first - time).abs();
                for (next, &candidate) in base.iter().enumerate().skip(index) {
                    let distance = (candidate - time).abs();
                    if distance > best {
                        break;
                    }
                    best = distance;
                    index = next;
                }
            }
            (index < base.len()).then_some(index)
        })
        .collect()
}

/// A stored RTK run, read from its option file and its input files.
pub struct RtkRun {
    /// The option file as `(key, value)` pairs, in the order of the file.
    pub conf: Vec<(String, String)>,
    /// The systems of `pos1-navsys`.
    pub systems: Vec<System>,
    /// The rover epochs.
    pub rover: Vec<ObsEpoch>,
    /// The base epochs.
    pub base: Vec<ObsEpoch>,
    /// The navigation data.
    pub nav: Navigation,
    /// The base position (ECEF, m): `ant2-pos1` to `ant2-pos3`.
    pub base_position: [f64; 3],
    /// The index in `base` of the base epoch of each rover epoch (see [`pair_base_epochs`]).
    pub pairs: Vec<Option<usize>>,
}

impl RtkRun {
    /// The base epoch of the rover epoch `index`, `None` when C has no base record for it.
    pub fn base_epoch(&self, index: usize) -> Option<&ObsEpoch> {
        self.pairs[index].map(|base| &self.base[base])
    }
}

/// Reads a run of `RTK_RUNS`: the option file, the files of [`rtk_run_inputs`], the base
/// position, the systems and the pairs. It asserts `ant2-postype=xyz`. It asserts that
/// `pos1-exclsats` is empty: C drops excluded satellites together with the system filter
/// (`src/postpos.c:458-459`), and the harness does not. The pairs use the time interpolation
/// rule when `misc-timeinterp` is `on`.
pub fn read_rtk_run(run: &str) -> RtkRun {
    let conf = conf_entries(&read_rtk_run_file(run, ".conf"));
    assert_eq!(
        conf_value(&conf, "ant2-postype"),
        "xyz",
        "base position of {run}"
    );
    assert_eq!(
        conf_value(&conf, "pos1-exclsats"),
        "",
        "the harness ignores excluded satellites of {run}"
    );
    let coordinate = |key: &str| -> f64 {
        conf_value(&conf, key)
            .trim()
            .parse()
            .unwrap_or_else(|_| panic!("{key} of {run} is not a number"))
    };
    let base_position = [
        coordinate("ant2-pos1"),
        coordinate("ant2-pos2"),
        coordinate("ant2-pos3"),
    ];
    let mask: u32 = conf_value(&conf, "pos1-navsys")
        .trim()
        .parse()
        .unwrap_or_else(|_| panic!("pos1-navsys of {run} is not a number"));
    let [rover_path, base_path, nav_path] = rtk_run_inputs(run);
    let rover = read_obs_file(testdata(rover_path))
        .unwrap_or_else(|error| panic!("rover file of {run}: {error}"))
        .epochs;
    let base = read_obs_file(testdata(base_path))
        .unwrap_or_else(|error| panic!("base file of {run}: {error}"))
        .epochs;
    let nav = read_nav_file(testdata(nav_path))
        .unwrap_or_else(|error| panic!("navigation file of {run}: {error}"));
    let interpolate = conf_value(&conf, "misc-timeinterp").trim() == "on";
    let rover_times: Vec<Time> = rover.iter().map(|epoch| epoch.time).collect();
    let base_times: Vec<Time> = base.iter().map(|epoch| epoch.time).collect();
    let pairs = pair_base_epochs(&rover_times, &base_times, interpolate);
    RtkRun {
        conf,
        systems: navsys_systems(mask),
        rover,
        base,
        nav,
        base_position,
        pairs,
    }
}

/// The largest absolute difference of each named field with its epoch (RR-75), for the print
/// of the information of a comparison.
#[derive(Default)]
pub struct FieldLargest {
    fields: BTreeMap<&'static str, (f64, usize)>,
}

impl FieldLargest {
    /// Adds one difference of `field` at the epoch `index`.
    pub fn add(&mut self, field: &'static str, index: usize, difference: f64) {
        let entry = self.fields.entry(field).or_insert((0.0, index));
        if difference > entry.0 {
            *entry = (difference, index);
        }
    }

    /// Prints the largest difference of every field, with its epoch, after the run name.
    pub fn print(&self, run: &str) {
        for (field, (value, index)) in &self.fields {
            println!("{run}: largest difference of {field}: {value:.3e} at epoch {index}");
        }
    }
}

/// Adds `difference` of `field` to `largest` and asserts that it is within `bound`.
fn assert_within(
    (context, index): (&str, usize),
    field: &'static str,
    difference: f64,
    bound: f64,
    largest: &mut FieldLargest,
) {
    largest.add(field, index, difference);
    assert!(
        difference <= bound,
        "{context}epoch {index}: {field} differs by {difference} (bound {bound})"
    );
}

/// Compares a view value with a C value, `None` read as 0.0. A `None` pairs with the C value
/// 0.0 exactly.
fn assert_optional(
    place: (&str, usize),
    field: &'static str,
    port: Option<f64>,
    c: f64,
    bound: f64,
    largest: &mut FieldLargest,
) {
    if port.is_none() {
        assert_eq!(
            c, 0.0,
            "{}epoch {}: {field} is None, C has {c}",
            place.0, place.1
        );
    }
    assert_within(
        place,
        field,
        (port.unwrap_or(0.0) - c).abs(),
        bound,
        largest,
    );
}

/// The systems of the clock values `dtr[1]` to `dtr[5]` that `$CLK` prints, in this order: the
/// time offsets GLONASS, Galileo, BeiDou, NavIC and QZSS from GPS (C `src/pntpos.c:443-448`;
/// the QZSS value exists only with the C flag `QZSDT`, 447-449; `QZSDT` is defined at line 34).
const CLOCK_OFFSET_SYSTEMS: [System; 5] = [
    System::Glonass,
    System::Galileo,
    System::BeiDou,
    System::Navic,
    System::Qzss,
];

/// The status views of `rtk` after a call that gave `solution`, against the status epoch `c`
/// (rule R1 a to f of RR-75, with the changes a to d of rule R3 of RR-69, and bullet g of rule
/// R7 of RR-70 and bullet h of rule R7 of RR-80). The asserts are exact (`==`) for the identities
/// of the float solution (C 2194, 2203, 501) and for the values that C prints as the constant
/// 0.0 (bullets c, g and h), and within
/// the `STAT_*` bounds for the other printed numbers. Panics on a difference; `largest` gets
/// every difference.
///
/// Limit: with dynamics on, the velocity identity (`states.velocity` is the velocity of the
/// solution) holds only for a solution that passed C line 2203; the `Single` solution after the age
/// error returns at line 2034, before it, so the identity would not hold for it. No run of rule R3
/// has dynamics on with a `Single` solution.
///
/// * a. Every view has `options.frequencies` entries (C 228-229 and 310). With the
///   ionosphere-free combination C counts 1 frequency (`NF`, `src/rtkpos.c:79`); no run of
///   this task uses it.
/// * b. `states.position` equals `solution.position` for every solution except
///   `SolutionStatus::Single`: C 2030-2034 returns before the state update, and 2402-2404
///   keeps the single point solution. `$POS` is compared with `states.position` in every case
///   (C 239-240 prints the state).
/// * c. `$VELACC` without dynamics (C 259-264): the velocity of the solution in east, north
///   and up, at the position of the solution, against the C velocity (`None` pairs with 0.0
///   exactly); the three C accelerations are 0.0 exactly (C 264).
/// * d. `$CLK` (C 267-270, `src/pntpos.c:442-448`): the clock bias of the solution in ns
///   against `dtr[0]`, and the offsets of the systems of [`CLOCK_OFFSET_SYSTEMS`] in ns
///   against `dtr[1]` to `dtr[5]` (0.0 for a system that the solution does not list).
/// * g. `$TROP` (C 286-293, printed only with `tropopt>=TROPOPT_EST`). With
///   `options.troposphere == Model` the status epoch has no `$TROP` line and
///   `states.troposphere` is `[None, None]`. Otherwise the receivers of the `$TROP` lines are 1
///   and 2 in this order (`i+1`, 290-291), the zenith delay of each is compared with
///   `states.troposphere[r][0]` within `STAT_ATMOSPHERE_BOUND` (`%.4f` of `x[IT(i)]`, 291), and
///   the fixed column is exactly 0.0 (`xa[0]=j<rtk->na?rtk->xa[j]:0.0`, 289; `rtk->na=NR(opt)`
///   2253 and `xa=zeros(na,1)` 2258: the ambiguity resolution is not ported).
/// * h. `$ION` (C 273-284, printed only with `ionoopt==IONOOPT_EST`, before `$TROP`). Without
///   `options.ionosphere == Estimate` the status epoch has no `$ION` line and every view has
///   `ionosphere` `None`. Otherwise the satellites of the `$ION` lines are those of the views
///   with `spp_valid`, in order (276); the azimuth and the elevation (deg) are compared within
///   `STAT_ANGLE_BOUND` as for `$SAT`, the delay with `view.ionosphere` within
///   `STAT_ATMOSPHERE_BOUND` (`%.4f` of `x[II]`, 282), and the fixed column is exactly 0.0
///   (279, 2253 and 2258 as for bullet g).
pub fn assert_status_views(
    context: &str,
    index: usize,
    rtk: &Rtk,
    solution: &Solution,
    c: &StatEpoch,
    largest: &mut FieldLargest,
) {
    let place = (context, index);
    let options = rtk.options();
    let states = rtk.states();
    // a: the identities of the float solution
    if solution.status != SolutionStatus::Single {
        assert_eq!(
            states.position,
            Some(solution.position),
            "{context}epoch {index}"
        );
    }
    if options.dynamics {
        let velocity = solution.velocity.map(|v| v.ecef);
        assert_eq!(
            states.velocity, velocity,
            "{context}epoch {index}: velocity"
        );
        if options.mode == RtkMode::Static {
            let acceleration = Some([1e-6; 3]); // C `initx(1E-6)`, `src/rtkpos.c:501`
            assert_eq!(states.acceleration, acceleration, "{context}epoch {index}");
        }
    } else {
        assert_eq!(states.velocity, None, "{context}epoch {index}: velocity");
        assert_eq!(
            states.acceleration, None,
            "{context}epoch {index}: acceleration"
        );
    }
    // b: `$POS`
    let position = states.position.expect("a position");
    for (value, wanted) in position.iter().zip(&c.position) {
        let difference = (value - wanted).abs();
        assert_within(place, "$POS", difference, STAT_POSITION_BOUND, largest);
    }
    // c: `$VELACC` (C 250-252)
    if options.dynamics {
        let geodetic = ecef_to_geodetic(&solution.position);
        let blocks = [
            (
                "$VELACC velocity",
                states.velocity,
                c.velocity,
                STAT_VELOCITY_BOUND,
            ),
            (
                "$VELACC acceleration",
                states.acceleration,
                c.acceleration,
                STAT_ACCELERATION_BOUND,
            ),
        ];
        for (field, ecef, wanted, bound) in blocks {
            let enu = ecef_to_enu(&geodetic, &ecef.expect("a block"));
            for (value, wanted) in enu.iter().zip(&wanted) {
                assert_within(place, field, (value - wanted).abs(), bound, largest);
            }
        }
    } else {
        // `$VELACC` without dynamics (C 259-264)
        let geodetic = ecef_to_geodetic(&solution.position);
        match solution.velocity {
            Some(velocity) => {
                let enu = ecef_to_enu(&geodetic, &velocity.ecef);
                for (value, wanted) in enu.iter().zip(&c.velocity) {
                    let difference = (value - wanted).abs();
                    assert_within(
                        place,
                        "$VELACC velocity",
                        difference,
                        STAT_VELOCITY_BOUND,
                        largest,
                    );
                }
            }
            None => assert_eq!(c.velocity, [0.0; 3], "{context}epoch {index}: velocity"),
        }
        assert_eq!(
            c.acceleration, [0.0; 3],
            "{context}epoch {index}: acceleration"
        ); // C 264 prints the constant 0.0
    }
    // `$CLK` (C 267-270)
    let [clock, offsets @ ..] = &c.clock;
    let bias = (solution.clock_bias * NANO - clock).abs();
    assert_within(place, "$CLK clock", bias, STAT_CLOCK_BOUND, largest);
    for (system, wanted) in CLOCK_OFFSET_SYSTEMS.iter().zip(offsets) {
        let offset = solution
            .time_offsets
            .iter()
            .find(|entry| entry.system == *system)
            .map_or(0.0, |entry| entry.offset);
        let difference = (offset * NANO - wanted).abs();
        assert_within(place, "$CLK offset", difference, STAT_CLOCK_BOUND, largest);
    }
    let views = rtk.satellites();
    // h: `$ION` (C 273-284)
    if options.ionosphere != RtkIonosphere::Estimate {
        assert!(
            c.ionosphere.is_empty(),
            "{context}epoch {index}: $ION lines"
        );
        assert!(
            views.iter().all(|view| view.ionosphere.is_none()),
            "{context}epoch {index}: ionosphere"
        );
    } else {
        let listed: Vec<_> = views.iter().filter(|view| view.spp_valid).collect();
        let satellites: Vec<_> = listed.iter().map(|view| view.satellite).collect();
        let wanted: Vec<_> = c.ionosphere.iter().map(|i| i.satellite).collect();
        assert_eq!(satellites, wanted, "{context}epoch {index}: the $ION list");
        for (view, i) in listed.into_iter().zip(&c.ionosphere) {
            let angle = |value: Option<f64>| value.expect("an angle").to_degrees();
            assert_within(
                place,
                "$ION azimuth",
                (angle(view.azimuth) - i.azimuth).abs(),
                STAT_ANGLE_BOUND,
                largest,
            );
            assert_within(
                place,
                "$ION elevation",
                (angle(view.elevation) - i.elevation).abs(),
                STAT_ANGLE_BOUND,
                largest,
            );
            assert_optional(
                place,
                "$ION delay",
                view.ionosphere,
                i.delay,
                STAT_ATMOSPHERE_BOUND,
                largest,
            );
            assert_eq!(
                i.fixed_delay, 0.0,
                "{context}epoch {index}: $ION fixed delay"
            ); // C 279 with `xa` zeros
        }
    }
    // g: `$TROP` (C 286-293)
    if options.troposphere == RtkTroposphere::Model {
        assert!(
            c.troposphere.is_empty(),
            "{context}epoch {index}: $TROP lines"
        );
        assert_eq!(
            states.troposphere,
            [None, None],
            "{context}epoch {index}: troposphere"
        );
    } else {
        let receivers: Vec<u8> = c.troposphere.iter().map(|t| t.receiver).collect();
        assert_eq!(receivers, [1, 2], "{context}epoch {index}: $TROP receivers");
        for (view, t) in states.troposphere.iter().zip(&c.troposphere) {
            assert_optional(
                place,
                "$TROP delay",
                view.map(|values| values[0]),
                t.delay,
                STAT_ATMOSPHERE_BOUND,
                largest,
            );
            assert_eq!(
                t.fixed_delay, 0.0,
                "{context}epoch {index}: $TROP fixed delay"
            ); // C 289 with `xa` zeros
        }
    }
    // d: the list of `$SAT` (C 306-310)
    assert!(
        views
            .iter()
            .all(|view| view.frequencies.len() == options.frequencies),
        "{context}epoch {index}"
    );
    let listed: Vec<_> = views
        .iter()
        .filter(|view| view.spp_valid)
        .flat_map(|view| {
            view.frequencies
                .iter()
                .enumerate()
                .map(move |(f, status)| (view, f, status))
        })
        .collect();
    let keys: Vec<_> = listed
        .iter()
        .map(|(view, f, _)| (view.satellite, f + 1))
        .collect();
    let wanted: Vec<_> = c
        .satellites
        .iter()
        .map(|s| (s.satellite, usize::from(s.frequency)))
        .collect();
    assert_eq!(keys, wanted, "{context}epoch {index}: the $SAT list");
    for ((view, _, status), c) in listed.into_iter().zip(&c.satellites) {
        let what = |name: &str| {
            format!(
                "{context}epoch {index}: {} L{} {name}",
                c.satellite, c.frequency
            )
        };
        // e: the integer fields
        assert_eq!(status.valid, c.valid, "{}", what("valid"));
        assert_eq!(status.slip, c.slip, "{}", what("slip"));
        assert_eq!(status.lock, c.lock, "{}", what("lock"));
        assert_eq!(status.outage, c.outage, "{}", what("outage"));
        assert_eq!(status.slip_count, c.slip_count, "{}", what("slip count"));
        assert_eq!(
            status.reject_count,
            c.reject_count,
            "{}",
            what("reject count")
        );
        assert_eq!(
            format!("{:.0}", status.snr_rover.unwrap_or(0.0)),
            format!("{:.0}", c.snr),
            "{}",
            what("snr")
        );
        assert_eq!((c.fix, c.icbias), (0, 0.0), "{}", what("fix and icbias"));
        // f: the numbers
        let angle = |value: Option<f64>| value.expect("an angle").to_degrees();
        assert_within(
            place,
            "$SAT azimuth",
            (angle(view.azimuth) - c.azimuth).abs(),
            STAT_ANGLE_BOUND,
            largest,
        );
        assert_within(
            place,
            "$SAT elevation",
            (angle(view.elevation) - c.elevation).abs(),
            STAT_ANGLE_BOUND,
            largest,
        );
        let numbers = [
            (
                "$SAT resp",
                status.code_residual,
                c.code_residual,
                STAT_RESIDUAL_BOUND,
            ),
            (
                "$SAT resc",
                status.phase_residual,
                c.phase_residual,
                STAT_RESIDUAL_BOUND,
            ),
            ("$SAT bias", status.bias, c.bias, STAT_BIAS_BOUND),
            (
                "$SAT variance",
                status.bias_variance,
                c.bias_variance,
                STAT_VARIANCE_BOUND,
            ),
        ];
        for (field, port, wanted, bound) in numbers {
            assert_optional(place, field, port, wanted, bound, largest);
        }
    }
}

/// The rows of `rows` against the `3 sat=` lines of the trace epoch `c` (rule R2 a, b and d
/// of RR-75). `iterations` is the count of iteration passes of the run (`pos2-niter`). C has
/// no pass marker, and the helper takes the rows as `iterations` parts of `Iteration(k)`, k
/// from 0, then one `PostFit` part, all of equal length. That is the C order only for an
/// epoch where every pass ran (C 2065-2113 and 2118) and kept the same double differences:
/// true in every epoch of `gps_nodyn` (rule R2 c). It is not true when the outlier test (C
/// 1375) rejects other double differences in another pass (`gps_kin`, epoch 00:03:30: 4
/// lines, then 8), or when the epoch ends inside the iteration loop or at C 2115 after a
/// pass with rows; the helper panics on such an epoch. An epoch without rows passes when C
/// has no line. Panics on a difference; `largest` gets every difference.
pub fn assert_double_differences(
    context: &str,
    index: usize,
    rows: &[DoubleDifference],
    iterations: u32,
    c: &RtkTraceEpoch,
    largest: &mut FieldLargest,
) {
    let place = (context, index);
    let lines: Vec<_> = c
        .lines
        .iter()
        .filter_map(|line| match line {
            RtkTraceLine::DoubleDifference(line) => Some(line),
            _ => None,
        })
        .collect();
    assert_eq!(
        rows.len(),
        lines.len(),
        "{context}epoch {index}: the number of rows"
    );
    let parts = iterations as usize + 1;
    let size = rows.len() / parts;
    assert_eq!(
        size * parts,
        rows.len(),
        "{context}epoch {index}: the rows do not split into {parts} equal passes"
    );
    for (k, part) in rows.chunks(size.max(1)).enumerate() {
        let pass = match u32::try_from(k) {
            Ok(k) if k < iterations => DoubleDifferencePass::Iteration(k),
            _ => DoubleDifferencePass::PostFit,
        };
        assert!(
            part.iter().all(|row| row.pass == pass),
            "{context}epoch {index}: pass {k} is not {pass:?}"
        );
    }
    for (row, line) in rows.iter().zip(lines) {
        let what = |name: &str| {
            format!(
                "{context}epoch {index}: {}-{} {name}",
                line.reference, line.satellite
            )
        };
        assert_eq!(
            Some(row.reference),
            satellite_of_c_number(line.reference),
            "{}",
            what("reference")
        );
        assert_eq!(
            Some(row.satellite),
            satellite_of_c_number(line.satellite),
            "{}",
            what("satellite")
        );
        let kind = if line.code {
            ResidualKind::Code
        } else {
            ResidualKind::Phase
        };
        assert_eq!(row.kind, kind, "{}", what("kind"));
        assert_eq!(
            row.frequency + 1,
            usize::from(line.frequency),
            "{}",
            what("frequency")
        );
        assert_eq!(row.lock, line.lock, "{}", what("lock"));
        assert_eq!(line.icbias, 0.0, "{}", what("icb"));
        let residual = (row.residual - line.residual).abs();
        assert_within(place, "v", residual, TRACE_RESIDUAL_BOUND, largest);
        let reference = (row.reference_variance - line.reference_variance).abs();
        assert_within(
            place,
            "R reference",
            reference,
            TRACE_VARIANCE_BOUND,
            largest,
        );
        let other = (row.satellite_variance - line.satellite_variance).abs();
        assert_within(place, "R satellite", other, TRACE_VARIANCE_BOUND, largest);
        assert_optional(place, "x", row.bias, line.bias, TRACE_STATE_BOUND, largest);
        assert_optional(
            place,
            "P",
            row.bias_variance,
            line.bias_variance,
            TRACE_STATE_BOUND,
            largest,
        );
    }
}

/// The events of one call against the message, reset and outage lines of the trace epoch `c`
/// (rule R5 of RR-69). C side: the lines of `c.lines` that are `Message`, `PositionReset` or
/// `OutageReset`, in file order. Port side: all `events`, in order. The counts are equal and
/// the pairs have the same kind. The kinds with a field rule (the six that the stored runs
/// of RR-69 have), the printed frequency being the port frequency plus 1 in each:
///
/// * `PointPositionFailed` with `GdopError`: the gdop with one decimal is the same text
///   (C `src/pntpos.c:395`, `src/rtkpos.c:2375`).
/// * `AgeOfDifferential`: the age with one decimal is the same text (C 2032).
/// * `SlipGeometryFree`: satellite, frequency, and the jump within `TRACE_RESIDUAL_BOUND`
///   (C 747-748).
/// * `OutlierRejected`: both satellites, the kind (`P` is `Code`), frequency, and the
///   residual within `TRACE_RESIDUAL_BOUND` (C 1378-1379).
/// * `LargeResidual`: both satellites (`None` pairs with 0), the kind (`L` is `Phase`, `P`
///   is `Code`, `C` is `BaselineLength`), frequency, the residual and sigma within
///   `TRACE_RESIDUAL_BOUND` (C 1964-1966).
/// * `OutageReset`: satellite, frequency and count (C 851-852).
///
/// Any other kind on either side panics with both items and the text "no field rule in
/// RR-69". `largest` gets each number difference, and the absolute differences of gdop and
/// age as information. Panics on a difference.
pub fn assert_events(
    context: &str,
    index: usize,
    events: &[RtkEvent],
    c: &RtkTraceEpoch,
    largest: &mut FieldLargest,
) {
    let lines: Vec<&RtkTraceLine> = c
        .lines
        .iter()
        .filter(|line| {
            matches!(
                line,
                RtkTraceLine::Message { .. }
                    | RtkTraceLine::PositionReset { .. }
                    | RtkTraceLine::OutageReset { .. }
            )
        })
        .collect();
    assert_eq!(
        events.len(),
        lines.len(),
        "{context}epoch {index}: the number of events {events:?} against {lines:?}"
    );
    let place = (context, index);
    for (event, line) in events.iter().zip(lines) {
        let what =
            |name: &str| format!("{context}epoch {index}: {event:?} against {line:?}: {name}");
        // a port satellite equals the satellite of a C number
        let same_satellite = |port: &Satellite, number: u8, name: &str| {
            assert_eq!(Some(*port), satellite_of_c_number(number), "{}", what(name));
        };
        // the port frequency (from 0) plus 1 is the printed frequency
        let same_frequency = |frequency: usize, printed: u8| {
            assert_eq!(frequency + 1, usize::from(printed), "{}", what("frequency"));
        };
        let message = match line {
            RtkTraceLine::Message { message, .. } => Some(message),
            _ => None,
        };
        match (event, message, line) {
            (
                RtkEvent::PointPositionFailed {
                    error: Error::BadGeometry { gdop: Some(got) },
                },
                Some(RtkMessage::PointPositionError(PointErrorMessage::GdopError { gdop, .. })),
                _,
            ) => {
                assert_eq!(
                    format!("{got:.1}"),
                    format!("{gdop:.1}"),
                    "{}",
                    what("gdop")
                );
                largest.add("event gdop", index, (got - gdop).abs());
            }
            (
                RtkEvent::AgeOfDifferential { age },
                Some(RtkMessage::AgeOfDifferentialError { age: wanted }),
                _,
            ) => {
                assert_eq!(
                    format!("{age:.1}"),
                    format!("{wanted:.1}"),
                    "{}",
                    what("age")
                );
                largest.add("event age", index, (age - wanted).abs());
            }
            (
                RtkEvent::SlipGeometryFree {
                    satellite: port_satellite,
                    frequency,
                    jump,
                },
                Some(RtkMessage::SlipGeometryFree {
                    satellite: number,
                    frequency: printed,
                    jump: wanted,
                }),
                _,
            ) => {
                same_satellite(port_satellite, *number, "satellite");
                same_frequency(*frequency, *printed);
                let difference = (jump - wanted).abs();
                assert_within(
                    place,
                    "event jump",
                    difference,
                    TRACE_RESIDUAL_BOUND,
                    largest,
                );
            }
            (
                RtkEvent::OutlierRejected {
                    reference,
                    satellite: port_satellite,
                    kind,
                    frequency,
                    residual,
                },
                Some(RtkMessage::OutlierRejected {
                    reference: c_reference,
                    satellite: number,
                    code,
                    frequency: printed,
                    residual: wanted,
                }),
                _,
            ) => {
                same_satellite(reference, *c_reference, "reference");
                same_satellite(port_satellite, *number, "satellite");
                let wanted_kind = if *code {
                    ResidualKind::Code
                } else {
                    ResidualKind::Phase
                };
                assert_eq!(*kind, wanted_kind, "{}", what("kind"));
                same_frequency(*frequency, *printed);
                let difference = (residual - wanted).abs();
                assert_within(
                    place,
                    "event residual",
                    difference,
                    TRACE_RESIDUAL_BOUND,
                    largest,
                );
            }
            (
                RtkEvent::LargeResidual {
                    reference,
                    satellite: port_satellite,
                    kind,
                    frequency,
                    residual,
                    sigma,
                },
                Some(RtkMessage::LargeResidual {
                    reference: c_reference,
                    satellite: number,
                    kind: letter,
                    frequency: printed,
                    residual: wanted,
                    sigma: wanted_sigma,
                }),
                _,
            ) => {
                let pairs = |port: &Option<_>, number: u8| match port {
                    Some(port) => satellite_of_c_number(number) == Some(*port),
                    None => number == 0,
                };
                assert!(pairs(reference, *c_reference), "{}", what("reference"));
                assert!(pairs(port_satellite, *number), "{}", what("satellite"));
                let wanted_kind = match letter {
                    'L' => ResidualKind::Phase,
                    'P' => ResidualKind::Code,
                    'C' => ResidualKind::BaselineLength,
                    other => panic!("{}", what(&format!("kind letter {other:?}"))),
                };
                assert_eq!(*kind, wanted_kind, "{}", what("kind"));
                same_frequency(*frequency, *printed);
                let difference = (residual - wanted).abs();
                assert_within(
                    place,
                    "event residual",
                    difference,
                    TRACE_RESIDUAL_BOUND,
                    largest,
                );
                let difference = (sigma - wanted_sigma).abs();
                assert_within(
                    place,
                    "event sigma",
                    difference,
                    TRACE_RESIDUAL_BOUND,
                    largest,
                );
            }
            (
                RtkEvent::OutageReset {
                    satellite: port_satellite,
                    frequency,
                    count,
                },
                _,
                RtkTraceLine::OutageReset {
                    satellite: number,
                    frequency: printed,
                    count: wanted,
                },
            ) => {
                same_satellite(port_satellite, *number, "satellite");
                same_frequency(*frequency, *printed);
                assert_eq!(count, wanted, "{}", what("count"));
            }
            _ => panic!("{}", what("no field rule in RR-69 (or the kinds differ)")),
        }
    }
}

/// The `Solution` that a line of a `.pos` file stands for (the inverse of the `PosWriter`
/// text, up to rounding; RR-75 rule R9). The position is the geodetic position of the line.
/// The covariance is built from the ENU values: the squares of `sde`, `sdn` and `sdu` on the
/// diagonal, and `s * |s|` of the signed roots of the other three (C `sqvar`,
/// `src/solution.c:132-134`, and `outpos`, `src/solution.c:1259-1263`). `ratio` is `None`;
/// the line must have 0.0. Panics on a Q other than 1, 2, 4 and 5.
pub fn solution_from_pos_line(line: &PosLine) -> Solution {
    let signed_square = |s: f64| s * s.abs();
    let (east, north, up) = (0, 1, 2); // the rows of the ENU matrix
    let mut enu = [[0.0; 3]; 3];
    enu[east][east] = line.sde * line.sde;
    enu[north][north] = line.sdn * line.sdn;
    enu[up][up] = line.sdu * line.sdu;
    enu[north][east] = signed_square(line.sdne);
    enu[east][north] = enu[north][east];
    enu[up][east] = signed_square(line.sdeu);
    enu[east][up] = enu[up][east];
    enu[up][north] = signed_square(line.sdun);
    enu[north][up] = enu[up][north];
    let geodetic = [
        line.latitude.to_radians(),
        line.longitude.to_radians(),
        line.height,
    ];
    let status = match line.q {
        1 => SolutionStatus::Fix,
        2 => SolutionStatus::Float,
        4 => SolutionStatus::Dgps,
        5 => SolutionStatus::Single,
        other => panic!("Q {other} in a stored RTK line"),
    };
    assert_eq!(line.ratio, 0.0, "the ratio of a float line");
    Solution {
        time: Time::from_gps_week(line.week, line.tow).expect("a time"),
        position: geodetic_to_ecef(&geodetic),
        covariance: covariance_to_ecef(&geodetic, &enu),
        clock_bias: 0.0,
        time_offsets: Vec::new(),
        status,
        satellites: line.ns,
        age: Some(line.age),
        ratio: None,
        raim_excluded: None,
        velocity: None,
    }
}

/// The solution lines that one `PosWriter` writes for `solutions` (the lines that do not
/// start with `%`), each with its line end. The header has the program name `rtklib2 test`,
/// no input and the times of the first and the last solution. Panics on an empty list.
pub fn pos_solution_lines(solutions: &[&Solution]) -> Vec<String> {
    let first = solutions.first().expect("a solution").time;
    let last = solutions.last().expect("a solution").time;
    let header = PosHeader {
        program: "rtklib2 test".to_string(),
        inputs: Vec::new(),
        first_epoch: first,
        last_epoch: last,
    };
    let mut writer = PosWriter::new(Vec::new(), &header).expect("header");
    for solution in solutions {
        writer.write(solution).expect("line");
    }
    let text = String::from_utf8(writer.into_inner()).expect("text");
    pos_solution_text_lines(&text)
        .into_iter()
        .map(str::to_string)
        .collect()
}

/// The solution lines of the text of a `.pos` file: the lines that do not start with `%`,
/// each with its line end. The one owner of this rule (RR-75).
pub fn pos_solution_text_lines(text: &str) -> Vec<&str> {
    text.split_inclusive('\n')
        .filter(|line| !line.starts_with('%'))
        .collect()
}
