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

use crate::common::{RTK_RUNS, conf_entries, conf_value, read_rtk_run_file, testdata};
use rtklib2_core::ephemeris::Navigation;
use rtklib2_core::obs::ObsEpoch;
use rtklib2_core::sat::System;
use rtklib2_core::time::Time;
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
