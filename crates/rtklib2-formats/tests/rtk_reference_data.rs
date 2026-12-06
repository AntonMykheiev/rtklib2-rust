//! Checks of the stored inputs and the stored C output of the RTK float runs (slice S4, task
//! RR-63).
//!
//! Source of every expected number: the C program `rnx2rtkp` built from the reference commit,
//! run as `testdata/reference/commands.txt` says (section 13: inputs, section 14: runs and
//! counts, section 15: line formats). The test reads each stored file with the parsers of
//! `tests/common/mod.rs` and asserts the counts of section 14. It does not run the engine; the
//! tasks that port it compare against these files.

mod common;

use common::{
    RTK_MESSAGE_KINDS, RTK_RUNS, RtkMessage, RtkMessageKind, RtkTraceLine, parse_pos_lines,
    parse_rtk_message, parse_rtk_trace_extract, parse_stat, read_rtk_run_file, testdata,
};
use rtklib2_core::sat::System;
use rtklib2_formats::rinex::read_obs_file;
use std::collections::BTreeSet;

/// The message kinds in the order of the column `messages` of `RUNS`.
const MESSAGE_ORDER: [RtkMessageKind; RTK_MESSAGE_KINDS] = [
    RtkMessageKind::CodeChange,
    RtkMessageKind::SlipForward,
    RtkMessageKind::SlipBackward,
    RtkMessageKind::SlipHalfCycle,
    RtkMessageKind::SlipGeometryFree,
    RtkMessageKind::SlipDoppler,
    RtkMessageKind::OutlierRejected,
    RtkMessageKind::LargeResidual,
    RtkMessageKind::BaseStationPositionError,
    RtkMessageKind::AgeOfDifferentialError,
    RtkMessageKind::NoCommonSatellite,
    RtkMessageKind::RoverPositionError,
    RtkMessageKind::NotEnoughDoubleDifferences,
    RtkMessageKind::FilterError,
    RtkMessageKind::PointPositionError,
    RtkMessageKind::NoBaseObservations,
];

/// Number of keys of an option file (section 13, part (c)).
const CONF_KEYS: usize = 82;

/// Width of the key column of an option file: `"%-18s =%s"` of `saveopts`.
const CONF_KEY_WIDTH: usize = 18;

/// Number of epochs of every observation file of these runs.
const EPOCHS: usize = 120;

/// Number of epochs of the base file of 60 s.
const EPOCHS_60S: usize = 60;

/// The base position of the GPS runs, the header of `30400920.05o` (section 13).
const GPS_BASE_XYZ: [&str; 3] = ["-3978242.4348", "3382841.1715", "3649902.7667"];

/// The base position of the multi runs, the header of the STR2 file (section 13).
const STR2_XYZ: [&str; 3] = ["-4467075.2351", "2683011.8470", "-3667007.0409"];

/// The header position of the rover file `07590920.05o` (section 13).
const GPS_ROVER_XYZ: [f64; 3] = [-3976219.5082, 3382372.5671, 3652512.9849];

/// The satellite records of `30400920.05o` (section 13).
const GPS_BASE_RECORDS: usize = 1039;

/// The satellite records of `30400920_60s.05o` (section 13).
const GPS_BASE_60S_RECORDS: usize = 519;

/// The distance of the header positions of the rover and the base of the GPS pair (m, section
/// 13) as the text of `pos2-baselen` in the run `gps_baselen`.
const GPS_BASELINE: &str = "3335.4252";

/// The records of the STR2 file for each system (section 13): G, R, E, J, C.
const STR2_RECORDS: [(System, usize); 5] = [
    (System::Gps, 1268),
    (System::Glonass, 1098),
    (System::Galileo, 859),
    (System::Qzss, 360),
    (System::BeiDou, 2046),
];

/// GPS satellites that STR1 and STR2 both have at the first epoch (section 13).
const COMMON_GPS_AT_FIRST_EPOCH: usize = 11;

/// What section 14 says of one run.
struct RunFacts {
    name: &'static str,
    /// The changes of the option file against `rtk_gps_kin.conf` (GPS runs) or
    /// `rtk_multi_kin.conf` (multi runs), as `key=value`.
    conf_changes: &'static [&'static str],
    /// The size in bytes of the option file.
    conf_size: usize,
    /// The lines of the `.pos` file without the header.
    pos_lines: usize,
    /// The number of lines for each Q from 1 to 5.
    q: [usize; 5],
    /// The lines of the status file: `$POS`, `$VELACC`, `$CLK`, `$ION`, `$TROP`, `$SAT`.
    stat_lines: [usize; 6],
    /// The `$SAT` lines with a reject count of 2 or more.
    rejected_twice: usize,
    /// The extract: lines `3 rtkpos`, message lines, reset lines, outage lines, phase rows, code
    /// rows, baseline rows.
    extract_lines: [usize; 7],
    /// The messages of the extract in the order of `MESSAGE_ORDER`.
    messages: [usize; RTK_MESSAGE_KINDS],
    /// The sizes in bytes of the `.pos`, the `.pos.stat` and the `_trace.txt` file.
    sizes: [usize; 3],
}

/// The counts of section 14 of `testdata/reference/commands.txt`, one row for each run.
const RUNS: [RunFacts; 20] = [
    RunFacts {
        name: "gps_kin",
        conf_changes: &[],
        conf_size: 1984,
        pos_lines: 120,
        q: [0, 119, 0, 1, 0],
        stat_lines: [120, 120, 120, 0, 0, 1504], // $POS, $VELACC, $CLK, $ION, $TROP, $SAT
        rejected_twice: 8,
        extract_lines: [120, 47, 1, 2, 2500, 2504, 0], // epochs, messages, resets, outages, phase rows, code rows, baseline rows
        messages: [0, 0, 0, 0, 0, 0, 36, 7, 0, 0, 0, 0, 0, 0, 4, 0],
        sizes: [16658, 180714, 528349],
    },
    RunFacts {
        name: "gps_static",
        conf_changes: &["pos1-posmode=static"],
        conf_size: 1981,
        pos_lines: 120,
        q: [0, 120, 0, 0, 0],
        stat_lines: [120, 120, 120, 0, 0, 1500], // $POS, $VELACC, $CLK, $ION, $TROP, $SAT
        rejected_twice: 0,
        extract_lines: [120, 5, 0, 2, 0, 0, 0], // epochs, messages, resets, outages, phase rows, code rows, baseline rows
        messages: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 5, 0],
        sizes: [16656, 181278, 5934],
    },
    RunFacts {
        name: "gps_nodyn",
        conf_changes: &["pos1-dynamics=off"],
        conf_size: 1985,
        pos_lines: 115,
        q: [0, 115, 0, 0, 0],
        stat_lines: [115, 115, 115, 0, 0, 1450], // $POS, $VELACC, $CLK, $ION, $TROP, $SAT
        rejected_twice: 0,
        extract_lines: [120, 5, 0, 2, 0, 0, 0], // epochs, messages, resets, outages, phase rows, code rows, baseline rows
        messages: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 5, 0],
        sizes: [15986, 174929, 5934],
    },
    RunFacts {
        name: "gps_l1",
        conf_changes: &["pos1-frequency=l1"],
        conf_size: 1981,
        pos_lines: 120,
        q: [0, 120, 0, 0, 0],
        stat_lines: [120, 120, 120, 0, 0, 750], // $POS, $VELACC, $CLK, $ION, $TROP, $SAT
        rejected_twice: 0,
        extract_lines: [120, 5, 0, 1, 0, 0, 0], // epochs, messages, resets, outages, phase rows, code rows, baseline rows
        messages: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 5, 0],
        sizes: [16656, 106943, 5877],
    },
    RunFacts {
        name: "gps_age",
        conf_changes: &["pos2-maxage=0.005", "out-outsingle=on"],
        conf_size: 1986,
        pos_lines: 115,
        q: [0, 72, 0, 1, 42],
        stat_lines: [115, 115, 115, 0, 0, 1450], // $POS, $VELACC, $CLK, $ION, $TROP, $SAT
        rejected_twice: 8,
        extract_lines: [120, 95, 1, 2, 0, 0, 0], // epochs, messages, resets, outages, phase rows, code rows, baseline rows
        messages: [0, 0, 0, 0, 0, 0, 36, 7, 0, 47, 0, 0, 0, 0, 5, 0],
        sizes: [15988, 173952, 10968],
    },
    RunFacts {
        name: "gps_outage",
        conf_changes: &["pos2-aroutcnt=2"],
        conf_size: 1983,
        pos_lines: 120,
        q: [0, 119, 0, 1, 0],
        stat_lines: [120, 120, 120, 0, 0, 1504], // $POS, $VELACC, $CLK, $ION, $TROP, $SAT
        rejected_twice: 8,
        extract_lines: [120, 47, 1, 4, 0, 0, 0], // epochs, messages, resets, outages, phase rows, code rows, baseline rows
        messages: [0, 0, 0, 0, 0, 0, 36, 7, 0, 0, 0, 0, 0, 0, 4, 0],
        sizes: [16658, 180714, 8621],
    },
    RunFacts {
        name: "gps_reject",
        conf_changes: &["pos2-rejphase=0.02", "pos2-rejcode=2"],
        conf_size: 1986,
        pos_lines: 120,
        q: [0, 49, 0, 71, 0],
        stat_lines: [120, 120, 120, 0, 0, 1500], // $POS, $VELACC, $CLK, $ION, $TROP, $SAT
        rejected_twice: 731,
        extract_lines: [120, 1953, 0, 2, 0, 0, 0], // epochs, messages, resets, outages, phase rows, code rows, baseline rows
        messages: [0, 0, 0, 0, 0, 0, 1737, 211, 0, 0, 0, 0, 0, 0, 5, 0],
        sizes: [16656, 181250, 119315],
    },
    RunFacts {
        name: "gps_gf",
        conf_changes: &["pos2-slipthres=0.01"],
        conf_size: 1984,
        pos_lines: 120,
        q: [0, 120, 0, 0, 0],
        stat_lines: [120, 120, 120, 0, 0, 1500], // $POS, $VELACC, $CLK, $ION, $TROP, $SAT
        rejected_twice: 0,
        extract_lines: [120, 33, 2, 2, 0, 0, 0], // epochs, messages, resets, outages, phase rows, code rows, baseline rows
        messages: [0, 0, 0, 0, 28, 0, 0, 0, 0, 0, 0, 0, 0, 0, 5, 0],
        sizes: [16657, 180333, 7803],
    },
    RunFacts {
        name: "gps_mask",
        conf_changes: &["pos1-elmask=30"],
        conf_size: 1984,
        pos_lines: 116,
        q: [0, 116, 0, 0, 0],
        stat_lines: [116, 116, 116, 0, 0, 1016], // $POS, $VELACC, $CLK, $ION, $TROP, $SAT
        rejected_twice: 0,
        extract_lines: [120, 106, 3, 2, 0, 0, 0], // epochs, messages, resets, outages, phase rows, code rows, baseline rows
        messages: [0, 0, 0, 0, 0, 0, 64, 12, 0, 0, 0, 0, 4, 0, 26, 0],
        sizes: [16125, 131937, 12231],
    },
    RunFacts {
        name: "gps_niter",
        conf_changes: &["pos2-niter=3"],
        conf_size: 1984,
        pos_lines: 120,
        q: [0, 120, 0, 0, 0],
        stat_lines: [120, 120, 120, 0, 0, 1504], // $POS, $VELACC, $CLK, $ION, $TROP, $SAT
        rejected_twice: 0,
        extract_lines: [120, 3, 0, 2, 5040, 5040, 0], // epochs, messages, resets, outages, phase rows, code rows, baseline rows
        messages: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 3, 0],
        sizes: [16656, 181959, 1062294],
    },
    RunFacts {
        name: "gps_iono",
        conf_changes: &["pos1-ionoopt=est-stec"],
        conf_size: 1988,
        pos_lines: 120,
        q: [0, 120, 0, 0, 0],
        stat_lines: [120, 120, 120, 750, 0, 1500], // $POS, $VELACC, $CLK, $ION, $TROP, $SAT
        rejected_twice: 0,
        extract_lines: [120, 5, 2, 2, 2520, 2520, 0], // epochs, messages, resets, outages, phase rows, code rows, baseline rows
        messages: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 5, 0],
        sizes: [16656, 220687, 534289],
    },
    RunFacts {
        name: "gps_ztd",
        conf_changes: &["pos1-tropopt=est-ztd"],
        conf_size: 1987,
        pos_lines: 120,
        q: [0, 120, 0, 0, 0],
        stat_lines: [120, 120, 120, 0, 240, 1500], // $POS, $VELACC, $CLK, $ION, $TROP, $SAT
        rejected_twice: 0,
        extract_lines: [120, 5, 1, 2, 0, 0, 0], // epochs, messages, resets, outages, phase rows, code rows, baseline rows
        messages: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 5, 0],
        sizes: [16656, 191092, 5991],
    },
    RunFacts {
        name: "gps_ztdgrad",
        conf_changes: &["pos1-tropopt=est-ztdgrad"],
        conf_size: 1991,
        pos_lines: 66,
        q: [0, 65, 0, 1, 0],
        stat_lines: [66, 66, 66, 0, 132, 796], // $POS, $VELACC, $CLK, $ION, $TROP, $SAT
        rejected_twice: 14,
        extract_lines: [120, 1137, 6, 28, 0, 0, 0], // epochs, messages, resets, outages, phase rows, code rows, baseline rows
        messages: [0, 0, 0, 0, 0, 0, 1068, 10, 0, 0, 0, 0, 54, 0, 5, 0],
        sizes: [9442, 102188, 77595],
    },
    RunFacts {
        name: "gps_iflc",
        conf_changes: &["pos1-ionoopt=dual-freq"],
        conf_size: 1989,
        pos_lines: 120,
        q: [0, 120, 0, 0, 0],
        stat_lines: [120, 120, 120, 0, 0, 750], // $POS, $VELACC, $CLK, $ION, $TROP, $SAT
        rejected_twice: 0,
        extract_lines: [120, 5, 0, 1, 1260, 1260, 0], // epochs, messages, resets, outages, phase rows, code rows, baseline rows
        messages: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 5, 0],
        sizes: [16656, 106493, 268963],
    },
    RunFacts {
        name: "gps_baselen",
        conf_changes: &["pos2-baselen=3335.4252", "pos2-basesig=0.001"],
        conf_size: 1996,
        pos_lines: 120,
        q: [0, 120, 0, 0, 0],
        stat_lines: [120, 120, 120, 0, 0, 1510], // $POS, $VELACC, $CLK, $ION, $TROP, $SAT
        rejected_twice: 0,
        extract_lines: [120, 1, 1, 2, 2520, 2520, 240], // epochs, messages, resets, outages, phase rows, code rows, baseline rows
        messages: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0],
        sizes: [16656, 182558, 546952],
    },
    RunFacts {
        name: "gps_intp",
        conf_changes: &["pos2-maxage=60", "misc-timeinterp=on"],
        conf_size: 1983,
        pos_lines: 119,
        q: [0, 119, 0, 0, 0],
        stat_lines: [119, 119, 119, 0, 0, 1490], // $POS, $VELACC, $CLK, $ION, $TROP, $SAT
        rejected_twice: 0,
        extract_lines: [120, 5, 0, 2, 0, 0, 0], // epochs, messages, resets, outages, phase rows, code rows, baseline rows
        messages: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 4, 1],
        sizes: [16526, 180426, 5929],
    },
    RunFacts {
        name: "multi_kin",
        conf_changes: &[],
        conf_size: 1986,
        pos_lines: 120,
        q: [0, 120, 0, 0, 0],
        stat_lines: [120, 120, 120, 0, 0, 8466], // $POS, $VELACC, $CLK, $ION, $TROP, $SAT
        rejected_twice: 0,
        extract_lines: [120, 16, 1, 21, 11530, 11530, 0], // epochs, messages, resets, outages, phase rows, code rows, baseline rows
        messages: [0, 9, 0, 0, 4, 0, 0, 3, 0, 0, 0, 0, 0, 0, 0, 0],
        sizes: [16731, 825114, 2348649],
    },
    RunFacts {
        name: "multi_static",
        conf_changes: &["pos1-posmode=static"],
        conf_size: 1983,
        pos_lines: 120,
        q: [0, 120, 0, 0, 0],
        stat_lines: [120, 120, 120, 0, 0, 8464], // $POS, $VELACC, $CLK, $ION, $TROP, $SAT
        rejected_twice: 0,
        extract_lines: [120, 16, 0, 21, 0, 0, 0], // epochs, messages, resets, outages, phase rows, code rows, baseline rows
        messages: [0, 9, 0, 0, 4, 0, 0, 3, 0, 0, 0, 0, 0, 0, 0, 0],
        sizes: [16730, 825081, 7750],
    },
    RunFacts {
        name: "multi_dop",
        conf_changes: &["pos2-dopthres=1.0"],
        conf_size: 1988,
        pos_lines: 120,
        q: [0, 120, 0, 0, 0],
        stat_lines: [120, 120, 120, 0, 0, 8464], // $POS, $VELACC, $CLK, $ION, $TROP, $SAT
        rejected_twice: 0,
        extract_lines: [120, 5151, 0, 21, 0, 0, 0], // epochs, messages, resets, outages, phase rows, code rows, baseline rows
        messages: [0, 9, 0, 0, 0, 5142, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
        sizes: [16730, 825301, 434768],
    },
    RunFacts {
        name: "multi_l3",
        conf_changes: &["pos1-frequency=l1+l2+l5"],
        conf_size: 1989,
        pos_lines: 120,
        q: [0, 120, 0, 0, 0],
        stat_lines: [120, 120, 120, 0, 0, 12699], // $POS, $VELACC, $CLK, $ION, $TROP, $SAT
        rejected_twice: 0,
        extract_lines: [120, 22, 0, 27, 0, 0, 0], // epochs, messages, resets, outages, phase rows, code rows, baseline rows
        messages: [0, 11, 0, 0, 8, 0, 0, 3, 0, 0, 0, 0, 0, 0, 0, 0],
        sizes: [16739, 1218779, 8467],
    },
];

fn conf_entries(text: &str) -> Vec<(String, String)> {
    text.lines()
        .map(|line| {
            let (key, value) = line.split_once('=').expect("key=value");
            assert_eq!(key.len(), CONF_KEY_WIDTH + 1, "key column of {line:?}");
            assert!(key.ends_with(' '), "key column of {line:?}");
            (key.trim().to_string(), value.to_string())
        })
        .collect()
}

fn conf_value<'a>(entries: &'a [(String, String)], key: &str) -> &'a str {
    &entries
        .iter()
        .find(|(k, _)| k == key)
        .unwrap_or_else(|| panic!("no key {key}"))
        .1
}

#[test]
fn runs_are_the_20_of_section_14() {
    let names: Vec<&str> = RUNS.iter().map(|run| run.name).collect();
    assert_eq!(names, RTK_RUNS);
}

#[test]
fn option_files_differ_from_the_base_file_as_section_14_says() {
    for run in &RUNS {
        let base_name = if run.name.starts_with("multi") {
            "multi_kin"
        } else {
            "gps_kin"
        };
        let base = conf_entries(&read_rtk_run_file(base_name, ".conf"));
        let text = read_rtk_run_file(run.name, ".conf");
        assert_eq!(text.len(), run.conf_size, "{} size", run.name);
        let entries = conf_entries(&text);
        assert_eq!(entries.len(), CONF_KEYS, "{}", run.name);
        let keys: Vec<&String> = entries.iter().map(|(k, _)| k).collect();
        let base_keys: Vec<&String> = base.iter().map(|(k, _)| k).collect();
        assert_eq!(keys, base_keys, "{}", run.name);
        let changes: Vec<String> = entries
            .iter()
            .zip(&base)
            .filter(|(a, b)| a != b)
            .map(|(a, _)| format!("{}={}", a.0, a.1))
            .collect();
        assert_eq!(changes, run.conf_changes, "{}", run.name);
    }
}

#[test]
fn base_positions_of_the_option_files_are_the_header_positions() {
    let gps = conf_entries(&read_rtk_run_file("gps_kin", ".conf"));
    let multi = conf_entries(&read_rtk_run_file("multi_kin", ".conf"));
    for (index, (gps_value, multi_value)) in GPS_BASE_XYZ.iter().zip(STR2_XYZ).enumerate() {
        let key = format!("ant2-pos{}", index + 1);
        assert_eq!(conf_value(&gps, &key), *gps_value);
        assert_eq!(conf_value(&multi, &key), multi_value);
    }
    assert_eq!(conf_value(&gps, "pos1-navsys"), "1");
    assert_eq!(conf_value(&multi, "pos1-navsys"), "61");
    let baselen = conf_entries(&read_rtk_run_file("gps_baselen", ".conf"));
    assert_eq!(conf_value(&baselen, "pos2-baselen"), GPS_BASELINE);
    // The distance of the header positions of the rover and the base.
    let base: Vec<f64> = GPS_BASE_XYZ.iter().map(|t| t.parse().unwrap()).collect();
    let distance = GPS_ROVER_XYZ
        .iter()
        .zip(&base)
        .map(|(a, b)| (a - b) * (a - b))
        .sum::<f64>()
        .sqrt();
    assert_eq!(format!("{distance:.4}"), GPS_BASELINE);
}

#[test]
fn solution_files_have_the_counts_of_section_14() {
    for run in &RUNS {
        let text = read_rtk_run_file(run.name, ".pos");
        assert_eq!(text.len(), run.sizes[0], "{} size", run.name);
        let lines = parse_pos_lines(&text);
        assert_eq!(lines.len(), run.pos_lines, "{} lines", run.name);
        let counts: Vec<usize> = (1..=5)
            .map(|q| lines.iter().filter(|line| line.q == q).count())
            .collect();
        assert_eq!(counts, run.q, "{} Q", run.name);
    }
}

#[test]
fn status_files_have_the_counts_of_section_14() {
    for run in &RUNS {
        let text = read_rtk_run_file(run.name, ".pos.stat");
        assert_eq!(text.len(), run.sizes[1], "{} size", run.name);
        let epochs = parse_stat(&text);
        let lines = parse_pos_lines(&read_rtk_run_file(run.name, ".pos"));
        // One status epoch for each solution line, with the same time and status.
        assert_eq!(epochs.len(), lines.len(), "{} epochs", run.name);
        for (epoch, line) in epochs.iter().zip(&lines) {
            assert_eq!(
                (epoch.week, epoch.tow, epoch.stat),
                (line.week, line.tow, line.q)
            );
        }
        let ion: usize = epochs.iter().map(|e| e.ionosphere.len()).sum();
        let trop: usize = epochs.iter().map(|e| e.troposphere.len()).sum();
        let sat: usize = epochs.iter().map(|e| e.satellites.len()).sum();
        let kinds = [epochs.len(), epochs.len(), epochs.len(), ion, trop, sat];
        assert_eq!(kinds, run.stat_lines, "{} line kinds", run.name);
        assert_eq!(
            text.lines().count(),
            kinds.iter().sum::<usize>(),
            "{} lines",
            run.name
        );
        let twice = epochs
            .iter()
            .flat_map(|e| &e.satellites)
            .filter(|s| s.reject_count >= 2)
            .count();
        assert_eq!(twice, run.rejected_twice, "{} rejc>=2", run.name);
    }
}

#[test]
fn trace_extracts_have_the_counts_of_section_14() {
    for run in &RUNS {
        let text = read_rtk_run_file(run.name, "_trace.txt");
        assert_eq!(text.len(), run.sizes[2], "{} size", run.name);
        let epochs = parse_rtk_trace_extract(&text);
        let mut counts = [0_usize; 7];
        counts[0] = epochs.len();
        let mut messages = [0_usize; RTK_MESSAGE_KINDS];
        for line in epochs.iter().flat_map(|e| &e.lines) {
            match line {
                RtkTraceLine::Message { message, .. } => {
                    counts[1] += 1;
                    let index = MESSAGE_ORDER
                        .iter()
                        .position(|kind| *kind == message.kind())
                        .expect("known kind");
                    messages[index] += 1;
                }
                RtkTraceLine::PositionReset { .. } => counts[2] += 1,
                RtkTraceLine::OutageReset { .. } => counts[3] += 1,
                RtkTraceLine::DoubleDifference(row) if !row.code => counts[4] += 1,
                RtkTraceLine::DoubleDifference(_) => counts[5] += 1,
                RtkTraceLine::BaselineConstraint { .. } => counts[6] += 1,
            }
        }
        assert_eq!(counts, run.extract_lines, "{} line kinds", run.name);
        assert_eq!(messages, run.messages, "{} messages", run.name);
        let total: usize = counts.iter().sum::<usize>();
        assert_eq!(text.lines().count(), total, "{} lines", run.name);
    }
}

#[test]
fn base_file_of_60_s_holds_the_even_epochs_of_the_base_file() {
    let base = read_obs_file(testdata("rinex").join("30400920.05o")).expect("base file");
    let short = read_obs_file(testdata("rinex").join("30400920_60s.05o")).expect("60 s file");
    assert_eq!(base.epochs.len(), EPOCHS);
    assert_eq!(short.epochs.len(), EPOCHS_60S);
    assert_eq!(base.skipped_records, short.skipped_records);
    for (kept, original) in short.epochs.iter().zip(base.epochs.iter().step_by(2)) {
        assert_eq!(kept.time.secs(), original.time.secs());
        assert_eq!(kept.time.frac(), original.time.frac());
        assert_eq!(kept.satellites, original.satellites);
    }
    // The header is equal as text.
    let header = |name: &str| -> String {
        let text = std::fs::read_to_string(testdata("rinex").join(name)).expect("file");
        let end = text.find("END OF HEADER").expect("header end");
        text[..end].to_string()
    };
    assert_eq!(header("30400920.05o"), header("30400920_60s.05o"));
}

#[test]
fn base_file_of_the_multi_runs_is_read_in_full() {
    let name = "STR200AUS_R_20263000000_01H_30S_MO.rnx";
    let base = read_obs_file(testdata("rinex").join(name)).expect("STR2 file");
    assert_eq!(base.version, 3.04);
    assert_eq!(base.epochs.len(), EPOCHS);
    assert_eq!(base.skipped_records, 0);
    for (system, records) in STR2_RECORDS {
        let count: usize = base
            .epochs
            .iter()
            .flat_map(|e| &e.satellites)
            .filter(|s| s.satellite.system() == system)
            .count();
        assert_eq!(count, records, "{system:?}");
    }
    let total: usize = base.epochs.iter().map(|e| e.satellites.len()).sum();
    assert_eq!(total, STR2_RECORDS.iter().map(|(_, n)| n).sum::<usize>());
    // The same epoch times as the rover file.
    let rover = read_obs_file(testdata("rinex").join("STR100AUS_R_20263000000_01H_30S_MO.rnx"))
        .expect("STR1 file");
    assert_eq!(rover.epochs.len(), EPOCHS);
    for (a, b) in base.epochs.iter().zip(&rover.epochs) {
        assert_eq!(
            (a.time.secs(), a.time.frac()),
            (b.time.secs(), b.time.frac())
        );
    }
    let gps = |epoch: &rtklib2_core::obs::ObsEpoch| -> BTreeSet<_> {
        epoch
            .satellites
            .iter()
            .filter(|s| s.satellite.system() == System::Gps)
            .map(|s| s.satellite)
            .collect()
    };
    let common = gps(&base.epochs[0])
        .intersection(&gps(&rover.epochs[0]))
        .count();
    assert_eq!(common, COMMON_GPS_AT_FIRST_EPOCH);
}

#[test]
fn gps_base_file_has_the_records_of_section_13() {
    let base = read_obs_file(testdata("rinex").join("30400920.05o")).expect("base file");
    let records: usize = base.epochs.iter().map(|e| e.satellites.len()).sum();
    assert_eq!(records, GPS_BASE_RECORDS);
    assert_eq!(base.skipped_records, 0);
    let short = read_obs_file(testdata("rinex").join("30400920_60s.05o")).expect("60 s file");
    let short_records: usize = short.epochs.iter().map(|e| e.satellites.len()).sum();
    assert_eq!(short_records, GPS_BASE_60S_RECORDS);
}

// The message of C line 668 of `src/rtkpos.c` (the reference commit):
// `errmsg(rtk, "slip detected, code change (sat=%3d rcv=%d F=%d code=%2d %2s to %2d %2s)\n", ...)`.
// No stored extract has this message, so the lines below are built from that format: sat 5 is
// `%3d` = "  5", the code numbers are `%2d`, the names are `%2s`.

/// The format of line 668 with two code names (satellite 5, rover, F=0, code 1 `1C` to code 20
/// `2W`). The numbers and names are the ones of the C table `obscodes` (`src/rtkcmn.c:259-262`:
/// index 1 is `1C`, index 20 is `2W`), so C can print this line.
const CODE_CHANGE_TWO_NAMES: &str =
    "slip detected, code change (sat=  5 rcv=1 F=0 code= 1 1C to 20 2W)";

/// The same with a blank `%2s` name for the old code. C cannot print this line from line 668
/// (the name of code 0 is blank, but line 666 and line 661 exclude code 0); it only checks that
/// the parser does not move the fields when a name is blank.
const CODE_CHANGE_BLANK_NAME: &str =
    "slip detected, code change (sat=  5 rcv=1 F=0 code= 1    to 20 2W)";

/// The format with a code number that is not a number: no valid line of C.
const CODE_CHANGE_BAD_NUMBER: &str =
    "slip detected, code change (sat=  5 rcv=1 F=0 code= x 1C to 20 2W)";

#[test]
fn code_change_message_keeps_the_two_code_names() {
    assert_eq!(
        parse_rtk_message(CODE_CHANGE_TWO_NAMES),
        RtkMessage::CodeChange {
            satellite: 5,
            receiver: 1,
            frequency: 0,
            old_code: 1,
            old_code_name: "1C".to_string(),
            new_code: 20,
            new_code_name: "2W".to_string(),
        }
    );
}

#[test]
fn code_change_message_with_a_blank_name_has_an_empty_name() {
    assert_eq!(
        parse_rtk_message(CODE_CHANGE_BLANK_NAME),
        RtkMessage::CodeChange {
            satellite: 5,
            receiver: 1,
            frequency: 0,
            old_code: 1,
            old_code_name: String::new(),
            new_code: 20,
            new_code_name: "2W".to_string(),
        }
    );
}

#[test]
#[should_panic(expected = "not a number")]
fn code_change_message_that_cannot_be_parsed_panics() {
    let _ = parse_rtk_message(CODE_CHANGE_BAD_NUMBER);
}
