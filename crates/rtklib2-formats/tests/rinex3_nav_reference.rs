//! Tests of the RINEX 3 and RINEX 2 GLONASS navigation reader (task RR-53).
//!
//! Expected values come from these sources, named at each test:
//! - the stored trace of the C program `rnx2rtkp` built from the reference commit
//!   (`testdata/reference/spp_multi_str1_trace.txt` and `glo2_brdc0910_trace.txt`,
//!   task RR-48);
//! - the lines of the stored input files
//!   `testdata/rinex/STR100AUS_R_20263000000_01D_MN.rnx` and `brdc0910.09g`, counted by the
//!   tests as text, not by the reader;
//! - `testdata/reference/commands.txt`, sections 8 and 9;
//! - the C source of the reference commit (`src/rinex.c`, `src/rtkcmn.c`), for the rules.

mod common;

use common::{
    MultiTraceExtract, read_multi_trace_extract, read_uniqgeph_count, satellite_of_c_number,
    testdata,
};
use rtklib2_core::consts::CLIGHT;
use rtklib2_core::ephemeris::{Ephemeris, GlonassEphemeris, GroupDelay, Navigation};
use rtklib2_core::sat::{Satellite, System};
use rtklib2_core::time::Time;
use rtklib2_formats::Error;
use rtklib2_formats::rinex::{RinexObs, read_nav, read_nav_file, read_obs_file};
use std::collections::BTreeMap;
use std::sync::OnceLock;

/// Bounds of the comparison with the trace: the values of the S2 test
/// `tests/rinex_nav_reference.rs` (the trace prints 9 decimals for `time` and `dt`, 3 for
/// the others; the margins are float margins).
const TIME_BOUND: f64 = 5e-10 + 1e-12;
const POSITION_BOUND: f64 = 0.0005 + 1e-6;
const CLOCK_BOUND: f64 = 0.0005 + 1e-6;
const VARIANCE_BOUND: f64 = 0.0005 + 1e-9;
const DT_BOUND: f64 = 5e-10 + 1e-15;

/// Bound of the pseudorange difference (m): 3 decimals (rule of the RR-52 test).
const PSEUDORANGE_BOUND: f64 = 0.0005 + 1e-9;

/// Seconds to nanoseconds (the trace prints `dts` in ns).
const NANO: f64 = 1e9;

/// The systems of the lines `4 satposs` of the stored trace, in the order of C numbers.
const TRACE_SYSTEMS: [System; 5] = [
    System::Gps,
    System::Glonass,
    System::Galileo,
    System::Qzss,
    System::BeiDou,
];

fn nav_path() -> std::path::PathBuf {
    testdata("rinex").join("STR100AUS_R_20263000000_01D_MN.rnx")
}

fn obs_path() -> std::path::PathBuf {
    testdata("rinex").join("STR100AUS_R_20263000000_01H_30S_MO.rnx")
}

fn stored_text() -> &'static str {
    static TEXT: OnceLock<String> = OnceLock::new();
    TEXT.get_or_init(|| std::fs::read_to_string(nav_path()).expect("stored RINEX file"))
}

/// The lines of the stored navigation file; the line number `n` of the file is `[n - 1]`.
fn stored_lines() -> &'static [&'static str] {
    static LINES: OnceLock<Vec<&'static str>> = OnceLock::new();
    LINES.get_or_init(|| stored_text().lines().collect())
}

fn stored_nav() -> &'static Navigation {
    static NAV: OnceLock<Navigation> = OnceLock::new();
    NAV.get_or_init(|| read_nav_file(nav_path()).expect("stored file reads"))
}

fn stored_obs() -> &'static RinexObs {
    static OBS: OnceLock<RinexObs> = OnceLock::new();
    OBS.get_or_init(|| read_obs_file(obs_path()).expect("stored observation file"))
}

fn stored_trace() -> &'static MultiTraceExtract {
    static TRACE: OnceLock<MultiTraceExtract> = OnceLock::new();
    TRACE.get_or_init(read_multi_trace_extract)
}

fn parse(text: &str) -> Result<Navigation, Error> {
    read_nav(text.as_bytes())
}

fn sat(system: System, prn: u8) -> Satellite {
    Satellite::new(system, prn).expect("valid satellite")
}

fn calendar(values: [f64; 6]) -> Time {
    Time::from_calendar(values).expect("valid time")
}

/// The lines `first` to `first + count - 1` (numbers of the stored file) as text.
fn stored_record(first: usize, count: usize) -> String {
    stored_lines()[first - 1..first - 1 + count]
        .iter()
        .map(|line| format!("{line}\n"))
        .collect()
}

/// The 4 header lines of the stored file (RINEX 3.04, mixed).
fn stored_header() -> String {
    stored_record(1, 4)
}

/// A header line: the content padded to column 60, then the label.
fn header_line(content: &str, label: &str) -> String {
    format!("{content:<60}{label}\n")
}

/// The line `RINEX VERSION / TYPE` of a navigation file. `version` is the text of the
/// version (up to 9 columns), `kind` the text from column 20 (file type and system).
fn version_line(version: &str, kind: &str) -> String {
    header_line(
        &format!("{version:>9}{:11}{kind}", ""),
        "RINEX VERSION / TYPE",
    )
}

/// The header of a RINEX 3 mixed file of the given version text.
fn header3(version: &str) -> String {
    [
        version_line(version, "N: GNSS NAV DATA    M: MIXED"),
        header_line("", "END OF HEADER"),
    ]
    .concat()
}

/// The header of a RINEX 2 GLONASS file (type `G`) of the given version text.
fn header_glonass2(version: &str) -> String {
    [
        version_line(version, "GLONASS NAV DATA"),
        header_line("", "END OF HEADER"),
    ]
    .concat()
}

/// A value of 19 columns in the style of RINEX (`-1.234567890123E+05`).
fn value19(value: f64) -> String {
    let text = format!("{value:.12E}");
    let (mantissa, exponent) = text.split_once('E').expect("exponent");
    let exponent: i32 = exponent.parse().expect("exponent number");
    let sign = if exponent < 0 { '-' } else { '+' };
    let lead = if value < 0.0 { "" } else { " " };
    format!("{lead}{mantissa}E{sign}{:02}", exponent.abs())
}

/// A record: the first line is `head` (satellite field and time of clock, as the file
/// has them, `head_width` columns) and 3 values; the other lines hold 4 values from
/// column `column`.
fn record_text(head: &str, column: usize, values: &[f64]) -> String {
    let mut text = head.to_string();
    for value in &values[..3] {
        text.push_str(&value19(*value));
    }
    text.push('\n');
    for chunk in values[3..].chunks(4) {
        text.push_str(&" ".repeat(column));
        for value in chunk {
            text.push_str(&value19(*value));
        }
        text.push('\n');
    }
    text
}

/// A RINEX 3 record with the id and the time of clock text (19 columns).
fn record3(id: &str, toc: &str, values: &[f64]) -> String {
    record_text(&format!("{id} {toc}"), 4, values)
}

/// The values of a GLONASS record of 15 values. Order: -taun, gamn, frame time, then x,
/// xdot, xddot, health, y, ydot, yddot, channel, z, zdot, zddot, age.
fn glonass_values(frame_time: f64, health: f64, channel: f64) -> Vec<f64> {
    vec![
        1.0e-4, 2.0e-12, frame_time, 1.0e4, 1.0, 0.0, health, 2.0e4, -1.0, 0.0, channel, 3.0e3,
        0.5, 0.0, 2.0,
    ]
}

fn kepler_of(nav: &Navigation, satellite: Satellite, toc: [f64; 6]) -> &Ephemeris {
    let toc = calendar(toc);
    nav.ephemerides()
        .iter()
        .find(|e| e.satellite == satellite && e.toc == toc)
        .unwrap_or_else(|| panic!("no record of {satellite}"))
}

// Source of the counts: the lines of the stored file counted here as text (commands.txt
// section 8: G 185, R 450, E 2230, C 458, J 132, I 12) and section 9: `4 uniqeph: n=3010`
// and `4 uniqgeph: ng=450` of the stored trace. D11 (task RR-50): the core keeps 8 records
// fewer than C, the later twins of the 15 pairs of the next test, so 3002 = 3010 - 8.
// Rule 1.
#[test]
fn str1_counts_match_the_c_trace() {
    let mut first_letters: BTreeMap<char, usize> = BTreeMap::new();
    for line in stored_lines().iter().skip(4) {
        let first = line.chars().next().expect("a character");
        if first.is_ascii_uppercase() {
            *first_letters.entry(first).or_default() += 1;
        }
    }
    let expected: BTreeMap<char, usize> = [
        ('G', 185),
        ('R', 450),
        ('E', 2230),
        ('C', 458),
        ('J', 132),
        ('I', 12),
    ]
    .into_iter()
    .collect();
    assert_eq!(
        first_letters, expected,
        "records of the file by system letter"
    );
    let kepler_in_file: usize = first_letters
        .iter()
        .filter(|(letter, _)| **letter != 'R')
        .map(|(_, count)| count)
        .sum();
    assert_eq!(kepler_in_file, 3017);

    let nav = stored_nav();
    let trace = stored_trace();
    // D11 removes the later twins of the 8 pairs that C keeps (the test of the pairs below).
    let twins_removed_beyond_c = 8;
    assert_eq!(trace.extract.uniqeph, 3010);
    assert_eq!(
        nav.ephemerides().len(),
        trace.extract.uniqeph - twins_removed_beyond_c
    );
    assert_eq!(nav.ephemerides().len(), 3002);
    assert_eq!(trace.uniqgeph, 450);
    assert_eq!(nav.glonass_ephemerides().len(), trace.uniqgeph);
    let mut per_system: BTreeMap<System, usize> = BTreeMap::new();
    for eph in nav.ephemerides() {
        *per_system.entry(eph.satellite.system()).or_default() += 1;
    }
    println!(
        "kepler records={} (C: {}), glonass records={} (C: {}), per system {per_system:?}",
        nav.ephemerides().len(),
        trace.extract.uniqeph,
        nav.glonass_ephemerides().len(),
        trace.uniqgeph
    );
    // The file has 2230 Galileo records; 7 of them C drops, and this reader 8 more. 2230 -
    // 15 = 2215.
    assert_eq!(per_system[&System::Galileo], 2230 - 15);
    assert_eq!(per_system[&System::Gps], 185);
    assert_eq!(per_system[&System::BeiDou], 458);
    assert_eq!(per_system[&System::Qzss], 132);
    assert_eq!(per_system[&System::Navic], 12);
    assert!(!per_system.contains_key(&System::Glonass));
}

/// The 15 twin pairs of `commands.txt` section 9 (b): satellite PRN, text of the time of
/// clock, the line of the first record (the one with the earlier `ttr`, which stays) and the
/// line of the second. The first 7 pairs are the ones that C drops (`dropped` line), the
/// other 8 stay both in C.
const TWIN_PAIRS: [(u8, &str, usize, usize); 15] = [
    (14, "00 30 00", 737, 745),
    (12, "01 00 00", 1385, 1393),
    (21, "01 20 00", 1665, 1673),
    (31, "12 20 00", 13745, 13753),
    (9, "12 50 00", 14377, 14385),
    (15, "13 10 00", 14681, 14689),
    (36, "13 10 00", 14741, 14749),
    (23, "00 30 00", 689, 713),
    (26, "00 30 00", 697, 729),
    (33, "00 30 00", 681, 721),
    (16, "12 20 00", 13657, 13697),
    (34, "12 20 00", 13665, 13705),
    (6, "12 20 00", 13673, 13713),
    (25, "12 20 00", 13681, 13721),
    (3, "12 20 00", 13689, 13729),
];

// Source: `commands.txt` section 9 (b): 15 pairs of Galileo I/NAV records with the same
// satellite, toc, toe and IODnav and a `ttr` 1 s apart; the lines are the first lines of the
// records of the stored file (checked here against the text of the lines). The pairs differ
// in `ttr` and the two group delays only. `Navigation` holds the record with the earlier
// `ttr`: D11 removes the later twin (C keeps both of 8 pairs). Rule 1.
#[test]
fn str1_twin_pairs_differ_in_ttr_and_group_delay_and_the_earlier_stays() {
    let one = |first: usize| {
        let text = [stored_header(), stored_record(first, 8)].concat();
        let nav = parse(&text).expect("a record reads");
        assert_eq!(nav.ephemerides().len(), 1);
        nav.ephemerides()[0].clone()
    };
    for (prn, toc, earlier_line, later_line) in TWIN_PAIRS {
        let id = format!("E{prn:02} 2026 10 27 {toc}");
        for line in [earlier_line, later_line] {
            assert!(
                stored_lines()[line - 1].starts_with(&id),
                "line {line}: {}",
                stored_lines()[line - 1]
            );
        }
        let (earlier, later) = (one(earlier_line), one(later_line));
        assert_eq!(earlier.satellite, sat(System::Galileo, prn));
        assert_eq!(later.ttr - earlier.ttr, 1.0, "E{prn:02} ttr");
        assert_ne!(earlier.group_delay, later.group_delay, "E{prn:02}");
        // Everything else is equal.
        let mut equalized = later.clone();
        equalized.ttr = earlier.ttr;
        equalized.group_delay = earlier.group_delay;
        assert_eq!(equalized, earlier, "E{prn:02}");
        // The container with both records holds the earlier one, in either order.
        let both = [
            stored_header(),
            stored_record(earlier_line, 8),
            stored_record(later_line, 8),
        ]
        .concat();
        let reversed = [
            stored_header(),
            stored_record(later_line, 8),
            stored_record(earlier_line, 8),
        ]
        .concat();
        for text in [both, reversed] {
            let nav = parse(&text).expect("two records read");
            assert_eq!(
                nav.ephemerides(),
                std::slice::from_ref(&earlier),
                "E{prn:02}"
            );
        }
    }
}

/// The largest differences of one system against the trace.
#[derive(Default, Clone, Copy)]
struct Largest {
    lines: usize,
    time: f64,
    dt: f64,
    pr: f64,
    rs: f64,
    dts: f64,
    var: f64,
}

// Source: the 5971 lines `4 satposs:` of the stored trace made by C `satposs`
// (`src/ephemeris.c:781`, trace line at `:839`). The epochs come from `read_obs_file` on
// `STR100AUS_R_20263000000_01H_30S_MO.rnx`, the navigation from `read_nav_file`. The
// pseudorange `pr=` of the trace is the first non-zero slot value (`src/ephemeris.c:797`);
// the observation reader gives it as `transmission_pseudorange` with the code selection of
// the epoch, and the state uses the value of the trace line. The bounds are the ones of the
// S2 test. Lines per system (commands.txt section 9, run spp_multi_str1_trace): G 1287,
// R 1126, E 818, J 720, C 2020. The 818 Galileo lines show the C choice between I/NAV and
// F/NAV for the whole hour. Rule 2.
#[test]
fn str1_satellite_states_match_the_c_trace() {
    let obs = stored_obs();
    let trace = stored_trace();
    let nav = stored_nav();
    assert_eq!(obs.epochs.len(), trace.extract.epochs.len());
    let mut largest: BTreeMap<System, Largest> = BTreeMap::new();
    for (index, (epoch, block)) in obs.epochs.iter().zip(&trace.extract.epochs).enumerate() {
        assert_eq!(epoch.time.format(3), block.teph, "epoch {index}");
        for line in &block.satellites {
            let satellite = satellite_of_c_number(line.sat)
                .unwrap_or_else(|| panic!("epoch {index}: C number {}", line.sat));
            let context = format!("epoch {index} {satellite}");
            let observed = epoch
                .satellites
                .iter()
                .find(|s| s.satellite == satellite)
                .unwrap_or_else(|| panic!("{context}: no observation"));
            let pr = observed
                .transmission_pseudorange(epoch.code_selection.as_ref())
                .unwrap_or_else(|| panic!("{context}: no pseudorange"));
            let pr_diff = (pr - line.pr).abs();
            assert!(pr_diff <= PSEUDORANGE_BOUND, "{context}: pr {pr_diff}");

            let state = nav
                .satellite_state(satellite, epoch.time, line.pr)
                .unwrap_or_else(|| panic!("{context}: no state"));
            let entry = largest.entry(satellite.system()).or_default();
            entry.lines += 1;
            entry.pr = entry.pr.max(pr_diff);
            let time_diff = (state.transmit_time.frac() - line.time).abs();
            assert!(time_diff <= TIME_BOUND, "{context}: time {time_diff}");
            entry.time = entry.time.max(time_diff);
            for (axis, (got, want)) in state.position.iter().zip(&line.rs).enumerate() {
                let diff = (got - want).abs();
                assert!(diff <= POSITION_BOUND, "{context}: rs[{axis}] {diff}");
                entry.rs = entry.rs.max(diff);
            }
            let dts_diff = (state.clock_bias * NANO - line.dts).abs();
            assert!(dts_diff <= CLOCK_BOUND, "{context}: dts {dts_diff}");
            entry.dts = entry.dts.max(dts_diff);
            let var_diff = (state.variance - line.var).abs();
            assert!(var_diff <= VARIANCE_BOUND, "{context}: var {var_diff}");
            entry.var = entry.var.max(var_diff);

            // `dt` of the trace is the clock of the selected record at the transmission time
            // by the satellite clock before the correction (`src/ephemeris.c:818`).
            let t = epoch.time + (-line.pr / CLIGHT);
            let dt = if satellite.system() == System::Glonass {
                nav.select_glonass(satellite, epoch.time)
                    .map(|geph| geph.clock_bias(t))
            } else {
                nav.select(satellite, epoch.time)
                    .map(|eph| eph.clock_bias(t))
            }
            .unwrap_or_else(|| panic!("{context}: no record"));
            let dt_diff = (dt - line.dt).abs();
            assert!(dt_diff <= DT_BOUND, "{context}: dt {dt_diff}");
            entry.dt = entry.dt.max(dt_diff);
        }
    }
    let mut total = 0;
    for (system, entry) in &largest {
        total += entry.lines;
        println!(
            "{system:?}: satposs lines={} largest differences: time={:e} s, dt={:e} s, \
             pr={:e} m, rs={:e} m, dts={:e} ns, var={:e}",
            entry.lines, entry.time, entry.dt, entry.pr, entry.rs, entry.dts, entry.var
        );
    }
    println!(
        "bounds: time={TIME_BOUND:e} dt={DT_BOUND:e} pr={PSEUDORANGE_BOUND:e} rs={POSITION_BOUND:e} dts={CLOCK_BOUND:e} var={VARIANCE_BOUND:e}"
    );
    println!("satposs lines in all={total}");
    let counts: Vec<usize> = TRACE_SYSTEMS.iter().map(|s| largest[s].lines).collect();
    assert_eq!(counts, [1287, 1126, 818, 720, 2020]);
    assert_eq!(total, 5971);
}

// Source: commands.txt section 9: the 6158 satellite records of the five systems of the
// hour (6278 accepted by C minus 120 NavIC records) and the 5971 lines `4 satposs`; so 187
// records have no line. C writes no line when a satellite has no value in the selected code
// slots (`src/ephemeris.c:797-802`), when `ephclk` fails (`:818`) or when `satpos` fails
// (`:825`). Of the 187, those with a pseudorange by the C rule
// (`transmission_pseudorange` with the code selection of the epoch) must have no satellite
// state; a record without such a value is not in this rule (C writes no line for it).
// Rule 3.
#[test]
fn str1_records_without_a_satposs_line_have_no_state() {
    let obs = stored_obs();
    let trace = stored_trace();
    let nav = stored_nav();
    let mut records = 0;
    let mut without_line = 0;
    let mut by_system: BTreeMap<System, (usize, usize)> = BTreeMap::new();
    for (index, (epoch, block)) in obs.epochs.iter().zip(&trace.extract.epochs).enumerate() {
        let with_line: Vec<Satellite> = block
            .satellites
            .iter()
            .map(|line| satellite_of_c_number(line.sat).expect("satellite"))
            .collect();
        for observed in &epoch.satellites {
            if observed.satellite.system() == System::Navic {
                continue;
            }
            records += 1;
            if with_line.contains(&observed.satellite) {
                continue;
            }
            without_line += 1;
            let counts = by_system.entry(observed.satellite.system()).or_default();
            counts.0 += 1;
            let Some(pr) = observed.transmission_pseudorange(epoch.code_selection.as_ref()) else {
                continue;
            };
            counts.1 += 1;
            let state = nav.satellite_state(observed.satellite, epoch.time, pr);
            assert!(
                state.is_none(),
                "epoch {index} {}: pr={pr} state={state:?}",
                observed.satellite
            );
        }
    }
    let with_value: usize = by_system.values().map(|(_, with_value)| with_value).sum();
    println!(
        "records of G R E J C={records}, without a satposs line={without_line}, of them with \
         a pseudorange by the C rule={with_value}; per system (without line, with value): \
         {by_system:?}"
    );
    assert_eq!(records, 6158);
    assert_eq!(records - without_line, 5971);
    assert_eq!(without_line, 187);
}

fn glonass_of(nav: &Navigation, prn: u8, toe: Time) -> &GlonassEphemeris {
    nav.glonass_ephemerides()
        .iter()
        .find(|g| g.satellite == sat(System::Glonass, prn) && g.toe == toe)
        .unwrap_or_else(|| panic!("no GLONASS record of R{prn:02}"))
}

// Source: `glo2_brdc0910_trace.txt` (`4 uniqgeph: ng=912`, run glo2_count, commands.txt
// section 9) for the count. The record is the one at the lines 456 to 459 of
// `testdata/rinex/brdc0910.09g` (R22, toc 2009 04 01 02 45 00), by hand with C
// `decode_geph` (`src/rinex.c:1307-1365`), RINEX 2.01 (`ver<=2.99`):
//   line 1:  22 09  4  1  2 45  0.0 -0.201579183340E-03 -0.909494701773E-12 0.918000000000E+04
//   line 2:  -0.666445605469E+04 -0.302070617676E+00 0.0 0.0
//   line 3:   0.233429741211E+05  0.106868076324E+01 -0.931322574615E-09 0.253000000000E+03
//   line 4:   0.807473388672E+04 -0.334342002869E+01 -0.931322574615E-09 0.0
//   data[0..3] = -taun, gamn, tod = -2.0157918334e-4, -9.09494701773e-13, 9180;
//   toc = 02:45:00 UTC is on the 15 min step (tow 269100 = 299 * 900), so the rounding
//   (1325-1327) keeps it; toe = utc2gpst = 02:45:15 (leap seconds 15 in 2009);
//   tof: tod 9180 s = 02:33:00 of the day of toc, no day shift (adjday), so 02:33:00 UTC and
//   02:33:15 GPST (1331-1336); iode = (int)(fmod(269100 + 10800, 86400)/900 + 0.5) =
//   20700/900 + 0.5 -> 23 (1339); taun = -data[0] = +2.0157918334e-4 (1341); gamn = data[1];
//   position = x, y, z of the lines 2 to 4 times 1e3 (1344), velocity and acceleration
//   likewise; svh = data[6] = 0 (1348); the channel data[10] = 253 is above 128, so 253 - 256
//   = -3 (1349 and 1359); age = data[14] = 0 (1350); a 2.01 file has no flags, dtaun, sva
//   (1352).
// The file has 9 records with a channel above 128 (253, 254 and 249): the reader gives
// channel - 256 for each. Rule 4.
#[test]
fn glonass_rinex2_file_gives_912_records_and_the_channel_rule() {
    let path = testdata("rinex").join("brdc0910.09g");
    let nav = read_nav_file(&path).expect("file reads");
    assert_eq!(read_uniqgeph_count("glo2_brdc0910_trace.txt"), 912);
    assert_eq!(nav.glonass_ephemerides().len(), 912);
    assert!(nav.ephemerides().is_empty());
    assert!(nav.klobuchar().is_none());

    let text = std::fs::read_to_string(&path).expect("file text");
    let lines: Vec<&str> = text.lines().collect();
    assert!(lines[455].starts_with("22 09  4  1  2 45  0.0-0.201579183340E-03"));
    let toe = calendar([2009.0, 4.0, 1.0, 2.0, 45.0, 15.0]);
    let record = glonass_of(&nav, 22, toe);
    let expected = GlonassEphemeris {
        satellite: sat(System::Glonass, 22),
        iode: 23,
        channel: -3,
        svh: 0,
        sva: None,
        age: 0,
        flags: None,
        toe,
        tof: calendar([2009.0, 4.0, 1.0, 2.0, 33.0, 15.0]),
        position: [
            -0.666445605469e4 * 1e3,
            0.233429741211e5 * 1e3,
            0.807473388672e4 * 1e3,
        ],
        velocity: [
            -0.302070617676 * 1e3,
            0.106868076324e1 * 1e3,
            -0.334342002869e1 * 1e3,
        ],
        acceleration: [0.0, -0.931322574615e-9 * 1e3, -0.931322574615e-9 * 1e3],
        taun: 0.201579183340e-3,
        gamn: -0.909494701773e-12,
        dtaun: None,
    };
    assert_eq!(*record, expected);

    // All records of the file with a channel above 128, scanned in the text of the file.
    let mut checked = 0;
    for chunk in lines[7..].chunks(4) {
        if chunk.len() < 4 {
            continue;
        }
        let channel: f64 = chunk[2][60..79].replace('D', "E").trim().parse().unwrap();
        if channel > 128.0 {
            let prn: u8 = chunk[0][..2].trim().parse().unwrap();
            let found = nav
                .glonass_ephemerides()
                .iter()
                .filter(|g| g.satellite == sat(System::Glonass, prn))
                .filter(|g| g.channel == channel as i32 - 256)
                .count();
            assert!(found >= 1, "R{prn:02} channel {channel}");
            checked += 1;
        }
    }
    assert_eq!(checked, 9);
    println!("records of the file with a channel above 128: {checked}");
}

// Source: commands.txt section 8: the navigation file of STR1 has no `IONOSPHERIC CORR` and
// no `TIME SYSTEM CORR` line (checked here on the text of the header), so C has no
// parameters and `ionmodel` takes its default (`src/rtkcmn.c:3686`). The reader gives
// `None` and the container never holds the default. For the RINEX 3 lines `GPSA` and `GPSB`
// of `decode_navh` (`src/rinex.c:548-553`, value columns from 5, width 12) a text with
// values of the form of RINEX 3.04 (table A5) gives them. Rule 5.
#[test]
fn klobuchar_none_for_str1_and_values_of_gpsa_and_gpsb() {
    let header = stored_header();
    assert!(!header.contains("IONOSPHERIC CORR"));
    assert!(!header.contains("TIME SYSTEM CORR"));
    assert!(stored_nav().klobuchar().is_none());

    let ion = |id: &str, values: [&str; 4]| {
        header_line(
            &format!(
                "{id} {:>12}{:>12}{:>12}{:>12}",
                values[0], values[1], values[2], values[3]
            ),
            "IONOSPHERIC CORR",
        )
    };
    let text = [
        version_line("3.04", "N: GNSS NAV DATA    M: MIXED"),
        ion(
            "GPSA",
            ["1.1176E-08", "-7.4506E-09", "-5.9605E-08", "1.1921E-07"],
        ),
        ion(
            "GPSB",
            ["9.0112E+04", "0.0000E+00", "-1.9661E+05", "-6.5536E+04"],
        ),
        ion(
            "GAL ",
            ["1.2500E+02", "5.0000E-01", "1.0000E-02", "0.0000E+00"],
        ),
        header_line(
            "GPUT  0.0000000000E+00 0.000000000E+00 147456 2400",
            "TIME SYSTEM CORR",
        ),
        header_line("", "END OF HEADER"),
    ]
    .concat();
    let nav = parse(&text).expect("file reads");
    let klobuchar = nav.klobuchar().expect("GPSA and GPSB");
    assert_eq!(
        klobuchar.alpha,
        [1.1176e-8, -7.4506e-9, -5.9605e-8, 1.1921e-7]
    );
    assert_eq!(klobuchar.beta, [9.0112e4, 0.0, -1.9661e5, -6.5536e4]);

    // One of the two lines: the other four values are 0.0, as in C.
    let only_alpha = [
        version_line("3.04", "N: GNSS NAV DATA    M: MIXED"),
        ion(
            "GPSA",
            ["1.1176E-08", "-7.4506E-09", "-5.9605E-08", "1.1921E-07"],
        ),
        header_line("", "END OF HEADER"),
    ]
    .concat();
    let nav = parse(&only_alpha).expect("file reads");
    assert_eq!(nav.klobuchar().expect("alpha").beta, [0.0; 4]);

    // A value that does not parse is a header error with its line (K7).
    let bad = only_alpha.replacen("1.1176E-08", "1.1176E-0x", 1);
    assert!(matches!(parse(&bad), Err(Error::Header { line: 2, .. })));

    // A RINEX 2 GLONASS file (type G) keeps no ionosphere line (`decode_gnavh`).
    let glonass = [
        version_line("2.01", "GLONASS NAV DATA"),
        header_line(
            "    1.1180D-08  1.4900D-08 -5.9600D-08 -5.9600D-08",
            "ION ALPHA",
        ),
        header_line("", "END OF HEADER"),
    ]
    .concat();
    assert!(parse(&glonass).expect("file reads").klobuchar().is_none());
}

/// The values of `data[24]` (health) of every Kepler record of a system letter in the text
/// of the stored file, and `data[6]` of every GLONASS record: for each satellite id a map
/// from the health to the number of records.
fn health_in_text() -> BTreeMap<String, BTreeMap<i64, usize>> {
    let lines = stored_lines();
    let mut result: BTreeMap<String, BTreeMap<i64, usize>> = BTreeMap::new();
    let mut index = 4;
    while index < lines.len() {
        let id = lines[index][..3].to_string();
        let (length, line_index, slot) = if id.starts_with('R') {
            (4, 1, 3)
        } else {
            (8, 6, 1)
        };
        let line = lines[index + line_index];
        let start = 4 + 19 * slot;
        let value: f64 = line[start..start + 19].trim().parse().unwrap();
        *result
            .entry(id)
            .or_default()
            .entry(value as i64)
            .or_default() += 1;
        index += length;
    }
    result
}

// Source: commands.txt section 9 (b), "Health": the values of `svh` of the file by system
// (`decode_eph`: `data[24]`; `decode_geph`: `data[6]`, `src/rinex.c:1348`; the version is
// 3.04, so the extension of line 1356 is not used): G 0 in 184 and 63 in 1; E 0 in 2087, 16
// in 68, 130 in 75; J 1 in 72, 16 in 48, 55 in 12; C 0 in 458; I 0 in 12; R 0 in 431, 2 in
// 8, 4 in 11. The 11 records with `svh` 4 are of R27, the 8 with 2 are of R22. Here the
// counts are taken from the text of the file (before the reader), and the reader must give
// the values E14 16 and 130, J09 55, J02 1, R27 4 and R22 2. Rule 6.
#[test]
fn health_values_come_from_the_file() {
    let text_health = health_in_text();
    let mut by_system: BTreeMap<char, BTreeMap<i64, usize>> = BTreeMap::new();
    for (id, counts) in &text_health {
        let system = id.chars().next().unwrap();
        for (value, count) in counts {
            *by_system
                .entry(system)
                .or_default()
                .entry(*value)
                .or_default() += count;
        }
    }
    let expect = |pairs: &[(i64, usize)]| pairs.iter().copied().collect::<BTreeMap<_, _>>();
    assert_eq!(by_system[&'G'], expect(&[(0, 184), (63, 1)]));
    assert_eq!(by_system[&'E'], expect(&[(0, 2087), (16, 68), (130, 75)]));
    assert_eq!(by_system[&'J'], expect(&[(1, 72), (16, 48), (55, 12)]));
    assert_eq!(by_system[&'C'], expect(&[(0, 458)]));
    assert_eq!(by_system[&'I'], expect(&[(0, 12)]));
    assert_eq!(by_system[&'R'], expect(&[(0, 431), (2, 8), (4, 11)]));
    assert_eq!(text_health["R27"], expect(&[(4, 11)]));
    assert_eq!(text_health["R22"][&2], 8);

    let nav = stored_nav();
    let kepler_health = |satellite: Satellite| -> Vec<u32> {
        let mut values: Vec<u32> = nav
            .ephemerides()
            .iter()
            .filter(|e| e.satellite == satellite)
            .map(|e| e.svh)
            .collect();
        values.sort_unstable();
        values.dedup();
        values
    };
    let glonass_health = |prn: u8| -> Vec<u32> {
        let mut values: Vec<u32> = nav
            .glonass_ephemerides()
            .iter()
            .filter(|g| g.satellite == sat(System::Glonass, prn))
            .map(|g| g.svh)
            .collect();
        values.sort_unstable();
        values.dedup();
        values
    };
    let e14 = kepler_health(sat(System::Galileo, 14));
    assert!(e14.contains(&16) && e14.contains(&130), "E14 {e14:?}");
    assert_eq!(
        text_health["E14"].keys().copied().collect::<Vec<_>>(),
        [16, 130]
    );
    assert_eq!(kepler_health(sat(System::Qzss, 193 + 8)), [55]);
    assert_eq!(kepler_health(sat(System::Qzss, 193 + 1)), [1]);
    assert_eq!(glonass_health(27), [4]);
    assert_eq!(glonass_health(22), [0, 2]);
    println!("E14 {e14:?}, J09 55, J02 1, R27 4, R22 [0, 2]");
}

// Rule 7: the 5 line record of RINEX 3.05 and the 4 line record of 3.04. Source: C
// `readrnxnavb`: `nglo = ver >= 3.05 ? 19 : 15` (`src/rinex.c:1414`) and `decode_geph`
// (`src/rinex.c:1352-1357`): `flags = (int)data[15]`, `dtaun = data[16]`, `sva = data[17]`
// and `svh |= ((int)data[18]) << 1`. The versions 3.04 and 3.05 are the two sides of the
// test. Health 4 and the extension 1 give 4 | (1 << 1) = 6. Every integer
// value of the record differs (health 4, channel 5, age 2, flags 3, accuracy 7, extension
// 1), so a swap of two of them changes an assert. The other columns (positions, velocities,
// accelerations, `taun`, `gamn`) are pinned by `glonass_columns_have_their_own_value`.
#[test]
fn glonass_record_of_3_05_has_5_lines_and_of_3_04_has_4() {
    let toc = "2026 10 27 00 15 00";
    let mut values305 = glonass_values(173250.0, 4.0, 5.0);
    values305.extend([3.0, 2.5e-9, 7.0, 1.0]);
    let text305 = [
        header3("3.05"),
        record3("R03", toc, &values305),
        record3("R04", toc, &values305),
    ]
    .concat();
    let nav = parse(&text305).expect("3.05 reads");
    assert_eq!(nav.glonass_ephemerides().len(), 2);
    let geph = &nav.glonass_ephemerides()[0];
    assert_eq!(geph.satellite, sat(System::Glonass, 3));
    assert_eq!(geph.svh, 4 | (1 << 1));
    assert_eq!(geph.flags, Some(3));
    assert_eq!(geph.dtaun, Some(2.5e-9));
    assert_eq!(geph.sva, Some(7));
    assert_eq!(geph.channel, 5);
    assert_eq!(geph.age, 2);

    let values304 = glonass_values(173250.0, 4.0, 5.0);
    let text304 = [
        header3("3.04"),
        record3("R03", toc, &values304),
        record3("R04", toc, &values304),
    ]
    .concat();
    let nav = parse(&text304).expect("3.04 reads");
    assert_eq!(nav.glonass_ephemerides().len(), 2);
    let geph = &nav.glonass_ephemerides()[0];
    assert_eq!(geph.svh, 4);
    assert_eq!((geph.flags, geph.dtaun, geph.sva), (None, None, None));

    // The other side: the 4 lines of a 3.04 record in a 3.05 file are the first 4 lines of
    // a 5 line record, so the next record is taken as its fifth line. Its first line does
    // not parse as values (the time of the record is not a number): an error with the line.
    let wrong = [header3("3.05"), record3("R03", toc, &values304)].concat();
    assert!(matches!(parse(&wrong), Err(Error::Record { line: 3, .. })));
    // The same 3.05 text in a 3.04 file: the fifth line is read as a record and does not
    // parse (a time is expected at the column 4).
    let wrong = [header3("3.04"), record3("R03", toc, &values305)].concat();
    assert!(matches!(parse(&wrong), Err(Error::Record { line: 7, .. })));
}

// Rule 7, the rounding of the time of clock (C `decode_geph`, `src/rinex.c:1325-1327`):
// `toc=gpst2time(week,floor((tow+450.0)/900.0)*900);`, taken as UTC, and
// `geph->toe=utc2gpst(toc);`, with 18 leap seconds in 2026. 00:07:29 gives tow +449+450 = 899 -> 0,
// so 00:00:00 UTC and 00:00:18 GPST; 00:07:30 gives 900 -> 00:15:00 UTC and 00:15:18 GPST.
// The time of the frame, a time of the week in RINEX 3: `fmod(data[2],86400.0)` (`:1331`):
// 173250 gives 450 s of the day of `toc` (the day is Tuesday, `dow` 2), so 00:07:30 UTC,
// 00:07:48 GPST (`tof`, 1332-1336). `iode` is `(int)(fmod(tow+10800.0,86400.0)/900.0+0.5)`
// (`:1339`) and uses the tow of the file time before the rounding: 173249 s (00:07:29) gives
// (10800 + 173249) mod 86400 = 11249 s, 11249/900 = 12.4989, +0.5 = 12.9989, cast 12; 00:07:30
// gives 11250/900 = 12.5, +0.5 = 13.
#[test]
fn glonass_time_of_clock_is_rounded_to_15_minutes() {
    let values = glonass_values(173250.0, 0.0, 1.0);
    let text = [
        header3("3.04"),
        record3("R03", "2026 10 27 00 07 29", &values),
        record3("R04", "2026 10 27 00 07 30", &values),
    ]
    .concat();
    let nav = parse(&text).expect("file reads");
    let first = nav
        .glonass_ephemerides()
        .iter()
        .find(|g| g.satellite == sat(System::Glonass, 3))
        .unwrap();
    let second = nav
        .glonass_ephemerides()
        .iter()
        .find(|g| g.satellite == sat(System::Glonass, 4))
        .unwrap();
    assert_eq!(first.toe, calendar([2026.0, 10.0, 27.0, 0.0, 0.0, 18.0]));
    assert_eq!(second.toe, calendar([2026.0, 10.0, 27.0, 0.0, 15.0, 18.0]));
    assert_eq!(first.tof, calendar([2026.0, 10.0, 27.0, 0.0, 7.0, 48.0]));
    assert_eq!(second.tof, calendar([2026.0, 10.0, 27.0, 0.0, 7.0, 48.0]));
    assert_eq!(first.iode, 12);
    assert_eq!(second.iode, 13);
}

// The C version test `ver<=2.99` of `decode_geph` (`src/rinex.c:1331`): in a RINEX 2 file the
// third value is a time of the day, from 3.00 on a time of the week. The same value 173250
// (and the same toc, 2026-10-27 00:07:29, Tuesday) gives: RINEX 2.99: tod 173250, so
// 173250 + 2 * 86400 = 346050 s of the week, which is 172801 s after `toc`, more than half
// a day, so `adjday` moves it one day back: 2026-10-28 00:07:30 UTC. RINEX 3.00:
// `fmod(173250, 86400)` = 450, so 2026-10-27 00:07:30 UTC. Both +18 s in GPST.
#[test]
fn glonass_frame_time_rule_changes_at_version_3() {
    let values = glonass_values(173250.0, 0.0, 1.0);
    let text2 = [
        header_glonass2("2.99"),
        record_text(" 3 26 10 27  0  7 29.0", 3, &values),
    ]
    .concat();
    let nav = parse(&text2).expect("2.99 reads");
    assert_eq!(
        nav.glonass_ephemerides()[0].tof,
        calendar([2026.0, 10.0, 28.0, 0.0, 7.0, 48.0])
    );
    let text3 = [
        header3("3.00"),
        record3("R03", "2026 10 27 00 07 29", &values),
    ]
    .concat();
    let nav = parse(&text3).expect("3.00 reads");
    assert_eq!(
        nav.glonass_ephemerides()[0].tof,
        calendar([2026.0, 10.0, 27.0, 0.0, 7.0, 48.0])
    );
}

/// The Kepler record of the stored file G13 (lines 5 to 12) with a new satellite id.
fn g13_record(id: &str) -> String {
    stored_record(5, 8).replacen("G13", id, 1)
}

// Rule 7: unknown satellites. C `readrnxnavb` gives the id `C57` and `R28` the number 0 and
// takes the length of the letter (`src/rinex.c:1425-1430`): `R` the GLONASS length, `C` the
// Kepler length. The record is read over and the next one is read (and not the next
// line). The BeiDou numbers of C are 1 to 50 and the GLONASS ones 1 to 27. A record of an
// SBAS satellite (the letter `S`, 15 values) and of a LEO letter is read over the same way.
#[test]
fn unknown_satellites_are_read_over_and_the_next_record_is_read() {
    let glonass = glonass_values(172800.0, 0.0, 1.0);
    let text = [
        header3("3.04"),
        g13_record("C57"),
        record3("R28", "2026 10 27 00 15 00", &glonass),
        g13_record("L01"),
        record3("S20", "2026 10 27 00 15 00", &glonass[..15]),
        g13_record("G13"),
        record3("R05", "2026 10 27 00 15 00", &glonass),
    ]
    .concat();
    let nav = parse(&text).expect("file reads");
    assert_eq!(nav.ephemerides().len(), 1);
    assert_eq!(nav.ephemerides()[0].satellite, sat(System::Gps, 13));
    assert_eq!(nav.glonass_ephemerides().len(), 1);
    assert_eq!(
        nav.glonass_ephemerides()[0].satellite,
        sat(System::Glonass, 5)
    );

    // A record that is cut off is an error with the line of its first line, also when its
    // satellite is not known.
    let cut = [header3("3.04"), g13_record("C57")].concat();
    let cut: String = cut.lines().take(2 + 5).map(|l| format!("{l}\n")).collect();
    assert!(matches!(parse(&cut), Err(Error::Record { line: 3, .. })));
}

// Rule 7, SBAS. C reads an SBAS record of RINEX 3 (the letter `S`, 15 values, 3 lines after
// the first) into `seph` (`src/rinex.c:1467-1471`); D10: this reader reads it over. The
// file type `H` of RINEX 2 (`readrnxfp`, `src/rinex.c:1669`) has the same records with the
// PRN of 2 digits. Both are followed by a good record.
#[test]
fn sbas_records_are_read_over() {
    let sbas = glonass_values(0.0, 0.0, 0.0);
    let text = [
        header3("3.04"),
        record3("S20", "2026 10 27 00 15 00", &sbas[..15]),
        g13_record("G13"),
    ]
    .concat();
    let nav = parse(&text).expect("file reads");
    assert_eq!(nav.ephemerides().len(), 1);
    assert!(nav.glonass_ephemerides().is_empty());

    let text = [
        version_line("2.10", "H: SBAS NAV DATA"),
        header_line("", "END OF HEADER"),
        record_text("20 26 10 27  0 15  0.0", 3, &sbas[..15]),
        record_text("21 26 10 27  0 15  0.0", 3, &sbas[..15]),
    ]
    .concat();
    let nav = parse(&text).expect("H file reads");
    assert!(nav.ephemerides().is_empty() && nav.glonass_ephemerides().is_empty());
}

// Rule 7: RINEX 2 `N` PRN 95 is the QZSS satellite with the PRN 195 (`93<=prn&&prn<=97`,
// `satno(SYS_QZS,prn+100)`, `src/rinex.c:1441-1442`); `decode_eph` handles QZSS as GPS. The
// PRNs 92 and 98 are not in the extension: `satno(SYS_GPS,prn)` is 0 and the record is read
// over.
#[test]
fn rinex2_prn_95_is_qzss_195() {
    let record = [
        " 3 05  4  2  0  0  0.0 9.673088788990D-05 3.069544618480D-12 0.000000000000D+00\n",
        "    8.300000000000D+01 1.968750000000D+01 5.376652456590D-09 2.471116819930D+00\n",
        "    1.018866896630D-06 6.735791102980D-03 7.564201951030D-06 5.153730749130D+03\n",
        "    5.184000000000D+05-1.005828380580D-07 5.354931929380D-01-6.519258022310D-08\n",
        "    9.274337998890D-01 2.158750000000D+02 6.038989687590D-01-8.278916219240D-09\n",
        "   -1.525063547670D-10 1.000000000000D+00 1.316000000000D+03 0.000000000000D+00\n",
        "    0.000000000000D+00 0.000000000000D+00-4.190951585770D-09 5.950000000000D+02\n",
        "    5.112180000000D+05 1.000000000000D+00\n",
    ];
    let header = [
        version_line("2.10", "N: GPS NAV DATA"),
        header_line("", "END OF HEADER"),
    ]
    .concat();
    let with_prn = |prn: &str| {
        let mut lines: Vec<String> = record.iter().map(|l| l.to_string()).collect();
        lines[0] = lines[0].replacen(" 3", prn, 1);
        [header.clone(), lines.concat()].concat()
    };
    let nav = parse(&with_prn("95")).expect("file reads");
    assert_eq!(nav.ephemerides().len(), 1);
    let eph = &nav.ephemerides()[0];
    assert_eq!(eph.satellite, sat(System::Qzss, 195));
    assert_eq!(eph.satellite.to_string(), "J03");
    assert_eq!(eph.iodc, 595);
    // QZSS: the fit value 1.0 is not 0, so 4 h (`src/rinex.c:1243`).
    assert_eq!(eph.fit, 4.0);
    for prn in ["93", "97"] {
        let nav = parse(&with_prn(prn)).expect("file reads");
        assert_eq!(nav.ephemerides().len(), 1, "PRN {prn}");
    }
    for prn in ["92", "98", "99", "33"] {
        let nav = parse(&with_prn(prn)).expect("file reads");
        assert!(nav.ephemerides().is_empty(), "PRN {prn}");
    }
}

// Rule 7: Galileo `code`, `svh` and the SISA index, by hand from the lines 737 to 744 of the
// stored file (E14, toc 2026 10 27 00 30 00) with `decode_eph` for Galileo
// (`src/rinex.c:1246-1270`): line 4: toes 174600; line 6: code 517 (data[20], I/NAV), week
// 2442; line 7: SISA 3.12 (data[23]), health 130 (data[24]), BGD E5a/E1 -2.793967723846e-9
// (data[25]) and BGD E5b/E1 -3.958120942116e-9 (data[26]: this is a group delay, not an
// IODC); line 8: ttr 175295. `sisa_index(3.12)` = round((3.12-2.0)/0.16)+100 = 107
// (`src/rinex.c:226-241`). The times are Galileo week = GPS week and are not converted.
#[test]
fn galileo_record_has_code_health_sisa_and_group_delays() {
    let nav = stored_nav();
    let eph = kepler_of(
        nav,
        sat(System::Galileo, 14),
        [2026.0, 10.0, 27.0, 0.0, 30.0, 0.0],
    );
    assert!(stored_lines()[736].starts_with("E14 2026 10 27 00 30 00"));
    assert_eq!(eph.iode, 37);
    assert_eq!(eph.iodc, 0);
    assert_eq!(eph.code, 517);
    assert_eq!(eph.flag, 0);
    assert_eq!(eph.svh, 130);
    assert_eq!(eph.sva, 107);
    assert_eq!(eph.week, 2442);
    assert_eq!(eph.toes, 174600.0);
    assert_eq!(eph.fit, 0.0);
    assert_eq!(eph.toe, calendar([2026.0, 10.0, 27.0, 0.0, 30.0, 0.0]));
    assert_eq!(eph.toc, eph.toe);
    assert_eq!(eph.ttr, calendar([2026.0, 10.0, 27.0, 0.0, 41.0, 35.0]));
    assert_eq!(
        eph.group_delay,
        GroupDelay::Galileo {
            e1_e5a: -2.793967723846e-9,
            e1_e5b: -3.958120942116e-9
        }
    );
    // The F/NAV record of the same satellite and time has the code 258 and sorts later.
    let codes: Vec<i32> = nav
        .ephemerides()
        .iter()
        .filter(|e| e.satellite == eph.satellite && e.toe == eph.toe)
        .map(|e| e.code)
        .collect();
    assert_eq!(codes.len(), 2, "{codes:?}");
    assert!(codes.contains(&517) && codes.contains(&258), "{codes:?}");
}

// Rule 7: BeiDou, by hand from the lines 161 to 168 of the stored file (C31, toc 2026 10 27
// 00 00 00 BDT) with `decode_eph` for BeiDou (`src/rinex.c:1271-1287`): data[3] = 1 (AODE),
// toes 172800, week 1086 (BDT week), data[23] URA 2.0 -> index 0, data[24] health 0, TGD1 and
// TGD2 -1.4e-9 (data[25], data[26]), ttr 172818, data[28] AODC 1. `toc`, `toe` and `ttr` are
// 14 s later in GPS time: toc 00:00:14, toe (week 1086, 172800 s of BDT = 2026-10-27 00:00:00
// BDT) 00:00:14 and ttr 172818 s -> 00:00:32 (`bdt2gpst` adds 14 s, 1272, 1277, 1278).
#[test]
fn beidou_times_are_14_s_later_in_gps_time() {
    let nav = stored_nav();
    assert!(stored_lines()[160].starts_with("C31 2026 10 27 00 00 00"));
    let toc = calendar([2026.0, 10.0, 27.0, 0.0, 0.0, 14.0]);
    let eph = nav
        .ephemerides()
        .iter()
        .find(|e| e.satellite == sat(System::BeiDou, 31) && e.toc == toc)
        .expect("C31 record");
    assert_eq!(eph.toe, toc);
    assert_eq!(eph.ttr, calendar([2026.0, 10.0, 27.0, 0.0, 0.0, 32.0]));
    assert_eq!(eph.week, 1086);
    assert_eq!(eph.toes, 172800.0);
    assert_eq!((eph.iode, eph.iodc), (1, 1));
    assert_eq!((eph.sva, eph.svh), (0, 0));
    assert_eq!((eph.code, eph.flag, eph.fit), (0, 0, 0.0));
    assert_eq!(
        eph.group_delay,
        GroupDelay::BeiDou {
            tgd1: -1.4e-9,
            tgd2: -1.4e-9
        }
    );

    // C31 has AODE = AODC = 1 and TGD1 = TGD2, so a swap of the columns data[3] and data[28]
    // or of data[25] and data[26] would not show. The record C09 (lines 17237 to 17244, toc
    // 2026 10 27 16 00 00 BDT) has data[3] = 1 (AODE), data[28] = 9 (AODC), data[25] =
    // -1.04e-8 (TGD1) and data[26] = 2.6e-9 (TGD2): all four differ.
    assert!(stored_lines()[17236].starts_with("C09 2026 10 27 16 00 00"));
    let c09 = kepler_of(
        nav,
        sat(System::BeiDou, 9),
        [2026.0, 10.0, 27.0, 16.0, 0.0, 14.0],
    );
    assert_eq!((c09.iode, c09.iodc), (1, 9));
    assert_eq!(
        c09.group_delay,
        GroupDelay::BeiDou {
            tgd1: -1.04e-8,
            tgd2: 2.6e-9
        }
    );
}

// Rule 7: QZSS and NavIC, by hand from the stored file. J02 (lines 77 to 84, toc 01:00:00):
// data[3] = 193 (IODE), data[20] = 2 (code), week 2442, data[22] = 1 (flag), URA 2.8 ->
// index 1, health data[24] = 1, TGD data[25] = 1.396983861923e-9, IODC data[26] = 961, ttr
// 172818, fit data[28] = 0 -> 2 h (`src/rinex.c:1243`). I10 (lines 125 to 132): IODEC
// data[3] = 0, week 2442, data[20] and data[22] blank -> 0, URA 2.0 -> 0, health 0, TGD
// -3.259629011154e-9, ttr 172824; NavIC has no IODC, code, flag or fit (`src/rinex.c:1288`).
#[test]
fn qzss_and_navic_records_map_their_values() {
    let nav = stored_nav();
    assert!(stored_lines()[76].starts_with("J02 2026 10 27 01 00 00"));
    let j02 = kepler_of(
        nav,
        sat(System::Qzss, 194),
        [2026.0, 10.0, 27.0, 1.0, 0.0, 0.0],
    );
    assert_eq!((j02.iode, j02.iodc, j02.code, j02.flag), (193, 961, 2, 1));
    assert_eq!((j02.sva, j02.svh, j02.week), (1, 1, 2442));
    assert_eq!(j02.fit, 2.0);
    assert_eq!(j02.group_delay, GroupDelay::Tgd(1.396983861923e-9));
    assert_eq!(j02.toe, calendar([2026.0, 10.0, 27.0, 1.0, 0.0, 0.0]));
    assert_eq!(j02.ttr, calendar([2026.0, 10.0, 27.0, 0.0, 0.0, 18.0]));

    assert!(stored_lines()[124].starts_with("I10 2026 10 27 00 00 00"));
    let i10 = kepler_of(
        nav,
        sat(System::Navic, 10),
        [2026.0, 10.0, 27.0, 0.0, 0.0, 0.0],
    );
    assert_eq!((i10.iode, i10.iodc, i10.code, i10.flag), (0, 0, 0, 0));
    assert_eq!((i10.sva, i10.svh, i10.week, i10.fit), (0, 0, 2442, 0.0));
    assert_eq!(i10.group_delay, GroupDelay::Tgd(-3.259629011154e-9));
    assert_eq!(i10.ttr, calendar([2026.0, 10.0, 27.0, 0.0, 0.0, 24.0]));

    // GPS of RINEX 3 (G13, lines 5 to 12): IODC data[26] = 371, fit data[28] = 4, code 1.
    let g13 = kepler_of(
        nav,
        sat(System::Gps, 13),
        [2026.0, 10.0, 27.0, 2.0, 0.0, 0.0],
    );
    assert_eq!((g13.iode, g13.iodc, g13.code, g13.flag), (115, 371, 1, 0));
    assert_eq!((g13.sva, g13.svh, g13.week, g13.fit), (0, 0, 2442, 4.0));
    assert_eq!(g13.group_delay, GroupDelay::Tgd(-8.381903171539e-9));
}

// Rule 7: every column of a Kepler record that a system maps has its own value, so that a swap of
// two columns cannot pass. Text records, one per system, expected values by hand from `decode_eph`
// (`src/rinex.c:1222-1297`, printed before). The stored records have equal values in some pairs
// (J02: flag, URA index and health are 1; C31 and C09: URA index and health are 0; G13: flag, URA
// index and health are 0), so this test checks the pairs that they leave open. The URA index is
// `uraindex(13.0)` = 5: `ura_eph[4]` = 9.65 is below 13.0 and `ura_eph[5]` = 13.65 is not (the
// table `ura_eph` is at `src/rinex.c:141-143`, `uraindex` at `:209-214`). `sisa_index(3.12)` = 107
// (as in the Galileo test). The input is: data[3] 11, data[20] 2, data[22] 1, data[23] 13.0,
// data[24] 4 (QZSS 7, Galileo 99), data[25] 2.5e-9, data[26] 777 (BeiDou and Galileo 3.5e-9),
// data[28] 6 (QZSS 1 -> fit 4, BeiDou AODC 22, NavIC 6). NavIC has data[20], data[22], data[26] and
// data[28] non-zero in the text; C reads none of them (`src/rinex.c:1288-1297`), so code, flag,
// IODC and fit stay 0.
#[test]
fn kepler_columns_have_their_own_value_in_every_system() {
    let toc = "2026 10 27 00 00 00";
    let record = |id: &str, week: f64, edits: &[(usize, f64)]| {
        let mut values = vec![0.0; 31];
        values[10] = 5153.78; // sqrt(A)
        values[11] = 172800.0; // toes
        values[21] = week;
        values[27] = 172818.0; // transmission time
        for (index, value) in edits {
            values[*index] = *value;
        }
        record3(id, toc, &values)
    };
    let text = [
        header3("3.04"),
        // GPS: IODE 11, code 2, flag 1, URA index 5, health 4, TGD, IODC 777, fit 6.
        record(
            "G07",
            2442.0,
            &[
                (3, 11.0),
                (20, 2.0),
                (22, 1.0),
                (23, 13.0),
                (24, 4.0),
                (25, 2.5e-9),
                (26, 777.0),
                (28, 6.0),
            ],
        ),
        // QZSS: the same, health 7 and data[28] = 1 -> fit 4.
        record(
            "J02",
            2442.0,
            &[
                (3, 11.0),
                (20, 2.0),
                (22, 1.0),
                (23, 13.0),
                (24, 7.0),
                (25, 2.5e-9),
                (26, 777.0),
                (28, 1.0),
            ],
        ),
        // Galileo: IODnav 11, data source 2, SISA 3.12 -> 107, health 99, BGD 2.5e-9 and
        // 3.5e-9. Flag and IODC stay 0 although data[22] and [28] are non-zero.
        record(
            "E11",
            2442.0,
            &[
                (3, 11.0),
                (20, 2.0),
                (22, 1.0),
                (23, 3.12),
                (24, 99.0),
                (25, 2.5e-9),
                (26, 3.5e-9),
                (28, 6.0),
            ],
        ),
        // BeiDou: AODE 11, URA index 5, health 4, TGD1 2.5e-9, TGD2 3.5e-9, AODC 22.
        record(
            "C12",
            1086.0,
            &[
                (3, 11.0),
                (20, 2.0),
                (22, 1.0),
                (23, 13.0),
                (24, 4.0),
                (25, 2.5e-9),
                (26, 3.5e-9),
                (28, 22.0),
            ],
        ),
        // NavIC: IODEC 11, URA index 5, health 4, TGD 2.5e-9. Four columns that C ignores
        // are non-zero.
        record(
            "I05",
            2442.0,
            &[
                (3, 11.0),
                (20, 2.0),
                (22, 1.0),
                (23, 13.0),
                (24, 4.0),
                (25, 2.5e-9),
                (26, 777.0),
                (28, 6.0),
            ],
        ),
    ]
    .concat();
    let nav = parse(&text).expect("file reads");
    assert_eq!(nav.ephemerides().len(), 5);
    let find = |satellite: Satellite| {
        nav.ephemerides()
            .iter()
            .find(|e| e.satellite == satellite)
            .unwrap_or_else(|| panic!("no record of {satellite}"))
    };

    let gps = find(sat(System::Gps, 7));
    assert_eq!((gps.iode, gps.iodc, gps.code, gps.flag), (11, 777, 2, 1));
    assert_eq!((gps.sva, gps.svh, gps.fit), (5, 4, 6.0));
    assert_eq!(gps.group_delay, GroupDelay::Tgd(2.5e-9));

    let qzss = find(sat(System::Qzss, 194));
    assert_eq!(
        (qzss.iode, qzss.iodc, qzss.code, qzss.flag),
        (11, 777, 2, 1)
    );
    assert_eq!((qzss.sva, qzss.svh, qzss.fit), (5, 7, 4.0));
    assert_eq!(qzss.group_delay, GroupDelay::Tgd(2.5e-9));

    let galileo = find(sat(System::Galileo, 11));
    assert_eq!((galileo.iode, galileo.iodc, galileo.code), (11, 0, 2));
    assert_eq!((galileo.flag, galileo.sva, galileo.svh), (0, 107, 99));
    assert_eq!(galileo.fit, 0.0);
    assert_eq!(
        galileo.group_delay,
        GroupDelay::Galileo {
            e1_e5a: 2.5e-9,
            e1_e5b: 3.5e-9
        }
    );

    let beidou = find(sat(System::BeiDou, 12));
    assert_eq!((beidou.iode, beidou.iodc), (11, 22));
    assert_eq!((beidou.code, beidou.flag, beidou.fit), (0, 0, 0.0));
    assert_eq!((beidou.sva, beidou.svh), (5, 4));
    assert_eq!(
        beidou.group_delay,
        GroupDelay::BeiDou {
            tgd1: 2.5e-9,
            tgd2: 3.5e-9
        }
    );

    let navic = find(sat(System::Navic, 5));
    assert_eq!(navic.iode, 11);
    assert_eq!(
        (navic.iodc, navic.code, navic.flag, navic.fit),
        (0, 0, 0, 0.0)
    );
    assert_eq!((navic.sva, navic.svh), (5, 4));
    assert_eq!(navic.group_delay, GroupDelay::Tgd(2.5e-9));
}

// Rule 7: every column of a GLONASS record has its own value (the stored record R22 has
// equal values in the acceleration y and z, in health and in age). C `decode_geph`
// (`src/rinex.c:1341-1350`): taun = -data[0], gamn = data[1], x, y, z = data[3], [7], [11],
// velocity data[4], [8], [12], acceleration data[5], [9], [13], each times 1e3, svh =
// data[6], channel = data[10], age = data[14]. Input: -1.5e-4, 3.0e-12, frame time,
// x 1.1e4, 1.2, 1.3e-9, health 3, y 2.2e4, 2.3, 2.4e-9, channel 7, z 3.3e4, 3.4, 3.5e-9,
// age 9.
#[test]
fn glonass_columns_have_their_own_value() {
    let values = [
        -1.5e-4, 3.0e-12, 173250.0, 1.1e4, 1.2, 1.3e-9, 3.0, 2.2e4, 2.3, 2.4e-9, 7.0, 3.3e4, 3.4,
        3.5e-9, 9.0,
    ];
    let text = [
        header3("3.04"),
        record3("R05", "2026 10 27 00 15 00", &values),
    ]
    .concat();
    let nav = parse(&text).expect("file reads");
    let geph = &nav.glonass_ephemerides()[0];
    assert_eq!(geph.satellite, sat(System::Glonass, 5));
    assert_eq!(geph.position, [1.1e4 * 1e3, 2.2e4 * 1e3, 3.3e4 * 1e3]);
    assert_eq!(geph.velocity, [1.2 * 1e3, 2.3 * 1e3, 3.4 * 1e3]);
    assert_eq!(
        geph.acceleration,
        [1.3e-9 * 1e3, 2.4e-9 * 1e3, 3.5e-9 * 1e3]
    );
    assert_eq!((geph.taun, geph.gamn), (1.5e-4, 3.0e-12));
    assert_eq!((geph.svh, geph.channel, geph.age), (3, 7, 9));
}

// Rule 7: two files (a RINEX 2 `N` file with GPS and a RINEX 2 `G` file with GLONASS) give
// the records of both after `Navigation::merge`, in the order of the files as C reads them.
#[test]
fn two_files_are_merged() {
    let gps = std::fs::read_to_string(testdata("rinex").join("07590920.05n")).unwrap();
    let nav_gps = parse(&gps).expect("GPS file");
    let nav_glo = read_nav_file(testdata("rinex").join("brdc0910.09g")).expect("GLONASS file");
    assert_eq!(nav_gps.ephemerides().len(), 162);
    assert_eq!(nav_glo.glonass_ephemerides().len(), 912);
    let mut merged = nav_gps.clone();
    merged.merge(nav_glo.clone());
    assert_eq!(merged.ephemerides(), nav_gps.ephemerides());
    assert_eq!(merged.glonass_ephemerides(), nav_glo.glonass_ephemerides());
    assert_eq!(merged.klobuchar(), nav_gps.klobuchar());
}

// The versions on each side of every C test of the navigation reader: `ver>=3.0`
// (`src/rinex.c:1421`, `:1425`), `ver >= 3.05` (`:1414`, `:1352`), `ver<=2.99` (`:1331`; the
// `ver >= 3.04` of `readrnxh`, `:675`, decides only where the clock file type is read).
// A version between 2.99 and 3.00 is an error (D9: C would read the RINEX 2 layout with the
// RINEX 3 time rule), and so are RINEX 4 and a version below 2.00.
#[test]
fn versions_on_each_side_of_the_c_tests() {
    let glonass = glonass_values(172800.0, 0.0, 1.0);
    // 2.99: RINEX 2 layout, GPS PRN in 2 digits.
    let gps2 = |version: &str| {
        let text = [
            version_line(version, "N: GPS NAV DATA"),
            header_line("", "END OF HEADER"),
            stored_record_of_gps2(),
        ]
        .concat();
        parse(&text)
    };
    assert_eq!(gps2("2.99").expect("2.99").ephemerides().len(), 1);
    // 3.00 with the RINEX 3 layout reads; so do 3.001 and 3.05.
    for version in ["3.00", "3.001", "3.05"] {
        let text = [header3(version), g13_record("G13")].concat();
        assert_eq!(parse(&text).expect(version).ephemerides().len(), 1);
    }
    // The gap, RINEX 4, and a version below 2.00.
    for version in ["2.995", "2.991", "3.051", "3.06", "4.00", "1.99"] {
        let text = [header3(version), g13_record("G13")].concat();
        match parse(&text) {
            Err(Error::UnsupportedVersion { version: got }) => {
                assert_eq!(got, version.parse::<f64>().unwrap(), "{version}");
            }
            other => panic!("{version}: {other:?}"),
        }
    }
    // 3.04 and 3.05 read GLONASS records of their own length (see the other test).
    for version in ["3.04", "3.05"] {
        let values = if version == "3.05" {
            let mut values = glonass.clone();
            values.extend([0.0, 0.0, 0.0, 0.0]);
            values
        } else {
            glonass.clone()
        };
        let text = [
            header3(version),
            record3("R03", "2026 10 27 00 15 00", &values),
        ]
        .concat();
        assert_eq!(
            parse(&text).expect(version).glonass_ephemerides().len(),
            1,
            "{version}"
        );
    }
}

/// The RINEX 2 record G03 of the S2 test (lines 21 to 28 of `07590920.05n`).
fn stored_record_of_gps2() -> String {
    let text = std::fs::read_to_string(testdata("rinex").join("07590920.05n")).unwrap();
    text.lines()
        .skip(20)
        .take(8)
        .map(|line| format!("{line}\n"))
        .collect()
}

// File types of C `readrnxh` and `readrnxfp` (`src/rinex.c:720-727` and `:1667-1671`): the
// letters N, G, H, J and L are read; any other letter is `WrongFileType`. The letter `L`
// (Galileo extension) and `J` (QZSS extension) of RINEX 2 have a satellite id in the record.
// The letter `M` in the system column of an `N` file of RINEX 2 reads every record and keeps
// none (`mask&sys` is 0, `src/rinex.c:1473`).
#[test]
fn file_types_and_the_system_letter() {
    let header = |version: &str, kind: &str| {
        [
            version_line(version, kind),
            header_line("", "END OF HEADER"),
        ]
        .concat()
    };
    let gps = stored_record_of_gps2();
    // The files of type J and L have the id of 3 characters at column 0 and the time of clock
    // from column 4 (`sp=4`, `src/rinex.c:1421-1424`): the record of the S2 test with the id.
    let with_id = |kind: &str, id: &str| {
        // The values start one column later than in a record with the PRN.
        let body: String = gps
            .lines()
            .enumerate()
            .map(|(index, line)| {
                if index == 0 {
                    format!("{}\n", line.replacen(" 3 ", &format!("{id} "), 1))
                } else {
                    format!(" {line}\n")
                }
            })
            .collect();
        [header("2.11", kind), body].concat()
    };
    let nav = parse(&with_id("J: QZSS NAV DATA", "J02")).expect("J file");
    assert_eq!(nav.ephemerides().len(), 1);
    assert_eq!(nav.ephemerides()[0].satellite, sat(System::Qzss, 194));
    let nav = parse(&with_id("L: GALILEO NAV DATA", "E05")).expect("L file");
    assert_eq!(nav.ephemerides().len(), 1);
    assert_eq!(nav.ephemerides()[0].satellite, sat(System::Galileo, 5));
    for kind in ["O: OBS DATA", "M: MIXED", "X", "C: CLOCK"] {
        let text = header("2.11", kind);
        assert!(
            matches!(parse(&text), Err(Error::WrongFileType { .. })),
            "{kind}"
        );
    }
    // A RINEX 2 `N` file with the system letter E or J has the satellite id as well:
    // `ver>=3.0||sys==SYS_GAL||sys==SYS_QZS` (`src/rinex.c:1421`) is true for these letters.
    for (letter, id, expected) in [
        ("E", "E05", sat(System::Galileo, 5)),
        ("J", "J02", sat(System::Qzss, 194)),
    ] {
        let nav = parse(&with_id(&format!("N: GPS NAV DATA     {letter}"), id)).expect("N file");
        assert_eq!(nav.ephemerides().len(), 1, "letter {letter}");
        assert_eq!(nav.ephemerides()[0].satellite, expected, "letter {letter}");
    }
    // A RINEX 2 `N` file with the system letter S (SBAS) has the PRN and records of 15
    // values. The PRN is 20: C `satno(SYS_SBS,prn+100)` (`src/rinex.c:1436`) gives SBAS 120,
    // which is valid (`MINPRNSBS` is 120, `src/rtklib.h:244`), so C keeps the record in
    // `seph` (`src/rinex.c:1467-1471`) and this reader keeps none (D10). With the PRN 1 C
    // would drop it too (`satno` gives 0 and `decode_seph` returns 0, `src/rinex.c:1375`),
    // and the case would not show D10. The same holds for `S20` and the PRNs 20 and 21 of
    // the `H` file in `sbas_records_are_read_over`: all three are valid SBAS satellites
    // in C, so those cases show D10. No error follows.
    let sbas = record_text(
        "20 05  4  2  0  0  0.0",
        3,
        &glonass_values(900.0, 0.0, 1.0),
    );
    let text = [header("2.11", "N: SBAS NAV DATA    S"), sbas].concat();
    let nav = parse(&text).expect("SBAS file reads");
    assert!(nav.ephemerides().is_empty() && nav.glonass_ephemerides().is_empty());
    // RINEX 2 N file with the system letter M: records are read and not kept.
    let mixed = [header("2.11", "N: GPS NAV DATA     M"), gps.clone()].concat();
    let nav = parse(&mixed).expect("file reads");
    assert!(nav.ephemerides().is_empty());
    // The letter G, blank and an unknown letter keep GPS records.
    for letter in [" ", "G", "X"] {
        let text = [
            header("2.11", &format!("N: GPS NAV DATA     {letter}")),
            gps.clone(),
        ]
        .concat();
        assert_eq!(parse(&text).expect("file reads").ephemerides().len(), 1);
    }
}

// K5, the wide side: `Satellite::from_str` skips blanks before the system letter, C does
// not. The id ` G5` of a RINEX 3 record is G05 here. In C `satid2no` runs `sscanf(id,
// "%c%d",&code,&prn)` (`src/rtkcmn.c:487`): `%c` reads the blank, `%d` fails on `G`, so it
// returns 0 and the record is dropped. The record length comes from the first character of
// the id (`src/rinex.c:1428`): a blank selects `SYS_GPS`, so C reads 31 values for ` R5`
// too, while this reader reads the GLONASS length of R05.
#[test]
fn blank_before_the_system_letter_is_read_here_and_dropped_in_c() {
    let gps = [header3("3.04"), g13_record(" G5")].concat();
    let nav = parse(&gps).expect("file reads");
    assert_eq!(nav.ephemerides().len(), 1);
    assert_eq!(nav.ephemerides()[0].satellite, sat(System::Gps, 5));
    let toc = "2026 10 27 00 15 00";
    let glonass = [
        header3("3.04"),
        record3(" R5", toc, &glonass_values(173250.0, 0.0, 5.0)),
    ]
    .concat();
    let nav = parse(&glonass).expect("file reads");
    assert_eq!(nav.glonass_ephemerides().len(), 1);
    assert_eq!(
        nav.glonass_ephemerides()[0].satellite,
        sat(System::Glonass, 5)
    );
}

// Bad input never panics (R6): short lines, values that do not parse, a record cut off at
// the end of the file, an unknown satellite, huge values in the fields that must fit an
// integer, a GLONASS channel outside the range. K7: an error with the line number.
#[test]
fn bad_input_gives_errors_and_never_panics() {
    let header = header3("3.04");
    // A record cut after every line, and inside lines: an error or a result, no panic.
    let record = stored_record(5, 8);
    for end in 0..=record.len() {
        if let Some(cut) = record.get(..end) {
            let _ = parse(&[header.clone(), cut.to_string()].concat());
        }
    }
    // A cut record gives the error with the line of its first line.
    let cut = record
        .lines()
        .take(5)
        .map(|l| format!("{l}\n"))
        .collect::<String>();
    assert!(matches!(
        parse(&[header.clone(), cut].concat()),
        Err(Error::Record { line: 3, .. })
    ));
    // A value that does not parse: the line of the value (the 2nd value line is the line 4).
    let bad = record.replacen("2.990625000000E+01", "2.9906250000xE+01", 1);
    assert!(matches!(
        parse(&[header.clone(), bad].concat()),
        Err(Error::Record { line: 4, .. })
    ));
    // NaN and huge values in the integer fields: week (data[21], line 7 of the file lines),
    // IODC (data[26] of GPS), health.
    let week_line = 5;
    let make = |index: usize, from: &str, to: &str| {
        let mut lines: Vec<String> = record.lines().map(str::to_string).collect();
        lines[index] = lines[index].replacen(from, to, 1);
        [header.clone(), lines.join("\n"), "\n".to_string()].concat()
    };
    let huge = "1.000000000000E+30";
    let result = parse(&make(week_line, "2.442000000000E+03", huge));
    assert!(
        matches!(result, Err(Error::Record { line: 8, .. })),
        "{result:?}"
    );
    for nan in ["NaN", "nan", "inf"] {
        let result = parse(&make(
            week_line,
            "2.442000000000E+03",
            &format!("{nan:>19}"),
        ));
        assert!(
            matches!(result, Err(Error::Record { .. })),
            "{nan}: {result:?}"
        );
    }
    // A negative health.
    let health = make(
        6,
        "2.000000000000E+00 0.000000000000E+00",
        "2.000000000000E+00-1.000000000000E+00",
    );
    assert!(matches!(parse(&health), Err(Error::Record { line: 9, .. })));
    // GLONASS: a huge channel is an error, a channel outside -7 to 13 is kept (C only traces,
    // `src/rinex.c:1361-1363`).
    let toc = "2026 10 27 00 15 00";
    let huge_channel = [
        header.clone(),
        record3("R03", toc, &glonass_values(172800.0, 0.0, 1.0e30)),
    ]
    .concat();
    assert!(matches!(
        parse(&huge_channel),
        Err(Error::Record { line: 5, .. })
    ));
    let far_channel = [
        header.clone(),
        record3("R03", toc, &glonass_values(172800.0, 0.0, 99.0)),
    ]
    .concat();
    assert_eq!(
        parse(&far_channel).unwrap().glonass_ephemerides()[0].channel,
        99
    );
    // A huge time of the frame of a RINEX 2 record is an error with its line.
    let huge_tod = [
        header_glonass2("2.01"),
        record_text(
            " 3 26 10 27  0 15  0.0",
            3,
            &glonass_values(1.0e30, 0.0, 1.0),
        ),
    ]
    .concat();
    assert!(matches!(
        parse(&huge_tod),
        Err(Error::Record { line: 3, .. })
    ));
    // A negative health of GLONASS.
    let negative = [
        header.clone(),
        record3("R03", toc, &glonass_values(172800.0, -1.0, 1.0)),
    ]
    .concat();
    assert!(matches!(
        parse(&negative),
        Err(Error::Record { line: 4, .. })
    ));
    // Short lines and lines that are not UTF-8.
    let short = [
        header.clone(),
        "G13\n".to_string(),
        "G13 2026 10 27\n".to_string(),
    ]
    .concat();
    let _ = parse(&short);
    let mut bytes = header.clone().into_bytes();
    bytes.extend_from_slice(b"G13 \xff\xfe 10 27 00 00 00\n");
    assert!(read_nav(&bytes[..]).is_err());
    // An id that is not a satellite, bytes that are not UTF-8 in the id.
    let mut bytes = header.into_bytes();
    bytes.extend_from_slice(b"\xff\xfe\xfd 2026 10 27 00 00 00");
    let _ = read_nav(&bytes[..]);
}

// Never panics: the stored file cut at many places (every line of the first 120 lines and
// bytes inside lines).
#[test]
fn stored_file_cut_never_panics() {
    let text = stored_text();
    let lines: Vec<&str> = text.lines().take(120).collect();
    for count in 0..=lines.len() {
        let cut: String = lines[..count].iter().map(|l| format!("{l}\n")).collect();
        let _ = parse(&cut);
    }
    let head: String = lines.iter().map(|l| format!("{l}\n")).collect();
    for end in (0..head.len()).step_by(7) {
        let _ = read_nav(&head.as_bytes()[..end]);
    }
}
