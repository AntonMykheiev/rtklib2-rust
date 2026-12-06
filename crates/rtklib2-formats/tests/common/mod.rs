//! Shared helpers of the tests of `rtklib2-formats`: the path of the test data, the
//! parser of the stored extract of the C trace, and the parser and the comparison of
//! the solution lines of the stored `.pos` file.
//!
//! The format of the extract is owned by `testdata/reference/commands.txt` (the
//! section "Run spp_gps_0759_trace", "Kept line kinds"). This file is the one parser
//! of it; tests of other tasks use it and extend it.

// Each test crate uses a part of this module.
#![allow(dead_code)]

use rtklib2_core::consts::RE_WGS84;
use rtklib2_core::coord::ecef_to_geodetic;
use rtklib2_core::spp::Solution;
use std::path::PathBuf;

/// The path of a file in the folder `testdata/` of the workspace root.
pub fn testdata(relative: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("..")
        .join("..")
        .join("testdata")
        .join(relative)
}

/// One line `4 satposs: ...`: the pseudorange and the satellite data of one satellite.
#[derive(Clone, Debug, PartialEq)]
pub struct TraceSat {
    /// Satellite number of RTKLIB (for GPS the PRN).
    pub sat: u8,
    /// Fraction of the second of the signal transmission time (s).
    pub time: f64,
    /// Satellite clock correction (s).
    pub dt: f64,
    /// First non-zero pseudorange of the satellite (m).
    pub pr: f64,
    /// Satellite position in ECEF (m).
    pub rs: [f64; 3],
    /// Satellite clock bias with relativity (ns).
    pub dts: f64,
    /// Variance of the satellite position and clock (m2).
    pub var: f64,
}

/// One block: the line `3 satposs : ...` and the satellite lines after it.
#[derive(Clone, Debug, PartialEq)]
pub struct TraceEpoch {
    /// Time of the first observation of the epoch, `yyyy/mm/dd hh:mm:ss.sss`.
    pub teph: String,
    /// Number of satellite records of the epoch.
    pub n: usize,
    /// Ephemeris option (0 is broadcast).
    pub ephopt: i32,
    /// The satellite lines, in the order of the file.
    pub satellites: Vec<TraceSat>,
}

/// One line `2 hh:mm:ss.ss: point pos error (gdop error nv=.. gdop=..)`.
#[derive(Clone, Debug, PartialEq)]
pub struct TracePointError {
    /// Index in `epochs` of the block that stands before the line.
    pub after_epoch: usize,
    /// Time of the solution, `hh:mm:ss.ss`.
    pub time: String,
    /// Number of rows of the least squares system.
    pub nv: usize,
    /// GDOP.
    pub gdop: f64,
}

/// The whole extract.
#[derive(Clone, Debug, PartialEq)]
pub struct TraceExtract {
    /// `nobs` of the line `4 readrnxobs`: satellite records of the whole file.
    pub nobs: usize,
    /// `stat` of the line `4 readrnxobs`.
    pub stat: i32,
    /// `n` of the line `4 uniqeph`.
    pub uniqeph: usize,
    /// The blocks, one per epoch.
    pub epochs: Vec<TraceEpoch>,
    /// The lines `2 ...: point pos error`.
    pub point_errors: Vec<TracePointError>,
}

/// The text after `key` up to the next blank (or the end of the line).
fn value_after<'a>(line: &'a str, key: &str) -> &'a str {
    let rest = line
        .split_once(key)
        .unwrap_or_else(|| panic!("no {key:?} in {line:?}"))
        .1
        .trim_start();
    rest.split_whitespace().next().unwrap_or("")
}

fn number<T: std::str::FromStr>(text: &str) -> T {
    text.trim()
        .parse()
        .unwrap_or_else(|_| panic!("not a number: {text:?}"))
}

fn parse_sat(line: &str) -> TraceSat {
    // 4 satposs: 3,time=0.917287160 dt=0.000096731 pr=24767686.375 rs=-24595184.341 -10320589.582   1244218.674 dts=   96721.355 var=  5.760
    let sat = line
        .strip_prefix("4 satposs:")
        .and_then(|rest| rest.split_once(','))
        .unwrap_or_else(|| panic!("bad satellite line {line:?}"))
        .0;
    let (_, after_rs) = line.split_once(" rs=").expect("rs=");
    let (rs_text, after_dts) = after_rs.split_once(" dts=").expect("dts=");
    let (dts_text, var_text) = after_dts.split_once(" var=").expect("var=");
    let rs: Vec<f64> = rs_text.split_whitespace().map(number).collect();
    TraceSat {
        sat: number(sat),
        time: number(value_after(line, ",time=")),
        dt: number(value_after(line, " dt=")),
        pr: number(value_after(line, " pr=")),
        rs: [rs[0], rs[1], rs[2]],
        dts: number(dts_text),
        var: number(var_text),
    }
}

fn parse_point_error(line: &str, after_epoch: usize) -> TracePointError {
    // 2 00:57:30.00: point pos error (gdop error nv=10 gdop=31.7)
    let (time, message) = split_point_error(line);
    let PointErrorMessage::GdopError { nv, gdop } = parse_point_error_message(message) else {
        panic!("not a gdop error: {line:?}");
    };
    TracePointError {
        after_epoch,
        time: time.to_string(),
        nv,
        gdop,
    }
}

/// The time text and the message of a line `2 hh:mm:ss.ss: point pos error (<message>)`.
fn split_point_error(line: &str) -> (&str, &str) {
    let rest = line.strip_prefix("2 ").expect("level 2");
    let (time, message) = rest
        .split_once(": point pos error (")
        .unwrap_or_else(|| panic!("no point pos error in {line:?}"));
    (time, message.trim_end().trim_end_matches(')'))
}

/// Parses the text of the extract (`testdata/reference/spp_gps_0759_trace.txt`).
pub fn parse_trace_extract(text: &str) -> TraceExtract {
    let mut nobs = None;
    let mut stat = None;
    let mut uniqeph = None;
    let mut epochs: Vec<TraceEpoch> = Vec::new();
    let mut point_errors = Vec::new();
    for line in text.lines() {
        if line.starts_with("4 readrnxobs:") {
            nobs = Some(number(value_after(line, "nobs=")));
            stat = Some(number(value_after(line, "stat=")));
        } else if line.starts_with("4 uniqeph:") {
            uniqeph = Some(number(value_after(line, "n=")));
        } else if line.starts_with("3 satposs :") {
            epochs.push(TraceEpoch {
                // The time text has a blank inside: "yyyy/mm/dd hh:mm:ss.sss".
                teph: line
                    .split_once("teph=")
                    .and_then(|(_, rest)| rest.split_once(" n="))
                    .expect("teph")
                    .0
                    .to_string(),
                n: number(value_after(line, " n=")),
                ephopt: number(value_after(line, "ephopt=")),
                satellites: Vec::new(),
            });
        } else if line.starts_with("4 satposs:") {
            epochs
                .last_mut()
                .expect("a satellite line before a block line")
                .satellites
                .push(parse_sat(line));
        } else if line.starts_with("2 ") {
            point_errors.push(parse_point_error(line, epochs.len().saturating_sub(1)));
        } else {
            panic!("unknown line in the trace extract: {line:?}");
        }
    }
    TraceExtract {
        nobs: nobs.expect("readrnxobs line"),
        stat: stat.expect("stat"),
        uniqeph: uniqeph.expect("uniqeph line"),
        epochs,
        point_errors,
    }
}

/// Reads `testdata/reference/spp_gps_0759_trace.txt` and parses it.
pub fn read_trace_extract() -> TraceExtract {
    let path = testdata("reference").join("spp_gps_0759_trace.txt");
    let text = std::fs::read_to_string(&path)
        .unwrap_or_else(|error| panic!("cannot read {}: {error}", path.display()));
    parse_trace_extract(&text)
}

/// One solution line of a `.pos` file in the default format of `rnx2rtkp` (latitude,
/// longitude, height): the 15 columns of `outsols` and `outpos`
/// (`src/solution.c:1725` and `:1234`).
#[derive(Clone, Debug, PartialEq)]
pub struct PosLine {
    /// GPS week.
    pub week: i32,
    /// Time of week (s), 3 decimals.
    pub tow: f64,
    /// Latitude (deg), 9 decimals.
    pub latitude: f64,
    /// Longitude (deg), 9 decimals.
    pub longitude: f64,
    /// Ellipsoidal height (m), 4 decimals.
    pub height: f64,
    /// Solution status Q.
    pub q: u8,
    /// Number of satellites.
    pub ns: usize,
    /// Standard deviation of north (m).
    pub sdn: f64,
    /// Standard deviation of east (m).
    pub sde: f64,
    /// Standard deviation of up (m).
    pub sdu: f64,
    /// Signed root of the north-east covariance (m).
    pub sdne: f64,
    /// Signed root of the east-up covariance (m).
    pub sdeu: f64,
    /// Signed root of the up-north covariance (m).
    pub sdun: f64,
    /// Age of the differential correction (s).
    pub age: f64,
    /// Ratio of the ambiguity test.
    pub ratio: f64,
}

/// Number of columns of a solution line.
const POS_COLUMNS: usize = 15;

/// The names of the 15 columns of a solution line, in the order of the line.
pub const POS_COLUMN_NAMES: [&str; POS_COLUMNS] = [
    "week",
    "tow",
    "latitude",
    "longitude",
    "height",
    "Q",
    "ns",
    "sdn",
    "sde",
    "sdu",
    "sdne",
    "sdeu",
    "sdun",
    "age",
    "ratio",
];

/// The columns of the six standard deviations (`sdn` to `sdun`) in a solution line.
pub const POS_DEVIATION_COLUMNS: std::ops::Range<usize> = 7..13;

/// Bound of a standard deviation (m): the `.pos` file prints 4 decimals (one print step
/// is 0.0001 m); the margin covers the `float` storage of C (K10). `untested`.
pub const DEVIATION_BOUND: f64 = 0.0001 + 1e-9;

/// The 15 whitespace separated fields of a solution line, as text.
pub fn split_pos_fields(line: &str) -> Vec<&str> {
    let fields: Vec<&str> = line.split_whitespace().collect();
    assert_eq!(fields.len(), POS_COLUMNS, "not 15 columns: {line:?}");
    fields
}

/// One field that has another text in two solution lines.
#[derive(Clone, Debug, PartialEq)]
pub struct PosFieldDifference {
    /// Index of the column, 0 to 14 (see `POS_COLUMN_NAMES`).
    pub column: usize,
    /// The text of the first line.
    pub first: String,
    /// The text of the second line.
    pub second: String,
}

/// Compares two solution lines field by field as text and returns the fields that
/// differ. The widths of the fields are not compared, only the text of each field.
pub fn pos_field_differences(first: &str, second: &str) -> Vec<PosFieldDifference> {
    split_pos_fields(first)
        .into_iter()
        .zip(split_pos_fields(second))
        .enumerate()
        .filter(|(_, (a, b))| a != b)
        .map(|(column, (a, b))| PosFieldDifference {
            column,
            first: a.to_string(),
            second: b.to_string(),
        })
        .collect()
}

fn parse_pos_line(line: &str) -> PosLine {
    let fields = split_pos_fields(line);
    PosLine {
        week: number(fields[0]),
        tow: number(fields[1]),
        latitude: number(fields[2]),
        longitude: number(fields[3]),
        height: number(fields[4]),
        q: number(fields[5]),
        ns: number(fields[6]),
        sdn: number(fields[7]),
        sde: number(fields[8]),
        sdu: number(fields[9]),
        sdne: number(fields[10]),
        sdeu: number(fields[11]),
        sdun: number(fields[12]),
        age: number(fields[13]),
        ratio: number(fields[14]),
    }
}

/// Parses the solution lines of a `.pos` text: lines that start with `%` are skipped;
/// a line end of CR LF is accepted.
pub fn parse_pos_lines(text: &str) -> Vec<PosLine> {
    text.lines()
        .map(|line| line.trim_end_matches('\r'))
        .filter(|line| !line.starts_with('%') && !line.trim().is_empty())
        .map(parse_pos_line)
        .collect()
}

/// Reads `testdata/reference/spp_gps_0759.pos` and parses its solution lines.
pub fn read_pos_lines() -> Vec<PosLine> {
    let path = testdata("reference").join("spp_gps_0759.pos");
    let text = std::fs::read_to_string(&path)
        .unwrap_or_else(|error| panic!("cannot read {}: {error}", path.display()));
    parse_pos_lines(&text)
}

/// The differences between a solution and a line of a `.pos` file. A value is an
/// absolute difference.
#[derive(Clone, Debug, PartialEq)]
pub struct PosDifference {
    /// The weeks are equal.
    pub same_week: bool,
    /// Time of week (s).
    pub time: f64,
    /// North, east and up position (m), in the local frame of the line.
    pub position: [f64; 3],
    /// The Q of the solution equals the Q of the line.
    pub same_q: bool,
    /// The number of satellites equals `ns` of the line.
    pub same_satellites: bool,
    /// The six standard deviations, in the order of the columns `sdn` to `sdun` (m).
    pub deviations: [f64; 6],
    /// `age` and `ratio` of the solution are `None` and the line prints 0.
    pub age_ratio_none: bool,
}

/// Compares a solution with a line of the `.pos` file. The position difference is
/// in local metres: `dN = dlat * RE_WGS84`, `dE = dlon * RE_WGS84 * cos(lat)` and
/// `dU = dh`, at the latitude of the line.
pub fn compare_pos_line(solution: &Solution, line: &PosLine) -> PosDifference {
    let (week, tow) = solution.time.to_gps_week();
    let pos = ecef_to_geodetic(&solution.position);
    let lat = line.latitude.to_radians();
    let d = solution.enu_deviations();
    let wanted = [
        line.sdn, line.sde, line.sdu, line.sdne, line.sdeu, line.sdun,
    ];
    let got = [d.north, d.east, d.up, d.north_east, d.east_up, d.up_north];
    let mut deviations = [0.0; 6];
    for (out, (a, b)) in deviations.iter_mut().zip(got.iter().zip(&wanted)) {
        *out = (a - b).abs();
    }
    PosDifference {
        same_week: week == line.week,
        time: (tow - line.tow).abs(),
        position: [
            ((pos[0] - lat) * RE_WGS84).abs(),
            ((pos[1] - line.longitude.to_radians()) * RE_WGS84 * lat.cos()).abs(),
            (pos[2] - line.height).abs(),
        ],
        same_q: solution.status.q() == line.q,
        same_satellites: solution.satellites == line.ns,
        deviations,
        age_ratio_none: solution.age.is_none()
            && solution.ratio.is_none()
            && line.age == 0.0
            && line.ratio == 0.0,
    }
}

// Helpers of the multi-system data set STR1 (task RR-52). The format of the extract
// `testdata/reference/spp_multi_str1_trace.txt` is the one of `parse_trace_extract` and
// the extra line `4 uniqgeph: ng=`; see `testdata/reference/commands.txt`, section 9.

/// First C satellite number of each system, minus one: the number of the satellite with
/// the PRN `MINPRN` of the system is this value plus one (R17 of the task RR-50;
/// `satno`, `src/rtkcmn.c:398-430`).
const C_NUMBER_GLONASS_BASE: u8 = 32;
const C_NUMBER_GALILEO_BASE: u8 = 59;
const C_NUMBER_QZSS_BASE: u8 = 95;
const C_NUMBER_BEIDOU_BASE: u8 = 105;
const C_NUMBER_NAVIC_BASE: u8 = 155;
/// The number of an SBAS satellite is its PRN plus this value (R17).
const C_NUMBER_SBAS_OFFSET: u8 = 50;
/// The C number of the last NavIC satellite (`NSATGPS` ... `NSATIRN` summed, R17).
const C_NUMBER_LAST_NAVIC: u8 = 169;
/// The PRN that the library gives to the first QZSS satellite (`MINPRNQZS`, 193).
const QZSS_PRN_BASE: u8 = 192;

/// The satellite of a C satellite number (the number in the lines `4 satposs`), or
/// `None` for a number without a satellite. The numbers follow R17: GPS PRN; GLONASS 32
/// plus slot; Galileo 59 plus PRN; QZSS 95 plus the number of `Jnn` (J01 is 96); BeiDou
/// 105 plus PRN; NavIC 155 plus PRN; SBAS PRN minus 50.
pub fn satellite_of_c_number(number: u8) -> Option<rtklib2_core::sat::Satellite> {
    use rtklib2_core::sat::{Satellite, System};
    let (system, prn) = match number {
        0 => return None,
        1..=32 => (System::Gps, number),
        33..=59 => (System::Glonass, number - C_NUMBER_GLONASS_BASE),
        60..=95 => (System::Galileo, number - C_NUMBER_GALILEO_BASE),
        96..=105 => (System::Qzss, QZSS_PRN_BASE + (number - C_NUMBER_QZSS_BASE)),
        106..=155 => (System::BeiDou, number - C_NUMBER_BEIDOU_BASE),
        156..=C_NUMBER_LAST_NAVIC => (System::Navic, number - C_NUMBER_NAVIC_BASE),
        _ => (System::Sbas, number.checked_sub(C_NUMBER_SBAS_OFFSET)?),
    };
    Satellite::new(system, prn).ok()
}

/// The extract of the trace of a multi-system run: the lines of `TraceExtract` and the
/// number `ng` of the line `4 uniqgeph`.
#[derive(Clone, Debug, PartialEq)]
pub struct MultiTraceExtract {
    /// The lines that `parse_trace_extract` reads.
    pub extract: TraceExtract,
    /// `ng` of the line `4 uniqgeph`.
    pub uniqgeph: usize,
}

/// Parses the text of `testdata/reference/spp_multi_str1_trace.txt`.
pub fn parse_multi_trace_extract(text: &str) -> MultiTraceExtract {
    let mut uniqgeph = None;
    let mut rest = String::new();
    for line in text.lines() {
        if line.starts_with("4 uniqgeph:") {
            uniqgeph = Some(uniqgeph_of_line(line));
        } else {
            rest.push_str(line);
            rest.push('\n');
        }
    }
    MultiTraceExtract {
        extract: parse_trace_extract(&rest),
        uniqgeph: uniqgeph.expect("uniqgeph line"),
    }
}

/// Reads `testdata/reference/spp_multi_str1_trace.txt` and parses it.
pub fn read_multi_trace_extract() -> MultiTraceExtract {
    let path = testdata("reference").join("spp_multi_str1_trace.txt");
    let text = std::fs::read_to_string(&path)
        .unwrap_or_else(|error| panic!("cannot read {}: {error}", path.display()));
    parse_multi_trace_extract(&text)
}

/// Name of the environment variable with the absolute path of the local test data
/// folder (rule "Local data (Q3)" of the GUI epic).
pub const LOCAL_TESTDATA_VARIABLE: &str = "RTKLIB2_LOCAL_TESTDATA";

/// The folder of the local test data, from the value of the variable
/// `RTKLIB2_LOCAL_TESTDATA`. Panics when the value is missing or is not a folder.
///
/// Receiver logs and the C output made from them are local and not in Git (Q3).
pub fn local_testdata_dir_from(value: Option<std::ffi::OsString>) -> PathBuf {
    let value = value.unwrap_or_else(|| {
        panic!(
            "set the variable {LOCAL_TESTDATA_VARIABLE} to the absolute path of the local \
             test data folder (Q3: receiver logs stay local, not in Git)"
        )
    });
    let dir = PathBuf::from(value);
    assert!(
        dir.is_dir(),
        "the variable {LOCAL_TESTDATA_VARIABLE} is {} and that is not a folder (Q3)",
        dir.display()
    );
    dir
}

/// The folder of the local test data, read from the environment (Q3).
pub fn local_testdata_dir() -> PathBuf {
    local_testdata_dir_from(std::env::var_os(LOCAL_TESTDATA_VARIABLE))
}

/// The path of a file in the local test data folder. Panics, and names the path, when
/// the file does not exist.
pub fn local_testdata(relative: &str) -> PathBuf {
    let path = local_testdata_dir().join(relative);
    assert!(
        path.is_file(),
        "the local test data file {} does not exist (Q3)",
        path.display()
    );
    path
}

/// The number `ng` of a line `4 uniqgeph: ng=<int>` of a stored trace. The one owner of
/// this parse.
fn uniqgeph_of_line(line: &str) -> usize {
    number(value_after(line, "ng="))
}

/// Reads the number `ng` of the single line `4 uniqgeph: ng=<int>` of a stored trace file
/// of the folder `testdata/reference/` (for example `glo2_brdc0910_trace.txt`, task
/// RR-48). Panics when the file or the line is missing.
pub fn read_uniqgeph_count(relative: &str) -> usize {
    let path = testdata("reference").join(relative);
    let text = std::fs::read_to_string(&path)
        .unwrap_or_else(|error| panic!("cannot read {}: {error}", path.display()));
    let line = text
        .lines()
        .find(|line| line.starts_with("4 uniqgeph:"))
        .unwrap_or_else(|| panic!("no uniqgeph line in {}", path.display()));
    uniqgeph_of_line(line)
}

/// Start value of the bound of the time of week (s): the `.pos` file prints 3 decimals
/// (at most 0.0005); 1e-6 is a float margin. `untested`.
pub const TIME_BOUND: f64 = 0.0005 + 1e-6;

/// Bound of one position axis in local metres (m). The `.pos` file prints the latitude
/// and longitude with 9 decimals and the height with 4 decimals, so a printed value is
/// off by at most half a print step: 5e-10 deg of latitude is 5.57e-5 m (5e-10 *
/// PI/180 * RE_WGS84), 5e-10 deg of longitude is 4.55e-5 m at the latitude 35.16 deg
/// (times its cosine), and 5e-5 m of height. The measured largest differences of this
/// head are 5.55e-5, 4.53e-5 and 4.98e-5 m (north, east, up), that is the print
/// rounding. The bound is 1e-4 m, a little below twice the largest print rounding. The
/// old start value of the record was 0.001 m. `untested`.
pub const POSITION_BOUND: f64 = 1e-4;

/// Start value of the bound of the GDOP of a rejected epoch: the trace prints 1
/// decimal (at most 0.05). `untested`.
pub const GDOP_BOUND: f64 = 0.05 + 1e-6;

/// Start value of the bound of the time of day of a rejected epoch (s): the trace
/// prints the time of the solution with 2 decimals; the receiver clock bias of this
/// data set is about 5 ms. `untested`.
pub const TRACE_TIME_BOUND: f64 = 0.02;

/// Start value of the bound of the transmit time fraction of a line `4 satposs` (s): the
/// trace prints 9 decimals, so the rounding error is at most 5e-10; 1e-12 is a float margin.
/// `untested`: the measured difference is printed by the reference test.
pub const SATPOSS_TIME_BOUND: f64 = 5e-10 + 1e-12;

/// Start value of the bound of a satellite position axis of a line `4 satposs` (m): the
/// trace prints 3 decimals (at most 0.0005); 1e-6 is a float margin. `untested`.
pub const SATPOSS_POSITION_BOUND: f64 = 0.0005 + 1e-6;

/// Start value of the bound of the clock bias times 1e9 of a line `4 satposs` (ns): 3
/// decimals. `untested`.
pub const SATPOSS_CLOCK_BOUND: f64 = 0.0005 + 1e-6;

/// Start value of the bound of the variance of a line `4 satposs` (m2): 3 decimals.
/// `untested`.
pub const SATPOSS_VARIANCE_BOUND: f64 = 0.0005 + 1e-9;

/// Start value of the bound of the clock correction `dt` of a line `4 satposs` (s): 9
/// decimals. `untested`.
pub const SATPOSS_DT_BOUND: f64 = 5e-10 + 1e-15;

/// Seconds to nanoseconds (the trace prints `dts` in ns).
pub const NANO: f64 = 1e9;

/// Bound of the pseudorange difference of a line `4 satposs` (m): the trace prints 3
/// decimals, so the rounding error is at most 0.0005; 1e-9 is a float margin. `untested`:
/// the measured difference is printed by the test.
pub const SATPOSS_PSEUDORANGE_BOUND: f64 = 0.0005 + 1e-9;

// Helpers of the comparison of a run with a stored `.pos` file (moved here from
// `spp_reference.rs` and `spp_multi_reference.rs`, task RR-55) and of the trace of a run with
// RAIM. The format of the RAIM lines is in `testdata/reference/commands.txt`, section 11.

/// Time of day (s) of a trace time text `hh:mm:ss.ss`.
pub fn trace_seconds(text: &str) -> f64 {
    let parts: Vec<f64> = text
        .split(':')
        .map(|p| p.parse().expect("number in the time text"))
        .collect();
    parts[0] * 3600.0 + parts[1] * 60.0 + parts[2]
}

/// Largest difference of each column, for the print.
#[derive(Default)]
pub struct Largest {
    pub time: f64,
    pub position: [f64; 3],
    pub deviations: [f64; 6],
}

impl Largest {
    pub fn add(&mut self, d: &PosDifference) {
        self.time = self.time.max(d.time);
        for (m, v) in self.position.iter_mut().zip(&d.position) {
            *m = m.max(*v);
        }
        for (m, v) in self.deviations.iter_mut().zip(&d.deviations) {
            *m = m.max(*v);
        }
    }
}

/// The asserts of the values of one solution and its line of the `.pos` file: the same week,
/// time, position, Q, ns and deviations, within the bounds above (R16). `context` is written
/// before `epoch` in each message; the difference is added to `largest`. It does not look at
/// `age` and `ratio`.
pub fn assert_pos_values(
    context: &str,
    index: usize,
    solution: &Solution,
    line: &PosLine,
    largest: &mut Largest,
    deviation_bound: f64,
) -> PosDifference {
    let d = compare_pos_line(solution, line);
    largest.add(&d);
    assert!(d.same_week, "{context}epoch {index}: week");
    assert!(
        d.time <= TIME_BOUND,
        "{context}epoch {index}: time {}",
        d.time
    );
    for (axis, value) in d.position.iter().enumerate() {
        assert!(
            *value <= POSITION_BOUND,
            "{context}epoch {index}: position axis {axis} differs by {value}"
        );
    }
    assert!(d.same_q, "{context}epoch {index}: Q {:?}", solution.status);
    assert!(
        d.same_satellites,
        "{context}epoch {index}: ns {} against {}",
        solution.satellites, line.ns
    );
    for (column, value) in d.deviations.iter().enumerate() {
        assert!(
            *value <= deviation_bound,
            "{context}epoch {index}: deviation {column} differs by {value}"
        );
    }
    d
}

/// The asserts for one single point solution and its line of the `.pos` file: the values of
/// [`assert_pos_values`], and `age` and `ratio` as in the file.
pub fn assert_pos_line(
    context: &str,
    index: usize,
    solution: &Solution,
    line: &PosLine,
    largest: &mut Largest,
) {
    let d = assert_pos_values(context, index, solution, line, largest, DEVIATION_BOUND);
    assert!(d.age_ratio_none, "{context}epoch {index}: age and ratio");
}

/// The asserts for one RTK solution and its line of the `.pos` file: the values of
/// [`assert_pos_values`] with the bound `deviation_bound` of the six deviations; the age text
/// (`%.2f`, the width of `%6.2f` left out) equals the text of the file; `ratio` is `None` and
/// the line prints 0.0. It gives the difference of the line.
pub fn assert_rtk_pos_line(
    context: &str,
    index: usize,
    solution: &Solution,
    line: &PosLine,
    largest: &mut Largest,
    deviation_bound: f64,
) -> PosDifference {
    let d = assert_pos_values(context, index, solution, line, largest, deviation_bound);
    let age = solution.age.expect("an RTK solution has an age");
    assert_eq!(
        format!("{age:.2}"),
        format!("{:.2}", line.age),
        "{context}epoch {index}: age text"
    );
    assert!(
        solution.ratio.is_none() && line.ratio == 0.0,
        "{context}epoch {index}: ratio"
    );
    d
}

/// Prints the largest differences of a comparison.
pub fn print_largest(largest: &Largest) {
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
}

/// The message of a line `2 <time>: point pos error (<message>)` of C `rtkpos`
/// (`src/rtkpos.c:2375`) after a failed `pntpos`.
#[derive(Clone, Debug, PartialEq)]
pub enum PointErrorMessage {
    /// `lack of valid sats ns=<nv>` (`src/pntpos.c:422`).
    LackOfValidSats { nv: usize },
    /// `iteration divergent i=<i>` (`src/pntpos.c:466`).
    IterationDivergent { iterations: usize },
    /// `lsq error info=<info>` (`src/pntpos.c:433`).
    LsqError { info: i32 },
    /// `gdop error nv=<nv> gdop=<gdop>` (`src/pntpos.c:395`).
    GdopError { nv: usize, gdop: f64 },
}

/// Parses the text of the message in the brackets of a line `point pos error`.
pub fn parse_point_error_message(message: &str) -> PointErrorMessage {
    if message.starts_with("lack of valid sats") {
        PointErrorMessage::LackOfValidSats {
            nv: number(value_after(message, "ns=")),
        }
    } else if message.starts_with("iteration divergent") {
        PointErrorMessage::IterationDivergent {
            iterations: number(value_after(message, "i=")),
        }
    } else if message.starts_with("lsq error") {
        PointErrorMessage::LsqError {
            info: number(value_after(message, "info=")),
        }
    } else if message.starts_with("gdop error") {
        PointErrorMessage::GdopError {
            nv: number(value_after(message, " nv=")),
            gdop: number(value_after(message, " gdop=")),
        }
    } else {
        panic!("unknown point pos error message {message:?}")
    }
}

/// What one RAIM trial printed: the line (r2), (r3) or (r4) of the section 11 of
/// `testdata/reference/commands.txt`.
#[derive(Clone, Debug, PartialEq)]
pub enum RaimTrialOutcome {
    /// (r2): the `estpos` of the trial failed.
    Failed,
    /// (r3): fewer than 5 used satellites; the number that C printed.
    TooFewSatellites { nvsat: usize },
    /// (r4): the rms of the residuals (m).
    Rms(f64),
}

/// One line (r2), (r3) or (r4): the trial that left out the record of the satellite
/// `exsat` (the C number, R17).
#[derive(Clone, Debug, PartialEq)]
pub struct RaimTrial {
    pub exsat: u8,
    pub outcome: RaimTrialOutcome,
}

/// The block of one epoch of a trace extract of a run with RAIM options: the line
/// `3 satposs :`, and the lines after it up to the next one.
#[derive(Clone, Debug, PartialEq)]
pub struct RaimEpochBlock {
    /// `teph` of the line `3 satposs :`, `yyyy/mm/dd hh:mm:ss.sss`.
    pub teph: String,
    /// `n` of the line `3 satposs :`.
    pub records: usize,
    /// (r1): the records `n` of the line `3 raim_fde:` with the time; `None` when RAIM did not
    /// run.
    pub raim_records: Option<usize>,
    /// The time text of the line (r1), `yyyy/mm/dd hh:mm:ss`.
    pub raim_time: Option<String>,
    /// The lines (r2), (r3) and (r4) in the order of the file.
    pub trials: Vec<RaimTrial>,
    /// (r5): the time text `hh:mm:ss.ss` and the satellite of the line `excluded by raim`.
    pub excluded: Option<(String, rtklib2_core::sat::Satellite)>,
    /// (e): the time text `hh:mm:ss.ss` and the message of the line `point pos error`.
    pub error: Option<(String, PointErrorMessage)>,
}

/// Parses a trace extract of a run with the filter of section 11 of
/// `testdata/reference/commands.txt`: the lines `3 satposs :`, `3 raim_fde: `, `2 ...:
/// excluded by raim` and `2 ...: point pos error`.
pub fn parse_raim_trace_extract(text: &str) -> Vec<RaimEpochBlock> {
    let mut blocks: Vec<RaimEpochBlock> = Vec::new();
    for line in text.lines() {
        if line.starts_with("3 satposs :") {
            blocks.push(RaimEpochBlock {
                teph: line
                    .split_once("teph=")
                    .and_then(|(_, rest)| rest.split_once(" n="))
                    .expect("teph")
                    .0
                    .to_string(),
                records: number(value_after(line, " n=")),
                raim_records: None,
                raim_time: None,
                trials: Vec::new(),
                excluded: None,
                error: None,
            });
            continue;
        }
        let block = blocks.last_mut().expect("a block line first");
        if let Some(rest) = line.strip_prefix("3 raim_fde: ") {
            if rest.starts_with("exsat=") {
                let exsat = number(value_after(rest, "exsat="));
                let outcome = if rest.contains(" rms=") {
                    RaimTrialOutcome::Rms(number(value_after(rest, " rms=")))
                } else if rest.contains("lack of satellites nvsat=") {
                    RaimTrialOutcome::TooFewSatellites {
                        nvsat: number(value_after(rest, "nvsat=")),
                    }
                } else {
                    assert!(rest.contains('('), "{line:?}");
                    RaimTrialOutcome::Failed
                };
                block.trials.push(RaimTrial { exsat, outcome });
            } else {
                // (r1): `yyyy/mm/dd hh:mm:ss n=<%2d>`
                assert!(block.raim_records.is_none(), "two lines (r1): {line:?}");
                let (time, _) = rest.split_once(" n=").expect("n=");
                block.raim_time = Some(time.to_string());
                block.raim_records = Some(number(value_after(rest, " n=")));
            }
        } else if let Some(rest) = line.strip_prefix("2 ") {
            if let Some((time, id)) = rest.split_once(": ").and_then(|(time, tail)| {
                tail.strip_suffix(" excluded by raim").map(|id| (time, id))
            }) {
                assert!(block.excluded.is_none(), "two lines (r5): {line:?}");
                let satellite = id
                    .parse()
                    .unwrap_or_else(|_| panic!("not a satellite id: {line:?}"));
                block.excluded = Some((time.to_string(), satellite));
            } else {
                assert!(block.error.is_none(), "two lines (e): {line:?}");
                let (time, message) = split_point_error(line);
                block.error = Some((time.to_string(), parse_point_error_message(message)));
            }
        } else {
            panic!("unknown line in the trace extract: {line:?}");
        }
    }
    blocks
}

/// Reads a trace extract of a run with RAIM options from the folder `testdata/reference/`
/// and parses it.
pub fn read_raim_trace_extract(name: &str) -> Vec<RaimEpochBlock> {
    let path = testdata("reference").join(name);
    let text = std::fs::read_to_string(&path)
        .unwrap_or_else(|error| panic!("cannot read {}: {error}", path.display()));
    parse_raim_trace_extract(&text)
}

// Helpers of the comparison of the receiver velocity with the velocity columns of a `.pos` file
// made with `out-outvel=on` (task RR-56). The columns are in `testdata/reference/commands.txt`,
// section 9, run `spp_vel_str1`, and section 12.

/// One print step of the velocity columns of the `.pos` file (m/s): 5 decimals. C: the format
/// `%10.5f` of the three velocities in `outpos`, `src/solution.c:1269`.
pub const VELOCITY_PRINT_STEP: f64 = 1e-5;

/// Float margin that is added to a bound of the velocity columns (m/s).
const VELOCITY_FLOAT_MARGIN: f64 = 1e-9;

/// Bound of one east, north or up component of the velocity (m/s): one print step of the
/// `.pos` file, as `DEVIATION_BOUND`, and a float margin. Half a step is not enough because of
/// the known difference K14: the satellite velocity is a difference over 1 ms, so a last-bit
/// difference of a satellite position is divided by 1 ms there. Measured on the stored
/// hour (`spp_vel_str1.pos`), the largest differences are 5.132e-6 (north, epoch 45), 4.980e-6
/// (east, epoch 13) and 5.047e-6 m/s (up, epoch 42). Rounded to 5 decimals, 357 of the 360
/// values equal the printed C value and 3 are one print step away (none more); all 60 values
/// of the RAIM run equal it. Not proven directly: the satellite velocities of C are in no
/// stored output. `untested` on other data.
pub const VELOCITY_BOUND: f64 = VELOCITY_PRINT_STEP + VELOCITY_FLOAT_MARGIN;

/// Start value of the bound of a standard deviation of the velocity (m/s): one print step,
/// 1e-5 m/s (`%9.5f` and `%8.5f`), as `DEVIATION_BOUND` for the position; the margin covers
/// the `float` storage of C (K10 extended). The measured largest difference is 5.006e-6 m/s
/// (`sdvne`, epoch 14 of the stored hour). `untested` on other data.
pub const VELOCITY_DEVIATION_BOUND: f64 = VELOCITY_PRINT_STEP + VELOCITY_FLOAT_MARGIN;

/// Number of velocity columns after the 15 fields of a solution line.
const VELOCITY_COLUMNS: usize = 9;

/// The 9 velocity columns of a solution line made with `out-outvel=on` (`outpos`,
/// `src/solution.c:1269-1273`).
#[derive(Clone, Debug, PartialEq)]
pub struct VelocityLine {
    /// North velocity (m/s).
    pub vn: f64,
    /// East velocity (m/s).
    pub ve: f64,
    /// Up velocity (m/s).
    pub vu: f64,
    /// Standard deviation of the north velocity (m/s).
    pub sdvn: f64,
    /// Standard deviation of the east velocity (m/s).
    pub sdve: f64,
    /// Standard deviation of the up velocity (m/s).
    pub sdvu: f64,
    /// Signed root of the north-east covariance of the velocity (m/s).
    pub sdvne: f64,
    /// Signed root of the east-up covariance of the velocity (m/s).
    pub sdveu: f64,
    /// Signed root of the up-north covariance of the velocity (m/s).
    pub sdvun: f64,
}

/// Parses the solution lines of a `.pos` text with the 9 velocity columns: 24 fields in each
/// line. The first 15 fields are parsed by [`parse_pos_lines`]'s parser (one owner).
pub fn parse_velocity_lines(text: &str) -> Vec<(PosLine, VelocityLine)> {
    text.lines()
        .map(|line| line.trim_end_matches('\r'))
        .filter(|line| !line.starts_with('%') && !line.trim().is_empty())
        .map(|line| {
            let fields: Vec<&str> = line.split_whitespace().collect();
            assert_eq!(
                fields.len(),
                POS_COLUMNS + VELOCITY_COLUMNS,
                "not 24 columns: {line:?}"
            );
            let (first, velocity) = fields.split_at(POS_COLUMNS);
            let v: Vec<f64> = velocity.iter().map(|text| number(text)).collect();
            (
                parse_pos_line(&first.join(" ")),
                VelocityLine {
                    vn: v[0],
                    ve: v[1],
                    vu: v[2],
                    sdvn: v[3],
                    sdve: v[4],
                    sdvu: v[5],
                    sdvne: v[6],
                    sdveu: v[7],
                    sdvun: v[8],
                },
            )
        })
        .collect()
}

/// Reads a `.pos` file of `testdata/reference/` with the velocity columns and parses it.
pub fn read_velocity_lines(name: &str) -> Vec<(PosLine, VelocityLine)> {
    let path = testdata("reference").join(name);
    let text = std::fs::read_to_string(&path)
        .unwrap_or_else(|error| panic!("cannot read {}: {error}", path.display()));
    parse_velocity_lines(&text)
}

/// The absolute differences between the velocity of a solution and the velocity columns of a
/// line (m/s).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct VelocityDifference {
    /// North, east and up velocity.
    pub velocity: [f64; 3],
    /// The six standard deviations, in the order of the columns `sdvn` to `sdvun`.
    pub deviations: [f64; 6],
}

/// Compares the velocity of a solution with the columns of a line; `None` when the solution
/// has no velocity. `Solution::velocity_enu` gives east, north, up; the line has north, east,
/// up.
pub fn compare_velocity_line(
    solution: &Solution,
    line: &VelocityLine,
) -> Option<VelocityDifference> {
    let [east, north, up] = solution.velocity_enu()?;
    let d = solution.velocity_enu_deviations()?;
    let wanted_velocity = [line.vn, line.ve, line.vu];
    let got_velocity = [north, east, up];
    let wanted = [
        line.sdvn, line.sdve, line.sdvu, line.sdvne, line.sdveu, line.sdvun,
    ];
    let got = [d.north, d.east, d.up, d.north_east, d.east_up, d.up_north];
    let mut difference = VelocityDifference::default();
    for (out, (a, b)) in difference
        .velocity
        .iter_mut()
        .zip(got_velocity.iter().zip(&wanted_velocity))
    {
        *out = (a - b).abs();
    }
    for (out, (a, b)) in difference
        .deviations
        .iter_mut()
        .zip(got.iter().zip(&wanted))
    {
        *out = (a - b).abs();
    }
    Some(difference)
}

/// The largest differences of a velocity comparison and where they are.
#[derive(Clone, Debug, Default)]
pub struct VelocityLargest {
    /// The largest difference of north, east and up and its epoch (0 based index).
    pub velocity: [(f64, usize); 3],
    /// The largest difference of each of the six deviations and its epoch.
    pub deviations: [(f64, usize); 6],
}

impl VelocityLargest {
    pub fn add(&mut self, index: usize, d: &VelocityDifference) {
        for (largest, value) in self.velocity.iter_mut().zip(&d.velocity) {
            if *value > largest.0 {
                *largest = (*value, index);
            }
        }
        for (largest, value) in self.deviations.iter_mut().zip(&d.deviations) {
            if *value > largest.0 {
                *largest = (*value, index);
            }
        }
    }

    /// Prints the largest differences with the epoch (1 based, as the C epoch numbers).
    pub fn print(&self) {
        for (name, (value, index)) in ["north", "east", "up"].iter().zip(&self.velocity) {
            println!(
                "largest velocity difference {name}: {value:.3e} m/s, epoch {}",
                index + 1
            );
        }
        let names = ["sdvn", "sdve", "sdvu", "sdvne", "sdveu", "sdvun"];
        for (name, (value, index)) in names.iter().zip(&self.deviations) {
            println!(
                "largest difference {name}: {value:.3e} m/s, epoch {}",
                index + 1
            );
        }
    }
}

/// For one solution, the number of print steps between the velocity rounded to 5 decimals and
/// the printed C value, for north, east and up. The rounding is half away from zero, as C
/// `%10.5f` of a double does for these sizes; a tie is not expected. `None` when the solution
/// has no velocity. The result is information for the tester, not a rule: the rule is
/// `VELOCITY_BOUND`.
pub fn rounding_steps(solution: &Solution, line: &VelocityLine) -> Option<[usize; 3]> {
    let [east, north, up] = solution.velocity_enu()?;
    let mut steps = [0; 3];
    for (out, (got, printed)) in steps
        .iter_mut()
        .zip([north, east, up].iter().zip([line.vn, line.ve, line.vu]))
    {
        let rounded = (got / VELOCITY_PRINT_STEP).round();
        let wanted = (printed / VELOCITY_PRINT_STEP).round();
        *out = (rounded - wanted).abs() as usize;
    }
    Some(steps)
}

// Helpers and bounds of the checks of the RTK float engine (slice S4, task RR-63). The files,
// the runs and the formats of the lines are in `testdata/reference/commands.txt`, sections 13
// to 15. The start values of the bounds are from the record of RR-62 (section 8); the tasks
// that compare the engine with the C output record the final values.

/// Largest difference of the age of differential (s): one print step of `%6.2f`, 0.01 s, plus
/// a margin. C stores the age as `float` (K10 extended).
pub const RTK_AGE_BOUND: f64 = 0.01 + 1e-9;

/// `$POS`: one print step of `%.4f` (m), plus a margin.
pub const STAT_POSITION_BOUND: f64 = 1e-4 + 1e-9;

/// `$VELACC` velocity: one print step of `%.4f` (m/s), plus a margin.
pub const STAT_VELOCITY_BOUND: f64 = 1e-4 + 1e-9;

/// `$VELACC` acceleration: one print step of `%.5f`, plus a margin.
pub const STAT_ACCELERATION_BOUND: f64 = 1e-5 + 1e-9;

/// Azimuth and elevation of `$SAT` and `$ION` (deg): one print step of `%.1f`, plus a margin.
pub const STAT_ANGLE_BOUND: f64 = 0.1 + 1e-9;

/// `resp` and `resc` of `$SAT` (m): one print step of `%.4f`, plus a margin.
pub const STAT_RESIDUAL_BOUND: f64 = 1e-4 + 1e-9;

/// Phase bias of `$SAT`: one print step of `%.2f`, plus a margin.
pub const STAT_BIAS_BOUND: f64 = 0.01 + 1e-9;

/// Variance of the phase bias of `$SAT`: one print step of `%.6f`, plus a margin.
pub const STAT_VARIANCE_BOUND: f64 = 1e-6 + 1e-12;

/// Receiver clock of `$CLK` (ns): one print step of `%.3f`, plus a margin.
pub const STAT_CLOCK_BOUND: f64 = 0.001 + 1e-9;

/// Ionosphere and troposphere states of `$ION` and `$TROP` (m): one print step of `%.4f`,
/// plus a margin.
pub const STAT_ATMOSPHERE_BOUND: f64 = 1e-4 + 1e-9;

/// Residuals `v` of the trace lines (m): one print step of `%.3f`, plus a margin.
pub const TRACE_RESIDUAL_BOUND: f64 = 1e-3 + 1e-9;

/// Measurement variances `R` of the trace lines: one print step of `%9.6f`, plus a margin.
pub const TRACE_VARIANCE_BOUND: f64 = 1e-6 + 1e-12;

/// The values `x=` and `P=` of the trace lines: one print step of `%9.3f` and `%.3f`, plus a
/// margin.
pub const TRACE_STATE_BOUND: f64 = 1e-3 + 1e-9;

/// The names of the 20 runs of `testdata/reference/commands.txt`, section 14. The files of a
/// run are `rtk_<run>.conf`, `.pos`, `.pos.stat` and `rtk_<run>_trace.txt`.
pub const RTK_RUNS: [&str; 20] = [
    "gps_kin",
    "gps_static",
    "gps_nodyn",
    "gps_l1",
    "gps_age",
    "gps_outage",
    "gps_reject",
    "gps_gf",
    "gps_mask",
    "gps_niter",
    "gps_iono",
    "gps_ztd",
    "gps_ztdgrad",
    "gps_iflc",
    "gps_baselen",
    "gps_intp",
    "multi_kin",
    "multi_static",
    "multi_dop",
    "multi_l3",
];

/// Reads a stored file of a run: `suffix` is `.conf`, `.pos`, `.pos.stat` or `_trace.txt`.
pub fn read_rtk_run_file(run: &str, suffix: &str) -> String {
    let path = testdata("reference").join(format!("rtk_{run}{suffix}"));
    std::fs::read_to_string(&path)
        .unwrap_or_else(|error| panic!("cannot read {}: {error}", path.display()))
}

/// Reads the satellite id of a line `$ION` or `$SAT`: the text of C `satno2id` (`Gnn`, `Rnn`,
/// `Enn`, `Jnn`, `Cnn`, `Inn`).
fn parse_satellite_id(text: &str) -> rtklib2_core::sat::Satellite {
    text.parse()
        .unwrap_or_else(|_| panic!("not a satellite id: {text:?}"))
}

/// `$ION`: the ionosphere state of one satellite (`src/rtkpos.c:273-284`).
#[derive(Clone, Debug, PartialEq)]
pub struct StatIonosphere {
    pub satellite: rtklib2_core::sat::Satellite,
    /// Azimuth (deg).
    pub azimuth: f64,
    /// Elevation (deg).
    pub elevation: f64,
    /// The state `x[II]` (m).
    pub delay: f64,
    /// The state of the fixed solution (m).
    pub fixed_delay: f64,
}

/// `$TROP`: the troposphere state of one receiver (`src/rtkpos.c:286-293`).
#[derive(Clone, Debug, PartialEq)]
pub struct StatTroposphere {
    /// 1 for the rover, 2 for the base.
    pub receiver: u8,
    /// The zenith delay state (m).
    pub delay: f64,
    /// The state of the fixed solution (m).
    pub fixed_delay: f64,
}

/// `$SAT`: the status of one satellite and frequency (`src/rtkpos.c:306-319`).
#[derive(Clone, Debug, PartialEq)]
pub struct StatSatellite {
    pub satellite: rtklib2_core::sat::Satellite,
    /// Frequency, 1 based.
    pub frequency: u8,
    /// Azimuth (deg).
    pub azimuth: f64,
    /// Elevation (deg).
    pub elevation: f64,
    /// Double-difference residual of the pseudorange (m); C `resp`. In an epoch that stops
    /// before `ddres` (run `gps_age`, epochs of Q5) the value of the first frequency is the
    /// single point pseudorange residual (`src/pntpos.c:703,710`) and the value of the second
    /// frequency is the one that the last `ddres` of an earlier epoch left (the clearing at
    /// `src/rtkpos.c:1235-1237` does not run). See section 15, line kind `$SAT`.
    pub code_residual: f64,
    /// Double-difference residual of the carrier phase (m); C `resc`. In an epoch that stops
    /// before `ddres`: 0 for the first frequency (`src/pntpos.c:703`), the value of an earlier
    /// epoch for the second.
    pub phase_residual: f64,
    /// The satellite and frequency was used.
    pub valid: bool,
    /// Signal strength of the rover (dB-Hz), 0 decimals.
    pub snr: f64,
    /// Ambiguity flag.
    pub fix: u8,
    /// Slip flags (`slip & 3`).
    pub slip: u8,
    /// Lock count.
    pub lock: i32,
    /// Outage counter.
    pub outage: u32,
    /// Count of cycle slips.
    pub slip_count: u32,
    /// Count of rejected double differences.
    pub reject_count: u32,
    /// The phase bias state (cycles, m for the ionosphere-free combination).
    pub bias: f64,
    /// The variance of the phase bias state.
    pub bias_variance: f64,
    /// Inter-channel bias.
    pub icbias: f64,
}

/// The lines of one epoch of a status file (`rtk_<run>.pos.stat`), from one `$POS` to the
/// next.
#[derive(Clone, Debug, PartialEq)]
pub struct StatEpoch {
    pub week: i32,
    /// Time of week (s), 3 decimals.
    pub tow: f64,
    /// Solution status, the Q of the `.pos` file.
    pub stat: u8,
    /// `$POS`: the position state (ECEF, m). In an epoch that stops before the state copy of
    /// `src/rtkpos.c:2124` (run `gps_age`, epochs of Q5) it is the state that the last earlier
    /// epoch left.
    pub position: [f64; 3],
    /// `$POS`: the position of the fixed solution.
    pub fixed_position: [f64; 3],
    /// `$VELACC`: velocity east, north, up (m/s).
    pub velocity: [f64; 3],
    /// `$VELACC`: acceleration east, north, up.
    pub acceleration: [f64; 3],
    /// `$VELACC`: the velocity of the fixed solution.
    pub fixed_velocity: [f64; 3],
    /// `$VELACC`: the acceleration of the fixed solution.
    pub fixed_acceleration: [f64; 3],
    /// `$CLK`: the six clock values `dtr[0..5]` in ns.
    pub clock: [f64; 6],
    pub ionosphere: Vec<StatIonosphere>,
    pub troposphere: Vec<StatTroposphere>,
    pub satellites: Vec<StatSatellite>,
}

fn csv_numbers<T: std::str::FromStr, const N: usize>(fields: &[&str], first: usize) -> [T; N] {
    let values: Vec<T> = fields[first..first + N].iter().map(|f| number(f)).collect();
    values
        .try_into()
        .unwrap_or_else(|_| panic!("{N} values expected in {fields:?}"))
}

/// Parses a status file. A line `$POS` starts an epoch, and `$VELACC` and `$CLK` follow it; the
/// lines `$ION`, `$TROP` and `$SAT` follow. Every line of an epoch has the week, the time of
/// week and the status of its `$POS`. Panics on any other line, a missing line or a wrong
/// number of fields.
pub fn parse_stat(text: &str) -> Vec<StatEpoch> {
    struct Partial {
        epoch: StatEpoch,
        velocity_seen: bool,
        clock_seen: bool,
    }
    fn finish(partial: Partial, epochs: &mut Vec<StatEpoch>) {
        assert!(
            partial.velocity_seen && partial.clock_seen,
            "epoch without $VELACC or $CLK"
        );
        epochs.push(partial.epoch);
    }
    let mut epochs = Vec::new();
    let mut current: Option<Partial> = None;
    for line in text.lines() {
        let fields: Vec<&str> = line.split(',').collect();
        let tag = fields[0];
        // The number of comma-separated fields of each record, from the C formats of
        // `rtkoutstat` (`src/rtkpos.c`): `$POS` 239-241 (tag, week, tow, stat, 3 position
        // values, 3 fixed position values), `$VELACC` 249-265 (tag, week, tow, stat, 12
        // values), `$CLK` 267-270 (tag, week, tow, stat, the constant 1, 6 clock values), `$ION`
        // 273-284 (tag, week, tow, stat, id, az, el, x, xa), `$TROP` 286-293 (tag, week, tow,
        // stat, receiver, x, xa), `$SAT` 312 (tag, week, tow, id and 16 more fields: no stat).
        // The offsets of `csv_numbers` below follow the same formats.
        let expected = match tag {
            "$POS" => 10,
            "$VELACC" => 16,
            "$CLK" => 11,
            "$ION" => 9,
            "$TROP" => 7,
            "$SAT" => 20,
            _ => panic!("unknown line in the status file: {line:?}"),
        };
        assert_eq!(fields.len(), expected, "wrong number of fields: {line:?}");
        let week: i32 = number(fields[1]);
        let tow: f64 = number(fields[2]);
        if tag == "$POS" {
            if let Some(partial) = current.take() {
                finish(partial, &mut epochs);
            }
            current = Some(Partial {
                epoch: StatEpoch {
                    week,
                    tow,
                    stat: number(fields[3]),
                    position: csv_numbers(&fields, 4),
                    fixed_position: csv_numbers(&fields, 7),
                    velocity: [0.0; 3],
                    acceleration: [0.0; 3],
                    fixed_velocity: [0.0; 3],
                    fixed_acceleration: [0.0; 3],
                    clock: [0.0; 6],
                    ionosphere: Vec::new(),
                    troposphere: Vec::new(),
                    satellites: Vec::new(),
                },
                velocity_seen: false,
                clock_seen: false,
            });
            continue;
        }
        let partial = current.as_mut().expect("a line $POS first");
        let epoch = &mut partial.epoch;
        assert_eq!((week, tow), (epoch.week, epoch.tow), "time of {line:?}");
        if tag != "$SAT" {
            assert_eq!(number::<u8>(fields[3]), epoch.stat, "status of {line:?}");
        }
        match tag {
            "$VELACC" => {
                epoch.velocity = csv_numbers(&fields, 4);
                epoch.acceleration = csv_numbers(&fields, 7);
                epoch.fixed_velocity = csv_numbers(&fields, 10);
                epoch.fixed_acceleration = csv_numbers(&fields, 13);
                partial.velocity_seen = true;
            }
            "$CLK" => {
                assert_eq!(fields[4], "1", "receiver of {line:?}");
                epoch.clock = csv_numbers(&fields, 5);
                partial.clock_seen = true;
            }
            "$ION" => epoch.ionosphere.push(StatIonosphere {
                satellite: parse_satellite_id(fields[4]),
                azimuth: number(fields[5]),
                elevation: number(fields[6]),
                delay: number(fields[7]),
                fixed_delay: number(fields[8]),
            }),
            "$TROP" => epoch.troposphere.push(StatTroposphere {
                receiver: number(fields[4]),
                delay: number(fields[5]),
                fixed_delay: number(fields[6]),
            }),
            // `$SAT` has no status field: the 4th field is the satellite id.
            _ => epoch.satellites.push(StatSatellite {
                satellite: parse_satellite_id(fields[3]),
                frequency: number(fields[4]),
                azimuth: number(fields[5]),
                elevation: number(fields[6]),
                code_residual: number(fields[7]),
                phase_residual: number(fields[8]),
                valid: number::<u8>(fields[9]) != 0,
                snr: number(fields[10]),
                fix: number(fields[11]),
                slip: number(fields[12]),
                lock: number(fields[13]),
                outage: number(fields[14]),
                slip_count: number(fields[15]),
                reject_count: number(fields[16]),
                bias: number(fields[17]),
                bias_variance: number(fields[18]),
                icbias: number(fields[19]),
            }),
        }
    }
    if let Some(partial) = current.take() {
        finish(partial, &mut epochs);
    }
    epochs
}

/// The kind of a message of a trace extract: one for each template of
/// `testdata/reference/commands.txt`, section 15, line kind (b), in the order of the C lines
/// 668 to 2413 of `src/rtkpos.c`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RtkMessageKind {
    CodeChange,
    SlipForward,
    SlipBackward,
    SlipHalfCycle,
    SlipGeometryFree,
    SlipDoppler,
    OutlierRejected,
    LargeResidual,
    BaseStationPositionError,
    AgeOfDifferentialError,
    NoCommonSatellite,
    RoverPositionError,
    NotEnoughDoubleDifferences,
    FilterError,
    PointPositionError,
    NoBaseObservations,
}

/// The number of message kinds.
pub const RTK_MESSAGE_KINDS: usize = 16;

/// The length of the time text `hh:mm:ss.ss` of a line `2 <time>: <message>`: C `errmsg` prints
/// `time2str(sol.time, ..., 2)` without its first 11 characters, the date (`tstr+11`,
/// `src/rtkpos.c:366-380`).
pub const RTK_MESSAGE_TIME_LENGTH: usize = 11;

/// A message of a trace extract (line kind (b)) with its numbers. Satellites are C satellite
/// numbers; `receiver` is 1 for the rover and 2 for the base.
///
/// The frequency numbers are the numbers that C prints, and C does not count in the same way
/// in every message (`testdata/reference/commands.txt`, section 15, line kind (b)). The parser
/// stores the printed number and does not change it. Counted from 0: `CodeChange`. Counted from
/// 1: `SlipForward`, `SlipBackward`, `SlipHalfCycle`, `SlipDoppler`, `OutlierRejected` and
/// `LargeResidual`. `SlipGeometryFree` stores the number after the second `L` of `L1-L<k>`:
/// the second frequency of the pair, counted from 1.
#[derive(Clone, Debug, PartialEq)]
pub enum RtkMessage {
    /// `slip detected, code change (sat=%3d rcv=%d F=%d code=%2d %2s to %2d %2s)`, line 668.
    CodeChange {
        satellite: u8,
        receiver: u8,
        /// Frequency counted from 0 (C passes `f`).
        frequency: u8,
        /// The code number before the change, and its name (C `code2obs`, `%2s`).
        old_code: u8,
        old_code_name: String,
        /// The code number after the change, and its name.
        new_code: u8,
        new_code_name: String,
    },
    /// `slip detected forward (sat=%2d rcv=%d F=%d LLI=%x)`, line 695.
    SlipForward {
        satellite: u8,
        receiver: u8,
        /// Frequency counted from 1 (C prints `f+1`).
        frequency: u8,
        /// The LLI byte of the observation (printed in hex).
        lli: u8,
    },
    /// `slip detected backward (sat=%2d rcv=%d F=%d LLI=%x)`, line 702.
    SlipBackward {
        satellite: u8,
        receiver: u8,
        /// Frequency counted from 1 (C prints `f+1`).
        frequency: u8,
        /// The 2 bits of LLI that C kept from the last epoch for this receiver (lines 689
        /// and 690), printed in hex. They stand in `ssat.slip` in the bits 8 and 7 (rover) or
        /// 6 and 5 (base), counted from 1 at the lowest bit: C `getbitu` counts from the high
        /// bit (`src/rtkcmn.c:852`). The bits 2 and 1 are the slip flags of `$SAT`.
        lli: u8,
    },
    /// `slip detected half-cyc (sat=%2d rcv=%d F=%d LLI=%x->%x)`, line 710.
    SlipHalfCycle {
        satellite: u8,
        receiver: u8,
        /// Frequency counted from 1 (C prints `f+1`).
        frequency: u8,
        /// The 2 bits of LLI that C kept from the last epoch for this receiver (hex); see
        /// `SlipBackward` for their place in `ssat.slip`.
        old_lli: u8,
        /// The LLI byte of the observation (hex).
        new_lli: u8,
    },
    /// `slip detected GF jump (sat=%2d L1-L%d dGF=%.3f)`, line 747.
    SlipGeometryFree {
        satellite: u8,
        /// The second frequency of the pair, counted from 1 (the printed `k+1`; the first is
        /// always `L1`).
        frequency: u8,
        /// The old geometry-free phase minus the new one, `gf0-gf1` (m).
        jump: f64,
    },
    /// `slip detected doppler (sat=%2d rcv=%d dL%d=%.3f off=%.3f tt=%.2f)`, line 798.
    SlipDoppler {
        satellite: u8,
        receiver: u8,
        /// Frequency counted from 1 (C prints `f+1`).
        frequency: u8,
        /// The Doppler-phase difference minus the mean of the epoch (cycles/s).
        difference: f64,
        /// The mean of the epoch (cycles/s).
        offset: f64,
        /// The time since the last phase of this receiver, satellite and frequency (s).
        interval: f64,
    },
    /// `outlier rejected (sat=%3d-%3d %s%d v=%.3f)`, line 1378.
    OutlierRejected {
        /// The reference satellite.
        reference: u8,
        satellite: u8,
        /// A pseudorange (`P`) and not a carrier phase (`L`).
        code: bool,
        /// Frequency counted from 1 (C prints `frq+1`).
        frequency: u8,
        /// The double-difference residual (m).
        residual: f64,
    },
    /// `large residual (sat=%2d-%2d %s%d v=%6.3f sig=%.3f)`, line 1965.
    LargeResidual {
        reference: u8,
        satellite: u8,
        /// `L` (phase), `P` (code) or `C` (the baseline constraint row, printed as
        /// `sat= 0- 0 C1`; lines 1432 and 1960 to 1964).
        kind: char,
        /// Frequency counted from 1 (C prints `freq+1`).
        frequency: u8,
        /// The residual (m).
        residual: f64,
        /// The square root of the variance of the residual (m).
        sigma: f64,
    },
    /// `initial base station position error`, line 2016.
    BaseStationPositionError,
    /// `age of differential error (age=%.1f)`, line 2032.
    AgeOfDifferentialError { age: f64 },
    /// `no common satellite`, line 2039.
    NoCommonSatellite,
    /// `rover initial position error`, line 2080.
    RoverPositionError,
    /// `not enough double-differenced residual, n=%d`, line 2097.
    NotEnoughDoubleDifferences { count: usize },
    /// `filter error (info=%d)`, line 2107.
    FilterError { info: i32 },
    /// `point pos error (%s)`, line 2375.
    PointPositionError(PointErrorMessage),
    /// `no base station observation data for rtk`, line 2413.
    NoBaseObservations,
}

impl RtkMessage {
    /// The kind of the message.
    pub fn kind(&self) -> RtkMessageKind {
        match self {
            RtkMessage::CodeChange { .. } => RtkMessageKind::CodeChange,
            RtkMessage::SlipForward { .. } => RtkMessageKind::SlipForward,
            RtkMessage::SlipBackward { .. } => RtkMessageKind::SlipBackward,
            RtkMessage::SlipHalfCycle { .. } => RtkMessageKind::SlipHalfCycle,
            RtkMessage::SlipGeometryFree { .. } => RtkMessageKind::SlipGeometryFree,
            RtkMessage::SlipDoppler { .. } => RtkMessageKind::SlipDoppler,
            RtkMessage::OutlierRejected { .. } => RtkMessageKind::OutlierRejected,
            RtkMessage::LargeResidual { .. } => RtkMessageKind::LargeResidual,
            RtkMessage::BaseStationPositionError => RtkMessageKind::BaseStationPositionError,
            RtkMessage::AgeOfDifferentialError { .. } => RtkMessageKind::AgeOfDifferentialError,
            RtkMessage::NoCommonSatellite => RtkMessageKind::NoCommonSatellite,
            RtkMessage::RoverPositionError => RtkMessageKind::RoverPositionError,
            RtkMessage::NotEnoughDoubleDifferences { .. } => {
                RtkMessageKind::NotEnoughDoubleDifferences
            }
            RtkMessage::FilterError { .. } => RtkMessageKind::FilterError,
            RtkMessage::PointPositionError(_) => RtkMessageKind::PointPositionError,
            RtkMessage::NoBaseObservations => RtkMessageKind::NoBaseObservations,
        }
    }
}

/// The text of a number or a word after `key`, up to a blank, a bracket or a comma.
fn token_after<'a>(text: &'a str, key: &str) -> &'a str {
    let rest = text
        .split_once(key)
        .unwrap_or_else(|| panic!("no {key:?} in {text:?}"))
        .1
        .trim_start();
    let end = rest
        .find(|c: char| c.is_whitespace() || c == ')' || c == ',')
        .unwrap_or(rest.len());
    &rest[..end]
}

fn hex_after(text: &str, key: &str) -> u8 {
    u8::from_str_radix(token_after(text, key).split("->").next().unwrap_or(""), 16)
        .unwrap_or_else(|_| panic!("not a hex number after {key:?} in {text:?}"))
}

/// The two satellite numbers and the type and frequency of `sat=%3d-%3d %s%d` or
/// `sat=%2d-%2d %s%d`: `(reference, satellite, kind, frequency)`.
fn parse_double_difference_head(text: &str) -> (u8, u8, char, u8) {
    let rest = text
        .split_once("sat=")
        .unwrap_or_else(|| panic!("no sat= in {text:?}"))
        .1;
    let (reference, rest) = rest
        .split_once('-')
        .unwrap_or_else(|| panic!("no '-' in {text:?}"));
    let mut words = rest.split_whitespace();
    let satellite = words.next().unwrap_or("");
    let kind_text = words.next().unwrap_or("");
    let mut chars = kind_text.chars();
    let kind = chars
        .next()
        .unwrap_or_else(|| panic!("no type in {text:?}"));
    (
        number(reference),
        number(satellite),
        kind,
        number(chars.as_str()),
    )
}

/// Parses the text of a line `2 <hh:mm:ss.ss>: <message>` after the colon and the blank.
pub fn parse_rtk_message(text: &str) -> RtkMessage {
    if text.starts_with("slip detected, code change") {
        // `code=%2d %2s to %2d %2s`: a number and a name; the name can be blank.
        let (old_text, new_text) = text
            .split_once(" code=")
            .expect("code=")
            .1
            .split_once(" to ")
            .expect("to");
        let code_and_name = |part: &str| -> (u8, String) {
            let part = part.trim_end_matches(')');
            let mut words = part.split_whitespace();
            let code = number(words.next().unwrap_or(""));
            (code, words.collect::<Vec<&str>>().join(" "))
        };
        let (old_code, old_code_name) = code_and_name(old_text);
        let (new_code, new_code_name) = code_and_name(new_text);
        RtkMessage::CodeChange {
            satellite: number(token_after(text, "sat=")),
            receiver: number(token_after(text, "rcv=")),
            frequency: number(token_after(text, "F=")),
            old_code,
            old_code_name,
            new_code,
            new_code_name,
        }
    } else if text.starts_with("slip detected forward") {
        RtkMessage::SlipForward {
            satellite: number(token_after(text, "sat=")),
            receiver: number(token_after(text, "rcv=")),
            frequency: number(token_after(text, "F=")),
            lli: hex_after(text, "LLI="),
        }
    } else if text.starts_with("slip detected backward") {
        RtkMessage::SlipBackward {
            satellite: number(token_after(text, "sat=")),
            receiver: number(token_after(text, "rcv=")),
            frequency: number(token_after(text, "F=")),
            lli: hex_after(text, "LLI="),
        }
    } else if text.starts_with("slip detected half-cyc") {
        let new_text = text.split_once("->").expect("->").1;
        RtkMessage::SlipHalfCycle {
            satellite: number(token_after(text, "sat=")),
            receiver: number(token_after(text, "rcv=")),
            frequency: number(token_after(text, "F=")),
            old_lli: hex_after(text, "LLI="),
            new_lli: u8::from_str_radix(new_text.trim_end_matches(')'), 16)
                .unwrap_or_else(|_| panic!("not a hex number in {text:?}")),
        }
    } else if text.starts_with("slip detected GF jump") {
        RtkMessage::SlipGeometryFree {
            satellite: number(token_after(text, "sat=")),
            frequency: number(token_after(text, " L1-L")),
            jump: number(token_after(text, "dGF=")),
        }
    } else if text.starts_with("slip detected doppler") {
        let (frequency, rest) = text
            .split_once(" dL")
            .and_then(|(_, tail)| tail.split_once('='))
            .expect("dL<f>=");
        RtkMessage::SlipDoppler {
            satellite: number(token_after(text, "sat=")),
            receiver: number(token_after(text, "rcv=")),
            frequency: number(frequency),
            difference: number(rest.split_whitespace().next().unwrap_or("")),
            offset: number(token_after(text, "off=")),
            interval: number(token_after(text, "tt=")),
        }
    } else if text.starts_with("outlier rejected") {
        let (reference, satellite, kind, frequency) = parse_double_difference_head(text);
        RtkMessage::OutlierRejected {
            reference,
            satellite,
            code: kind == 'P',
            frequency,
            residual: number(token_after(text, "v=")),
        }
    } else if text.starts_with("large residual") {
        let (reference, satellite, kind, frequency) = parse_double_difference_head(text);
        RtkMessage::LargeResidual {
            reference,
            satellite,
            kind,
            frequency,
            residual: number(token_after(text, "v=")),
            sigma: number(token_after(text, "sig=")),
        }
    } else if text.starts_with("initial base station position error") {
        RtkMessage::BaseStationPositionError
    } else if text.starts_with("age of differential error") {
        RtkMessage::AgeOfDifferentialError {
            age: number(token_after(text, "age=")),
        }
    } else if text.starts_with("no common satellite") {
        RtkMessage::NoCommonSatellite
    } else if text.starts_with("rover initial position error") {
        RtkMessage::RoverPositionError
    } else if text.starts_with("not enough double-differenced residual") {
        RtkMessage::NotEnoughDoubleDifferences {
            count: number(token_after(text, "n=")),
        }
    } else if text.starts_with("filter error") {
        RtkMessage::FilterError {
            info: number(token_after(text, "info=")),
        }
    } else if let Some(rest) = text.strip_prefix("point pos error (") {
        RtkMessage::PointPositionError(parse_point_error_message(
            rest.trim_end().trim_end_matches(')'),
        ))
    } else if text.starts_with("no base station observation data for rtk") {
        RtkMessage::NoBaseObservations
    } else {
        panic!("unknown message in the trace extract: {text:?}")
    }
}

/// One line `3 sat=...` of a trace extract (line kind (e), `src/rtkpos.c:1418-1420`): one
/// double difference that passed the outlier test, in one pass of `ddres`.
#[derive(Clone, Debug, PartialEq)]
pub struct RtkDoubleDifference {
    /// The reference satellite (the C satellite number).
    pub reference: u8,
    /// The other satellite (the C satellite number).
    pub satellite: u8,
    /// A pseudorange (`P`) and not a carrier phase (`L`).
    pub code: bool,
    /// Frequency, 1 based.
    pub frequency: u8,
    /// The double-difference residual `v` (m).
    pub residual: f64,
    /// Variance `R` of the reference satellite (m2).
    pub reference_variance: f64,
    /// Variance `R` of the other satellite (m2).
    pub satellite_variance: f64,
    /// Inter-channel bias term `icb` (m).
    pub icbias: f64,
    /// Lock count of the other satellite.
    pub lock: i32,
    /// The phase bias state `x` of the other satellite and frequency.
    pub bias: f64,
    /// Its variance `P`.
    pub bias_variance: f64,
}

/// One line of an epoch of a trace extract, after the line `3 rtkpos`.
#[derive(Clone, Debug, PartialEq)]
pub enum RtkTraceLine {
    /// (b) `2 <hh:mm:ss.ss>: <message>`: the time text and the message.
    Message { time: String, message: RtkMessage },
    /// (c) `2 reset rtk position due to large variance: var=<f>`.
    PositionReset { variance: f64 },
    /// (d) `3 udbias : obs outage counter overflow (sat=<n> L<k> n=<count>)`.
    OutageReset {
        satellite: u8,
        frequency: u8,
        count: u32,
    },
    /// (e) a double difference.
    DoubleDifference(RtkDoubleDifference),
    /// (f) `3 constbl : baseline len   v=<f> R=<f>`.
    BaselineConstraint { residual: f64, variance: f64 },
}

/// One epoch of a trace extract: the line `3 rtkpos` and the lines up to the next one.
#[derive(Clone, Debug, PartialEq)]
pub struct RtkTraceEpoch {
    /// The time text `yyyy/mm/dd hh:mm:ss.sss` of the first rover record.
    pub time: String,
    /// The number of records (rover and base) that `rtkpos` got.
    pub records: usize,
    /// The lines of the epoch in the order of the file.
    pub lines: Vec<RtkTraceLine>,
}

fn parse_double_difference_line(line: &str) -> RtkDoubleDifference {
    let (reference, satellite, kind, frequency) = parse_double_difference_head(line);
    let variances = line
        .split_once("R=")
        .expect("R=")
        .1
        .split("icb=")
        .next()
        .unwrap_or("");
    let mut variances = variances.split_whitespace();
    RtkDoubleDifference {
        reference,
        satellite,
        code: kind == 'P',
        frequency,
        residual: number(value_after(line, " v=")),
        reference_variance: number(variances.next().unwrap_or("")),
        satellite_variance: number(variances.next().unwrap_or("")),
        icbias: number(value_after(line, "icb=")),
        lock: number(value_after(line, "lock=")),
        bias: number(value_after(line, " x=")),
        bias_variance: number(value_after(line, " P=")),
    }
}

/// Parses a trace extract of a run of section 14 (filter A, B or C). The first line is a line
/// `3 rtkpos`. Panics on a line of another kind.
pub fn parse_rtk_trace_extract(text: &str) -> Vec<RtkTraceEpoch> {
    let mut epochs: Vec<RtkTraceEpoch> = Vec::new();
    for line in text.lines() {
        if let Some(rest) = line.strip_prefix("3 rtkpos  : time=") {
            let (time, _) = rest.split_once(" n=").expect("n=");
            epochs.push(RtkTraceEpoch {
                time: time.to_string(),
                records: number(value_after(rest, " n=")),
                lines: Vec::new(),
            });
            continue;
        }
        let epoch = epochs.last_mut().expect("a line 3 rtkpos first");
        let parsed = if let Some(rest) =
            line.strip_prefix("2 reset rtk position due to large variance: var=")
        {
            RtkTraceLine::PositionReset {
                variance: number(rest),
            }
        } else if let Some(rest) = line.strip_prefix("3 udbias : obs outage counter overflow (") {
            RtkTraceLine::OutageReset {
                satellite: number(token_after(rest, "sat=")),
                frequency: number(token_after(rest, " L")),
                count: number(token_after(rest, " n=")),
            }
        } else if line.starts_with("3 sat=") {
            RtkTraceLine::DoubleDifference(parse_double_difference_line(line))
        } else if line.starts_with("3 constbl : baseline len") {
            RtkTraceLine::BaselineConstraint {
                residual: number(value_after(line, " v=")),
                variance: number(value_after(line, " R=")),
            }
        } else if let Some(rest) = line.strip_prefix("2 ") {
            let (time, message) = rest
                .split_once(": ")
                .unwrap_or_else(|| panic!("bad message line: {line:?}"));
            assert_eq!(time.len(), RTK_MESSAGE_TIME_LENGTH, "time text of {line:?}");
            RtkTraceLine::Message {
                time: time.to_string(),
                message: parse_rtk_message(message),
            }
        } else {
            panic!("unknown line in the trace extract: {line:?}")
        };
        epoch.lines.push(parsed);
    }
    epochs
}

/// Width of the key column of an option file: `"%-18s =%s"` of `saveopts`.
pub const CONF_KEY_WIDTH: usize = 18;

/// Reads the text of an option file as `(key, value)` pairs, in the order of the file. It
/// asserts the key column of every line.
pub fn conf_entries(text: &str) -> Vec<(String, String)> {
    text.lines()
        .map(|line| {
            let (key, value) = line.split_once('=').expect("key=value");
            assert_eq!(key.len(), CONF_KEY_WIDTH + 1, "key column of {line:?}");
            assert!(key.ends_with(' '), "key column of {line:?}");
            (key.trim().to_string(), value.to_string())
        })
        .collect()
}

/// The value of a key of an option file; panics when the key is missing.
pub fn conf_value<'a>(entries: &'a [(String, String)], key: &str) -> &'a str {
    &entries
        .iter()
        .find(|(k, _)| k == key)
        .unwrap_or_else(|| panic!("no key {key}"))
        .1
}

/// Bound of the six deviations of a kinematic RTK run (m), start value. Measured on the run
/// `gps_nodyn`. Planner of RR-68, macOS: LU of `nalgebra` 1.95e-4, a change of `R` by one
/// unit in the last place 1.71e-4. Implementer of RR-68, with the exact C inverse, macOS
/// ARM64, local stable: debug build 1.833e-4 (sdn, epoch 97), release build 4.999e-5. The
/// check passes inside 1e-3 on Linux, macOS and Windows in the CI of the head `2c7b9fb`
/// (the values are not printed there). The filter of a kinematic run is ill-conditioned, so
/// a last bit of the input moves the print by more than one print step.
pub const RTK_KINEMATIC_DEVIATION_BOUND: f64 = 1e-3;
