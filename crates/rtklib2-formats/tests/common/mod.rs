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

/// The asserts for one solution and its line of the `.pos` file: the same week, time, position,
/// Q, ns, deviations, and `age` and `ratio` as in the file, within the bounds above (R16).
/// `context` is written before `epoch` in each message; the difference is added to `largest`.
pub fn assert_pos_line(
    context: &str,
    index: usize,
    solution: &Solution,
    line: &PosLine,
    largest: &mut Largest,
) {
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
            *value <= DEVIATION_BOUND,
            "{context}epoch {index}: deviation {column} differs by {value}"
        );
    }
    assert!(d.age_ratio_none, "{context}epoch {index}: age and ratio");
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
