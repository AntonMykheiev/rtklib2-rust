//! Shared helpers of the tests of `rtklib2-formats`: the path of the test data and
//! the parser of the stored extract of the C trace.
//!
//! The format of the extract is owned by `testdata/reference/commands.txt` (the
//! section "Run spp_gps_0759_trace", "Kept line kinds"). This file is the one parser
//! of it; tests of other tasks use it and extend it.

// Each test crate uses a part of this module.
#![allow(dead_code)]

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
    let rest = line.strip_prefix("2 ").expect("level 2");
    let (time, _) = rest
        .split_once(": point pos error")
        .expect("point pos error");
    TracePointError {
        after_epoch,
        time: time.to_string(),
        nv: number(value_after(line, " nv=")),
        gdop: number(value_after(line, " gdop=").trim_end_matches(')')),
    }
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
    let path = testdata("reference/spp_gps_0759_trace.txt");
    let text = std::fs::read_to_string(&path)
        .unwrap_or_else(|error| panic!("cannot read {}: {error}", path.display()));
    parse_trace_extract(&text)
}
