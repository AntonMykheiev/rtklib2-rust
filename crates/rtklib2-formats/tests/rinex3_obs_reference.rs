//! Tests of the RINEX 3 observation reader (task RR-52).
//!
//! Expected values come from three sources, named at each test:
//! - the stored trace of the C program `rnx2rtkp` built from the reference commit
//!   (`testdata/reference/spp_multi_str1_trace.txt`, task RR-48);
//! - the lines of the stored input file
//!   `testdata/rinex/STR100AUS_R_20263000000_01H_30S_MO.rnx`, counted by the tests as
//!   text, not by the reader;
//! - the C source of the reference commit (`src/rinex.c`, `src/rtkcmn.c`) and the
//!   RINEX 3.04 document, for the rules.

mod common;

use common::{MultiTraceExtract, read_multi_trace_extract, satellite_of_c_number, testdata};
use rtklib2_core::obs::{CodeSelection, ObsEpoch};
use rtklib2_core::sat::{Satellite, System};
use rtklib2_core::signal::Code;
use rtklib2_core::time::Time;
use rtklib2_formats::Error;
use rtklib2_formats::rinex::{RinexObs, read_obs, read_obs_file};
use std::sync::OnceLock;

/// Bound of the pseudorange difference (m): the trace prints 3 decimals, so the rounding
/// error is at most 0.0005; 1e-9 is a float margin (rule 3 of the task). `untested`: the
/// measured difference is printed by the test.
const PSEUDORANGE_BOUND: f64 = 0.0005 + 1e-9;

/// Bound of the time difference (s), R16 of the task RR-50: `TIME_BOUND` of S2.
const TIME_BOUND: f64 = 0.0005 + 1e-6;

/// The systems that the STR1 file has, in the order of the C satellite numbers.
const STR1_SYSTEMS: [System; 6] = [
    System::Gps,
    System::Glonass,
    System::Galileo,
    System::Qzss,
    System::BeiDou,
    System::Navic,
];

fn stored_path() -> std::path::PathBuf {
    testdata("rinex").join("STR100AUS_R_20263000000_01H_30S_MO.rnx")
}

fn stored_text() -> &'static str {
    static TEXT: OnceLock<String> = OnceLock::new();
    TEXT.get_or_init(|| std::fs::read_to_string(stored_path()).expect("stored RINEX file"))
}

fn stored_obs() -> &'static RinexObs {
    static OBS: OnceLock<RinexObs> = OnceLock::new();
    OBS.get_or_init(|| read_obs_file(stored_path()).expect("stored file reads"))
}

fn stored_trace() -> &'static MultiTraceExtract {
    static TRACE: OnceLock<MultiTraceExtract> = OnceLock::new();
    TRACE.get_or_init(read_multi_trace_extract)
}

/// The text after `END OF HEADER` of the stored file, split into lines.
fn stored_body() -> Vec<&'static str> {
    let text = stored_text();
    let (_, body) = text.split_once("END OF HEADER\n").expect("END OF HEADER");
    body.lines().collect()
}

fn system_count(obs: &RinexObs, system: System) -> usize {
    obs.epochs
        .iter()
        .flat_map(|epoch| &epoch.satellites)
        .filter(|sat| sat.satellite.system() == system)
        .count()
}

// Source of the counts: the lines of the stored file (counted here as text) and
// `testdata/reference/commands.txt` section 8 and 9: the file has 6398 records; C56 (120)
// is rejected by C `decode_obsdata` (`src/rinex.c:809-812`, BeiDou numbers are 1 to 50:
// `MAXPRNCMP`, `src/rtklib.h:211`); so `nobs=6278` in the stored trace.
#[test]
fn str1_counts_match_the_file_and_the_trace() {
    let obs = stored_obs();
    let trace = stored_trace();
    let body = stored_body();
    // Counted in the text of the file.
    let epoch_lines = body.iter().filter(|line| line.starts_with('>')).count();
    let record_lines: Vec<&str> = body
        .iter()
        .copied()
        .filter(|line| !line.starts_with('>'))
        .collect();
    let c56 = record_lines.iter().filter(|l| l.starts_with("C56")).count();
    let beidou_over_50 = record_lines
        .iter()
        .filter(|l| l.starts_with('C'))
        .filter(|l| l[1..3].trim().parse::<u8>().is_ok_and(|prn| prn > 50))
        .count();
    let navic = record_lines.iter().filter(|l| l.starts_with('I')).count();
    assert_eq!(epoch_lines, 120);
    assert_eq!(record_lines.len(), 6398);
    assert_eq!(c56, 120);
    assert_eq!(beidou_over_50, c56, "C56 is the only BeiDou id over 50");
    assert_eq!(navic, 120);
    // The result of the reader.
    let records: usize = obs.epochs.iter().map(|e| e.satellites.len()).sum();
    assert_eq!(obs.epochs.len(), epoch_lines);
    assert_eq!(obs.skipped_records, c56);
    assert_eq!(obs.skipped_records, 120);
    assert_eq!(records, record_lines.len() - c56);
    assert_eq!(records, 6278);
    assert_eq!(records, trace.extract.nobs, "nobs of the stored trace");
    for (system, letter, expected) in [
        (System::Gps, 'G', 1345),
        (System::Glonass, 'R', 1127),
        (System::Galileo, 'E', 920),
        (System::Qzss, 'J', 720),
        (System::BeiDou, 'C', 2046),
        (System::Navic, 'I', 120),
    ] {
        let in_text = record_lines
            .iter()
            .filter(|l| l.starts_with(letter))
            .count();
        let counted = system_count(obs, system);
        println!("{system:?}: file {in_text}, reader {counted}");
        assert_eq!(counted, expected, "{system:?}");
        let skipped = if system == System::BeiDou { c56 } else { 0 };
        assert_eq!(counted, in_text - skipped, "{system:?}");
    }
    assert_eq!(obs.version, 3.04);
}

// Source: the lines `3 satposs : teph=... n=...` of the stored trace. `teph` is the time
// of the first observation of the epoch; `n` is the number of records of the systems
// G, R, E, J, C of the epoch (the `-sys` filter leaves out NavIC, `src/postpos.c:457`).
// The sum of `n` is 6158 = 6278 - 120 (`testdata/reference/commands.txt`, section 9).
#[test]
fn str1_epochs_match_the_satposs_lines() {
    let obs = stored_obs();
    let trace = stored_trace();
    assert_eq!(trace.extract.epochs.len(), obs.epochs.len());
    let mut sum = 0;
    for (index, (epoch, expected)) in obs.epochs.iter().zip(&trace.extract.epochs).enumerate() {
        let teph = parse_teph(&expected.teph);
        assert!(
            (epoch.time - teph).abs() <= TIME_BOUND,
            "epoch {index}: {} and {}",
            epoch.time.format(3),
            expected.teph
        );
        let filtered = epoch
            .satellites
            .iter()
            .filter(|sat| sat.satellite.system() != System::Navic)
            .count();
        assert_eq!(filtered, expected.n, "epoch {index}");
        sum += filtered;
    }
    assert_eq!(sum, 6158);
}

/// The time of `yyyy/mm/dd hh:mm:ss.sss`.
fn parse_teph(text: &str) -> Time {
    let numbers: Vec<f64> = text
        .split(['/', ' ', ':'])
        .map(|part| part.parse().expect("number"))
        .collect();
    Time::from_calendar([
        numbers[0], numbers[1], numbers[2], numbers[3], numbers[4], numbers[5],
    ])
    .expect("valid time")
}

// Source: the lines `4 satposs:` of the stored trace. `pr=` is the first non-zero
// pseudorange over the slots 0 to 3 (`src/ephemeris.c:797`); the trace prints 3
// decimals. The satellite of a line comes from its C number (R17).
// The value is `transmission_pseudorange` with the code selection of the epoch, which is
// the first non-zero slot value of C `satposs`.
#[test]
fn str1_transmission_pseudorange_matches_the_satposs_lines() {
    let obs = stored_obs();
    let trace = stored_trace();
    let mut checked = 0;
    let mut largest = 0.0f64;
    for (index, (epoch, expected)) in obs.epochs.iter().zip(&trace.extract.epochs).enumerate() {
        for line in &expected.satellites {
            let satellite = satellite_of_c_number(line.sat)
                .unwrap_or_else(|| panic!("epoch {index}: C number {}", line.sat));
            let sat = epoch
                .satellites
                .iter()
                .find(|sat| sat.satellite == satellite)
                .unwrap_or_else(|| panic!("epoch {index}: no {satellite}"));
            let got = sat
                .transmission_pseudorange(epoch.code_selection.as_ref())
                .unwrap_or_else(|| panic!("epoch {index}: {satellite} has no pseudorange"));
            let difference = (got - line.pr).abs();
            largest = largest.max(difference);
            assert!(
                difference <= PSEUDORANGE_BOUND,
                "epoch {index}: {satellite}: {got} and {}",
                line.pr
            );
            checked += 1;
        }
    }
    println!("satposs lines={checked} largest pseudorange difference={largest:e} m");
    assert_eq!(checked, 5971);
}

/// The selection of the epoch (all epochs of the stored file have the same one).
fn selection_of(epoch: &ObsEpoch) -> &CodeSelection {
    epoch.code_selection.as_ref().expect("a code selection")
}

/// The selected codes of the stored file for the indexes 0 to 3 (planner hand check of the
/// header lines 12 to 22 of the file with the rule of `set_index`, `src/rinex.c:1026-1032`
/// and the strings of `src/rtkcmn.c:271-277`; `testdata/reference/commands.txt`).
const STR1_SELECTION: [(System, [Option<Code>; 4]); 6] = [
    (
        System::Gps,
        [Some(Code::L1C), Some(Code::L2W), Some(Code::L5Q), None],
    ),
    (
        System::Glonass,
        [Some(Code::L1C), Some(Code::L2C), Some(Code::L3Q), None],
    ),
    (
        System::Galileo,
        [
            Some(Code::L1C),
            Some(Code::L7Q),
            Some(Code::L5Q),
            Some(Code::L6X),
        ],
    ),
    (
        System::Qzss,
        [Some(Code::L1C), Some(Code::L2L), Some(Code::L5Q), None],
    ),
    (
        System::BeiDou,
        [
            Some(Code::L2I),
            Some(Code::L7I),
            Some(Code::L5P),
            Some(Code::L6I),
        ],
    ),
    (System::Navic, [Some(Code::L5A), None, None, None]),
];

// Rule 4: every epoch has the same selection, equal to the table; the index 4 has none.
// The table is checked here against the lines of the header of the stored file too: the
// codes of its `C` types are all listed, so the codes of the table must be among them.
#[test]
fn str1_every_epoch_has_the_selection_of_the_c_rule() {
    let obs = stored_obs();
    assert_eq!(obs.epochs.len(), 120);
    let first = selection_of(&obs.epochs[0]);
    for (index, epoch) in obs.epochs.iter().enumerate() {
        assert_eq!(selection_of(epoch), first, "epoch {index}");
    }
    let header_text = stored_text();
    for (system, codes) in STR1_SELECTION {
        for (index, expected) in codes.iter().enumerate() {
            assert_eq!(first.code(system, index), *expected, "{system:?} {index}");
            if let Some(code) = expected {
                // The code is a `C` type of the header line of the system.
                let type_name = format!("C{}", code.rinex());
                let line = header_text
                    .lines()
                    .find(|l| l.starts_with(system.letter()) && l.contains("SYS / # / OBS TYPES"))
                    .expect("type line");
                let all_lines: String = header_text
                    .lines()
                    .skip_while(|l| *l != line)
                    .take_while(|l| l.contains("SYS / # / OBS TYPES"))
                    .collect();
                assert!(all_lines.contains(&type_name), "{system:?} {type_name}");
            }
        }
        assert_eq!(first.code(system, 4), None, "{system:?}");
    }
    assert_eq!(first.code(System::Sbas, 0), None);
}

// Rule 4, counts. A record counts when the selected code of its system and the index has
// no pseudorange while another code of the same index has one. Expected at index 0:
// QZSS 360 (J04, J08, J09: 120 each; no C1C in the file) and GLONASS 1 (R02 at 00:03:30,
// only C1P): `testdata/reference/commands.txt` and the measurement of the planner. The
// selection gives no value for them, the per-satellite rule gives one. The stored trace
// has no `4 satposs` line for R02 (C number 34) at 00:03:30: C has no slot value there.
// The counts of the indexes 1 to 3 are printed (S4 needs them), with the counts of the
// records where `best_pseudorange` gives a code without a priority (0 at index 0, by the
// amendment of the comment "Start").
#[test]
fn str1_slot_value_counts_per_frequency_index() {
    let obs = stored_obs();
    let trace = stored_trace();
    println!("system index: selected code, records, selection has no value but another code has,");
    println!("best_pseudorange gives a code without priority");
    for system in STR1_SYSTEMS {
        for index in 0..CodeSelection::FREQUENCY_INDEXES {
            let mut records = 0;
            let mut blank = 0;
            let mut without_priority = 0;
            let mut cases: std::collections::BTreeMap<String, usize> = Default::default();
            for epoch in &obs.epochs {
                let selection = Some(selection_of(epoch));
                for sat in epoch
                    .satellites
                    .iter()
                    .filter(|sat| sat.satellite.system() == system)
                {
                    records += 1;
                    let by_selection = sat.pseudorange(index, selection);
                    let by_satellite = sat.pseudorange(index, None);
                    if by_selection.is_none() && by_satellite.is_some() {
                        blank += 1;
                        *cases.entry(sat.satellite.to_string()).or_default() += 1;
                    }
                    if by_satellite.is_some_and(|(code, _)| code.priority(system).is_none()) {
                        without_priority += 1;
                    }
                    if let (Some((code, _)), Some(selected)) =
                        (by_selection, selection.and_then(|s| s.code(system, index)))
                    {
                        assert_eq!(code, selected);
                    }
                }
            }
            println!(
                "{system:?} index {index}: {:?}, records {records}, blank {blank} {cases:?}, \
                 no priority {without_priority}",
                selection_of(&obs.epochs[0]).code(system, index)
            );
            if index == 0 {
                let expected: &[(&str, usize)] = match system {
                    System::Qzss => &[("J04", 120), ("J08", 120), ("J09", 120)],
                    System::Glonass => &[("R02", 1)],
                    _ => &[],
                };
                let expected: std::collections::BTreeMap<String, usize> = expected
                    .iter()
                    .map(|(id, count)| ((*id).to_string(), *count))
                    .collect();
                assert_eq!(cases, expected, "{system:?}");
                assert_eq!(without_priority, 0, "{system:?}");
            }
        }
    }
    // R02 at 00:03:30 (epoch 7): a value for the per-satellite rule only, and no line in
    // the trace.
    let epoch = &obs.epochs[7];
    assert_eq!(epoch.time.format(3), "2026/10/27 00:03:30.000");
    let r02 = Satellite::new(System::Glonass, 2).unwrap();
    assert_eq!(satellite_of_c_number(34), Some(r02));
    let sat = epoch
        .satellites
        .iter()
        .find(|s| s.satellite == r02)
        .unwrap();
    assert_eq!(sat.pseudorange(0, Some(selection_of(epoch))), None);
    assert_eq!(
        sat.pseudorange(0, None).map(|(code, _)| code),
        Some(Code::L1P)
    );
    assert!(
        trace.extract.epochs[7]
            .satellites
            .iter()
            .all(|l| l.sat != 34)
    );
    // The J satellites: the per-satellite rule has C1L, the selection has nothing.
    let j04 = Satellite::new(System::Qzss, 196).unwrap();
    assert_eq!(satellite_of_c_number(99), Some(j04));
    let sat = epoch
        .satellites
        .iter()
        .find(|s| s.satellite == j04)
        .unwrap();
    assert_eq!(sat.pseudorange(0, Some(selection_of(epoch))), None);
    assert!(sat.pseudorange(0, None).is_some());
}

// ---------------------------------------------------------------------------------
// Rule tests with small texts built here.
// ---------------------------------------------------------------------------------

/// A header line: the content padded to column 60, then the label.
fn header(content: &str, label: &str) -> String {
    format!("{content:<60}{label}\n")
}

/// The line `RINEX VERSION / TYPE` of an observation file with a system letter.
fn version_line(version: &str, system: char) -> String {
    header(
        &format!("{version:>9}           OBSERVATION DATA    {system}"),
        "RINEX VERSION / TYPE",
    )
}

/// The lines `SYS / # / OBS TYPES` of one system: 13 names on a line, then continuation
/// lines (RINEX 3.04 document; C `decode_obsh`, `src/rinex.c:409-424`).
fn system_types(letter: char, names: &[&str]) -> String {
    if names.is_empty() {
        return header(&format!("{letter}  {:>3}", 0), "SYS / # / OBS TYPES");
    }
    let mut text = String::new();
    for (index, chunk) in names.chunks(13).enumerate() {
        let list: String = chunk.iter().map(|name| format!(" {name}")).collect();
        let content = if index == 0 {
            format!("{letter}  {:>3}{list}", names.len())
        } else {
            format!("{:6}{list}", "")
        };
        text.push_str(&header(&content, "SYS / # / OBS TYPES"));
    }
    text
}

/// The line `TIME OF FIRST OBS` with a time system (a blank text is a blank system).
fn first_obs(time_system: &str) -> String {
    header(
        &format!("  2026    10    27     0     0    0.0000000     {time_system}"),
        "TIME OF FIRST OBS",
    )
}

fn end_of_header() -> String {
    header("", "END OF HEADER")
}

/// The time of the first epoch of the tests, as it stands in a RINEX 3 epoch line.
const T0: &str = "2026 10 27 00 00  0.0000000";

/// The epoch line of RINEX 3: `>`, the time, the flag at column 31, the count.
fn epoch3(time: &str, flag: char, count: usize) -> String {
    format!("> {time}  {flag}{count:>3}\n")
}

/// One observation field: the value in 14 columns, the LLI and the strength digit.
fn field16(value: &str, lli: char, ssi: char) -> String {
    format!("{value:>14}{lli}{ssi}")
}

/// The fields of a record that have only values.
fn plain(values: &[&str]) -> Vec<String> {
    values.iter().map(|v| field16(v, ' ', ' ')).collect()
}

/// A RINEX 3 record: the satellite id and the fields.
fn record(id: &str, fields: &[String]) -> String {
    format!("{id}{}\n", fields.concat())
}

/// A RINEX 3 file of a version with the system letter of the header, the time system
/// of `TIME OF FIRST OBS`, the type lists and the body.
fn file(
    version: &str,
    system: char,
    time_system: &str,
    types: &[(char, &[&str])],
    body: &str,
) -> String {
    let mut text = version_line(version, system);
    for (letter, names) in types {
        text.push_str(&system_types(*letter, names));
    }
    text.push_str(&first_obs(time_system));
    text.push_str(&end_of_header());
    text.push_str(body);
    text
}

fn parse(text: &str) -> Result<RinexObs, Error> {
    read_obs(text.as_bytes())
}

fn gps_c1c_file(version: &str, system: char, time_system: &str, time: &str) -> String {
    let body = [
        epoch3(time, '0', 1),
        record("G01", &plain(&["20000000.000"])),
    ]
    .concat();
    file(version, system, time_system, &[('G', &["C1C"][..])], &body)
}

fn sat(system: System, prn: u8) -> Satellite {
    Satellite::new(system, prn).unwrap()
}

fn expect_header_error(text: &str, expected_line: usize, expected_reason: &str) {
    match parse(text) {
        Err(Error::Header { line, reason }) => {
            assert_eq!(line, expected_line, "{text}");
            assert!(reason.contains(expected_reason), "{reason}");
        }
        other => panic!("expected a Header error at line {expected_line}, got {other:?}"),
    }
}

fn expect_record_error(text: &str, expected_line: usize) {
    match parse(text) {
        Err(Error::Record { line, .. }) => assert_eq!(line, expected_line, "{text}"),
        other => panic!("expected a Record error at line {expected_line}, got {other:?}"),
    }
}

// Rule source: `readrnxobs`, `src/rinex.c:1170`: for the time system UTC (GLONASS time)
// the time of each record becomes `utc2gpst(time)`. The expected leap seconds are the
// values of the leap second table of IERS: GPST minus UTC is 13 s from 1999-01-01, 17 s
// from 2015-07-01 and 18 s from 2017-01-01 (the UTC second 2016-12-31 23:59:60 is the
// leap second). GPS, Galileo and QZSS times are not changed by C.
#[test]
fn glonass_time_is_converted_with_the_leap_seconds() {
    for (time, expected) in [
        (T0, "2026/10/27 00:00:18.000"),
        ("2016 12 31 23 59 59.0000000", "2017/01/01 00:00:16.000"),
        ("2017 01 01 00 00  0.0000000", "2017/01/01 00:00:18.000"),
        ("2026 10 27 00 00  0.5000000", "2026/10/27 00:00:18.500"),
    ] {
        let obs = parse(&gps_c1c_file("3.04", 'M', "GLO", time)).unwrap();
        assert_eq!(obs.epochs[0].time.format(3), expected, "{time}");
    }
    // The same text with another time system is not changed: the two inputs differ by
    // the 18 s only because of the time system.
    for time_system in ["GPS", "GAL", "QZS", ""] {
        let obs = parse(&gps_c1c_file("3.04", 'M', time_system, T0)).unwrap();
        assert_eq!(obs.epochs[0].time.format(3), "2026/10/27 00:00:00.000");
    }
    // The system letter of the version line gives the default time system: R is UTC
    // (`src/rinex.c:701`), E and J are kept as they are, S and M are GPS time.
    for (letter, expected) in [
        ('R', "2026/10/27 00:00:18.000"),
        ('E', "2026/10/27 00:00:00.000"),
        ('J', "2026/10/27 00:00:00.000"),
        ('S', "2026/10/27 00:00:00.000"),
        ('G', "2026/10/27 00:00:00.000"),
    ] {
        let obs = parse(&gps_c1c_file("3.04", letter, "", T0)).unwrap();
        assert_eq!(obs.epochs[0].time.format(3), expected, "{letter}");
    }
    // `TIME OF FIRST OBS` replaces the default of the version line (`src/rinex.c:477`).
    let obs = parse(&gps_c1c_file("3.04", 'R', "GPS", T0)).unwrap();
    assert_eq!(obs.epochs[0].time.format(3), "2026/10/27 00:00:00.000");
}

// The same rule for RINEX 2: a GLONASS file (letter R) has UTC (`src/rinex.c:701`); in
// 2005 GPST minus UTC is 13 s.
#[test]
fn glonass_time_is_converted_in_a_rinex_2_file_too() {
    let text = |letter: &str| {
        [
            header(
                &format!("     2.10           OBSERVATION DATA    {letter}"),
                "RINEX VERSION / TYPE",
            ),
            header("     1    C1", "# / TYPES OF OBSERV"),
            header("", "END OF HEADER"),
            " 05  4  2  0  0  0.0000000  0  1R 3\n".to_string(),
            format!("{}\n", field16("20000000.000", ' ', ' ')),
        ]
        .concat()
    };
    let obs = parse(&text("R (GLONASS)")).unwrap();
    assert_eq!(obs.epochs[0].time.format(3), "2005/04/02 00:00:13.000");
    let obs = parse(&text("M (MIXED)")).unwrap();
    assert_eq!(obs.epochs[0].time.format(3), "2005/04/02 00:00:00.000");
}

// Known difference D4: BeiDou time and NavIC time give a header error (C keeps them
// without a conversion, `src/rinex.c:1170`). Lines of the text: version 1, one type
// line 2, `TIME OF FIRST OBS` 3, `END OF HEADER` 4.
#[test]
fn beidou_and_navic_time_give_a_header_error() {
    for (system, time_system, reason) in [
        ('M', "BDT", "BeiDou"),
        ('M', "IRN", "NavIC"),
        ('C', "", "BeiDou"),
        ('I', "", "NavIC"),
    ] {
        let text = gps_c1c_file("3.04", system, time_system, T0);
        expect_header_error(&text, 4, reason);
    }
    // The text of the time system wins over the letter: C with GPS time is read.
    assert!(parse(&gps_c1c_file("3.04", 'C', "GPS", T0)).is_ok());
}

// Source: `decode_obsh`, `src/rinex.c:426-429`: for BeiDou and the version 3.02 (within
// 1e-3) a band `1` becomes `2`; the version 3.03 and 3.04 are not changed.
#[test]
fn beidou_band_1_is_band_2_only_in_version_3_02() {
    let types = [('C', &["C1I", "L1I", "C7I"][..]), ('G', &["C1C"][..])];
    let body = [
        epoch3(T0, '0', 2),
        record(
            "C03",
            &plain(&["21000000.250", "110000000.500", "22000000.750"]),
        ),
        record("G01", &plain(&["20000000.000"])),
    ]
    .concat();
    for (version, first_code) in [
        ("3.02", Code::L2I),
        ("3.03", Code::L1I),
        ("3.04", Code::L1I),
    ] {
        let obs = parse(&file(version, 'M', "GPS", &types, &body)).unwrap();
        // The selection comes from the list after the change of the band: band 2 is
        // index 0 of BeiDou, band 1 is index 4 (not covered by the selection).
        let selection = obs.epochs[0].code_selection.expect("selection");
        let index_0 = (version == "3.02").then_some(Code::L2I);
        assert_eq!(selection.code(System::BeiDou, 0), index_0, "{version}");
        assert_eq!(selection.code(System::BeiDou, 1), Some(Code::L7I));
        // GPS is not changed.
        assert_eq!(selection.code(System::Gps, 0), Some(Code::L1C));
        let beidou = obs.epochs[0]
            .satellites
            .iter()
            .find(|s| s.satellite == sat(System::BeiDou, 3))
            .unwrap();
        assert_eq!(beidou.signals.len(), 2, "{version}");
        assert_eq!(beidou.signals[0].code, first_code, "{version}");
        assert_eq!(beidou.signals[0].pseudorange, Some(21000000.250));
        assert_eq!(beidou.signals[0].phase, Some(110000000.500));
        assert_eq!(beidou.signals[1].code, Code::L7I);
        assert_eq!(beidou.signals[1].pseudorange, Some(22000000.750));
        // The band decides the frequency index (src/rtkcmn.c:681): 2 is index 0 and 1
        // is index 4 for BeiDou.
        let index = first_code.frequency_index(System::BeiDou);
        assert_eq!(index, Some(if version == "3.02" { 0 } else { 4 }));
    }
}

// Source: `decode_obsdata`, `src/rinex.c:805-812`: an id without a satellite number is
// rejected and the next record is read. BeiDou has the numbers 1 to 50 (`MAXPRNCMP`,
// `src/rtklib.h:211`), GLONASS 1 to 27 (`MAXPRNGLO`): C50 and R27 are read, C51, C56,
// C57 and R28 are not.
#[test]
fn unknown_satellites_are_skipped_counted_and_the_next_record_is_read() {
    let types = [
        ('G', &["C1C"][..]),
        ('C', &["C1I"][..]),
        ('R', &["C1C"][..]),
    ];
    let records = [
        ("G01", "21000001.000"),
        ("C56", "22000000.000"),
        ("G02", "21000002.000"),
        ("C57", "22000001.000"),
        ("R28", "22000002.000"),
        // An unknown system letter: C `satid2no` gives 0 (`src/rtkcmn.c:498`).
        ("X05", "22000004.000"),
        ("C50", "21000050.000"),
        ("C51", "22000003.000"),
        ("R27", "21000027.000"),
        ("G03", "21000003.000"),
    ];
    let mut body = epoch3(T0, '0', records.len());
    for (id, value) in records {
        body.push_str(&record(id, &plain(&[value])));
    }
    let obs = parse(&file("3.04", 'M', "GPS", &types, &body)).unwrap();
    assert_eq!(obs.skipped_records, 5);
    let read: Vec<(Satellite, Option<f64>)> = obs.epochs[0]
        .satellites
        .iter()
        .map(|s| (s.satellite, s.signals[0].pseudorange))
        .collect();
    assert_eq!(
        read,
        [
            (sat(System::Gps, 1), Some(21000001.0)),
            (sat(System::Gps, 2), Some(21000002.0)),
            (sat(System::Gps, 3), Some(21000003.0)),
            (sat(System::Glonass, 27), Some(21000027.0)),
            (sat(System::BeiDou, 50), Some(21000050.0)),
        ]
    );
    // A file without such a record counts 0.
    let body = [epoch3(T0, '0', 1), record("G01", &plain(&["1.000"]))].concat();
    let obs = parse(&file("3.04", 'M', "GPS", &types, &body)).unwrap();
    assert_eq!(obs.skipped_records, 0);
}

// The same rule for a RINEX 2 epoch line (C: `satid2no` gives 0 for the id, so
// `decode_obsdata` rejects the record, `src/rinex.c:809-812`).
#[test]
fn unknown_satellites_are_counted_in_a_rinex_2_file_too() {
    let data = field16("20000000.000", ' ', ' ');
    let text = [
        header(
            "     2.10           OBSERVATION DATA    G (GPS)",
            "RINEX VERSION / TYPE",
        ),
        header("     1    C1", "# / TYPES OF OBSERV"),
        header("", "END OF HEADER"),
        " 05  4  2  0  0  0.0000000  0  3G 3G99G 5\n".to_string(),
        format!("{data}\n{data}\n{data}\n"),
    ]
    .concat();
    let obs = parse(&text).unwrap();
    assert_eq!(obs.skipped_records, 1);
    assert_eq!(obs.epochs[0].satellites.len(), 2);
}

// Source: `decode_obsh`, `src/rinex.c:417-423`: 13 names on a line (the column of the
// 14th name is 59, above 58), then the next line from column 7. Here 15 names for GPS:
// the last two are on a continuation line. The Galileo line after it must be read as a
// line of its own.
#[test]
fn a_system_types_line_with_a_continuation_line() {
    let gps = [
        "C1C", "L1C", "D1C", "S1C", "C2W", "L2W", "D2W", "S2W", "C2X", "L2X", "D2X", "S2X", "C5Q",
        "L5Q", "D5Q",
    ];
    let types = [('G', &gps[..]), ('E', &["C1X", "L1X"][..])];
    let values: Vec<String> = (1..=15).map(|n| format!("{}.250", n * 1000)).collect();
    let values: Vec<&str> = values.iter().map(String::as_str).collect();
    let body = [
        epoch3(T0, '0', 2),
        record("G05", &plain(&values)),
        record("E07", &plain(&["30000000.500", "31000000.500"])),
    ]
    .concat();
    let text = file("3.04", 'M', "GPS", &types, &body);
    // The header has a continuation line: the types of G are on lines 2 and 3.
    assert_eq!(text.lines().nth(2).unwrap().get(..7), Some("       "));
    let obs = parse(&text).unwrap();
    // The selection sees the types after the continuation line (C5Q is the 13th type
    // and L5Q the 14th): GPS 1C, 2W (priority 11 of "CPYWMNDLSX" against 2X with 9), 5Q.
    let selection = obs.epochs[0].code_selection.expect("selection");
    assert_eq!(selection.code(System::Gps, 0), Some(Code::L1C));
    assert_eq!(selection.code(System::Gps, 1), Some(Code::L2W));
    assert_eq!(selection.code(System::Gps, 2), Some(Code::L5Q));
    assert_eq!(selection.code(System::Galileo, 0), Some(Code::L1X));
    let g05 = &obs.epochs[0].satellites[0];
    assert_eq!(g05.satellite, sat(System::Gps, 5));
    let signal = |code: Code| g05.signals.iter().find(|s| s.code == code).unwrap();
    // The fields 13, 14 and 15 are the types of the continuation line: C5Q L5Q D5Q.
    assert_eq!(signal(Code::L5Q).pseudorange, Some(13000.25));
    assert_eq!(signal(Code::L5Q).phase, Some(14000.25));
    assert_eq!(signal(Code::L5Q).doppler, Some(15000.25));
    // The first field, and a field of the first line: C2X is the 9th field.
    assert_eq!(signal(Code::L1C).pseudorange, Some(1000.25));
    assert_eq!(signal(Code::L2X).pseudorange, Some(9000.25));
    let e07 = &obs.epochs[0].satellites[1];
    assert_eq!(e07.satellite, sat(System::Galileo, 7));
    assert_eq!(e07.signals[0].code, Code::L1X);
    assert_eq!(e07.signals[0].pseudorange, Some(30000000.5));
    assert_eq!(e07.signals[0].phase, Some(31000000.5));
}

// Source: `str2num`, `src/rtkcmn.c:1576-1592` and `decode_obsdata`, `src/rinex.c:826-837`.
// C reads the fields from the buffer of one line: `str2num` returns 0.0 when the start
// is behind the end of the string (`strlen(s)<i`, `:1583`) and stops a field at the
// end of the string (`if (!c) break`, `:1587`). `fgets` ends the line with a NUL, so C
// reads no old bytes of the buffer. So a missing field is blank, and a field cut in the
// middle gives the digits that are there. This is the same as the reader; no difference.
#[test]
fn a_field_after_the_end_of_a_short_line_is_blank() {
    let types = [('G', &["C1C", "L1C", "D1C"][..])];
    let body = [
        epoch3(T0, '0', 4),
        record("G01", &plain(&["1001.000", "2001.000", "3001.000"])),
        // One field, the others start behind the end of the line.
        record("G02", &plain(&["1002.000"])),
        // The first field is cut inside its 14 columns: the digits that are there.
        "G03   1003.5\n".to_string(),
        // No field at all.
        "G04\n".to_string(),
    ]
    .concat();
    let obs = parse(&file("3.04", 'M', "GPS", &types, &body)).unwrap();
    let sats = &obs.epochs[0].satellites;
    assert_eq!(sats.len(), 4);
    let values = |index: usize| {
        let signals = &sats[index].signals;
        (
            signals.len(),
            signals.first().and_then(|s| s.pseudorange),
            signals.first().and_then(|s| s.phase),
            signals.first().and_then(|s| s.doppler),
        )
    };
    assert_eq!(values(0), (1, Some(1001.0), Some(2001.0), Some(3001.0)));
    assert_eq!(values(1), (1, Some(1002.0), None, None));
    assert_eq!(values(2), (1, Some(1003.5), None, None));
    assert_eq!(values(3), (0, None, None, None));
}

// Source: `decode_obsdata`, `src/rinex.c:834` (`lli=str2num(buff,j+14,1)&3`) and `:914`
// (`val[i]==0.0&&lli[i]==0` is skipped). A field with a blank value and an LLI digit
// whose low two bits are 0 (4) is empty; digits 1, 3 and 5 are not. The reader stores
// the whole digit (the S2 rule of `SignalObs::lli`; C keeps only the low two bits).
#[test]
fn lli_low_two_bits_decide_whether_a_field_is_empty() {
    let types = [('G', &["L1C", "L2W"][..])];
    let lli = |value: &str, digit: char| field16(value, digit, ' ');
    let blank = || field16("", ' ', ' ');
    let body = [
        epoch3(T0, '0', 6),
        // G01: L1C blank with LLI 4: empty; L2W has a value.
        record("G01", &[lli("", '4'), lli("2001.000", ' ')]),
        // G02: blank value, LLI 1: a signal without a phase.
        record("G02", &[lli("", '1'), blank()]),
        // G03: blank value, LLI 5 (low bits 01): kept, the digit is stored.
        record("G03", &[lli("", '5'), blank()]),
        // G04: a value with LLI 4: the value is stored with its digit.
        record("G04", &[lli("1004.000", '4'), blank()]),
        // G05: the value 0.000 without LLI: empty.
        record("G05", &[lli("0.000", ' '), blank()]),
        // G06: the value 0.000 with LLI 1: a signal without a phase.
        record("G06", &[lli("0.000", '1'), blank()]),
    ]
    .concat();
    let obs = parse(&file("3.04", 'M', "GPS", &types, &body)).unwrap();
    let find = |prn: u8| -> Vec<(Code, Option<f64>, u8)> {
        obs.epochs[0]
            .satellites
            .iter()
            .find(|s| s.satellite == sat(System::Gps, prn))
            .unwrap()
            .signals
            .iter()
            .map(|s| (s.code, s.phase, s.lli))
            .collect()
    };
    assert_eq!(find(1), [(Code::L2W, Some(2001.0), 0)]);
    assert_eq!(find(2), [(Code::L1C, None, 1)]);
    assert_eq!(find(3), [(Code::L1C, None, 5)]);
    assert_eq!(find(4), [(Code::L1C, Some(1004.0), 4)]);
    assert_eq!(find(5), []);
    assert_eq!(find(6), [(Code::L1C, None, 1)]);
}

// Source: `sortobs`, `src/rtkcmn.c:3118-3128`: a record with the same satellite and time
// as the last kept one is dropped. Which one C keeps is not defined (`qsort` is not
// stable); the reader keeps the first of the file. The two G05 records differ in the
// value, and a record of another satellite stands between them.
#[test]
fn two_records_of_one_satellite_in_an_epoch_keep_the_first() {
    let types = [('G', &["C1C"][..])];
    let body = [
        epoch3(T0, '0', 4),
        record("G07", &plain(&["7.000"])),
        record("G05", &plain(&["1.000"])),
        record("G03", &plain(&["3.000"])),
        record("G05", &plain(&["2.000"])),
    ]
    .concat();
    let obs = parse(&file("3.04", 'M', "GPS", &types, &body)).unwrap();
    let read: Vec<(u8, Option<f64>)> = obs.epochs[0]
        .satellites
        .iter()
        .map(|s| (s.satellite.prn(), s.signals[0].pseudorange))
        .collect();
    assert_eq!(read, [(3, Some(3.0)), (5, Some(1.0)), (7, Some(7.0))]);
    assert_eq!(obs.skipped_records, 0);
}

// Rule of K8 for RINEX 3: the count of an epoch line with flag 4 is the number of header
// lines that follow (RINEX 3.04 document); a `SYS / # / OBS TYPES` line changes the
// types of its system only. Here G changes from C1C L1C to C2W, E keeps C1X L1X. The
// epoch line of the special record has a blank time.
#[test]
fn a_flag_4_record_changes_the_types_of_one_system() {
    let types = [('G', &["C1C", "L1C"][..]), ('E', &["C1X", "L1X"][..])];
    let blank_time_epoch = format!(">{:28}  4  1\n", "");
    let body = [
        epoch3(T0, '0', 2),
        record("G01", &plain(&["1001.000", "2001.000"])),
        record("E01", &plain(&["3001.000", "4001.000"])),
        blank_time_epoch,
        system_types('G', &["C2W"]),
        epoch3("2026 10 27 00 00 30.0000000", '0', 2),
        record("G01", &plain(&["1002.000"])),
        record("E01", &plain(&["3002.000", "4002.000"])),
    ]
    .concat();
    let obs = parse(&file("3.04", 'M', "GPS", &types, &body)).unwrap();
    assert_eq!(obs.epochs.len(), 2);
    let signals = |epoch: usize, system: System| {
        obs.epochs[epoch]
            .satellites
            .iter()
            .find(|s| s.satellite.system() == system)
            .unwrap()
            .signals
            .iter()
            .map(|s| (s.code, s.pseudorange, s.phase))
            .collect::<Vec<_>>()
    };
    assert_eq!(
        signals(0, System::Gps),
        [(Code::L1C, Some(1001.0), Some(2001.0))]
    );
    assert_eq!(signals(1, System::Gps), [(Code::L2W, Some(1002.0), None)]);
    let galileo = [(Code::L1X, Some(3001.0), Some(4001.0))];
    assert_eq!(signals(0, System::Galileo), galileo);
    assert_eq!(
        signals(1, System::Galileo),
        [(Code::L1X, Some(3002.0), Some(4002.0))]
    );
}

// Known difference K8 (point 5), for RINEX 3: the continuation lines of a special record
// are lines of its count. The flag 4 record below has count 2: the line of G and its
// continuation line (14 names). C would read one more line (`src/rinex.c:1120-1125`
// counts the outer lines only). Flag 5 skips its lines (K8, point 3).
#[test]
fn flags_4_and_5_count_all_their_lines_in_a_rinex_3_file() {
    let names: Vec<String> = ["C1C", "L1C", "D1C", "S1C", "C2W", "L2W", "D2W", "S2W"]
        .iter()
        .chain(["C2X", "L2X", "D2X", "S2X", "C5Q", "L5Q"].iter())
        .map(|name| (*name).to_string())
        .collect();
    let names: Vec<&str> = names.iter().map(String::as_str).collect();
    assert_eq!(names.len(), 14);
    let values: Vec<String> = (1..=14).map(|n| format!("{n}.000")).collect();
    let values: Vec<&str> = values.iter().map(String::as_str).collect();
    let body = [
        // Flag 5: two lines of an event, skipped.
        epoch3(T0, '5', 2),
        "EVENT LINE ONE\n".to_string(),
        "EVENT LINE TWO\n".to_string(),
        // Flag 4: two lines (the type line and its continuation line).
        epoch3(T0, '4', 2),
        system_types('G', &names),
        epoch3(T0, '0', 1),
        record("G09", &plain(&values)),
    ]
    .concat();
    let obs = parse(&file("3.04", 'M', "GPS", &[('G', &["C1C"][..])], &body)).unwrap();
    assert_eq!(obs.epochs.len(), 1);
    let g09 = &obs.epochs[0].satellites[0];
    let l5q = g09.signals.iter().find(|s| s.code == Code::L5Q).unwrap();
    // The 13th and the 14th field are on the continuation line: C5Q and L5Q.
    assert_eq!(l5q.pseudorange, Some(13.0));
    assert_eq!(l5q.phase, Some(14.0));
}

// Source: `sortobs`, `src/rtkcmn.c:3097-3104` (time, receiver, satellite number) and the
// order of the C satellite numbers (R17: GPS, GLONASS, Galileo, QZSS, BeiDou, NavIC).
// The epochs and the records stand in the reverse order in the file.
#[test]
fn epochs_and_records_come_out_in_time_and_satellite_order() {
    let types = [
        ('G', &["C1C"][..]),
        ('R', &["C1C"][..]),
        ('E', &["C1X"][..]),
        ('J', &["C1C"][..]),
        ('C', &["C1I"][..]),
        ('I', &["C5A"][..]),
    ];
    let one = plain(&["1.000"]);
    let body = [
        epoch3("2026 10 27 00 00 30.0000000", '0', 3),
        record("E01", &one),
        record("R03", &one),
        record("G05", &one),
        epoch3(T0, '0', 5),
        record("J02", &one),
        record("C02", &one),
        record("I01", &one),
        record("G02", &one),
        record("G01", &one),
    ]
    .concat();
    let obs = parse(&file("3.04", 'M', "GPS", &types, &body)).unwrap();
    let ids: Vec<Vec<String>> = obs
        .epochs
        .iter()
        .map(|e| {
            e.satellites
                .iter()
                .map(|s| s.satellite.to_string())
                .collect()
        })
        .collect();
    assert_eq!(
        ids,
        [
            vec!["G01", "G02", "J02", "C02", "I01"],
            vec!["G05", "R03", "E01"]
        ]
    );
    assert_eq!(obs.epochs[0].time.format(0), "2026/10/27 00:00:00");
    assert_eq!(obs.epochs[1].time.format(0), "2026/10/27 00:00:30");
}

// The stored STR1 header has no INTERVAL and no TIME OF LAST OBS line (commands.txt
// section 8). Both are optional (`src/rinex.c:475`, `:484`); lines that the reader does
// not use must not change the result.
#[test]
fn a_header_without_interval_and_last_obs_reads() {
    let types = [('G', &["C1C"][..])];
    let body = [epoch3(T0, '0', 1), record("G01", &plain(&["1.000"]))].concat();
    let plain_text = file("3.04", 'M', "GPS", &types, &body);
    let extra: String = [
        header("     30.000", "INTERVAL"),
        header(
            "  2026    10    27     0    59   30.0000000     GPS",
            "TIME OF LAST OBS",
        ),
        header(
            "  8 R01  1 R02 -4 R14 -7 R15  0 R16 -1 R17  4 R18 -3 R24  2",
            "GLONASS SLOT / FRQ #",
        ),
        header("G L1C", "SYS / PHASE SHIFT"),
        header("    18", "LEAP SECONDS"),
        header("DBHZ", "SIGNAL STRENGTH UNIT"),
        header(
            "(00000000581774802943110004) Septentrio proprietary",
            "COMMENT",
        ),
    ]
    .concat();
    let with_extra =
        plain_text.replacen(&end_of_header(), &format!("{extra}{}", end_of_header()), 1);
    assert_ne!(plain_text, with_extra);
    assert_eq!(parse(&plain_text).unwrap(), parse(&with_extra).unwrap());
    assert_eq!(parse(&plain_text).unwrap().epochs.len(), 1);
}

// Decision D9 and the version range: 3.00 to 3.05 are read; RINEX 4 and the numbers
// between 2.99 and 3.00 give `UnsupportedVersion` (C reads any version above 2.99 with
// the version 3 rules, `src/rinex.c:771`).
#[test]
fn versions_3_00_to_3_05_are_read_and_others_are_not() {
    for version in ["3.00", "3.01", "3.02", "3.03", "3.04", "3.05", "2.99"] {
        let types = [('G', &["C1C"][..])];
        let text = if version == "2.99" {
            [
                header(
                    "     2.99           OBSERVATION DATA    G (GPS)",
                    "RINEX VERSION / TYPE",
                ),
                header("     1    C1", "# / TYPES OF OBSERV"),
                header("", "END OF HEADER"),
            ]
            .concat()
        } else {
            file(version, 'M', "GPS", &types, "")
        };
        let obs = parse(&text).unwrap_or_else(|error| panic!("{version}: {error}"));
        assert_eq!(obs.version, version.parse::<f64>().unwrap());
        assert!(obs.epochs.is_empty());
    }
    for version in ["3.06", "4.00", "4.02", "2.995", "9.99"] {
        let text = file(version, 'M', "GPS", &[('G', &["C1C"][..])], "");
        match parse(&text) {
            Err(Error::UnsupportedVersion { version: found }) => {
                assert_eq!(found, version.parse::<f64>().unwrap());
            }
            other => panic!("{version}: {other:?}"),
        }
    }
}

// Known difference D7: a flag 4 record with `# / TYPES OF OBSERV` in a mixed RINEX 2
// file. C ends the new list only for GPS (`*tobs[0][nt]='\0'`, `src/rinex.c:472`), so the
// GLONASS list keeps the tail of the old list (for the old list C1 L1 P2 L2 and the new
// list C1 L1, GLONASS would still have P2 and L2 and read two more fields). The port
// gives both systems the new list: the GLONASS record has the signal of C1 and L1 only.
#[test]
fn d7_a_rinex_2_types_record_changes_every_system() {
    let old_types = header("     4    C1    L1    P2    L2", "# / TYPES OF OBSERV");
    let new_types = header("     2    C1    L1", "# / TYPES OF OBSERV");
    let four = |base: u32| {
        [
            field16(&format!("{}.000", base + 1), ' ', ' '),
            field16(&format!("{}.000", base + 2), ' ', ' '),
            field16(&format!("{}.000", base + 3), ' ', ' '),
            field16(&format!("{}.000", base + 4), ' ', ' '),
        ]
        .concat()
    };
    let text = [
        header(
            "     2.10           OBSERVATION DATA    M (MIXED)",
            "RINEX VERSION / TYPE",
        ),
        old_types,
        header("", "END OF HEADER"),
        " 05  4  2  0  0  0.0000000  0  2G 3R 5\n".to_string(),
        format!("{}\n{}\n", four(1000), four(2000)),
        " 05  4  2  0  0 10.0000000  4  1\n".to_string(),
        new_types,
        " 05  4  2  0  0 30.0000000  0  2G 3R 5\n".to_string(),
        format!("{}\n{}\n", four(3000), four(4000)),
    ]
    .concat();
    let obs = parse(&text).unwrap();
    assert_eq!(obs.epochs.len(), 2);
    let codes = |epoch: usize, system: System| {
        obs.epochs[epoch]
            .satellites
            .iter()
            .find(|s| s.satellite.system() == system)
            .unwrap()
            .signals
            .iter()
            .map(|s| s.code)
            .collect::<Vec<_>>()
    };
    // Before the record: C1 and L1 are one code (1C), P2 and L2 one code (2P for GLONASS
    // and 2W for GPS).
    assert_eq!(codes(0, System::Gps), [Code::L1C, Code::L2W]);
    assert_eq!(codes(0, System::Glonass), [Code::L1C, Code::L2P]);
    // After the record both systems have the new list only.
    assert_eq!(codes(1, System::Gps), [Code::L1C]);
    assert_eq!(codes(1, System::Glonass), [Code::L1C]);
    let glonass = &obs.epochs[1].satellites[1];
    assert_eq!(glonass.signals[0].pseudorange, Some(4001.0));
    assert_eq!(glonass.signals[0].phase, Some(4002.0));
}

/// A RINEX 2 file of a version with the types `C1 P1` (2.11) or `CA P1` (2.12) of GPS and
/// two satellites: G01 with both values and G02 with `P1` only.
fn rinex_2_file(version: &str, first_type: &str) -> String {
    let types = header(
        &format!("     2    {first_type}    P1"),
        "# / TYPES OF OBSERV",
    );
    [
        header(
            &format!("{version:>9}           OBSERVATION DATA    G (GPS)"),
            "RINEX VERSION / TYPE",
        ),
        types,
        header("", "END OF HEADER"),
        " 05  4  2  0  0  0.0000000  0  2G 1G 2\n".to_string(),
        format!("{}\n", plain(&["21000000.250", "21000001.500"]).concat()),
        format!("{}\n", plain(&["", "22000000.750"]).concat()),
    ]
    .concat()
}

// Rule 5 (c). Source: `convcode`, `src/rinex.c:278-281` (C1 is 1C up to 2.11),
// `:270-273` (P1 is 1W for GPS) and `:295-297` (CA is 1C from 2.12); C 850 and 858-910:
// up to 2.11 the slot is the frequency index and the better of two codes of one index
// fills it, which is `best_pseudorange` (no selection); from 2.12 the slot of `set_index`.
#[test]
fn the_selection_of_a_rinex_2_file_depends_on_the_version() {
    // 2.11: no selection; G02 has only P1 and gets a pseudorange by the per-satellite rule.
    let obs = parse(&rinex_2_file("2.11", "C1")).unwrap();
    assert_eq!(obs.epochs[0].code_selection, None);
    let g02 = &obs.epochs[0].satellites[1];
    assert_eq!(g02.satellite, sat(System::Gps, 2));
    let selection = obs.epochs[0].code_selection.as_ref();
    assert_eq!(
        g02.pseudorange(0, selection),
        Some((Code::L1W, 22000000.75))
    );
    assert_eq!(g02.transmission_pseudorange(selection), Some(22000000.75));
    // 2.12: CA is 1C, P1 is 1W; the selected code of index 0 is 1C, so G02 has no value
    // at index 0 and no transmission pseudorange, while G01 has its 1C value.
    let obs = parse(&rinex_2_file("2.12", "CA")).unwrap();
    let selection = obs.epochs[0].code_selection.expect("selection");
    assert_eq!(selection.code(System::Gps, 0), Some(Code::L1C));
    let g01 = &obs.epochs[0].satellites[0];
    let g02 = &obs.epochs[0].satellites[1];
    assert_eq!(
        g01.pseudorange(0, Some(&selection)),
        Some((Code::L1C, 21000000.25))
    );
    assert_eq!(g02.pseudorange(0, Some(&selection)), None);
    assert_eq!(g02.transmission_pseudorange(Some(&selection)), None);
    assert_eq!(g02.pseudorange(0, None), Some((Code::L1W, 22000000.75)));
    // The other systems have the list of `convcode` too: P1 is 1P for GLONASS (270-273).
    assert_eq!(selection.code(System::Glonass, 0), Some(Code::L1C));
    assert_eq!(selection.code(System::Navic, 0), None);
    // 2.11 and 2.12 are on two sides of the C test `ver<=2.11` (`src/rinex.c:850`, `:858`);
    // 2.115 is later than 2.11, so it has the selection.
    for (version, has) in [
        ("2.10", false),
        ("2.115", true),
        ("2.12", true),
        ("2.99", true),
    ] {
        let text = rinex_2_file(version, "CA");
        let obs = parse(&text).unwrap();
        assert_eq!(obs.epochs[0].code_selection.is_some(), has, "{version}");
    }
}

// Rule 5 (c): a version 3 file has a selection, in every epoch.
#[test]
fn a_rinex_3_file_has_a_selection_in_every_epoch() {
    let types = [('G', &["C1C", "L1C"][..])];
    let body = [
        epoch3(T0, '0', 1),
        record("G01", &plain(&["1.000", "2.000"])),
        epoch3("2026 10 27 00 00 30.0000000", '0', 1),
        record("G01", &plain(&["1.000", "2.000"])),
    ]
    .concat();
    let obs = parse(&file("3.04", 'M', "GPS", &types, &body)).unwrap();
    assert_eq!(obs.epochs.len(), 2);
    for epoch in &obs.epochs {
        let selection = epoch.code_selection.expect("selection");
        assert_eq!(selection.code(System::Gps, 0), Some(Code::L1C));
        assert_eq!(selection.code(System::Galileo, 0), None);
    }
}

// Rule 5 (d). Source: `readrnxobsb`, `src/rinex.c:1077-1098` (`set_index` at each call)
// and `:1120-1124` (a flag 3 or 4 record is decoded in that call, so it counts from the
// next call). The flag 4 record changes the GPS list from C1C to C2W; Galileo stays.
#[test]
fn a_flag_4_record_changes_the_selection_of_the_later_epochs_for_one_system() {
    let types = [('G', &["C1C", "L1C"][..]), ('E', &["C1X", "L1X"][..])];
    let body = [
        epoch3(T0, '0', 1),
        record("G01", &plain(&["1.000", "2.000"])),
        epoch3(T0, '4', 1),
        system_types('G', &["C2W"]),
        epoch3("2026 10 27 00 00 30.0000000", '0', 1),
        record("G01", &plain(&["1.000"])),
    ]
    .concat();
    let obs = parse(&file("3.04", 'M', "GPS", &types, &body)).unwrap();
    assert_eq!(obs.epochs.len(), 2);
    let first = obs.epochs[0].code_selection.expect("selection");
    let second = obs.epochs[1].code_selection.expect("selection");
    assert_eq!(first.code(System::Gps, 0), Some(Code::L1C));
    assert_eq!(first.code(System::Gps, 1), None);
    assert_eq!(second.code(System::Gps, 0), None);
    assert_eq!(second.code(System::Gps, 1), Some(Code::L2W));
    for index in 0..CodeSelection::FREQUENCY_INDEXES {
        assert_eq!(
            first.code(System::Galileo, index),
            second.code(System::Galileo, index)
        );
    }
    assert_eq!(second.code(System::Galileo, 0), Some(Code::L1X));
}

// The reader keeps every code of a record; the selection of the epoch decides which one
// positioning uses. The header lists C1C and C1W; the selection takes 1C (priority 14 of
// "CPYWMNSLX" against 11), so for G02 (blank C1C, a value in C1W) C has no value in the
// slot 0 (`src/rinex.c:1025-1037`), `pseudorange` with the selection gives none, and
// the per-satellite rule gives the 1W value.
#[test]
fn the_reader_keeps_all_codes_and_the_selection_decides() {
    let types = [('G', &["C1C", "C1W"][..])];
    let body = [
        epoch3(T0, '0', 2),
        record("G01", &plain(&["1001.000", "2001.000"])),
        record("G02", &plain(&["", "2002.000"])),
    ]
    .concat();
    let obs = parse(&file("3.04", 'M', "GPS", &types, &body)).unwrap();
    let selection = obs.epochs[0].code_selection.as_ref();
    let g01 = &obs.epochs[0].satellites[0];
    let g02 = &obs.epochs[0].satellites[1];
    assert_eq!(g01.signals.len(), 2);
    assert_eq!(g01.pseudorange(0, selection), Some((Code::L1C, 1001.0)));
    assert_eq!(g02.signals.len(), 1);
    assert_eq!(g02.pseudorange(0, selection), None);
    assert_eq!(g02.pseudorange(0, None), Some((Code::L1W, 2002.0)));
}

// Source: `decode_obsdata`, `src/rinex.c:833-837` and `:918-925`: value, LLI and the
// strength digit of every field; the Doppler is a `float` in C (K8 point 7: `f64` here).
// The value of S1C is the signal strength.
#[test]
fn value_lli_doppler_and_strength_of_a_field() {
    let types = [('G', &["C1C", "L1C", "D1C", "S1C"][..])];
    let fields = [
        field16("20000000.123", ' ', '7'),
        field16("105000000.456", '1', '5'),
        field16("-1234.567", ' ', ' '),
        field16("45.250", ' ', ' '),
    ];
    let body = [epoch3(T0, '0', 1), record("G11", &fields)].concat();
    let obs = parse(&file("3.04", 'M', "GPS", &types, &body)).unwrap();
    let signals = &obs.epochs[0].satellites[0].signals;
    assert_eq!(signals.len(), 1);
    let signal = &signals[0];
    assert_eq!(signal.code, Code::L1C);
    assert_eq!(signal.pseudorange, Some(20000000.123));
    assert_eq!(signal.phase, Some(105000000.456));
    assert_eq!(signal.doppler, Some(-1234.567));
    assert_eq!(signal.snr, Some(45.25));
    assert_eq!(signal.lli, 1);
}

// An unknown code (here `0Z`) gives no data, and the later fields are read at their own
// columns (`src/rinex.c:1000`, `:914`: C drops a type without a slot).
#[test]
fn a_type_with_an_unknown_code_keeps_the_columns_of_the_later_types() {
    let types = [('G', &["C0Z", "C1C", "X1C", "C2W"][..])];
    let body = [
        epoch3(T0, '0', 1),
        record("G01", &plain(&["1.000", "2.000", "3.000", "4.000"])),
    ]
    .concat();
    let obs = parse(&file("3.04", 'M', "GPS", &types, &body)).unwrap();
    let signals = &obs.epochs[0].satellites[0].signals;
    let read: Vec<(Code, Option<f64>)> = signals.iter().map(|s| (s.code, s.pseudorange)).collect();
    assert_eq!(read, [(Code::L1C, Some(2.0)), (Code::L2W, Some(4.0))]);
    // The type with the unknown code is not in the selection; the others are.
    let selection = obs.epochs[0].code_selection.expect("selection");
    assert_eq!(selection.code(System::Gps, 0), Some(Code::L1C));
    assert_eq!(selection.code(System::Gps, 1), Some(Code::L2W));
}

// Known difference K7 for RINEX 3: an epoch line that does not parse gives a record
// error with the line number (C skips the line, `src/rinex.c:779-786`). The file has the
// header on the lines 1 to 4 (version, one type line, time of first obs, end).
#[test]
fn epoch_lines_that_do_not_parse_give_record_errors() {
    let types = [('G', &["C1C"][..])];
    let build = |epoch_line: &str| {
        let body = format!("{epoch_line}{}", record("G01", &plain(&["1.000"])));
        file("3.04", 'M', "GPS", &types, &body)
    };
    // No `>` at column 0 with a count.
    expect_record_error(&build("  2026 10 27 00 00  0.0000000  0  1\n"), 5);
    // The flag is not a digit.
    expect_record_error(&build("> 2026 10 27 00 00  0.0000000  x  1\n"), 5);
    // The count is not a number.
    expect_record_error(&build("> 2026 10 27 00 00  0.0000000  0 x1\n"), 5);
    // The time does not parse.
    expect_record_error(&build("> 2026 10 27 00 00  x.0000000  0  1\n"), 5);
    // A blank or zero count skips the line, as in C (`src/rinex.c:779`).
    for line in [
        "> 2026 10 27 00 00  0.0000000  0\n",
        "> 2026 10 27 00 00  0.0000000  0  0\n",
        "\n",
    ] {
        let text = format!("{}{}", build(line), epoch3(T0, '0', 1));
        // The second epoch line has no record: the file ends inside the epoch.
        let obs = parse(&text).unwrap();
        assert!(obs.epochs.len() <= 1, "{line:?}");
    }
}

// The count of the type line: a text that is not a number gives a header error with the
// line number (K7); a blank or zero count gives an empty list, as in C
// (`src/rinex.c:416-424`: the loop does not run). A system letter that is not in
// `GREJSCI` ignores the line (`src/rinex.c:410-414`).
#[test]
fn system_types_lines_that_are_not_usual() {
    let version = version_line("3.04", 'M');
    let end = end_of_header();
    let bad = header("G  xx1 C1C", "SYS / # / OBS TYPES");
    expect_header_error(&[version.clone(), bad, end.clone()].concat(), 2, "number");
    // Count 0: the system has an empty list, and its record has no signal.
    let text = [
        version.clone(),
        system_types('G', &[]),
        end.clone(),
        epoch3(T0, '0', 1),
        record("G01", &plain(&["1.000"])),
    ]
    .concat();
    let obs = parse(&text).unwrap();
    assert_eq!(obs.epochs[0].satellites.len(), 1);
    assert!(obs.epochs[0].satellites[0].signals.is_empty());
    let selection = obs.epochs[0].code_selection.expect("selection");
    assert_eq!(selection.code(System::Gps, 0), None);
    // An unknown system letter: the line is ignored, so no type list is there.
    let text = [
        version.clone(),
        header("X    1 C1C", "SYS / # / OBS TYPES"),
        end.clone(),
    ]
    .concat();
    expect_header_error(&text, 3, "SYS / # / OBS TYPES is missing");
    // No type list at all.
    expect_header_error(
        &[version, end].concat(),
        2,
        "SYS / # / OBS TYPES is missing",
    );
}

// Rule R6: bad input never panics. The synthetic file has all systems; it is cut after
// every byte, and every byte value is put in every column of a data line.
fn synthetic_file() -> String {
    let types = [
        ('G', &["C1C", "L1C", "D1C"][..]),
        ('R', &["C1C", "L1C"][..]),
        ('C', &["C1I"][..]),
    ];
    let body = [
        epoch3(T0, '0', 3),
        record("G01", &plain(&["1001.000", "2001.000", "3001.000"])),
        record("R03", &plain(&["1003.000", "2003.000"])),
        record("C56", &plain(&["1056.000"])),
        epoch3(T0, '4', 1),
        system_types('G', &["C1C"]),
        epoch3("2026 10 27 00 00 30.0000000", '0', 1),
        record("G01", &plain(&["1004.000"])),
    ]
    .concat();
    file("3.04", 'R', "GLO", &types, &body)
}

#[test]
fn a_synthetic_rinex_3_file_cut_at_every_byte_never_panics() {
    let text = synthetic_file().into_bytes();
    assert!(read_obs(text.as_slice()).is_ok());
    for end in 0..text.len() {
        let _ = read_obs(&text[..end]);
    }
}

#[test]
fn every_byte_value_in_every_column_of_a_rinex_3_line_never_panics() {
    let text = synthetic_file().into_bytes();
    let first_data = text
        .windows(4)
        .position(|w| w == b"\nG01")
        .expect("the first record")
        + 1;
    let epoch_line = text
        .windows(3)
        .position(|w| w == b"\n> ")
        .expect("an epoch line")
        + 1;
    for start in [first_data, epoch_line] {
        for column in 0..60 {
            for byte in 0..=255u8 {
                let mut changed = text.clone();
                changed[start + column] = byte;
                let _ = read_obs(changed.as_slice());
            }
        }
    }
    // A header line: every byte value in every column of the type line.
    let types_line = text
        .windows(5)
        .position(|w| w == b"\nG   ")
        .expect("a type line")
        + 1;
    for column in 0..80 {
        for byte in 0..=255u8 {
            let mut changed = text.clone();
            changed[types_line + column] = byte;
            let _ = read_obs(changed.as_slice());
        }
    }
}

#[test]
fn counts_that_are_huge_in_a_rinex_3_file_do_not_hang_or_panic() {
    let version = version_line("3.04", 'M');
    let end = end_of_header();
    // A huge count of types: the file ends in the header.
    let text = [
        version.clone(),
        header("G999999 C1C", "SYS / # / OBS TYPES"),
        end.clone(),
    ]
    .concat();
    assert!(matches!(parse(&text), Err(Error::Header { .. })));
    // A huge count of records: the file ends inside the epoch; the epoch is dropped.
    let text = [
        version,
        system_types('G', &["C1C"]),
        end,
        format!("> {T0}  0999\n"),
        record("G01", &plain(&["1.000"])),
    ]
    .concat();
    assert!(parse(&text).unwrap().epochs.is_empty());
}

#[test]
fn the_stored_file_is_read_by_a_reader_and_a_path_alike() {
    let bytes = std::fs::read(stored_path()).unwrap();
    let from_bytes = read_obs(bytes.as_slice()).unwrap();
    assert_eq!(&from_bytes, stored_obs());
    // CR LF gives the same result as LF.
    let crlf = String::from_utf8(bytes).unwrap().replace('\n', "\r\n");
    assert_eq!(&read_obs(crlf.as_bytes()).unwrap(), stored_obs());
}

// Rule 5: GAL and QZS times are not changed in a RINEX 2 file either (C converts only
// UTC, `src/rinex.c:1170`); GLO is.
#[test]
fn galileo_and_qzss_time_are_not_changed_in_a_rinex_2_file() {
    let text = |time_system: &str| {
        [
            header(
                "     2.10           OBSERVATION DATA    M (MIXED)",
                "RINEX VERSION / TYPE",
            ),
            header("     1    C1", "# / TYPES OF OBSERV"),
            header(
                &format!("  2005     4     2     0     0    0.0000000     {time_system}"),
                "TIME OF FIRST OBS",
            ),
            header("", "END OF HEADER"),
            " 05  4  2  0  0  0.0000000  0  1G 3\n".to_string(),
            format!("{}\n", field16("20000000.000", ' ', ' ')),
        ]
        .concat()
    };
    for (time_system, expected) in [
        ("GPS", "2005/04/02 00:00:00.000"),
        ("GAL", "2005/04/02 00:00:00.000"),
        ("QZS", "2005/04/02 00:00:00.000"),
        ("GLO", "2005/04/02 00:00:13.000"),
    ] {
        let obs = parse(&text(time_system)).unwrap();
        assert_eq!(obs.epochs[0].time.format(3), expected, "{time_system}");
    }
}

// Rule 5, LLI. A pseudorange field has no LLI in C results (`decode_obsdata`,
// `src/rinex.c:916-917`: C stores 0.0 for a blank pseudorange with LLI bits, and every
// C user reads 0.0 as no value, `src/ephemeris.c:797`, `src/pntpos.c:123`). So a blank
// pseudorange with the digit 1 gives no pseudorange and no signal; a blank phase with the
// digit 1 gives a signal with the LLI (see `lli_low_two_bits_decide_...`).
#[test]
fn a_blank_pseudorange_with_lli_1_gives_no_pseudorange() {
    let types = [('G', &["C1C", "C2W", "L2W"][..])];
    let body = [
        epoch3(T0, '0', 1),
        record(
            "G01",
            &[
                field16("", '1', ' '),
                field16("", '1', ' '),
                field16("", '1', ' '),
            ],
        ),
    ]
    .concat();
    let obs = parse(&file("3.04", 'M', "GPS", &types, &body)).unwrap();
    let signals = &obs.epochs[0].satellites[0].signals;
    // Only the phase type L2W has the LLI; the pseudoranges have no value.
    assert_eq!(signals.len(), 1);
    assert_eq!(signals[0].code, Code::L2W);
    assert_eq!(signals[0].pseudorange, None);
    assert_eq!(signals[0].lli, 1);
    assert_eq!(obs.epochs[0].satellites[0].best_pseudorange(0), None);
    assert_eq!(obs.epochs[0].satellites[0].best_pseudorange(1), None);
}

// Known difference K8, point 11: a type list label of the other main version is read
// over. The extra line has other types than the real list, so a reader that used it
// would give other codes.
#[test]
fn k8_a_type_list_label_of_the_other_version_is_read_over() {
    let extra = header("     2    C2    L2", "# / TYPES OF OBSERV");
    let types = [('G', &["C1C", "L1C"][..])];
    let body = [
        epoch3(T0, '0', 1),
        record("G01", &plain(&["1001.000", "2001.000"])),
    ]
    .concat();
    let plain_text = file("3.04", 'M', "GPS", &types, &body);
    let with_extra = plain_text.replacen(
        &first_obs("GPS"),
        &format!("{extra}{}", first_obs("GPS")),
        1,
    );
    assert_ne!(plain_text, with_extra);
    let obs = parse(&with_extra).unwrap();
    assert_eq!(obs, parse(&plain_text).unwrap());
    assert_eq!(obs.epochs[0].satellites[0].signals[0].code, Code::L1C);
    // A RINEX 2 file with a `SYS / # / OBS TYPES` line.
    let v2 = rinex_2_file("2.10", "C1");
    let extra = system_types('G', &["C5Q", "L5Q"]);
    let with_extra = v2.replacen(
        &header("", "END OF HEADER"),
        &format!("{extra}{}", header("", "END OF HEADER")),
        1,
    );
    assert_ne!(v2, with_extra);
    let obs = parse(&with_extra).unwrap();
    assert_eq!(obs, parse(&v2).unwrap());
    assert_eq!(obs.epochs[0].satellites[0].signals[0].code, Code::L1C);
}

// F1. Source: `src/rinex.c:850` (`p[i]=(ver<=2.11)?ind->idx[i]:ind->pos[i];`) and `:858`
// (`if (ver<=2.11) {`): a version later than 2.11, such as 2.115, uses `pos` of
// `set_index`. G02 has only the 1W type value, the selected code of index 0 is 1C, so it
// has no pseudorange at index 0.
#[test]
fn a_version_between_2_11_and_2_12_has_the_selection() {
    let obs = parse(&rinex_2_file("2.115", "C1")).unwrap();
    let selection = obs.epochs[0].code_selection.expect("selection");
    assert_eq!(selection.code(System::Gps, 0), Some(Code::L1C));
    let g01 = &obs.epochs[0].satellites[0];
    let g02 = &obs.epochs[0].satellites[1];
    assert_eq!(
        g01.pseudorange(0, Some(&selection)),
        Some((Code::L1C, 21000000.25))
    );
    assert_eq!(g02.pseudorange(0, Some(&selection)), None);
    assert_eq!(g02.transmission_pseudorange(Some(&selection)), None);
    // The old rule has no selection at 2.11.
    let old = parse(&rinex_2_file("2.11", "C1")).unwrap();
    assert_eq!(old.epochs[0].code_selection, None);
}

// F2. Source: `set_index` reads the code of every type of the list, whatever its kind
// (`src/rinex.c:999-1003`), and the priority test at `:1028` has no kind test. A list
// `C1W L1C` has the codes 1W and 1C; 1C has the higher priority, so it is selected
// although only a phase type lists it. The pseudorange of 1W is then no slot value.
#[test]
fn the_selection_counts_the_codes_of_phase_types_rinex_3() {
    let types = [('G', &["C1W", "L1C"][..])];
    let body = [
        epoch3(T0, '0', 1),
        record("G01", &plain(&["20000000.500", "1.000"])),
    ]
    .concat();
    let obs = parse(&file("3.04", 'M', "GPS", &types, &body)).unwrap();
    let selection = obs.epochs[0].code_selection.expect("selection");
    assert_eq!(selection.code(System::Gps, 0), Some(Code::L1C));
    let g01 = &obs.epochs[0].satellites[0];
    assert_eq!(g01.pseudorange(0, Some(&selection)), None);
    assert_eq!(g01.pseudorange(0, None), Some((Code::L1W, 20000000.5)));
}

// F2, RINEX 2.12. Source: `convcode` gives 1W for `P1` of GPS (`src/rinex.c:270-271`) and
// 1C for `LA` (`:295-296`); the rule is the one of the test above.
#[test]
fn the_selection_counts_the_codes_of_phase_types_rinex_2() {
    let text = [
        header(
            &format!("{:>9}           OBSERVATION DATA    G (GPS)", "2.12"),
            "RINEX VERSION / TYPE",
        ),
        header("     2    P1    LA", "# / TYPES OF OBSERV"),
        header("", "END OF HEADER"),
        " 05  4  2  0  0  0.0000000  0  1G 1\n".to_string(),
        format!("{}\n", plain(&["20000000.500", "1.000"]).concat()),
    ]
    .concat();
    let obs = parse(&text).unwrap();
    let selection = obs.epochs[0].code_selection.expect("selection");
    assert_eq!(selection.code(System::Gps, 0), Some(Code::L1C));
    let g01 = &obs.epochs[0].satellites[0];
    assert_eq!(g01.pseudorange(0, Some(&selection)), None);
    assert_eq!(g01.pseudorange(0, None), Some((Code::L1W, 20000000.5)));
}

// F7 (a), new point 12 of K8. Port result: a blank type name does not end the list, the
// later type `L1C` is read. C result: `setstr` trims the name to "" (`src/rtkcmn.c:1568`)
// and `set_index` stops at the first empty name (`src/rinex.c:999`), so C has only `C1C`.
#[test]
fn k8_a_blank_type_name_does_not_end_the_list() {
    let types = [('G', &["C1C", "   ", "L1C"][..])];
    let body = [
        epoch3(T0, '0', 1),
        record("G01", &plain(&["20000000.250", "9.000", "3.000"])),
    ]
    .concat();
    let obs = parse(&file("3.04", 'M', "GPS", &types, &body)).unwrap();
    let g01 = &obs.epochs[0].satellites[0];
    assert_eq!(g01.signals.len(), 1);
    assert_eq!(g01.signals[0].code, Code::L1C);
    assert_eq!(g01.signals[0].pseudorange, Some(20000000.25));
    assert_eq!(g01.signals[0].phase, Some(3.0));
}

// F7 (b), new point 13 of K8. Port result: the blank pseudorange field with an LLI digit
// of `P2` does not erase the value of `C2` (both are 2W in a 2.12 file). C result: the
// field passes `src/rinex.c:914` (the LLI is not 0) and `:916` writes 0.0.
#[test]
fn k8_a_blank_second_type_of_one_code_keeps_the_first_value() {
    let text = [
        header(
            &format!("{:>9}           OBSERVATION DATA    G (GPS)", "2.12"),
            "RINEX VERSION / TYPE",
        ),
        header("     2    C2    P2", "# / TYPES OF OBSERV"),
        header("", "END OF HEADER"),
        " 05  4  2  0  0  0.0000000  0  1G 1\n".to_string(),
        format!(
            "{}{}\n",
            field16("21000000.250", ' ', ' '),
            field16("", '1', ' ')
        ),
    ]
    .concat();
    let obs = parse(&text).unwrap();
    let g01 = &obs.epochs[0].satellites[0];
    assert_eq!(g01.signals.len(), 1);
    assert_eq!(g01.signals[0].code, Code::L2W);
    assert_eq!(g01.signals[0].pseudorange, Some(21000000.25));
}
