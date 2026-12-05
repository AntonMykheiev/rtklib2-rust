//! Tests of the RINEX 2 observation reader.
//!
//! Expected values come from three sources, named at each test:
//! - the stored extract of the trace of the C program `rnx2rtkp` built from the
//!   reference commit (`testdata/reference/spp_gps_0759_trace.txt`, task RR-3);
//! - the lines of the stored input file `testdata/rinex/07590920.05o`;
//! - the C source of the reference commit (`src/rinex.c`), for the rules.

mod common;

use common::{read_trace_extract, testdata};
use rtklib2_core::obs::{ObsEpoch, SignalObs};
use rtklib2_core::sat::{Satellite, System};
use rtklib2_core::signal::Code;
use rtklib2_formats::Error;
use rtklib2_formats::rinex::{RinexObs, read_obs, read_obs_file};

/// Start value of the bound of the pseudorange difference (m): the trace prints
/// 3 decimals, so the rounding error is at most 0.0005; 1e-6 is a float margin.
/// `untested`: the measured difference is printed by the test below.
const PSEUDORANGE_BOUND: f64 = 0.0005 + 1e-6;

fn stored_file() -> Vec<u8> {
    std::fs::read(testdata("rinex/07590920.05o")).expect("stored RINEX file")
}

fn gps(prn: u8) -> Satellite {
    Satellite::new(System::Gps, prn).unwrap()
}

/// A header line: the content padded to column 60, then the label.
fn header(content: &str, label: &str) -> String {
    format!("{content:<60}{label}\n")
}

/// A RINEX 2.10 GPS observation header with the types L1 C1 L2 P2.
fn standard_header() -> String {
    [
        header(
            "     2.10           OBSERVATION DATA    G (GPS)",
            "RINEX VERSION / TYPE",
        ),
        header("     4    L1    C1    L2    P2", "# / TYPES OF OBSERV"),
        header(
            "  2005     4     2     0     0    0.0000000     GPS",
            "TIME OF FIRST OBS",
        ),
        header("", "END OF HEADER"),
    ]
    .concat()
}

fn parse(text: &str) -> Result<RinexObs, Error> {
    read_obs(text.as_bytes())
}

fn stored_obs() -> RinexObs {
    read_obs(stored_file().as_slice()).expect("stored file reads")
}

// Source: testdata/reference/spp_gps_0759_trace.txt, lines `4 readrnxobs: nobs=948`,
// the 120 lines `3 satposs : teph=... n=...` and the 948 lines `4 satposs: ... pr=...`
// (RR-3, commands.txt "Kept line kinds").
#[test]
fn stored_file_matches_the_c_trace() {
    let trace = read_trace_extract();
    let obs = stored_obs();
    assert_eq!(obs.version, 2.10);
    assert_eq!(obs.epochs.len(), 120);
    assert_eq!(obs.epochs.len(), trace.epochs.len());
    let records: usize = obs.epochs.iter().map(|e| e.satellites.len()).sum();
    assert_eq!(records, 948);
    assert_eq!(records, trace.nobs);

    let mut checked = 0;
    let mut largest = 0.0f64;
    for (index, (epoch, expected)) in obs.epochs.iter().zip(&trace.epochs).enumerate() {
        assert_eq!(epoch.time.format(3), expected.teph, "epoch {index}");
        assert_eq!(epoch.satellites.len(), expected.n, "epoch {index}");
        for line in &expected.satellites {
            let sat = epoch
                .satellites
                .iter()
                .find(|s| s.satellite == gps(line.sat))
                .unwrap_or_else(|| panic!("epoch {index}: no satellite {}", line.sat));
            let pr = sat
                .first_pseudorange()
                .unwrap_or_else(|| panic!("epoch {index}: no pseudorange of {}", line.sat));
            let difference = (pr - line.pr).abs();
            assert!(
                difference <= PSEUDORANGE_BOUND,
                "epoch {index} sat {}: {pr} against {} (difference {difference})",
                line.sat,
                line.pr
            );
            largest = largest.max(difference);
            checked += 1;
        }
    }
    println!(
        "epochs={} records={} satposs lines={} largest pseudorange difference={largest:e} m",
        obs.epochs.len(),
        records,
        checked
    );
    assert_eq!(checked, 948);
}

fn signal(code: Code, pseudorange: f64, phase: f64, lli: u8) -> SignalObs {
    SignalObs {
        code,
        pseudorange: Some(pseudorange),
        phase: Some(phase),
        doppler: None,
        snr: None,
        lli,
    }
}

// Source: lines 18 to 26 of testdata/rinex/07590920.05o (the first epoch). The header
// types are L1 C1 L2 P2 (line 12), so L1 and C1 give the code 1C and L2 and P2 give
// the code 2W (C `convcode`, `src/rinex.c:266`). The digit 4 after the L2 value is the
// LLI (column 14 of the field).
#[test]
fn first_epoch_matches_the_lines_of_the_file() {
    let obs = stored_obs();
    let first: &ObsEpoch = &obs.epochs[0];
    assert_eq!(first.time.format(3), "2005/04/02 00:00:00.000");
    // (PRN, L1, C1, L2, P2) of the lines 19 to 26.
    let rows: [(u8, f64, f64, f64, f64); 8] = [
        (3, 55923622.160, 24767686.375, 43647388.242, 24767684.822),
        (7, -691177.898, 24361933.475, -537007.140, 24361930.599),
        (8, 17984490.035, 23407378.219, 14018464.809, 23407374.320),
        (11, 7712103.227, 20311445.258, 6019854.642, 20311439.442),
        (19, 36724126.590, 22613015.950, 28621450.827, 22613010.110),
        (20, -5764048.758, 21565852.190, -4479034.461, 21565847.229),
        (24, -2292750.457, 22276378.821, -1749426.201, 22276375.748),
        (28, -5448227.324, 21543408.487, -4238014.209, 21543403.046),
    ];
    assert_eq!(first.satellites.len(), rows.len());
    for (sat, (prn, l1, c1, l2, p2)) in first.satellites.iter().zip(rows) {
        assert_eq!(sat.satellite, gps(prn));
        assert_eq!(
            sat.signals,
            vec![signal(Code::L1C, c1, l1, 0), signal(Code::L2W, p2, l2, 4)],
            "G{prn}"
        );
    }
}

/// One observation field of a data line: the value in 14 columns, the LLI and the
/// signal strength digit.
fn obs_field(value: &str, lli: char, strength: char) -> String {
    format!("{value:>14}{lli}{strength}")
}

/// A file with one epoch (flag 0) and the given satellites. Each satellite has its id
/// and the lines of its data.
fn file_with(epoch_time: &str, flag: char, satellites: &[(&str, &[&str])]) -> String {
    let ids: String = satellites.iter().map(|(id, _)| *id).collect();
    let mut text = standard_header();
    text.push_str(&format!(
        "{epoch_time}  {flag}{:>3}{ids}\n",
        satellites.len()
    ));
    for (_, lines) in satellites {
        for line in *lines {
            text.push_str(line);
            text.push('\n');
        }
    }
    text
}

const EPOCH_0: &str = " 05  4  2  0  0  0.0000000";

// Source: the C function `decode_obsdata`, `src/rinex.c:914`: a value of 0.0 is
// missing (`val[i]==0.0&&lli[i]==0`). The literal fields below are 0.000: L1 and P2.
#[test]
fn a_zero_field_is_none() {
    let line = [
        obs_field("0.000", ' ', ' '),
        obs_field("", ' ', ' '),
        obs_field("43647388.242", ' ', ' '),
        obs_field("0.000", ' ', ' '),
    ]
    .concat();
    let obs = parse(&file_with(EPOCH_0, '0', &[("G 3", &[line.as_str()])])).unwrap();
    let sat = &obs.epochs[0].satellites[0];
    assert_eq!(
        sat.signals,
        vec![SignalObs {
            code: Code::L2W,
            pseudorange: None,
            phase: Some(43647388.242),
            doppler: None,
            snr: None,
            lli: 0,
        }]
    );
    assert_eq!(sat.best_pseudorange(0), None);
    assert_eq!(sat.first_pseudorange(), None);
}

fn epoch_time(seconds: &str) -> String {
    format!(" 05  4  2  0  0{seconds:>11}")
}

/// The data line of one satellite with the values of the types L1 C1 L2 P2.
fn standard_data(l1: &str, c1: &str, l2: &str, p2: &str) -> String {
    [
        obs_field(l1, ' ', ' '),
        obs_field(c1, ' ', ' '),
        obs_field(l2, ' ', ' '),
        obs_field(p2, ' ', ' '),
    ]
    .concat()
}

const DATA: &str = "  55923622.160    24767686.375    43647388.242    24767684.822";

fn expect_record_error(text: &str, expected_line: usize) {
    match parse(text) {
        Err(Error::Record { line, .. }) => assert_eq!(line, expected_line, "{text}"),
        other => panic!("expected a Record error at line {expected_line}, got {other:?}"),
    }
}

fn expect_header_error(text: &str, expected_line: usize) {
    match parse(text) {
        Err(Error::Header { line, .. }) => assert_eq!(line, expected_line, "{text}"),
        other => panic!("expected a Header error at line {expected_line}, got {other:?}"),
    }
}

// Rule source: decision 4 of the task RR-8 and `readrnxh`, `src/rinex.c:672-712`.
#[test]
fn version_3_gives_unsupported_version() {
    let text = [
        header(
            "     3.04           OBSERVATION DATA    G (GPS)",
            "RINEX VERSION / TYPE",
        ),
        header("", "END OF HEADER"),
    ]
    .concat();
    match parse(&text) {
        Err(Error::UnsupportedVersion { version }) => assert_eq!(version, 3.04),
        other => panic!("{other:?}"),
    }
    // Below 2.00 too.
    let old = header(
        "     1.00           OBSERVATION DATA    G (GPS)",
        "RINEX VERSION / TYPE",
    );
    assert!(matches!(parse(&old), Err(Error::UnsupportedVersion { .. })));
}

// Source: the record rule of RR-8 (outcome rule 5: type `N` gives `WrongFileType`);
// the file type letter is column 20 of `RINEX VERSION / TYPE` (RINEX 2.11 document,
// header; C `readrnxh`, `src/rinex.c:693`). The blank type is the C default
// (`*type=' '`, `src/rinex.c:665`).
#[test]
fn other_file_type_gives_wrong_file_type() {
    for (letter, text) in [
        ('N', "     2.10           N: GPS NAV DATA"),
        (' ', "     2.10"),
    ] {
        let text = header(text, "RINEX VERSION / TYPE");
        match parse(&text) {
            Err(Error::WrongFileType { found }) => assert_eq!(found, letter),
            other => panic!("{other:?}"),
        }
    }
}

// Source: the record rule of RR-8 (outcome rule 5: no `END OF HEADER` gives `Header`;
// a missing `# / TYPES OF OBSERV` or `RINEX VERSION / TYPE` gives `Header`). The line
// numbers are the lines of the texts built here. The count of types is read as in C
// `decode_obsh` (`src/rinex.c:453`); a count that is not a number or is below 1 is
// the K7 rule.
#[test]
fn header_that_is_not_complete_gives_header_errors() {
    let version = header(
        "     2.10           OBSERVATION DATA    G (GPS)",
        "RINEX VERSION / TYPE",
    );
    let types = header("     4    L1    C1    L2    P2", "# / TYPES OF OBSERV");
    let end = header("", "END OF HEADER");
    // No END OF HEADER: the file ends at line 2.
    expect_header_error(&[version.clone(), types.clone()].concat(), 2);
    // An empty file.
    expect_header_error("", 1);
    // No # / TYPES OF OBSERV: reported at END OF HEADER (line 2).
    expect_header_error(&[version.clone(), end.clone()].concat(), 2);
    // No RINEX VERSION / TYPE: reported at END OF HEADER (line 2).
    expect_header_error(&[types.clone(), end.clone()].concat(), 2);
    // The number of types is not a number (line 2), is 0 or is negative.
    for count in ["    xx", "     0", "    -3"] {
        let bad = header(&format!("{count}    L1"), "# / TYPES OF OBSERV");
        expect_header_error(&[version.clone(), bad, end.clone()].concat(), 2);
    }
    // The version does not parse.
    let bad_version = header(
        "     x.10           OBSERVATION DATA    G (GPS)",
        "RINEX VERSION / TYPE",
    );
    expect_header_error(&[bad_version, types.clone(), end.clone()].concat(), 1);
    // The count is large, and the lines are not there: the file ends in the header
    // after line 2.
    let huge = header("999999    L1", "# / TYPES OF OBSERV");
    expect_header_error(&[version, huge].concat(), 2);
}

#[test]
fn time_system_other_than_gps_gives_a_header_error() {
    // Source: `decode_obsh`, `src/rinex.c:477-482`; the C reader converts UTC to GPS
    // time (`src/rinex.c:1170`), this reader does not.
    for system in ["GLO", "GAL", "QZS", "BDT", "IRN"] {
        let text = [
            header(
                "     2.10           OBSERVATION DATA    G (GPS)",
                "RINEX VERSION / TYPE",
            ),
            header("     1    C1", "# / TYPES OF OBSERV"),
            header(
                &format!("  2005     4     2     0     0    0.0000000     {system}"),
                "TIME OF FIRST OBS",
            ),
            header("", "END OF HEADER"),
        ]
        .concat();
        expect_header_error(&text, 4);
    }
    // A blank time system is GPS (the standard header has "GPS"; here it is blank).
    let blank = [
        header(
            "     2.10           OBSERVATION DATA    G (GPS)",
            "RINEX VERSION / TYPE",
        ),
        header("     1    C1", "# / TYPES OF OBSERV"),
        header(
            "  2005     4     2     0     0    0.0000000",
            "TIME OF FIRST OBS",
        ),
        header("", "END OF HEADER"),
    ]
    .concat();
    assert!(parse(&blank).is_ok());
    // A GLONASS file without a time system has UTC (`src/rinex.c:701`).
    let glonass = [
        header(
            "     2.10           OBSERVATION DATA    R (GLONASS)",
            "RINEX VERSION / TYPE",
        ),
        header("     1    C1", "# / TYPES OF OBSERV"),
        header("", "END OF HEADER"),
    ]
    .concat();
    expect_header_error(&glonass, 3);
}

// Known difference K7: C reads a letter in a number field as 0.0 (`str2num`,
// `src/rtkcmn.c:1576`) or skips the epoch line (`src/rinex.c:752-758`); this reader
// gives a Record error with the line number. The file is valid otherwise.
#[test]
fn k7_fields_that_do_not_parse_give_record_errors() {
    let header_lines = standard_header();
    let ok_epoch = |extra: &str| format!("{header_lines}{extra}");
    // Header lines 1 to 4; the epoch line is line 5, the data line is line 6.
    let data = DATA;

    // A letter in the value (C: `strtod` reads the prefix of "5592b622.160" and gives 5592.0).
    let line = data.replacen("55923622.160", "5592b622.160", 1);
    expect_record_error(
        &ok_epoch(&format!("{}  0  1G 3\n{line}\n", epoch_time("0.0000000"))),
        6,
    );
    // A letter in the LLI column of the L1 phase field (column 14).
    let mut line = data.to_string();
    line.replace_range(14..15, "x");
    expect_record_error(
        &ok_epoch(&format!("{}  0  1G 3\n{line}\n", epoch_time("0.0000000"))),
        6,
    );
    // A letter in the count (C: str2num gives 0.0 and the line is skipped).
    expect_record_error(
        &ok_epoch(&format!("{}  0  x\n", epoch_time("0.0000000"))),
        5,
    );
    // A letter in the flag.
    expect_record_error(
        &ok_epoch(&format!("{}  x  1G 3\n{data}\n", epoch_time("0.0000000"))),
        5,
    );
    // A time that does not parse (C: skips the line) and a month 13 (C: time 0).
    expect_record_error(
        &ok_epoch(&format!(" 05  4  x  0  0  0.0000000  0  1G 3\n{data}\n")),
        5,
    );
    expect_record_error(
        &ok_epoch(&format!(" 05 13  2  0  0  0.0000000  0  1G 3\n{data}\n")),
        5,
    );
    // The error line is the physical line: the second epoch, second satellite.
    let two = format!(
        "{}  0  1G 3\n{data}\n{}  0  2G 3G 7\n{data}\n{}\n",
        epoch_time("0.0000000"),
        epoch_time("30.0000000"),
        data.replacen("24767686.375", "2476768a.375", 1)
    );
    expect_record_error(&ok_epoch(&two), 9);
}

// C and Rust agree: a blank count, a count of 0 or less and a blank line are skipped
// (`src/rinex.c:752`).
#[test]
fn blank_and_non_positive_counts_skip_the_line() {
    let text = format!(
        "{}\n\n{}  0  0\n{}  0 -2\n{}  0     \n{}  0  1G 3\n{DATA}\n",
        standard_header(),
        epoch_time("0.0000000"),
        epoch_time("0.0000000"),
        epoch_time("0.0000000"),
        epoch_time("30.0000000")
    );
    let obs = parse(&text).unwrap();
    assert_eq!(obs.epochs.len(), 1);
    assert_eq!(obs.epochs[0].time.format(3), "2005/04/02 00:00:30.000");
}

// Known difference K3. C chain: `readrnxobs` stores the two records (one satellite
// each); `sortobs` (`src/rtkcmn.c:3110`) sorts them by time with the tolerance DTTOL
// = 0.025 s (`src/rtklib.h:260`); `inputobs` (`src/postpos.c:255`) puts the records
// within DTTOL of the first into one epoch. C result of this file: one epoch with G3
// and G7. This reader gives one epoch per epoch record: two epochs.
#[test]
fn k3_records_closer_than_dttol_are_not_merged() {
    let text = format!(
        "{}{}  0  1G 3\n{DATA}\n{}  0  1G 7\n{DATA}\n",
        standard_header(),
        epoch_time("0.0000000"),
        epoch_time("0.0100000")
    );
    let obs = parse(&text).unwrap();
    assert_eq!(obs.epochs.len(), 2);
    assert_eq!(obs.epochs[0].satellites.len(), 1);
    assert_eq!(obs.epochs[1].satellites.len(), 1);
    let difference = obs.epochs[1].time - obs.epochs[0].time;
    assert!((difference - 0.010).abs() < 1e-9, "{difference}");
}

#[test]
fn epochs_and_satellites_are_sorted_and_duplicates_dropped() {
    // Source: `sortobs`, `src/rtkcmn.c:3110-3128` (sort by time and satellite, drop a
    // later record with the same satellite and time).
    let first = standard_data("1.000", "2.000", "3.000", "4.000");
    let second = standard_data("11.000", "12.000", "13.000", "14.000");
    let text = format!(
        "{}{}  0  3G 7G 3G 7\n{first}\n{first}\n{second}\n{}  0  1G 9\n{first}\n",
        standard_header(),
        epoch_time("30.0000000"),
        epoch_time("0.0000000"),
    );
    let obs = parse(&text).unwrap();
    // The epoch at 0 s comes first, although it stands later in the file.
    assert_eq!(obs.epochs[0].time.format(0), "2005/04/02 00:00:00");
    assert_eq!(obs.epochs[1].time.format(0), "2005/04/02 00:00:30");
    let sats: Vec<_> = obs.epochs[1]
        .satellites
        .iter()
        .map(|s| s.satellite)
        .collect();
    assert_eq!(sats, [gps(3), gps(7)]);
    // The first record of G3 (the second line) and of G7 (the first line) stay.
    assert_eq!(
        obs.epochs[1].satellites[0].signals[0].pseudorange,
        Some(2.0)
    );
    assert_eq!(
        obs.epochs[1].satellites[1].signals[0].pseudorange,
        Some(2.0)
    );
}

#[test]
fn satellite_id_forms_and_unknown_ids() {
    // `Satellite::from_str` (RR-5) reads the fixed-width ids: " 5", " 05", "G 5", "G05"
    // are GPS 5; "G99" and a blank id give no satellite and the record is dropped.
    // The data lines of dropped records are still read.
    let data = standard_data("1.000", "2.000", "3.000", "4.000");
    for (index, id) in ["  5", " 05", "G 5", "G05"].iter().enumerate() {
        let text = format!(
            "{}{}  0  2{id}G99\n{data}\n{data}\n",
            standard_header(),
            epoch_time(&format!("{index}.0000000"))
        );
        let obs = parse(&text).unwrap();
        assert_eq!(obs.epochs.len(), 1, "{id}");
        assert_eq!(obs.epochs[0].satellites.len(), 1, "{id}");
        assert_eq!(obs.epochs[0].satellites[0].satellite, gps(5), "{id}");
    }
    // A blank id and an id that is not UTF-8 give dropped records.
    let mut bytes = standard_header().into_bytes();
    bytes.extend_from_slice(format!("{}  0  3   ", epoch_time("0.0000000")).as_bytes());
    bytes.extend_from_slice(b"\xff\xfe G 3\n");
    for _ in 0..3 {
        bytes.extend_from_slice(data.as_bytes());
        bytes.push(b'\n');
    }
    let obs = read_obs(bytes.as_slice()).unwrap();
    assert_eq!(obs.epochs[0].satellites.len(), 1);
    assert_eq!(obs.epochs[0].satellites[0].satellite, gps(3));
}

#[test]
fn blank_and_short_data_lines_have_no_signals() {
    // A short line is blank (every missing column is blank); the satellite record
    // stays (C counts it, `n` of the trace).
    let text = format!(
        "{}{}  0  2G 3G 7\n\n{}\n",
        standard_header(),
        epoch_time("0.0000000"),
        "  55923622.160"
    );
    let obs = parse(&text).unwrap();
    let sats = &obs.epochs[0].satellites;
    assert_eq!(sats.len(), 2);
    assert!(sats[0].signals.is_empty());
    assert_eq!(sats[1].signals.len(), 1);
    assert_eq!(sats[1].signals[0].phase, Some(55923622.160));
    assert_eq!(sats[1].signals[0].pseudorange, None);
}

#[test]
fn doppler_strength_and_two_lines_of_types() {
    // Ten types over two lines in the header (the first line holds 9 names; C:
    // `src/rinex.c:455`), five fields per data line.
    let types = [
        header(
            "    10    L1    C1    D1    S1    L2    P2    D2    S2    C5",
            "# / TYPES OF OBSERV",
        ),
        header("          L5", "# / TYPES OF OBSERV"),
    ]
    .concat();
    let text = [
        header(
            "     2.11           OBSERVATION DATA    G (GPS)",
            "RINEX VERSION / TYPE",
        ),
        types,
        header("", "END OF HEADER"),
    ]
    .concat();
    let line1 = [
        obs_field("100.000", '1', '5'),
        obs_field("200.000", ' ', ' '),
        obs_field("-3.500", ' ', ' '),
        obs_field("45.000", ' ', ' '),
        obs_field("300.000", '4', ' '),
    ]
    .concat();
    let line2 = [
        obs_field("400.000", ' ', ' '),
        obs_field("-4.500", ' ', ' '),
        obs_field("46.000", ' ', ' '),
        obs_field("500.000", ' ', ' '),
        obs_field("600.000", '2', ' '),
    ]
    .concat();
    let text = format!(
        "{text}{}  0  1G 3\n{line1}\n{line2}\n",
        epoch_time("0.0000000")
    );
    let obs = parse(&text).unwrap();
    assert_eq!(obs.version, 2.11);
    let sat = &obs.epochs[0].satellites[0];
    // Version 2.11 (`convcode`, `src/rinex.c:266`): L1, C1, D1 and S1 are 1C; L2, P2,
    // D2 and S2 are 2W; C5 and L5 are 5X. The values are the fields of the data lines.
    let l1c = SignalObs {
        code: Code::L1C,
        pseudorange: Some(200.0),
        phase: Some(100.0),
        doppler: Some(-3.5),
        snr: Some(45.0),
        lli: 1,
    };
    let l2w = SignalObs {
        code: Code::L2W,
        pseudorange: Some(400.0),
        phase: Some(300.0),
        doppler: Some(-4.5),
        snr: Some(46.0),
        lli: 4,
    };
    let l5x = SignalObs {
        code: Code::L5X,
        pseudorange: Some(500.0),
        phase: Some(600.0),
        doppler: None,
        snr: None,
        lli: 2,
    };
    assert_eq!(sat.signals, vec![l1c, l2w, l5x]);
}

#[test]
fn type_names_are_converted_by_version_and_system() {
    // Source: `convcode`, `src/rinex.c:266-349`. Version 2.12: C1 is rejected, P1 is
    // GPS 1W and GLONASS 1P, "L1" is GPS 1W and GLONASS 1P, "CA" is 1C. The GLONASS
    // satellite R 2 reads the same types.
    let text = [
        header(
            "     2.12           OBSERVATION DATA    M (MIXED)",
            "RINEX VERSION / TYPE",
        ),
        header("     4    C1    P1    L1    CA", "# / TYPES OF OBSERV"),
        header("", "END OF HEADER"),
    ]
    .concat();
    let data = [
        obs_field("1.000", ' ', ' '),
        obs_field("2.000", ' ', ' '),
        obs_field("3.000", ' ', ' '),
        obs_field("4.000", ' ', ' '),
    ]
    .concat();
    let text = format!(
        "{text}{}  0  2G 3R 2\n{data}\n{data}\n",
        epoch_time("0.0000000")
    );
    let obs = parse(&text).unwrap();
    let sats = &obs.epochs[0].satellites;
    let glonass = Satellite::new(System::Glonass, 2).unwrap();
    assert_eq!(sats[0].satellite, gps(3));
    // GPS: C1 gives nothing, P1 is 1W (pseudorange 2), L1 is 1W (phase 3), CA is 1C (4).
    assert_eq!(
        sats[0].signals,
        vec![
            SignalObs {
                code: Code::L1W,
                pseudorange: Some(2.0),
                phase: Some(3.0),
                doppler: None,
                snr: None,
                lli: 0,
            },
            SignalObs {
                code: Code::L1C,
                pseudorange: Some(4.0),
                phase: None,
                doppler: None,
                snr: None,
                lli: 0,
            },
        ]
    );
    // GLONASS: P1 is 1P, L1 is 1P, CA is 1C.
    assert_eq!(sats[1].satellite, glonass);
    assert_eq!(sats[1].signals[0].code, Code::L1P);
    assert_eq!(sats[1].signals[0].pseudorange, Some(2.0));
    assert_eq!(sats[1].signals[0].phase, Some(3.0));
    assert_eq!(sats[1].signals[1].code, Code::L1C);
}

/// A header with the given version text and observation types (2 columns each).
fn header_with_types(version: &str, types: &[&str]) -> String {
    let names: String = types.iter().map(|t| format!("    {t}")).collect();
    [
        header(
            &format!("     {version}           OBSERVATION DATA    G (GPS)"),
            "RINEX VERSION / TYPE",
        ),
        header(&format!("{:>6}{names}", types.len()), "# / TYPES OF OBSERV"),
        header("", "END OF HEADER"),
    ]
    .concat()
}

// Source: `convcode` (`src/rinex.c:266`): for version 2.12 or higher GPS `C2` and `P2`
// both give `C2W` (`src/rinex.c:286-288` and the `P2` case, `src/rinex.c:274`), so both
// are the pseudorange of the code 2W. C chain: `set_index` gives both types the same
// slot (`ind->pos`, `src/rinex.c:1025-1036`); `decode_obsdata` takes the path of
// version 2.12 or higher (the first-value rule `ver<=2.11` is at `src/rinex.c:858`),
// and its save loop writes the fields in the order of the header, a field that is not
// zero over the one before (`src/rinex.c:912-926`); `sortobs` and `inputobs` pass the
// value. C result: the last non-zero value. G3: C2 5.0 and P2 6.0 give 6.0; G7: C2 5.0
// and P2 0.000 give 5.0; G8: C2 blank and P2 6.0 give 6.0. The same save loop for the
// phase: types L2 L2 (the same code 2W): G11: 1.0 with LLI 1, then 2.0 with LLI 0 gives
// the second value and its LLI; G19: 1.0 with LLI 1, then 0.000 with LLI 0 (an empty
// field) keeps the first.
#[test]
fn last_non_empty_value_of_a_kind_wins_from_version_2_12() {
    let pairs = |first: (&str, char), second: (&str, char)| {
        [
            obs_field(first.0, first.1, ' '),
            obs_field(second.0, second.1, ' '),
        ]
        .concat()
    };
    let rows = [
        ("G 3", pairs(("5.000", ' '), ("6.000", ' '))),
        ("G 7", pairs(("5.000", ' '), ("0.000", ' '))),
        ("G 8", pairs(("", ' '), ("6.000", ' '))),
    ];
    let text = rows.iter().fold(
        format!(
            "{}{}  0  3G 3G 7G 8\n",
            header_with_types("2.12", &["C2", "P2"]),
            epoch_time("0.0000000")
        ),
        |text, (_, line)| format!("{text}{line}\n"),
    );
    let obs = parse(&text).unwrap();
    let pseudoranges: Vec<_> = obs.epochs[0]
        .satellites
        .iter()
        .map(|s| (s.signals[0].code, s.signals[0].pseudorange))
        .collect();
    assert_eq!(
        pseudoranges,
        [
            (Code::L2W, Some(6.0)),
            (Code::L2W, Some(5.0)),
            (Code::L2W, Some(6.0))
        ]
    );
    // The phase of a repeated type: the last non-empty field, with its LLI.
    let text = format!(
        "{}{}  0  2G11G19\n{}\n{}\n",
        header_with_types("2.12", &["L2", "L2"]),
        epoch_time("0.0000000"),
        pairs(("1.000", '1'), ("2.000", ' ')),
        pairs(("1.000", '1'), ("0.000", ' ')),
    );
    let obs = parse(&text).unwrap();
    let sats = &obs.epochs[0].satellites;
    assert_eq!(
        (sats[0].signals[0].phase, sats[0].signals[0].lli),
        (Some(2.0), 0)
    );
    assert_eq!(
        (sats[1].signals[0].phase, sats[1].signals[0].lli),
        (Some(1.0), 1)
    );
}

// Known difference K8, version 2.11 or lower, two types of one code. Source: `convcode`
// (`src/rinex.c:266`): `C5` and `P5` both give the GPS code 5X as a pseudorange (the
// pair `C7`/`P7` of the systems that have this band is the same; `C6`/`P6` and
// `C8`/`P8` have the frequency index 3 and 4: see the test after this one).
// C chain: `decode_obsdata` takes the path `ver<=2.11` (`src/rinex.c:858`); for a pair of
// pseudoranges of equal priority it puts the first value in the primary slot and the
// second in the extra slot (`NEXOBS=3`, `src/rinex.c:873`); the third-frequency branch
// (`src/rinex.c:894-910`) does the same for slot 2; a zero value gives its place to the other one
// (`src/rinex.c:863-868`). Positioning uses the primary slot (`satposs`, first
// pseudorange of the satellite). C result of this file: G3 primary 5.0 (extra 6.0);
// G7 primary 5.0 (extra none); G8 primary 6.0. This reader keeps one value: 5.0, 5.0,
// 6.0; the extra value of C is dropped.
#[test]
fn k8_version_2_11_keeps_the_first_of_two_types_of_one_code() {
    let pair = |first: &str, second: &str| {
        [obs_field(first, ' ', ' '), obs_field(second, ' ', ' ')].concat()
    };
    let text = format!(
        "{}{}  0  3G 3G 7G 8\n{}\n{}\n{}\n",
        header_with_types("2.11", &["C5", "P5"]),
        epoch_time("0.0000000"),
        pair("5.000", "6.000"),
        pair("5.000", "0.000"),
        pair("", "6.000"),
    );
    let obs = parse(&text).unwrap();
    let values: Vec<_> = obs.epochs[0]
        .satellites
        .iter()
        .map(|s| (s.signals[0].code, s.signals[0].pseudorange))
        .collect();
    assert_eq!(
        values,
        [
            (Code::L5X, Some(5.0)),
            (Code::L5X, Some(5.0)),
            (Code::L5X, Some(6.0))
        ]
    );
}

#[test]
fn epoch_flags() {
    // Source: `readrnxobsb`, `src/rinex.c:1101-1126`, and decision 4 of RR-8. Flag 6
    // keeps its records; flag 4 applies its header lines (here: one type C1); flag 5
    // and flag 7 give no epoch; a flag 3 line holds new header lines too.
    let data = standard_data("1.000", "2.000", "3.000", "4.000");
    let one_type = obs_field("9.000", ' ', ' ');
    let text = format!(
        "{h}{t0}  6  1G 3\n{data}\n\
         {t1}  4  1\n{types}\
         {t2}  0  1G 3\n{one_type}\n\
         {t3}  5  2\nthis is an event line\n  2G 3 ignored\n\
         {t4}  7  1G 3\n{one_type}\n\
         {t5}  3  1\n{back}\
         {t6}  0  1G 3\n{data}\n",
        h = standard_header(),
        t0 = epoch_time("0.0000000"),
        t1 = epoch_time("10.0000000"),
        t2 = epoch_time("20.0000000"),
        t3 = epoch_time("30.0000000"),
        t4 = epoch_time("40.0000000"),
        t5 = epoch_time("50.0000000"),
        t6 = epoch_time("60.0000000"),
        types = header("     1    C1", "# / TYPES OF OBSERV"),
        back = header("     4    L1    C1    L2    P2", "# / TYPES OF OBSERV"),
    );
    let obs = parse(&text).unwrap();
    let times: Vec<_> = obs.epochs.iter().map(|e| e.time.format(0)).collect();
    assert_eq!(
        times,
        [
            "2005/04/02 00:00:00",
            "2005/04/02 00:00:20",
            "2005/04/02 00:01:00"
        ]
    );
    assert_eq!(obs.epochs[1].satellites[0].signals.len(), 1);
    assert_eq!(
        obs.epochs[1].satellites[0].signals[0].pseudorange,
        Some(9.0)
    );
    assert_eq!(obs.epochs[2].satellites[0].signals.len(), 2);
}

#[test]
fn a_file_that_ends_inside_an_epoch_gives_the_epochs_before_it() {
    // C drops the incomplete last epoch (`readrnxobsb` returns -1, `src/rinex.c:1127`).
    let data = standard_data("1.000", "2.000", "3.000", "4.000");
    let text = format!(
        "{}{}  0  1G 3\n{data}\n{}  0  2G 3G 7\n{data}\n",
        standard_header(),
        epoch_time("0.0000000"),
        epoch_time("30.0000000")
    );
    let obs = parse(&text).unwrap();
    assert_eq!(obs.epochs.len(), 1);
}

// Source: the record rule of RR-8 (no panic on input data) and the C count fields
// (`src/rinex.c:752`, 3 columns). A count that is huge, negative or has a fraction
// must end in an error, a skip or the end of the file, never in a panic or a long loop.
#[test]
fn counts_that_are_huge_do_not_hang_or_panic() {
    let data = standard_data("1.000", "2.000", "3.000", "4.000");
    for count in ["999", "1E9", "9E9", "-99", "0.5"] {
        let text = format!(
            "{}{}  0{count:>3}G 3\n{data}\n",
            standard_header(),
            epoch_time("0.0000000")
        );
        assert!(parse(&text).is_ok(), "{count}");
        let text = format!(
            "{}{}  4{count:>3}\n{data}\n",
            standard_header(),
            epoch_time("0.0000000")
        );
        let _ = parse(&text);
    }
}

// Source: the record rule of RR-8, decision 3 (bytes that are not UTF-8 are allowed in
// `COMMENT` lines) and the rule "no panic on input data".
#[test]
fn bytes_that_are_not_utf8() {
    let data = standard_data("1.000", "2.000", "3.000", "4.000");
    // In a COMMENT header line: allowed. In the program line too.
    let mut bytes = Vec::new();
    for (index, line) in standard_header().lines().enumerate() {
        if index == 1 {
            let mut comment = format!("{:<60}COMMENT\n", "").into_bytes();
            comment.splice(5..5, [0xff, 0xfe, 0xc3]);
            bytes.extend_from_slice(&comment);
        }
        bytes.extend_from_slice(line.as_bytes());
        bytes.push(b'\n');
    }
    bytes.extend_from_slice(format!("{}  0  1G 3\n{data}\n", epoch_time("0.0000000")).as_bytes());
    assert_eq!(read_obs(bytes.as_slice()).unwrap().epochs.len(), 1);

    // In a data line: a value field with such a byte is a Record error, and the
    // other positions of the line do not matter (no panic, no wrong column).
    let mut line = data.clone().into_bytes();
    line[3] = 0xff;
    let mut bytes = standard_header().into_bytes();
    bytes.extend_from_slice(format!("{}  0  1G 3\n", epoch_time("0.0000000")).as_bytes());
    bytes.extend_from_slice(&line);
    bytes.push(b'\n');
    assert!(matches!(
        read_obs(bytes.as_slice()),
        Err(Error::Record { line: 6, .. })
    ));
    // A byte of a multi-byte character cut by a column limit: the field is cut
    // inside the character and the result is an error, not a panic.
    let mut bytes = standard_header().into_bytes();
    bytes.extend_from_slice(format!("{}  0  1G 3\n", epoch_time("0.0000000")).as_bytes());
    bytes.extend_from_slice("\u{e9}\u{e9}\u{e9}\u{e9}\u{e9}\u{e9}\u{e9}\u{e9}\n".as_bytes());
    assert!(read_obs(bytes.as_slice()).is_err());
    // In an epoch line: the time or the flag (an error), the satellite ids (a dropped record).
    let mut bytes = standard_header().into_bytes();
    bytes.extend_from_slice(b" 05  4 \xff  0  0  0.0000000  0  1G 3\n");
    bytes.extend_from_slice(data.as_bytes());
    bytes.push(b'\n');
    assert!(matches!(
        read_obs(bytes.as_slice()),
        Err(Error::Record { line: 5, .. })
    ));
}

// Source: the record rule of RR-8, decision 3 and outcome rule 5 (CR LF gives the same
// result as LF); the stored file `testdata/rinex/07590920.05o` has LF line ends.
#[test]
fn crlf_gives_the_same_result_as_lf() {
    let lf = stored_file();
    let text = String::from_utf8(lf.clone()).expect("the stored file is ASCII");
    let crlf = text.replace('\n', "\r\n");
    assert_ne!(crlf.len(), lf.len());
    let from_lf = read_obs(lf.as_slice()).unwrap();
    let from_crlf = read_obs(crlf.as_bytes()).unwrap();
    assert_eq!(from_lf, from_crlf);
}

// The stored file cut after every line: no cut panics. A cut inside the header is a
// Header error; a cut in the data gives fewer epochs.
#[test]
fn stored_file_cut_after_every_line_never_panics() {
    let bytes = stored_file();
    let ends: Vec<usize> = bytes
        .iter()
        .enumerate()
        .filter(|(_, b)| **b == b'\n')
        .map(|(index, _)| index + 1)
        .collect();
    // The header of the stored file has 17 lines; the last is END OF HEADER.
    let header_end = 17;
    assert_eq!(ends.len(), 1091);
    let mut previous = 0;
    for (line_number, end) in ends.iter().enumerate() {
        let result = read_obs(&bytes[..*end]);
        if line_number + 1 < header_end {
            assert!(
                matches!(result, Err(Error::Header { .. })),
                "cut {line_number}"
            );
        } else {
            let obs = result.unwrap_or_else(|e| panic!("cut {line_number}: {e}"));
            assert!(obs.epochs.len() >= previous, "cut {line_number}");
            previous = obs.epochs.len();
        }
    }
    assert_eq!(previous, 120);
}

// Cuts inside lines: every byte of the header and of the first epochs, and a few
// positions of each later line.
#[test]
fn stored_file_cut_inside_lines_never_panics() {
    let bytes = stored_file();
    for length in 0..bytes.len().min(2500) {
        let _ = read_obs(&bytes[..length]);
    }
    let ends: Vec<usize> = bytes
        .iter()
        .enumerate()
        .filter(|(_, b)| **b == b'\n')
        .map(|(index, _)| index)
        .collect();
    let mut start = 0;
    for end in ends.iter().step_by(7) {
        for length in [start + 1, start + (end - start) / 2, end.saturating_sub(1)] {
            let _ = read_obs(&bytes[..length.min(bytes.len())]);
        }
        start = *end;
    }
}

#[test]
fn every_byte_value_in_every_column_of_a_data_line_never_panics() {
    let base = standard_header();
    let data = DATA.to_string();
    for column in 0..data.len() {
        for byte in [
            0u8, b' ', b'-', b'.', b'0', b'9', b'D', b'E', b'\r', 0x80, 0xff,
        ] {
            let mut line = data.clone().into_bytes();
            line[column] = byte;
            let mut bytes = base.clone().into_bytes();
            bytes.extend_from_slice(format!("{}  0  1G 3\n", epoch_time("0.0000000")).as_bytes());
            bytes.extend_from_slice(&line);
            bytes.push(b'\n');
            let _ = read_obs(bytes.as_slice());
        }
    }
    // The same for the epoch line.
    let epoch = format!("{}  0  1G 3", epoch_time("0.0000000"));
    for column in 0..epoch.len() {
        for byte in [0u8, b' ', b'-', b'.', b'0', b'9', b'D', 0x80, 0xff] {
            let mut line = epoch.clone().into_bytes();
            line[column] = byte;
            let mut bytes = base.clone().into_bytes();
            bytes.extend_from_slice(&line);
            bytes.push(b'\n');
            bytes.extend_from_slice(DATA.as_bytes());
            bytes.push(b'\n');
            let _ = read_obs(bytes.as_slice());
        }
    }
}

// Source: the record rule of RR-8, decisions 2 and 4: `read_obs_file` gives the result
// of `read_obs` on the file, and a file that cannot be opened gives `Error::Io` with
// the I/O error as `source`.
#[test]
fn read_obs_file_reads_a_path_and_reports_io_errors() {
    let from_path = read_obs_file(testdata("rinex/07590920.05o")).unwrap();
    assert_eq!(from_path, stored_obs());
    let missing = read_obs_file(testdata("rinex/does-not-exist.05o"));
    match missing {
        Err(error @ Error::Io(_)) => {
            assert!(std::error::Error::source(&error).is_some());
            assert!(error.to_string().starts_with("read error"));
        }
        other => panic!("{other:?}"),
    }
}

// Source: the record rule of RR-8, decision 2 (`Display` of the error enum); the texts
// are the ones written in `src/error.rs`.
#[test]
fn errors_have_readable_text() {
    let texts = [
        Error::Header {
            line: 3,
            reason: "bad",
        }
        .to_string(),
        Error::Record {
            line: 4,
            reason: "worse",
        }
        .to_string(),
        Error::UnsupportedVersion { version: 3.04 }.to_string(),
        Error::WrongFileType { found: 'N' }.to_string(),
    ];
    assert_eq!(texts[0], "header line 3: bad");
    assert_eq!(texts[1], "record line 4: worse");
    assert_eq!(texts[2], "unsupported RINEX version 3.04");
    assert_eq!(texts[3], "wrong RINEX file type 'N'");
}

// Known difference K8, unknown type letter. C chain: `set_index` reads the type "X1"
// as a pseudorange, because `strchr(obscodes,'X')` is NULL and the type becomes 0
// (`src/rinex.c:1001`); X1 and C1 are both the code 1C. `decode_obsdata` (version 2.10,
// so the rule of `src/rinex.c:857-875`) keeps both values: the reference build has
// NEXOBS=3, so the second goes to the extra slot (`src/rinex.c:873`). `sortobs` and
// `inputobs` pass both. C result of this file: pseudoranges 7.0 (first slot, the field
// of X1) and 8.0 (extra slot). This reader: X1 gives no data and the only pseudorange
// is 8.0 (the field of C1).
#[test]
fn k8_unknown_type_letter_gives_no_data() {
    let text = [
        header(
            "     2.10           OBSERVATION DATA    G (GPS)",
            "RINEX VERSION / TYPE",
        ),
        header("     2    X1    C1", "# / TYPES OF OBSERV"),
        header("", "END OF HEADER"),
    ]
    .concat();
    let data = [obs_field("7.000", ' ', ' '), obs_field("8.000", ' ', ' ')].concat();
    let text = format!("{text}{}  0  1G 3\n{data}\n", epoch_time("0.0000000"));
    let obs = parse(&text).unwrap();
    let signals = &obs.epochs[0].satellites[0].signals;
    assert_eq!(signals.len(), 1);
    assert_eq!(signals[0].pseudorange, Some(8.0));
}

// Known difference K8, limit of satellites. C chain: `decode_obsepoch` keeps the ids of
// the first 96 satellites (`src/rinex.c:765`) and `readrnxobsb` decodes at most
// MAXOBS = 96 records (`n<MAXOBS`, `src/rinex.c:1113`; `src/rtklib.h:253`); `sortobs`
// and `inputobs` (limit 2*MAXOBS, `src/postpos.c:274`) pass them. C result of this
// file: 96 records. This reader: all 100. The ids are G01 to G32, R01 to R27, E01 to
// E36 and J01 to J05, all valid.
#[test]
fn k8_epoch_has_no_limit_of_satellites() {
    let mut ids: Vec<String> = Vec::new();
    ids.extend((1..=32).map(|n| format!("G{n:02}")));
    ids.extend((1..=27).map(|n| format!("R{n:02}")));
    ids.extend((1..=36).map(|n| format!("E{n:02}")));
    ids.extend((1..=5).map(|n| format!("J{n:02}")));
    assert_eq!(ids.len(), 100);
    let mut text = standard_header();
    text.push_str(&format!("{}  0{:>3}", epoch_time("0.0000000"), ids.len()));
    let data = standard_data("1.000", "2.000", "3.000", "4.000");
    for (index, id) in ids.iter().enumerate() {
        if index > 0 && index % 12 == 0 {
            text.push_str("\n                                ");
        }
        text.push_str(id);
    }
    text.push('\n');
    for _ in &ids {
        text.push_str(&data);
        text.push('\n');
    }
    let obs = parse(&text).unwrap();
    assert_eq!(obs.epochs[0].satellites.len(), 100);
}

/// An epoch time at a minute and seconds of 2005/04/02 00:mm.
fn epoch_at(minute: u32, seconds: &str) -> String {
    format!(" 05  4  2  0{minute:>3}{seconds:>11}")
}

/// One satellite G 3 with the standard data, as an epoch record.
fn epoch_g3(time: &str) -> String {
    format!(
        "{time}  0  1G 3\n{}\n",
        standard_data("1.000", "2.000", "3.000", "4.000")
    )
}

fn times(obs: &RinexObs) -> Vec<String> {
    obs.epochs.iter().map(|e| e.time.format(0)).collect()
}

// Known difference K8, flag 5 (RINEX 2.11 document, "EPOCH/SATELLITE" record: flag 5
// is an external event, the count is the number of event lines that follow). C chain:
// `readrnxobsb` returns at `src/rinex.c:1108-1111` without skipping the event lines;
// `readrnxobs` (`src/rinex.c:1149-1153`) reads on; `sortobs` and `inputobs` keep every
// record. The first event line looks like an epoch (1 min 0 s, G 9) and the second is
// its data line. `time1` and `dtime1` hold 30 s after the epoch at 30 s, so
// |60 - 30 - 30| < DTTOL and `readrnxobs` keeps the ghost epoch. C result of this file:
// 4 epochs (0 s, 30 s, the ghost at 60 s with G 9 and no values, 90 s). This reader
// skips both event lines: 3 epochs.
#[test]
fn k8_flag_5_skips_the_event_lines() {
    let text = format!(
        "{}{}{}{}  5  2\n{}  0  1G 9\nevent line two\n{}",
        standard_header(),
        epoch_g3(&epoch_at(0, "0.0000000")),
        epoch_g3(&epoch_at(0, "30.0000000")),
        epoch_at(0, "45.0000000"),
        epoch_at(1, "0.0000000"),
        epoch_g3(&epoch_at(1, "30.0000000")),
    );
    let obs = parse(&text).unwrap();
    assert_eq!(
        times(&obs),
        [
            "2005/04/02 00:00:00",
            "2005/04/02 00:00:30",
            "2005/04/02 00:01:30"
        ]
    );
}

// Known difference K8, flag 5 and the next epoch. C chain: after the flag 5 record
// `readrnxobs` reads the next epoch (75 s); its interval to `time1` (30 s) is 45 s and
// differs from `dtime1` (30 s) by 15 s >= DTTOL, so it reads once more and the epoch at
// 75 s is dropped (`src/rinex.c:1149-1153`). The event line (no count in columns 29 to
// 31) is skipped by `decode_obsepoch` (`src/rinex.c:752`). C result of this file:
// 3 epochs (0 s, 30 s, 105 s). This reader keeps the epoch at 75 s: 4 epochs.
#[test]
fn k8_flag_5_does_not_drop_the_next_epoch() {
    let text = format!(
        "{}{}{}{}  5  1\nevent text\n{}{}",
        standard_header(),
        epoch_g3(&epoch_at(0, "0.0000000")),
        epoch_g3(&epoch_at(0, "30.0000000")),
        epoch_at(0, "45.0000000"),
        epoch_g3(&epoch_at(1, "15.0000000")),
        epoch_g3(&epoch_at(1, "45.0000000")),
    );
    let obs = parse(&text).unwrap();
    assert_eq!(
        times(&obs),
        [
            "2005/04/02 00:00:00",
            "2005/04/02 00:00:30",
            "2005/04/02 00:01:15",
            "2005/04/02 00:01:45"
        ]
    );
}

// Known difference K8, flag 2 (RINEX 2.11 document: for the flags 2 to 5 the count is
// the number of special records that follow). C chain: `readrnxobsb` reads the records
// of flag 2 as observation data (`*flag<=2`, `src/rinex.c:1113`); the id in columns 32
// to 34 is blank, so `decode_obsdata` drops the record (`obs->sat` is 0,
// `src/rinex.c:809`) and the header line is not applied. The next epoch is read with
// the four types L1 C1 L2 P2: C result of this file, the value 9.000 is the L1 phase
// (code 1C, no pseudorange). This reader applies the header line (one type, C1): the
// value 9.000 is the 1C pseudorange.
#[test]
fn k8_flag_2_special_records_are_header_lines() {
    let text = format!(
        "{}{}  2  1\n{}{}  0  1G 3\n{}\n",
        standard_header(),
        epoch_at(0, "0.0000000"),
        header("     1    C1", "# / TYPES OF OBSERV"),
        epoch_at(0, "30.0000000"),
        obs_field("9.000", ' ', ' '),
    );
    let obs = parse(&text).unwrap();
    assert_eq!(obs.epochs.len(), 1);
    let signals = &obs.epochs[0].satellites[0].signals;
    assert_eq!(signals.len(), 1);
    assert_eq!(signals[0].code, Code::L1C);
    assert_eq!(signals[0].pseudorange, Some(9.0));
    assert_eq!(signals[0].phase, None);
}

// Known difference K8, blank epoch time. RINEX 2.11 document: the epoch time of a
// record with the flags 2 to 5 may be blank. C chain, for this file (the record is
// the first one, then an epoch at 30 s with G 3): flags 3 and 4: `decode_obsepoch`
// returns before it reads the time (`src/rinex.c:752-754`), the special line is
// decoded as a header line, and the epoch at 30 s is read: 1 epoch. Flag 2:
// `str2time` fails (`src/rinex.c:756`), the line is skipped, the special line is read
// as an epoch line and skipped (no count, `src/rinex.c:752`): 1 epoch. Flag 5:
// `readrnxobsb` returns at `src/rinex.c:1108-1111`; `readrnxobs` reads the epoch at
// 30 s (the special line is skipped as above); `time1` is 0 at the start of the
// file, so |dt - dtime1| >= DTTOL and it reads once more (`src/rinex.c:1149-1153`),
// reaching the end of the file: no epoch. This reader reads one epoch for all four
// flags.
#[test]
fn k8_blank_time_with_flags_2_to_5() {
    for flag in ['2', '3', '4', '5'] {
        let text = format!(
            "{}{:26}  {flag}  1\n{}{}",
            standard_header(),
            "",
            header("MARKER", "COMMENT"),
            epoch_g3(&epoch_at(0, "30.0000000")),
        );
        let obs = parse(&text).unwrap_or_else(|e| panic!("flag {flag}: {e}"));
        assert_eq!(times(&obs), ["2005/04/02 00:00:30"], "flag {flag}");
    }
}

// Known difference K8, continuation lines of a special record. RINEX 2.11 document:
// the count of the flag 4 record counts every line of the special records, also the
// continuation line of `# / TYPES OF OBSERV` (10 types, 2 lines). C chain:
// `readrnxobsb` counts only the outer lines (`src/rinex.c:1120-1125`); the
// continuation line is read inside `decode_obsh` (`src/rinex.c:455-456`), so C reads
// one line too many and decodes the epoch line at 30 s as a header line (it has 80
// columns, so its label at column 60 is blank and nothing happens). The data lines of
// that epoch are then read as epoch lines and skipped (`src/rinex.c:752`). C result
// of this file: 2 epochs (0 s, 60 s); the epoch at 30 s is lost. This reader: 3
// epochs, with the 10 types in both later epochs.
#[test]
fn k8_flag_4_counts_continuation_lines() {
    let types = [
        header(
            "    10    L1    C1    L2    P2    L5    C5    D1    S1    D2",
            "# / TYPES OF OBSERV",
        ),
        header("          S2", "# / TYPES OF OBSERV"),
    ]
    .concat();
    let new_epoch = |minute: u32, seconds: &str| {
        format!(
            "{:<80}\n{}\n\n",
            format!("{}  0  1G 3", epoch_at(minute, seconds)),
            obs_field("5.000", ' ', ' ')
        )
    };
    let text = format!(
        "{}{}{}  4  2\n{types}{}{}",
        standard_header(),
        epoch_g3(&epoch_at(0, "0.0000000")),
        epoch_at(0, "15.0000000"),
        new_epoch(0, "30.0000000"),
        new_epoch(1, "0.0000000"),
    );
    let obs = parse(&text).unwrap();
    assert_eq!(
        times(&obs),
        [
            "2005/04/02 00:00:00",
            "2005/04/02 00:00:30",
            "2005/04/02 00:01:00"
        ]
    );
    for epoch in &obs.epochs[1..] {
        let signals = &epoch.satellites[0].signals;
        assert_eq!(signals.len(), 1);
        assert_eq!(signals[0].code, Code::L1C);
        assert_eq!(signals[0].phase, Some(5.0));
    }
}

// Known difference K8, Doppler and signal strength. C chain: `decode_obsdata` stores
// both in `float` arrays (`D` at `src/rinex.c:924`, `SNR` at `src/rinex.c:925`,
// `src/rtklib.h:596-597`); `sortobs` and `inputobs` copy them. C result for the value
// 0.123 and 45.123: the nearest `float`, 0.12300000339746475 and 45.123001098632812.
// This reader keeps `f64`: 0.123 and 45.123.
#[test]
fn k8_doppler_and_strength_are_kept_as_f64() {
    let text = [
        header(
            "     2.10           OBSERVATION DATA    G (GPS)",
            "RINEX VERSION / TYPE",
        ),
        header("     2    D1    S1", "# / TYPES OF OBSERV"),
        header("", "END OF HEADER"),
    ]
    .concat();
    let data = [obs_field("0.123", ' ', ' '), obs_field("45.123", ' ', ' ')].concat();
    let text = format!("{text}{}  0  1G 3\n{data}\n", epoch_time("0.0000000"));
    let obs = parse(&text).unwrap();
    let signal = &obs.epochs[0].satellites[0].signals[0];
    assert_eq!(signal.doppler, Some(0.123));
    assert_eq!(signal.snr, Some(45.123));
    assert_ne!(f64::from(0.123_f32), 0.123);
    assert_ne!(f64::from(45.123_f32), 45.123);
}

// Known difference K8, two pseudoranges of one code outside the slots 0 to 2. Source:
// `convcode` (`src/rinex.c:266`): in a version 2.11 file the Galileo types `C8` and
// `P8` both give the code 8X as a pseudorange; `code2freq_GAL` gives the frequency
// index 4 for it (`src/rtkcmn.c:643-655`, `code2idx` at `src/rtkcmn.c:722`). C chain:
// `decode_obsdata` takes the path `ver<=2.11` (`src/rinex.c:858`), but its priority
// code handles only the slots 0 to 2 (`src/rinex.c:858-910`), so both types write
// their value to `P[4]` and the last one stays (`src/rinex.c:912-926`); the reference
// build has NFREQ=4 and NEXOBS=3, so `P[4]` is inside the array (`commands.txt`);
// `sortobs` and `inputobs` pass the value. C result of this file: E 5 has 6.0 in `P[4]`;
// E 6 (C8 blank) has 6.0; E 7 (P8 is 0.000) has 5.0. This reader keeps the first
// non-empty value: 5.0, 6.0, 5.0.
#[test]
fn k8_version_2_11_pair_outside_the_first_three_slots() {
    let pair = |first: &str, second: &str| {
        [obs_field(first, ' ', ' '), obs_field(second, ' ', ' ')].concat()
    };
    let text = format!(
        "{}{}  0  3E 5E 6E 7\n{}\n{}\n{}\n",
        header_with_types("2.11", &["C8", "P8"]),
        epoch_time("0.0000000"),
        pair("5.000", "6.000"),
        pair("", "6.000"),
        pair("5.000", "0.000"),
    );
    let obs = parse(&text).unwrap();
    let values: Vec<_> = obs.epochs[0]
        .satellites
        .iter()
        .map(|s| (s.signals[0].code, s.signals[0].pseudorange))
        .collect();
    assert_eq!(
        values,
        [
            (Code::L8X, Some(5.0)),
            (Code::L8X, Some(6.0)),
            (Code::L8X, Some(5.0))
        ]
    );
}
