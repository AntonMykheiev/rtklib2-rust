//! Tests of the RINEX 2 GPS navigation reader.
//!
//! Expected values come from three sources, named at each test:
//! - the stored extract of the trace of the C program `rnx2rtkp` built from the
//!   reference commit (`testdata/reference/spp_gps_0759_trace.txt`, task RR-3);
//! - the lines of the stored input files `testdata/rinex/07590920.05n` and
//!   `testdata/rinex/07590920.05o`;
//! - the C source of the reference commit (`src/rinex.c`), for the rules. The C chain
//!   that stores the data is `readrnxnav` around `readrnxnavb` and `decode_eph`, then
//!   `uniqnav` and `uniqeph`.

mod common;

use common::{read_trace_extract, testdata};
use rtklib2_core::consts::CLIGHT;
use rtklib2_core::ephemeris::{Ephemeris, GroupDelay, Navigation};
use rtklib2_core::sat::{Satellite, System};
use rtklib2_core::time::Time;
use rtklib2_formats::Error;
use rtklib2_formats::rinex::{read_nav, read_nav_file, read_obs_file};

/// Start value of the bound of the transmit time fraction (s): the trace prints 9
/// decimals, so the rounding error is at most 5e-10; 1e-12 is a float margin.
/// `untested`: the measured difference is printed by the reference test.
const TIME_BOUND: f64 = 5e-10 + 1e-12;

/// Start value of the bound of a satellite position axis (m): the trace prints 3
/// decimals (at most 0.0005); 1e-6 is a float margin. `untested`.
const POSITION_BOUND: f64 = 0.0005 + 1e-6;

/// Start value of the bound of the clock bias times 1e9 (ns): 3 decimals. `untested`.
const CLOCK_BOUND: f64 = 0.0005 + 1e-6;

/// Start value of the bound of the variance (m2): 3 decimals. `untested`.
const VARIANCE_BOUND: f64 = 0.0005 + 1e-9;

/// Start value of the bound of the clock correction `dt` (s): 9 decimals. `untested`.
const DT_BOUND: f64 = 5e-10 + 1e-15;

/// Seconds to nanoseconds (the trace prints `dts` in ns).
const NANO: f64 = 1e9;

fn gps(prn: u8) -> Satellite {
    Satellite::new(System::Gps, prn).unwrap()
}

fn stored_text() -> String {
    std::fs::read_to_string(testdata("rinex").join("07590920.05n")).expect("stored RINEX file")
}

fn stored_nav() -> Navigation {
    read_nav_file(testdata("rinex").join("07590920.05n")).expect("stored file reads")
}

/// A header line: the content padded to column 60, then the label.
fn header(content: &str, label: &str) -> String {
    format!("{content:<60}{label}\n")
}

/// The header of a RINEX 2.10 GPS navigation file with the lines of the stored file
/// (lines 1, 8, 9 and 12 of `testdata/rinex/07590920.05n`).
fn standard_header() -> String {
    [
        header(
            "     2.10           N: GPS NAV DATA",
            "RINEX VERSION / TYPE",
        ),
        header(
            "    1.1180D-08  1.4900D-08 -5.9600D-08 -5.9600D-08",
            "ION ALPHA",
        ),
        header(
            "    8.8060D+04  1.6380D+04 -1.9660D+05 -1.3110D+05",
            "ION BETA",
        ),
        header("", "END OF HEADER"),
    ]
    .concat()
}

/// The record of lines 21 to 28 of the stored file (G03, toc 2005/04/02 00:00:00).
const G03_RECORD: [&str; 8] = [
    " 3 05  4  2  0  0  0.0 9.673088788990D-05 3.069544618480D-12 0.000000000000D+00\n",
    "    8.300000000000D+01 1.968750000000D+01 5.376652456590D-09 2.471116819930D+00\n",
    "    1.018866896630D-06 6.735791102980D-03 7.564201951030D-06 5.153730749130D+03\n",
    "    5.184000000000D+05-1.005828380580D-07 5.354931929380D-01-6.519258022310D-08\n",
    "    9.274337998890D-01 2.158750000000D+02 6.038989687590D-01-8.278916219240D-09\n",
    "   -1.525063547670D-10 1.000000000000D+00 1.316000000000D+03 0.000000000000D+00\n",
    "    0.000000000000D+00 0.000000000000D+00-4.190951585770D-09 5.950000000000D+02\n",
    "    5.112180000000D+05\n",
];

/// Number of lines of `standard_header`.
const HEADER_LINES: usize = 4;

fn parse(text: &str) -> Result<Navigation, Error> {
    read_nav(text.as_bytes())
}

/// The record of G03 with the line `index` (0 to 7) replaced.
fn g03_with_line(index: usize, line: &str) -> Vec<String> {
    let mut lines: Vec<String> = G03_RECORD.iter().map(|l| l.to_string()).collect();
    lines[index] = line.to_string();
    lines
}

fn parse_lines(lines: &[String]) -> Result<Navigation, Error> {
    let text = [standard_header(), lines.concat()].concat();
    parse(&text)
}

// Source: testdata/reference/spp_gps_0759_trace.txt, the line `4 uniqeph: n=162` (the
// count after C `uniqnav`); the lines 8 and 9 of testdata/rinex/07590920.05n (`ION
// ALPHA` and `ION BETA`; C `decode_navh` puts them in `ion_gps[0..4]` and
// `ion_gps[4..8]`).
#[test]
fn stored_file_has_162_records_and_the_ionosphere_lines() {
    let nav = stored_nav();
    assert_eq!(nav.ephemerides().len(), 162);
    assert_eq!(nav.ephemerides().len(), read_trace_extract().uniqeph);
    let klobuchar = nav.klobuchar().expect("ION ALPHA and ION BETA");
    assert_eq!(
        klobuchar.alpha,
        [1.1180e-8, 1.4900e-8, -5.9600e-8, -5.9600e-8]
    );
    assert_eq!(klobuchar.beta, [8.8060e4, 1.6380e4, -1.9660e5, -1.3110e5]);
}

fn find(nav: &Navigation, prn: u8, toc: [f64; 6]) -> &Ephemeris {
    let toc = Time::from_calendar(toc).unwrap();
    nav.ephemerides()
        .iter()
        .find(|e| e.satellite == gps(prn) && e.toc == toc)
        .unwrap_or_else(|| panic!("no record of G{prn:02}"))
}

// Source: lines 13 to 20 of testdata/rinex/07590920.05n (G01, toc 2005/04/02 02:00),
// field by field. The mapping is `decode_eph` for GPS (`src/rinex.c:1197-1244`): the
// values of the lines in order are f0 f1 f2 / iode crs deln M0 / cuc e cus sqrtA /
// toes cic OMG0 cis / i0 crc omg OMGd / idot code week flag / ura svh tgd iodc /
// ttr fit. The same record is in the test module of `rtklib2-core` (`to_ephemeris`).
#[test]
fn record_of_lines_13_to_20_matches_field_by_field() {
    let nav = stored_nav();
    let eph = find(&nav, 1, [2005.0, 4.0, 2.0, 2.0, 0.0, 0.0]);
    let toc = Time::from_calendar([2005.0, 4.0, 2.0, 2.0, 0.0, 0.0]).unwrap();
    let expected = Ephemeris {
        satellite: gps(1),
        iode: 140,
        iodc: 396,
        sva: 0,
        svh: 0,
        week: 1316,
        code: 1,
        flag: 0,
        toe: Time::from_gps_week(1316, 5.256000000000E+05).unwrap(),
        toc,
        ttr: Time::from_gps_week(1316, 5.195760000000E+05).unwrap(),
        a: 5.153636478420E+03 * 5.153636478420E+03,
        e: 5.957618006510E-03,
        i0: 9.833919144490E-01,
        omg0: -2.493184817740E+00,
        omg: -1.650496813270E+00,
        m0: 2.871534990340E+00,
        deln: 4.026596389650E-09,
        omgd: -7.889971342930E-09,
        idot: -8.571785642400E-12,
        crc: 3.093750000000E+02,
        crs: -5.218750000000E+01,
        cuc: -2.676621079440E-06,
        cus: 4.174187779430E-06,
        cic: 1.061707735060E-07,
        cis: -9.313225746150E-08,
        toes: 5.256000000000E+05,
        fit: 0.0,
        f0: 3.966595977540E-04,
        f1: 1.705302565820E-12,
        f2: 0.0,
        group_delay: GroupDelay::Tgd(-3.259629011150E-09),
    };
    assert_eq!(*eph, expected);
}

// Source: lines 29 to 36 of testdata/rinex/07590920.05n (G03, toc 2005/04/02 02:00).
// G03 has an earlier record at lines 21 to 28 (iode 83, toc 00:00); this record is the
// later one (iode 84). The value 28 (the fit interval) is missing in the file, so it is
// 0.0 as in C (`str2num` of a blank field).
#[test]
fn later_record_of_one_satellite_matches_field_by_field() {
    let nav = stored_nav();
    let eph = find(&nav, 3, [2005.0, 4.0, 2.0, 2.0, 0.0, 0.0]);
    let toc = Time::from_calendar([2005.0, 4.0, 2.0, 2.0, 0.0, 0.0]).unwrap();
    let expected = Ephemeris {
        satellite: gps(3),
        iode: 84,
        iodc: 340,
        sva: 0,
        svh: 0,
        week: 1316,
        code: 1,
        flag: 0,
        toe: Time::from_gps_week(1316, 5.256000000000E+05).unwrap(),
        toc,
        ttr: Time::from_gps_week(1316, 5.184180000000E+05).unwrap(),
        a: 5.153730754850E+03 * 5.153730754850E+03,
        e: 6.735803675840E-03,
        i0: 9.274327714580E-01,
        omg0: 5.354335995070E-01,
        omg: 6.039165179240E-01,
        m0: -2.761934047060E+00,
        deln: 5.365223376690E-09,
        omgd: -8.276773044710E-09,
        idot: -1.303625679630E-10,
        crc: 2.173437500000E+02,
        crs: 1.865625000000E+01,
        cuc: 9.462237358090E-07,
        cus: 7.532536983490E-06,
        cic: -1.490116119380E-08,
        cis: -9.499490261080E-08,
        toes: 5.256000000000E+05,
        fit: 0.0,
        f0: 9.675230830910E-05,
        f1: 3.069544618480E-12,
        f2: 0.0,
        group_delay: GroupDelay::Tgd(-4.190951585770E-09),
    };
    assert_eq!(*eph, expected);
    // The earlier record of lines 21 to 28 is a different record (selection check).
    let earlier = find(&nav, 3, [2005.0, 4.0, 2.0, 0.0, 0.0, 0.0]);
    assert_eq!(earlier.iode, 83);
    assert_eq!(earlier.iodc, 595);
    assert_eq!(earlier.toes, 5.184000000000E+05);
}

fn largest(slot: &mut f64, difference: f64) {
    *slot = slot.max(difference);
}

// Source: testdata/reference/spp_gps_0759_trace.txt, the 948 lines `4 satposs: ...`
// (`time`, `dt`, `pr`, `rs`, `dts`, `var`) of the 120 blocks `3 satposs : teph=...`,
// made by C `satposs` (`src/ephemeris.c:781`, trace line at `:839`). The epochs come
// from `read_obs_file` on testdata/rinex/07590920.05o, the navigation from
// `read_nav_file`. The pseudorange of the trace is the first non-zero `P[]` of C; the
// reader of the observations must give the same value (`first_pseudorange`), which is
// the path that the SPP task uses.
#[test]
fn satellite_states_match_the_c_trace() {
    let trace = read_trace_extract();
    let obs = read_obs_file(testdata("rinex").join("07590920.05o")).expect("observation file");
    let nav = stored_nav();
    assert_eq!(obs.epochs.len(), trace.epochs.len());

    let (mut time_max, mut pr_max, mut rs_max) = (0.0f64, 0.0f64, 0.0f64);
    let (mut dts_max, mut var_max, mut dt_max) = (0.0f64, 0.0f64, 0.0f64);
    let mut checked = 0;
    for (index, (epoch, block)) in obs.epochs.iter().zip(&trace.epochs).enumerate() {
        assert_eq!(epoch.time.format(3), block.teph, "epoch {index}");
        for line in &block.satellites {
            let satellite = gps(line.sat);
            let context = format!("epoch {index} G{:02}", line.sat);
            let observed = epoch
                .satellites
                .iter()
                .find(|s| s.satellite == satellite)
                .unwrap_or_else(|| panic!("{context}: no observation"));
            let pr = observed
                .first_pseudorange()
                .unwrap_or_else(|| panic!("{context}: no pseudorange"));
            // The trace prints the pseudorange with 3 decimals, as the file does.
            assert_eq!(pr, line.pr, "{context}");
            largest(&mut pr_max, (pr - line.pr).abs());

            let state = nav
                .satellite_state(satellite, epoch.time, line.pr)
                .unwrap_or_else(|| panic!("{context}: no state"));
            let time_diff = (state.transmit_time.frac() - line.time).abs();
            assert!(time_diff <= TIME_BOUND, "{context}: time {time_diff}");
            largest(&mut time_max, time_diff);
            for (axis, (got, want)) in state.position.iter().zip(&line.rs).enumerate() {
                let diff = (got - want).abs();
                assert!(diff <= POSITION_BOUND, "{context}: rs[{axis}] {diff}");
                largest(&mut rs_max, diff);
            }
            let dts_diff = (state.clock_bias * NANO - line.dts).abs();
            assert!(dts_diff <= CLOCK_BOUND, "{context}: dts {dts_diff}");
            largest(&mut dts_max, dts_diff);
            let var_diff = (state.variance - line.var).abs();
            assert!(var_diff <= VARIANCE_BOUND, "{context}: var {var_diff}");
            largest(&mut var_max, var_diff);

            let eph = nav
                .select(satellite, epoch.time)
                .unwrap_or_else(|| panic!("{context}: no record"));
            let dt = eph.clock_bias(epoch.time + (-line.pr / CLIGHT));
            let dt_diff = (dt - line.dt).abs();
            assert!(dt_diff <= DT_BOUND, "{context}: dt {dt_diff}");
            largest(&mut dt_max, dt_diff);
            checked += 1;
        }
    }
    println!(
        "records={} satposs lines={checked}\n\
         largest differences: time={time_max:e} s, dt={dt_max:e} s, pr={pr_max:e} m, \
         rs={rs_max:e} m, dts={dts_max:e} ns, var={var_max:e}",
        nav.ephemerides().len()
    );
    assert_eq!(checked, 948);
}

// Source: the version range of the navigation reader: 2.00 to 2.99 and 3.00 to 3.05 are
// read (tests/rinex3_nav_reference.rs); 3.06 is the first version above it (D9: C has no
// such check and no reader of RINEX 4 navigation records). C reads the version from
// column 0, width 9 (`src/rinex.c:673`).
#[test]
fn version_3_gives_unsupported_version() {
    let text = standard_header().replacen("     2.10", "     3.06", 1);
    match parse(&text) {
        Err(Error::UnsupportedVersion { version }) => assert_eq!(version, 3.06),
        other => panic!("{other:?}"),
    }
    let old = standard_header().replacen("     2.10", "     1.00", 1);
    assert!(matches!(parse(&old), Err(Error::UnsupportedVersion { .. })));
}

// Source: C reads the letters N, G, H, J and L as navigation files (`src/rinex.c:720-727`,
// `:1667-1671`; tests/rinex3_nav_reference.rs); any other letter is not read. The file type
// is column 20 (`src/rinex.c:693`).
#[test]
fn other_file_types_give_wrong_file_type() {
    for letter in ['O', 'M'] {
        let text = standard_header().replacen("N: GPS NAV", &format!("{letter}: GPS NAV"), 1);
        match parse(&text) {
            Err(Error::WrongFileType { found }) => assert_eq!(found, letter),
            other => panic!("{letter}: {other:?}"),
        }
    }
    // A short first line has no file type: a blank.
    let short = format!("     2.10{:<51}RINEX VERSION / TYPE\n", "");
    assert!(matches!(
        parse(&short),
        Err(Error::WrongFileType { found: ' ' })
    ));
}

// Source: known difference K7 (design, section 7): C ignores a file without `END OF
// HEADER` (`readrnxh` returns 0, `src/rinex.c:732`) or without a version line
// (`readrnxfp` returns 0 for the blank type, `src/rinex.c:1674-1675`), and reads a
// version that does not parse as 0.0 (`src/rinex.c:673`).
#[test]
fn header_errors() {
    // No END OF HEADER.
    let text = standard_header().replacen("END OF HEADER", "COMMENT       ", 1);
    assert!(matches!(parse(&text), Err(Error::Header { .. })));
    // No RINEX VERSION / TYPE before END OF HEADER.
    let text = header("", "END OF HEADER");
    assert!(matches!(parse(&text), Err(Error::Header { line: 1, .. })));
    // The version does not parse.
    let text = standard_header().replacen("     2.10", "     x.10", 1);
    assert!(matches!(parse(&text), Err(Error::Header { line: 1, .. })));
    // An empty file.
    assert!(matches!(parse(""), Err(Error::Header { line: 1, .. })));
}

// Known difference K7: a letter in a number of the header. C reads 0.0.
#[test]
fn letter_in_an_ionosphere_value_gives_header_error() {
    let text = standard_header().replacen("1.4900D-08", "1.49x0D-08", 1);
    assert!(matches!(parse(&text), Err(Error::Header { line: 2, .. })));
}

// Source: C `decode_navh` writes `ion_gps[0..4]` for `ION ALPHA` (`src/rinex.c:532`)
// and `ion_gps[4..8]` for `ION BETA` (`src/rinex.c:537`). `nav` starts as a static,
// zeroed variable (`navs={0}`, `src/postpos.c:61`), so a missing line leaves four 0.0
// values. With eight zeros `ionmodel` uses its default parameters (`norm(ion,8)<=0.0`,
// `src/rtkcmn.c:3686`), so both lines missing is `None` here (no parameters).
#[test]
fn klobuchar_missing_lines() {
    // Both lines missing: None.
    let both = standard_header()
        .replacen("ION ALPHA", "COMMENT  ", 1)
        .replacen("ION BETA", "COMMENT  ", 1);
    assert_eq!(parse(&both).unwrap().klobuchar(), None);
    // One line missing: that line is four 0.0 values (C: `ion_gps` stays 0.0).
    let no_beta = standard_header().replacen("ION BETA", "COMMENT  ", 1);
    let nav = parse(&no_beta).unwrap();
    let klobuchar = nav.klobuchar().expect("ION ALPHA");
    assert_eq!(
        klobuchar.alpha,
        [1.1180e-8, 1.4900e-8, -5.9600e-8, -5.9600e-8]
    );
    assert_eq!(klobuchar.beta, [0.0; 4]);
    let no_alpha = standard_header().replacen("ION ALPHA", "COMMENT  ", 1);
    let nav = parse(&no_alpha).unwrap();
    let klobuchar = nav.klobuchar().expect("ION BETA");
    assert_eq!(klobuchar.alpha, [0.0; 4]);
    assert_eq!(klobuchar.beta, [8.8060e4, 1.6380e4, -1.9660e5, -1.3110e5]);
}

// Source: known difference K7 (design, section 7): C `readrnxnav` returns 0 for a file
// with no record (`src/rinex.c:1556`); this reader gives an empty `Navigation`.
#[test]
fn header_only_file_is_an_empty_navigation() {
    let nav = parse(&standard_header()).unwrap();
    assert!(nav.ephemerides().is_empty());
}

// The line numbers of a record start after the header: the record of `G03_RECORD`
// has the lines HEADER_LINES + 1 to HEADER_LINES + 8.
#[test]
fn letter_in_a_value_gives_record_with_its_line() {
    // Known difference K7: C reads 0.0 for the text "abc".
    let first = HEADER_LINES + 1;
    for (index, column) in [(0, 25), (1, 8), (4, 30), (7, 6)] {
        let mut line = G03_RECORD[index].to_string();
        line.replace_range(column..column + 3, "abc");
        match parse_lines(&g03_with_line(index, &line)) {
            Err(Error::Record { line, .. }) => assert_eq!(line, first + index, "line {index}"),
            other => panic!("line {index}: {other:?}"),
        }
    }
    // The time of clock does not parse.
    let line = G03_RECORD[0].replacen("05  4  2", "05  x  2", 1);
    assert!(matches!(
        parse_lines(&g03_with_line(0, &line)),
        Err(Error::Record { line, .. }) if line == first
    ));
    // The PRN is a letter.
    let line = G03_RECORD[0].replacen(" 3 05", "ab 05", 1);
    assert!(matches!(
        parse_lines(&g03_with_line(0, &line)),
        Err(Error::Record { line, .. }) if line == first
    ));
}

#[test]
fn values_that_do_not_fit_give_record_with_their_line() {
    let first = HEADER_LINES + 1;
    // (line index, text to replace, new text): week 1316 -> 1e10 (line 6, index 5);
    // health 0.0 -> -1.0 (line 7, value 24, index 6); iode 83 -> 3e9 (index 1); time
    // of week 5.184000000000D+05 -> 2.000000000000D+09 (index 3, `toes`); ttr
    // 5.112180000000D+05 -> 2.000000000000D+09 (index 7).
    let cases = [
        (5, "1.316000000000D+03", "1.000000000000D+10", 5),
        (6, " 0.000000000000D+00-4.19", "-1.000000000000D+00-4.19", 6),
        (1, "8.300000000000D+01", "3.000000000000D+09", 1),
        (3, "5.184000000000D+05", "2.000000000000D+09", 3),
        (7, "5.112180000000D+05", "2.000000000000D+09", 7),
    ];
    for (index, from, to, line_index) in cases {
        let line = G03_RECORD[index].replacen(from, to, 1);
        assert_ne!(line, G03_RECORD[index], "case {index}");
        match parse_lines(&g03_with_line(index, &line)) {
            Err(Error::Record { line, .. }) => {
                assert_eq!(line, first + line_index, "case {index}");
            }
            other => panic!("case {index}: {other:?}"),
        }
    }
}

#[test]
fn integer_values_keep_their_whole_part_and_sign() {
    // iode 83.9 -> 83 (the C cast truncates); code -1.9 -> -1.
    let mut lines = g03_with_line(
        1,
        &G03_RECORD[1].replacen("8.300000000000D+01", "8.390000000000D+01", 1),
    );
    lines[5] = G03_RECORD[5].replacen(" 1.000000000000D+00", "-1.900000000000D+00", 1);
    let nav = parse_lines(&lines).unwrap();
    let eph = &nav.ephemerides()[0];
    assert_eq!(eph.iode, 83);
    assert_eq!(eph.code, -1);
}

// Source: the PRNs 93 to 97 are QZSS (`src/rinex.c:1441-1442`; tested in
// tests/rinex3_nav_reference.rs). A PRN outside 1 to 32 and outside 93 to 97 gives `satno` 0
// (`src/rtkcmn.c:400`, `:403`) and no record (`src/rinex.c:1207-1210`); the record is read
// and dropped. Source of 161: the file has 162 records (12 + 162 x 8 lines; `4 uniqeph:
// n=162` of testdata/reference/spp_gps_0759_trace.txt) and no two of them share satellite,
// toe and IODE, so one dropped record leaves 161 by the C rules and by D11.
#[test]
fn prn_outside_gps_and_the_qzss_extension_skips_the_record() {
    for prn in [" 0", "33", "  ", "99"] {
        let line = G03_RECORD[0].replacen(" 3", prn, 1);
        // The skipped record is followed by a good one: the reader must read the 8
        // lines of the skipped record and no more.
        let mut lines = g03_with_line(0, &line);
        lines.extend(G03_RECORD.iter().map(|l| l.to_string()));
        let nav = parse_lines(&lines).unwrap();
        assert_eq!(nav.ephemerides().len(), 1, "PRN {prn:?}");
        assert_eq!(nav.ephemerides()[0].satellite, gps(3), "PRN {prn:?}");
    }
    // In the stored file: record 1 (G01) with the PRN 99 gives 161 records.
    let text = stored_text().replacen(" 1 05  4  2  2  0  0.0", "99 05  4  2  2  0  0.0", 1);
    let nav = parse(&text).unwrap();
    assert_eq!(nav.ephemerides().len(), 161);
    assert!(nav.ephemerides().iter().all(|e| e.satellite != gps(1)
        || e.toc != Time::from_calendar([2005.0, 4.0, 2.0, 2.0, 0.0, 0.0]).unwrap()));
}

// Source: C `readrnxnavb` takes any line of 80 columns; a CR LF end only adds a byte
// that the column rules never reach. The result must be the same as with LF.
#[test]
fn crlf_gives_the_same_result_as_lf() {
    let lf = stored_text();
    let crlf = lf.replace('\n', "\r\n");
    assert_ne!(lf, crlf);
    assert_eq!(parse(&crlf).unwrap(), parse(&lf).unwrap());
}

// Known difference: the file ends inside a record. C drops the record silently
// (`src/rinex.c:1479`, `:1544`); this reader gives `Error::Record` with the line of
// the first line of the record. The test cuts the stored file after every line.
#[test]
fn stored_file_cut_after_every_line_never_panics() {
    let text = stored_text();
    let lines: Vec<&str> = text.split_inclusive('\n').collect();
    assert_eq!(lines.len(), 12 + 162 * 8);
    for count in 0..=lines.len() {
        let cut = lines[..count].concat();
        let result = parse(&cut);
        if count < 12 {
            assert!(matches!(result, Err(Error::Header { .. })), "cut {count}");
        } else if (count - 12) % 8 == 0 {
            let nav = result.unwrap_or_else(|e| panic!("cut {count}: {e}"));
            assert_eq!(nav.ephemerides().len(), (count - 12) / 8, "cut {count}");
        } else {
            match result {
                Err(Error::Record { line, .. }) => {
                    assert_eq!(line, count - (count - 12) % 8 + 1, "cut {count}");
                }
                other => panic!("cut {count}: {other:?}"),
            }
        }
    }
}

// Source: the rule of RR-9 (design section 6): bad input never panics. No C result.
#[test]
fn stored_file_cut_inside_lines_never_panics() {
    let text = stored_text();
    let bytes = text.as_bytes();
    for end in (0..bytes.len()).step_by(97) {
        let _ = read_nav(&bytes[..end]);
    }
}

// Source: the rule of RR-9 (design section 6): bad input never panics. A byte that
// is not UTF-8 is not a number; this is known difference K7 (C reads 0.0 or a prefix,
// `str2num`, `src/rtkcmn.c:1576`).
#[test]
fn bytes_that_are_not_utf8_never_panic() {
    let mut bytes = standard_header().into_bytes();
    bytes.extend_from_slice(G03_RECORD[0].as_bytes());
    bytes.extend_from_slice(b"   \xff\xfe 1.0\n");
    for line in &G03_RECORD[2..] {
        bytes.extend_from_slice(line.as_bytes());
    }
    assert!(matches!(
        read_nav(bytes.as_slice()),
        Err(Error::Record { .. })
    ));
}

// Source: C reads the time of clock of a line that starts a record from `buff+3`
// (`src/rinex.c:1447`). For a blank line of 2 or more columns `fgets` puts the line end
// at column 2 or later, then the NUL. A line of 2 columns gives an empty text at `buff+3`,
// a line of 3 columns gives the line end, a line of 4 or more columns gives blanks and
// then the line end (`str2time` copies up to the NUL, `src/rtkcmn.c:1600`). In all
// three cases `sscanf` finds fewer than 6 numbers and `str2time` fails; C skips the
// line and goes on (`src/rinex.c:1447-1449`). Both blank lines here have 3 columns, so
// C agrees. A line of fewer than 2 columns (0 or 1) is not tested: `buff` is a local
// array of `readrnxnavb` (`src/rinex.c:1406`) with a new call for each record
// (`src/rinex.c:1544`), and `buff+3` lies behind the NUL, so C reads a buffer that is
// not set. A last line without a line end: C `fgets` gives the text
// without `\n`, and the field of the value 28 starts at the NUL, so it reads 0.0
// (`src/rtkcmn.c:1583-1591`).
#[test]
fn blank_lines_after_a_record_and_no_final_line_end() {
    let mut text = standard_header();
    text.push_str(&G03_RECORD.concat());
    text.push_str("   \n   \n");
    text.push_str(&G03_RECORD.concat());
    // No line end after the last line.
    text.pop();
    let nav = parse(&text).unwrap();
    // The two records are equal: `uniqeph` keeps one.
    assert_eq!(nav.ephemerides().len(), 1);
}

// Source: `Navigation::new` owns the rules (C `uniqeph`, `src/rtkcmn.c:2972`); this test
// checks only that the reader passes the records on and does not sort or dedup itself.
#[test]
fn navigation_new_does_the_sorting_and_the_dedup() {
    // The same record twice and an earlier one: sorted by ttr, duplicate removed.
    let mut text = standard_header();
    text.push_str(&G03_RECORD.concat());
    text.push_str(&G03_RECORD.concat());
    let nav = parse(&text).unwrap();
    assert_eq!(nav.ephemerides().len(), 1);
    // The stored file is in time order per satellite, not by ttr: the result is sorted
    // by whole seconds of ttr.
    let stored = stored_nav();
    let ttrs: Vec<i64> = stored.ephemerides().iter().map(|e| e.ttr.secs()).collect();
    assert!(ttrs.windows(2).all(|w| w[0] <= w[1]));
}

// Source: the rule of RR-9 (design section 6): an error is a typed `Result`. C has no
// such case: `fopen` fails and `readrnxfile` returns 0 (`src/rinex.c:1695-1697`).
#[test]
fn missing_file_gives_io_error() {
    let path = testdata("rinex").join("no_such_file.05n");
    assert!(matches!(read_nav_file(path), Err(Error::Io(_))));
}

// Source: C `adjweek` (`src/rinex.c:161`): `tt=toe-toc`; `tt < -302400` adds 604800 s,
// `tt > 302400` subtracts 604800 s. `decode_eph` (`src/rinex.c:1225-1245`) applies it
// to `toe` (value 11) and to `ttr` (value 27) with `toc` as the reference, after
// `gpst2time(week, value)`. The week is value 21. The calendar dates below are
// computed by hand: GPS week 1316 starts on Sunday 2005-03-27 00:00:00 (the stored
// file: week 1316 and toes 525600 s is Saturday 2005-04-02 02:00:00, 6 days and 2 hours
// after the start).
//
// Case A: toc = 2005-03-27 00:00:00 (week 1316, 0 s). toes = 604000 s, ttr = 603000 s,
// week 1316. toe - toc = 604000 > 302400, so toe = 604000 - 604800 = -800 s of week
// 1316 = 2005-03-26 23:46:40. ttr = 603000 - 604800 = -1800 s = 2005-03-26 23:30:00.
// Without the adjustment toe is 2005-04-02 23:46:40 and ttr 2005-04-02 23:30:00, one
// week later, so the assertions fail.
//
// Case B: toc = 2005-04-02 23:59:00 (week 1316, 604740 s). toes = 100 s, ttr = 50 s,
// week 1316. toe - toc = 100 - 604740 = -604640 < -302400, so toe = 100 + 604800 = 604900
// s = 2005-04-03 00:01:40. ttr = 50 + 604800 = 604850 s = 2005-04-03 00:00:50. The
// reference is `toc`, not the other time: ttr - toe is 50 - 100, no adjustment, so a
// reader that used toe as the reference would keep ttr = 2005-04-02 00:00:50.
#[test]
fn week_handover_moves_toe_and_ttr_by_one_week() {
    let calendar = |ep: [f64; 6]| Time::from_calendar(ep).unwrap();
    // Case A.
    let mut lines = g03_with_line(
        0,
        &G03_RECORD[0].replacen("05  4  2  0  0  0.0", "05  3 27  0  0  0.0", 1),
    );
    lines[3] = G03_RECORD[3].replacen("5.184000000000D+05", "6.040000000000D+05", 1);
    lines[7] = G03_RECORD[7].replacen("5.112180000000D+05", "6.030000000000D+05", 1);
    let nav = parse_lines(&lines).unwrap();
    let eph = &nav.ephemerides()[0];
    assert_eq!(eph.week, 1316);
    assert_eq!(eph.toc, calendar([2005.0, 3.0, 27.0, 0.0, 0.0, 0.0]));
    assert_eq!(eph.toe, calendar([2005.0, 3.0, 26.0, 23.0, 46.0, 40.0]));
    assert_eq!(eph.ttr, calendar([2005.0, 3.0, 26.0, 23.0, 30.0, 0.0]));
    assert_eq!(eph.toes, 604000.0);

    // Case B.
    let mut lines = g03_with_line(
        0,
        &G03_RECORD[0].replacen("05  4  2  0  0  0.0", "05  4  2 23 59  0.0", 1),
    );
    lines[3] = G03_RECORD[3].replacen("5.184000000000D+05", "1.000000000000D+02", 1);
    lines[7] = G03_RECORD[7].replacen("5.112180000000D+05", "5.000000000000D+01", 1);
    let nav = parse_lines(&lines).unwrap();
    let eph = &nav.ephemerides()[0];
    assert_eq!(eph.toc, calendar([2005.0, 4.0, 2.0, 23.0, 59.0, 0.0]));
    assert_eq!(eph.toe, calendar([2005.0, 4.0, 3.0, 0.0, 1.0, 40.0]));
    assert_eq!(eph.ttr, calendar([2005.0, 4.0, 3.0, 0.0, 0.0, 50.0]));
}

// Source: C `str2num` reads a field of blanks as 0.0 (`strtod` of blanks, `src/rtkcmn.c:1576`;
// `readrnxnavb` stores it, `src/rinex.c:1452-1459`). All blank fields here lie inside
// their lines, so C agrees: f2 (value 2, line 1, columns 60 to 78), `crs` (value 4,
// line 2, columns 22 to 40), the TGD (value 25, line 7, columns 41 to 59) and the whole
// line 4 (columns 3 to 78: values 11 to 14, `toes`, `cic`, `omg0`, `cis`). The other
// values stay as in the file lines 21 to 28.
#[test]
fn blank_values_inside_a_record_are_zero() {
    let blank = |line: &str, from: usize, to: usize| {
        let mut text = line.to_string();
        text.replace_range(from..to, &" ".repeat(to - from));
        text
    };
    let mut lines: Vec<String> = G03_RECORD.iter().map(|l| l.to_string()).collect();
    lines[0] = blank(&lines[0], 60, 79);
    lines[1] = blank(&lines[1], 22, 41);
    lines[6] = blank(&lines[6], 41, 60);
    lines[3] = blank(&lines[3], 3, 79);
    let nav = parse_lines(&lines).unwrap();
    let eph = &nav.ephemerides()[0];
    assert_eq!(eph.f2, 0.0);
    assert_eq!(eph.crs, 0.0);
    assert_eq!(eph.deln, 5.376652456590E-09);
    assert_eq!(eph.group_delay, GroupDelay::Tgd(0.0));
    // Line 4 holds toes, cic, OMG0 and cis: all 0.0.
    assert_eq!(eph.toes, 0.0);
    assert_eq!(eph.cic, 0.0);
    assert_eq!(eph.omg0, 0.0);
    assert_eq!(eph.cis, 0.0);
    // The values next to the blank ones are read from their own columns.
    assert_eq!(eph.f0, 9.673088788990E-05);
    assert_eq!(eph.f1, 3.069544618480E-12);
    assert_eq!(eph.iode, 83);
    assert_eq!(eph.m0, 2.471116819930E+00);
    assert_eq!(eph.iodc, 595);
    assert_eq!(eph.sva, 0);
    assert_eq!(eph.svh, 0);
}

// Known difference K7 (design, section 7). A value that starts behind the end of its
// line: this reader reads 0.0 (a blank value). C reads the bytes that an earlier line
// left in the buffer of `readrnxnavb`, because `str2num(p,0,19)` with a start of 0
// skips the length check (`src/rinex.c:1458`, `src/rtkcmn.c:1583`); `fgets` writes only
// the text of the new line and its NUL.
//
// The test line 4 is "   \n" (3 blanks). `fgets` puts `\n` at index 3 and NUL at index
// 4 of the buffer; the bytes from index 5 on are those of line 3
// ("    1.018866896630D-06 6.735791102980D-03 7.564201951030D-06 5.153730749130D+03").
// C reads: value 11 (`toes`), start 3: the text "\n" gives 0.0. Value 12 (`cic`), start
// 22: line 3 at columns 22 to 40, 6.735791102980D-03. Value 13 (`omg0`), start 41:
// 7.564201951030D-06. Value 14 (`cis`), start 60: 5.153730749130D+03. This reader gives
// 0.0 for all four.
#[test]
fn k7_value_behind_the_end_of_a_line_is_zero() {
    let lines = g03_with_line(3, "   \n");
    let nav = parse_lines(&lines).unwrap();
    let eph = &nav.ephemerides()[0];
    assert_eq!(eph.toes, 0.0);
    assert_eq!(eph.cic, 0.0);
    assert_eq!(eph.omg0, 0.0);
    assert_eq!(eph.cis, 0.0);
    // The values of the other lines are read as usual.
    assert_eq!(eph.m0, 2.471116819930E+00);
    assert_eq!(eph.cuc, 1.018866896630E-06);
}

// Source: lines 21 to 28 and 29 to 36 of the stored file, and the C chain `readrnxnavb`
// then `decode_eph` (`fit=data[28]`, `src/rinex.c:1240`). The last line of every one of
// the 162 records has 22 characters, so the field of value 28 starts at column 22, which
// is the line end. C reads `\n` there (`str2num` stops at the NUL, `strtod` of `\n` is
// 0.0) and gets `fit` 0.0, as this reader; C agrees on the stored file. Here a record
// with value 28 present (4.0) and a `f2` (value 2, 2.5e-20) that differs from it: a swap
// of the two values would show.
#[test]
fn fit_and_f2_are_read_from_their_own_values() {
    let mut lines: Vec<String> = G03_RECORD.iter().map(|l| l.to_string()).collect();
    lines[0] = G03_RECORD[0].replacen(" 0.000000000000D+00\n", " 2.500000000000D-20\n", 1);
    lines[7] = "    5.112180000000D+05 4.000000000000D+00\n".to_string();
    let nav = parse_lines(&lines).unwrap();
    let eph = &nav.ephemerides()[0];
    assert_eq!(eph.f2, 2.5e-20);
    assert_eq!(eph.fit, 4.0);
    assert_eq!(eph.f0, 9.673088788990E-05);
    assert_eq!(
        eph.ttr,
        Time::from_gps_week(1316, 5.112180000000E+05).unwrap()
    );
    // The stored records have no value 28: fit is 0.0 (C: the line end, see above).
    assert!(stored_nav().ephemerides().iter().all(|e| e.fit == 0.0));
}

// Source: the limit of `gpst2time` is `sec<-1E9||1E9<sec` (`src/rtkcmn.c:1676`): exactly
// 1e9 s is kept by C. `Time::from_gps_week` has the same limit (`MAX_TOW`), so this
// reader accepts exactly 1e9 s and rejects a larger value (known difference K7: C uses
// 0 for it).
#[test]
fn time_of_week_of_exactly_1e9_is_accepted() {
    let toes = |value: &str| {
        let line = G03_RECORD[3].replacen("5.184000000000D+05", value, 1);
        parse_lines(&g03_with_line(3, &line))
    };
    assert!(toes("1.000000000000D+09").is_ok());
    assert!(matches!(
        toes("1.000000001000D+09"),
        Err(Error::Record { .. })
    ));
    assert!(toes("-1.00000000000D+09").is_ok());
}

// Source: C `adjweek` (`src/rinex.c:161`) and `decode_eph` (`src/rinex.c:1225-1245`):
// `toe` and `ttr` are both adjusted against `toc`, not against each other.
// Case C: toc = 2005-03-27 00:00:00 (week 1316, 0 s), toes = 200000 s, ttr = 400000 s.
// toe - toc = 200000, within 302400: toe stays, 200000 s = 2 days (172800) + 27200 s =
// 2005-03-29 07:33:20. ttr - toc = 400000 > 302400, so ttr = 400000 - 604800 = -204800 s
// = 2005-03-27 00:00:00 minus 2 days (172800) and 32000 s = 2005-03-24 15:06:40. A reader
// that adjusts `ttr` against the adjusted `toe` finds 400000 - 200000 = 200000, which
// is within the limit, and keeps ttr = 400000 s = 2005-03-31 15:06:40.
#[test]
fn week_handover_ttr_is_adjusted_against_toc() {
    let calendar = |ep: [f64; 6]| Time::from_calendar(ep).unwrap();
    let mut lines = g03_with_line(
        0,
        &G03_RECORD[0].replacen("05  4  2  0  0  0.0", "05  3 27  0  0  0.0", 1),
    );
    lines[3] = G03_RECORD[3].replacen("5.184000000000D+05", "2.000000000000D+05", 1);
    lines[7] = G03_RECORD[7].replacen("5.112180000000D+05", "4.000000000000D+05", 1);
    let nav = parse_lines(&lines).unwrap();
    let eph = &nav.ephemerides()[0];
    assert_eq!(eph.toe, calendar([2005.0, 3.0, 29.0, 7.0, 33.0, 20.0]));
    assert_eq!(eph.ttr, calendar([2005.0, 3.0, 24.0, 15.0, 6.0, 40.0]));
}
