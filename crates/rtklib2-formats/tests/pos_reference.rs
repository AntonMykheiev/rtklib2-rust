//! Comparison of the `.pos` file of `PosWriter` with the stored output of the C
//! program `rnx2rtkp` built from the reference commit.
//!
//! Source of the expected bytes: `testdata/reference/spp_gps_0759.pos`. The C call chain
//! that writes it is `postpos` and `outheader` (`src/postpos.c:135`), which calls
//! `outsolhead` and `outsolheads` (`src/solution.c:1826` and `:1633`) for the legend,
//! and `outsols` (`src/solution.c:1725`) with `outpos` (`src/solution.c:1234`) for each
//! solution; the number formats are the `printf` rule of C11 7.21.6.1. The run is
//! `rnx2rtkp -p 0 -sys G`, see `testdata/reference/commands.txt`.
//!
//! The writer prints the standard deviations from `f64`, C from `float` (known
//! difference K10, design section 7). The six standard deviation fields can differ in
//! the last digit; every other field is equal as text.

mod common;

use common::{
    DEVIATION_BOUND, POS_COLUMN_NAMES, POS_DEVIATION_COLUMNS, pos_field_differences, testdata,
};
use rtklib2_core::ephemeris::Navigation;
use rtklib2_core::spp::{Solution, Spp, SppOptions};
use rtklib2_formats::pos::{PosHeader, PosWriter};
use rtklib2_formats::rinex::{read_nav_file, read_obs_file};

/// The program name of the test. The stored C file has `rnx2rtkp ver.EX 2.5.1`, so
/// line 1 differs by design.
const PROGRAM: &str = "rtklib2 test";

/// The input names of the header: the strings that the C run got
/// (`testdata/reference/commands.txt`, run `spp_gps_0759`), not a path of this host.
const OBS_INPUT: &str = "testdata/rinex/07590920.05o";
const NAV_INPUT: &str = "testdata/rinex/07590920.05n";

/// Number of lines of the stored file: 8 header lines and 115 solution lines.
const LINES: usize = 123;

/// Number of header lines of the stored file (the first line is the program line).
const HEADER_LINES: usize = 8;

/// Number of solution lines of the stored file.
const SOLUTIONS: usize = 115;

fn solutions() -> (PosHeader, Vec<Solution>) {
    let obs = read_obs_file(testdata("rinex/07590920.05o")).expect("stored observation file");
    let nav: Navigation =
        read_nav_file(testdata("rinex/07590920.05n")).expect("stored navigation file");
    let header = PosHeader {
        program: PROGRAM.to_string(),
        inputs: vec![OBS_INPUT.to_string(), NAV_INPUT.to_string()],
        first_epoch: obs.epochs.first().expect("epochs").time,
        last_epoch: obs.epochs.last().expect("epochs").time,
    };
    // An epoch without a solution gives no line, as in C (`outsols` is not called).
    let mut spp = Spp::new(SppOptions::default());
    let solutions = obs
        .epochs
        .iter()
        .filter_map(|epoch| spp.solve(epoch, &nav).ok())
        .collect();
    (header, solutions)
}

fn written() -> Vec<u8> {
    let (header, solutions) = solutions();
    let mut writer = PosWriter::new(Vec::new(), &header).expect("header");
    for solution in &solutions {
        writer.write(solution).expect("line");
    }
    writer.into_inner()
}

fn lines_of(bytes: &[u8]) -> Vec<&[u8]> {
    bytes.split_inclusive(|b| *b == b'\n').collect()
}

/// Outcome rule 2 of RR-11 and the decision of the second amendment.
#[test]
fn written_file_matches_the_c_file() {
    let stored_path = testdata("reference/spp_gps_0759.pos");
    let stored = std::fs::read(&stored_path).expect("stored file");
    let bytes = written();
    let ours = lines_of(&bytes);
    let theirs = lines_of(&stored);

    assert_eq!(theirs.len(), LINES);
    assert_eq!(ours.len(), LINES);

    // Line 1: the program line, with LF.
    assert_eq!(ours[0], b"% program   : rtklib2 test\n");
    // Lines 2 to 8: the inputs, the times, the line `%`, the two legend lines. Byte
    // equal with the line ends: LF for the header, CR LF for the legend.
    for (number, (mine, c)) in ours
        .iter()
        .zip(&theirs)
        .enumerate()
        .take(HEADER_LINES)
        .skip(1)
    {
        assert_eq!(mine, c, "line {}", number + 1);
    }

    let mut equal_lines = 0;
    let mut differing_fields = Vec::new();
    for (number, (mine, c)) in ours.iter().zip(&theirs).enumerate().skip(HEADER_LINES) {
        // Every solution line ends with CR LF and has the length of the C line.
        assert!(mine.ends_with(b"\r\n"), "line {}", number + 1);
        assert_eq!(mine.len(), c.len(), "line {} length", number + 1);
        if mine == c {
            equal_lines += 1;
            continue;
        }
        let mine = std::str::from_utf8(mine).expect("ASCII");
        let c = std::str::from_utf8(c).expect("ASCII");
        for difference in pos_field_differences(mine, c) {
            differing_fields.push((number + 1, difference));
        }
    }

    println!("lines of the written file: {}", ours.len());
    println!("solution lines byte-equal to the C lines: {equal_lines} of {SOLUTIONS}");
    println!(
        "standard deviation fields that differ (K10): {}",
        differing_fields.len()
    );
    for (line, difference) in &differing_fields {
        println!(
            "line {line}, column {} ({}): written {}, C {}",
            difference.column + 1,
            POS_COLUMN_NAMES[difference.column],
            difference.first,
            difference.second
        );
    }

    for (line, difference) in &differing_fields {
        // Only a standard deviation may differ, by one print step (0.0001 m): the two
        // texts differ, so the difference is at least one step, and the bound allows
        // one step and a float margin only.
        assert!(
            POS_DEVIATION_COLUMNS.contains(&difference.column),
            "line {line}: column {} ({}) differs: written {}, C {}",
            difference.column + 1,
            POS_COLUMN_NAMES[difference.column],
            difference.first,
            difference.second
        );
        let a: f64 = difference.first.parse().expect("number");
        let b: f64 = difference.second.parse().expect("number");
        assert!(
            (a - b).abs() <= DEVIATION_BOUND,
            "line {line}: {} differs by more than one print step: {a} against {b}",
            POS_COLUMN_NAMES[difference.column]
        );
    }
    assert_eq!(
        equal_lines + differing_fields_lines(&differing_fields),
        SOLUTIONS
    );
}

/// The number of different lines in a list of differing fields.
fn differing_fields_lines(fields: &[(usize, common::PosFieldDifference)]) -> usize {
    let mut lines: Vec<usize> = fields.iter().map(|(line, _)| *line).collect();
    lines.dedup();
    lines.len()
}
