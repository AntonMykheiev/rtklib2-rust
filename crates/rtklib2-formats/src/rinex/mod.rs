// Derived from RTKLIB-EX (commit 62d4677), Copyright (c) 2007-2020, T. Takasu. BSD 2-Clause license, see LICENSE.

//! RINEX readers and the helpers that they share.
//!
//! Column positions are the ones of the RINEX 2.11 and RINEX 3 documents and of the C reader
//! (`src/rinex.c` of RTKLIB-EX). All helpers work on bytes, because a RINEX line can
//! hold bytes that are not UTF-8 (for example in a `COMMENT` line), and a column
//! position can cut a multi-byte character.

mod nav;
mod obs;

pub use nav::{read_nav, read_nav_file};
pub use obs::{RinexObs, read_obs, read_obs_file};

use crate::Error;
use rtklib2_core::sat::Satellite;
use rtklib2_core::time::Time;
use std::io::BufRead;

/// First RINEX version that the readers accept (RINEX 2).
pub(crate) const FIRST_VERSION: f64 = 2.0;

/// Last RINEX 2 version. The readers accept a larger limit of their own (RINEX 3). C:
/// `ver<=2.99` selects the RINEX 2 layout of the observation reader (`src/rinex.c:460`,
/// `:743`) and the time of the day of a GLONASS record (`src/rinex.c:1331`), and
/// `ver>=3.0` the RINEX 3 layout of the navigation reader (`src/rinex.c:1421`).
pub(crate) const LAST_VERSION: f64 = 2.99;

/// Column and width of the version. C: `str2num(buff,0,9)`, `src/rinex.c:673`.
const VERSION_COLUMN: usize = 0;
const VERSION_WIDTH: usize = 9;

/// First RINEX 3 version. C: `ver<=2.99` selects the RINEX 2 layout and any larger number
/// the RINEX 3 layout in the observation reader (`src/rinex.c:743`, `:771`); the navigation
/// reader takes the RINEX 3 layout for `ver>=3.0` (`src/rinex.c:1421`, `:1425`). A version
/// between [`LAST_VERSION`] and this one is not a version of the standard: the readers give
/// [`Error::UnsupportedVersion`] for it (known difference D9).
pub(crate) const FIRST_VERSION_3: f64 = 3.0;

/// Column of the file type letter. C: `*type=buff[20]`, `src/rinex.c:693`.
const FILE_TYPE_COLUMN: usize = 20;

/// Column of the satellite system letter. C: `sc = buff[40];`, `src/rinex.c:694`.
const SYSTEM_COLUMN: usize = 40;

/// Column of the header label. C: `label=buff+60`, `src/rinex.c:660` and `:358`.
const LABEL_COLUMN: usize = 60;

/// Width of the text of the six calendar numbers of an epoch line (the epoch time).
/// C: `str2time(buff,0,26,time)`, `src/rinex.c:756`.
pub(crate) const EPOCH_TIME_WIDTH: usize = 26;

/// Number of calendar numbers that `str2time` reads (year, month, day, hour, minute,
/// second). C: `str2time`, `src/rtkcmn.c:1600`.
const CALENDAR_FIELDS: usize = 6;

/// A two-digit year below this limit is a year after 2000, otherwise one after 1900.
/// C: `ep[0]<80.0`, `str2time`, `src/rtkcmn.c:1610`.
const YEAR_PIVOT: f64 = 80.0;

/// A year below this limit is a two-digit year. C: `ep[0]<100.0`, `str2time`,
/// `src/rtkcmn.c:1610`.
const TWO_DIGIT_YEAR_LIMIT: f64 = 100.0;

/// Added to a two-digit year below [`YEAR_PIVOT`]. C: `str2time`, `src/rtkcmn.c:1610`.
const CENTURY_2000: f64 = 2000.0;

/// Added to a two-digit year from [`YEAR_PIVOT`] on. C: `str2time`, `src/rtkcmn.c:1610`.
const CENTURY_1900: f64 = 1900.0;

/// Reason text of a time that does not parse.
const REASON_BAD_TIME: &str = "epoch time does not parse";

/// Reason text of a time with a value out of range.
const REASON_TIME_RANGE: &str = "epoch time is out of range";

/// The bytes of `line` from column `start` on, at most `width` of them. A column
/// behind the end of the line gives an empty field: a short line is blank.
pub(crate) fn field(line: &[u8], start: usize, width: usize) -> &[u8] {
    let begin = start.min(line.len());
    let end = start.saturating_add(width).min(line.len());
    line.get(begin..end).unwrap_or_default()
}

/// A field that is not a number.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct BadNumber;

/// True for the bytes that C `isspace` accepts in the "C" locale.
fn is_space(byte: u8) -> bool {
    byte == b' ' || (b'\t'..=b'\r').contains(&byte)
}

/// The bytes without the blanks at both ends.
fn trim(bytes: &[u8]) -> &[u8] {
    let start = bytes
        .iter()
        .position(|&b| !is_space(b))
        .unwrap_or(bytes.len());
    let end = bytes
        .iter()
        .rposition(|&b| !is_space(b))
        .map_or(start, |p| p + 1);
    bytes.get(start..end).unwrap_or_default()
}

/// True when the bytes are empty or only blanks (C `isspace`).
pub(crate) fn is_blank(bytes: &[u8]) -> bool {
    trim(bytes).is_empty()
}

/// Reads a number field. C: `str2num`, `src/rtkcmn.c:1576`.
///
/// A field of blanks (or an empty one) is `Ok(None)`. The letters `d` and `D` are an
/// exponent mark, as in C. Text that is not a finite number is an error. Known
/// difference K7: C reads a prefix (`strtod`) and gives 0.0 when nothing parses.
pub(crate) fn parse_number(field: &[u8]) -> Result<Option<f64>, BadNumber> {
    let field = trim(field);
    if field.is_empty() {
        return Ok(None);
    }
    let text = std::str::from_utf8(field).map_err(|_| BadNumber)?;
    let text = text.replace(['d', 'D'], "E");
    match text.parse::<f64>() {
        Ok(value) if value.is_finite() => Ok(Some(value)),
        _ => Err(BadNumber),
    }
}

/// Reads the six calendar numbers of an epoch time. C: `str2time`,
/// `src/rtkcmn.c:1600`.
///
/// The numbers are separated by blanks. A year below 100 gets 2000 when it is below 80
/// and 1900 otherwise. The text after the sixth number is not read, as in C. The
/// error is a reason text for a `Header` or `Record` error. Known difference K7: C
/// reads a prefix of a token (`sscanf`) and gives the time 0 for a month or a year
/// out of range (`epoch2time`).
pub(crate) fn parse_time(field: &[u8]) -> Result<Time, &'static str> {
    let mut values = [0.0; CALENDAR_FIELDS];
    let mut tokens = field.split(|&b| is_space(b)).filter(|t| !t.is_empty());
    for value in &mut values {
        let token = tokens.next().ok_or(REASON_BAD_TIME)?;
        *value = parse_number(token).ok().flatten().ok_or(REASON_BAD_TIME)?;
    }
    if let Some(year) = values.first_mut()
        && *year < TWO_DIGIT_YEAR_LIMIT
    {
        *year += if *year < YEAR_PIVOT {
            CENTURY_2000
        } else {
            CENTURY_1900
        };
    }
    Time::from_calendar(values).map_err(|_| REASON_TIME_RANGE)
}

/// The part of a header line from column 60 on: the label. Empty for a short line.
pub(crate) fn header_label(line: &[u8]) -> &[u8] {
    line.get(LABEL_COLUMN..).unwrap_or_default()
}

/// True when the label holds the text. C: `strstr(label,"...")`.
pub(crate) fn label_has(label: &[u8], text: &str) -> bool {
    let text = text.as_bytes();
    if text.is_empty() {
        return true;
    }
    label.windows(text.len()).any(|window| window == text)
}

/// The file type letter of the line `RINEX VERSION / TYPE` (column 20): a blank for a
/// short line. C: `src/rinex.c:693`.
pub(crate) fn file_type_letter(line: &[u8]) -> u8 {
    line.get(FILE_TYPE_COLUMN).copied().unwrap_or(b' ')
}

/// The satellite system letter of the line `RINEX VERSION / TYPE` (column 40): a blank for
/// a short line. C: `src/rinex.c:694`. Each reader keeps its own map of the letter.
pub(crate) fn system_letter(line: &[u8]) -> u8 {
    line.get(SYSTEM_COLUMN).copied().unwrap_or(b' ')
}

/// Reads a satellite id of 3 columns. An id that is not valid gives `None`, and C
/// drops the record (`satid2no`, `src/rtkcmn.c:475`).
pub(crate) fn parse_satellite(id: &[u8]) -> Option<Satellite> {
    std::str::from_utf8(id).ok()?.parse().ok()
}

/// Reads the line `RINEX VERSION / TYPE` for a reader of one file type and gives the
/// version. C: `readrnxh`, `src/rinex.c:672-712`; the file type decides the header
/// decoder (`src/rinex.c:720-727`).
///
/// A file type other than `file_type` is [`Error::WrongFileType`]. This is checked
/// first, as the reader needs the type before it reads the version. A version that
/// does not parse is [`Error::Header`]; a version outside 2.00 to `last`, and a version
/// above [`LAST_VERSION`] and below [`FIRST_VERSION_3`] (the gap, D9), is
/// [`Error::UnsupportedVersion`]. C has no such limits in `readrnxh`: it reads any
/// number and keeps going with the layout that the version selects.
pub(crate) fn parse_version_line_up_to(
    line: &Line,
    file_type: u8,
    last: f64,
) -> Result<f64, Error> {
    let found = file_type_letter(&line.bytes);
    if found != file_type {
        return Err(Error::WrongFileType {
            found: char::from(found),
        });
    }
    let version = parse_number(field(&line.bytes, VERSION_COLUMN, VERSION_WIDTH))
        .ok()
        .flatten()
        .ok_or(Error::Header {
            line: line.number,
            reason: "the RINEX version does not parse",
        })?;
    if !(FIRST_VERSION..=last).contains(&version)
        || (version > LAST_VERSION && version < FIRST_VERSION_3)
    {
        return Err(Error::UnsupportedVersion { version });
    }
    Ok(version)
}

/// One line of a file, without the line end (LF or CR LF).
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) struct Line {
    /// Line number in the file, from 1.
    pub(crate) number: usize,
    /// The bytes of the line.
    pub(crate) bytes: Vec<u8>,
}

/// Reads the lines of a file as bytes and counts them.
pub(crate) struct Lines<R> {
    reader: R,
    number: usize,
}

impl<R: BufRead> Lines<R> {
    /// Starts at the first line.
    pub(crate) fn new(reader: R) -> Lines<R> {
        Lines { reader, number: 0 }
    }

    /// The number of the last line that was read (0 before the first).
    pub(crate) fn number(&self) -> usize {
        self.number
    }

    /// Reads the next line. `Ok(None)` at the end of the file. A line end is LF or
    /// CR LF; bytes that are not UTF-8 are kept.
    pub(crate) fn next_line(&mut self) -> std::io::Result<Option<Line>> {
        let mut bytes = Vec::new();
        if self.reader.read_until(b'\n', &mut bytes)? == 0 {
            return Ok(None);
        }
        self.number = self.number.saturating_add(1);
        if bytes.last() == Some(&b'\n') {
            bytes.pop();
            if bytes.last() == Some(&b'\r') {
                bytes.pop();
            }
        }
        Ok(Some(Line {
            number: self.number,
            bytes,
        }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rtklib2_core::time::Time;

    // Source of the cases of `parse_number` and `parse_time`: the C unit tests
    // reference/RTKLIB-EX/test/utest/t_time.c, utest1 (line 12, `str2num`) and utest2
    // (line 31, `str2time`). The C value 0.0 of a blank field is `None` here, and a
    // text that does not parse is an error. The C cases with a negative start column
    // (`str2num(s1,-1,10)`, `str2time(s1,-1,10)`) have no Rust form: a column is a
    // `usize`.

    const S1: &[u8] = b"123456789012345678901234567890";
    const S2: &[u8] = b"....3D45......................";
    const S3: &[u8] = b"...  3456.789 ................";

    fn number(line: &[u8], start: usize, width: usize) -> Option<f64> {
        parse_number(field(line, start, width)).unwrap()
    }

    #[test]
    fn number_t_time_c_utest1() {
        // t_time.c:17 str2num(s1,0,0): width 0.
        assert_eq!(number(S1, 0, 0), None);
        // t_time.c:18 str2num(s1,30,10): start at the end of the line.
        assert_eq!(number(S1, 30, 10), None);
        // t_time.c:19 str2num(s1,10,0).
        assert_eq!(number(S1, 10, 0), None);
        // t_time.c:21 str2num(s1,0,3).
        assert_eq!(number(S1, 0, 3), Some(123.0));
        // t_time.c:22 str2num(s1,10,6).
        assert_eq!(number(S1, 10, 6), Some(123456.0));
        // t_time.c:23 str2num(s1,28,10): the field is cut at the end of the line.
        assert_eq!(number(S1, 28, 10), Some(90.0));
        // t_time.c:24 str2num(s2,4,4): the exponent letter D.
        assert_eq!(number(S2, 4, 4), Some(3e45));
        // t_time.c:25 str2num(s3,4,8): blanks around the number.
        assert_eq!(number(S3, 4, 8), Some(3456.78));
    }

    #[test]
    fn number_start_after_the_end_of_the_line_is_blank() {
        assert_eq!(number(S1, 31, 4), None);
        assert_eq!(number(S1, usize::MAX, usize::MAX), None);
        assert_eq!(number(b"", 0, 10), None);
    }

    #[test]
    fn number_blank_and_lower_case_exponent() {
        assert_eq!(number(b"      ", 0, 6), None);
        assert_eq!(number(b" \t\r ", 0, 4), None);
        assert_eq!(number(b"1d3", 0, 3), Some(1000.0));
        assert_eq!(number(b"-1.5e2", 0, 6), Some(-150.0));
    }

    // Known difference K7: C `str2num` reads a prefix and gives 0.0 for text that
    // does not parse (`strtod`, `src/rtkcmn.c:1576`): "12ab" gives 12.0, "abc" gives
    // 0.0. Here both are errors. A value that is not finite is an error too.
    #[test]
    fn number_text_that_does_not_parse_is_an_error() {
        for text in [
            &b"12ab"[..],
            b"abc",
            b"1 2",
            b"--1",
            b"nan",
            b"inf",
            b"-Infinity",
            b".",
            b"\xff\xfe",
        ] {
            assert!(
                parse_number(field(text, 0, text.len())).is_err(),
                "{text:?}"
            );
        }
    }

    fn time(line: &[u8], start: usize, width: usize) -> Result<[f64; 6], &'static str> {
        parse_time(field(line, start, width)).map(Time::to_calendar)
    }

    const T1: &[u8] = b"....2004 1 1 0 1 2.345........";
    const T2: &[u8] = b"....  00 2 3 23 59 59.999.....";
    const T3: &[u8] = b"....  80 10 30 6 58 9.........";
    const T4: &[u8] = b"....  37 12 31 1 2 3 .........";

    #[test]
    fn time_t_time_c_utest2() {
        // t_time.c:41-43: width 0, start at the end of the line: error (C: s<0).
        assert!(time(T1, 0, 0).is_err());
        assert!(time(T1, 30, 10).is_err());
        assert!(time(T1, 10, 0).is_err());
        // t_time.c:45 str2time(s1,4,17): the second is 2.34 (the field ends there).
        let ep = time(T1, 4, 17).unwrap();
        assert_eq!(ep[..5], [2004.0, 1.0, 1.0, 0.0, 1.0]);
        assert!((ep[5] - 2.34).abs() < 1e-14);
        // t_time.c:47 str2time(s2,4,21): the year 00 is 2000.
        let ep = time(T2, 4, 21).unwrap();
        assert_eq!(ep[..5], [2000.0, 2.0, 3.0, 23.0, 59.0]);
        assert!((ep[5] - 59.999).abs() < 1e-13);
        // t_time.c:49 str2time(s3,4,20) cut to the 17 columns that hold the numbers:
        // the year 80 is 1980. (The C field has 3 more dots: see the K7 test below.)
        assert_eq!(
            time(T3, 4, 17).unwrap(),
            [1980.0, 10.0, 30.0, 6.0, 58.0, 9.0]
        );
        // t_time.c:51 str2time(s4,4,20): the year 37 is 2037; the text after the
        // sixth number ("...") is not read.
        assert_eq!(
            time(T4, 4, 20).unwrap(),
            [2037.0, 12.0, 31.0, 1.0, 2.0, 3.0]
        );
    }

    // Known difference K7: t_time.c:49 reads `str2time(s3,4,20)` as 1980/10/30
    // 06:58:09, because C `sscanf` reads the prefix "9." of the token "9...". Here the
    // sixth token "9..." does not parse and the result is an error.
    #[test]
    fn time_sixth_token_with_trailing_text_is_an_error() {
        assert!(time(T3, 4, 20).is_err());
    }

    #[test]
    fn time_two_digit_year_pivot_and_bad_fields() {
        assert_eq!(
            time(b"79 1 1 0 0 0", 0, 12).unwrap(),
            [2079.0, 1.0, 1.0, 0.0, 0.0, 0.0]
        );
        assert_eq!(
            time(b"99 1 1 0 0 0", 0, 12).unwrap(),
            [1999.0, 1.0, 1.0, 0.0, 0.0, 0.0]
        );
        // Fewer than six numbers, month 13, text, a byte that is not UTF-8.
        assert!(time(b"2004 1 1 0 1", 0, 12).is_err());
        assert!(time(b"2004 13 1 0 1 2", 0, 15).is_err());
        assert!(time(b"2004 1 x 0 1 2", 0, 14).is_err());
        assert!(time(b"2004 1 1 0 1 \xff", 0, 14).is_err());
    }

    #[test]
    fn field_is_clamped_to_the_line() {
        assert_eq!(field(b"abcdef", 2, 3), b"cde");
        assert_eq!(field(b"abcdef", 4, 10), b"ef");
        assert_eq!(field(b"abcdef", 6, 1), b"");
        assert_eq!(field(b"abcdef", 9, 1), b"");
        assert_eq!(field(b"abcdef", 2, usize::MAX), b"cdef");
    }

    #[test]
    fn label_starts_at_column_60() {
        let mut line = vec![b' '; 60];
        line.extend_from_slice(b"END OF HEADER");
        assert!(label_has(header_label(&line), "END OF HEADER"));
        assert!(!label_has(header_label(&line), "COMMENT"));
        // A short line has no label.
        assert!(header_label(b"short").is_empty());
        assert!(!label_has(header_label(&line[..60]), "END OF HEADER"));
        // C `strstr` finds the label text anywhere after column 60.
        line.splice(60..60, *b"  ");
        assert!(label_has(header_label(&line), "END OF HEADER"));
    }

    #[test]
    fn label_has_an_empty_text_does_not_panic() {
        // Rule of the helper (RR-9 reuses it): the empty text is in every label.
        assert!(label_has(b"", ""));
        assert!(label_has(b"COMMENT", ""));
    }

    #[test]
    fn lines_split_on_lf_and_crlf_and_count_from_one() {
        let mut lines = Lines::new(&b"one\r\ntwo\nthree\xff\n\nlast"[..]);
        assert_eq!(lines.number(), 0);
        let mut seen = Vec::new();
        while let Some(line) = lines.next_line().unwrap() {
            seen.push((line.number, line.bytes));
        }
        assert_eq!(
            seen,
            [
                (1, b"one".to_vec()),
                (2, b"two".to_vec()),
                (3, b"three\xff".to_vec()),
                (4, Vec::new()),
                (5, b"last".to_vec()),
            ]
        );
        assert_eq!(lines.number(), 5);
        assert!(lines.next_line().unwrap().is_none());
    }

    fn version_line(text: &str) -> Line {
        Line {
            number: 7,
            bytes: format!("{text:<60}RINEX VERSION / TYPE").into_bytes(),
        }
    }

    // Source: `readrnxh`, `src/rinex.c:673` (version from column 0, width 9) and `:693`
    // (file type from column 20). The limits are the rule of `parse_version_line_up_to`: 2.00 to
    // `last`, without the gap between 2.99 and 3.00 (D9).
    #[test]
    fn version_line_gives_the_version_for_the_expected_type() {
        let line = version_line("     2.10           N: GPS NAV DATA");
        assert_eq!(
            parse_version_line_up_to(&line, b'N', LAST_VERSION).unwrap(),
            2.10
        );
        let line = version_line("     2.99           O");
        assert_eq!(
            parse_version_line_up_to(&line, b'O', LAST_VERSION).unwrap(),
            2.99
        );
    }

    #[test]
    fn version_line_errors() {
        let line = version_line("     2.10           N: GPS NAV DATA");
        assert!(matches!(
            parse_version_line_up_to(&line, b'O', LAST_VERSION),
            Err(Error::WrongFileType { found: 'N' })
        ));
        let line = version_line("     3.04           N");
        assert!(matches!(
            parse_version_line_up_to(&line, b'N', LAST_VERSION),
            Err(Error::UnsupportedVersion { version }) if version == 3.04
        ));
        let line = version_line("     1.99           N");
        assert!(matches!(
            parse_version_line_up_to(&line, b'N', LAST_VERSION),
            Err(Error::UnsupportedVersion { .. })
        ));
        let line = version_line("     abc            N");
        assert!(matches!(
            parse_version_line_up_to(&line, b'N', LAST_VERSION),
            Err(Error::Header { line: 7, .. })
        ));
        // A blank version is an error, not 0.0.
        let line = version_line("                    N");
        assert!(matches!(
            parse_version_line_up_to(&line, b'N', LAST_VERSION),
            Err(Error::Header { line: 7, .. })
        ));
    }

    // The gap (D9): with `last` 3.05, 2.99 and 3.00 read and 2.995 is an error; the versions
    // above `last` and below 2.00 are errors too.
    #[test]
    fn version_line_gap_between_2_99_and_3_00_is_an_error() {
        let read = |text: &str| {
            let line = version_line(&format!("{text:>9}           N"));
            parse_version_line_up_to(&line, b'N', 3.05)
        };
        assert_eq!(read("2.99").unwrap(), 2.99);
        assert_eq!(read("3.00").unwrap(), 3.0);
        assert_eq!(read("3.05").unwrap(), 3.05);
        for text in ["2.995", "2.991", "3.051", "1.99"] {
            assert!(
                matches!(read(text), Err(Error::UnsupportedVersion { .. })),
                "{text}"
            );
        }
    }

    #[test]
    fn letters_of_the_version_line_are_blank_for_a_short_line() {
        let line = version_line("     3.04           N: GNSS NAV DATA    M: MIXED");
        assert_eq!(file_type_letter(&line.bytes), b'N');
        assert_eq!(system_letter(&line.bytes), b'M');
        assert_eq!(file_type_letter(b"short"), b' ');
        assert_eq!(system_letter(b"short"), b' ');
    }

    #[test]
    fn satellite_id_is_read_with_the_c_rules_of_the_core() {
        assert_eq!(
            parse_satellite(b"E14"),
            Some(Satellite::new(rtklib2_core::sat::System::Galileo, 14).unwrap())
        );
        assert_eq!(parse_satellite(b"C57"), None);
        assert_eq!(parse_satellite(b"\xff\xfe\xfd"), None);
    }
}
