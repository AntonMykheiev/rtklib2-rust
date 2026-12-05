// Derived from RTKLIB-EX (commit 62d4677), Copyright (c) 2007-2020, T. Takasu. BSD 2-Clause license, see LICENSE.

//! Reader of RINEX 2 GPS navigation files.
//!
//! Ported from `readrnxh`, `decode_navh`, `readrnxnavb`, `decode_eph` and `readrnxnav`
//! of `src/rinex.c` at the reference commit. Column positions are the ones of the
//! RINEX 2.11 document (table A3 and A4) and of the C reader.

use super::{
    Line, Lines, field, header_label, is_blank, label_has, parse_number, parse_time,
    parse_version_line,
};
use crate::Error;
use rtklib2_core::atmos::Klobuchar;
use rtklib2_core::ephemeris::{Ephemeris, GroupDelay, Navigation, ura_index};
use rtklib2_core::sat::{Satellite, System};
use rtklib2_core::time::Time;
use std::io::BufRead;
use std::path::Path;

/// File type letter of a GPS navigation file. C: `case 'N'`, `src/rinex.c:722`.
const NAVIGATION_FILE_TYPE: u8 = b'N';

/// Column of the first value of the lines `ION ALPHA` and `ION BETA`. C: `j=2`,
/// `src/rinex.c:532` and `:537`.
const ION_COLUMN: usize = 2;

/// Width of one value of the lines `ION ALPHA` and `ION BETA`. C: `j+=12`,
/// `str2num(buff,j,12)`, `src/rinex.c:532` and `:537`.
const ION_WIDTH: usize = 12;

/// Number of values of the line `ION ALPHA` and of the line `ION BETA`. C: `i<4`,
/// `src/rinex.c:532` and `:537`.
const ION_VALUES: usize = 4;

/// Column and width of the PRN of a record. C: `str2num(buff,0,2)`, `src/rinex.c:1433`.
const PRN_COLUMN: usize = 0;
const PRN_WIDTH: usize = 2;

/// Column of the time of clock. C: `sp=3` and `str2time(buff+sp,0,19,&toc)`,
/// `src/rinex.c:1405` and `:1447`.
const TOC_COLUMN: usize = 3;

/// Width of the time of clock. C: `str2time(buff+sp,0,19,&toc)`, `src/rinex.c:1447`.
const TOC_WIDTH: usize = 19;

/// Width of one value of a record. C: `p+=19`, `str2num(p,0,19)`, `src/rinex.c:1452`
/// and `:1458`.
const VALUE_WIDTH: usize = 19;

/// Column of the first value of the first line of a record (after the time of
/// clock). C: `p=buff+sp+19`, `src/rinex.c:1452`.
const FIRST_LINE_COLUMN: usize = TOC_COLUMN + TOC_WIDTH;

/// Number of values on the first line of a record. C: `j<3`, `src/rinex.c:1452`.
const FIRST_LINE_VALUES: usize = 3;

/// Number of values on each following line. C: `j<4`, `src/rinex.c:1458`.
const NEXT_LINE_VALUES: usize = 4;

/// Number of values of a record. C: `i>=31`, `src/rinex.c:1472`: 3 values on the first
/// line and 7 lines of 4 values.
const RECORD_VALUES: usize = 31;

/// Number of lines of a record after the first. C: the 28 values of the following
/// lines, `src/rinex.c:1458`.
const NEXT_LINES: usize = (RECORD_VALUES - FIRST_LINE_VALUES) / NEXT_LINE_VALUES;

// Indexes of the values of a record: the array `data[]` of C `decode_eph`,
// `src/rinex.c:1197` (the GPS branch is `:1225-1245`). The order is the one of the
// broadcast orbit lines of the RINEX 2.11 document, table A4.
const F0: usize = 0;
const F1: usize = 1;
const F2: usize = 2;
const IODE: usize = 3;
const CRS: usize = 4;
const DELN: usize = 5;
const M0: usize = 6;
const CUC: usize = 7;
const ECC: usize = 8;
const CUS: usize = 9;
const SQRT_A: usize = 10;
const TOES: usize = 11;
const CIC: usize = 12;
const OMG0: usize = 13;
const CIS: usize = 14;
const I0: usize = 15;
const CRC: usize = 16;
const OMG: usize = 17;
const OMGD: usize = 18;
const IDOT: usize = 19;
const CODE: usize = 20;
const WEEK: usize = 21;
const FLAG: usize = 22;
const URA: usize = 23;
const SVH: usize = 24;
const TGD: usize = 25;
const IODC: usize = 26;
const TTR: usize = 27;
const FIT: usize = 28;

/// The values of one record, in the order of the file.
type Values = [f64; RECORD_VALUES];

/// The navigation data of a RINEX 2 GPS navigation file.
///
/// Reads the header and the records, and gives the container of the records and of
/// the Klobuchar parameters. The records go through [`Navigation::new`], which sorts
/// them and removes duplicates by its own rule; this is the known difference D11 from C
/// `uniqnav` (`uniqeph`, `src/rtkcmn.c:2972`). The reader itself does neither.
///
/// The C chain is `readrnxnav` (`src/rinex.c:1531`) around `readrnxnavb`
/// (`src/rinex.c:1400`), which calls `decode_eph` (`src/rinex.c:1197`), and `readrnxh`
/// (`src/rinex.c:657`) with `decode_navh` (`src/rinex.c:523`) for the header; then
/// `uniqnav` and `uniqeph` (`src/rtkcmn.c:3087` and `:2972`).
///
/// # Header
///
/// Versions 2.00 to 2.99 are read; RINEX 3 and 4 give [`Error::UnsupportedVersion`]
/// (a later slice adds them). A file type other than `N` (GPS) gives
/// [`Error::WrongFileType`]; GLONASS (`G`) and SBAS (`H`) files are for a later slice.
/// A missing `RINEX VERSION / TYPE` or `END OF HEADER` gives [`Error::Header`]. The
/// Klobuchar parameters are read from the lines `ION ALPHA` and `ION BETA`
/// (`decode_navh`, `src/rinex.c:523`, writes `nav->ion_gps[0..4]` at `:532` and
/// `nav->ion_gps[4..8]` at `:537`). When both lines are missing, [`Navigation::klobuchar`]
/// is `None`: in C the eight values stay 0.0 (`navs` is a static, zeroed variable,
/// `src/postpos.c:61`), and the model then uses its default parameters (`ionmodel`,
/// `src/rtkcmn.c:3686`, when `norm(ion,8)<=0.0`; called from `ionocorr`,
/// `src/pntpos.c:232`). When one line is missing, the result is `Some` and the four
/// values of the missing line are 0.0, as in C. The lines `DELTA-UTC: A0,A1,T,W` and
/// `LEAP SECONDS` are not used.
///
/// # Records
///
/// Each record has 8 lines: the PRN (columns 0 and 1), the time of clock `toc`
/// (columns 3 to 21) and 3 values of 19 columns, then 7 lines of 4 values of 19
/// columns from column 3 (31 values; the exponent letter may be `D`). A value that is
/// blank, or that starts at or after the end of its line, is 0.0 (RINEX leaves spare
/// fields and the last values blank, so a missing fit interval is 0.0). C agrees for a
/// blank value inside the line and for a value that starts exactly at the end of the
/// line (C reads the line end, `str2num`, `src/rtkcmn.c:1576`); it differs for a value
/// that starts behind the end of the line (known difference K7, below). Lines that are
/// blank between records are skipped.
///
/// The values become the fields of [`Ephemeris`] as in `decode_eph` for GPS
/// (`src/rinex.c:1197-1245`): `toe` is `adjweek(gpst2time(week, toes), toc)` and `ttr`
/// is `adjweek(gpst2time(week, value 27), toc)` ([`Time::from_gps_week`] and
/// [`Time::adjust_week`]); `a` is the square of value 10; `sva` is
/// [`ura_index`] of value 23 (`uraindex`, `src/rinex.c:209`); `iode`, `iodc`, `week`,
/// `code`, `flag` and `svh` are the whole part of their values (the C cast to `int`).
/// A record whose PRN is not a GPS PRN (1 to 32) is skipped.
///
/// # Known difference K7
///
/// The reader gives an error with the line number where C skips, drops or reads 0.0:
///
/// - A field that does not parse gives [`Error::Record`] (or [`Error::Header`] in the
///   header), also for a value that C does not use. C reads the longest prefix that
///   `strtod` accepts (`str2num`, `src/rtkcmn.c:1576`), and 0.0 when there is none. That
///   includes `inf`, `nan` and hexadecimal numbers, and a number that overflows gives
///   infinity; this reader gives an error for all of these (it accepts finite decimal
///   numbers only). For a time of clock that does not parse, C
///   ends the record at once (`src/rinex.c:1447-1449`) and reads the next line as the
///   first line of a new record. A PRN that is not a number is the same case (C: 0, and
///   `decode_eph` skips the record, `src/rinex.c:1207`).
/// - A value that does not fit its type gives [`Error::Record`]: `iode`, `iodc`, `week`,
///   `code` and `flag` outside the range of `i32`, a negative or too large `svh`, and a
///   time of week of more than 1e9 s in absolute value (`toes` and value 27; exactly
///   1e9 s is accepted, as in C). C casts a
///   double that is out of range to `int`, which is undefined behavior
///   (`src/rinex.c:1225-1245`), stores a negative `svh` as it is, and replaces such a
///   time of week by 0.0 (`gpst2time`, `src/rtkcmn.c:1676`). This reader does not clamp
///   or wrap a value of the file.
/// - A file that ends inside a record gives [`Error::Record`] with the line number of
///   the first line of the record. C drops that record without a message: `fgets`
///   fails and `readrnxnavb` returns -1 (`src/rinex.c:1479`), and `readrnxnav` ends
///   the loop (`src/rinex.c:1544`).
/// - A file without `END OF HEADER` or without `RINEX VERSION / TYPE` gives
///   [`Error::Header`]. C ignores such a file: without `END OF HEADER` `readrnxh`
///   returns 0 (`src/rinex.c:732`); with `END OF HEADER` but no version line it returns
///   1 (`src/rinex.c:728`), and `readrnxfp` returns 0 for the blank file type
///   (`src/rinex.c:1674-1675`).
/// - A value of a record that starts behind the end of its line is 0.0 (a blank value).
///   C calls `str2num(p,0,19)` with `p` behind the end of the line (`src/rinex.c:1458`);
///   with a start of 0 `str2num` skips the length check (`src/rtkcmn.c:1583`) and reads
///   bytes that are not of this line. On lines 2 to 8 of a record these are the bytes
///   that an earlier `fgets` left in the buffer. `buff` is a local array of
///   `readrnxnavb` (`src/rinex.c:1406`), and every record starts a new call
///   (`src/rinex.c:1544`), so on line 1 of a record the buffer is not set and the
///   result is undefined. The same holds for the time of clock (`str2time`,
///   `src/rinex.c:1447`) and the values `f0` to `f2` of a first line that is shorter
///   than their columns. A value that
///   starts exactly at the end of the line is not this case: C reads the line end and
///   gets 0.0, as here. In the stored file this concerns only the values 29 and 30,
///   which no field uses; the fit interval (value 28) starts at the end of its line.
/// - A file with no record is an empty [`Navigation`]. C `readrnxnav` returns 0 for it
///   (`src/rinex.c:1556`) and the caller reports that there is no data.
///
/// A valid file gives the same data as in C.
///
/// # Limits of slice S2
///
/// - A PRN from 93 to 97 (the QZSS extension of RINEX 2) skips the record. C stores it
///   as a QZSS record (`satno(SYS_QZS,prn+100)`, `src/rinex.c:1442`; `decode_eph`
///   accepts QZSS, `src/rinex.c:1207`). A PRN outside 1 to 32 is skipped by C too.
///   Slice S3 adds QZSS.
/// - The version must be 2.00 to 2.99 and the file type must be `N`. `readrnxh`
///   (`src/rinex.c:657`) has no such check: it reads any version, and the letters
///   `G`, `H`, `J` and `L` select the other navigation layouts (`src/rinex.c:722-726`).
///   The satellite system letter in column 40 is not read; C uses it to choose the
///   record layout (`src/rinex.c:698-711` and `:1421`). Slice S3 adds these.
///
/// A blank line of 2 or more columns between records is skipped, as in C: C reads the
/// line with `fgets` into `buff` (the line end and then a NUL follow the blanks) and
/// decodes the time of clock from `buff+3` (`src/rinex.c:1447`). For a line of 2 columns
/// the NUL is at `buff[3]`, so C reads an empty text; for 3 columns it reads the line
/// end; for 4 or more columns it reads blanks and then the line end. In all three cases
/// the time does not parse and C goes on (`src/rinex.c:1447-1449`). For a line of fewer
/// than 2 columns (0 or 1) `buff+3` lies behind the NUL, in a buffer that is not set
/// (`src/rinex.c:1406`), which is undefined.
///
/// ```
/// use rtklib2_formats::rinex::read_nav;
///
/// let header = |content: &str, label: &str| format!("{content:<60}{label}\n");
/// let text = [
///     header("     2.10           N: GPS NAV DATA", "RINEX VERSION / TYPE"),
///     header("    1.1180D-08  1.4900D-08 -5.9600D-08 -5.9600D-08", "ION ALPHA"),
///     header("", "END OF HEADER"),
///     " 3 05  4  2  0  0  0.0 9.673088788990D-05 3.069544618480D-12 0.000000000000D+00\n".to_string(),
///     "    8.300000000000D+01 1.968750000000D+01 5.376652456590D-09 2.471116819930D+00\n".to_string(),
///     "    1.018866896630D-06 6.735791102980D-03 7.564201951030D-06 5.153730749130D+03\n".to_string(),
///     "    5.184000000000D+05-1.005828380580D-07 5.354931929380D-01-6.519258022310D-08\n".to_string(),
///     "    9.274337998890D-01 2.158750000000D+02 6.038989687590D-01-8.278916219240D-09\n".to_string(),
///     "   -1.525063547670D-10 1.000000000000D+00 1.316000000000D+03 0.000000000000D+00\n".to_string(),
///     "    0.000000000000D+00 0.000000000000D+00-4.190951585770D-09 5.950000000000D+02\n".to_string(),
///     "    5.112180000000D+05\n".to_string(),
/// ]
/// .concat();
/// let nav = read_nav(text.as_bytes())?;
/// assert_eq!(nav.ephemerides().len(), 1);
/// assert_eq!(nav.ephemerides()[0].week, 1316);
/// assert_eq!(nav.klobuchar().map(|k| k.alpha[0]), Some(1.1180e-8));
/// # Ok::<(), rtklib2_formats::Error>(())
/// ```
pub fn read_nav<R: BufRead>(reader: R) -> Result<Navigation, Error> {
    let mut lines = Lines::new(reader);
    let klobuchar = read_header(&mut lines)?;
    let mut records = Vec::new();
    while let Some(first) = lines.next_line()? {
        // C reads a blank line as the start of a record whose time of clock does not
        // parse, and goes on (`src/rinex.c:1447-1449`).
        if is_blank(&first.bytes) {
            continue;
        }
        if let Some(eph) = read_record(&mut lines, &first)? {
            records.push(eph);
        }
    }
    Ok(Navigation::new(records, klobuchar))
}

/// Reads a RINEX 2 GPS navigation file from a path. See [`read_nav`] for the rules.
///
/// ```no_run
/// use rtklib2_formats::rinex::read_nav_file;
///
/// let nav = read_nav_file("07590920.05n")?;
/// println!("{} records", nav.ephemerides().len());
/// # Ok::<(), rtklib2_formats::Error>(())
/// ```
pub fn read_nav_file<P: AsRef<Path>>(path: P) -> Result<Navigation, Error> {
    let file = std::fs::File::open(path)?;
    read_nav(std::io::BufReader::new(file))
}

/// The Klobuchar lines of the header.
#[derive(Default)]
struct IonLines {
    alpha: Option<[f64; ION_VALUES]>,
    beta: Option<[f64; ION_VALUES]>,
}

/// Reads the four values of a line `ION ALPHA` or `ION BETA`. C: `decode_navh`,
/// `src/rinex.c:523`. A blank value is 0.0.
fn read_ion_values(line: &Line) -> Result<[f64; ION_VALUES], Error> {
    let mut values = [0.0; ION_VALUES];
    for (index, value) in values.iter_mut().enumerate() {
        let start = ION_COLUMN + index * ION_WIDTH;
        let parsed =
            parse_number(field(&line.bytes, start, ION_WIDTH)).map_err(|_| Error::Header {
                line: line.number,
                reason: "ionosphere parameter does not parse",
            })?;
        *value = parsed.unwrap_or(0.0);
    }
    Ok(values)
}

/// Reads the header up to `END OF HEADER`. C: `readrnxh`, `src/rinex.c:657`. Gives the
/// Klobuchar parameters.
fn read_header<R: BufRead>(lines: &mut Lines<R>) -> Result<Option<Klobuchar>, Error> {
    let mut ion = IonLines::default();
    let mut version_seen = false;
    loop {
        let Some(line) = lines.next_line()? else {
            return Err(Error::Header {
                line: lines.number().max(1),
                reason: "the file ends before END OF HEADER",
            });
        };
        let label = header_label(&line.bytes);
        if label_has(label, "RINEX VERSION / TYPE") {
            parse_version_line(&line, NAVIGATION_FILE_TYPE)?;
            version_seen = true;
        } else if label_has(label, "PGM / RUN BY / DATE") || label_has(label, "COMMENT") {
            // No data of these lines is used.
        } else if !version_seen {
            // C: while the file type is blank, a line is ignored (`src/rinex.c:720`).
            if label_has(label, "END OF HEADER") {
                return Err(Error::Header {
                    line: line.number,
                    reason: "RINEX VERSION / TYPE is missing",
                });
            }
        } else if label_has(label, "ION ALPHA") {
            ion.alpha = Some(read_ion_values(&line)?);
        } else if label_has(label, "ION BETA") {
            ion.beta = Some(read_ion_values(&line)?);
        } else if label_has(label, "END OF HEADER") {
            return Ok(match (ion.alpha, ion.beta) {
                (None, None) => None,
                (alpha, beta) => Some(Klobuchar {
                    alpha: alpha.unwrap_or_default(),
                    beta: beta.unwrap_or_default(),
                }),
            });
        }
    }
}

/// The line of a value: the first line holds the values 0 to 2, every other line 4.
fn value_line(first: usize, index: usize) -> usize {
    match index.checked_sub(FIRST_LINE_VALUES) {
        None => first,
        Some(rest) => first
            .saturating_add(1)
            .saturating_add(rest / NEXT_LINE_VALUES),
    }
}

/// Reads the values of one line of a record: `count` values of 19 columns from
/// `column`. A blank value is 0.0. C: `str2num(p,0,19)`, `src/rinex.c:1452` and
/// `:1458`.
fn read_line_values(
    line: &Line,
    column: usize,
    count: usize,
    values: &mut Vec<f64>,
) -> Result<(), Error> {
    for slot in 0..count {
        let start = column + slot * VALUE_WIDTH;
        let parsed =
            parse_number(field(&line.bytes, start, VALUE_WIDTH)).map_err(|_| Error::Record {
                line: line.number,
                reason: "value does not parse",
            })?;
        values.push(parsed.unwrap_or(0.0));
    }
    Ok(())
}

/// Reads one record that starts at `first`. C: `readrnxnavb`, `src/rinex.c:1400`.
/// Gives `None` for a record that is skipped.
fn read_record<R: BufRead>(lines: &mut Lines<R>, first: &Line) -> Result<Option<Ephemeris>, Error> {
    let record_error = |reason: &'static str| Error::Record {
        line: first.number,
        reason,
    };
    let prn = parse_number(field(&first.bytes, PRN_COLUMN, PRN_WIDTH))
        .map_err(|_| record_error("PRN does not parse"))?
        .unwrap_or(0.0);
    let toc =
        parse_time(field(&first.bytes, TOC_COLUMN, TOC_WIDTH)).map_err(|reason| Error::Record {
            line: first.number,
            reason,
        })?;
    let mut values = Vec::with_capacity(RECORD_VALUES);
    read_line_values(first, FIRST_LINE_COLUMN, FIRST_LINE_VALUES, &mut values)?;
    for _ in 0..NEXT_LINES {
        let line = lines
            .next_line()?
            .ok_or_else(|| record_error("the file ends inside a record"))?;
        read_line_values(&line, TOC_COLUMN, NEXT_LINE_VALUES, &mut values)?;
    }
    let data: Values = values
        .try_into()
        .map_err(|_| record_error("the record has too few values"))?;
    // C: `satno(SYS_GPS,prn)` is 0 for a PRN outside the range, and `decode_eph`
    // returns 0 for it (`src/rinex.c:1444` and `:1207`).
    let Some(satellite) = int_value(prn)
        .and_then(|prn| u8::try_from(prn).ok())
        .and_then(|prn| Satellite::new(System::Gps, prn).ok())
    else {
        return Ok(None);
    };
    decode_eph(satellite, toc, &data, first.number).map(Some)
}

/// The whole part of a value as `i32`, as the C cast `(int)`. `None` when the value
/// does not fit (C: undefined behavior).
fn int_value(value: f64) -> Option<i32> {
    let whole = value.trunc();
    if (f64::from(i32::MIN)..=f64::from(i32::MAX)).contains(&whole) {
        Some(whole as i32)
    } else {
        None
    }
}

/// Makes the record of a GPS satellite from its values. C: `decode_eph`,
/// `src/rinex.c:1197` (the GPS branch, `src/rinex.c:1225-1245`).
fn decode_eph(
    satellite: Satellite,
    toc: Time,
    data: &Values,
    first_line: usize,
) -> Result<Ephemeris, Error> {
    let at = |index: usize, reason: &'static str| Error::Record {
        line: value_line(first_line, index),
        reason,
    };
    let int = |index: usize| {
        data.get(index)
            .copied()
            .and_then(int_value)
            .ok_or_else(|| at(index, "value does not fit a 32 bit integer"))
    };
    let value = |index: usize| data.get(index).copied().unwrap_or_default();
    let week = int(WEEK)?;
    let svh = u32::try_from(int(SVH)?).map_err(|_| at(SVH, "satellite health is negative"))?;
    let gps_time = |index: usize| {
        Time::from_gps_week(week, value(index))
            .map(|time| time.adjust_week(toc))
            .map_err(|_| at(index, "time of week is out of range"))
    };
    Ok(Ephemeris {
        satellite,
        iode: int(IODE)?,
        iodc: int(IODC)?,
        sva: ura_index(value(URA)),
        svh,
        week,
        code: int(CODE)?,
        flag: int(FLAG)?,
        toe: gps_time(TOES)?,
        toc,
        ttr: gps_time(TTR)?,
        a: value(SQRT_A) * value(SQRT_A),
        e: value(ECC),
        i0: value(I0),
        omg0: value(OMG0),
        omg: value(OMG),
        m0: value(M0),
        deln: value(DELN),
        omgd: value(OMGD),
        idot: value(IDOT),
        crc: value(CRC),
        crs: value(CRS),
        cuc: value(CUC),
        cus: value(CUS),
        cic: value(CIC),
        cis: value(CIS),
        toes: value(TOES),
        fit: value(FIT),
        f0: value(F0),
        f1: value(F1),
        f2: value(F2),
        group_delay: GroupDelay::Tgd(value(TGD)),
    })
}
