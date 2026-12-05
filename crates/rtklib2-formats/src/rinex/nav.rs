// Derived from RTKLIB-EX (commit 62d4677), Copyright (c) 2007-2020, T. Takasu. BSD 2-Clause license, see LICENSE.

//! Reader of RINEX 2 and RINEX 3 navigation files.
//!
//! Ported from `readrnxh`, `decode_navh`, `readrnxnavb`, `decode_eph`, `decode_geph` and
//! `readrnxnav` of `src/rinex.c` at the reference commit. Column positions are the ones of
//! the RINEX 2.11 document (table A3 and A4), of the RINEX 3.04 document and of the C
//! reader.

use super::{
    FIRST_VERSION_3, LAST_VERSION, Line, Lines, field, file_type_letter, header_label, is_blank,
    label_has, parse_number, parse_satellite, parse_time, parse_version_line_up_to, system_letter,
};
use crate::Error;
use rtklib2_core::atmos::Klobuchar;
use rtklib2_core::ephemeris::{
    Ephemeris, GlonassEphemeris, GroupDelay, Navigation, sisa_index, ura_index,
};
use rtklib2_core::sat::{Satellite, System};
use rtklib2_core::time::Time;
use std::io::BufRead;
use std::ops::RangeInclusive;
use std::path::Path;

/// File type letters of the navigation files that C reads: `N` (RINEX 3, and GPS of
/// RINEX 2), `G` (GLONASS of RINEX 2), `H` (SBAS of RINEX 2) and the extensions `J`
/// (QZSS) and `L` (Galileo). C: `readrnxh`, `src/rinex.c:720-727`, and `readrnxfp`,
/// `src/rinex.c:1667-1671`.
const NAVIGATION_FILE_TYPE: u8 = b'N';
const GLONASS_FILE_TYPE: u8 = b'G';
const SBAS_FILE_TYPE: u8 = b'H';
const QZSS_FILE_TYPE: u8 = b'J';
const GALILEO_FILE_TYPE: u8 = b'L';

/// Last RINEX version that the reader accepts. A later version (RINEX 4) gives
/// [`Error::UnsupportedVersion`] (known difference D9).
const LAST_NAV_VERSION: f64 = 3.05;

/// First version whose GLONASS record has 5 lines. C: `ver >= 3.05`, `src/rinex.c:1414`
/// (the record length) and `:1352` (the extra values).
const GLONASS_LONG_VERSION: f64 = 3.05;

/// Column of the first value of the lines `ION ALPHA` and `ION BETA`. C: `j=2`,
/// `src/rinex.c:532` and `:537`.
const ION_COLUMN: usize = 2;

/// Column of the first value of the line `IONOSPHERIC CORR`. C: `j=5`, `src/rinex.c:549`
/// and `:552`.
const ION_3_COLUMN: usize = 5;

/// Width of one value of the lines `ION ALPHA`, `ION BETA` and `IONOSPHERIC CORR`. C:
/// `j+=12`, `str2num(buff,j,12)`, `src/rinex.c:532` and `:549`.
const ION_WIDTH: usize = 12;

/// Number of values of the line `ION ALPHA`, of `ION BETA` and of `IONOSPHERIC CORR`. C:
/// `i<4`, `src/rinex.c:532`, `:537` and `:549`.
const ION_VALUES: usize = 4;

/// Start of the `IONOSPHERIC CORR` lines that hold the alpha and the beta values of GPS.
/// C: `strncmp(buff,"GPSA",4)` and `"GPSB"`, `src/rinex.c:548` and `:551`.
const GPS_ALPHA_ID: &[u8] = b"GPSA";
const GPS_BETA_ID: &[u8] = b"GPSB";

/// Column and width of the PRN of a RINEX 2 record. C: `str2num(buff,0,2)`,
/// `src/rinex.c:1433`.
const PRN_COLUMN: usize = 0;
const PRN_WIDTH: usize = 2;

/// Width of the satellite id of a RINEX 3 record. C: `snprintf(id,8,"%.3s",buff)`,
/// `src/rinex.c:1422`.
const ID_WIDTH: usize = 3;

/// Column of the time of clock of a RINEX 2 record. C: `sp=3` and
/// `str2time(buff+sp,0,19,&toc)`, `src/rinex.c:1405` and `:1447`.
const TOC_COLUMN: usize = 3;

/// Column of the time of clock of a record with a satellite id (RINEX 3, and a file of
/// Galileo or QZSS). C: `sp=4`, `src/rinex.c:1424`.
const TOC_ID_COLUMN: usize = 4;

/// Width of the time of clock. C: `str2time(buff+sp,0,19,&toc)`, `src/rinex.c:1447`.
const TOC_WIDTH: usize = 19;

/// Width of one value of a record. C: `p+=19`, `str2num(p,0,19)`, `src/rinex.c:1452`
/// and `:1458`.
const VALUE_WIDTH: usize = 19;

/// Number of values on the first line of a record. C: `j<3`, `src/rinex.c:1452`.
const FIRST_LINE_VALUES: usize = 3;

/// Number of values on each following line. C: `j<4`, `src/rinex.c:1458`.
const NEXT_LINE_VALUES: usize = 4;

/// Number of values of a Kepler record. C: `i>=31`, `src/rinex.c:1472`: 3 values on the
/// first line and 7 lines of 4 values.
const KEPLER_VALUES: usize = 31;

/// Number of values of a GLONASS record before RINEX 3.05. C: `int nglo = ver >= 3.05 ? 19 : 15;`,
/// `src/rinex.c:1414`.
const GLONASS_VALUES: usize = 15;

/// Number of values of a GLONASS record of RINEX 3.05. C: `int nglo = ver >= 3.05 ? 19 : 15;`,
/// `src/rinex.c:1414`.
const GLONASS_LONG_VALUES: usize = 19;

/// Number of values of an SBAS record. C: `i>=15`, `src/rinex.c:1467`.
const SBAS_VALUES: usize = 15;

/// The PRNs 93 to 97 of a RINEX 2 file are QZSS satellites. C: `93<=prn&&prn<=97`,
/// `src/rinex.c:1441`.
const QZSS_EXTENSION_PRNS: RangeInclusive<i32> = 93..=97;

/// Number added to such a PRN to get the QZSS PRN of the library. C: `prn+100`,
/// `src/rinex.c:1442`.
const QZSS_EXTENSION_OFFSET: i32 = 100;

// Indexes of the values of a record: the array `data[]` of C `decode_eph`,
// `src/rinex.c:1197`. The order is the one of the broadcast orbit lines of the RINEX 2.11
// document, table A4; the meaning of a value from 20 to 28 depends on the system (see
// `decode_eph`).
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
/// GPS and QZSS: codes on L2. Galileo: data sources.
const CODE: usize = 20;
const WEEK: usize = 21;
/// GPS and QZSS: L2 P data flag.
const FLAG: usize = 22;
/// GPS, QZSS, BeiDou, NavIC: URA. Galileo: SISA.
const URA: usize = 23;
const SVH: usize = 24;
/// GPS, QZSS, NavIC: TGD. Galileo: BGD E5a/E1. BeiDou: TGD1 B1/B3.
const TGD: usize = 25;
/// GPS and QZSS: IODC. Galileo: BGD E5b/E1. BeiDou: TGD2 B2/B3.
const IODC: usize = 26;
const TTR: usize = 27;
/// GPS: fit interval. QZSS: fit flag. BeiDou: AODC.
const FIT: usize = 28;

// Indexes of the values of a GLONASS record: the array `data[]` of C `decode_geph`,
// `src/rinex.c:1307`. The order is the one of the broadcast orbit lines of the RINEX 3.04
// document, table A10.
/// Minus the clock bias `taun` (s).
const TAUN: usize = 0;
/// Relative frequency bias `gamn`.
const GAMN: usize = 1;
/// Time of the message frame: seconds of the day (RINEX 2) or of the week (RINEX 3).
const FRAME_TIME: usize = 2;
const POS_X: usize = 3;
const VEL_X: usize = 4;
const ACC_X: usize = 5;
const GLONASS_HEALTH: usize = 6;
const POS_Y: usize = 7;
const VEL_Y: usize = 8;
const ACC_Y: usize = 9;
const CHANNEL: usize = 10;
const POS_Z: usize = 11;
const VEL_Z: usize = 12;
const ACC_Z: usize = 13;
const AGE: usize = 14;
const STATUS_FLAGS: usize = 15;
const DTAUN: usize = 16;
const ACCURACY: usize = 17;
const EXTENDED_HEALTH: usize = 18;

/// A channel above this value is a negative channel with 256 added. C: `frq>128`,
/// `frq-=256`, `src/rinex.c:1359`.
const CHANNEL_WRAP_LIMIT: i32 = 128;
const CHANNEL_WRAP: i32 = 256;

/// Kilometres to metres: the broadcast position, velocity and acceleration are in km,
/// km/s and km/s^2. C: `*1E3`, `src/rinex.c:1344-1346`.
const KILO: f64 = 1e3;

/// Seconds of a day. C: `86400.0`, `src/rinex.c:1328` and `:1331`.
const SECS_PER_DAY: f64 = 86400.0;

/// Step of the time of clock of a GLONASS record (15 min) and half of it. C: `900.0` and
/// `450.0`, `src/rinex.c:1327`.
const GLONASS_STEP: f64 = 900.0;
const GLONASS_HALF_STEP: f64 = 450.0;

/// Offset of Moscow time (UTC+3 h) in seconds. C: `10800.0`, `src/rinex.c:1339`.
const MOSCOW_OFFSET: f64 = 10800.0;

/// Added before the cast to `int` to round the interval number. C: `+0.5`,
/// `src/rinex.c:1339`.
const ROUND_HALF: f64 = 0.5;

/// QZSS fit interval (h) for the fit flag 0 and for any other flag. C: `data[28]==0.0?2:4`,
/// `src/rinex.c:1243`.
const QZSS_FIT_SHORT: f64 = 2.0;
const QZSS_FIT_LONG: f64 = 4.0;

/// The values of one record, in the order of the file.
type Values = Vec<f64>;

/// What a file of the reader holds, from `RINEX VERSION / TYPE`.
#[derive(Clone, Copy, Debug)]
struct Layout {
    /// The RINEX version.
    version: f64,
    /// The file type letter.
    file_type: u8,
    /// The system that C `readrnxfp` passes to `readrnxnav` as `sys`: the system of the
    /// file type, or for type `N` the one of the system letter. `None` is C `SYS_NONE`
    /// (the letter `M`).
    system: Option<System>,
}

impl Layout {
    /// True for a RINEX 3 file. C: `ver>=3.0`, `src/rinex.c:1421`.
    fn is_version_3(&self) -> bool {
        self.version >= FIRST_VERSION_3
    }

    /// True when the header decoder of C reads the ionosphere lines (`decode_navh`):
    /// the file types `N`, `J` and `L`. C: `src/rinex.c:722-726`.
    fn reads_ionosphere(&self) -> bool {
        matches!(
            self.file_type,
            NAVIGATION_FILE_TYPE | QZSS_FILE_TYPE | GALILEO_FILE_TYPE
        )
    }
}

/// A record that the reader keeps.
enum Decoded {
    Kepler(Ephemeris),
    Glonass(GlonassEphemeris),
}

/// Reads a RINEX 2 or RINEX 3 navigation file.
///
/// Ported from `readrnxnav` (`src/rinex.c:1531`) around `readrnxnavb` (`src/rinex.c:1400`),
/// which calls `decode_eph` (`src/rinex.c:1197`) and `decode_geph` (`src/rinex.c:1307`),
/// and from `readrnxh` (`src/rinex.c:657`) with `decode_navh` (`src/rinex.c:523`) for the
/// header. C then runs `uniqnav` (`src/rtkcmn.c:3087`) over the records of all files.
///
/// The result is a [`Navigation`] with the Kepler records (GPS, Galileo, BeiDou, QZSS and
/// NavIC) and the GLONASS records of the file, and the Klobuchar parameters. The records go
/// through [`Navigation::new`] and [`Navigation::insert_glonass`], which sort them and
/// remove duplicates by their own rule; this is the known difference D11 from C `uniqeph`
/// (`src/rtkcmn.c:2972`). The reader itself does neither. For several files read them one
/// after the other and join the results with [`Navigation::merge`] in the order of the
/// files, as C reads them (the example below).
///
/// # Header
///
/// Versions 2.00 to 2.99 (RINEX 2) and 3.00 to 3.05 (RINEX 3) are read. A later version
/// (RINEX 4), a version below 2.00 and a version between 2.99 and 3.00 give
/// [`Error::UnsupportedVersion`] (known difference D9: C reads any version and takes
/// the RINEX 3 layout for `ver>=3.0`, `src/rinex.c:1421`, but the RINEX 2 rule for a
/// GLONASS time of the day for `ver<=2.99`, `src/rinex.c:1331`, so a version in the gap
/// would be read with the RINEX 2 layout and the RINEX 3 time rule).
///
/// The file type letter is read from column 20, as C does (`src/rinex.c:693`). The letters
/// `N` (RINEX 3 files and GPS files of RINEX 2), `G` (GLONASS of RINEX 2), `H` (SBAS of
/// RINEX 2) and the extensions `J` (QZSS) and `L` (Galileo) are read; any other letter
/// gives [`Error::WrongFileType`]. For type `N` the system letter in column 40 gives the
/// system of the file: blank or `G` GPS, `R`, `E`, `S`, `J`, `C` and `I` the other
/// systems, `M` none; any other letter is GPS, as in C (`src/rinex.c:698-711`). In a
/// RINEX 3 file the system of each record comes from its satellite, so the letter does
/// not matter. In a RINEX 2 file the letter `M` makes C read every record and keep none
/// (`mask&sys` is 0, `src/rinex.c:1473`); this reader does the same. A missing
/// `RINEX VERSION / TYPE` or `END OF HEADER` gives [`Error::Header`].
///
/// The Klobuchar parameters are read from the lines `ION ALPHA` and `ION BETA` (RINEX 2)
/// and from the lines `IONOSPHERIC CORR` that start with `GPSA` and `GPSB` (RINEX 3), for
/// the file types `N`, `J` and `L` (`decode_navh`, `src/rinex.c:523`, writes `nav->ion_gps`
/// at `:532`, `:537`, `:549` and `:552`). The other `IONOSPHERIC CORR` lines (`GAL`,
/// `QZSA`, `BDSA`, `IRNA` and the others), `TIME SYSTEM CORR`, `DELTA-UTC: A0,A1,T,W` and
/// `LEAP SECONDS` are not used. When no such line is in the header, [`Navigation::klobuchar`]
/// is `None`: in C the eight values stay 0.0 (`navs` is a static, zeroed variable,
/// `src/postpos.c:61`), and the model then uses its default parameters (`ionmodel`,
/// `src/rtkcmn.c:3686`, when `norm(ion,8)<=0.0`; called from `ionocorr`,
/// `src/pntpos.c:232`). The reader never puts the default into the result. When only one
/// of the alpha and the beta lines is present, the result is `Some` and the four values of
/// the missing line are 0.0, as in C.
///
/// # Records
///
/// A RINEX 2 record starts with the PRN (columns 0 and 1) and the time of clock `toc` (columns 3 to
/// 21). A RINEX 3 record starts with the satellite id of 3 characters (for example `E14`) and `toc`
/// in the columns 4 to 22. A RINEX 2 file of type `J` or `L`, and a RINEX 2 `N` file with the
/// system letter `E` or `J`, has the id too, as C reads it (`ver>=3.0||sys==SYS_GAL||sys==SYS_QZS`,
/// `src/rinex.c:1421`). Then follow 3 values of 19 columns, and lines of 4 values of 19 columns
/// from the column of `toc` (the exponent letter may be `D`). A Kepler record (GPS, Galileo,
/// BeiDou, QZSS, NavIC) has 7 lines of 4 values after the first line (31 values), a GLONASS record
/// 3 lines (15 values) and, for RINEX 3.05, 4 lines (19 values), an SBAS record 3 lines. A value
/// that is blank, or that starts at or after the end of its line, is 0.0 (RINEX leaves spare fields
/// and the last values blank, so a missing fit interval is 0.0). C agrees for a blank value inside
/// the line and for a value that starts exactly at the end of the line (C reads the line end,
/// `str2num`, `src/rtkcmn.c:1576`); it differs for a value that starts behind the end of the line
/// (known difference K7, below). Lines that are blank between records are skipped.
///
/// The system of a record is the one of its satellite (RINEX 3), or the one of the file
/// (RINEX 2). In a RINEX 3 file a record whose satellite is not known is read over with
/// the length that C uses: 15 values for an id that starts with `S`, the GLONASS length
/// for `R`, the Kepler length for any other letter (`src/rinex.c:1425-1430`), and it is
/// not kept. This is the case for `C57`, `R28` (the library has BeiDou 1 to 50 and
/// GLONASS 1 to 27) and `L01` (the LEO letter of C, which the library does not have). A
/// GPS PRN of RINEX 2 outside 1 to 32 is read over too (`satno` gives 0,
/// `src/rinex.c:1444`). In a RINEX 2 file the PRNs 93 to 97 are the QZSS satellites with
/// the PRN 193 to 197, which are `J01` to `J05` (`prn+100`, `src/rinex.c:1441-1442`).
///
/// SBAS records (RINEX 3 `S` satellites, RINEX 2 `H` files and RINEX 2 `N` files with the
/// system letter `S`) are read over and not kept
/// (known difference D10): C stores them in `seph` (`src/rinex.c:1467-1471`), and SBAS
/// ranging is not part of this library yet.
///
/// The values become the fields of [`Ephemeris`] as `decode_eph` makes them
/// (`src/rinex.c:1197-1305`). The same value has a different meaning for each system:
///
/// - GPS and QZSS: `toe` is the time of `week` and `toes` (value 11) and `ttr` the time of
///   `week` and value 27, each moved to `toc` by `adjweek` (`src/rinex.c:1230-1231`:
///   `adjweek(gpst2time(eph->week,data[11]),toc)`; [`Time::from_gps_week`] and
///   [`Time::adjust_week`]); `a` is the square of value 10; `iodc` is value 26, `code`
///   value 20, `flag` value 22, `svh` value 24, the group delay is [`GroupDelay::Tgd`] of
///   value 25 and `sva` is [`ura_index`] of value 23 (`uraindex`, `src/rinex.c:209`).
///   `fit` is value 28 for GPS, and 2 (value 28 is 0) or 4 (any other value) hours for QZSS.
/// - Galileo: `code` is the data source (value 20), `svh` value 24, `sva` is
///   [`sisa_index`] of value 23 (`src/rinex.c:226`), the group delay is
///   [`GroupDelay::Galileo`] with the values 25 and 26 (BGD E5a/E1 and E5b/E1); `iodc`,
///   `flag` and `fit` are 0. Times as for GPS.
/// - BeiDou: `iodc` is value 28 (AODC), `svh` value 24, `sva` is [`ura_index`] of value
///   23, the group delay is [`GroupDelay::BeiDou`] with the values 25 and 26; `code`,
///   `flag` and `fit` are 0. `toc`, `toe` and `ttr` are BeiDou time in the file and 14 s
///   later in the record, which holds GPS time ([`Time::from_bdt_week`] and
///   [`Time::bdt_to_gps`]). `toe` and `ttr` are moved by `adjweek` (by one week at most,
///   `src/rinex.c:161-167`) towards `toc` of the file, which is still in BeiDou time, as in
///   C (`src/rinex.c:1279-1280`).
/// - NavIC: as GPS without `iodc`, `code`, `flag` and `fit` (all 0).
///
/// A GLONASS record becomes a [`GlonassEphemeris`] as `decode_geph` makes it
/// (`src/rinex.c:1307-1365`): the time of clock is rounded to 15 minutes and taken as UTC;
/// `toe` is that time and `tof` the time of the message frame, both converted to GPS time
/// ([`Time::utc_to_gps`]); the time of the frame is a time of the day in a RINEX 2 file
/// (`ver<=2.99`) and a time of the week in a RINEX 3 file, of which the time of the day
/// is used; `iode` is the number of the 15 minute interval in Moscow time; `taun` is minus
/// value 0; position, velocity and acceleration are in m; `svh` is value 6, and for
/// RINEX 3.05 `svh` also holds value 18 shifted by 1 bit, `flags`, `dtaun` and `sva`
/// are values 15, 16 and 17 (they are `None` for an older file). A channel above 128 is
/// reduced by 256 (some receivers write a negative channel as 256 more); a channel
/// outside -7 to 13 stays in the record, as in C, which only writes a trace line
/// (`MINFREQ_GLO` and `MAXFREQ_GLO`, `src/rinex.c:129-130` and `:1361-1363`).
///
/// # Known differences from C
///
/// - D9: a RINEX 4 file and a version in the gap between 2.99 and 3.00 give an error (see
///   "Header").
/// - D10: SBAS records are not kept.
/// - D11: see [`Navigation::new`]. On the mixed RINEX 3.04 file of one day in `testdata/rinex` of
///   the repository C keeps 3010 Kepler records and this reader 3002.
/// - K5: the satellite id of a record is read with [`Satellite`]'s `FromStr`, which is stricter
///   than C `satid2no` (`src/rtkcmn.c:475`): an id with a sign or with text after the number is not
///   a satellite here, and the record is read over; C reads such an id. `FromStr` is also wider
///   than C: blanks before the system letter are skipped. A RINEX 3 record with the id ` G5` is G05
///   here. In C `satid2no` gives 0 (`sscanf(id,"%c%d",&code,&prn)` reads the blank with `%c`,
///   `src/rtkcmn.c:487`) and the record is dropped. For ` R5` C reads 31 values (`id[0]` is neither
///   `'S'` nor `'R'`, so `SYS_GPS`, `src/rinex.c:1428`) where this reader reads the GLONASS length.
///   A valid file has no such id.
/// - K7: the reader gives an error with the line number where C skips, drops or reads
///   0.0:
///   - A field that does not parse gives [`Error::Record`] (or [`Error::Header`] in the
///     header), also for a value that C does not use. C reads the longest prefix that
///     `strtod` accepts (`str2num`, `src/rtkcmn.c:1576`), and 0.0 when there is none. That
///     includes `inf`, `nan` and hexadecimal numbers, and a number that overflows gives
///     infinity; this reader gives an error for all of these (it accepts finite decimal
///     numbers only). For a time of clock that does not parse, C ends the record at once
///     (`src/rinex.c:1447-1449`) and reads the next line as the first line of a new
///     record. A PRN of a RINEX 2 record that is not a number is the same case (C: 0, and
///     the record is dropped: `decode_eph` does it for a Kepler record, `src/rinex.c:1207`,
///     and `decode_geph` for a GLONASS record, `src/rinex.c:1317-1319`).
///   - A value that does not fit its type gives [`Error::Record`]: `iode`, `iodc`, `week`, `code`
///     and `flag` of a Kepler record, the channel, the age and the integer values of a GLONASS
///     record outside the range of `i32`, a negative or too large `svh`, and a time (of week or of
///     day) of more than 1e9 s in absolute value (exactly 1e9 s is accepted, as in C). C casts a
///     double that is out of range to `int`, which is undefined behavior (`src/rinex.c:1225-1245`,
///     `:1348-1356`), stores a negative `svh` as it is, and replaces such a time by 0.0
///     (`gpst2time`, `src/rtkcmn.c:1676`, and `bdt2time` for BeiDou, `src/rtkcmn.c:1736`). This
///     reader does not clamp or wrap a value of the file. Only the values that a system uses are
///     checked: for Galileo value 26 is a group delay and is not an integer.
///   - A file that ends inside a record gives [`Error::Record`] with the line number of
///     the first line of the record, also for a record that is read over. C drops that
///     record without a message: `fgets` fails and `readrnxnavb` returns -1
///     (`src/rinex.c:1479`), and `readrnxnav` ends the loop (`src/rinex.c:1544`).
///   - A file without `END OF HEADER` or without `RINEX VERSION / TYPE` gives
///     [`Error::Header`]. C ignores such a file: without `END OF HEADER` `readrnxh`
///     returns 0 (`src/rinex.c:732`); with `END OF HEADER` but no version line it returns
///     1 (`src/rinex.c:728`), and `readrnxfp` returns 0 for the blank file type
///     (`src/rinex.c:1674-1675`).
///   - A value of a record that starts behind the end of its line is 0.0 (a blank value).
///     C calls `str2num(p,0,19)` with `p` behind the end of the line (`src/rinex.c:1458`);
///     with a start of 0 `str2num` skips the length check (`src/rtkcmn.c:1583`) and reads
///     bytes that are not of this line. On lines 2 to 8 of a record these are the bytes
///     that an earlier `fgets` left in the buffer. `buff` is a local array of
///     `readrnxnavb` (`src/rinex.c:1406`), and every record starts a new call
///     (`src/rinex.c:1544`), so on line 1 of a record the buffer is not set and the
///     result is undefined. The same holds for the time of clock (`str2time`,
///     `src/rinex.c:1447`) and the values 0 to 2 of a first line that is shorter than
///     their columns. A value that starts exactly at the end of the line is not this
///     case: C reads the line end and gets 0.0, as here. In the stored GPS file this
///     concerns only the values 29 and 30, which no field uses.
///   - A file with no record is an empty [`Navigation`]. C `readrnxnav` returns 0 for it
///     (`src/rinex.c:1556`) and the caller reports that there is no data.
///
/// A valid file gives the same data as in C, except for D9 (a valid RINEX 4 file is an error
/// here, while C reads it with the RINEX 3 layout, `ver>=3.0`, `src/rinex.c:1421`), D10 and
/// D11.
///
/// A blank line between records is skipped, as in C: C reads the line with `fgets` into
/// `buff` (the line end and then a NUL follow the blanks) and decodes the time of clock
/// from `buff+3` (RINEX 2) or `buff+4` (RINEX 3, `src/rinex.c:1447`). When the line is
/// long enough (2 columns in RINEX 2, 3 in RINEX 3) the text is empty or blank, the time
/// does not parse and C goes on (`src/rinex.c:1447-1449`). For a shorter line (0 or 1
/// columns in RINEX 2, up to 2 in RINEX 3) the start lies behind the NUL, in a buffer
/// that is not set (`src/rinex.c:1406`), which is undefined.
///
/// # Example
///
/// ```
/// use rtklib2_formats::rinex::read_nav;
///
/// let header = |content: &str, label: &str| format!("{content:<60}{label}\n");
/// let mut text = String::new();
/// text += &header("     2.10           N: GPS NAV DATA", "RINEX VERSION / TYPE");
/// text += &header("    1.1180D-08  1.4900D-08 -5.9600D-08 -5.9600D-08", "ION ALPHA");
/// text += &header("", "END OF HEADER");
/// text += " 3 05  4  2  0  0  0.0 9.673088788990D-05 3.069544618480D-12 0.000000000000D+00\n";
/// text += "    8.300000000000D+01 1.968750000000D+01 5.376652456590D-09 2.471116819930D+00\n";
/// text += "    1.018866896630D-06 6.735791102980D-03 7.564201951030D-06 5.153730749130D+03\n";
/// text += "    5.184000000000D+05-1.005828380580D-07 5.354931929380D-01-6.519258022310D-08\n";
/// text += "    9.274337998890D-01 2.158750000000D+02 6.038989687590D-01-8.278916219240D-09\n";
/// text += "   -1.525063547670D-10 1.000000000000D+00 1.316000000000D+03 0.000000000000D+00\n";
/// text += "    0.000000000000D+00 0.000000000000D+00-4.190951585770D-09 5.950000000000D+02\n";
/// text += "    5.112180000000D+05\n";
/// let mut nav = read_nav(text.as_bytes())?;
/// assert_eq!(nav.ephemerides().len(), 1);
/// assert_eq!(nav.ephemerides()[0].week, 1316);
/// assert_eq!(nav.klobuchar().map(|k| k.alpha[0]), Some(1.1180e-8));
///
/// // A GLONASS file of RINEX 2 (type G): join the second file into the first.
/// let mut glonass = String::new();
/// glonass += &header("     2.01           GLONASS NAV DATA", "RINEX VERSION / TYPE");
/// glonass += &header("", "END OF HEADER");
/// glonass += " 2 09  4  1  0 15  0.0 0.206762924790E-04-0.272848410532E-11 0.900000000000E+03\n";
/// glonass += "    0.936473925781E+04-0.267867088318E+00 0.000000000000E+00 0.000000000000E+00\n";
/// glonass += "   -0.159087973633E+05 0.239853191376E+01 0.186264514923E-08 0.100000000000E+01\n";
/// glonass += "   -0.176143896484E+05-0.230765628815E+01 0.186264514923E-08 0.000000000000E+00\n";
/// nav.merge(read_nav(glonass.as_bytes())?);
/// assert_eq!(nav.ephemerides().len(), 1);
/// assert_eq!(nav.glonass_ephemerides().len(), 1);
/// assert_eq!(nav.glonass_ephemerides()[0].channel, 1);
/// # Ok::<(), rtklib2_formats::Error>(())
/// ```
pub fn read_nav<R: BufRead>(reader: R) -> Result<Navigation, Error> {
    let mut lines = Lines::new(reader);
    let (layout, klobuchar) = read_header(&mut lines)?;
    let mut kepler = Vec::new();
    let mut glonass = Vec::new();
    while let Some(first) = lines.next_line()? {
        // C reads a blank line as the start of a record whose time of clock does not
        // parse, and goes on (`src/rinex.c:1447-1449`).
        if is_blank(&first.bytes) {
            continue;
        }
        match read_record(&mut lines, &first, &layout)? {
            Some(Decoded::Kepler(eph)) => kepler.push(eph),
            Some(Decoded::Glonass(geph)) => glonass.push(geph),
            None => {}
        }
    }
    let mut nav = Navigation::new(kepler, klobuchar);
    for geph in glonass {
        nav.insert_glonass(geph);
    }
    Ok(nav)
}

/// Reads a RINEX 2 or RINEX 3 navigation file from a path. See [`read_nav`] for the rules.
///
/// ```no_run
/// use rtklib2_formats::rinex::read_nav_file;
///
/// let mut nav = read_nav_file("07590920.05n")?;
/// nav.merge(read_nav_file("brdc0910.09g")?);
/// println!("{} records", nav.ephemerides().len() + nav.glonass_ephemerides().len());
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

/// Reads the four values of an ionosphere line from `column`. C: `decode_navh`,
/// `src/rinex.c:523`. A blank value is 0.0.
fn read_ion_values(line: &Line, column: usize) -> Result<[f64; ION_VALUES], Error> {
    let mut values = [0.0; ION_VALUES];
    for (index, value) in values.iter_mut().enumerate() {
        let start = column + index * ION_WIDTH;
        let parsed =
            parse_number(field(&line.bytes, start, ION_WIDTH)).map_err(|_| Error::Header {
                line: line.number,
                reason: "ionosphere parameter does not parse",
            })?;
        *value = parsed.unwrap_or(0.0);
    }
    Ok(values)
}

/// The system that C `readrnxh` gives for the system letter of a file of type `N`
/// (`src/rinex.c:698-711`). `None` is `SYS_NONE`. A letter that C does not know leaves the
/// first value of C, `SYS_GPS` (`src/rinex.c:665`).
fn system_of_letter(letter: u8) -> Option<System> {
    match letter {
        b'R' => Some(System::Glonass),
        b'E' => Some(System::Galileo),
        b'S' => Some(System::Sbas),
        b'J' => Some(System::Qzss),
        b'C' => Some(System::BeiDou),
        b'I' => Some(System::Navic),
        b'M' => None,
        _ => Some(System::Gps),
    }
}

/// Reads the line `RINEX VERSION / TYPE`. C: `readrnxh`, `src/rinex.c:672-712` (the file
/// type and the system) and `:720-727`, `readrnxfp`, `src/rinex.c:1667-1671` (the system
/// of the other file types).
fn read_version_line(line: &Line) -> Result<Layout, Error> {
    let file_type = file_type_letter(&line.bytes);
    let system = match file_type {
        NAVIGATION_FILE_TYPE => system_of_letter(system_letter(&line.bytes)),
        GLONASS_FILE_TYPE => Some(System::Glonass),
        SBAS_FILE_TYPE => Some(System::Sbas),
        QZSS_FILE_TYPE => Some(System::Qzss),
        GALILEO_FILE_TYPE => Some(System::Galileo),
        other => {
            return Err(Error::WrongFileType {
                found: char::from(other),
            });
        }
    };
    let version = parse_version_line_up_to(line, file_type, LAST_NAV_VERSION)?;
    Ok(Layout {
        version,
        file_type,
        system,
    })
}

/// Reads the header up to `END OF HEADER`. C: `readrnxh`, `src/rinex.c:657`. Gives the
/// layout of the file and the Klobuchar parameters.
fn read_header<R: BufRead>(lines: &mut Lines<R>) -> Result<(Layout, Option<Klobuchar>), Error> {
    let mut ion = IonLines::default();
    let mut layout: Option<Layout> = None;
    loop {
        let Some(line) = lines.next_line()? else {
            return Err(Error::Header {
                line: lines.number().max(1),
                reason: "the file ends before END OF HEADER",
            });
        };
        let label = header_label(&line.bytes);
        if label_has(label, "RINEX VERSION / TYPE") {
            layout = Some(read_version_line(&line)?);
        } else if label_has(label, "PGM / RUN BY / DATE") || label_has(label, "COMMENT") {
            // No data of these lines is used.
        } else if let Some(layout) = layout {
            if label_has(label, "END OF HEADER") {
                let klobuchar = match (ion.alpha, ion.beta) {
                    (None, None) => None,
                    (alpha, beta) => Some(Klobuchar {
                        alpha: alpha.unwrap_or_default(),
                        beta: beta.unwrap_or_default(),
                    }),
                };
                return Ok((layout, klobuchar));
            }
            if !layout.reads_ionosphere() {
                continue;
            }
            if label_has(label, "ION ALPHA") {
                ion.alpha = Some(read_ion_values(&line, ION_COLUMN)?);
            } else if label_has(label, "ION BETA") {
                ion.beta = Some(read_ion_values(&line, ION_COLUMN)?);
            } else if label_has(label, "IONOSPHERIC CORR") {
                if line.bytes.starts_with(GPS_ALPHA_ID) {
                    ion.alpha = Some(read_ion_values(&line, ION_3_COLUMN)?);
                } else if line.bytes.starts_with(GPS_BETA_ID) {
                    ion.beta = Some(read_ion_values(&line, ION_3_COLUMN)?);
                }
            }
        } else if label_has(label, "END OF HEADER") {
            // C: while the file type is blank, a line is ignored (`src/rinex.c:720`).
            return Err(Error::Header {
                line: line.number,
                reason: "RINEX VERSION / TYPE is missing",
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
    values: &mut Values,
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

/// The system that C gives to a RINEX 3 record whose satellite is not known: the letter
/// `S` is SBAS, `R` GLONASS and any other letter GPS (the Kepler length). C:
/// `src/rinex.c:1428`.
fn system_of_unknown_id(line: &Line) -> System {
    match line.bytes.first() {
        Some(b'S') => System::Sbas,
        Some(b'R') => System::Glonass,
        _ => System::Gps,
    }
}

/// The satellite of a RINEX 2 record for the system of the file. C: `readrnxnavb`,
/// `src/rinex.c:1433-1444`. An SBAS record has no satellite here (it is not kept).
fn satellite_of_prn(system: Option<System>, prn: f64) -> Option<Satellite> {
    let prn = int_value(prn)?;
    let (system, prn) = match system {
        Some(System::Sbas) => return None,
        Some(System::Glonass) => (System::Glonass, prn),
        _ if QZSS_EXTENSION_PRNS.contains(&prn) => (System::Qzss, prn + QZSS_EXTENSION_OFFSET),
        _ => (System::Gps, prn),
    };
    Satellite::new(system, u8::try_from(prn).ok()?).ok()
}

/// The number of values of a record of the system. C: `readrnxnavb`,
/// `src/rinex.c:1462-1476`. The number is 3 plus a whole number of lines of 4 values.
fn record_values(version: f64, system: Option<System>) -> usize {
    match system {
        Some(System::Glonass) if version >= GLONASS_LONG_VERSION => GLONASS_LONG_VALUES,
        Some(System::Glonass) => GLONASS_VALUES,
        Some(System::Sbas) => SBAS_VALUES,
        _ => KEPLER_VALUES,
    }
}

/// Reads one record that starts at `first`. C: `readrnxnavb`, `src/rinex.c:1400`.
/// Gives `None` for a record that is read over.
fn read_record<R: BufRead>(
    lines: &mut Lines<R>,
    first: &Line,
    layout: &Layout,
) -> Result<Option<Decoded>, Error> {
    let record_error = |reason: &'static str| Error::Record {
        line: first.number,
        reason,
    };
    // C: `ver>=3.0||sys==SYS_GAL||sys==SYS_QZS`, `src/rinex.c:1421`.
    let has_id =
        layout.is_version_3() || matches!(layout.system, Some(System::Galileo | System::Qzss));
    let (satellite, system, column) = if has_id {
        let satellite = parse_satellite(field(&first.bytes, 0, ID_WIDTH));
        let system = if layout.is_version_3() {
            Some(satellite.map_or_else(|| system_of_unknown_id(first), Satellite::system))
        } else {
            layout.system
        };
        (satellite, system, TOC_ID_COLUMN)
    } else {
        let prn = parse_number(field(&first.bytes, PRN_COLUMN, PRN_WIDTH))
            .map_err(|_| record_error("PRN does not parse"))?
            .unwrap_or(0.0);
        (
            satellite_of_prn(layout.system, prn),
            layout.system,
            TOC_COLUMN,
        )
    };
    let toc =
        parse_time(field(&first.bytes, column, TOC_WIDTH)).map_err(|reason| Error::Record {
            line: first.number,
            reason,
        })?;
    let total = record_values(layout.version, system);
    let mut values = Values::with_capacity(total);
    read_line_values(first, column + TOC_WIDTH, FIRST_LINE_VALUES, &mut values)?;
    for _ in 0..(total - FIRST_LINE_VALUES) / NEXT_LINE_VALUES {
        let line = lines
            .next_line()?
            .ok_or_else(|| record_error("the file ends inside a record"))?;
        read_line_values(&line, column, NEXT_LINE_VALUES, &mut values)?;
    }
    let record = RecordValues {
        data: &values,
        first_line: first.number,
    };
    // C: a record of a file without a system is read and not kept (`mask&sys`,
    // `src/rinex.c:1473`), and so is an SBAS record (known difference D10).
    match (system, satellite) {
        (Some(System::Glonass), Some(satellite)) if satellite.system() == System::Glonass => {
            decode_geph(layout.version, satellite, toc, &record)
                .map(|geph| Some(Decoded::Glonass(geph)))
        }
        (Some(System::Glonass | System::Sbas) | None, _) | (_, None) => Ok(None),
        (Some(_), Some(satellite)) => Ok(decode_eph(satellite, toc, &record)?.map(Decoded::Kepler)),
    }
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

/// The values of one record and the line where it starts, for the error messages.
struct RecordValues<'a> {
    data: &'a [f64],
    first_line: usize,
}

impl RecordValues<'_> {
    /// The value `index`; a missing value is 0.0.
    fn value(&self, index: usize) -> f64 {
        self.data.get(index).copied().unwrap_or_default()
    }

    /// The error for the value `index`, with the number of its line.
    fn error(&self, index: usize, reason: &'static str) -> Error {
        Error::Record {
            line: value_line(self.first_line, index),
            reason,
        }
    }

    /// The whole part of the value `index` as `i32`.
    fn int(&self, index: usize) -> Result<i32, Error> {
        int_value(self.value(index))
            .ok_or_else(|| self.error(index, "value does not fit a 32 bit integer"))
    }

    /// The whole part of the value `index` as a satellite health.
    fn health(&self, index: usize) -> Result<u32, Error> {
        u32::try_from(self.int(index)?)
            .map_err(|_| self.error(index, "satellite health is negative"))
    }
}

/// Makes the record of a Kepler satellite from its values. C: `decode_eph`,
/// `src/rinex.c:1197`. Gives `None` for a satellite of another system
/// (`src/rinex.c:1207-1210`).
fn decode_eph(
    satellite: Satellite,
    toc: Time,
    values: &RecordValues,
) -> Result<Option<Ephemeris>, Error> {
    let system = satellite.system();
    if !matches!(
        system,
        System::Gps | System::Galileo | System::Qzss | System::BeiDou | System::Navic
    ) {
        return Ok(None);
    }
    let value = |index: usize| values.value(index);
    let week = values.int(WEEK)?;
    let beidou = system == System::BeiDou;
    // C: `adjweek` moves the time to `toc` of the file. For BeiDou the time is already
    // GPS time and `toc` is still BeiDou time (`src/rinex.c:1272` changes `eph->toc`, the
    // argument `toc` keeps its value, `src/rinex.c:1279-1280`).
    let time_of_week = |index: usize| {
        let time = if beidou {
            Time::from_bdt_week(week, value(index)).map(Time::bdt_to_gps)
        } else {
            Time::from_gps_week(week, value(index))
        };
        time.map(|time| time.adjust_week(toc))
            .map_err(|_| values.error(index, "time of week is out of range"))
    };
    let mut eph = Ephemeris {
        satellite,
        iode: values.int(IODE)?,
        iodc: 0,
        sva: ura_index(value(URA)),
        svh: values.health(SVH)?,
        week,
        code: 0,
        flag: 0,
        toe: time_of_week(TOES)?,
        toc: if beidou { toc.bdt_to_gps() } else { toc },
        ttr: time_of_week(TTR)?,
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
        fit: 0.0,
        f0: value(F0),
        f1: value(F1),
        f2: value(F2),
        group_delay: GroupDelay::Tgd(value(TGD)),
    };
    match system {
        System::Gps | System::Qzss => {
            eph.iodc = values.int(IODC)?;
            eph.code = values.int(CODE)?;
            eph.flag = values.int(FLAG)?;
            eph.fit = if system == System::Gps {
                value(FIT)
            } else if value(FIT) == 0.0 {
                QZSS_FIT_SHORT
            } else {
                QZSS_FIT_LONG
            };
        }
        System::Galileo => {
            eph.code = values.int(CODE)?;
            eph.sva = sisa_index(value(URA));
            eph.group_delay = GroupDelay::Galileo {
                e1_e5a: value(TGD),
                e1_e5b: value(IODC),
            };
        }
        System::BeiDou => {
            eph.iodc = values.int(FIT)?;
            eph.group_delay = GroupDelay::BeiDou {
                tgd1: value(TGD),
                tgd2: value(IODC),
            };
        }
        // NavIC has the GPS fields without the values that only GPS and QZSS have.
        _ => {}
    }
    Ok(Some(eph))
}

/// Makes the record of a GLONASS satellite from its values. C: `decode_geph`,
/// `src/rinex.c:1307`.
fn decode_geph(
    version: f64,
    satellite: Satellite,
    toc: Time,
    values: &RecordValues,
) -> Result<GlonassEphemeris, Error> {
    let value = |index: usize| values.value(index);
    let (week, tow) = toc.to_gps_week();
    // C: the time of clock rounded to 15 minutes, as UTC (`src/rinex.c:1325-1327`).
    let rounded = Time::from_gps_week(
        week,
        ((tow + GLONASS_HALF_STEP) / GLONASS_STEP).floor() * GLONASS_STEP,
    )
    .map_err(|_| values.error(F0, "time of clock is out of range"))?;
    let day_of_week = (tow / SECS_PER_DAY).floor();
    // C: a time of the day (RINEX 2) or a time of the week (RINEX 3) of the frame
    // (`src/rinex.c:1331`).
    let time_of_day = if version <= LAST_VERSION {
        value(FRAME_TIME)
    } else {
        value(FRAME_TIME) % SECS_PER_DAY
    };
    let frame = Time::from_gps_week(week, time_of_day + day_of_week * SECS_PER_DAY)
        .map_err(|_| values.error(FRAME_TIME, "time of the frame is out of range"))?
        .adjust_day(rounded);
    let mut svh = values.health(GLONASS_HEALTH)?;
    let mut channel = values.int(CHANNEL)?;
    // Some receivers write a negative channel with 256 added (`src/rinex.c:1359`).
    if channel > CHANNEL_WRAP_LIMIT {
        channel -= CHANNEL_WRAP;
    }
    let (mut sva, mut flags, mut dtaun) = (None, None, None);
    if version >= GLONASS_LONG_VERSION {
        flags = Some(values.int(STATUS_FLAGS)?);
        dtaun = Some(value(DTAUN));
        sva = Some(values.int(ACCURACY)?);
        // C: `svh |= ((int)data[18]) << 1`; a negative value is an error here.
        svh |= u32::try_from(values.int(EXTENDED_HEALTH)?)
            .map_err(|_| values.error(EXTENDED_HEALTH, "satellite health is negative"))?
            << 1;
    }
    let triple = |x: usize, y: usize, z: usize| [value(x) * KILO, value(y) * KILO, value(z) * KILO];
    Ok(GlonassEphemeris {
        satellite,
        iode: ((((tow + MOSCOW_OFFSET) % SECS_PER_DAY) / GLONASS_STEP) + ROUND_HALF).floor() as i32,
        channel,
        svh,
        sva,
        age: values.int(AGE)?,
        flags,
        toe: rounded.utc_to_gps(),
        tof: frame.utc_to_gps(),
        position: triple(POS_X, POS_Y, POS_Z),
        velocity: triple(VEL_X, VEL_Y, VEL_Z),
        acceleration: triple(ACC_X, ACC_Y, ACC_Z),
        taun: -value(TAUN),
        gamn: value(GAMN),
        dtaun,
    })
}
