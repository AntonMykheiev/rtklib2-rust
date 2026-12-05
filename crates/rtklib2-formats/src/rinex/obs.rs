// Derived from RTKLIB-EX (commit 62d4677), Copyright (c) 2007-2020, T. Takasu. BSD 2-Clause license, see LICENSE.

//! Reader of RINEX 2 observation files.
//!
//! Ported from `readrnxh`, `decode_obsh`, `decode_obsepoch`, `decode_obsdata`,
//! `readrnxobsb` and `convcode` of `src/rinex.c` at the reference commit. Column
//! positions are the ones of the RINEX 2.11 document.

use super::{
    EPOCH_TIME_WIDTH, Line, Lines, field, header_label, label_has, parse_number, parse_time,
};
use crate::Error;
use rtklib2_core::obs::{ObsEpoch, SatObs, SignalObs};
use rtklib2_core::sat::{Satellite, System};
use rtklib2_core::signal::Code;
use std::cmp::Ordering;
use std::io::BufRead;
use std::path::Path;

/// First RINEX version that the reader accepts (RINEX 2).
const FIRST_VERSION: f64 = 2.0;

/// Last RINEX version that the reader accepts. C: `ver<=2.99`, `src/rinex.c:460`.
const LAST_VERSION: f64 = 2.99;

/// First version with the RINEX 2.12 type names. C: `ver>=2.12`, `convcode`,
/// `src/rinex.c:279`.
const VERSION_2_12: f64 = 2.12;

/// Column and width of the version. C: `str2num(buff,0,9)`, `src/rinex.c:673`.
const VERSION_COLUMN: usize = 0;
const VERSION_WIDTH: usize = 9;

/// Column of the file type letter. C: `buff[20]`, `src/rinex.c:693`.
const FILE_TYPE_COLUMN: usize = 20;

/// File type letter of an observation file. C: `case 'O'`, `src/rinex.c:721`.
const OBSERVATION_FILE_TYPE: u8 = b'O';

/// Column of the satellite system letter. C: `buff[40]`, `src/rinex.c:694`.
const SYSTEM_COLUMN: usize = 40;

/// Column and width of the time system of `TIME OF FIRST OBS`. C:
/// `strncmp(buff+48,"GPS",3)`, `src/rinex.c:477`.
const TIME_SYSTEM_COLUMN: usize = 48;
const TIME_SYSTEM_WIDTH: usize = 3;

/// Column and width of the number of observation types. C: `str2num(buff,0,6)`,
/// `src/rinex.c:453`.
const TYPES_COUNT_COLUMN: usize = 0;
const TYPES_COUNT_WIDTH: usize = 6;

/// Column of the first observation type name. C: `j=10`, `src/rinex.c:454`.
const FIRST_TYPE_COLUMN: usize = 10;

/// Last column where a type name starts on a line; a name behind it is on the next
/// line. C: `if (j>58)`, `src/rinex.c:455`.
const LAST_TYPE_COLUMN: usize = 58;

/// Distance of two type names (RINEX 2.11: 6 columns each). C: `j+=6`,
/// `src/rinex.c:454`.
const TYPE_STEP: usize = 6;

/// Width of a type name. C: `setstr(str,buff+j,2)`, `src/rinex.c:461`.
const TYPE_NAME_WIDTH: usize = 2;

/// Maximum number of observation types of C, with one place for the end mark. C:
/// `MAXOBSTYPE` (`src/rtklib.h:256`) and `nt>=MAXOBSTYPE-1`, `src/rinex.c:459`.
const MAX_OBS_TYPES: usize = 64;

/// Column of the epoch flag. C: `str2num(buff,28,1)`, `src/rinex.c:745`.
const FLAG_COLUMN: usize = 28;

/// Column and width of the count of satellites (or of special lines). C:
/// `str2num(buff,29,3)`, `src/rinex.c:752`.
const COUNT_COLUMN: usize = 29;
const COUNT_WIDTH: usize = 3;

/// Column of the first satellite id of an epoch line. C: `j=32`, `src/rinex.c:760`.
const FIRST_SAT_COLUMN: usize = 32;

/// Width of a satellite id. C: `strncpy(satid,buff+j,3)`, `src/rinex.c:766`.
const SAT_WIDTH: usize = 3;

/// Satellite ids on one line. C: `if (j>=68)` with `j=32` and `j+=3`,
/// `src/rinex.c:761`: (68 - 32) / 3.
const SATS_PER_LINE: usize = 12;

/// The epoch flags 2 (moving antenna), 3 (new site), 4 (header information) and 5
/// (external event) have special records after the epoch line; their count is the
/// number of these records (RINEX 2.11 document, epoch record). C: `readrnxobsb`,
/// `src/rinex.c:1101-1126`. Known difference K8: C reads the records of flag 2 as
/// observation data.
const FLAG_MOVING_ANTENNA: u8 = 2;
const FLAG_EVENT: u8 = 5;

/// Epoch flags whose records are observation data: 0 (ok), 1 (power failure), 6 (cycle
/// slip). C: `*flag<=2||*flag==6`, `src/rinex.c:1113` (C reads flag 2 here too, see K8).
const DATA_FLAGS: [u8; 3] = [0, 1, 6];

/// Width of one observation field of a data line (value, LLI, strength). C: `j+=16`,
/// `src/rinex.c:826`.
const FIELD_WIDTH: usize = 16;

/// Width of the value of an observation field (F14.3). C: `str2num(buff,j,14)`,
/// `src/rinex.c:833`.
const VALUE_WIDTH: usize = 14;

/// Position of the LLI inside an observation field. C: `str2num(buff,j+14,1)`,
/// `src/rinex.c:834`.
const LLI_OFFSET: usize = 14;

/// Observation fields on one data line: 80 columns of 16. C: `j>=80`, `src/rinex.c:828`.
const FIELDS_PER_LINE: usize = 5;

/// Up to this version C keeps the first of two pseudoranges of one code in the primary
/// slot (`ver<=2.11`, `src/rinex.c:858`); for a later version the last value wins (the
/// save loop, `src/rinex.c:912-926`).
const FIRST_PSEUDORANGE_WINS_UP_TO: f64 = 2.11;

/// The smallest count of types or of satellites that is read. C: `n<=0` skips,
/// `src/rinex.c:752`.
const MIN_COUNT: f64 = 1.0;

/// The largest value of a one-column digit field (LLI or flag).
const MAX_DIGIT: f64 = 9.0;

/// The LLI bits that C keeps. C: `&3`, `src/rinex.c:834`. The reader stores the whole
/// digit of the file; the mask only decides when a field is empty (`src/rinex.c:914`).
const LLI_C_MASK: u8 = 3;

/// The satellite systems that `convcode` converts (the C code has no case for
/// NavIC). C: `readrnxh` calls `convcode` for these six, `src/rinex.c:462-467`.
const CONVERTED_SYSTEMS: [System; 6] = [
    System::Gps,
    System::Glonass,
    System::Galileo,
    System::Qzss,
    System::Sbas,
    System::BeiDou,
];

/// The observations of a RINEX 2 observation file.
#[non_exhaustive]
#[derive(Clone, Debug, PartialEq)]
pub struct RinexObs {
    /// The RINEX version of the file, for example 2.10.
    pub version: f64,
    /// The epochs, sorted by time.
    pub epochs: Vec<ObsEpoch>,
}

/// Reads a RINEX 2 observation file.
///
/// Ported from `readrnxh` (`src/rinex.c:657`), `readrnxobsb` (`src/rinex.c:1065`) and
/// the functions that they call. Versions 2.00 to 2.99 are read (C: `ver<=2.99`);
/// RINEX 3 and 4 give [`Error::UnsupportedVersion`] (a later slice adds them). A file
/// type other than `O` gives [`Error::WrongFileType`]. A missing `# / TYPES OF
/// OBSERV` or `END OF HEADER` gives [`Error::Header`]. The time system must be GPS
/// (a blank time system is GPS); another one gives [`Error::Header`].
///
/// # Result
///
/// Each epoch record of the file with flag 0, 1 or 6 is one [`ObsEpoch`]. For the
/// flags 2 to 5 the count of the epoch line is the number of special records that
/// follow (RINEX 2.11 document); the records of the flags 2, 3 and 4 are header lines,
/// which the reader applies (new observation types count for the next epochs), and
/// the records of flag 5 (an external event) are skipped. The time of such an epoch
/// line may be blank. Every other flag gives no epoch and its records are skipped.
/// Epochs are sorted by time (stable). The satellites of an epoch are sorted by
/// [`Satellite`]; of two records of one satellite at one time the first of the file
/// stays (C `sortobs`, `src/rtkcmn.c:3110`, drops one of them, and its `qsort` is not
/// stable, so which one is not defined). An epoch with no satellite record is dropped. An unknown satellite id drops its record, as in C.
/// A file that ends inside an epoch gives the epochs before it; the last, incomplete
/// epoch is dropped, as in C.
///
/// Each satellite has one [`SignalObs`] per observation code, in the order in which
/// the codes first have a non-empty field in the record. The names of RINEX 2 are
/// converted to RINEX 3 codes for the system of the satellite (C: `convcode`, `src/rinex.c:266`; for example `C1` is `1C` and
/// `P2` is `2W` for GPS). A pseudorange, phase, Doppler and strength of one code are in
/// one signal. When two types of one kind give the same code (for example `C2`
/// and `P2` of a version 2.12 file, both `2W`), the last non-empty value wins, as in
/// the C save loop (`src/rinex.c:912-926`); for a pseudorange in a file of version 2.11
/// or lower the first non-empty value wins, the value of the primary slot of C
/// (`ver<=2.11`, `src/rinex.c:858`). A value that is blank or 0.0 is `None` (C: `src/rinex.c:914`), so the
/// choice of [`SatObs::best_pseudorange`] never takes a 0.0. The LLI is the digit of
/// the file; C keeps only its low two bits (`src/rinex.c:834`). The signal strength
/// digit after the value is not stored.
///
/// # Known differences from C
///
/// - K3: records that are less than 0.025 s apart (C: `DTTOL`, `src/rtklib.h:260`)
///   are not merged into one epoch, as C `inputobs` (`src/postpos.c:255`) does. Each
///   epoch record of the file is one epoch, also when two records have the same time
///   (C merges them in `inputobs`, which groups the records that `sortobs` sorted;
///   `src/postpos.c:255`). Merging would need a time per satellite.
/// - K7: an epoch line or a number field that does not parse gives [`Error::Record`]
///   (or [`Error::Header`] in the header) with the line number. C skips the line or
///   reads the field as 0.0 (`str2num`, `src/rtkcmn.c:1576`; `decode_obsepoch`,
///   `src/rinex.c:756`). A valid file gives the same data. A blank count of
///   satellites, or a count of 0 or less, skips the line as in C (`src/rinex.c:752`).
/// - K8: where the RINEX 2.11 document and C differ, this reader follows the
///   document; and it does not copy some C limits. The C chain is `readrnxobs`
///   (`src/rinex.c:1130`) around `readrnxobsb` (`src/rinex.c:1065`), then `sortobs` and
///   `inputobs`. Points:
///   1. A type name whose first letter is not `C`, `P`, `L`, `D` or `S` gives no data.
///      C reads such a type as a pseudorange: `strchr(obscodes,tobs[i][0])` is `NULL`
///      and the type becomes 0 (`src/rinex.c:1001`, `obscodes` at `src/rinex.c:139`).
///   2. The count of an epoch record with flag 2, 3, 4 or 5 is the number of special
///      records that follow. Flags 2, 3 and 4 read them as header lines. C reads the
///      records of flag 2 as observation data (`*flag<=2`, `src/rinex.c:1113`).
///   3. Flag 5 skips its event lines. C returns at once and reads them as epoch lines
///      (`src/rinex.c:1108-1111`).
///   4. After a flag 5 record C can drop the next epoch: when its interval to the last
///      epoch differs from the last interval by `DTTOL` or more, `readrnxobs` reads
///      one more epoch over it (`src/rinex.c:1149-1153`). This reader keeps it.
///   5. The continuation lines of a special record count as lines of the record. C
///      counts only the outer lines (`src/rinex.c:1120-1125`; the continuation line is
///      read inside `decode_obsh`, `src/rinex.c:455-456`) and reads one line too many
///      for each continuation line.
///   6. The epoch time of a record with flag 2 to 5 may be blank. C agrees for flags 3
///      to 5 (`src/rinex.c:752-754`) and skips the line for flag 2 (`src/rinex.c:756`).
///   7. The Doppler and the signal strength are kept as `f64`; C stores a `float`
///      (`src/rinex.c:924-925`, `src/rtklib.h:596-597`).
///   8. An epoch has no limit of satellites. C reads at most 96 (`MAXOBS`,
///      `src/rtklib.h:253`) and drops the rest (`src/rinex.c:765` and `:1113`).
///   9. For version 2.11 or lower, two pseudorange types of one code in the frequency
///      slots 0 to 2 (`C5` and `P5`, `C7` and `P7`, from `convcode`,
///      `src/rinex.c:266`) give two values in C: the first in the primary slot and the
///      second in an extra slot (`NEXOBS`, `src/rinex.c:873`). This reader keeps the
///      first value only. Positioning in C uses the first value.
///  10. For version 2.11 or lower, two pseudorange types of one code outside the slots
///      0 to 2 (`C6` and `P6`, frequency index 3 for Galileo, QZSS and BeiDou; `C8`
///      and `P8`, index 4 for Galileo; `code2idx`, `src/rtkcmn.c:722`) are not handled
///      by the priority code of C (`src/rinex.c:858-910` knows the slots 0 to 2), so C
///      keeps the last value (`src/rinex.c:912-926`). This reader keeps the first
///      value. The reference build (`NFREQ=4`, `NEXOBS=3`) writes inside `P[]`. A build
///      with the header defaults `NFREQ=3` and `NEXOBS=0` (`src/rtklib.h:159` and
///      `:164`) has `P[3]` (`src/rtklib.h:595`), and the save loop has no upper check
///      of the slot (`src/rinex.c:912-926`), so it writes outside `P[]` for the
///      indexes 3 and 4.
///
/// # Limit of slice S2
///
/// Only files in GPS time are read: a file with another time system (also a GLONASS
/// or Galileo file without `TIME OF FIRST OBS`, where C assumes UTC or GAL time)
/// gives [`Error::Header`]. Slice S3 adds the other time systems.
///
/// ```
/// use rtklib2_formats::rinex::read_obs;
///
/// let header = |content: &str, label: &str| format!("{content:<60}{label}\n");
/// let text = [
///     header("     2.10           OBSERVATION DATA    G (GPS)", "RINEX VERSION / TYPE"),
///     header("     1    C1", "# / TYPES OF OBSERV"),
///     header("", "END OF HEADER"),
///     " 05  4  2  0  0  0.0000000  0  1G 3\n".to_string(),
///     "  24767686.375  \n".to_string(),
/// ]
/// .concat();
/// let obs = read_obs(text.as_bytes())?;
/// assert_eq!(obs.epochs.len(), 1);
/// assert_eq!(obs.epochs[0].time.format(3), "2005/04/02 00:00:00.000");
/// assert_eq!(obs.epochs[0].satellites[0].first_pseudorange(), Some(24767686.375));
/// # Ok::<(), rtklib2_formats::Error>(())
/// ```
pub fn read_obs<R: BufRead>(reader: R) -> Result<RinexObs, Error> {
    let mut decoder = Decoder::new(reader);
    decoder.read_header()?;
    decoder.read_body()?;
    Ok(decoder.finish())
}

/// Reads a RINEX 2 observation file from a path. See [`read_obs`] for the rules.
///
/// ```no_run
/// use rtklib2_formats::rinex::read_obs_file;
///
/// let obs = read_obs_file("07590920.05o")?;
/// println!("{} epochs", obs.epochs.len());
/// # Ok::<(), rtklib2_formats::Error>(())
/// ```
pub fn read_obs_file<P: AsRef<Path>>(path: P) -> Result<RinexObs, Error> {
    let file = std::fs::File::open(path)?;
    read_obs(std::io::BufReader::new(file))
}

/// What an observation type measures. C: the type letter is looked up in `obscodes`
/// (`src/rinex.c:139`) by `set_index` (`src/rinex.c:1001`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Kind {
    Pseudorange,
    Phase,
    Doppler,
    Strength,
}

impl Kind {
    /// The kind of a type letter. `C` and `P` are pseudoranges. Any other letter
    /// gives `None` (a difference from C, see [`read_obs`]).
    fn from_letter(letter: u8) -> Option<Kind> {
        match letter {
            b'C' | b'P' => Some(Kind::Pseudorange),
            b'L' => Some(Kind::Phase),
            b'D' => Some(Kind::Doppler),
            b'S' => Some(Kind::Strength),
            _ => None,
        }
    }
}

/// An observation type of the header, converted for one satellite system.
#[derive(Clone, Copy, Debug)]
struct Column {
    kind: Kind,
    code: Code,
}

/// Why a read stops.
enum Fail {
    /// The file ends. In the header this is an error; in the body the incomplete
    /// epoch is dropped, as C does (`readrnxobsb` returns -1).
    Eof,
    Error(Error),
}

impl From<Error> for Fail {
    fn from(error: Error) -> Fail {
        Fail::Error(error)
    }
}

impl From<std::io::Error> for Fail {
    fn from(error: std::io::Error) -> Fail {
        Fail::Error(Error::Io(error))
    }
}

fn header_error(line: usize, reason: &'static str) -> Fail {
    Fail::Error(Error::Header { line, reason })
}

fn record_error(line: usize, reason: &'static str) -> Fail {
    Fail::Error(Error::Record { line, reason })
}

/// Reads the next line of the file, or stops with `Fail::Eof`.
fn take_line<R: BufRead>(lines: &mut Lines<R>) -> Result<Line, Fail> {
    lines.next_line()?.ok_or(Fail::Eof)
}

/// Reads a one-column digit field. A blank is 0. C: `str2num(buff,j,1)`.
fn parse_digit(column: &[u8]) -> Result<u8, ()> {
    match parse_number(column) {
        Ok(None) => Ok(0),
        // One column holds at most a digit, so the value is 0 to 9.
        Ok(Some(value)) if (0.0..=MAX_DIGIT).contains(&value) => Ok(value as u8),
        _ => Err(()),
    }
}

/// Reads a satellite id of 3 columns. An id that is not valid gives `None`, and C
/// drops the record (`satid2no`, `src/rtkcmn.c:475`).
fn parse_satellite(id: &[u8]) -> Option<Satellite> {
    std::str::from_utf8(id).ok()?.parse().ok()
}

/// The RINEX 3 code of a RINEX 2 observation type for one system, or `None`. C:
/// `convcode`, `src/rinex.c:266-349`. Returns the kind letter and the code text
/// (band digit and attribute letter).
fn convert_type(
    version: f64,
    system: System,
    name: [u8; TYPE_NAME_WIDTH],
) -> Option<(u8, [u8; 2])> {
    use System::{BeiDou, Galileo, Glonass, Gps, Qzss, Sbas};
    let [kind, band] = name;
    let late = version >= VERSION_2_12;
    let code: &[u8; 2] = match &name {
        b"P1" => match system {
            Gps => b"1W",
            Glonass => b"1P",
            _ => return None,
        },
        b"P2" => match system {
            Gps => b"2W",
            Glonass => b"2P",
            _ => return None,
        },
        b"C1" => match system {
            _ if late => return None,
            Gps | Glonass | Qzss | Sbas => b"1C",
            Galileo => b"1X",
            _ => return None,
        },
        b"C2" => match system {
            Gps if late => b"2W",
            Gps | Qzss | BeiDou => b"2X",
            Glonass => b"2C",
            _ => return None,
        },
        _ if late && band == b'A' => match system {
            Gps | Glonass | Qzss | Sbas => b"1C",
            _ => return None,
        },
        _ if late && band == b'B' => match system {
            Gps | Qzss => b"1X",
            _ => return None,
        },
        _ if late && band == b'C' => match system {
            Gps | Qzss => b"2X",
            _ => return None,
        },
        _ if late && band == b'D' => match system {
            Glonass => b"2C",
            _ => return None,
        },
        _ if late && band == b'1' => match system {
            Gps => b"1W",
            Glonass => b"1P",
            Galileo => b"1X",
            BeiDou => b"2X",
            _ => return None,
        },
        _ if !late && band == b'1' => match system {
            Gps | Glonass | Qzss | Sbas => b"1C",
            Galileo => b"1X",
            _ => return None,
        },
        _ if band == b'2' => match system {
            Gps => b"2W",
            Glonass => b"2P",
            Qzss | BeiDou => b"2X",
            _ => return None,
        },
        _ if band == b'5' => match system {
            Gps | Galileo | Qzss | Sbas => b"5X",
            _ => return None,
        },
        _ if band == b'6' => match system {
            Galileo | Qzss | BeiDou => b"6X",
            _ => return None,
        },
        _ if band == b'7' => match system {
            Galileo | BeiDou => b"7X",
            _ => return None,
        },
        _ if band == b'8' => match system {
            Galileo => b"8X",
            _ => return None,
        },
        _ => return None,
    };
    // The explicit names P1, P2, C1 and C2 give a pseudorange; the others keep the
    // letter of the file (`sprintf(type,"%c1W",str[0])`).
    let kind = if matches!(&name, b"P1" | b"P2" | b"C1" | b"C2") {
        b'C'
    } else {
        kind
    };
    Some((kind, *code))
}

/// The columns of the data lines for one system: one entry per header type.
fn build_columns(
    version: f64,
    system: System,
    names: &[[u8; TYPE_NAME_WIDTH]],
) -> Vec<Option<Column>> {
    names
        .iter()
        .map(|name| {
            let (letter, code) = convert_type(version, system, *name)?;
            let kind = Kind::from_letter(letter)?;
            let code = Code::from_rinex(std::str::from_utf8(&code).ok()?)?;
            Some(Column { kind, code })
        })
        .collect()
}

/// A signal with no value yet.
fn empty_signal(code: Code) -> SignalObs {
    SignalObs {
        code,
        pseudorange: None,
        phase: None,
        doppler: None,
        snr: None,
        lli: 0,
    }
}

/// Reads one satellite record: the first line and, for more than 5 types, the
/// following lines. C: `decode_obsdata`, `src/rinex.c:793`.
///
/// With `decode` false (an unknown satellite, or an epoch whose flag has no data) the
/// lines are read and dropped. The number of lines depends on the number of header
/// types only.
fn read_record<R: BufRead>(
    lines: &mut Lines<R>,
    type_count: usize,
    columns: &[Option<Column>],
    first: Line,
    decode: bool,
    first_pseudorange_wins: bool,
) -> Result<Vec<SignalObs>, Fail> {
    let line_count = type_count.div_ceil(FIELDS_PER_LINE).max(1);
    let mut signals: Vec<SignalObs> = Vec::new();
    let mut current = first;
    for line_index in 0..line_count {
        if line_index > 0 {
            current = take_line(lines)?;
        }
        if !decode {
            continue;
        }
        let skip = line_index.saturating_mul(FIELDS_PER_LINE);
        for (slot, column) in columns.iter().skip(skip).take(FIELDS_PER_LINE).enumerate() {
            let Some(column) = column else { continue };
            let begin = slot * FIELD_WIDTH;
            // C: a value of 0.0 is missing (`src/rinex.c:914`).
            let value = parse_number(field(&current.bytes, begin, VALUE_WIDTH))
                .map_err(|_| record_error(current.number, "observation value does not parse"))?
                .filter(|value| *value != 0.0);
            let lli = if column.kind == Kind::Phase {
                parse_digit(field(&current.bytes, begin + LLI_OFFSET, 1)).map_err(|()| {
                    record_error(current.number, "loss of lock indicator does not parse")
                })?
            } else {
                0
            };
            if value.is_none() && lli & LLI_C_MASK == 0 {
                continue;
            }
            let index = match signals.iter().position(|s| s.code == column.code) {
                Some(index) => index,
                None => {
                    signals.push(empty_signal(column.code));
                    signals.len() - 1
                }
            };
            let Some(target) = signals.get_mut(index) else {
                continue;
            };
            // Two types of one kind and one code: the last non-empty value wins, as in
            // the C save loop (`src/rinex.c:912-926`). Up to version 2.11 the first
            // pseudorange wins (`src/rinex.c:858`).
            match column.kind {
                Kind::Pseudorange if first_pseudorange_wins && target.pseudorange.is_some() => {}
                Kind::Pseudorange => target.pseudorange = value,
                Kind::Phase => {
                    target.phase = value;
                    target.lli = lli;
                }
                Kind::Doppler => target.doppler = value,
                Kind::Strength => target.snr = value,
            }
        }
    }
    Ok(signals)
}

/// The state of the reader.
struct Decoder<R> {
    lines: Lines<R>,
    version: f64,
    version_seen: bool,
    /// The type names of the header (`# / TYPES OF OBSERV`), 2 bytes each.
    names: Vec<[u8; TYPE_NAME_WIDTH]>,
    /// The columns of the data lines, for each system.
    columns: Vec<(System, Vec<Option<Column>>)>,
    /// True while the time system of the file is GPS.
    gps_time: bool,
    epochs: Vec<ObsEpoch>,
}

impl<R: BufRead> Decoder<R> {
    fn new(reader: R) -> Decoder<R> {
        Decoder {
            lines: Lines::new(reader),
            version: FIRST_VERSION,
            version_seen: false,
            names: Vec::new(),
            columns: Vec::new(),
            gps_time: true,
            epochs: Vec::new(),
        }
    }

    fn next_line(&mut self) -> Result<Line, Fail> {
        take_line(&mut self.lines)
    }

    /// Reads the header up to `END OF HEADER`. C: `readrnxh`, `src/rinex.c:657`.
    fn read_header(&mut self) -> Result<(), Error> {
        match self.header_loop() {
            Ok(()) => Ok(()),
            Err(Fail::Error(error)) => Err(error),
            Err(Fail::Eof) => Err(Error::Header {
                line: self.lines.number().max(1),
                reason: "the file ends before END OF HEADER",
            }),
        }
    }

    fn header_loop(&mut self) -> Result<(), Fail> {
        loop {
            let line = self.next_line()?;
            let label = header_label(&line.bytes);
            if label_has(label, "RINEX VERSION / TYPE") {
                self.apply_version(&line)?;
            } else if label_has(label, "PGM / RUN BY / DATE") || label_has(label, "COMMENT") {
                // No data of these lines is used.
            } else if !self.version_seen {
                // C: while the file type is blank, a line is ignored
                // (`switch (*type)`, `src/rinex.c:720`).
                if label_has(label, "END OF HEADER") {
                    return Err(header_error(line.number, "RINEX VERSION / TYPE is missing"));
                }
            } else {
                self.apply_header_line(&line)?;
                if label_has(label, "END OF HEADER") {
                    if self.names.is_empty() {
                        return Err(header_error(line.number, "# / TYPES OF OBSERV is missing"));
                    }
                    if !self.gps_time {
                        return Err(header_error(line.number, "the time system is not GPS"));
                    }
                    return Ok(());
                }
            }
        }
    }

    /// The line `RINEX VERSION / TYPE`. C: `readrnxh`, `src/rinex.c:672-712`.
    fn apply_version(&mut self, line: &Line) -> Result<(), Fail> {
        let file_type = line.bytes.get(FILE_TYPE_COLUMN).copied().unwrap_or(b' ');
        if file_type != OBSERVATION_FILE_TYPE {
            return Err(Fail::Error(Error::WrongFileType {
                found: char::from(file_type),
            }));
        }
        let version = parse_number(field(&line.bytes, VERSION_COLUMN, VERSION_WIDTH))
            .ok()
            .flatten()
            .ok_or_else(|| header_error(line.number, "the RINEX version does not parse"))?;
        if !(FIRST_VERSION..=LAST_VERSION).contains(&version) {
            return Err(Fail::Error(Error::UnsupportedVersion { version }));
        }
        self.version = version;
        self.version_seen = true;
        // The system letter sets the default time system (`src/rinex.c:698-710`).
        match line.bytes.get(SYSTEM_COLUMN).copied().unwrap_or(b' ') {
            b' ' | b'G' | b'S' | b'M' => self.gps_time = true,
            b'R' | b'E' | b'J' | b'C' | b'I' => self.gps_time = false,
            _ => {}
        }
        Ok(())
    }

    /// A header line of an observation file, in the header or after epoch flag 3 or
    /// 4. C: `decode_obsh`, `src/rinex.c:352`. Returns the number of continuation
    /// lines that the function read.
    fn apply_header_line(&mut self, line: &Line) -> Result<usize, Fail> {
        let label = header_label(&line.bytes);
        if label_has(label, "# / TYPES OF OBSERV") {
            return self.apply_types(line);
        }
        if label_has(label, "TIME OF FIRST OBS") {
            // C: an unknown or blank text keeps the time system (`src/rinex.c:477`).
            match field(&line.bytes, TIME_SYSTEM_COLUMN, TIME_SYSTEM_WIDTH) {
                b"GPS" => self.gps_time = true,
                b"GLO" | b"GAL" | b"QZS" | b"BDT" | b"IRN" => self.gps_time = false,
                _ => {}
            }
        }
        Ok(0)
    }

    /// The line `# / TYPES OF OBSERV` with its continuation lines. C: `decode_obsh`,
    /// `src/rinex.c:452-475`.
    fn apply_types(&mut self, line: &Line) -> Result<usize, Fail> {
        let count = parse_number(field(&line.bytes, TYPES_COUNT_COLUMN, TYPES_COUNT_WIDTH))
            .map_err(|_| {
                header_error(
                    line.number,
                    "the number of observation types does not parse",
                )
            })?
            .filter(|count| *count >= MIN_COUNT)
            .ok_or_else(|| header_error(line.number, "there is no observation type"))?;
        // The conversion truncates and saturates; the loop ends with the file.
        let count = count as usize;
        let mut names = Vec::new();
        let mut current = line.bytes.clone();
        let mut column = FIRST_TYPE_COLUMN;
        let mut extra_lines = 0usize;
        for _ in 0..count {
            if column > LAST_TYPE_COLUMN {
                current = self.next_line()?.bytes;
                extra_lines = extra_lines.saturating_add(1);
                column = FIRST_TYPE_COLUMN;
            }
            if names.len() < MAX_OBS_TYPES - 1 {
                let mut name = [b' '; TYPE_NAME_WIDTH];
                for (target, source) in
                    name.iter_mut()
                        .zip(field(&current, column, TYPE_NAME_WIDTH))
                {
                    *target = *source;
                }
                names.push(name);
            }
            column += TYPE_STEP;
        }
        self.names = names;
        self.columns = CONVERTED_SYSTEMS
            .iter()
            .map(|system| (*system, build_columns(self.version, *system, &self.names)))
            .collect();
        Ok(extra_lines)
    }

    /// Reads all epochs up to the end of the file.
    fn read_body(&mut self) -> Result<(), Error> {
        while let Some(line) = self.lines.next_line()? {
            match self.read_epoch(&line) {
                Ok(()) => {}
                // A file that ends inside an epoch: C drops that epoch.
                Err(Fail::Eof) => break,
                Err(Fail::Error(error)) => return Err(error),
            }
        }
        Ok(())
    }

    /// One epoch record. C: `decode_obsepoch`, `src/rinex.c:735`, and the loop of
    /// `readrnxobsb`, `src/rinex.c:1101-1126`.
    fn read_epoch(&mut self, head: &Line) -> Result<(), Fail> {
        let flag = parse_digit(field(&head.bytes, FLAG_COLUMN, 1))
            .map_err(|()| record_error(head.number, "epoch flag does not parse"))?;
        let count = parse_number(field(&head.bytes, COUNT_COLUMN, COUNT_WIDTH))
            .map_err(|_| record_error(head.number, "satellite count does not parse"))?;
        // C: a count of 0 or less skips the line (`src/rinex.c:752`).
        let Some(count) = count.filter(|count| *count >= MIN_COUNT) else {
            return Ok(());
        };
        // The conversion truncates and saturates; reading stops at the end of the file.
        let count = count as usize;
        // The time of these records may be blank, so it is not read (K8).
        if (FLAG_MOVING_ANTENNA..=FLAG_EVENT).contains(&flag) {
            return self.read_special_lines(flag, count);
        }
        let time = parse_time(field(&head.bytes, 0, EPOCH_TIME_WIDTH))
            .map_err(|reason| record_error(head.number, reason))?;
        let mut satellites = Vec::new();
        let mut current = head.bytes.clone();
        for index in 0..count {
            let slot = index % SATS_PER_LINE;
            if slot == 0 && index > 0 {
                current = self.next_line()?.bytes;
            }
            let start = FIRST_SAT_COLUMN + slot * SAT_WIDTH;
            satellites.push(parse_satellite(field(&current, start, SAT_WIDTH)));
        }
        let keep = DATA_FLAGS.contains(&flag);
        let mut records = Vec::new();
        for satellite in satellites {
            let first = self.next_line()?;
            let decode = keep && satellite.is_some();
            let columns = satellite
                .and_then(|sat| {
                    self.columns
                        .iter()
                        .find(|(system, _)| *system == sat.system())
                })
                .map_or(&[][..], |(_, columns)| columns.as_slice());
            let signals = read_record(
                &mut self.lines,
                self.names.len(),
                columns,
                first,
                decode,
                self.version <= FIRST_PSEUDORANGE_WINS_UP_TO,
            )?;
            if let (true, Some(satellite)) = (decode, satellite) {
                records.push(SatObs { satellite, signals });
            }
        }
        if keep && !records.is_empty() {
            self.epochs.push(ObsEpoch {
                time,
                satellites: records,
            });
        }
        Ok(())
    }

    /// The special records after epoch flag 2, 3, 4 or 5. Flags 2, 3 and 4 give header
    /// lines, which are applied; flag 5 gives event lines, which are skipped. The count
    /// of the epoch line is the number of these lines, and the continuation lines of
    /// `# / TYPES OF OBSERV` are lines of the count (known difference K8).
    fn read_special_lines(&mut self, flag: u8, count: usize) -> Result<(), Fail> {
        let mut remaining = count;
        while remaining > 0 {
            let line = self.next_line()?;
            remaining -= 1;
            if flag != FLAG_EVENT {
                let used = self.apply_header_line(&line)?;
                remaining = remaining.saturating_sub(used);
                if !self.gps_time {
                    return Err(header_error(line.number, "the time system is not GPS"));
                }
            }
        }
        Ok(())
    }

    /// Sorts the epochs and their satellites. C: `sortobs` (`src/rtkcmn.c:3110`) sorts
    /// the records and drops a later record of the same satellite and time.
    fn finish(self) -> RinexObs {
        let mut epochs = self.epochs;
        // A difference of times that has no order (NaN) counts as equal; the sort
        // never panics.
        epochs.sort_by(|a, b| {
            (a.time - b.time)
                .partial_cmp(&0.0)
                .unwrap_or(Ordering::Equal)
        });
        for epoch in &mut epochs {
            // The sort is stable, so the first record of a satellite stays.
            epoch.satellites.sort_by_key(|sat| sat.satellite);
            epoch.satellites.dedup_by_key(|sat| sat.satellite);
        }
        RinexObs {
            version: self.version,
            epochs,
        }
    }
}
