// Derived from RTKLIB-EX (commit 62d4677), Copyright (c) 2007-2020, T. Takasu. BSD 2-Clause license, see LICENSE.

//! Reader of RINEX 2 and RINEX 3 observation files.
//!
//! Ported from `readrnxh`, `decode_obsh`, `decode_obsepoch`, `decode_obsdata`,
//! `readrnxobsb`, `readrnxobs` and `convcode` of `src/rinex.c` at the reference
//! commit. Column positions are the ones of the RINEX 2.11 and 3.04 documents.

use super::{
    EPOCH_TIME_WIDTH, FIRST_VERSION, LAST_VERSION, Line, Lines, field, header_label, label_has,
    parse_number, parse_time, parse_version_line_up_to,
};
use crate::Error;
use rtklib2_core::obs::{CodeSelection, ObsEpoch, SatObs, SignalObs};
use rtklib2_core::sat::{Satellite, System};
use rtklib2_core::signal::Code;
use std::cmp::Ordering;
use std::io::BufRead;
use std::path::Path;

/// First version with the RINEX 2.12 type names. C: `ver>=2.12`, `convcode`,
/// `src/rinex.c:279`.
const VERSION_2_12: f64 = 2.12;

/// Last RINEX version that the reader accepts. Versions above it (RINEX 4 and later)
/// give [`Error::UnsupportedVersion`] (known difference D9: C reads them with the
/// version 3 rules, `ver>2.99`, `src/rinex.c:771`).
const LAST_OBS_VERSION: f64 = 3.05;

/// First RINEX 3 version. C: `ver<=2.99` selects the RINEX 2 layout and any larger
/// number the RINEX 3 layout (`src/rinex.c:743`, `:771`); a version between 2.99 and
/// 3.00 is not a version of the standard and gives [`Error::UnsupportedVersion`].
const FIRST_VERSION_3: f64 = 3.0;

/// The version whose BeiDou band `1` is band `2`. C: `fabs(ver-3.02)<1e-3`,
/// `src/rinex.c:427`.
const BEIDOU_B1_VERSION: f64 = 3.02;

/// Tolerance of the compare with [`BEIDOU_B1_VERSION`]. C: `src/rinex.c:427`.
const BEIDOU_B1_TOLERANCE: f64 = 1e-3;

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

/// Column of the system letter of a `SYS / # / OBS TYPES` line. C: `buff[0]`,
/// `src/rinex.c:410`.
const SYSTEM_TYPES_LETTER_COLUMN: usize = 0;

/// Column and width of the count of observation types of a `SYS / # / OBS TYPES` line.
/// C: `str2num(buff,3,3)`, `src/rinex.c:416`.
const SYSTEM_TYPES_COUNT_COLUMN: usize = 3;
const SYSTEM_TYPES_COUNT_WIDTH: usize = 3;

/// Column of the first type name of a `SYS / # / OBS TYPES` line. C: `k=7`,
/// `src/rinex.c:417`.
const SYSTEM_FIRST_TYPE_COLUMN: usize = 7;

/// Last column where a type name starts; a name behind it is on the next line. C:
/// `if (k>58)`, `src/rinex.c:418`.
const SYSTEM_LAST_TYPE_COLUMN: usize = 58;

/// Distance of two type names of a `SYS / # / OBS TYPES` line (4 columns each). C:
/// `k+=4`, `src/rinex.c:417`.
const SYSTEM_TYPE_STEP: usize = 4;

/// Width of a type name of RINEX 3 (kind letter, band digit, attribute letter). C:
/// `setstr(tobs[i][nt++],buff+k,3)`, `src/rinex.c:422`.
const SYSTEM_TYPE_NAME_WIDTH: usize = 3;

/// The epoch line of RINEX 3 starts with this mark. C: `buff[0]!='>'`,
/// `src/rinex.c:783`.
const EPOCH_MARK: u8 = b'>';

/// Column and width of the epoch time of a RINEX 3 epoch line. C:
/// `str2time(buff,1,28,time)`, `src/rinex.c:783`.
const EPOCH_3_TIME_COLUMN: usize = 1;
const EPOCH_3_TIME_WIDTH: usize = 28;

/// Column of the epoch flag of a RINEX 3 epoch line. C: `str2num(buff,31,1)`,
/// `src/rinex.c:772`.
const EPOCH_3_FLAG_COLUMN: usize = 31;

/// Column of the count of records of a RINEX 3 epoch line (width [`COUNT_WIDTH`]). C:
/// `str2num(buff,32,3)`, `src/rinex.c:779`.
const EPOCH_3_COUNT_COLUMN: usize = 32;

/// Column of the first observation field of a RINEX 3 data line (after the satellite
/// id). C: `j=ver<=2.99?0:3`, `src/rinex.c:826`.
const RECORD_3_FIRST_FIELD_COLUMN: usize = 3;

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

/// Up to this version C uses the old rule: the slot of a type is its index `idx` and the
/// first of two pseudoranges of one code wins (`ver<=2.11`, `src/rinex.c:850`, `:858`).
/// A later version (also one between 2.11 and 2.12, such as 2.115) uses the code
/// selection `pos` of `set_index` and the last value wins (the save loop,
/// `src/rinex.c:912-926`).
const OLD_RULE_UP_TO: f64 = 2.11;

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

/// The observations of a RINEX 2 or RINEX 3 observation file.
#[non_exhaustive]
#[derive(Clone, Debug, PartialEq)]
pub struct RinexObs {
    /// The RINEX version of the file, for example 2.10 or 3.04.
    pub version: f64,
    /// The epochs, sorted by time.
    pub epochs: Vec<ObsEpoch>,
    /// The number of records that were skipped because the satellite id has no
    /// satellite: the id is not valid or its PRN is outside the range of its system (for
    /// example `C56`, `C57` or `R28`). C `satid2no` gives 0 for such an id and
    /// `decode_obsdata` rejects the record (`src/rinex.c:809-812`). Only records of epochs
    /// with the flag 0, 1 or 6 are counted.
    pub skipped_records: usize,
}

/// Reads a RINEX 2 or RINEX 3 observation file.
///
/// Ported from `readrnxh` (`src/rinex.c:657`), `readrnxobsb` (`src/rinex.c:1065`),
/// `readrnxobs` (`src/rinex.c:1130`) and the functions that they call. Versions 2.00 to
/// 2.99 and 3.00 to 3.05 are read; a later version (RINEX 4) gives
/// [`Error::UnsupportedVersion`] (known difference D9). A file type other than `O`
/// gives [`Error::WrongFileType`]. A missing `# / TYPES OF OBSERV` (RINEX 2) or
/// `SYS / # / OBS TYPES` (RINEX 3) or `END OF HEADER` gives [`Error::Header`]. The
/// header lines `INTERVAL`, `TIME OF LAST OBS` and `GLONASS SLOT / FRQ #` are not
/// needed and not stored.
///
/// # Time systems
///
/// The time system comes from the system letter of `RINEX VERSION / TYPE` and from
/// `TIME OF FIRST OBS` (C `readrnxh`, `src/rinex.c:698-707`; `decode_obsh`,
/// `src/rinex.c:477-482`). GPS, Galileo and QZSS times are read as GPS time, as C does.
/// GLONASS time (UTC, the letter `R` or `GLO`) is converted with
/// [`rtklib2_core::time::Time::utc_to_gps`], as C does for every epoch (`utc2gpst`,
/// `src/rinex.c:1170`). BeiDou time and NavIC time give [`Error::Header`] (known
/// difference D4: C keeps these times without a conversion, so a BeiDou-time file is
/// read 14 s off).
///
/// # Result
///
/// Each epoch record of the file with flag 0, 1 or 6 is one [`ObsEpoch`]. For the
/// flags 2 to 5 the count of the epoch line is the number of special records that
/// follow (RINEX 2.11 and 3.04 documents); the records of the flags 2, 3 and 4 are
/// header lines, which the reader applies (new observation types count for the next
/// epochs; a `SYS / # / OBS TYPES` line changes the types of its system only), and the
/// records of flag 5 (an external event) are skipped. The time of such an epoch line may
/// be blank. Every other flag gives no epoch and its records are skipped. Epochs are
/// sorted by time (stable). The satellites of an epoch are sorted by [`Satellite`];
/// of two records of one satellite at one time the first of the file stays (C
/// `sortobs`, `src/rtkcmn.c:3110`, drops one of them, and its `qsort` is not stable, so
/// which one is not defined). An epoch with no satellite record is dropped.
///
/// A record whose satellite id has no satellite is skipped, as in C (`satid2no`
/// gives 0, `src/rinex.c:809-812`), and counted in [`RinexObs::skipped_records`]. This
/// is the case for `C56` (the BeiDou numbers of C are 1 to 50), `C57` or `R28`. The next
/// record is read as usual. A record of a system without a type list in the header stays
/// and has no signal. NavIC records are kept: the choice of systems belongs to the user
/// of the data, as `-sys` of `rnx2rtkp` does it after the reader (`src/postpos.c:457`).
/// A file that ends inside an epoch gives the epochs before it; the last, incomplete
/// epoch is dropped, as in C.
///
/// Each satellite has one [`SignalObs`] per observation code, in the order in which
/// the codes first have a non-empty field in the record. The reader keeps every code.
/// Which code a user takes for a frequency index is decided by [`ObsEpoch::code_selection`]
/// (see "Code selection"). The names of RINEX 2 are converted to RINEX 3 codes for the system
/// of the satellite (C: `convcode`, `src/rinex.c:266`; for example `C1` is `1C` and
/// `P2` is `2W` for GPS). A pseudorange, phase, Doppler and strength of one code are in
/// one signal. When two types of one kind give the same code (for example `C2`
/// and `P2` of a version 2.12 file, both `2W`), the last non-empty value wins, as in
/// the C save loop (`src/rinex.c:912-926`); for a pseudorange in a file of version 2.11
/// or lower the first non-empty value wins, the value of the primary slot of C
/// (`ver<=2.11`, `src/rinex.c:858`). A value that is blank or 0.0 is `None` (C:
/// `src/rinex.c:914`), so the choice of [`SatObs::best_pseudorange`] never takes a
/// 0.0. A field that starts after the end of a short line is blank (C `str2num` gives
/// 0.0 for a start behind the end of the string, `src/rtkcmn.c:1583`). The LLI is the
/// digit of the file; C keeps only its low two bits (`src/rinex.c:834`), and a field with
/// a blank value and an LLI digit whose low two bits are 0 is empty, as in C
/// (`src/rinex.c:914`). The signal strength digit after the value (C `Pstd`, `Lstd`)
/// is not stored.
///
/// # Code selection
///
/// For a file of a version later than 2.11, each epoch has `code_selection` `Some`: for
/// each system and frequency index, the one code that C `set_index` puts into the slot
/// (`src/rinex.c:1026-1037`), made by [`CodeSelection::select`] from the codes of all
/// types (pseudorange, phase, Doppler and strength, in list order) of the type list of
/// that system. The list is the one that is valid for the epoch: a special record (flag
/// 3 or 4) that changes a list counts from the next epoch on, as C calls `set_index` at
/// each `readrnxobsb` call (`src/rinex.c:1077-1098`). For the RINEX 2 types the codes
/// are the ones after the conversion of C `convcode`, and for BeiDou in a file of version
/// 3.02 after the change of band `1` to `2`. [`SatObs::transmission_pseudorange`] and
/// [`SatObs::pseudorange`] with this selection give the values of the C slots. For a file
/// of version 2.11 or earlier the field is `None`: C takes the better of two codes of
/// one index for each satellite (`src/rinex.c:858-910`), which is
/// [`SatObs::best_pseudorange`].
///
/// # Known differences from C
///
/// - D4: BeiDou time and NavIC time give an error (see "Time systems"); C reads them
///   without a conversion (`src/rinex.c:1170`).
/// - D7: in a mixed RINEX 2 file, a special record (flag 4) with `# / TYPES OF OBSERV`
///   changes the types of every system. C ends the new list only for GPS
///   (`*tobs[0][nt]='\0'`, `src/rinex.c:472`), so the other systems keep the tail of
///   their old list.
/// - D9: a RINEX 4 file, and a version above 2.99 and below 3.00 (for example 2.995),
///   give [`Error::UnsupportedVersion`]; C reads them with the RINEX 3 rules
///   (`ver>2.99`, `src/rinex.c:743` and `:771`).
/// - K3: records that are less than 0.025 s apart (C: `DTTOL`, `src/rtklib.h:260`)
///   are not merged into one epoch, as C `inputobs` (`src/postpos.c:255`) does. Each
///   epoch record of the file is one epoch, also when two records have the same time
///   (C merges them in `inputobs`, which groups the records that `sortobs` sorted;
///   `src/postpos.c:255`). Merging would need a time per satellite.
/// - K7: an epoch line (also a RINEX 3 one that does not start with `>`) or a number
///   field that does not parse gives [`Error::Record`] (or [`Error::Header`] in the
///   header, also for the count of a `SYS / # / OBS TYPES` line) with the line number. C
///   skips the line or reads the field as 0.0 (`str2num`, `src/rtkcmn.c:1576`; `decode_obsepoch`,
///   `src/rinex.c:756`). A valid file gives the same data. A blank count of
///   satellites, or a count of 0 or less, skips the line as in C (`src/rinex.c:752`).
/// - K8: where the RINEX 2.11 and 3.04 documents and C differ, this reader follows the
///   documents; and it does not copy some C limits. It holds for RINEX 3 too. The C
///   chain is `readrnxobs` (`src/rinex.c:1130`) around `readrnxobsb`
///   (`src/rinex.c:1065`), then `sortobs` and `inputobs`. Points:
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
///  11. A type list label of the other main version is read over: `# / TYPES OF OBSERV`
///      in a RINEX 3 file (C reads it and ends the GPS list, `src/rinex.c:452-472`) and
///      `SYS / # / OBS TYPES` in a RINEX 2 file (C reads it, `src/rinex.c:409-424`). The
///      RINEX 2.11 and 3.04 documents name each label for one version only.
///  12. A blank type name inside a `SYS / # / OBS TYPES` list does not end the list. C
///      `setstr` trims the name to an empty string (`src/rtkcmn.c:1568`), `decode_obsh`
///      counts it (`src/rinex.c:417-424`) and `set_index` stops the list at the first
///      empty name (`for (i=n=0;*tobs[i];i++,n++)`, `src/rinex.c:999`), so C loses the
///      later types of a malformed header. This reader reads them.
///  13. Two types of one code (for example `C2` and `P2` of RINEX 2.12, both `2W`) where
///      the second has a blank value and an LLI digit with one of its two low bits set: C
///      writes 0.0 over the first value (`src/rinex.c:834` keeps `&3` of the digit, `:914`
///      lets the field pass, `:916` stores it). This reader keeps the first value.
///
/// A pseudorange or Doppler field with a blank value and LLI bits gives no value; C
/// stores 0.0 (`src/rinex.c:916-917` and `:924`), which every C user reads as no value.
/// This is not a difference.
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

/// Reads a RINEX 2 or RINEX 3 observation file from a path. See [`read_obs`] for the rules.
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

/// The codes of all types of a RINEX 2 list for one system, in list order (the code of
/// every type, whatever its kind). C: `set_index` reads the code of each type
/// (`src/rinex.c:1000`).
fn listed_codes_2(version: f64, system: System, names: &[[u8; TYPE_NAME_WIDTH]]) -> Vec<Code> {
    names
        .iter()
        .filter_map(|name| {
            let (_, code) = convert_type(version, system, *name)?;
            Code::from_rinex(std::str::from_utf8(&code).ok()?)
        })
        .collect()
}

/// The codes of all types of a RINEX 3 list, in list order.
fn listed_codes_3(names: &[[u8; SYSTEM_TYPE_NAME_WIDTH]]) -> Vec<Code> {
    names
        .iter()
        .filter_map(|name| Code::from_rinex(std::str::from_utf8(name.get(1..)?).ok()?))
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

/// Reads the fields of one data line into `signals`. `columns` are the types of the
/// line, `first_column` is the column of the first field. C: the loops of
/// `decode_obsdata`, `src/rinex.c:826-838` and `:913-926`.
fn decode_line(
    current: &Line,
    columns: &[Option<Column>],
    first_column: usize,
    first_pseudorange_wins: bool,
    signals: &mut Vec<SignalObs>,
) -> Result<(), Fail> {
    for (slot, column) in columns.iter().enumerate() {
        let Some(column) = column else { continue };
        let begin = first_column.saturating_add(slot.saturating_mul(FIELD_WIDTH));
        // C: a value of 0.0 is missing (`src/rinex.c:914`).
        let value = parse_number(field(&current.bytes, begin, VALUE_WIDTH))
            .map_err(|_| record_error(current.number, "observation value does not parse"))?
            .filter(|value| *value != 0.0);
        let lli = if column.kind == Kind::Phase {
            parse_digit(field(&current.bytes, begin.saturating_add(LLI_OFFSET), 1)).map_err(
                |()| record_error(current.number, "loss of lock indicator does not parse"),
            )?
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
    Ok(())
}

/// Reads one RINEX 2 satellite record: the first line and, for more than 5 types, the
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
        let chunk = columns.chunks(FIELDS_PER_LINE).nth(line_index);
        decode_line(
            &current,
            chunk.unwrap_or_default(),
            0,
            first_pseudorange_wins,
            &mut signals,
        )?;
    }
    Ok(signals)
}

/// The time system of the file. C: `tsys`, `src/rinex.c:698-707` and `:477-482`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum TimeSystem {
    /// GPS time. Galileo and QZSS times are kept as they are, as C does (known
    /// difference: none; C converts only UTC, `src/rinex.c:1170`).
    Gps,
    /// GLONASS time (UTC): converted to GPS time.
    Utc,
    /// BeiDou time: an error (known difference D4).
    BeiDou,
    /// NavIC time: an error (known difference D4).
    Navic,
}

/// The satellite system of a `SYS / # / OBS TYPES` line. C: `strchr(syscodes,buff[0])`,
/// `src/rinex.c:410`, with `syscodes` "GREJSCI" (`src/rinex.c:137`).
fn system_of_letter(letter: u8) -> Option<System> {
    match letter {
        b'G' | b'R' | b'E' | b'J' | b'S' | b'C' | b'I' => System::from_letter(char::from(letter)),
        _ => None,
    }
}

/// The columns of a `SYS / # / OBS TYPES` line: a type is a kind letter and a RINEX 3
/// code. C: `set_index`, `src/rinex.c:1000-1001`. A type with an unknown kind letter or
/// code gives no data (known difference K8, point 1: C reads a pseudorange for an
/// unknown letter, and drops a type with an unknown code, `src/rinex.c:914`).
fn build_columns_3(names: &[[u8; SYSTEM_TYPE_NAME_WIDTH]]) -> Vec<Option<Column>> {
    names
        .iter()
        .map(|name| {
            let kind = Kind::from_letter(name[0])?;
            let code = Code::from_rinex(std::str::from_utf8(name.get(1..)?).ok()?)?;
            Some(Column { kind, code })
        })
        .collect()
}

/// The state of the reader.
struct Decoder<R> {
    lines: Lines<R>,
    version: f64,
    version_seen: bool,
    /// The type names of the header (`# / TYPES OF OBSERV`, RINEX 2), 2 bytes each.
    names: Vec<[u8; TYPE_NAME_WIDTH]>,
    /// The columns of the data lines, for each system.
    columns: Vec<(System, Vec<Option<Column>>)>,
    /// The time system of the epochs.
    time_system: TimeSystem,
    /// The number of records with an id that has no satellite.
    skipped: usize,
    /// The codes of all types of each system, in list order.
    listed: Vec<(System, Vec<Code>)>,
    /// The code selection of the epochs now: `None` up to version 2.11.
    selection: Option<CodeSelection>,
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
            time_system: TimeSystem::Gps,
            skipped: 0,
            listed: Vec::new(),
            selection: None,
            epochs: Vec::new(),
        }
    }

    fn next_line(&mut self) -> Result<Line, Fail> {
        take_line(&mut self.lines)
    }

    /// True for a RINEX 3 file. C: `ver>2.99`, `src/rinex.c:771`.
    fn is_version_3(&self) -> bool {
        self.version >= FIRST_VERSION_3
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
                    if self.columns.is_empty() {
                        return Err(header_error(
                            line.number,
                            if self.is_version_3() {
                                "SYS / # / OBS TYPES is missing"
                            } else {
                                "# / TYPES OF OBSERV is missing"
                            },
                        ));
                    }
                    self.check_time_system(line.number)?;
                    return Ok(());
                }
            }
        }
    }

    /// An error for a time system that the reader does not convert (known difference
    /// D4). `line` is the number of the line that reports it.
    fn check_time_system(&self, line: usize) -> Result<(), Fail> {
        match self.time_system {
            TimeSystem::Gps | TimeSystem::Utc => Ok(()),
            TimeSystem::BeiDou => Err(header_error(line, "BeiDou time is not supported")),
            TimeSystem::Navic => Err(header_error(line, "NavIC time is not supported")),
        }
    }

    /// Makes the code selection of the epochs from the lists now. C: `set_index` at
    /// each `readrnxobsb` call (`src/rinex.c:1077-1098`). Up to version 2.11 C uses the
    /// rule of each satellite and there is no selection (`src/rinex.c:850`, `:858-910`).
    fn update_selection(&mut self) {
        self.selection = (self.version > OLD_RULE_UP_TO).then(|| {
            let mut selection = CodeSelection::default();
            for (system, codes) in &self.listed {
                selection.select(*system, codes);
            }
            selection
        });
    }

    /// Sets the list of codes of one system.
    fn set_listed(&mut self, system: System, codes: Vec<Code>) {
        match self.listed.iter_mut().find(|(listed, _)| *listed == system) {
            Some((_, old)) => *old = codes,
            None => self.listed.push((system, codes)),
        }
        self.update_selection();
    }

    /// The line `RINEX VERSION / TYPE`. C: `readrnxh`, `src/rinex.c:672-712`.
    fn apply_version(&mut self, line: &Line) -> Result<(), Fail> {
        let version = parse_version_line_up_to(line, OBSERVATION_FILE_TYPE, LAST_OBS_VERSION)?;
        if version > LAST_VERSION && version < FIRST_VERSION_3 {
            return Err(Fail::Error(Error::UnsupportedVersion { version }));
        }
        self.version = version;
        self.version_seen = true;
        // The system letter sets the default time system (`src/rinex.c:698-710`). C
        // keeps Galileo and QZSS times as they are, so they are read as GPS time.
        match line.bytes.get(SYSTEM_COLUMN).copied().unwrap_or(b' ') {
            b' ' | b'G' | b'S' | b'M' | b'E' | b'J' => self.time_system = TimeSystem::Gps,
            b'R' => self.time_system = TimeSystem::Utc,
            b'C' => self.time_system = TimeSystem::BeiDou,
            b'I' => self.time_system = TimeSystem::Navic,
            _ => {}
        }
        Ok(())
    }

    /// A header line of an observation file, in the header or after epoch flag 3 or
    /// 4. C: `decode_obsh`, `src/rinex.c:352`. Returns the number of continuation
    /// lines that the function read.
    fn apply_header_line(&mut self, line: &Line) -> Result<usize, Fail> {
        let label = header_label(&line.bytes);
        if label_has(label, "SYS / # / OBS TYPES") {
            return self.apply_system_types(line);
        }
        if label_has(label, "# / TYPES OF OBSERV") {
            return self.apply_types(line);
        }
        if label_has(label, "TIME OF FIRST OBS") {
            // C: an unknown or blank text keeps the time system (`src/rinex.c:477`).
            match field(&line.bytes, TIME_SYSTEM_COLUMN, TIME_SYSTEM_WIDTH) {
                b"GPS" | b"GAL" | b"QZS" => self.time_system = TimeSystem::Gps,
                b"GLO" => self.time_system = TimeSystem::Utc,
                b"BDT" => self.time_system = TimeSystem::BeiDou,
                b"IRN" => self.time_system = TimeSystem::Navic,
                _ => {}
            }
        }
        Ok(0)
    }

    /// The line `SYS / # / OBS TYPES` with its continuation lines (RINEX 3). C:
    /// `decode_obsh`, `src/rinex.c:409-429`. A RINEX 2 file ignores it (C reads it
    /// too, and a RINEX 2 file has none). A system letter that is not known ignores the
    /// line, as C does (`src/rinex.c:411-414`).
    fn apply_system_types(&mut self, line: &Line) -> Result<usize, Fail> {
        if !self.is_version_3() {
            return Ok(0);
        }
        let letter = field(&line.bytes, SYSTEM_TYPES_LETTER_COLUMN, 1)
            .first()
            .copied()
            .unwrap_or(b' ');
        let Some(system) = system_of_letter(letter) else {
            return Ok(0);
        };
        // C: a blank or non-positive count gives an empty list (`src/rinex.c:416-424`).
        let count = parse_number(field(
            &line.bytes,
            SYSTEM_TYPES_COUNT_COLUMN,
            SYSTEM_TYPES_COUNT_WIDTH,
        ))
        .map_err(|_| {
            header_error(
                line.number,
                "the number of observation types does not parse",
            )
        })?
        .filter(|count| *count >= MIN_COUNT)
        .map_or(0, |count| count as usize);
        let mut names: Vec<[u8; SYSTEM_TYPE_NAME_WIDTH]> = Vec::new();
        let mut current = line.bytes.clone();
        let mut column = SYSTEM_FIRST_TYPE_COLUMN;
        let mut extra_lines = 0usize;
        for _ in 0..count {
            if column > SYSTEM_LAST_TYPE_COLUMN {
                current = self.next_line()?.bytes;
                extra_lines = extra_lines.saturating_add(1);
                column = SYSTEM_FIRST_TYPE_COLUMN;
            }
            if names.len() < MAX_OBS_TYPES - 1 {
                let mut name = [b' '; SYSTEM_TYPE_NAME_WIDTH];
                for (target, source) in
                    name.iter_mut()
                        .zip(field(&current, column, SYSTEM_TYPE_NAME_WIDTH))
                {
                    *target = *source;
                }
                names.push(name);
            }
            column += SYSTEM_TYPE_STEP;
        }
        // BeiDou of version 3.02: band 1 is band 2 (`src/rinex.c:426-429`).
        if system == System::BeiDou
            && (self.version - BEIDOU_B1_VERSION).abs() < BEIDOU_B1_TOLERANCE
        {
            for name in &mut names {
                if let Some(band) = name.get_mut(1).filter(|band| **band == b'1') {
                    *band = b'2';
                }
            }
        }
        self.set_listed(system, listed_codes_3(&names));
        let columns = build_columns_3(&names);
        match self
            .columns
            .iter_mut()
            .find(|(listed, _)| *listed == system)
        {
            Some((_, old)) => *old = columns,
            None => self.columns.push((system, columns)),
        }
        Ok(extra_lines)
    }

    /// The line `# / TYPES OF OBSERV` with its continuation lines. C: `decode_obsh`,
    /// `src/rinex.c:452-475`.
    fn apply_types(&mut self, line: &Line) -> Result<usize, Fail> {
        if self.is_version_3() {
            // C reads the count, but converts no type for a RINEX 3 file
            // (`ver<=2.99`, `src/rinex.c:460`).
            return Ok(0);
        }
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
        for system in CONVERTED_SYSTEMS {
            let codes = listed_codes_2(self.version, system, &self.names);
            self.set_listed(system, codes);
        }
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
        let version_3 = self.is_version_3();
        let flag_column = if version_3 {
            EPOCH_3_FLAG_COLUMN
        } else {
            FLAG_COLUMN
        };
        let count_column = if version_3 {
            EPOCH_3_COUNT_COLUMN
        } else {
            COUNT_COLUMN
        };
        let flag = parse_digit(field(&head.bytes, flag_column, 1))
            .map_err(|()| record_error(head.number, "epoch flag does not parse"))?;
        let count = parse_number(field(&head.bytes, count_column, COUNT_WIDTH))
            .map_err(|_| record_error(head.number, "satellite count does not parse"))?;
        // C: a count of 0 or less skips the line (`src/rinex.c:752`, `:779`).
        let Some(count) = count.filter(|count| *count >= MIN_COUNT) else {
            return Ok(());
        };
        // The conversion truncates and saturates; reading stops at the end of the file.
        let count = count as usize;
        // The time of these records may be blank, so it is not read (K8).
        if (FLAG_MOVING_ANTENNA..=FLAG_EVENT).contains(&flag) {
            return self.read_special_lines(flag, count);
        }
        let keep = DATA_FLAGS.contains(&flag);
        let (time, records) = if version_3 {
            if head.bytes.first() != Some(&EPOCH_MARK) {
                return Err(record_error(
                    head.number,
                    "epoch line does not start with >",
                ));
            }
            let time = parse_time(field(&head.bytes, EPOCH_3_TIME_COLUMN, EPOCH_3_TIME_WIDTH))
                .map_err(|reason| record_error(head.number, reason))?;
            (time, self.read_records_3(count, keep)?)
        } else {
            let time = parse_time(field(&head.bytes, 0, EPOCH_TIME_WIDTH))
                .map_err(|reason| record_error(head.number, reason))?;
            (time, self.read_records_2(head, count, keep)?)
        };
        if keep && !records.is_empty() {
            // C: only UTC is converted (`src/rinex.c:1170`).
            let time = if self.time_system == TimeSystem::Utc {
                time.utc_to_gps()
            } else {
                time
            };
            self.epochs.push(ObsEpoch {
                time,
                satellites: records,
                code_selection: self.selection,
            });
        }
        Ok(())
    }

    /// The satellite records of a RINEX 2 epoch: the ids on the epoch line (and the
    /// lines after it), then the data lines.
    fn read_records_2(
        &mut self,
        head: &Line,
        count: usize,
        keep: bool,
    ) -> Result<Vec<SatObs>, Fail> {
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
        let mut records = Vec::new();
        for satellite in satellites {
            let first = self.next_line()?;
            let decode = keep && satellite.is_some();
            if keep && satellite.is_none() {
                self.skipped = self.skipped.saturating_add(1);
            }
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
                self.version <= OLD_RULE_UP_TO,
            )?;
            if let (true, Some(satellite)) = (decode, satellite) {
                records.push(SatObs { satellite, signals });
            }
        }
        Ok(records)
    }

    /// The satellite records of a RINEX 3 epoch: one line each, with the satellite id
    /// in the first three columns. C: `decode_obsdata`, `src/rinex.c:805-838`.
    fn read_records_3(&mut self, count: usize, keep: bool) -> Result<Vec<SatObs>, Fail> {
        let mut records = Vec::new();
        for _ in 0..count {
            let line = self.next_line()?;
            if !keep {
                continue;
            }
            let Some(satellite) = parse_satellite(field(&line.bytes, 0, SAT_WIDTH)) else {
                self.skipped = self.skipped.saturating_add(1);
                continue;
            };
            let columns = self
                .columns
                .iter()
                .find(|(system, _)| *system == satellite.system())
                .map_or(&[][..], |(_, columns)| columns.as_slice());
            let mut signals = Vec::new();
            decode_line(
                &line,
                columns,
                RECORD_3_FIRST_FIELD_COLUMN,
                false,
                &mut signals,
            )?;
            records.push(SatObs { satellite, signals });
        }
        Ok(records)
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
                self.check_time_system(line.number)?;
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
            skipped_records: self.skipped,
        }
    }
}
