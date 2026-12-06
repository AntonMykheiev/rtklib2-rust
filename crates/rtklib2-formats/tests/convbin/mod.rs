//! The C rules of `convbin` for the observation file, and the parser of its RINEX 2.11
//! observation file (task RR-29, stage 2). The C source is RTKLIB-EX at the reference
//! commit (`reference/RTKLIB-EX`, commit 62d4677). A C line is cited as `<path>.c:<n>`.
//!
//! The ports here are the oracle of the local test `local_observations`. They do not
//! call the code under test for a rule: `c_slot` does not call `c_keeps` of
//! `src/ubx/rawx.rs`, and the file parser does not use the RINEX readers of the
//! library (the observation reader joins the types into codes, so it loses which field
//! is blank, and RR-53 is changing it).
//!
//! This module never prints anything. The types of this module derive no `Debug`, and
//! an error text names a rule id (V1 to V7), a line number and a fixed reason, never
//! the text of a line, so a failing local test cannot leak a value of a local file.
//!
//! # What the writer does that is not ported, and why it has no effect on run 1
//!
//! Run 1 of section 10 of `testdata/reference/commands.txt` uses none of these, so the
//! file has no such record or change:
//!
//! * the phase shift `dL` (`src/rinex.c:2550`): convbin never sets `phshift`
//!   (`src/convrnx.c:851-852`), so every shift is 0;
//! * `-sortsats` (`src/convrnx.c:1083-1085`) and `-halfc` (`src/convrnx.c:1079-1081`):
//!   both are off, and run 1 does not give them;
//! * the station event and its slips (`src/convrnx.c:1062-1077`): the local `staid` of
//!   `convrnx` starts at -1 (`src/convrnx.c:1293`), so the test at `src/convrnx.c:1062`
//!   is true at the first epoch, where it only sets the number to 0 (`src/convrnx.c:287`
//!   for receiver data). C writes no event and sets no slip there only because of
//!   `*staid>=0` (`src/convrnx.c:1064`). Later the number stays 0, so it never changes;
//! * the time mark records (`src/rinex.c:2509-2511` and `src/rinex.c:2588-2590`): they
//!   need an event flag of 5, which only a UBX-TIM-TM2 frame gives, and the log has none
//!   (section 10, "Not stored").
//!
//! A time mark record in the file would fail the rules V4 or V5 of the parser, so it
//! cannot pass unseen.

// Each test crate uses a part of this module.
#![allow(dead_code)]

use std::collections::BTreeSet;
use std::path::Path;
use std::str::FromStr;

use rtklib2_core::obs::{ObsEpoch, SignalObs};
use rtklib2_core::sat::{Satellite, System};
use rtklib2_core::signal::Code;
use rtklib2_core::time::Time;
use rtklib2_formats::navmsg::NavEvent;
use rtklib2_formats::ubx::FrameReader;
use rtklib2_formats::ubx::rawx::{Rawx, RawxDecoder};
use rtklib2_formats::ubx::sfrbx::{Sfrbx, SfrbxDecoder};

/// Number of frequency slots of a satellite in the C build: `-DNFREQ=4` (section 10 of
/// `testdata/reference/commands.txt`, "Build of convbin").
pub const NFREQ: usize = 4;

/// Number of extra slots in the C build: `-DNEXOBS=3` (the same place).
pub const NEXOBS: usize = 3;

/// Number of slots of a satellite in `obsd_t`: the arrays `LLI`, `code`, `L`, `P`, `D`,
/// `SNR`, `Lstd` and `Pstd` have `NFREQ+NEXOBS` entries (`src/rtklib.h:592-599`).
pub const SLOTS: usize = NFREQ + NEXOBS;

/// `sig_idx` (`src/rcv/ublox.c:284-300`) uses slots `NFREQ` and `NFREQ+1` for the extra
/// codes, so it needs 2 extra slots; with `NEXOBS` below 2 the port would be wrong.
const _: () = assert!(NEXOBS >= 2);

/// Most satellites of one epoch: `MAXOBS` (`src/rtklib.h:253`).
pub const MAXOBS: usize = 96;

/// Time tolerance of convbin in s: `opt->ttol` (`app/consapp/convbin/convbin.c:436`).
pub const TTOL: f64 = 0.005;

/// The cycle slip bit of the LLI: `LLI_SLIP` (`src/rtklib.h:528`).
pub const LLI_SLIP: u8 = 0x01;

/// The bits of the LLI that the observation file keeps:
/// `LLI_SLIP|LLI_HALFC|LLI_BOCTRK` (`src/rinex.c:2365`; the bits are `src/rtklib.h:528`
/// to `src/rtklib.h:530`: 1, 2 and 4).
pub const LLI_MASK: u8 = 0x07;

/// The RINEX version of run 1 (`-v 2.11`): C `rnxver` is `(int)(atof("2.11")*100.0)`,
/// which is 211 (`app/consapp/convbin/convbin.c:525`).
pub const RINEX_VERSION: u32 = 211;

/// The highest `rnxver` that `obsindex` treats as version 2: `rnxver<=299`
/// (`src/rinex.c:2387`).
const VERSION_2_LAST: u32 = 299;

/// The first `rnxver` of the RINEX 2.12 branches of `obsindex`: `rnxver>=212`
/// (`src/rinex.c:2407`).
const VERSION_2_12: u32 = 212;

/// The factor of the number rule for a printed value: `|x - p| <= 0.51 u`, where `u` is
/// the size of the last printed digit (D12 of the record of RR-29, comment 19248; the
/// rule of RR-13 comment 19146 for formats). 0.5 is the rounding of the print; 0.01 is
/// the margin for the few ulp between the Rust and the C value.
pub const PRINT_BOUND_FACTOR: f64 = 0.51;

/// The bound of a value that is printed with `decimals` decimals: `0.51 * 10^-decimals`.
/// The decimals of the formats are `VALUE_DECIMALS` and `SECOND_DECIMALS`.
///
/// The power of ten is made with `powi`: 10^3 and 10^7 are exact, so one division is the
/// only rounding and the bound has the same bits on every platform (`powf` may differ
/// between platforms).
pub fn print_bound(decimals: usize) -> f64 {
    PRINT_BOUND_FACTOR / 10f64.powi(decimals as i32)
}

// ---------------------------------------------------------------------------------
// The decoded log
// ---------------------------------------------------------------------------------

/// What the library decoders give for the log.
pub struct UbxLog {
    /// One epoch for each RAWX message that gives one, in log order.
    pub epochs: Vec<ObsEpoch>,
    /// The navigation events of the SFRBX messages, in log order.
    pub nav: Vec<NavEvent>,
}

/// Decodes a UBX log the way convbin reads it: one `FrameReader`, RAWX to one
/// `RawxDecoder`, SFRBX to one `SfrbxDecoder` with the time of the last epoch that the
/// RAWX decoder gave (also an epoch with no satellite). SFRBX frames before the first
/// epoch are kept and decoded, in their order, with the time of the first epoch. A
/// frame that does not decode and a decoder error are skipped, as C skips a message
/// with a negative return (`src/convrnx.c:1405`, `src/convrnx.c:1415`). Other messages
/// are skipped.
pub fn decode_ubx_log(bytes: &[u8]) -> UbxLog {
    let mut reader = FrameReader::new();
    reader.push(bytes);
    let mut rawx_decoder = RawxDecoder::new();
    let mut sfrbx_decoder = SfrbxDecoder::new();
    let mut log = UbxLog {
        epochs: Vec::new(),
        nav: Vec::new(),
    };
    let mut last_time: Option<Time> = None;
    let mut waiting: Vec<Sfrbx> = Vec::new();
    while let Some(frame) = reader.next_frame() {
        if let Some(Ok(rawx)) = frame.decode::<Rawx>() {
            if let Some(epoch) = rawx_decoder.decode(&rawx) {
                if last_time.is_none() {
                    for sfrbx in waiting.drain(..) {
                        if let Ok(Some(event)) = sfrbx_decoder.decode(&sfrbx, epoch.time) {
                            log.nav.push(event);
                        }
                    }
                }
                last_time = Some(epoch.time);
                log.epochs.push(epoch);
            }
        } else if let Some(Ok(sfrbx)) = frame.decode::<Sfrbx>() {
            match last_time {
                Some(time) => {
                    if let Ok(Some(event)) = sfrbx_decoder.decode(&sfrbx, time) {
                        log.nav.push(event);
                    }
                }
                None => waiting.push(sfrbx),
            }
        }
    }
    log
}

// ---------------------------------------------------------------------------------
// The slots of a satellite
// ---------------------------------------------------------------------------------

/// The C slot of a decoded signal: port of `sig_idx` (`src/rcv/ublox.c:284-300`), with
/// `Code::frequency_index` as `code2idx`. `None` is C -1 (the signal is dropped). Do
/// not call or copy `c_keeps` of `rawx.rs`: this port is the oracle of the test.
pub fn c_slot(system: System, code: Code) -> Option<usize> {
    match (system, code) {
        // GPS L2 CM, `src/rcv/ublox.c:289`.
        (System::Gps, Code::L2S) => Some(NFREQ),
        // Galileo E1 B and E5b I, `src/rcv/ublox.c:292-293`.
        (System::Galileo, Code::L1B) => Some(NFREQ),
        (System::Galileo, Code::L7I) => Some(NFREQ + 1),
        // QZSS L2 CM and L1 S, `src/rcv/ublox.c:296-297`.
        (System::Qzss, Code::L2S) => Some(NFREQ),
        (System::Qzss, Code::L1Z) => Some(NFREQ + 1),
        // `(idx<NFREQ)?idx:-1`, `src/rcv/ublox.c:299`.
        _ => code.frequency_index(system).filter(|index| *index < NFREQ),
    }
}

/// For each slot, the index of the signal that C keeps there. A later signal of the same
/// slot takes the slot (C writes the slot again for each measurement,
/// `src/rcv/ublox.c:534-541`). The `bool` is true when a slot got two signals (the known
/// difference K1 of `rawx.rs`).
pub fn c_slots(system: System, signals: &[SignalObs]) -> ([Option<usize>; SLOTS], bool) {
    let mut slots = [None; SLOTS];
    let mut shared = false;
    for (index, signal) in signals.iter().enumerate() {
        let Some(slot) = c_slot(system, signal.code) else {
            continue;
        };
        if slots[slot].is_some() {
            shared = true;
        }
        slots[slot] = Some(index);
    }
    (slots, shared)
}

/// The slot that a header type takes: port of the version 2 part of `obsindex`
/// (`src/rinex.c:2380-2429`, with the 2.12 branches), without the mask (convbin sets
/// every mask to `1`, `app/consapp/convbin/convbin.c:438-441`, so the mask never
/// skips). `codes` is the code of each slot. The first slot in slot order that fits
/// wins. Panics for a version above 299: the version 3 branch is not ported.
pub fn rinex2_slot(
    version: u32,
    system: System,
    codes: &[Option<Code>; SLOTS],
    rinex_type: &str,
) -> Option<usize> {
    assert!(
        version <= VERSION_2_LAST,
        "obsindex: only the version 2 branch is ported"
    );
    // `tobs[1]`, `src/rinex.c:2407` and the lines after it.
    let band = rinex_type.as_bytes().get(1).copied();
    for (index, slot) in codes.iter().enumerate() {
        let Some(code) = *slot else {
            continue; // `if (c==CODE_NONE) continue;`, `src/rinex.c:2382`
        };
        let hit = if rinex_type == "C1"
            && matches!(
                system,
                System::Gps | System::Glonass | System::Qzss | System::Sbas | System::BeiDou
            ) {
            // `src/rinex.c:2388-2391`
            code == Code::L1C
        } else if rinex_type == "P1" {
            // `src/rinex.c:2392-2395`
            matches!(code, Code::L1P | Code::L1W | Code::L1Y | Code::L1N)
        } else if rinex_type == "C2" && matches!(system, System::Gps | System::Qzss) {
            // `src/rinex.c:2396-2399`
            matches!(code, Code::L2S | Code::L2L | Code::L2X)
        } else if rinex_type == "C2" && system == System::Glonass {
            // `src/rinex.c:2400-2402`
            code == Code::L2C
        } else if rinex_type == "P2" {
            // `src/rinex.c:2403-2406`
            matches!(
                code,
                Code::L2P | Code::L2W | Code::L2Y | Code::L2N | Code::L2D
            )
        } else if version >= VERSION_2_12 && band == Some(b'A') {
            // L1 C/A, `src/rinex.c:2407-2409`
            code == Code::L1C
        } else if version >= VERSION_2_12 && band == Some(b'B') {
            // L1C, `src/rinex.c:2410-2413`
            matches!(code, Code::L1S | Code::L1L | Code::L1X)
        } else if version >= VERSION_2_12 && band == Some(b'C') {
            // L2C, `src/rinex.c:2414-2417`
            matches!(code, Code::L2S | Code::L2L | Code::L2X)
        } else if version >= VERSION_2_12 && band == Some(b'D') && system == System::Glonass {
            // GLONASS L2 C/A, `src/rinex.c:2418-2420`
            code == Code::L2C
        } else if band == Some(b'2') && system == System::BeiDou {
            // BeiDou B1, `src/rinex.c:2421-2424`
            matches!(code, Code::L2I | Code::L2Q | Code::L2X)
        } else {
            // The band digit of `code2obs`, `src/rinex.c:2425-2428`.
            code.rinex().as_bytes().first().copied() == band
        };
        if hit {
            return Some(index);
        }
    }
    None
}

// ---------------------------------------------------------------------------------
// The epochs that convbin writes
// ---------------------------------------------------------------------------------

/// A satellite of a written epoch: the signal of each slot.
pub struct WrittenSat {
    pub satellite: Satellite,
    pub slots: [Option<SignalObs>; SLOTS],
}

/// An epoch that convbin writes.
pub struct WrittenEpoch {
    pub time: Time,
    pub satellites: Vec<WrittenSat>,
}

/// The code of each slot.
pub fn slot_codes(slots: &[Option<SignalObs>; SLOTS]) -> [Option<Code>; SLOTS] {
    slots.clone().map(|slot| slot.map(|signal| signal.code))
}

/// Whether the file of version 2.11 has the system: convbin keeps GPS, GLONASS, SBAS and
/// Galileo (`opt_.navsys&=sys_GRS|SYS_GAL`, `src/convrnx.c:1480`).
pub fn in_version_211(system: System) -> bool {
    matches!(
        system,
        System::Gps | System::Glonass | System::Sbas | System::Galileo
    )
}

/// The slots of a decoded satellite (`c_slots`), as a written satellite.
fn written_sat(satellite: Satellite, signals: &[SignalObs]) -> (WrittenSat, bool) {
    let (indexes, shared) = c_slots(satellite.system(), signals);
    let slots = indexes.map(|index| index.and_then(|i| signals.get(i)).cloned());
    (WrittenSat { satellite, slots }, shared)
}

/// The epochs that convbin writes into the 2.11 observation file, and the number of
/// satellites with two signals in one slot (K1), counted over every given epoch. For
/// each decoded epoch, in order:
///
/// 1. no satellite: skip; nothing changes (`src/convrnx.c:1046`);
/// 2. a time more than `TTOL` before the time of the last epoch that passed this step:
///    skip; else this time becomes the last (`src/convrnx.c:1050-1052`);
/// 3. the slip carry, over all satellites and all slots (`src/convrnx.c:1055`,
///    `src/convrnx.c:1060`, `src/convrnx.c:1000-1020`): first each slot whose signal has
///    the slip bit sets a flag of (satellite, slot); then each slot whose signal has a
///    phase that is not 0.0, and that has a flag, gets the slip bit, and the flag is
///    cleared;
/// 4. the satellite filter (`src/rinex.c:2483-2504`), in the order of the epoch, while
///    fewer than `MAXOBS` are kept: the system is in the file (`in_version_211`) and at
///    least one header type gives a slot (`rinex2_slot`);
/// 5. no satellite kept: the epoch is not written (`src/rinex.c:2505`); the flags of
///    step 3 stay.
///
/// `screent_ttol` (`src/convrnx.c:1057`) is true without `-ts`, `-te` and `-ti`
/// (`src/convrnx.c:1022-1030`), and the run uses none of them.
pub fn written_epochs(epochs: &[ObsEpoch], types: &[String]) -> (Vec<WrittenEpoch>, usize) {
    let mut written = Vec::new();
    let mut shared_count = 0;
    let mut last_time: Option<Time> = None;
    let mut slips: BTreeSet<(Satellite, usize)> = BTreeSet::new();
    for epoch in epochs {
        if epoch.satellites.is_empty() {
            continue; // step 1
        }
        let mut satellites: Vec<WrittenSat> = Vec::new();
        for sat in &epoch.satellites {
            let (written_sat, shared) = written_sat(sat.satellite, &sat.signals);
            if shared {
                shared_count += 1;
            }
            satellites.push(written_sat);
        }
        if let Some(last) = last_time
            && epoch.time - last < -TTOL
        {
            continue; // step 2
        }
        last_time = Some(epoch.time);
        // Step 3, `save_slips`.
        for sat in &satellites {
            for (slot, signal) in sat.slots.iter().enumerate() {
                if signal.as_ref().is_some_and(|s| s.lli & LLI_SLIP != 0) {
                    slips.insert((sat.satellite, slot));
                }
            }
        }
        // Step 3, `rest_slips`.
        for sat in &mut satellites {
            for (slot, signal) in sat.slots.iter_mut().enumerate() {
                let Some(signal) = signal else { continue };
                if signal.phase.is_some_and(|phase| phase != 0.0)
                    && slips.remove(&(sat.satellite, slot))
                {
                    signal.lli |= LLI_SLIP;
                }
            }
        }
        // Step 4.
        let mut kept: Vec<WrittenSat> = Vec::new();
        for sat in satellites {
            if kept.len() >= MAXOBS {
                break;
            }
            if !in_version_211(sat.satellite.system()) {
                continue;
            }
            let codes = slot_codes(&sat.slots);
            let takes = types.iter().any(|rinex_type| {
                rinex2_slot(RINEX_VERSION, sat.satellite.system(), &codes, rinex_type).is_some()
            });
            if takes {
                kept.push(sat);
            }
        }
        // Step 5.
        if !kept.is_empty() {
            written.push(WrittenEpoch {
                time: epoch.time,
                satellites: kept,
            });
        }
    }
    (written, shared_count)
}

// ---------------------------------------------------------------------------------
// The parser of the RINEX 2.11 observation file
// ---------------------------------------------------------------------------------

/// First column (counted from 0) of the label of a header line: column 61 (`%-60s%-20s`,
/// for example `src/rinex.c:2354`).
const LABEL_AT: usize = 60;
/// Width of the count of the type list: `%6d` (`src/rinex.c:2099`).
const TYPES_COUNT_WIDTH: usize = 6;
/// Width of a type of the list: `%6s` (`src/rinex.c:2104`).
const TYPE_WIDTH: usize = 6;
/// Width of an observation field: 14 value columns, the LLI and the deviation digit
/// (`outrnxobsf`, `src/rinex.c:2357-2372`).
const FIELD_WIDTH: usize = 16;
/// Width of the value of a field: `%14.3f` (`src/rinex.c:2363`).
const VALUE_WIDTH: usize = 14;
/// Fields on a data line: a new line starts before the types 1, 6, 11 and so on
/// (`j%5==0`, `src/rinex.c:2541`).
const FIELDS_PER_LINE: usize = 5;
/// Satellite codes on an epoch line: a new line after 12 codes (`i%12==0`,
/// `src/rinex.c:2516`).
const CODES_PER_LINE: usize = 12;
/// Width of a satellite code: `%-3s` (`src/rinex.c:2517`).
const CODE_WIDTH: usize = 3;
/// Column (counted from 0) of the first satellite code, and the number of blanks that
/// start a continuation line: `%32s` (`src/rinex.c:2516`).
const CODES_AT: usize = 32;
/// Columns (counted from 0) that are blank in the epoch line
/// `" %02d %02.0f %02.0f %02.0f %02.0f %010.7f  %d%3d"` (`src/rinex.c:2513`): the first
/// column, the 5 blanks between the date and time fields, and the 2 blanks after the
/// second.
const EPOCH_BLANK_AT: [usize; 8] = [0, 3, 6, 9, 12, 15, 26, 27];
/// Start column (counted from 0) of the fields year, month, day, hour and minute of the
/// epoch line, and their width (`%02d`, `%02.0f`; `src/rinex.c:2513`).
const EPOCH_PAIR_AT: [usize; 5] = [1, 4, 7, 10, 13];
const EPOCH_PAIR_WIDTH: usize = 2;
/// The columns (counted from 0) of the second, `%010.7f`, and of the event flag `%d`
/// (`src/rinex.c:2513`).
const SECOND_AT: usize = 16;
const SECOND_END: usize = 26;
const FLAG_AT: usize = 28;
/// Decimals of the value of a field: `%14.3f` (`src/rinex.c:2363`).
pub const VALUE_DECIMALS: usize = 3;
/// Decimals of the second of the epoch: `%010.7f` (`src/rinex.c:2513`).
pub const SECOND_DECIMALS: usize = 7;
/// The first year that is 19yy, as in `str2time`: a year below 80 is 20yy
/// (`src/rtkcmn.c:1610`).
const YEAR_FIRST_1900S: f64 = 80.0;
/// Added to a 2-digit year below `YEAR_FIRST_1900S` (`src/rtkcmn.c:1610`).
const YEAR_2000: f64 = 2000.0;
/// Added to a 2-digit year from `YEAR_FIRST_1900S` (`src/rtkcmn.c:1610`).
const YEAR_1900: f64 = 1900.0;

/// The text of one field of a data line.
pub struct FieldText {
    /// The value (`%14.3f`), `None` for 14 blanks.
    pub value: Option<f64>,
    /// The LLI digit, `None` for a blank.
    pub lli: Option<u8>,
    /// Whether the deviation column is blank.
    pub deviation_blank: bool,
}

/// One epoch of the file.
pub struct EpochText {
    /// Year, month, day, hour, minute, second (the year has 4 digits).
    pub calendar: [f64; 6],
    /// The satellites of the epoch line, in order.
    pub satellites: Vec<Satellite>,
    /// The fields of each satellite, one for each header type, in order.
    pub fields: Vec<Vec<FieldText>>,
}

/// The parsed file.
pub struct ObsText {
    /// The types of the header line `# / TYPES OF OBSERV`, in order.
    pub types: Vec<String>,
    pub epochs: Vec<EpochText>,
}

/// An error text: the rule id, the line number, a fixed reason.
fn fail(rule: &str, line: usize, reason: &str) -> String {
    format!("{rule} line {line}: {reason}")
}

/// A field of 1 or more ASCII digits and nothing else.
fn digits(field: &str) -> Option<usize> {
    if field.is_empty() || !field.bytes().all(|b| b.is_ascii_digit()) {
        return None;
    }
    field.parse().ok()
}

/// A count that C wrote with `%d` of a width: leading blanks, then digits.
fn padded_count(field: &str) -> Option<usize> {
    digits(field.trim_start_matches(' '))
}

/// Rule V1: bytes and line ends. Returns the lines without their LF and without one CR
/// before the LF.
fn split_lines(text: &str) -> Result<Vec<&str>, String> {
    let bytes = text.as_bytes();
    let mut line = 1;
    for (index, byte) in bytes.iter().enumerate() {
        match byte {
            b'\n' => line += 1,
            b'\r' if bytes.get(index + 1) == Some(&b'\n') => {}
            b' '..=b'~' => {}
            _ => return Err(fail("V1", line, "byte outside 0x20 to 0x7E, LF and CR LF")),
        }
    }
    if !text.ends_with('\n') {
        return Err(fail("V1", line, "the text does not end with LF"));
    }
    let mut lines: Vec<&str> = text.split('\n').collect();
    // The text ends with LF, so the last piece is empty and is no line.
    lines.pop();
    Ok(lines
        .into_iter()
        .map(|line| line.strip_suffix('\r').unwrap_or(line))
        .collect())
}

/// Reads the types of the header lines `# / TYPES OF OBSERV` and finds `END OF HEADER`
/// (rules V2 and V3). Returns the types and the index of the first line after the
/// header.
fn parse_header(lines: &[&str]) -> Result<(Vec<String>, usize), String> {
    let mut wanted: Option<usize> = None;
    let mut types: Vec<String> = Vec::new();
    for (index, line) in lines.iter().enumerate() {
        let number = index + 1;
        let label = line.get(LABEL_AT..).unwrap_or("");
        if label.starts_with("END OF HEADER") {
            let Some(count) = wanted else {
                return Err(fail(
                    "V2",
                    number,
                    "no type list before the end of the header",
                ));
            };
            if count == 0 || types.len() != count {
                return Err(fail(
                    "V2",
                    number,
                    "the type count is 0 or not the listed number",
                ));
            }
            return Ok((types, index + 1));
        }
        if !label.starts_with("# / TYPES OF OBSERV") {
            continue;
        }
        let body = &line[..line.len().min(LABEL_AT)];
        let (count_field, listed) = body.split_at(body.len().min(TYPES_COUNT_WIDTH));
        match wanted {
            None => match padded_count(count_field) {
                Some(count) => wanted = Some(count),
                None => return Err(fail("V2", number, "the type count is not a number")),
            },
            Some(_) => {
                if !count_field.bytes().all(|b| b == b' ') {
                    return Err(fail("V2", number, "a continuation line has a count"));
                }
            }
        }
        for chunk in listed.as_bytes().chunks(TYPE_WIDTH) {
            let name = std::str::from_utf8(chunk).unwrap_or_default().trim();
            if name.is_empty() {
                break;
            }
            if name.contains(' ') {
                return Err(fail("V2", number, "a type has a blank inside"));
            }
            types.push(name.to_string());
        }
        if wanted.is_some_and(|count| types.len() > count) {
            return Err(fail("V2", number, "more types than the count"));
        }
    }
    Err(fail("V3", lines.len(), "no END OF HEADER"))
}

/// The second of an epoch line: `dd.ddddddd` (`%010.7f`).
fn second_field(field: &str) -> Option<f64> {
    let (whole, fraction) = field.split_once('.')?;
    if whole.len() != 2 || fraction.len() != SECOND_DECIMALS {
        return None;
    }
    digits(whole)?;
    digits(fraction)?;
    field.parse().ok()
}

/// The values of an epoch line before the satellite codes.
struct EpochHead {
    calendar: [f64; 6],
    count: usize,
}

/// Rules V4 and V5: the epoch line (template (a) of section 10 of
/// `testdata/reference/commands.txt`, `src/rinex.c:2513-2514`) up to the count of
/// satellites.
fn parse_epoch_head(line: &str, number: usize) -> Result<EpochHead, String> {
    let bytes = line.as_bytes();
    if bytes.len() < CODES_AT {
        return Err(fail("V4", number, "the epoch line is short"));
    }
    if EPOCH_BLANK_AT.iter().any(|&at| bytes[at] != b' ') {
        return Err(fail("V4", number, "a separator column is not blank"));
    }
    // Two digits each: year, month, day, hour, minute.
    let mut values = [0.0; 6];
    for (value, start) in values.iter_mut().zip(EPOCH_PAIR_AT) {
        let Some(parsed) = digits(&line[start..start + EPOCH_PAIR_WIDTH]) else {
            return Err(fail("V4", number, "a date or time field is not 2 digits"));
        };
        *value = parsed as f64;
    }
    let Some(second) = second_field(&line[SECOND_AT..SECOND_END]) else {
        return Err(fail("V4", number, "the second is not dd.ddddddd"));
    };
    values[5] = second;
    let [year, month, day, hour, minute, _] = values;
    if !(1.0..=12.0).contains(&month)
        || !(1.0..=31.0).contains(&day)
        || hour >= 24.0
        || minute >= 60.0
        || second >= 60.0
    {
        return Err(fail("V4", number, "the time is not a calendar time"));
    }
    values[0] = year
        + if year < YEAR_FIRST_1900S {
            YEAR_2000
        } else {
            YEAR_1900
        };
    // The event flag, `src/rinex.c:2514`: the constant 0.
    if bytes[FLAG_AT] != b'0' {
        return Err(fail("V5", number, "the event flag is not 0"));
    }
    let Some(count) = padded_count(&line[FLAG_AT + 1..CODES_AT]) else {
        return Err(fail("V4", number, "the satellite count is not a number"));
    };
    Ok(EpochHead {
        calendar: values,
        count,
    })
}

/// Rule V6: the satellite codes of an epoch: the codes of the first line (after `head`)
/// and of the continuation lines. Returns the satellites and the index of the next line.
fn parse_epoch_codes(
    lines: &[&str],
    first: usize,
    count: usize,
) -> Result<(Vec<Satellite>, usize), String> {
    if count == 0 {
        return Err(fail("V6", first + 1, "the satellite count is 0"));
    }
    let mut satellites = Vec::with_capacity(count);
    let mut index = first;
    while satellites.len() < count {
        let number = index + 1;
        let Some(line) = lines.get(index) else {
            return Err(fail(
                "V6",
                number,
                "the file ends inside the satellite codes",
            ));
        };
        if line.len() < CODES_AT {
            return Err(fail("V6", number, "a code line is short"));
        }
        if index > first && !line[..CODES_AT].bytes().all(|b| b == b' ') {
            return Err(fail(
                "V6",
                number,
                "a continuation line does not start with blanks",
            ));
        }
        let on_line = (count - satellites.len()).min(CODES_PER_LINE);
        let codes = &line[CODES_AT..];
        if codes.len() != on_line * CODE_WIDTH {
            return Err(fail(
                "V6",
                number,
                "a code line has another number of codes",
            ));
        }
        for chunk in codes.as_bytes().chunks(CODE_WIDTH) {
            let code = std::str::from_utf8(chunk).unwrap_or_default();
            let Some(satellite) = satellite_code(code) else {
                return Err(fail("V6", number, "a satellite code is not a satellite"));
            };
            satellites.push(satellite);
        }
        index += 1;
    }
    Ok((satellites, index))
}

/// The satellite of a code `Xnn` (`%-3s` of `sat2code`, `src/rinex.c:188-202`): a
/// system letter and 2 digits. `FromStr` alone also takes forms that C never writes.
fn satellite_code(code: &str) -> Option<Satellite> {
    let letter = code.chars().next()?;
    System::from_letter(letter)?;
    digits(code.get(1..)?)?;
    Satellite::from_str(code).ok()
}

/// Rule V7: one field of 16 columns (template (b), `src/rinex.c:2357-2372`).
fn parse_field(chunk: &str) -> Option<FieldText> {
    let (value_part, rest) = chunk.split_at(VALUE_WIDTH);
    let value = if value_part.bytes().all(|b| b == b' ') {
        None
    } else {
        // `%14.3f`: optional `-`, digits, `.`, exactly 3 decimals, right aligned.
        let text = value_part.trim_start_matches(' ');
        let unsigned = text.strip_prefix('-').unwrap_or(text);
        let (whole, fraction) = unsigned.split_once('.')?;
        digits(whole)?;
        digits(fraction)?;
        if fraction.len() != VALUE_DECIMALS {
            return None;
        }
        Some(text.parse::<f64>().ok()?)
    };
    let mut rest = rest.bytes();
    let lli = match rest.next()? {
        b' ' => None,
        digit @ b'1'..=b'7' => Some(digit - b'0'),
        _ => return None,
    };
    let deviation_blank = match rest.next()? {
        b' ' => true,
        b'1'..=b'9' => false,
        _ => return None,
    };
    Some(FieldText {
        value,
        lli,
        deviation_blank,
    })
}

/// Rule V7: the data lines of one satellite. Returns the fields and the index of the next
/// line.
fn parse_satellite_data(
    lines: &[&str],
    first: usize,
    types: usize,
) -> Result<(Vec<FieldText>, usize), String> {
    let mut fields = Vec::with_capacity(types);
    let mut index = first;
    while fields.len() < types {
        let number = index + 1;
        let Some(line) = lines.get(index) else {
            return Err(fail("V7", number, "the file ends inside the data lines"));
        };
        let on_line = (types - fields.len()).min(FIELDS_PER_LINE);
        if line.len() > on_line * FIELD_WIDTH {
            return Err(fail("V7", number, "a data line is too long"));
        }
        // A short line gives blank fields.
        let padded = format!("{line:<width$}", width = on_line * FIELD_WIDTH);
        for chunk in 0..on_line {
            let text = &padded[chunk * FIELD_WIDTH..(chunk + 1) * FIELD_WIDTH];
            let Some(field) = parse_field(text) else {
                return Err(fail(
                    "V7",
                    number,
                    "a field is not a value, an LLI and a deviation",
                ));
            };
            fields.push(field);
        }
        index += 1;
    }
    Ok((fields, index))
}

/// Parses a RINEX 2.11 observation file as convbin writes it (templates (a) and (b) of
/// section 10 of `testdata/reference/commands.txt`; `src/rinex.c:2092-2111`,
/// `src/rinex.c:2512-2518` and `src/rinex.c:2538-2546`).
///
/// * V1 bytes and line ends; V2 the type list; V3 the end of the header;
/// * V4 the epoch line; V5 the event flag; V6 the satellite codes; V7 the data lines.
///
/// The error text starts with the rule id and names the line number.
pub fn parse_obs_211(text: &str) -> Result<ObsText, String> {
    let lines = split_lines(text)?;
    let (types, mut index) = parse_header(&lines)?;
    let mut epochs = Vec::new();
    while index < lines.len() {
        let head = parse_epoch_head(lines[index], index + 1)?;
        let (satellites, next) = parse_epoch_codes(&lines, index, head.count)?;
        index = next;
        let mut fields = Vec::with_capacity(satellites.len());
        for _ in &satellites {
            let (satellite_fields, next) = parse_satellite_data(&lines, index, types.len())?;
            fields.push(satellite_fields);
            index = next;
        }
        epochs.push(EpochText {
            calendar: head.calendar,
            satellites,
            fields,
        });
    }
    Ok(ObsText { types, epochs })
}

/// Panics with the path and the error text. Each caller line is its own location, so
/// the location that the hook of a local test prints names the rule.
#[track_caller]
fn rule_panic(path: &Path, error: &str) -> ! {
    panic!("observation file {}: {error}", path.display())
}

/// Reads and parses a 2.11 observation file. Panics with a text that names the path
/// and the error text. Each rule id (V1 to V7) panics on a line of its own below, and a
/// read error and a byte error have lines of their own, so the location names the cause.
pub fn read_obs_211(path: &Path) -> ObsText {
    let bytes = std::fs::read(path)
        .unwrap_or_else(|error| panic!("cannot read {}: {error}", path.display()));
    let text = String::from_utf8(bytes).unwrap_or_else(|_| {
        panic!(
            "observation file {}: V1 the bytes are not ASCII",
            path.display()
        )
    });
    match parse_obs_211(&text) {
        Ok(parsed) => parsed,
        // The rule id is the first word of the error text.
        Err(error) => match error.split(' ').next().unwrap_or_default() {
            "V1" => rule_panic(path, &error),
            "V2" => rule_panic(path, &error),
            "V3" => rule_panic(path, &error),
            "V4" => rule_panic(path, &error),
            "V5" => rule_panic(path, &error),
            "V6" => rule_panic(path, &error),
            "V7" => rule_panic(path, &error),
            _ => rule_panic(path, &error),
        },
    }
}
