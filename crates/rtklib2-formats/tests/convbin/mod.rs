//! The C rules of `convbin` for the observation file and for the GPS navigation file,
//! the parsers of its RINEX 2.11 observation and navigation files, the parser of its 3.04
//! navigation file for the Galileo, BeiDou and QZSS records (tasks RR-31 and RR-32), the
//! parser of its 3.04 observation file for every system (task RR-72, rules W1 to W7), and the
//! inputs and the comparison of the SPP run of `rnx2rtkp` (task RR-29, stages 2 to 4). The C source
//! is RTKLIB-EX at the reference commit (`reference/RTKLIB-EX`, commit 62d4677). A C
//! line is cited as `<path>.c:<n>`.
//!
//! The ports here are the oracle of the local tests `local_observations`,
//! `local_navigation`, `local_spp`, `local_glonass_records`, `local_galileo_records`,
//! `local_beidou_records`, `local_qzss_records` and `local_observations_304`. They
//! do not call the code under test for a rule:
//! `c_slot` does not call `sig_idx` of `src/ubx/rawx.rs`, and the file parser does not
//! use the RINEX readers of the library (the observation reader joins the types into
//! codes, so it loses which field is blank, and RR-53 is changing it).
//!
//! This module never prints anything. The types of this module derive no `Debug`, and
//! an error text names a rule id (V1 to V7 for the observation file, V1 and F2 to F5 for
//! the 2.11 navigation files, V1, F2, F3 and F6 to F8 for the 3.04 navigation file, V1 and
//! W1 to W7 for the 3.04 observation file), a
//! line number and a fixed reason, never the text of a line, so a failing local test cannot
//! leak a value of a local file.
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
//!
//! # The navigation file: what is not ported or differs
//!
//! * When the digits of a value round up to 10^n, `outnavf_n` prints n+1 digits with the
//!   old exponent (`src/rinex.c:2598-2601`), so the text, and the value that C reads
//!   back, are 10 times too small. `c_nav_text` ports this and `parse_nav_value` reads
//!   it as written. `nav_value_matches` does not model it: such a value (it needs 12
//!   leading nines for an ephemeris value) fails the check N2 or N3 loudly.
//! * The header lines of `out_time` and `out_leaps` are written only with `-ot` and `-ol`
//!   (`src/rinex.c:2673`, `src/rinex.c:2706`). Run 1 gives neither, and the parser skips
//!   every header line that is not an ION line or `END OF HEADER`.
//! * The label of an ION line follows the values and 10 blanks (`src/rinex.c:2623`), so
//!   its column is 61 only when no value has more than 4 digits. The parser finds the
//!   label by the end of the line (`parse_nav_header`).

// Each test crate uses a part of this module.
#![allow(dead_code)]

use std::collections::BTreeSet;
use std::path::Path;
use std::str::FromStr;

use rtklib2_core::Error;
use rtklib2_core::atmos::Klobuchar;
use rtklib2_core::ephemeris::Navigation;
use rtklib2_core::ephemeris::{Ephemeris, GlonassEphemeris, GroupDelay};
use rtklib2_core::obs::{CodeSelection, ObsEpoch, SatObs, SignalObs};
use rtklib2_core::sat::{Satellite, System};
use rtklib2_core::signal::Code;
use rtklib2_core::spp::{Solution, Spp, SppOptions};
use rtklib2_core::time::Time;
use rtklib2_formats::navmsg::NavEvent;
use rtklib2_formats::ubx::FrameReader;
use rtklib2_formats::ubx::rawx::{Rawx, RawxDecoder};
use rtklib2_formats::ubx::sfrbx::{Sfrbx, SfrbxDecoder};

use crate::common::{DEVIATION_BOUND, POSITION_BOUND, PosLine, TIME_BOUND, compare_pos_line};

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
    /// The number of the first events of `nav` that come from SFRBX frames before the
    /// first epoch. C decodes such a frame with `raw->time` 0 (the conversion pass starts
    /// with a new raw state, `src/convrnx.c:1370-1378`), and `decode_ubx_log` with the time
    /// of the first epoch; a system whose C path reads `raw->time` (GLONASS,
    /// `src/rcvraw.c:961`) needs a check that no event of it is among these.
    pub nav_before_first_epoch: usize,
}

impl UbxLog {
    /// The ephemerides of the satellites of one system, in log order.
    pub fn ephemerides_of(&self, system: System) -> Vec<&Ephemeris> {
        self.nav
            .iter()
            .filter_map(|event| match event {
                NavEvent::Ephemeris(eph) if eph.satellite.system() == system => Some(eph),
                _ => None,
            })
            .collect()
    }

    /// The GPS ephemerides of the log, in log order. Version 2.11 has no QZSS
    /// (`src/convrnx.c:1480`), so only GPS events pair with the records of the 2.11
    /// navigation file (the k-th event with the k-th record, D8 of the record of RR-29).
    pub fn gps_ephemerides(&self) -> Vec<&Ephemeris> {
        self.ephemerides_of(System::Gps)
    }

    /// The GLONASS ephemerides of the log, in log order. Run 1 of section 10 writes them
    /// to a file of their own, in the order of the events (`src/convrnx.c:1100-1141`),
    /// and the k-th event pairs with the k-th record of that file.
    pub fn glonass_ephemerides(&self) -> Vec<&GlonassEphemeris> {
        self.nav
            .iter()
            .filter_map(|event| match event {
                NavEvent::GlonassEphemeris(eph) => Some(eph),
                _ => None,
            })
            .collect()
    }

    /// The Galileo ephemerides of the log, in log order. Run 2 of section 10 writes every new
    /// Galileo record to the one 3.04 navigation file, in the order of the events
    /// (`src/convrnx.c:1100-1171`), and the k-th event pairs with the k-th `E` record of that
    /// file.
    pub fn galileo_ephemerides(&self) -> Vec<&Ephemeris> {
        self.ephemerides_of(System::Galileo)
    }

    /// The last Klobuchar event of the log: the 2.11 navigation file holds the last GPS
    /// ION (`decode_ionutc`, `src/rcv/ublox.c:886`; D9 of the record of RR-29).
    pub fn last_klobuchar(&self) -> Option<&Klobuchar> {
        self.nav.iter().rev().find_map(|event| match event {
            NavEvent::Klobuchar(klobuchar) => Some(klobuchar),
            _ => None,
        })
    }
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
        nav_before_first_epoch: 0,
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
                    log.nav_before_first_epoch = log.nav.len();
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

/// The `gnssId` of Galileo: `case 2: return SYS_GAL` of `ubx_sys` (`src/rcv/ublox.c:169`).
const GNSS_ID_GALILEO: u8 = 2;

/// The `gnssId` of BeiDou: `case 3: return SYS_CMP` of `ubx_sys` (`src/rcv/ublox.c:170`).
const GNSS_ID_BEIDOU: u8 = 3;

/// The `sigId` of Galileo E5a (F/NAV): `U1(p + 2) == 3` (`src/rcv/ublox.c:1225`).
const SIG_ID_GALILEO_E5A: u8 = 3;

/// The `sigId` of BeiDou B1C and B2a, which C does not decode: `U1(p + 2) == 6` and `== 8`
/// (`src/rcv/ublox.c:1231`, `1236`).
const SIG_ID_BEIDOU_B1C: u8 = 6;
const SIG_ID_BEIDOU_B2A: u8 = 8;

/// The BeiDou satellites with a PRN up to this value and from this value are GEO satellites:
/// `prn<=5||prn>=59` (`src/rcv/ublox.c:495`; the D1 test of `src/rcv/ublox.c:1068` is its
/// complement).
const BEIDOU_GEO_LAST_LOW_PRN: u8 = 5;
const BEIDOU_GEO_FIRST_HIGH_PRN: u8 = 59;

/// The least number of words that `decode_cnav` reads: `raw->len<48+off` (`src/rcv/ublox.c:1054`)
/// is a frame of 10 words.
const BEIDOU_MIN_WORDS: usize = 10;

/// The subframe id and the page number of the BeiDou UTC page: `id==5` (`src/rcv/ublox.c:1090`)
/// and `pgn != 102` (`src/rcv/ublox.c:1092`). `decode_cnav` packs each word as the 30 bits of a
/// subframe (`src/rcv/ublox.c:1059`): the id is the 3 bits at bit 15 of the first word, so bits
/// 14 to 12 of the `u32`, and the page number is the 7 bits at bit 43, which is bit 13 of the
/// second word, so bits 16 to 10 of the `u32`.
const BEIDOU_UTC_SUBFRAME_ID: u32 = 5;
const BEIDOU_UTC_PAGE: u32 = 102;
const BEIDOU_ID_SHIFT: u32 = 12;
const BEIDOU_ID_MASK: u32 = 0x7;
const BEIDOU_PAGE_SHIFT: u32 = 10;
const BEIDOU_PAGE_MASK: u32 = 0x7F;

/// The class and the id of UBX-TRK-SFRBX: `ID_TRKSFRBX 0x030F` (`src/rcv/ublox.c:96`).
const CLASS_TRK: u8 = 0x03;
const ID_TRK_SFRBX: u8 = 0x0F;

/// The frames of the log that the decoders of the library do not decode or treat differently
/// from C (the premises E0B and E0C of the local test `local_galileo_records`, B0B and B0C of
/// `local_beidou_records`, J0B of `local_qzss_records`).
pub struct SfrbxPremises {
    /// The UBX-RXM-SFRBX frames of Galileo with `sigId` 3 (F/NAV pages): C decodes them with
    /// `decode_fnav` (`src/rcv/ublox.c:1225-1228`), the library gives `Ok(None)`.
    pub fnav_pages: usize,
    /// The UBX-TRK-SFRBX frames: C decodes Galileo, BeiDou and QZSS data from them
    /// (`src/rcv/ublox.c:1266-1270`), the library has no decoder for the message.
    pub trk_sfrbx_frames: usize,
    /// The UBX-RXM-SFRBX frames of a BeiDou GEO satellite with the subframe 5 and the page
    /// 102 (the UTC page), on a signal that C decodes (not `sigId` 6 and 8), with at least 10
    /// words: C writes them 38 bytes after the end of its row of the satellite, into the row
    /// of the next satellite number (`src/rcv/ublox.c:1090-1093`), which the library does not.
    pub beidou_geo_utc_pages: usize,
}

/// Whether the frame is a BeiDou GEO UTC page of the premises.
fn is_beidou_geo_utc_page(sfrbx: &Sfrbx) -> bool {
    sfrbx.gnss_id == GNSS_ID_BEIDOU
        && (sfrbx.sv_id <= BEIDOU_GEO_LAST_LOW_PRN || sfrbx.sv_id >= BEIDOU_GEO_FIRST_HIGH_PRN)
        && sfrbx.sig_id != SIG_ID_BEIDOU_B1C
        && sfrbx.sig_id != SIG_ID_BEIDOU_B2A
        && sfrbx.words.len() >= BEIDOU_MIN_WORDS
        && (sfrbx.words[0] >> BEIDOU_ID_SHIFT) & BEIDOU_ID_MASK == BEIDOU_UTC_SUBFRAME_ID
        && (sfrbx.words[1] >> BEIDOU_PAGE_SHIFT) & BEIDOU_PAGE_MASK == BEIDOU_UTC_PAGE
}

/// Counts the frames of the premises in one pass of a `FrameReader` over the bytes of the
/// log.
pub fn sfrbx_premises(bytes: &[u8]) -> SfrbxPremises {
    let mut reader = FrameReader::new();
    reader.push(bytes);
    let mut premises = SfrbxPremises {
        fnav_pages: 0,
        trk_sfrbx_frames: 0,
        beidou_geo_utc_pages: 0,
    };
    while let Some(frame) = reader.next_frame() {
        if frame.class() == CLASS_TRK && frame.id() == ID_TRK_SFRBX {
            premises.trk_sfrbx_frames += 1;
        } else if let Some(Ok(sfrbx)) = frame.decode::<Sfrbx>() {
            if sfrbx.gnss_id == GNSS_ID_GALILEO && sfrbx.sig_id == SIG_ID_GALILEO_E5A {
                premises.fnav_pages += 1;
            }
            if is_beidou_geo_utc_page(&sfrbx) {
                premises.beidou_geo_utc_pages += 1;
            }
        }
    }
    premises
}

// ---------------------------------------------------------------------------------
// The slots of a satellite
// ---------------------------------------------------------------------------------

/// The C slot of a decoded signal: port of `sig_idx` (`src/rcv/ublox.c:284-300`), with
/// `Code::frequency_index` as `code2idx`. `None` is C -1 (the signal is dropped). Do
/// not call or copy `sig_idx` of `rawx.rs`: this port is the oracle of the test, so the
/// two ports of one C function are on purpose.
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
/// wins. Panics for a version above 299: the version 3 branch is `rinex3_slot`.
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
///    fewer than `MAXOBS` are kept. The filter of this function (version 2.11): the
///    system is in the file (`in_version_211`) and at least one header type gives a slot
///    (`rinex2_slot`). The filter of `written_epochs_304` (version 3.04): the list of the
///    system of the satellite has a type that gives a slot (`rinex3_slot`). Steps 1 to 3
///    and 5 and the `MAXOBS` stop are the same, in `written_epochs_where`;
/// 5. no satellite kept: the epoch is not written (`src/rinex.c:2505`); the flags of
///    step 3 stay.
///
/// `screent_ttol` (`src/convrnx.c:1057`) is true without `-ts`, `-te` and `-ti`
/// (`src/convrnx.c:1022-1030`), and the run uses none of them.
pub fn written_epochs(epochs: &[ObsEpoch], types: &[String]) -> (Vec<WrittenEpoch>, usize) {
    written_epochs_where(epochs, |sat| {
        let codes = slot_codes(&sat.slots);
        in_version_211(sat.satellite.system())
            && types.iter().any(|rinex_type| {
                rinex2_slot(RINEX_VERSION, sat.satellite.system(), &codes, rinex_type).is_some()
            })
    })
}

/// Steps 1 to 3 and 5 of `convobs` and the `MAXOBS` stop of step 4, with the filter of
/// step 4 given by `keeps`. The one owner of these steps (see `written_epochs`).
fn written_epochs_where(
    epochs: &[ObsEpoch],
    keeps: impl Fn(&WrittenSat) -> bool,
) -> (Vec<WrittenEpoch>, usize) {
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
            if keeps(&sat) {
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
/// The modulus of the 2-digit year of the printed time: `(int)ep[0]%100`
/// (`src/rinex.c:2514`, `src/rinex.c:2809`).
const YEAR_MODULUS: i32 = 100;

/// The year of a 2-digit year as `str2time` reads it: below 80 it is 20yy, else 19yy
/// (`src/rtkcmn.c:1610`). The one owner of this rule.
fn year_of_two_digits(two_digits: f64) -> f64 {
    two_digits
        + if two_digits < YEAR_FIRST_1900S {
            YEAR_2000
        } else {
            YEAR_1900
        }
}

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

/// Whether the field is 1 or more ASCII digits and nothing else.
fn is_digits(field: &str) -> bool {
    !field.is_empty() && field.bytes().all(|b| b.is_ascii_digit())
}

/// A field of 1 or more ASCII digits and nothing else, as a number.
fn digits(field: &str) -> Option<usize> {
    if !is_digits(field) {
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

/// Whether the month, day, hour, minute and second make a calendar time (the rule V4
/// and the rule W4). The one owner of the ranges.
fn is_calendar_time(month: f64, day: f64, hour: f64, minute: f64, second: f64) -> bool {
    (1.0..=12.0).contains(&month)
        && (1.0..=31.0).contains(&day)
        && hour < 24.0
        && minute < 60.0
        && second < 60.0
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
    if !is_calendar_time(month, day, hour, minute, second) {
        return Err(fail("V4", number, "the time is not a calendar time"));
    }
    values[0] = year_of_two_digits(year);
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

// ---------------------------------------------------------------------------------
// The GPS navigation file of version 2.11 (stage 3)
// ---------------------------------------------------------------------------------

/// The letter before the exponent of a navigation value: `NAVEXP` (`src/rinex.c:126`).
const NAV_EXPONENT_LETTER: char = 'D';
/// Digits of the exponent of a navigation value: `%+03.0f` is a sign and 2 digits
/// (`src/rinex.c:2600`).
const NAV_EXPONENT_DIGITS: usize = 2;
/// Significant digits of an ephemeris value: `outnavf` calls `outnavf_n` with 12
/// (`src/rinex.c:2605`).
pub const NAV_DIGITS: i32 = 12;
/// Significant digits of an ION value: `outnavf_n(fp,ion[i*4+j],4)` (`src/rinex.c:2621`).
pub const ION_DIGITS: i32 = 4;
/// Decimals of the second of `toc` on line 1 of a record: `%04.1f` (`src/rinex.c:2808`).
pub const TOC_DECIMALS: usize = 1;
/// A value below this absolute value is printed as 0: `fabs(value)<1E-99`
/// (`src/rinex.c:2598`).
const NAV_ZERO_BELOW: f64 = 1e-99;
/// Seconds of a week, as the literal `604800.0` of `src/rinex.c:2880`.
pub const WEEK_SECONDS: f64 = 604_800.0;
/// Lines of a GPS record of version 2.11 (`src/rinex.c:2807-2894`).
const NAV_RECORD_LINES: usize = 8;
/// Values on each line of such a record: 3 on line 1 (`src/rinex.c:2815-2817`), 4 on
/// lines 2 to 7, 2 on line 8 (`src/rinex.c:2880-2883`).
const NAV_VALUES_PER_LINE: [usize; NAV_RECORD_LINES] = [3, 4, 4, 4, 4, 4, 4, 2];
/// Values of one record: the sum of `NAV_VALUES_PER_LINE`.
pub const NAV_RECORD_VALUES: usize = 29;
const _: () = {
    let mut sum = 0;
    let mut line = 0;
    while line < NAV_RECORD_LINES {
        sum += NAV_VALUES_PER_LINE[line];
        line += 1;
    }
    assert!(sum == NAV_RECORD_VALUES);
};
/// Values on an ION line of the 2.11 header: `j<4` (`src/rinex.c:2619`).
const ION_VALUES_PER_LINE: usize = 4;
/// Blanks between the last ION value and the label: `%*s` of width 10 (`src/rinex.c:2623`).
const ION_LABEL_GAP: usize = 10;
/// The label of the alpha line and of the beta line (`src/rinex.c:2610`).
const ION_ALPHA_LABEL: &str = "ION ALPHA";
const ION_BETA_LABEL: &str = "ION BETA";
/// Column (counted from 0) where the PRN field ends: `%2d` (`src/rinex.c:2808`).
const NAV_PRN_END: usize = 2;
/// Columns (counted from 0) of the time of clock on line 1: columns 4 to 22
/// (template (f) of section 10 of `testdata/reference/commands.txt`).
const NAV_TOC_AT: usize = 3;
const NAV_TOC_END: usize = 22;
/// Fields of the time of clock: year, month, day, hour, minute, second
/// (`src/rinex.c:2808-2809`).
const NAV_TOC_FIELDS: usize = 6;
/// Blank columns that start lines 2 to 8: `sep` is 3 blanks (`src/rinex.c:2810`).
const NAV_LINE_INDENT: usize = 3;
/// The highest PRN that the 2 columns of `%2d` can hold.
const NAV_PRN_MAX: usize = 99;

/// A value of the navigation file as the text gives it: `value` is the number that C
/// reads, `exponent` is the printed exponent `E` (the value is `0.ddd * 10^E`).
#[derive(Clone, Copy)]
pub struct NavValue {
    pub value: f64,
    pub exponent: i32,
}

/// Reads one value token `[-].<digits>D<sign><2 digits>`: the letter `D` is read as `E`
/// and the text is converted to `f64`, as C `str2num` does (`src/rtkcmn.c:1576-1591`:
/// `D` or `d` becomes `E`, then `strtod`). Gives `None` for any other form.
pub fn parse_nav_value(token: &str) -> Option<NavValue> {
    let negative = token.starts_with('-');
    let unsigned = token.strip_prefix('-').unwrap_or(token);
    let (mantissa, exponent) = unsigned
        .strip_prefix('.')?
        .split_once(NAV_EXPONENT_LETTER)?;
    let sign = exponent.chars().next()?;
    let exponent_digits = exponent.get(1..)?;
    if !is_digits(mantissa)
        || !matches!(sign, '+' | '-')
        || exponent_digits.len() != NAV_EXPONENT_DIGITS
        || !is_digits(exponent_digits)
    {
        return None;
    }
    let power: i32 = exponent_digits.parse().ok()?;
    let text = format!("{}.{mantissa}E{exponent}", if negative { "-" } else { "" });
    Some(NavValue {
        value: text.parse().ok()?,
        exponent: if sign == '-' { -power } else { power },
    })
}

/// Port of `outnavf_n` (`src/rinex.c:2596-2602`): the text of `value` with `n`
/// significant digits. `e` is 0 when `|value| < 1e-99`, else `floor(log10(|value|)+1)`.
/// The digits are `|value| / 10^(e-n)` with 0 decimals and at least `n` digits
/// (`%0*.0f`); when they round up to 10^n the text has `n+1` digits. The text is a blank,
/// the sign (`-` or a blank), `.`, the digits, `D` and `e` as `%+03.0f`. `powf` is C `pow`
/// and `{:.0}` is `%.0f`; both round an exact half to even in a tie that no test uses.
pub fn c_nav_text(value: f64, n: i32) -> String {
    let magnitude = value.abs();
    let e = if magnitude < NAV_ZERO_BELOW {
        0.0
    } else {
        (magnitude.log10() + 1.0).floor()
    };
    let digits = magnitude / 10f64.powf(e - f64::from(n));
    let sign = if value < 0.0 { '-' } else { ' ' };
    let width = usize::try_from(n).unwrap_or_default();
    format!(" {sign}.{digits:0width$.0}{NAV_EXPONENT_LETTER}{e:+03.0}")
}

/// Port of the transmission time of `outrnxnavb` for GPS (`src/rinex.c:2874-2880`): the
/// time of week of `ttr` plus (the week of `ttr` minus `week`) times 604800.
pub fn ttr_value(ttr: Time, week: i32) -> f64 {
    let (ttr_week, tow) = ttr.to_gps_week();
    tow + f64::from(ttr_week - week) * WEEK_SECONDS
}

/// The weeks from the GPS origin (1980-01-06) to the BeiDou origin (2006-01-01): 9492 days of
/// 7 per week (C: `gpst0` and `bdt0`, `src/rtkcmn.c:167`, `169`). Both origins are a Sunday
/// 00:00, so the time of week is the same in both counts.
const BDT_ORIGIN_GPS_WEEK: i32 = 1356;

/// BDT is this many seconds behind GPS time (C: `gpst2bdt`, `src/rtkcmn.c:1948-1951`).
const BDT_BEHIND_GPS_S: f64 = 14.0;

/// Port of the transmission time of `outrnxnavb` for BeiDou (`src/rinex.c:2878-2880`): of
/// `ttr` in BDT (`gpst2bdt`) take the BDT week and the time of week (`time2bdt`,
/// `src/rtkcmn.c:1747-1755`); the value is the time of week plus (that week minus `week`)
/// times 604800, the formula of `ttr_value` (one formula in C, `src/rinex.c:2880`). The BDT
/// week is the GPS week of the BDT time minus the 1356 weeks between the origins, and the time
/// of week is the same in both counts, so the BDT week of the record is shifted by 1356 weeks.
pub fn bdt_ttr_value(ttr: Time, week: i32) -> f64 {
    ttr_value(ttr - BDT_BEHIND_GPS_S, week + BDT_ORIGIN_GPS_WEEK)
}

/// The `fit` of a QZSS record as the 3.04 file prints it: 1 when `fit` is above 2, else 0
/// (`src/rinex.c:2886`).
pub fn qzss_fit_value(fit: f64) -> f64 {
    if fit > QZSS_FIT_PRINT_ABOVE_H {
        1.0
    } else {
        0.0
    }
}

/// The `fit` above which the file prints 1 for QZSS (`src/rinex.c:2886`).
const QZSS_FIT_PRINT_ABOVE_H: f64 = 2.0;

/// The last SISA index of each range of `sisa_value` (`src/rinex.c:219-222`), and the value of
/// the first index of the range and the step of the range (m): 0 to 49 in steps of 0.01 m, 50
/// to 74 from 0.5 m in steps of 0.02 m, 75 to 99 from 1 m in steps of 0.04 m, 100 to 125 from
/// 2 m in steps of 0.16 m; the rest (126 to 254 spare, 255 no prediction) is -1.0.
const SISA_LAST: [u8; 4] = [49, 74, 99, 125];
const SISA_FIRST_INDEX: [f64; 4] = [0.0, 50.0, 75.0, 100.0];
const SISA_FIRST_VALUE: [f64; 4] = [0.0, 0.5, 1.0, 2.0];
const SISA_STEP: [f64; 4] = [0.01, 0.02, 0.04, 0.16];
/// The value of an index that has no SISA value: `-1.0` (`src/rinex.c:223`).
const SISA_UNKNOWN: f64 = -1.0;

/// Port of `sisa_value` (`src/rinex.c:216-224`): the SISA index of the record as the 3.04
/// file prints it. It does not call the library (the local check compares the library with
/// C), and it holds the same expression as C in each range, so the doubles are equal.
pub fn sisa_value(sisa: u8) -> f64 {
    for range in 0..SISA_LAST.len() {
        if sisa <= SISA_LAST[range] {
            let index = f64::from(sisa);
            return if range == 0 {
                index * SISA_STEP[range]
            } else {
                SISA_FIRST_VALUE[range] + (index - SISA_FIRST_INDEX[range]) * SISA_STEP[range]
            };
        }
    }
    SISA_UNKNOWN
}

/// Whether the decoded value `x` meets the number rule for a printed value `p` with
/// `digits` significant digits: `|x - p| <= 0.51 * 10^(E-digits)`, where `E` is the
/// printed exponent (D9 of the record of RR-29 and 19147 of RR-13: the last printed
/// digit has the size `10^(E-digits)`).
///
/// A printed zero is the exception (decision of the coordinator, 2026-12-06, which adds
/// a check to D9). C prints zero digits only when the value is below 1e-99 in size
/// (`src/rinex.c:2598`); for any larger value the first digit is not 0. A printed zero
/// has the exponent 0, so the bound above would be 0.51e-12 (or 0.51e-4 for an ION
/// value), wider than the whole range of `af2` or of an ION alpha value, and every small
/// value would pass. So for a printed zero the decoded value must be below 1e-99 in
/// size.
pub fn nav_value_matches(x: f64, p: &NavValue, digits: i32) -> bool {
    if p.value == 0.0 {
        return x.abs() < NAV_ZERO_BELOW;
    }
    (x - p.value).abs() <= PRINT_BOUND_FACTOR * 10f64.powi(p.exponent - digits)
}

/// One record of a navigation file. GPS: 29 values (template (f)), `prn` the PRN, `toc`
/// the time of clock. GLONASS: 15 values (template (g)), `prn` the slot, `toc` the time of
/// ephemeris in UTC (`src/rinex.c:2953-2958`). Galileo of the 3.04 file: 29 values (template
/// (h): f0 f1 f2, iode, crs, deln, M0, cuc, e, cus, sqrt(A), toes, cic, OMG0, cis, i0, crc, omg,
/// OMGd, idot, code, week, 0, the SISA in m, svh, BGD E5a/E1, BGD E5b/E1, the transmission time,
/// 0; `src/rinex.c:2815-2893`), `prn` the PRN, `toc` the time of clock in GPS time. BeiDou and
/// QZSS of the 3.04 file: 29 values in the same positions (template (h)); BeiDou has the flag
/// position 0, the URA, svh, TGD1, TGD2, the transmission time in BDT and the AODC
/// (`src/rinex.c:2847-2889`), `toc` in BDT (`src/rinex.c:2797`); QZSS has the flag, the URA, svh,
/// TGD, the IODC, the transmission time and 1 or 0 for `fit`; `prn` is the number in the code
/// (`C%02d` and `J%02d` count from 1, `src/rinex.c:196-197`).
pub struct RecordText {
    pub prn: u8,
    /// Year (4 digits), month, day, hour, minute, second of the time on line 1 (`toc` of
    /// GPS, Galileo and QZSS in GPS time, of BeiDou in BDT, the time of ephemeris in UTC for
    /// GLONASS).
    pub toc: [f64; 6],
    /// The values in the order of template (f) or (h) (29 values) or (g) (15 values).
    pub values: Vec<NavValue>,
}

/// The parsed 2.11 GPS navigation file.
pub struct NavText {
    /// Lines `ION ALPHA` and `ION BETA` of the header (N09 of the record).
    pub ion_alpha_lines: usize,
    pub ion_beta_lines: usize,
    /// The values of these lines: alpha 0 to 3, then beta 0 to 3.
    pub ion: Vec<NavValue>,
    /// The whole records of 8 lines.
    pub records: Vec<RecordText>,
    /// The body lines after the whole records: the number of body lines modulo 8, as the
    /// record script counts N06.
    pub lines_left: usize,
}

/// The values of a text line, split at blanks. There must be `count` of them and each
/// must be a navigation value. The error is the rule, the line number and one of the two
/// fixed reasons: `reasons[0]` for the count, `reasons[1]` for a value.
fn parse_nav_tokens(
    text: &str,
    count: usize,
    rule: &str,
    number: usize,
    reasons: [&str; 2],
) -> Result<Vec<NavValue>, String> {
    let tokens: Vec<&str> = text.split_whitespace().collect();
    if tokens.len() != count {
        return Err(fail(rule, number, reasons[0]));
    }
    tokens
        .into_iter()
        .map(|token| parse_nav_value(token).ok_or_else(|| fail(rule, number, reasons[1])))
        .collect()
}

/// Rule F2 and F3: the header. Returns the alpha values, the beta values, the numbers of
/// the two kinds of lines and the index of the first line after the header.
///
/// An ION line is 2 blanks, the 4 values, 10 blanks and the label (`src/rinex.c:2618-2623`,
/// template (e)). So the label is found by the end of the line, and the 4 values are
/// what stands before the 10 blanks, split at blanks. The label starts at column 61 only
/// when no value has more than 4 digits. A GPS value never has 5: the 8-bit raw value
/// times 2^-30, 2^-27, 2^-24, 2^11, 2^14 or 2^16 (`src/rcvraw.c:1225-1232`) never has 4
/// leading digits that round up to 10^4 (the reviewer of RR-29 checked every raw value).
/// If one did, the line would still parse, the value would be 10 times too small (see
/// the module doc), and the check N3 would fail at that value.
fn parse_nav_header(lines: &[&str]) -> Result<NavHeader, String> {
    let mut header = NavHeader {
        alpha: Vec::new(),
        beta: Vec::new(),
        alpha_lines: 0,
        beta_lines: 0,
        end: 0,
    };
    for (index, line) in lines.iter().enumerate() {
        let number = index + 1;
        if line
            .get(LABEL_AT..)
            .is_some_and(|label| label.starts_with("END OF HEADER"))
        {
            header.end = index + 1;
            return Ok(header);
        }
        let trimmed = line.trim_end();
        let (body, is_alpha) = if let Some(body) = trimmed.strip_suffix(ION_ALPHA_LABEL) {
            (body, true)
        } else if let Some(body) = trimmed.strip_suffix(ION_BETA_LABEL) {
            (body, false)
        } else {
            continue;
        };
        // Exactly the 10 blanks of `%*s` before the label (`src/rinex.c:2623`).
        if body.trim_end().len() + ION_LABEL_GAP != body.len() {
            return Err(fail("F2", number, "an ION label does not follow 10 blanks"));
        }
        let values = parse_nav_tokens(
            body,
            ION_VALUES_PER_LINE,
            "F2",
            number,
            [
                "an ION line does not hold 4 values",
                "an ION value does not parse",
            ],
        )?;
        if is_alpha {
            header.alpha_lines += 1;
            header.alpha.extend(values);
        } else {
            header.beta_lines += 1;
            header.beta.extend(values);
        }
    }
    Err(fail("F3", lines.len(), "no END OF HEADER"))
}

/// What the header of a navigation file gives.
struct NavHeader {
    alpha: Vec<NavValue>,
    beta: Vec<NavValue>,
    alpha_lines: usize,
    beta_lines: usize,
    end: usize,
}

/// Rule F4: line 1 of a record (template (f), `src/rinex.c:2808-2809`): the PRN in
/// columns 1 and 2, a blank, the time of clock in columns 4 to 22 split at blanks (a year
/// below 80 is 20yy, `src/rtkcmn.c:1610`), then 3 values.
fn parse_record_line_1(
    line: &str,
    number: usize,
    value_count: usize,
) -> Result<RecordText, String> {
    if line.len() <= NAV_TOC_END {
        return Err(fail("F4", number, "the first line is short"));
    }
    let prn = padded_count(&line[..NAV_PRN_END])
        .filter(|prn| (1..=NAV_PRN_MAX).contains(prn))
        .and_then(|prn| u8::try_from(prn).ok());
    let Some(prn) = prn else {
        return Err(fail("F4", number, "the PRN is not a number from 1 to 99"));
    };
    if line.as_bytes()[NAV_PRN_END] != b' ' {
        return Err(fail("F4", number, "the column after the PRN is not blank"));
    }
    let fields: Vec<&str> = line[NAV_TOC_AT..NAV_TOC_END].split_whitespace().collect();
    if fields.len() != NAV_TOC_FIELDS {
        return Err(fail("F4", number, "the time of clock has not 6 fields"));
    }
    let mut toc = [0.0; NAV_TOC_FIELDS];
    for (value, field) in toc.iter_mut().zip(&fields[..NAV_TOC_FIELDS - 1]) {
        let number_field = digits(field).filter(|_| field.len() == EPOCH_PAIR_WIDTH);
        let Some(parsed) = number_field else {
            return Err(fail("F4", number, "a time field is not 2 digits"));
        };
        *value = parsed as f64;
    }
    // The second, `%04.1f`: `dd.d`.
    let second = fields[NAV_TOC_FIELDS - 1];
    let second_ok = second.split_once('.').is_some_and(|(whole, fraction)| {
        whole.len() == EPOCH_PAIR_WIDTH
            && fraction.len() == TOC_DECIMALS
            && is_digits(whole)
            && is_digits(fraction)
    });
    if !second_ok {
        return Err(fail("F4", number, "the second is not dd.d"));
    }
    toc[NAV_TOC_FIELDS - 1] = second.parse().unwrap_or_default();
    toc[0] = year_of_two_digits(toc[0]);
    let values = parse_nav_tokens(
        &line[NAV_TOC_END..],
        value_count,
        "F4",
        number,
        [
            "line 1 does not hold 3 values",
            "a value of line 1 does not parse",
        ],
    )?;
    Ok(RecordText { prn, toc, values })
}

/// The fixed texts of a value line of a navigation record: the reason for each of the three
/// checks (the indent, the number of values, a value that does not parse). The rule id comes
/// with them.
struct ValueLineRule {
    rule: &'static str,
    reasons: [&'static str; 3],
}

/// Rule F5: the value lines of a record of version 2.11 (template (f) and (g)).
const VALUE_LINE_211: ValueLineRule = ValueLineRule {
    rule: "F5",
    reasons: [
        "a value line does not start with 3 blanks",
        "a value line has another number of values",
        "a value does not parse",
    ],
};

/// Rule F8: the value lines of a record of version 3.04 (template (h)).
const VALUE_LINE_304: ValueLineRule = ValueLineRule {
    rule: "F8",
    reasons: [
        "a value line does not start with 4 blanks",
        "a value line has another number of values",
        "a value does not parse",
    ],
};

/// A value line of a record (lines 2 to 8, or 2 to 4 for GLONASS): `indent` blanks, then
/// `count` values. The one owner of this check for every version: the indent, the rule id
/// and the reason texts are data (`rule`).
fn parse_record_line(
    line: &str,
    number: usize,
    count: usize,
    indent: usize,
    rule: &ValueLineRule,
) -> Result<Vec<NavValue>, String> {
    if line.len() < indent || !line[..indent].bytes().all(|b| b == b' ') {
        return Err(fail(rule.rule, number, rule.reasons[0]));
    }
    parse_nav_tokens(
        &line[indent..],
        count,
        rule.rule,
        number,
        [rule.reasons[1], rule.reasons[2]],
    )
}

/// Parses a RINEX 2.11 GPS navigation file as convbin writes it (templates (e) and (f)
/// of section 10 of `testdata/reference/commands.txt`; `src/rinex.c:2596-2625` and
/// `src/rinex.c:2807-2894`).
///
/// * V1 bytes and line ends (as for the observation file);
/// * F2 an ION line of the header; F3 the end of the header;
/// * F4 line 1 of a record; F5 lines 2 to 8 of a record.
///
/// After `END OF HEADER` only whole records of 8 lines are read; `lines_left` is the
/// number of the other lines. The error text starts with the rule id and names the line
/// number.
pub fn parse_nav_211(text: &str) -> Result<NavText, String> {
    let lines = split_lines(text)?;
    let header = parse_nav_header(&lines)?;
    let (records, lines_left) = parse_nav_records(&lines, header.end, &NAV_VALUES_PER_LINE)?;
    let mut ion = header.alpha;
    ion.extend(header.beta);
    Ok(NavText {
        ion_alpha_lines: header.alpha_lines,
        ion_beta_lines: header.beta_lines,
        ion,
        records,
        lines_left,
    })
}

/// Rules F4 and F5: the whole records of the body of a navigation file. A record has one
/// line for each entry of `values_per_line` (3 values on line 1, a PRN and a time of
/// clock before them). Returns the records and the number of body lines after the whole
/// records. `header_end` is the index of the first body line; the error text names the
/// line number.
fn parse_nav_records(
    lines: &[&str],
    header_end: usize,
    values_per_line: &[usize],
) -> Result<(Vec<RecordText>, usize), String> {
    let body = &lines[header_end..];
    let record_lines = values_per_line.len();
    let mut records = Vec::new();
    for (record_index, record) in body.chunks_exact(record_lines).enumerate() {
        let first_number = header_end + record_index * record_lines + 1;
        let mut parsed = parse_record_line_1(record[0], first_number, values_per_line[0])?;
        for (offset, line) in record.iter().enumerate().skip(1) {
            let values = parse_record_line(
                line,
                first_number + offset,
                values_per_line[offset],
                NAV_LINE_INDENT,
                &VALUE_LINE_211,
            )?;
            parsed.values.extend(values);
        }
        records.push(parsed);
    }
    Ok((records, body.len() % record_lines))
}

// ---------------------------------------------------------------------------------
// The GLONASS navigation file of version 2.11 (task RR-30)
// ---------------------------------------------------------------------------------

/// Lines of a GLONASS record of version 2.11: line 1 and three lines of values
/// (`src/rinex.c:2967-2987`; the fourth line of version 3.05 is not written for 2.11,
/// `src/rinex.c:2989`).
const GNAV_RECORD_LINES: usize = 4;
/// Values on each line of such a record: 3 on line 1 (`-taun`, `gamn`, `tof`,
/// `src/rinex.c:2967-2969`) and 4 on lines 2 to 4 (`src/rinex.c:2972-2987`).
const GNAV_VALUES_PER_LINE: [usize; GNAV_RECORD_LINES] = [3, 4, 4, 4];
/// Values of one such record.
pub const GNAV_RECORD_VALUES: usize = 15;
const _: () = {
    let mut sum = 0;
    let mut line = 0;
    while line < GNAV_RECORD_LINES {
        sum += GNAV_VALUES_PER_LINE[line];
        line += 1;
    }
    assert!(sum == GNAV_RECORD_VALUES);
};
/// Seconds of a day, the literal `86400.0` of `src/rinex.c:2951`.
pub const DAY_SECONDS: f64 = 86400.0;

/// The parsed 2.11 GLONASS navigation file.
pub struct GnavText {
    /// The whole records of 4 lines. `RecordText::toc` holds the time of ephemeris in
    /// UTC (`src/rinex.c:2953-2958`), `prn` the slot, `values` the 15 values in the order
    /// of template (g): `-taun`, `gamn`, `tof`; position, velocity and acceleration of x
    /// and `svh & 1`; the same of y and `frq`; the same of z and `age`.
    pub records: Vec<RecordText>,
    /// The body lines after the whole records: the number of body lines modulo 4.
    pub lines_left: usize,
}

/// The value of `tof` on line 1 of a version 2 record: the time of day in UTC
/// (`src/rinex.c:2950-2951`: `time2gpst(gpst2utc(geph->tof),NULL)`, then `fmod` of 86400).
pub fn gnav_tof_value(tof: Time) -> f64 {
    tof.gps_to_utc().to_gps_week().1 % DAY_SECONDS
}

/// Parses a RINEX 2.11 GLONASS navigation file as convbin writes it (template (g) of
/// section 10 of `testdata/reference/commands.txt`; `src/rinex.c:2903-2931` and
/// `src/rinex.c:2939-2987`), with the rules V1 and F2 to F5 of `parse_nav_211` (F2 is an ION
/// line, which this file does not have). The file has no ION line, and the parser takes no
/// other header line into account.
pub fn parse_gnav_211(text: &str) -> Result<GnavText, String> {
    let lines = split_lines(text)?;
    let header = parse_nav_header(&lines)?;
    let (records, lines_left) = parse_nav_records(&lines, header.end, &GNAV_VALUES_PER_LINE)?;
    Ok(GnavText {
        records,
        lines_left,
    })
}

// ---------------------------------------------------------------------------------
// The 3.04 navigation file (task RR-31)
// ---------------------------------------------------------------------------------

/// The first letters of a record of the 3.04 file: `sat2code` writes G, R, E, S, J, C and I
/// (`src/rinex.c:188-202`). The order is the one of the counts of the record file.
pub const NAV_304_LETTERS: [char; 7] = ['G', 'R', 'E', 'S', 'J', 'C', 'I'];
/// The letters of a Galileo, a QZSS and a BeiDou record (`src/rinex.c:194`, `196`, `197`).
const GALILEO_LETTER: char = 'E';
const QZSS_LETTER: char = 'J';
const BEIDOU_LETTER: char = 'C';
/// The number that `sat2code` subtracts from a QZSS PRN, plus one: `prn-MINPRNQZS+1`
/// (`src/rinex.c:196`) with `MINPRNQZS` 193 (`src/rtklib.h:195`), so the PRN is the number of the
/// code plus 192.
pub const QZSS_RINEX_PRN_OFFSET: u8 = 192;
/// Lines of a record of E, C or J in the 3.04 file: the same as a GPS record of version 2.11,
/// with the 4 blanks of `sep` in place of 3 (`src/rinex.c:2799-2894`, template (h): one writer
/// for GPS, Galileo, QZSS and BeiDou).
const RECORD_LINES_304: usize = NAV_RECORD_LINES;
/// Blank columns that start lines 2 to 8 of a 3.04 record: `sep` is 4 blanks
/// (`src/rinex.c:2805`).
const NAV_304_LINE_INDENT: usize = 4;
/// Columns (counted from 0) of the code `%-3s` and of the PRN in it (`src/rinex.c:2803`).
const NAV_304_PRN_AT: usize = 1;
const NAV_304_CODE_END: usize = 3;
/// Columns (counted from 0) of the time of clock on line 1: columns 5 to 23 (template (h)).
const NAV_304_TOC_AT: usize = 4;
const NAV_304_TOC_END: usize = 23;
/// Width of the year `%04.0f` (`src/rinex.c:2803`).
const NAV_304_YEAR_WIDTH: usize = 4;
/// Decimals of the second of the time of clock on line 1: `%02.0f` (`src/rinex.c:2803`). The
/// 2.11 line has one (`TOC_DECIMALS`).
pub const NAV_304_SECOND_DECIMALS: usize = 0;

/// The parsed 3.04 navigation file: only what the checks of Galileo, BeiDou and QZSS need.
pub struct Nav304Text {
    /// The first letter of every record, in file order (G R E S J C I).
    pub letters: Vec<char>,
    /// The `E` records, in file order, with their 29 values (template (h)).
    pub galileo: Vec<RecordText>,
    /// The `C` records (BeiDou), in file order, with their 29 values (template (h)).
    pub beidou: Vec<RecordText>,
    /// The `J` records (QZSS), in file order, with their 29 values (template (h)).
    pub qzss: Vec<RecordText>,
}

/// Rule F7: line 1 of a record of E, C or J (template (h), `src/rinex.c:2803-2804`): the
/// code (the letter is checked by the caller) and a PRN of 2 digits in columns 1 to 3, a blank,
/// the time of clock in columns 5 to 23 split at blanks (the year of 4 digits, then 5 fields of
/// 2 digits; `%04.0f` and `%02.0f` have no decimals), then 3 values.
fn parse_line_1_304(line: &str, number: usize) -> Result<RecordText, String> {
    if line.len() <= NAV_304_TOC_END {
        return Err(fail("F7", number, "the first line is short"));
    }
    let prn_text = &line[NAV_304_PRN_AT..NAV_304_CODE_END];
    let prn = digits(prn_text)
        .filter(|prn| (1..=NAV_PRN_MAX).contains(prn))
        .and_then(|prn| u8::try_from(prn).ok());
    let Some(prn) = prn else {
        return Err(fail("F7", number, "the PRN is not 2 digits from 1 to 99"));
    };
    if line.as_bytes()[NAV_304_CODE_END] != b' ' {
        return Err(fail("F7", number, "the column after the code is not blank"));
    }
    let fields: Vec<&str> = line[NAV_304_TOC_AT..NAV_304_TOC_END]
        .split_whitespace()
        .collect();
    if fields.len() != NAV_TOC_FIELDS {
        return Err(fail("F7", number, "the time of clock has not 6 fields"));
    }
    let mut toc = [0.0; NAV_TOC_FIELDS];
    for (index, (value, field)) in toc.iter_mut().zip(&fields).enumerate() {
        let (width, reason) = match index {
            0 => (NAV_304_YEAR_WIDTH, "the year is not 4 digits"),
            i if i + 1 == NAV_TOC_FIELDS => (EPOCH_PAIR_WIDTH, "the second is not 2 digits"),
            _ => (EPOCH_PAIR_WIDTH, "a time field is not 2 digits"),
        };
        let parsed = digits(field).filter(|_| field.len() == width);
        let Some(parsed) = parsed else {
            return Err(fail("F7", number, reason));
        };
        *value = parsed as f64;
    }
    let values = parse_nav_tokens(
        &line[NAV_304_TOC_END..],
        NAV_VALUES_PER_LINE[0],
        "F7",
        number,
        [
            "line 1 does not hold 3 values",
            "a value of line 1 does not parse",
        ],
    )?;
    Ok(RecordText { prn, toc, values })
}

/// Rules F6 to F8: the body of a 3.04 navigation file. A line that starts with a blank
/// continues the record above it; any other line starts a record with its first letter, one
/// of G R E S J C I (F6). An `E`, `C` or `J` record must have 8 lines (F6) and is parsed (F7
/// line 1, F8 the value lines); the records of the other letters are only counted.
/// `header_end` is the index of the first body line.
fn parse_nav_304_body(lines: &[&str], header_end: usize) -> Result<Nav304Text, String> {
    let body = &lines[header_end..];
    let mut parsed = Nav304Text {
        letters: Vec::new(),
        galileo: Vec::new(),
        beidou: Vec::new(),
        qzss: Vec::new(),
    };
    let mut start = 0;
    while start < body.len() {
        let number = header_end + start + 1;
        let first = body[start].chars().next();
        let Some(letter) = first.filter(|letter| NAV_304_LETTERS.contains(letter)) else {
            let reason = if first == Some(' ') {
                "a record starts with a blank line"
            } else {
                "the first letter of a record is not G R E S J C I"
            };
            return Err(fail("F6", number, reason));
        };
        let mut end = start + 1;
        while end < body.len() && body[end].starts_with(' ') {
            end += 1;
        }
        parsed.letters.push(letter);
        // The list of the parsed records of the letter and the text of rule F6.
        let target = match letter {
            GALILEO_LETTER => Some((&mut parsed.galileo, "an E record has not 8 lines")),
            BEIDOU_LETTER => Some((&mut parsed.beidou, "a C record has not 8 lines")),
            QZSS_LETTER => Some((&mut parsed.qzss, "a J record has not 8 lines")),
            _ => None,
        };
        if let Some((list, reason)) = target {
            if end - start != RECORD_LINES_304 {
                return Err(fail("F6", number, reason));
            }
            let mut record = parse_line_1_304(body[start], number)?;
            for offset in 1..RECORD_LINES_304 {
                let values = parse_record_line(
                    body[start + offset],
                    number + offset,
                    NAV_VALUES_PER_LINE[offset],
                    NAV_304_LINE_INDENT,
                    &VALUE_LINE_304,
                )?;
                record.values.extend(values);
            }
            list.push(record);
        }
        start = end;
    }
    Ok(parsed)
}

/// Parses a RINEX 3.04 navigation file as convbin writes it (template (h) of section 10 of
/// `testdata/reference/commands.txt`; `src/rinex.c:2799-2894`), for the Galileo, BeiDou and QZSS
/// records:
///
/// * V1 bytes and line ends; F2 an ION line of the 2.11 kind in the header (the 3.04 file
///   has none); F3 the end of the header;
/// * F6 the structure of the body (the first letter of a record, 8 lines for an `E`, a `C`
///   and a `J` record); F7 line 1 of such a record; F8 the value lines of such a record.
///
/// The error text starts with the rule id and names the line number.
pub fn parse_nav_304(text: &str) -> Result<Nav304Text, String> {
    let lines = split_lines(text)?;
    let header = parse_nav_header(&lines)?;
    parse_nav_304_body(&lines, header.end)
}

// ---------------------------------------------------------------------------------
// Reading a local file
// ---------------------------------------------------------------------------------

/// Reads the bytes of a file. Panics with the path on an error. `#[track_caller]` gives
/// the location of the caller, so each reader has its own line.
#[track_caller]
fn read_bytes(path: &Path, what: &str) -> Vec<u8> {
    match std::fs::read(path) {
        Ok(bytes) => bytes,
        Err(error) => panic!("cannot read {what} {}: {error}", path.display()),
    }
}

/// The text of the bytes. Panics when they are not ASCII (rule V1).
#[track_caller]
fn ascii_text(bytes: Vec<u8>, path: &Path, what: &str) -> String {
    match String::from_utf8(bytes) {
        Ok(text) => text,
        Err(_) => panic!("{what} {}: V1 the bytes are not ASCII", path.display()),
    }
}

/// Panics with the path and the error text. Each caller line is its own location, so
/// the location that the hook of a local test prints names the rule.
#[track_caller]
fn rule_panic(what: &str, path: &Path, error: &str) -> ! {
    panic!("{what} {}: {error}", path.display())
}

/// Reads and parses a 2.11 observation file. Panics with a text that names the path
/// and the error text. Each rule id (V1 to V7) panics on a line of its own below, and a
/// read error and a byte error have lines of their own, so the location names the cause.
pub fn read_obs_211(path: &Path) -> ObsText {
    let bytes = read_bytes(path, "observation file");
    let text = ascii_text(bytes, path, "observation file");
    match parse_obs_211(&text) {
        Ok(parsed) => parsed,
        // The rule id is the first word of the error text.
        Err(error) => match error.split(' ').next().unwrap_or_default() {
            "V1" => rule_panic("observation file", path, &error),
            "V2" => rule_panic("observation file", path, &error),
            "V3" => rule_panic("observation file", path, &error),
            "V4" => rule_panic("observation file", path, &error),
            "V5" => rule_panic("observation file", path, &error),
            "V6" => rule_panic("observation file", path, &error),
            "V7" => rule_panic("observation file", path, &error),
            _ => rule_panic("observation file", path, &error),
        },
    }
}

/// Reads and parses a 2.11 GPS navigation file. Panics as `read_obs_211` does, with the
/// rule ids V1 and F2 to F5 on lines of their own.
pub fn read_nav_211(path: &Path) -> NavText {
    let bytes = read_bytes(path, "navigation file");
    let text = ascii_text(bytes, path, "navigation file");
    match parse_nav_211(&text) {
        Ok(parsed) => parsed,
        // The rule id is the first word of the error text.
        Err(error) => match error.split(' ').next().unwrap_or_default() {
            "V1" => rule_panic("navigation file", path, &error),
            "F2" => rule_panic("navigation file", path, &error),
            "F3" => rule_panic("navigation file", path, &error),
            "F4" => rule_panic("navigation file", path, &error),
            "F5" => rule_panic("navigation file", path, &error),
            _ => rule_panic("navigation file", path, &error),
        },
    }
}

/// Reads and parses a 2.11 GLONASS navigation file. Panics as `read_nav_211` does, with
/// the rule ids V1 and F2 to F5 on lines of their own.
pub fn read_gnav_211(path: &Path) -> GnavText {
    let bytes = read_bytes(path, "GLONASS navigation file");
    let text = ascii_text(bytes, path, "GLONASS navigation file");
    match parse_gnav_211(&text) {
        Ok(parsed) => parsed,
        // The rule id is the first word of the error text.
        Err(error) => match error.split(' ').next().unwrap_or_default() {
            "V1" => rule_panic("GLONASS navigation file", path, &error),
            "F2" => rule_panic("GLONASS navigation file", path, &error),
            "F3" => rule_panic("GLONASS navigation file", path, &error),
            "F4" => rule_panic("GLONASS navigation file", path, &error),
            "F5" => rule_panic("GLONASS navigation file", path, &error),
            _ => rule_panic("GLONASS navigation file", path, &error),
        },
    }
}

/// Reads and parses a 3.04 navigation file. Panics as `read_nav_211` does, with the rule ids
/// V1, F2, F3 and F6 to F8 on lines of their own.
pub fn read_nav_304(path: &Path) -> Nav304Text {
    let bytes = read_bytes(path, "3.04 navigation file");
    let text = ascii_text(bytes, path, "3.04 navigation file");
    match parse_nav_304(&text) {
        Ok(parsed) => parsed,
        // The rule id is the first word of the error text.
        Err(error) => match error.split(' ').next().unwrap_or_default() {
            "V1" => rule_panic("3.04 navigation file", path, &error),
            "F2" => rule_panic("3.04 navigation file", path, &error),
            "F3" => rule_panic("3.04 navigation file", path, &error),
            "F6" => rule_panic("3.04 navigation file", path, &error),
            "F7" => rule_panic("3.04 navigation file", path, &error),
            "F8" => rule_panic("3.04 navigation file", path, &error),
            _ => rule_panic("3.04 navigation file", path, &error),
        },
    }
}

// ---------------------------------------------------------------------------------
// The inputs of the SPP run (stage 4)
// ---------------------------------------------------------------------------------

/// The modulus of the printed value: `fmod(obs,1e9)` (`src/rinex.c:2363`).
pub const OBS_MODULUS: f64 = 1e9;

/// The tolerance of the time difference inside one epoch of `rnx2rtkp` in s: `DTTOL`
/// (`src/rtklib.h:260`; the build of section 2 has no `-DOBS_100HZ`, `src/rtklib.h:257`).
/// `nextobsf` keeps a record with a difference of at most `DTTOL` in the epoch
/// (`src/postpos.c:202`).
pub const DTTOL: f64 = 0.025;

/// Seconds of a minute, for the whole seconds of a time.
const SECS_PER_MIN: i64 = 60;
/// The number of Q values of a solution: `SOLQ_FIX` (1) to `SOLQ_DR` (7), `MAXSOLQ`
/// (`src/rtklib.h:409-416`): the length of `SppCounts::per_q`.
pub const Q_VALUES: usize = 7;

/// A calendar time as a file prints it and C reads it back: the seconds with `decimals`
/// decimals (`%010.7f`, `src/rinex.c:2513`, or `%04.1f`, `src/rinex.c:2808`), the year
/// as `(int)ep[0]%100` (`src/rinex.c:2514`, `src/rinex.c:2809`), then `str2time`
/// (`src/rtkcmn.c:1600-1613`). `None` when the text or the calendar gives no time.
fn read_back_calendar(calendar: [f64; 6], decimals: usize) -> Option<Time> {
    let seconds: f64 = format!("{:.*}", decimals, calendar[5]).parse().ok()?;
    let year = year_of_two_digits(f64::from(calendar[0] as i32 % YEAR_MODULUS));
    Time::from_calendar([
        year,
        calendar[1],
        calendar[2],
        calendar[3],
        calendar[4],
        seconds,
    ])
    .ok()
}

/// The value that C reads back from the printed `value` with `n` significant digits:
/// `c_nav_text`, then `parse_nav_value`. For a finite value below 1e99 in size the text
/// always parses (every decoded GPS value is far inside this). For a larger value (the
/// exponent then has 3 digits) and for a value that is not finite the text does not
/// parse and the result is NaN; a record that an epoch selects then fails an SPP rule.
pub fn c_round_nav(value: f64, n: i32) -> f64 {
    parse_nav_value(c_nav_text(value, n).trim()).map_or(f64::NAN, |parsed| parsed.value)
}

/// The time of an epoch as the 2.11 observation file prints it and C reads it back:
/// `time2epoch_n` with 7 decimals (`src/rtkcmn.c:1660-1665`: when `1.0-t.sec` is below
/// `0.5/pow(10.0,n)` the time moves to the next whole second, `src/rtkcmn.c:1663`), the
/// seconds as `%010.7f` (`src/rinex.c:2513`), then `str2time` (`src/rtkcmn.c:1600-1613`).
/// `None` when the calendar does not give a time.
pub fn round_epoch_time(t: Time) -> Option<Time> {
    let mut calendar = t.to_calendar();
    let decimals = i32::try_from(SECOND_DECIMALS).ok()?;
    if 1.0 - t.frac() < 0.5 / 10f64.powi(decimals) {
        calendar[5] = t.secs().rem_euclid(SECS_PER_MIN) as f64 + 1.0;
    }
    read_back_calendar(calendar, SECOND_DECIMALS)
}

/// The value of an observation as the 2.11 file prints it and C reads it back: `%14.3f`
/// of `fmod(obs,1e9)` (`src/rinex.c:2363`; Rust `%` on `f64` is `fmod`).
pub fn round_obs_value(value: f64) -> f64 {
    format!("{:.*}", VALUE_DECIMALS, value % OBS_MODULUS)
        .parse()
        .unwrap_or(f64::NAN)
}

/// The time of clock of a record as the 2.11 navigation file prints it and C reads it
/// back: the calendar of `time2epoch` (`src/rinex.c:2794`), the seconds as `%04.1f`
/// (`src/rinex.c:2808`), then `str2time` (`read_back_calendar`).
fn round_toc(toc: Time) -> Option<Time> {
    read_back_calendar(toc.to_calendar(), TOC_DECIMALS)
}

/// The GPS ephemeris as the 2.11 navigation file prints it (`outrnxnavb`,
/// `src/rinex.c:2815-2893`) and C reads it back (`decode_eph`, `src/rinex.c:1197-1244`).
/// Each value of the list goes through `c_round_nav` with 12 digits. `a` is the square of
/// the rounded `sqrt(a)` (`src/rinex.c:2829`, `src/rinex.c:1220`). `toc` has 1 decimal.
/// `toe` and `ttr` come from the week and the rounded time of week, then `adjweek` with
/// the rounded `toc` (`src/rinex.c:1230-1231`). `iode`, `iodc`, `week`, `code`, `flag`,
/// `svh`, `fit` and `sva` stay: they are whole numbers (`local_navigation` compares them).
/// `None` for a group delay that is not a GPS TGD, and when a time does not convert.
pub fn round_ephemeris(eph: &Ephemeris) -> Option<Ephemeris> {
    let round = |value: f64| c_round_nav(value, NAV_DIGITS);
    let GroupDelay::Tgd(tgd) = eph.group_delay else {
        return None;
    };
    let toc = round_toc(eph.toc)?;
    let toes = round(eph.toes);
    let root = round(eph.a.sqrt());
    let ttr_week = round(ttr_value(eph.ttr, eph.week));
    let mut out = eph.clone();
    out.f0 = round(eph.f0);
    out.f1 = round(eph.f1);
    out.f2 = round(eph.f2);
    out.crs = round(eph.crs);
    out.deln = round(eph.deln);
    out.m0 = round(eph.m0);
    out.cuc = round(eph.cuc);
    out.e = round(eph.e);
    out.cus = round(eph.cus);
    out.toes = toes;
    out.cic = round(eph.cic);
    out.omg0 = round(eph.omg0);
    out.cis = round(eph.cis);
    out.i0 = round(eph.i0);
    out.crc = round(eph.crc);
    out.omg = round(eph.omg);
    out.omgd = round(eph.omgd);
    out.idot = round(eph.idot);
    out.a = root * root;
    out.group_delay = GroupDelay::Tgd(round(tgd));
    out.toc = toc;
    out.toe = Time::from_gps_week(eph.week, toes).ok()?.adjust_week(toc);
    out.ttr = Time::from_gps_week(eph.week, ttr_week)
        .ok()?
        .adjust_week(toc);
    Some(out)
}

/// The Klobuchar values as the 2.11 header prints them (4 digits, `src/rinex.c:2621`) and
/// C reads them back.
pub fn round_klobuchar(klobuchar: &Klobuchar) -> Klobuchar {
    Klobuchar {
        alpha: klobuchar.alpha.map(|value| c_round_nav(value, ION_DIGITS)),
        beta: klobuchar.beta.map(|value| c_round_nav(value, ION_DIGITS)),
    }
}

/// The observation epoch that `rnx2rtkp` reads from the 2.11 file for a written epoch
/// (D10 of the record of RR-29): the time through `round_epoch_time`; all written
/// satellites, sorted by `Satellite` (`sortobs`, `src/postpos.c:782`, `cmpobs`,
/// `src/rtkcmn.c:3097-3104`); the library filter `systems` is the C `navsys` filter
/// (`src/postpos.c:457-461`). A value stays only when a header type of its kind takes its
/// slot (`rinex2_slot`; `C` and `P` give the pseudorange, `L` the phase, `D` the Doppler,
/// `S` the strength), goes through `round_obs_value`, and is dropped when it is 0.0
/// before or after the rounding (the file prints a blank for 0.0 and C reads 0.0 for a
/// blank, which is no value). The LLI stays as written, and `code_selection` is `None`
/// (version 2.11, as `rawx.rs` gives it). `None` when the time does not convert.
pub fn spp_epoch(epoch: &WrittenEpoch, types: &[String]) -> Option<ObsEpoch> {
    let mut satellites: Vec<SatObs> = Vec::new();
    for sat in &epoch.satellites {
        let codes = slot_codes(&sat.slots);
        let system = sat.satellite.system();
        let taken = |kinds: &[u8], index: usize| {
            types.iter().any(|rinex_type| {
                rinex_type
                    .as_bytes()
                    .first()
                    .is_some_and(|kind| kinds.contains(kind))
                    && rinex2_slot(RINEX_VERSION, system, &codes, rinex_type) == Some(index)
            })
        };
        let kept = |value: Option<f64>, take: bool| {
            value
                .filter(|value| take && *value != 0.0)
                .map(round_obs_value)
                .filter(|value| *value != 0.0)
        };
        let mut signals: Vec<SignalObs> = Vec::new();
        for (index, slot) in sat.slots.iter().enumerate() {
            let Some(signal) = slot else { continue };
            let kept_signal = SignalObs {
                code: signal.code,
                pseudorange: kept(signal.pseudorange, taken(b"CP", index)),
                phase: kept(signal.phase, taken(b"L", index)),
                doppler: kept(signal.doppler, taken(b"D", index)),
                snr: kept(signal.snr, taken(b"S", index)),
                lli: signal.lli,
            };
            if kept_signal.pseudorange.is_some()
                || kept_signal.phase.is_some()
                || kept_signal.doppler.is_some()
                || kept_signal.snr.is_some()
            {
                signals.push(kept_signal);
            }
        }
        satellites.push(SatObs {
            satellite: sat.satellite,
            signals,
        });
    }
    satellites.sort_by_key(|sat| sat.satellite);
    Some(ObsEpoch {
        time: round_epoch_time(epoch.time)?,
        satellites,
        code_selection: None,
    })
}

// ---------------------------------------------------------------------------------
// The premises of the SPP run (stage 4)
// ---------------------------------------------------------------------------------

/// Premise P-S1: each GPS satellite has at most one signal with the frequency index 0,
/// and its code is `L1C`. Then the pseudorange of index 0 is the value that C reads from
/// the type `C1` as `C1C` (the reader `convcode`, `src/rinex.c:278-280`; the writer puts
/// `L1C` into `C1`, `src/rinex.c:2388-2391`), and no other code competes for it.
pub fn gps_index0_is_l1c(epoch: &ObsEpoch) -> bool {
    epoch
        .satellites
        .iter()
        .filter(|sat| sat.satellite.system() == System::Gps)
        .all(|sat| {
            let mut index0 = sat
                .signals
                .iter()
                .filter(|signal| signal.code.frequency_index(System::Gps) == Some(0));
            match (index0.next(), index0.next()) {
                (None, _) => true,
                (Some(signal), None) => signal.code == Code::L1C,
                (Some(_), Some(_)) => false,
            }
        })
}

/// Premise P-S2: each time is more than `DTTOL` after the time before it. Then `rnx2rtkp`
/// makes the same epochs in the same order: no merge (`nextobsf` keeps a record with a
/// difference of exactly `DTTOL` in the epoch, `src/postpos.c:202`, so the rule is
/// "greater than"), no new order and no exact duplicate.
pub fn epochs_apart(epochs: &[ObsEpoch]) -> bool {
    epochs
        .windows(2)
        .all(|pair| pair[1].time - pair[0].time > DTTOL)
}

/// Premise P-S3: no two records have the same satellite and the same whole seconds of
/// `toe`. Then `uniqeph` removes no record and no two records have equal sort keys, so
/// the store of C and the store of the library hold the same records in the same order.
/// It holds for the records of every Kepler system.
pub fn unique_gps_toe(records: &[Ephemeris]) -> bool {
    let mut seen: BTreeSet<(Satellite, i64)> = BTreeSet::new();
    records
        .iter()
        .all(|record| seen.insert((record.satellite, record.toe.secs())))
}

// ---------------------------------------------------------------------------------
// The comparison of an SPP run with the .pos file (stage 4)
// ---------------------------------------------------------------------------------

/// The counts that the run of `rnx2rtkp` has: from the record of the local data set, or,
/// in a CI test, from a public file. The type has no `Debug`.
pub struct SppCounts {
    /// The epochs of the file (`results.len()`).
    pub epochs: u64,
    /// The epochs with a solution: the lines of the `.pos` file.
    pub solutions: u64,
    /// The epochs without a solution.
    pub without_solution: u64,
    /// The solutions of each Q, for Q = 1 to 7.
    pub per_q: [u64; Q_VALUES],
}

/// The rule that failed first in `compare_spp_run`. The type has no `Debug` and no
/// `PartialEq`; a test names the variant with `matches!`.
#[derive(Clone, Copy)]
pub enum SppRule {
    /// S1: the number of results.
    Epochs,
    /// S1: the number of `.pos` lines.
    Lines,
    /// S1: the number of results with a solution.
    Solutions,
    /// S1: the number of results without a solution.
    WithoutSolution,
    /// S1: no solution at all, so the comparison would pass on nothing.
    Empty,
    /// S2: the time of a solution.
    Time,
    /// S2: the position.
    Position,
    /// S2: the Q.
    Q,
    /// S2: the number of satellites.
    Ns,
    /// S2: the six deviations.
    Deviation,
    /// S2: the age and the ratio.
    AgeRatio,
    /// S2: RAIM left a satellite out, which C did not.
    Raim,
    /// S3: the number of solutions of one Q.
    PerQ,
}

/// Whether the whole GPS time of the solution is the time of the line, within
/// `TIME_BOUND`. The week and the time of week of the line give one time, so the print of
/// the next week with the time of week 0.000 at the end of a week
/// (`src/solution.c:1757-1761`) is the same time as the last instant of the old week.
pub fn same_solution_time(time: Time, line: &PosLine) -> bool {
    Time::from_gps_week(line.week, line.tow)
        .is_ok_and(|printed| (time - printed).abs() <= TIME_BOUND)
}

/// Compares the results of one run with the lines of the `.pos` file of `rnx2rtkp`; the
/// first rule that fails is the result (D15 of the record of RR-29, stage 4).
///
/// S1, the counts: `Epochs`, `Lines`, `Solutions`, `WithoutSolution`, `Empty`. S2, for
/// the k-th solution and the k-th line, in this order: `Time`, `Position` (each of the 3
/// values at most `POSITION_BOUND`), `Q`, `Ns`, `Deviation` (each of the 6 values at most
/// `DEVIATION_BOUND`), `AgeRatio`, `Raim` (`raim_excluded` is `None`). S3: `PerQ`.
///
/// Both lists are in time order and S1 gives them the same length, so the order pairs
/// them. A wrong pair goes unseen only when it passes both `Time` and `Position` (D15).
pub fn compare_spp_run(
    results: &[Result<Solution, Error>],
    lines: &[PosLine],
    counts: &SppCounts,
) -> Result<(), SppRule> {
    let solutions: Vec<&Solution> = results
        .iter()
        .filter_map(|result| result.as_ref().ok())
        .collect();
    let count = |number: usize| u64::try_from(number).unwrap_or(u64::MAX);
    if count(results.len()) != counts.epochs {
        return Err(SppRule::Epochs);
    }
    if count(lines.len()) != counts.solutions {
        return Err(SppRule::Lines);
    }
    if count(solutions.len()) != counts.solutions {
        return Err(SppRule::Solutions);
    }
    if count(results.len() - solutions.len()) != counts.without_solution {
        return Err(SppRule::WithoutSolution);
    }
    if counts.solutions == 0 {
        return Err(SppRule::Empty);
    }
    for (solution, line) in solutions.iter().zip(lines) {
        let difference = compare_pos_line(solution, line);
        if !same_solution_time(solution.time, line) {
            return Err(SppRule::Time);
        }
        if !difference
            .position
            .iter()
            .all(|value| *value <= POSITION_BOUND)
        {
            return Err(SppRule::Position);
        }
        if !difference.same_q {
            return Err(SppRule::Q);
        }
        if !difference.same_satellites {
            return Err(SppRule::Ns);
        }
        if !difference
            .deviations
            .iter()
            .all(|value| *value <= DEVIATION_BOUND)
        {
            return Err(SppRule::Deviation);
        }
        if !difference.age_ratio_none {
            return Err(SppRule::AgeRatio);
        }
        if solution.raim_excluded.is_some() {
            return Err(SppRule::Raim);
        }
    }
    for (index, wanted) in counts.per_q.iter().enumerate() {
        let q = u8::try_from(index + 1).unwrap_or(u8::MAX);
        let found = solutions
            .iter()
            .filter(|solution| solution.status.q() == q)
            .count();
        if count(found) != *wanted {
            return Err(SppRule::PerQ);
        }
    }
    Ok(())
}

/// The options of the local SPP runs: the defaults of the library, which are the defaults of
/// `prcopt_default` (`src/rtkcmn.c:204-212`), with the system GPS only
/// (`app/consapp/rnx2rtkp/rnx2rtkp.c:141-154`). RAIM is not set: run 3 used no RAIM (the
/// default is off). The one owner for `run_gps_spp` of `ubx_reference.rs` and for the live
/// session test.
pub fn gps_options() -> SppOptions {
    options_of(&[System::Gps])
}

/// One `Spp` over the epochs in order, one `solve` for each epoch (C: one `rtkpos` run over
/// the epochs of `postpos`, `src/postpos.c`). The one owner of this loop for the SPP tests.
pub fn run_spp(
    options: SppOptions,
    epochs: &[ObsEpoch],
    nav: &Navigation,
) -> Vec<Result<Solution, Error>> {
    let mut spp = Spp::new(options);
    epochs.iter().map(|epoch| spp.solve(epoch, nav)).collect()
}

/// The systems of run 4 of section 10 of `testdata/reference/commands.txt`: `-sys G,R,E`
/// (the letters of `app/consapp/rnx2rtkp/rnx2rtkp.c:141-154`: G is GPS, R is GLONASS, E is
/// Galileo).
pub const RUN_4_SYSTEMS: [System; 3] = [System::Gps, System::Glonass, System::Galileo];

/// The systems of run 5 of section 10: `-sys G,R,E,J,C` (J is QZSS, C is BeiDou;
/// `app/consapp/rnx2rtkp/rnx2rtkp.c:145-149`).
pub const RUN_5_SYSTEMS: [System; 5] = [
    System::Gps,
    System::Glonass,
    System::Galileo,
    System::Qzss,
    System::BeiDou,
];

/// The options of an SPP run with `systems` (`-sys`): the defaults of the library, which are
/// the defaults of `prcopt_default` (`src/rtkcmn.c:204-226`), with `systems` set
/// (`app/consapp/rnx2rtkp/rnx2rtkp.c:141-154`). RAIM is off, as in C.
pub fn options_of(systems: &[System]) -> SppOptions {
    let mut options = SppOptions::default();
    options.systems = systems.to_vec();
    options
}

/// Premise B1 (known difference KC3): for each satellite of `systems`, the live choice of the
/// code of index 0 (`pseudorange(0, None)`, the best code with a value) is the code and the
/// value that the reader of the 3.04 file gives (`pseudorange(0, Some(selection))`, the one
/// code that `set_index` picks from the header list: the highest priority,
/// `src/rinex.c:1026-1036`; Galileo `CABXZ`, `src/rtkcmn.c:273`). They differ for a
/// satellite that has a value of a lower code and none of the selected one (Galileo E1B
/// without E1C). SPP reads only slot 0 (`src/pntpos.c:118`).
pub fn same_code_choice(epoch: &ObsEpoch, selection: &CodeSelection, systems: &[System]) -> bool {
    epoch
        .satellites
        .iter()
        .filter(|obs| systems.contains(&obs.satellite.system()))
        .all(|obs| obs.pseudorange(0, None) == obs.pseudorange(0, Some(selection)))
}

/// The bits of the GLONASS `svh` that `satexclude` tests: a satellite is out when
/// `(svh & 9) != 0` or `(svh & 6) == 4` (`src/rtkcmn.c:543-547`).
const GLONASS_SVH_OUT_MASK: u32 = 9;

/// The mask of the second test of `satexclude` for GLONASS (`src/rtkcmn.c:544`).
const GLONASS_SVH_PAIR_MASK: u32 = 6;

/// The value of `svh & 6` that puts a GLONASS satellite out (`src/rtkcmn.c:544`).
const GLONASS_SVH_PAIR_OUT: u32 = 4;

/// The part of `svh` that the writer keeps in line 2 of a GLONASS record: `geph->svh & 1`
/// (`src/rinex.c:2975`), read back as `svh=(int)data[6]` (`src/rinex.c:1348`).
const GLONASS_SVH_LINE_2_MASK: u32 = 1;

/// The mask of the extension that a 3.05 file writes in line 5: `(geph->svh >> 1) & 7`
/// (`src/rinex.c:2994`).
const GLONASS_SVH_EXTENSION_MASK: u32 = 7;

/// The shift of the extension: the writer shifts right by one (`src/rinex.c:2994`), the
/// reader puts it back with `svh |= data[18] << 1` (`src/rinex.c:1356`).
const GLONASS_SVH_EXTENSION_SHIFT: u32 = 1;

/// The GLONASS health that a navigation file of version `rnxver` keeps and that the C
/// reader gives back. Below 3.05 (2.11, 3.04) only `svh & 1` (`src/rinex.c:2975`, `:1348`).
/// From 3.05 also bits 1 to 3 (`(svh >> 1) & 7`, `src/rinex.c:2994`, put back with `<< 1`
/// at `:1356`), so `svh & 15`. The receiver decoder sets `svh = (ln << 3) | Bn`
/// (`src/rcvraw.c:959`), so bit 3 (`ln`) is lost only in a file below 3.05. This is the
/// one owner of the rule for the tests of every file version.
pub fn glonass_file_svh(svh: u32, rnxver: u32) -> u32 {
    let line_2 = svh & GLONASS_SVH_LINE_2_MASK;
    if rnxver < RINEX_VERSION_305 {
        return line_2;
    }
    line_2
        | (((svh >> GLONASS_SVH_EXTENSION_SHIFT) & GLONASS_SVH_EXTENSION_MASK)
            << GLONASS_SVH_EXTENSION_SHIFT)
}

/// Whether C `satexclude` leaves a GLONASS satellite out for this `svh`
/// (`src/rtkcmn.c:543-547`).
fn c_glonass_out(svh: u32) -> bool {
    svh & GLONASS_SVH_OUT_MASK != 0 || svh & GLONASS_SVH_PAIR_MASK == GLONASS_SVH_PAIR_OUT
}

/// Premise B2 (known difference KC2): for each record, `satexclude` gives the same answer for
/// the `svh` of the decoder and for the part that a file below version 3.05 keeps
/// (`glonass_file_svh`; runs 4 and 5 use 3.04 files). So a record with `ln` set and `Bn`
/// clear (`svh` 8) makes it false: the live path leaves the satellite out and the file does
/// not (sources: `src/rcvraw.c:959`, `src/rinex.c:2975`, `src/rtkcmn.c:543-547`).
pub fn glonass_health_kept(records: &[&GlonassEphemeris]) -> bool {
    records.iter().all(|record| {
        c_glonass_out(record.svh) == c_glonass_out(glonass_file_svh(record.svh, RINEX_VERSION_304))
    })
}

/// Premise M0E: no two records have the same satellite and the same whole seconds of `toe`.
/// Then `uniqgeph` removes none (it removes a record only when satellite, `toe` and `svh` all
/// equal the last kept record, `src/rtkcmn.c:3027-3029`) and no two records have equal sort
/// keys (`cmpgeph`: `tof`, `toe`, satellite, `src/rtkcmn.c:3008-3013`), so the store of C and
/// the store of the library hold the same records in the same order.
pub fn unique_glonass_toe(records: &[GlonassEphemeris]) -> bool {
    let mut seen: BTreeSet<(Satellite, i64)> = BTreeSet::new();
    records
        .iter()
        .all(|record| seen.insert((record.satellite, record.toe.secs())))
}

// ---------------------------------------------------------------------------------
// The 3.04 observation file: the types that convbin writes (task RR-72)
// ---------------------------------------------------------------------------------

/// The RINEX version of run 2 (`-v 3.04`): C `rnxver` is `(int)(atof("3.04")*100.0)`
/// (`app/consapp/convbin/convbin.c:525`).
pub const RINEX_VERSION_304: u32 = 304;

/// The RINEX version of run 6 (`-v 3.05`): `rnxver` is `(int)(atof("3.05")*100.0)`
/// (`app/consapp/convbin/convbin.c:525`); the first version whose GLONASS record has line 5
/// (`src/rinex.c:2989`).
pub const RINEX_VERSION_305: u32 = 305;

/// The first `rnxver` of RINEX 3: the digit of `ver3code` is compared with
/// `'0'+rnxver-300` (`src/convrnx.c:422-424`).
pub const VERSION_3_FIRST: u32 = 300;

/// The order of the systems in a 3.04 header and in `setopt_obstype`: `syscodes`
/// (`src/rinex.c:137`, loop at `src/rinex.c:2121`).
const SYSCODES: &str = "GREJSCI";

/// The kinds of an observation type in the order of the bits of the scan: `type_str`
/// (`src/convrnx.c:397`).
const TYPE_KINDS: [char; 4] = ['C', 'L', 'D', 'S'];

/// The digit of `ver3code` for a code that the decoder can give: the lowest `rnxver`
/// minus 300 at which convbin writes the code, or `None` for a code that it never writes
/// in version 3 (the C character `.`). The rows are `src/convrnx.c:101-107` and the code
/// of each column is in the comment lines `src/convrnx.c:99-100`. It holds exactly the
/// codes of `ubx_sig` (`src/rcv/ublox.c:178-229`) and of `src/rcv/ublox.c:482`: another
/// code gives `None` here (the limit L2 of the record of RR-72).
pub fn version_3_digit(system: System, code: Code) -> Option<u32> {
    let listed = match system {
        // GPS, `src/convrnx.c:101`: digit 0.
        System::Gps => (
            matches!(
                code,
                Code::L1C | Code::L2L | Code::L2S | Code::L5I | Code::L5Q
            ),
            0,
        ),
        // GLONASS, `src/convrnx.c:102`: digit 0.
        System::Glonass => (matches!(code, Code::L1C | Code::L2C), 0),
        // Galileo, `src/convrnx.c:103`: digit 0.
        System::Galileo => (
            matches!(
                code,
                Code::L1C
                    | Code::L1B
                    | Code::L1X
                    | Code::L5I
                    | Code::L5Q
                    | Code::L7I
                    | Code::L7Q
                    | Code::L6B
                    | Code::L6C
                    | Code::L6A
            ),
            0,
        ),
        // QZSS, `src/convrnx.c:104`: digit 2.
        System::Qzss => (
            matches!(
                code,
                Code::L1C | Code::L1Z | Code::L2S | Code::L2L | Code::L5I | Code::L5Q
            ),
            2,
        ),
        // SBAS, `src/convrnx.c:105`: digit 0.
        System::Sbas => (matches!(code, Code::L1C), 0),
        // BeiDou, `src/convrnx.c:106`: digit 1 for B1I, B2I and B3I, digit 4 for the
        // others that the decoder gives.
        System::BeiDou => match code {
            Code::L2I | Code::L7I | Code::L6I => (true, 1),
            Code::L1P | Code::L1D | Code::L5P | Code::L5D => (true, 4),
            _ => (false, 0),
        },
        // NavIC, `src/convrnx.c:107`: L5 A has digit 3. L1 C has the character `.`.
        System::Navic => (matches!(code, Code::L5A), 3),
        // The decoder gives no other system.
        _ => (false, 0),
    };
    listed.0.then_some(listed.1)
}

/// The first `rnxver` that `setopt_obstype` reads with `ver4code` and not with `ver3code`:
/// `rnxver>=400` (`src/convrnx.c:415`).
pub const VERSION_4_FIRST: u32 = 400;

/// Whether `setopt_obstype` takes the code for a RINEX version of 3.00 to 3.99: the digit
/// of `ver3code` is at most `rnxver-300` (`src/convrnx.c:422-428`). From 4.00 C reads
/// `ver4code` (`src/convrnx.c:415-421`); that rule is not ported, so a version of
/// `VERSION_4_FIRST` or more panics and does not give a wrong answer, as `rinex2_slot`
/// does above 299.
pub fn version_3_takes(version: u32, system: System, code: Code) -> bool {
    assert!(
        version < VERSION_4_FIRST,
        "setopt_obstype: only the version 3 rule is ported"
    );
    let last = version.checked_sub(VERSION_3_FIRST);
    match (version_3_digit(system, code), last) {
        (Some(digit), Some(last)) => digit <= last,
        _ => false,
    }
}

/// The slot that a 3.04 header type takes: port of the version 3 part of `obsindex`
/// (`src/rinex.c:2380-2385` and `src/rinex.c:2430-2433`), without the mask (it never
/// skips, `app/consapp/convbin/convbin.c:438-441`). The first slot whose RINEX code equals
/// the type without its first letter (`tobs+1`) wins; an empty slot is skipped.
pub fn rinex3_slot(codes: &[Option<Code>; SLOTS], rinex_type: &str) -> Option<usize> {
    let wanted = rinex_type.get(1..)?;
    codes
        .iter()
        .position(|slot| slot.is_some_and(|code| code.rinex() == wanted))
}

/// The value of one kind of a signal, as C holds it: `None` when the value is not there
/// or is 0.0, because C writes 0.0 for a missing value and treats it as none
/// (`src/convrnx.c:799-802`, `src/rinex.c:2359-2361`). The kind is the first letter of a
/// header type: `C` and `P` give the pseudorange, `L` the phase, `D` the Doppler and `S`
/// the signal strength (the switch of `src/rinex.c:2553-2569`); another letter gives
/// `None`. The one owner of this rule for the 2.11 and the 3.04 local tests.
pub fn signal_kind_value(signal: &SignalObs, kind: char) -> Option<f64> {
    let value = match kind {
        'C' | 'P' => signal.pseudorange,
        'L' => signal.phase,
        'D' => signal.doppler,
        'S' => signal.snr,
        _ => None,
    };
    value.filter(|value| *value != 0.0)
}

/// Whether a printed value is the value that C prints: `|fmod(x, 1e9) - p|` is at most
/// `print_bound(VALUE_DECIMALS)` (the print `%14.3f` of `fmod(obs,1e9)`,
/// `src/rinex.c:2363`). The one owner of this compare, as `nav_value_matches` is for the
/// navigation values.
pub fn printed_value_matches(value: f64, printed: f64) -> bool {
    (value % OBS_MODULUS - printed).abs() <= print_bound(VALUE_DECIMALS)
}

/// The LLI digit that C prints in a field: only a phase field (`L`) passes the LLI of
/// its signal, `lli & LLI_MASK` (`src/rinex.c:2565`, `src/rinex.c:2365-2370`); `C`, `P`,
/// `D` and `S` pass -1 (`src/rinex.c:2559`, `src/rinex.c:2568-2569`), so a blank; a
/// value of 0 is a blank too. `None` is a blank. The one owner of this rule.
pub fn printed_lli(signal: Option<&SignalObs>, kind: char) -> Option<u8> {
    signal
        .filter(|_| kind == 'L')
        .map(|signal| signal.lli & LLI_MASK)
        .filter(|lli| *lli != 0)
}

/// The observation types that the scan pass of convbin gives for each system, for the
/// version 3.04: `scan_file` (`src/convrnx.c:779-804`) over every given epoch (the scan is
/// its own pass, it does not skip an epoch for its time), then `setopt_obstype`
/// (`src/convrnx.c:394-456`).
///
/// A code is listed for a system the first time a satellite has it in a slot, and a kind
/// bit is set when the value of that kind is not 0.0 (`src/convrnx.c:798-803`). Then the
/// code is skipped when it has no frequency index (`src/convrnx.c:409`; ported, but a
/// code with a C slot always has one) or `version_3_takes` is false
/// (`src/convrnx.c:422-428`); each kind with its bit gives a type (`src/convrnx.c:430-435`);
/// a `C` type of a codeless code (`N`) is skipped (`src/convrnx.c:436`; ported, but no code
/// of the decoder has it). The systems are in the order of `SYSCODES`, and a system with
/// no type is not in the result.
///
/// Not ported, because not reachable: the limit of 32 codes (`src/convrnx.c:795`), the
/// limit of `MAXOBSTYPE` types (`src/convrnx.c:451`), the frequency bit check
/// (`src/convrnx.c:412`) and `sort_obstype` (`src/convrnx.c:378-392`: it decides only
/// the order of the types, which the local test does not compare).
pub fn scanned_types_304(epochs: &[ObsEpoch]) -> Vec<(System, BTreeSet<String>)> {
    // For each system, the codes in the order of first sight with their kind bits.
    let mut seen: Vec<(System, Code, u8)> = Vec::new();
    for sat in epochs.iter().flat_map(|epoch| &epoch.satellites) {
        let system = sat.satellite.system();
        let (slots, _) = c_slots(system, &sat.signals);
        for signal in slots.into_iter().flatten().map(|index| &sat.signals[index]) {
            let position = match seen
                .iter()
                .position(|(s, code, _)| *s == system && *code == signal.code)
            {
                Some(position) => position,
                None => {
                    seen.push((system, signal.code, 0));
                    seen.len() - 1
                }
            };
            for (bit, kind) in TYPE_KINDS.into_iter().enumerate() {
                if signal_kind_value(signal, kind).is_some() {
                    seen[position].2 |= 1 << bit;
                }
            }
        }
    }
    let mut result = Vec::new();
    for system in SYSCODES.chars().filter_map(System::from_letter) {
        let mut types = BTreeSet::new();
        for (_, code, bits) in seen.iter().filter(|(s, _, _)| *s == system) {
            if code.frequency_index(system).is_none()
                || !version_3_takes(RINEX_VERSION_304, system, *code)
            {
                continue;
            }
            for (bit, kind) in TYPE_KINDS.into_iter().enumerate() {
                let codeless = kind == 'C' && code.rinex().as_bytes().get(1) == Some(&b'N');
                if bits & (1 << bit) != 0 && !codeless {
                    types.insert(format!("{kind}{}", code.rinex()));
                }
            }
        }
        if !types.is_empty() {
            result.push((system, types));
        }
    }
    result
}

/// The epochs that convbin writes into the 3.04 observation file, and the number of
/// satellites with two signals in one slot (K1), as `written_epochs`. The filter of step
/// 4 (`src/rinex.c:2497-2504`): the list of the system of the satellite (`types` holds the
/// header lists, each system once) has a type that gives a slot (`rinex3_slot`). A system
/// with no list keeps no satellite.
pub fn written_epochs_304(
    epochs: &[ObsEpoch],
    types: &[(System, Vec<String>)],
) -> (Vec<WrittenEpoch>, usize) {
    written_epochs_where(epochs, |sat| {
        let codes = slot_codes(&sat.slots);
        types.iter().any(|(system, list)| {
            *system == sat.satellite.system()
                && list
                    .iter()
                    .any(|rinex_type| rinex3_slot(&codes, rinex_type).is_some())
        })
    })
}

// ---------------------------------------------------------------------------------
// The parser of the 3.04 observation file
// ---------------------------------------------------------------------------------

/// Width of the system letter and the blanks before the count of a type list: `%c  %3d`
/// (`src/rinex.c:2124`): the letter, 2 blanks, then the count in columns 4 to 6.
const SYSTEM_LETTER_END: usize = 3;
/// The end (counted from 0) of the count of a type list line, and the start of the first
/// type field: `%c  %3d` has 6 columns (`src/rinex.c:2124`).
const TYPE_LIST_START: usize = 6;
/// The width of one type of a list with its blank before: `" %3s"` (`src/rinex.c:2135`).
const TYPE_FIELD_WIDTH: usize = 4;
/// Types on one line of a list (`src/rinex.c:2127`, `src/rinex.c:2137`).
const TYPES_PER_LIST_LINE: usize = 13;
/// The text of the first 9 columns of the version line: `%9.2f` of 3.04
/// (`src/rinex.c:2299`).
const VERSION_TEXT_304: &str = "     3.04";
/// The label of the version line (`src/rinex.c:2300`).
const VERSION_LABEL: &str = "RINEX VERSION / TYPE";
/// The label of a type list line (`src/rinex.c:2115`).
const TYPE_LIST_LABEL: &str = "SYS / # / OBS TYPES";
/// The label of the end of the header.
const END_LABEL: &str = "END OF HEADER";
/// The width of the epoch line of a 3.04 file: 35 columns and `%21s` (`src/rinex.c:2521`).
const EPOCH_304_WIDTH: usize = 56;
/// The columns (counted from 0) of the epoch line `"> %04.0f %02.0f %02.0f %02.0f
/// %02.0f %010.7f  %d%3d%21s"` (template (c), `src/rinex.c:2521-2522`) that are blank
/// before the count: the 5 blanks between the date and time fields, the one after `>`
/// and the 2 blanks after the second.
const EPOCH_304_BLANK_AT: [usize; 8] = [1, 6, 9, 12, 15, 18, 29, 30];
/// The start column (counted from 0) of the year, month, day, hour and minute of the epoch
/// line, and their widths (4 for the year, 2 for the others).
const EPOCH_304_FIELDS_AT: [(usize, usize); 5] = [(2, 4), (7, 2), (10, 2), (13, 2), (16, 2)];
/// The columns (counted from 0) of the second `%010.7f`, the event flag `%d` and the
/// count `%3d` of the epoch line.
const EPOCH_304_SECOND: std::ops::Range<usize> = 19..29;
const EPOCH_304_FLAG_AT: usize = 31;
const EPOCH_304_COUNT: std::ops::Range<usize> = 32..35;
/// The columns (counted from 0) after the count: the 21 blanks of `%21s`.
const EPOCH_304_TAIL_AT: usize = 35;

/// The type lists of a 3.04 header: for each system with a list, its types.
pub type TypeLists = Vec<(System, Vec<String>)>;

/// The parsed 3.04 observation file.
pub struct Obs304Text {
    /// The type lists of the header lines `SYS / # / OBS TYPES`, in the order of the file.
    pub types: Vec<(System, Vec<String>)>,
    pub epochs: Vec<EpochText>,
}

impl Obs304Text {
    /// The types of a system; empty when the system has no list.
    pub fn types_of(&self, system: System) -> &[String] {
        types_of(&self.types, system)
    }
}

/// The list of a system in a list of lists; empty when there is none.
fn types_of(lists: &[(System, Vec<String>)], system: System) -> &[String] {
    lists
        .iter()
        .find(|(listed, _)| *listed == system)
        .map_or(&[], |(_, types)| types.as_slice())
}

/// Rule W1: the version line (`src/rinex.c:2299-2300`).
fn parse_version_304(lines: &[&str]) -> Result<(), String> {
    let Some(line) = lines.first() else {
        return Err(fail("W1", 1, "the file has no line"));
    };
    if !line
        .get(LABEL_AT..)
        .is_some_and(|label| label.starts_with(VERSION_LABEL))
    {
        return Err(fail("W1", 1, "line 1 has no version label"));
    }
    if !line.starts_with(VERSION_TEXT_304) {
        return Err(fail("W1", 1, "the version is not 3.04"));
    }
    Ok(())
}

/// Rule W2: the types of one line of a list (`src/rinex.c:2126-2141`). The line has
/// `expected` types, each in the columns of `" %3s"`, then blanks up to the label.
fn parse_type_line(body: &str, expected: usize, number: usize) -> Result<Vec<String>, String> {
    let mut types = Vec::with_capacity(expected);
    for k in 0..expected {
        let at = TYPE_LIST_START + TYPE_FIELD_WIDTH * k;
        let Some(field) = body.get(at..at + TYPE_FIELD_WIDTH) else {
            return Err(fail(
                "W2",
                number,
                "the line has fewer types than it should",
            ));
        };
        if field.bytes().all(|byte| byte == b' ') {
            return Err(fail(
                "W2",
                number,
                "the line has fewer types than it should",
            ));
        }
        let Some(name) = field.strip_prefix(' ') else {
            return Err(fail("W2", number, "a type is not in its columns"));
        };
        let mut chars = name.chars();
        let valid = matches!(
            (chars.next(), chars.next(), chars.next()),
            (Some(kind), Some(digit), Some(letter))
                if TYPE_KINDS.contains(&kind) && digit.is_ascii_digit()
                    && letter.is_ascii_uppercase()
        );
        if !valid {
            return Err(fail(
                "W2",
                number,
                "a type is not a kind, a digit and an upper case letter",
            ));
        }
        types.push(name.to_string());
    }
    let end = TYPE_LIST_START + TYPE_FIELD_WIDTH * expected;
    if !body[end.min(body.len())..].bytes().all(|byte| byte == b' ') {
        return Err(fail("W2", number, "the line has more types than it should"));
    }
    Ok(types)
}

/// Rules W2 and W3: the type lists and the end of the header. Returns the lists and the
/// index of the first line after the header.
fn parse_header_304(lines: &[&str]) -> Result<(TypeLists, usize), String> {
    let mut lists: TypeLists = Vec::new();
    // The declared count of the last list.
    let mut declared = 0;
    for (index, line) in lines.iter().enumerate().skip(1) {
        let number = index + 1;
        let label = line.get(LABEL_AT..).unwrap_or("");
        let missing = declared - lists.last().map_or(declared, |(_, types)| types.len());
        if label.starts_with(END_LABEL) {
            if missing > 0 {
                return Err(fail(
                    "W3",
                    number,
                    "a type list is open at the end of the header",
                ));
            }
            if lists.is_empty() {
                return Err(fail(
                    "W3",
                    number,
                    "no type list before the end of the header",
                ));
            }
            return Ok((lists, index + 1));
        }
        if !label.starts_with(TYPE_LIST_LABEL) {
            continue;
        }
        let body = &line[..LABEL_AT];
        let continuation = body.starts_with(' ');
        if continuation {
            if missing == 0 {
                return Err(fail(
                    "W2",
                    number,
                    "a continuation line has no open type list",
                ));
            }
            if !body[..TYPE_LIST_START].bytes().all(|byte| byte == b' ') {
                return Err(fail(
                    "W2",
                    number,
                    "a continuation line does not start with 6 blanks",
                ));
            }
        } else {
            if missing > 0 {
                return Err(fail(
                    "W2",
                    number,
                    "a type list starts while another list is open",
                ));
            }
            let Some(system) = body
                .chars()
                .next()
                .filter(|letter| SYSCODES.contains(*letter))
                .and_then(System::from_letter)
            else {
                return Err(fail(
                    "W2",
                    number,
                    "the system letter is not one of the file",
                ));
            };
            if !body[1..SYSTEM_LETTER_END].bytes().all(|byte| byte == b' ') {
                return Err(fail(
                    "W2",
                    number,
                    "columns 2 and 3 of a list start are not blank",
                ));
            }
            let Some(count) =
                padded_count(&body[SYSTEM_LETTER_END..TYPE_LIST_START]).filter(|n| *n >= 1)
            else {
                return Err(fail(
                    "W2",
                    number,
                    "the type count is not a number of 1 or more",
                ));
            };
            if lists.iter().any(|(listed, _)| *listed == system) {
                return Err(fail("W2", number, "the system already has a type list"));
            }
            let order = |system: System| SYSCODES.find(system.letter());
            if lists
                .last()
                .is_some_and(|(last, _)| order(system) < order(*last))
            {
                return Err(fail(
                    "W2",
                    number,
                    "the system is out of the order of the lists",
                ));
            }
            lists.push((system, Vec::new()));
            declared = count;
        }
        let missing = declared - lists.last().map_or(0, |(_, types)| types.len());
        let on_line = missing.min(TYPES_PER_LIST_LINE);
        let types = parse_type_line(body, on_line, number)?;
        let Some((_, list)) = lists.last_mut() else {
            return Err(fail(
                "W2",
                number,
                "a continuation line has no open type list",
            ));
        };
        for name in types {
            if list.contains(&name) {
                return Err(fail("W2", number, "a type is listed twice"));
            }
            list.push(name);
        }
    }
    Err(fail("W3", lines.len(), "no END OF HEADER"))
}

/// Rules W4 and W5: the epoch line (template (c), `src/rinex.c:2521-2522`) up to the
/// count of the satellites.
fn parse_epoch_head_304(line: &str, number: usize) -> Result<EpochHead, String> {
    let bytes = line.as_bytes();
    if bytes.len() != EPOCH_304_WIDTH {
        return Err(fail("W4", number, "the epoch line is not 56 columns"));
    }
    if bytes[0] != b'>' {
        return Err(fail("W4", number, "the epoch line does not start with >"));
    }
    let blank = EPOCH_304_BLANK_AT
        .iter()
        .copied()
        .chain(EPOCH_304_TAIL_AT..EPOCH_304_WIDTH);
    if blank.into_iter().any(|at| bytes[at] != b' ') {
        return Err(fail("W4", number, "a separator column is not blank"));
    }
    let mut values = [0.0; 6];
    for (value, (start, width)) in values.iter_mut().zip(EPOCH_304_FIELDS_AT) {
        let Some(parsed) = digits(&line[start..start + width]) else {
            return Err(fail("W4", number, "a date or time field is not all digits"));
        };
        *value = parsed as f64;
    }
    let Some(second) = second_field(&line[EPOCH_304_SECOND]) else {
        return Err(fail("W4", number, "the second is not dd.ddddddd"));
    };
    values[5] = second;
    let [_, month, day, hour, minute, _] = values;
    if !is_calendar_time(month, day, hour, minute, second) {
        return Err(fail("W4", number, "the time is not a calendar time"));
    }
    if bytes[EPOCH_304_FLAG_AT] != b'0' {
        return Err(fail("W5", number, "the event flag is not 0"));
    }
    let Some(count) = padded_count(&line[EPOCH_304_COUNT]).filter(|count| *count >= 1) else {
        return Err(fail(
            "W4",
            number,
            "the satellite count is not a number of 1 or more",
        ));
    };
    Ok(EpochHead {
        calendar: values,
        count,
    })
}

/// Rules W6 and W7: the record lines of one epoch (template (d), `src/rinex.c:2534`,
/// `src/rinex.c:2585`). Returns the epoch and the next line index.
fn parse_records_304(
    lines: &[&str],
    first: usize,
    head: EpochHead,
    lists: &[(System, Vec<String>)],
) -> Result<(EpochText, usize), String> {
    let count = head.count;
    let mut satellites = Vec::with_capacity(count);
    let mut fields = Vec::with_capacity(count);
    for index in first..first + count {
        let number = index + 1;
        let Some(line) = lines.get(index) else {
            return Err(fail("W6", number, "the file ends inside the record lines"));
        };
        let Some(satellite) = line.get(..CODE_WIDTH).and_then(satellite_code) else {
            return Err(fail(
                "W6",
                number,
                "a record line does not start with a satellite code",
            ));
        };
        let list = types_of(lists, satellite.system());
        if list.is_empty() {
            return Err(fail(
                "W6",
                number,
                "the system of a record line has no type list",
            ));
        }
        if line.len() != CODE_WIDTH + FIELD_WIDTH * list.len() {
            return Err(fail(
                "W6",
                number,
                "a record line has another number of columns",
            ));
        }
        let mut record = Vec::with_capacity(list.len());
        for chunk in 0..list.len() {
            let at = CODE_WIDTH + chunk * FIELD_WIDTH;
            let Some(field) = parse_field(&line[at..at + FIELD_WIDTH]) else {
                return Err(fail(
                    "W7",
                    number,
                    "a field is not a value, an LLI and a deviation",
                ));
            };
            record.push(field);
        }
        satellites.push(satellite);
        fields.push(record);
    }
    let epoch = EpochText {
        calendar: head.calendar,
        satellites,
        fields,
    };
    Ok((epoch, first + count))
}

/// Parses a 3.04 observation file as convbin writes it (templates (b), (c) and (d) of
/// section 10 of `testdata/reference/commands.txt`; `src/rinex.c:2113-2143`,
/// `src/rinex.c:2299-2300`, `src/rinex.c:2521-2522` and `src/rinex.c:2534-2585`).
///
/// * V1 bytes and line ends (the same rule as `parse_obs_211`); W1 the version line;
///   W2 the type lists; W3 the end of the header;
/// * W4 the epoch line; W5 the event flag; W6 the record lines; W7 the fields.
///
/// The error text starts with the rule id and names the line number.
pub fn parse_obs_304(text: &str) -> Result<Obs304Text, String> {
    let lines = split_lines(text)?;
    parse_version_304(&lines)?;
    let (types, mut index) = parse_header_304(&lines)?;
    let mut epochs = Vec::new();
    while index < lines.len() {
        let head = parse_epoch_head_304(lines[index], index + 1)?;
        let (epoch, next) = parse_records_304(&lines, index + 1, head, &types)?;
        index = next;
        epochs.push(epoch);
    }
    Ok(Obs304Text { types, epochs })
}

/// Reads and parses a 3.04 observation file. Panics as `read_obs_211` does, with the rule
/// ids V1 and W1 to W7 on lines of their own.
pub fn read_obs_304(path: &Path) -> Obs304Text {
    let bytes = read_bytes(path, "3.04 observation file");
    let text = ascii_text(bytes, path, "3.04 observation file");
    match parse_obs_304(&text) {
        Ok(parsed) => parsed,
        // The rule id is the first word of the error text.
        Err(error) => match error.split(' ').next().unwrap_or_default() {
            "V1" => rule_panic("3.04 observation file", path, &error),
            "W1" => rule_panic("3.04 observation file", path, &error),
            "W2" => rule_panic("3.04 observation file", path, &error),
            "W3" => rule_panic("3.04 observation file", path, &error),
            "W4" => rule_panic("3.04 observation file", path, &error),
            "W5" => rule_panic("3.04 observation file", path, &error),
            "W6" => rule_panic("3.04 observation file", path, &error),
            "W7" => rule_panic("3.04 observation file", path, &error),
            _ => rule_panic("3.04 observation file", path, &error),
        },
    }
}
