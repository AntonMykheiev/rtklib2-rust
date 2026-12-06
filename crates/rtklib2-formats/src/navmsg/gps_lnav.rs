// Derived from RTKLIB-EX (commit 62d4677), Copyright (c) 2007-2020, T. Takasu. BSD 2-Clause license, see LICENSE.

//! Decoder of the GPS and QZSS legacy navigation message (LNAV).
//!
//! [`GpsLnav`] keeps the last five subframes of every satellite. [`GpsLnav::push`]
//! takes the ten data words of one subframe as a receiver delivers them and gives a
//! [`NavEvent`] when a new ephemeris or the ionosphere parameters are complete. The
//! message of a QZSS satellite has the layout of GPS and goes through the same decoder, as in
//! C (`decode_nav` serves both, `src/rcv/ublox.c:1217-1218`, `decode_frame_eph` has the `sys`
//! argument, `src/rcvraw.c:1015`); the QZSS differences are in the list below.
//!
//! It ports these functions of the reference commit (RTKLIB-EX `62d4677`):
//!
//! - `decode_nav` (`src/rcv/ublox.c:892-924`, GPS and QZSS): the CNAV preamble is skipped, the ten
//!   words lose their six parity bits, the subframe id (bits 43 to 45) selects the
//!   slot of the subframe buffer, subframe 3 starts the ephemeris decoder and
//!   subframes 4 and 5 start the ionosphere decoder;
//! - `decode_eph` (`src/rcv/ublox.c:855-872`): a new record is made only when the
//!   IODE, the IODC, `toe` or `toc` differ from the last record of the satellite
//!   (C without the receiver option `-EPHALL`);
//! - `decode_ionutc` (`src/rcv/ublox.c:874-890`): the slot of the subframe 4 or 5
//!   is cleared after each try, as in `src/rcv/ublox.c:920`;
//! - `decode_frame_eph` (`src/rcvraw.c:1015-1093`) and `decode_frame_ion`
//!   (`src/rcvraw.c:1215-1237`); both are called by `decode_frame`
//!   (`src/rcvraw.c:1282`).
//!
//! The checked source of every bit position and scale factor is the C code at the
//! reference commit: `decode_frame_eph` (`src/rcvraw.c:1015-1093`), `decode_frame_ion`
//! (`src/rcvraw.c:1215-1237`) and the `2^-n` comments of `src/rtklib.h:534-557`. The
//! interface document IS-GPS-200 (section 20.3.3, tables 20-I to 20-III, table 20-X
//! for the ionosphere page, as the task record cites them) was not available:
//! these section numbers are `unknown`, they are only pointers.
//!
//! # Differences from C
//!
//! - The 10-bit week number is made a full week with the `time` argument of
//!   [`GpsLnav::push`], not with the computer clock as C `adjgpsweek`
//!   (`src/rtkcmn.c:2029`) does: a result of the library must not depend on the day
//!   of the run. The formula of `adjgpsweek` is the same, with `time` in the place
//!   of the clock.
//! - The scale factors are exact powers of two, as the `2^-n` comments of C and the
//!   standard say (improvement X1 of the epic). C has `P2_33`, `P2_43` and `P2_55`
//!   (`src/rtklib.h:549`, `554`, `557`) as decimal literals of 16 digits. Their `f64`
//!   values are below the power of two by 1 ulp (`P2_33`), 2 ulp (`P2_43`) and 1 ulp
//!   (`P2_55`). So `e`, `f1`, `f2`, `deln`, `omgd` and `idot` can differ from C by a
//!   few ulp (relative below 1e-15).
//! - C writes RINEX navigation values with 12 significant digits (`outnavf`,
//!   `src/rinex.c:2596-2606`). For some values of these six fields the last printed
//!   digit then differs by 1 unit from the C text: up to about 2 in 10000 values of
//!   `deln` and `idot`, fewer for `e`, `f1` and `omgd`, none for `f2`. Example: `idot`
//!   raw 1558 prints as `.556451749877D-09` from the C value and as
//!   `.556451749878D-09` from the exact value. As numbers, both values are within
//!   half a unit of the last printed digit of the C text, so a check against C
//!   compares numbers with that bound (epic rule X1), not the text.
//! - A subframe id outside 1 to 5 gives `None` here. C returns -1, an error
//!   (`src/rcv/ublox.c:909-912`). The same holds for a word count below 10, which
//!   is an error in both (see `SfrbxDecoder`).
//! - The UTC parameters of the ionosphere page are not read: no type of the library
//!   holds them.
//! - KQ1: the ionosphere and UTC values of a QZSS satellite are not given. C keeps them in
//!   `ion_qzs` and `utc_qzs` (`src/rcv/ublox.c:881-884`), and C SPP reads `ion_qzs` only with
//!   the option `IONOOPT_QZS` (`src/pntpos.c:225-229`), which the library does not have. A
//!   subframe 4 or 5 of a QZSS satellite gives `None`, and its slot is cleared after the
//!   try as C does (`src/rcv/ublox.c:918-921`).
//! - KQ2: a QZSS message of exactly 9 words (the length 52 of the frame, L1S) is not decoded
//!   here: `SfrbxDecoder` gives `Ok(None)`. C sends it to the SBAS decoder
//!   (`src/rcv/ublox.c:1212-1215`, out of scope).
//! - KQ3: the week of a QZSS record is made with the `time` argument, as for GPS; C uses the
//!   computer clock (`src/rcvraw.c:1084`).
//!
//! A QZSS record has the `fit` of C `src/rcvraw.c:1053-1054`: 4 h with the fit flag 1 and 2 h
//! with the flag 0 (GPS: 6 h and 4 h, `src/rcvraw.c:1051-1052`). The state is keyed by the PRN;
//! the GPS PRNs 1 to 32 and the QZSS PRNs 193 to 202 do not overlap
//! (`crates/rtklib2-core/src/sat.rs`).
//!
//! # Example
//!
//! ```
//! use rtklib2_core::sat::{Satellite, System};
//! use rtklib2_core::time::Time;
//! use rtklib2_formats::navmsg::gps_lnav::GpsLnav;
//!
//! let mut decoder = GpsLnav::new();
//! let sat = Satellite::new(System::Gps, 5)?;
//! let time = Time::from_calendar([2026.0, 12.0, 5.0, 0.0, 0.0, 0.0])?;
//! // Ten words that are all zero: the subframe id is 0, so nothing is made.
//! assert!(decoder.push(sat, &[0; 10], time).is_none());
//! # Ok::<(), rtklib2_core::Error>(())
//! ```

use alloc::collections::BTreeMap;

use rtklib2_core::atmos::Klobuchar;
use rtklib2_core::ephemeris::{Ephemeris, GroupDelay};
use rtklib2_core::sat::{Satellite, System};
use rtklib2_core::time::Time;

use super::NavEvent;
use super::bits::{Cursor, SC2RAD, get_bitu, p2_neg, set_bitu, week_of_toe};

/// Number of words of a subframe (C: the loop `i<10`, `src/rcv/ublox.c:905`).
pub const WORDS_PER_SUBFRAME: usize = 10;

/// Number of data bits of a word without the parity bits (C: `24*i`,
/// `src/rcv/ublox.c:906`).
const WORD_DATA_BITS: usize = 24;

/// Number of parity bits at the end of a word (C: `U4(p)>>6`, `src/rcv/ublox.c:906`).
const WORD_PARITY_BITS: u32 = 6;

/// Number of bits of a subframe without parity.
const SUBFRAME_BITS: usize = WORDS_PER_SUBFRAME * WORD_DATA_BITS;

/// Subframe id that starts the ephemeris decoder (C: `id==3`, `src/rcv/ublox.c:915`).
const SUBFRAME_ID_EPH_TRIGGER: u32 = 3;

/// Subframe id of the first page with ionosphere data (C: `id==4`,
/// `src/rcv/ublox.c:918`; `decode_frame_ion` loop `frm=4`, `src/rcvraw.c:1221`).
const SUBFRAME_ID_ION_A: u32 = 4;

/// Subframe id of the second page with ionosphere data (C: `id==5`,
/// `src/rcv/ublox.c:918`; `src/rcvraw.c:1221`).
const SUBFRAME_ID_ION_B: u32 = 5;

/// Number of bytes of a subframe without parity (30, C: `buff[30]`,
/// `src/rcv/ublox.c:894`).
const SUBFRAME_BYTES: usize = SUBFRAME_BITS / 8;

/// Number of subframes that are kept (C: `raw->subfrm[sat-1]` of 150 bytes, ids 1 to
/// 5, `src/rcv/ublox.c:909-913`).
const SUBFRAME_COUNT: usize = 5;

/// Size of the buffer of the five subframes in bytes.
const BUFFER_BYTES: usize = SUBFRAME_COUNT * SUBFRAME_BYTES;

/// A CNAV message starts with this byte in the first data word (C: `PREAMB_CNAV`,
/// `src/rcv/ublox.c:86`). The test is on the top 8 bits of the 32-bit word
/// (`src/rcv/ublox.c:901`). Such a message is skipped.
const PREAMBLE_CNAV: u32 = 0x8B;

/// Shift of the 32-bit word that leaves its top byte (C: `U4(p)>>24`,
/// `src/rcv/ublox.c:901`).
const PREAMBLE_SHIFT: u32 = 24;

/// Bit position of the subframe id in a subframe (the three bits after the 17 bits of
/// the time of week and two flags of the handover word; C: `getbitu(buff,43,3)`,
/// `src/rcv/ublox.c:908`).
const SUBFRAME_ID_AT: usize = 43;

/// Width of the subframe id.
const SUBFRAME_ID_BITS: usize = 3;

/// Bit position of the handover word in a subframe (after the 24 bits of the
/// telemetry word; C: `i=240*0+24`, `src/rcvraw.c:1023`).
const HOW_AT: usize = WORD_DATA_BITS;

/// Bits between the time of week and the subframe id: the alert flag and the
/// anti-spoof flag (C: `i+=17+2`, `src/rcvraw.c:1024`).
const HOW_FLAG_BITS: usize = 2;

/// Bits after the subframe id: the two parity bits that make the word end at a
/// multiple of 24 (C: `i+=3+2`, `src/rcvraw.c:1025`).
const HOW_TAIL_BITS: usize = 2;

/// Width of the time of week of the handover word (truncated, in units of 6 s; C:
/// `getbitu(buff,i,17)*6.0`, `src/rcvraw.c:1024`).
const TOW_BITS: usize = 17;

/// Unit of the truncated time of week (s). C: `*6.0`, `src/rcvraw.c:1024`.
const TOW_UNIT: f64 = 6.0;

/// Unit of `toc` and `toe` (s). C: `*16.0`, `src/rcvraw.c:1034` and `1050`.
const TOC_TOE_UNIT: f64 = 16.0;

/// Reserved bits of subframe 1 between the L2 P data flag and `TGD`: 23 + 24 + 24 +
/// 16 bits (C: `i+= 1+87`, `src/rcvraw.c:1031`).
const SUBFRAME1_RESERVED_BITS: usize = 87;

/// The raw `TGD` value that means "not available" (C: `tgd==-128`,
/// `src/rcvraw.c:1071`).
const TGD_UNAVAILABLE: i32 = -128;

/// Mask of the eight low bits of the IODC that must equal the IODE (C: `0xFF`,
/// `src/rcvraw.c:1079`).
const IODE_MASK: u32 = 0xFF;

/// Number of values of the 10-bit week number (C: `1024`, `src/rtkcmn.c:2034`).
const WEEK_MODULO: i64 = 1024;

/// Earliest week that is used to resolve the week number: 2009/12/1 (C: `1560`,
/// `src/rtkcmn.c:2033`).
const MIN_REFERENCE_WEEK: i64 = 1560;

/// Fit interval (h) of GPS when the fit flag is 0 (C: `getbitu(buff,i,1)?6:4`,
/// `src/rcvraw.c:1052`).
const FIT_SHORT_H: f64 = 4.0;

/// Fit interval (h) of GPS when the fit flag is 1 (`src/rcvraw.c:1052`).
const FIT_LONG_H: f64 = 6.0;

/// Fit interval (h) of QZSS when the fit flag is 0 (C: `getbitu(buff,i,1)?4:2`,
/// `src/rcvraw.c:1054`).
const QZSS_FIT_SHORT_H: f64 = 2.0;

/// Fit interval (h) of QZSS when the fit flag is 1 (`src/rcvraw.c:1054`).
const QZSS_FIT_LONG_H: f64 = 4.0;

/// The page of subframe 4 or 5 with the ionosphere parameters: SV id 56 (C:
/// `getbitu(buff,50,6)!=56`, `src/rcvraw.c:1223`).
const ION_PAGE_SV_ID: u32 = 56;

/// Bit position of the SV id of a page (C: `getbitu(buff,50,6)`, `src/rcvraw.c:1223`).
const PAGE_SV_ID_AT: usize = 50;

/// Width of the SV id of a page.
const PAGE_SV_ID_BITS: usize = 6;

/// Bit position of the data id of a page (C: `getbitu(buff,48,2)`,
/// `src/rcvraw.c:1222`).
const PAGE_DATA_ID_AT: usize = 48;

/// Width of the data id of a page.
const PAGE_DATA_ID_BITS: usize = 2;

/// Data id value for which C skips subframe 5 (`src/rcvraw.c:1222`).
const PAGE_DATA_ID_SKIPPED: u32 = 1;

/// Bit position of the first ionosphere value (C: `int i=56`, `src/rcvraw.c:1224`).
const ION_VALUES_AT: usize = 56;

/// Width of each of the eight ionosphere values (C: `getbits(buff,i,8)`,
/// `src/rcvraw.c:1225-1232`).
const ION_VALUE_BITS: usize = 8;

const P2_5: f64 = p2_neg(5);
const P2_19: f64 = p2_neg(19);
const P2_24: f64 = p2_neg(24);
const P2_27: f64 = p2_neg(27);
const P2_29: f64 = p2_neg(29);
const P2_30: f64 = p2_neg(30);
const P2_31: f64 = p2_neg(31);
const P2_33: f64 = p2_neg(33);
const P2_43: f64 = p2_neg(43);
const P2_55: f64 = p2_neg(55);
/// `2^11`, `2^14`, `2^16` (C: `P2P11`, `P2P14`, `P2P16`, `src/rcvraw.c:64-68`).
const P2P11: f64 = (1_u64 << 11) as f64;
const P2P14: f64 = (1_u64 << 14) as f64;
const P2P16: f64 = (1_u64 << 16) as f64;

/// The group delay `TGD` (s) from the raw 8-bit value. `-128` means "not
/// available" and gives 0. C: `src/rcvraw.c:1071`.
///
/// This is the only place that makes the group delay of the record.
fn group_delay(raw: i32) -> f64 {
    if raw == TGD_UNAVAILABLE {
        0.0
    } else {
        f64::from(raw) * P2_31
    }
}

/// Makes a full GPS week from the 10-bit week number and a time near the receiver
/// time.
///
/// C: `adjgpsweek`, `src/rtkcmn.c:2029-2035`. With `w` the week of `time` (at
/// least 1560) the result is `week + (w - week + 1) / 1024 * 1024`, with the integer
/// division of C (truncation toward zero).
fn full_week(week: u32, time: Time) -> i64 {
    let w = i64::from(time.to_gps_week().0).max(MIN_REFERENCE_WEEK);
    let week = i64::from(week);
    week + (w - week + 1) / WEEK_MODULO * WEEK_MODULO
}

/// The five subframes of one satellite, 30 bytes each, without parity.
type Subframes = [u8; BUFFER_BYTES];

/// Reads the handover word at the cursor: the truncated time of week (s) and the
/// subframe id. C: `src/rcvraw.c:1024-1025`.
fn read_how(cursor: &mut Cursor<'_>) -> Option<(f64, u32)> {
    let tow = f64::from(cursor.unsigned(TOW_BITS)?) * TOW_UNIT;
    cursor.skip(HOW_FLAG_BITS);
    let id = cursor.unsigned(SUBFRAME_ID_BITS)?;
    cursor.skip(HOW_TAIL_BITS);
    Some((tow, id))
}

/// Decodes the ephemeris of `satellite` from the subframes 1 to 3.
///
/// C: `decode_frame_eph`, `src/rcvraw.c:1015-1093`, for GPS and QZSS. Gives `None` when the
/// subframe ids of the slots are not 1, 2 and 3, or when the IODE of subframe 2, the
/// IODE of subframe 3 and the low eight bits of the IODC are not equal (C: `return
/// 0`, `src/rcvraw.c:1074-1083`). `time` resolves the 10-bit week number, see the
/// module documentation.
fn decode_ephemeris(subframes: &Subframes, satellite: Satellite, time: Time) -> Option<Ephemeris> {
    // Subframe 1. Widths and scale factors: C code as cited above, C lines
    // `src/rcvraw.c:1023-1037`.
    let mut c = Cursor::at(subframes, HOW_AT);
    let (tow1, id1) = read_how(&mut c)?;
    let week = c.unsigned(10)?;
    let code = c.unsigned(2)?;
    let sva = c.unsigned(4)?;
    let svh = c.unsigned(6)?;
    let iodc0 = c.unsigned(2)?;
    let flag = c.unsigned(1)?;
    c.skip(SUBFRAME1_RESERVED_BITS);
    let tgd = c.signed(8)?;
    let iodc1 = c.unsigned(8)?;
    let toc = f64::from(c.unsigned(16)?) * TOC_TOE_UNIT;
    let f2 = f64::from(c.signed(8)?) * P2_55;
    let f1 = f64::from(c.signed(16)?) * P2_43;
    let f0 = f64::from(c.signed(22)?) * P2_31;

    // Subframe 2 (`src/rcvraw.c:1039-1054`).
    let mut c = Cursor::at(subframes, SUBFRAME_BITS + HOW_AT);
    let (_, id2) = read_how(&mut c)?;
    let iode = c.unsigned(8)?;
    let crs = f64::from(c.signed(16)?) * P2_5;
    let deln = f64::from(c.signed(16)?) * P2_43 * SC2RAD;
    let m0 = f64::from(c.signed(32)?) * P2_31 * SC2RAD;
    let cuc = f64::from(c.signed(16)?) * P2_29;
    let e = f64::from(c.unsigned(32)?) * P2_33;
    let cus = f64::from(c.signed(16)?) * P2_29;
    let sqrt_a = f64::from(c.unsigned(32)?) * P2_19;
    let toes = f64::from(c.unsigned(16)?) * TOC_TOE_UNIT;
    let fit_flag = c.unsigned(1)? == 1;
    let fit = match (satellite.system(), fit_flag) {
        (System::Qzss, true) => QZSS_FIT_LONG_H,
        (System::Qzss, false) => QZSS_FIT_SHORT_H,
        (_, true) => FIT_LONG_H,
        (_, false) => FIT_SHORT_H,
    };

    // Subframe 3 (`src/rcvraw.c:1056-1067`).
    let mut c = Cursor::at(subframes, 2 * SUBFRAME_BITS + HOW_AT);
    let (_, id3) = read_how(&mut c)?;
    let cic = f64::from(c.signed(16)?) * P2_29;
    let omg0 = f64::from(c.signed(32)?) * P2_31 * SC2RAD;
    let cis = f64::from(c.signed(16)?) * P2_29;
    let i0 = f64::from(c.signed(32)?) * P2_31 * SC2RAD;
    let crc = f64::from(c.signed(16)?) * P2_5;
    let omg = f64::from(c.signed(32)?) * P2_31 * SC2RAD;
    let omgd = f64::from(c.signed(24)?) * P2_43 * SC2RAD;
    let iode3 = c.unsigned(8)?;
    let idot = f64::from(c.signed(14)?) * P2_43 * SC2RAD;

    let iodc = (iodc0 << 8) + iodc1;

    // test subframe ids
    if (id1, id2, id3) != (1, 2, 3) {
        return None;
    }
    // test iode and iodc consistency
    if iode3 != iode || iode3 != (iodc & IODE_MASK) {
        return None;
    }

    let week = full_week(week, time);
    let ttr = Time::from_gps_week(i32::try_from(week).ok()?, tow1).ok()?;
    let week = i32::try_from(week_of_toe(week, tow1, toes)).ok()?;
    let toe = Time::from_gps_week(week, toes).ok()?;
    let toc = Time::from_gps_week(week, toc).ok()?;

    Some(Ephemeris {
        satellite,
        iode: i32::try_from(iode).ok()?,
        iodc: i32::try_from(iodc).ok()?,
        sva: u8::try_from(sva).ok()?,
        svh,
        week,
        code: i32::try_from(code).ok()?,
        flag: i32::try_from(flag).ok()?,
        toe,
        toc,
        ttr,
        a: sqrt_a * sqrt_a,
        e,
        i0,
        omg0,
        omg,
        m0,
        deln,
        omgd,
        idot,
        crc,
        crs,
        cuc,
        cus,
        cic,
        cis,
        toes,
        fit,
        f0,
        f1,
        f2,
        group_delay: GroupDelay::Tgd(group_delay(tgd)),
    })
}

/// Decodes the ionosphere parameters from the subframes 4 and 5.
///
/// C: `decode_frame_ion`, `src/rcvraw.c:1215-1237`. The function looks at the slot
/// of subframe 4 and then at the slot of subframe 5 and uses the first one that
/// holds the page with SV id 56. C skips the slot of subframe 5 when its data id is
/// 1 (`src/rcvraw.c:1222`). The values are `alpha` (`ion[0..4]`) and `beta`
/// (`ion[4..8]`). Gives `None` when no slot holds such a page.
fn decode_klobuchar(subframes: &Subframes) -> Option<Klobuchar> {
    for frame in [SUBFRAME_ID_ION_A, SUBFRAME_ID_ION_B] {
        let start = (usize::try_from(frame).ok()? - 1) * SUBFRAME_BYTES;
        let buff = &subframes[start..start + SUBFRAME_BYTES];
        if frame == SUBFRAME_ID_ION_B
            && get_bitu(buff, PAGE_DATA_ID_AT, PAGE_DATA_ID_BITS)? == PAGE_DATA_ID_SKIPPED
        {
            continue;
        }
        if get_bitu(buff, SUBFRAME_ID_AT, SUBFRAME_ID_BITS)? != frame
            || get_bitu(buff, PAGE_SV_ID_AT, PAGE_SV_ID_BITS)? != ION_PAGE_SV_ID
        {
            continue;
        }
        let mut c = Cursor::at(buff, ION_VALUES_AT);
        let mut value =
            |scale: f64| -> Option<f64> { Some(f64::from(c.signed(ION_VALUE_BITS)?) * scale) };
        let alpha = [value(P2_30)?, value(P2_27)?, value(P2_24)?, value(P2_24)?];
        let beta = [value(P2P11)?, value(P2P14)?, value(P2P16)?, value(P2P16)?];
        return Some(Klobuchar { alpha, beta });
    }
    None
}

/// Decoder state of the GPS and QZSS LNAV message: the subframe buffer and the last
/// ephemeris of every satellite. The state is keyed by the PRN; the PRNs of GPS and of QZSS do
/// not overlap, so one decoder serves both.
#[derive(Clone, Debug, Default)]
pub struct GpsLnav {
    /// C: `raw->subfrm`, indexed here by the PRN.
    subframes: BTreeMap<u8, Subframes>,
    /// C: `raw->nav.eph`, indexed here by the PRN.
    last: BTreeMap<u8, Ephemeris>,
}

impl GpsLnav {
    /// A decoder with no data.
    pub fn new() -> GpsLnav {
        GpsLnav::default()
    }

    /// Takes the ten words of one subframe of `satellite` (GPS or QZSS; a satellite of another
    /// system gives `None`).
    ///
    /// Each word is a 32-bit value that holds the 24 data bits and the six parity bits
    /// of the message word in its low 30 bits, as UBX-RXM-SFRBX delivers it. C:
    /// `decode_nav`, `src/rcv/ublox.c:892-924`. The parity bits are not checked (C
    /// does not check them).
    ///
    /// - A first word whose top byte is `0x8B` is the preamble of a CNAV message:
    ///   nothing is made (`src/rcv/ublox.c:901-904`).
    /// - A subframe id outside 1 to 5 gives `None` and the buffer stays as it is. C
    ///   returns -1, an error, there (`src/rcv/ublox.c:909-912`).
    /// - Subframe 3 starts the ephemeris decoder: the result is a
    ///   [`NavEvent::Ephemeris`] when subframes 1, 2 and 3 are consistent and the
    ///   record differs from the last one of the satellite in the IODE, the IODC,
    ///   `toe` or `toc` (`src/rcv/ublox.c:861-866`).
    /// - Subframe 4 or 5 starts the ionosphere decoder: the result is a
    ///   [`NavEvent::Klobuchar`] when a slot holds the page with SV id 56. The slot of
    ///   the subframe that came in is cleared after the try, with or without a result
    ///   (`src/rcv/ublox.c:918-921`). A QZSS satellite gives `None` and its slot is cleared
    ///   (KQ1).
    ///
    /// `time` resolves the 10-bit week number, see the module documentation.
    pub fn push(
        &mut self,
        satellite: Satellite,
        words: &[u32; WORDS_PER_SUBFRAME],
        time: Time,
    ) -> Option<NavEvent> {
        if satellite.system() != System::Gps && satellite.system() != System::Qzss {
            return None;
        }
        if words[0] >> PREAMBLE_SHIFT == PREAMBLE_CNAV {
            return None;
        }
        let mut subframe = [0_u8; SUBFRAME_BYTES];
        for (index, word) in words.iter().enumerate() {
            set_bitu(
                &mut subframe,
                WORD_DATA_BITS * index,
                WORD_DATA_BITS,
                word >> WORD_PARITY_BITS,
            )?;
        }
        let id = get_bitu(&subframe, SUBFRAME_ID_AT, SUBFRAME_ID_BITS)?;
        if !(1..=u32::try_from(SUBFRAME_COUNT).ok()?).contains(&id) {
            return None;
        }
        let slot = (usize::try_from(id).ok()? - 1) * SUBFRAME_BYTES;
        let buffer = self
            .subframes
            .entry(satellite.prn())
            .or_insert([0_u8; BUFFER_BYTES]);
        buffer[slot..slot + SUBFRAME_BYTES].copy_from_slice(&subframe);

        if id == SUBFRAME_ID_EPH_TRIGGER {
            let eph = decode_ephemeris(buffer, satellite, time)?;
            if let Some(last) = self.last.get(&satellite.prn())
                && eph.iode == last.iode
                && eph.iodc == last.iodc
                && eph.toe - last.toe == 0.0
                && eph.toc - last.toc == 0.0
            {
                return None;
            }
            self.last.insert(satellite.prn(), eph.clone());
            return Some(NavEvent::Ephemeris(eph));
        }
        if id == SUBFRAME_ID_ION_A || id == SUBFRAME_ID_ION_B {
            // KQ1: no ionosphere values of QZSS; the slot is cleared as C does.
            let klobuchar = if satellite.system() == System::Gps {
                decode_klobuchar(buffer)
            } else {
                None
            };
            buffer[slot..slot + SUBFRAME_BYTES].fill(0);
            return klobuchar.map(NavEvent::Klobuchar);
        }
        None
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    // The test vectors are made by an encoder that is written here from the bit
    // positions of C `decode_frame_eph` and `decode_frame_ion` (`src/rcvraw.c:1015-1093`,
    // `1215-1237`), as word number and bit number inside the word, both counted from 1
    // (the six parity bits of each word are not part of the 24 bits). It does not use
    // the constants of the decoder. The expected values are the chosen integers times
    // the exact power of two 2^-n (the `2^-n` comments of `src/rtklib.h:534-557`);
    // semi-circle fields are also times pi = 3.1415926535898 (`SC2RAD`,
    // `src/rtklib.h:90`).

    /// The value of `SC2RAD` (`src/rtklib.h:90`), the pi of the GPS interface document.
    #[allow(
        clippy::approx_constant,
        reason = "the value is the pi of the GPS interface document that C SC2RAD uses (src/rtklib.h:90), not core::f64::consts::PI"
    )]
    const PI_GPS: f64 = 3.1415926535898;

    /// Junk that is put in the six parity bits of every word. The decoder must drop it.
    const PARITY_JUNK: u32 = 0b10_1101;

    /// The bits of one subframe, 240 data bits.
    struct Subframe {
        bits: [bool; 240],
    }

    impl Subframe {
        /// A subframe with the telemetry word (preamble 10001011) and the handover
        /// word (time of week count, alert and anti-spoof flags, subframe id).
        fn new(tow_count: i64, id: i64) -> Subframe {
            let mut s = Subframe { bits: [false; 240] };
            s.put(1, 1, 8, 0x8B);
            s.put(2, 1, 17, tow_count);
            s.put(2, 18, 1, 1);
            s.put(2, 19, 1, 0);
            s.put(2, 20, 3, id);
            // bits 23 and 24 of the handover word are parity bits: junk
            s.put(2, 23, 2, 0b10);
            s
        }

        /// Puts `value` (two's complement for a negative one) in `width` bits that
        /// start at bit `first` (1 to 24) of word `word` (1 to 10); a field may run
        /// into the next words.
        fn put(&mut self, word: usize, first: usize, width: usize, value: i64) {
            let start = (word - 1) * 24 + (first - 1);
            for k in 0..width {
                self.bits[start + k] = (value >> (width - 1 - k)) & 1 == 1;
            }
        }

        /// The ten words as a receiver delivers them: 24 data bits, then six parity
        /// bits, in the low 30 bits. The two top bits are 0 in the first word and
        /// junk in the others.
        fn words(&self) -> [u32; 10] {
            let mut words = [0_u32; 10];
            for (n, word) in words.iter_mut().enumerate() {
                let mut data = 0_u32;
                for k in 0..24 {
                    data = (data << 1) | u32::from(self.bits[n * 24 + k]);
                }
                let top = if n == 0 { 0 } else { 0b10 };
                *word = (top << 30) | (data << 6) | PARITY_JUNK;
            }
            words
        }
    }

    /// The chosen integers of the three subframes of an ephemeris. `*_raw` fields are
    /// the integers that the message carries.
    #[derive(Clone)]
    struct Params {
        tow1_count: i64,
        week_bits: i64,
        code: i64,
        ura: i64,
        health: i64,
        iodc: i64,
        l2p_flag: i64,
        tgd_raw: i64,
        toc_raw: i64,
        af2_raw: i64,
        af1_raw: i64,
        af0_raw: i64,
        iode2: i64,
        crs_raw: i64,
        deln_raw: i64,
        m0_raw: i64,
        cuc_raw: i64,
        e_raw: i64,
        cus_raw: i64,
        sqrt_a_raw: i64,
        toe_raw: i64,
        fit_flag: i64,
        cic_raw: i64,
        omg0_raw: i64,
        cis_raw: i64,
        i0_raw: i64,
        crc_raw: i64,
        omg_raw: i64,
        omgd_raw: i64,
        iode3: i64,
        idot_raw: i64,
    }

    fn params() -> Params {
        Params {
            tow1_count: 100_000, // 600000 s
            week_bits: 399,
            code: 1,
            ura: 3,
            health: 5,
            iodc: 0x2A5, // low byte 0xA5
            l2p_flag: 1,
            tgd_raw: -77,
            toc_raw: 30_000, // 480000 s
            af2_raw: -3,
            af1_raw: -1234,
            af0_raw: -50_000,
            iode2: 0xA5,
            crs_raw: -1000,
            deln_raw: 1234,
            m0_raw: -123_456_789,
            cuc_raw: -321,
            e_raw: 123_456_789,
            cus_raw: 4567,
            sqrt_a_raw: 2_702_000_000,
            toe_raw: 30_000, // 480000 s
            fit_flag: 1,
            cic_raw: 77,
            omg0_raw: -1_000_000_000,
            cis_raw: -88,
            i0_raw: 1_600_000_000,
            crc_raw: 3000,
            omg_raw: 1_234_567_890,
            omgd_raw: -234_567,
            iode3: 0xA5,
            idot_raw: -2000,
        }
    }

    impl Params {
        /// Subframe 1 (words 3 to 10).
        fn sf1(&self) -> [u32; 10] {
            let mut s = Subframe::new(self.tow1_count, 1);
            s.put(3, 1, 10, self.week_bits);
            s.put(3, 11, 2, self.code);
            s.put(3, 13, 4, self.ura);
            s.put(3, 17, 6, self.health);
            s.put(3, 23, 2, self.iodc >> 8);
            s.put(4, 1, 1, self.l2p_flag);
            s.put(7, 17, 8, self.tgd_raw);
            s.put(8, 1, 8, self.iodc & 0xFF);
            s.put(8, 9, 16, self.toc_raw);
            s.put(9, 1, 8, self.af2_raw);
            s.put(9, 9, 16, self.af1_raw);
            s.put(10, 1, 22, self.af0_raw);
            s.words()
        }

        /// Subframe 2.
        fn sf2(&self) -> [u32; 10] {
            let mut s = Subframe::new(self.tow1_count + 1, 2);
            s.put(3, 1, 8, self.iode2);
            s.put(3, 9, 16, self.crs_raw);
            s.put(4, 1, 16, self.deln_raw);
            s.put(4, 17, 32, self.m0_raw);
            s.put(6, 1, 16, self.cuc_raw);
            s.put(6, 17, 32, self.e_raw);
            s.put(8, 1, 16, self.cus_raw);
            s.put(8, 17, 32, self.sqrt_a_raw);
            s.put(10, 1, 16, self.toe_raw);
            s.put(10, 17, 1, self.fit_flag);
            s.words()
        }

        /// Subframe 3.
        fn sf3(&self) -> [u32; 10] {
            let mut s = Subframe::new(self.tow1_count + 2, 3);
            s.put(3, 1, 16, self.cic_raw);
            s.put(3, 17, 32, self.omg0_raw);
            s.put(5, 1, 16, self.cis_raw);
            s.put(5, 17, 32, self.i0_raw);
            s.put(7, 1, 16, self.crc_raw);
            s.put(7, 17, 32, self.omg_raw);
            s.put(9, 1, 24, self.omgd_raw);
            s.put(10, 1, 8, self.iode3);
            s.put(10, 9, 14, self.idot_raw);
            s.words()
        }
    }

    /// The ionosphere page (subframe `id` 4 or 5, SV id and data id as given) with
    /// the chosen integers alpha 0 to 3 and beta 0 to 3 (words 3 to 5).
    fn ion_page(id: i64, data_id: i64, sv_id: i64, alpha: [i64; 4], beta: [i64; 4]) -> [u32; 10] {
        let mut s = Subframe::new(1000, id);
        s.put(3, 1, 2, data_id);
        s.put(3, 3, 6, sv_id);
        s.put(3, 9, 8, alpha[0]);
        s.put(3, 17, 8, alpha[1]);
        s.put(4, 1, 8, alpha[2]);
        s.put(4, 9, 8, alpha[3]);
        s.put(4, 17, 8, beta[0]);
        s.put(5, 1, 8, beta[1]);
        s.put(5, 9, 8, beta[2]);
        s.put(5, 17, 8, beta[3]);
        s.words()
    }

    const ALPHA: [i64; 4] = [12, -3, -7, 100];
    const BETA: [i64; 4] = [50, -60, 70, -128];

    fn gps(prn: u8) -> Satellite {
        Satellite::new(System::Gps, prn).unwrap()
    }

    /// Words of a consistent set of the subframes 1 to 3 and of an ionosphere page,
    /// for the tests of the UBX dispatch: the IODE is 0xA5, the IODC is 0x2A5, the
    /// health is 5, the week bits are 399.
    pub(crate) fn sample_words() -> ([u32; 10], [u32; 10], [u32; 10], [u32; 10]) {
        let p = params();
        (p.sf1(), p.sf2(), p.sf3(), ion_page(4, 2, 56, ALPHA, BETA))
    }

    /// 2026/12/05 12:00:00. Hand calculation: the calendar gives 17135 days from
    /// 1980/01/06 to 2026/12/05; 17135 = 2447 * 7 + 6, so this is GPS week 2447, day 6
    /// (Saturday). The assert checks the library against this value.
    pub(crate) fn now() -> Time {
        let time = Time::from_calendar([2026.0, 12.0, 5.0, 12.0, 0.0, 0.0]).unwrap();
        assert_eq!(time.to_gps_week().0, 2447);
        time
    }

    fn two(n: i32) -> f64 {
        2.0_f64.powi(n)
    }

    /// The integer `raw` times the exact power of two `2^n` (the integer and the power
    /// are exact in `f64`, so the product is exact).
    fn scaled(raw: i64, n: i32) -> f64 {
        raw as f64 * two(n)
    }

    /// A semi-circle field: the scaled integer times pi (one rounding, as in C
    /// `getbits(...)*P2_n*SC2RAD`, `src/rcvraw.c:1044-1067`).
    fn semicircles(raw: i64, n: i32) -> f64 {
        scaled(raw, n) * PI_GPS
    }

    /// Checks every field of `eph` against the integers of `p` with `assert_eq!`: the
    /// expected values are written here from the C lines `src/rcvraw.c:1023-1071`
    /// (bit widths, `2^-n` scales, `*6.0`, `*16.0`, `fit`, `TGD`). `week` is the week
    /// of `ttr`, `toe` and `toc` (the cases of this module do not move it).
    fn assert_fields(eph: &Ephemeris, p: &Params, week: i32) {
        assert_eq!(eph.iode, p.iode2 as i32);
        assert_eq!(eph.iodc, p.iodc as i32);
        assert_eq!(eph.sva, p.ura as u8);
        assert_eq!(eph.svh, p.health as u32);
        assert_eq!(eph.code, p.code as i32);
        assert_eq!(eph.flag, p.l2p_flag as i32);
        assert_eq!(eph.week, week);
        assert_eq!(eph.fit, if p.fit_flag == 1 { 6.0 } else { 4.0 });
        let toes = p.toe_raw as f64 * 16.0;
        assert_eq!(eph.toes, toes);
        assert_eq!(
            eph.ttr,
            Time::from_gps_week(week, p.tow1_count as f64 * 6.0).unwrap()
        );
        assert_eq!(eph.toe, Time::from_gps_week(week, toes).unwrap());
        assert_eq!(
            eph.toc,
            Time::from_gps_week(week, p.toc_raw as f64 * 16.0).unwrap()
        );

        assert_eq!(eph.group_delay, GroupDelay::Tgd(scaled(p.tgd_raw, -31)));
        assert_eq!(eph.f2, scaled(p.af2_raw, -55));
        assert_eq!(eph.f1, scaled(p.af1_raw, -43));
        assert_eq!(eph.f0, scaled(p.af0_raw, -31));
        assert_eq!(eph.crs, scaled(p.crs_raw, -5));
        assert_eq!(eph.deln, semicircles(p.deln_raw, -43));
        assert_eq!(eph.m0, semicircles(p.m0_raw, -31));
        assert_eq!(eph.cuc, scaled(p.cuc_raw, -29));
        assert_eq!(eph.e, scaled(p.e_raw, -33));
        assert_eq!(eph.cus, scaled(p.cus_raw, -29));
        let sqrt_a = scaled(p.sqrt_a_raw, -19);
        assert_eq!(eph.a, sqrt_a * sqrt_a);
        assert_eq!(eph.cic, scaled(p.cic_raw, -29));
        assert_eq!(eph.omg0, semicircles(p.omg0_raw, -31));
        assert_eq!(eph.cis, scaled(p.cis_raw, -29));
        assert_eq!(eph.i0, semicircles(p.i0_raw, -31));
        assert_eq!(eph.crc, scaled(p.crc_raw, -5));
        assert_eq!(eph.omg, semicircles(p.omg_raw, -31));
        assert_eq!(eph.omgd, semicircles(p.omgd_raw, -43));
        assert_eq!(eph.idot, semicircles(p.idot_raw, -43));
    }

    fn push_all(decoder: &mut GpsLnav, prn: u8, p: &Params) -> Option<NavEvent> {
        assert!(decoder.push(gps(prn), &p.sf1(), now()).is_none());
        assert!(decoder.push(gps(prn), &p.sf2(), now()).is_none());
        decoder.push(gps(prn), &p.sf3(), now())
    }

    fn ephemeris(event: Option<NavEvent>) -> Ephemeris {
        match event {
            Some(NavEvent::Ephemeris(eph)) => eph,
            other => panic!("expected an ephemeris, got {other:?}"),
        }
    }

    /// Outcome rule 1: every field equals the chosen integer times the exact power of
    /// two of the C comments (`src/rcvraw.c:1023-1067`, `src/rtklib.h:534-557`),
    /// compared with `assert_eq!`. Exact equality holds: both sides make the exact
    /// product of the integer and the power of two, and then one product with pi.
    /// Week: the week bits 399 at the time of week 2447 give 2447 (see
    /// `week_number_is_resolved_with_the_given_time`); `toes` 480000 s is within half a
    /// week of `tow1` 600000 s, so the week stays.
    #[test]
    fn ephemeris_fields_are_integers_times_scale() {
        let p = params();
        let eph = ephemeris(push_all(&mut GpsLnav::new(), 5, &p));
        assert_eq!(eph.satellite, gps(5));
        assert_fields(&eph, &p, 2447);
    }

    /// A second set of integers for the sign and the top bit of every field (a swap
    /// of `get_bits` and `get_bitu` on any field changes a value). All signed fields
    /// are negative, each with a value of its own; the unsigned fields have their top
    /// bit set: `tow1` count 100000 > 2^16; week bits 600 >= 2^9; code 3; URA index 15
    /// (stays 15, comment 19095 of RR-28); health 33 = 0b10_0001; IODC 0x3F1 with the
    /// IODE 0xF1; `e` 3_000_000_000 > 2^31; `sqrt_a` 3_500_000_000 > 2^31; `toe` and
    /// `toc` 36000 > 2^15.
    ///
    /// Week by hand: the time is in week 2447; bits 600 give 600 + (2447 - 600 + 1) /
    /// 1024 * 1024 = 600 + 1024 = 1624. `tow1` is 100000 * 6 = 600000 s; `toes` and
    /// `toc` are 36000 * 16 = 576000 s. The limits are 600000 - 302400 = 297600 and
    /// 600000 + 302400 = 902400; 576000 is between them, so the week stays 1624.
    #[test]
    fn negative_signed_and_top_bit_unsigned_fields() {
        let p = Params {
            tow1_count: 100_000,
            week_bits: 600,
            code: 3,
            ura: 15,
            health: 0b10_0001,
            iodc: 0x3F1,
            l2p_flag: 0,
            tgd_raw: -100,
            toc_raw: 36_000,
            af2_raw: -7,
            af1_raw: -20_000,
            af0_raw: -2_000_000,
            iode2: 0xF1,
            crs_raw: -30_000,
            deln_raw: -12_345,
            m0_raw: -2_000_000_000,
            cuc_raw: -2222,
            e_raw: 3_000_000_000,
            cus_raw: -3333,
            sqrt_a_raw: 3_500_000_000,
            toe_raw: 36_000,
            fit_flag: 0,
            cic_raw: -4444,
            omg0_raw: -1_500_000_000,
            cis_raw: -5555,
            i0_raw: -1_700_000_000,
            crc_raw: -6666,
            omg_raw: -1_300_000_000,
            omgd_raw: -7_000_000,
            iode3: 0xF1,
            idot_raw: -8000,
        };
        let eph = ephemeris(push_all(&mut GpsLnav::new(), 5, &p));
        assert_fields(&eph, &p, 1624);
        assert_eq!((eph.sva, eph.svh, eph.code, eph.fit), (15, 33, 3, 4.0));
    }

    /// Source: `src/rcvraw.c:1071`: `TGD` -128 is "not available" and gives 0. The
    /// fit flag 0 gives 4 hours (`src/rcvraw.c:1052`).
    #[test]
    fn unavailable_tgd_and_short_fit() {
        let p = Params {
            tgd_raw: -128,
            fit_flag: 0,
            ..params()
        };
        let eph = ephemeris(push_all(&mut GpsLnav::new(), 5, &p));
        assert_eq!(eph.group_delay, GroupDelay::Tgd(0.0));
        assert_eq!(eph.fit, 4.0);
        // -127 is a value: -127 * 2^-31
        let p = Params {
            tgd_raw: -127,
            ..params()
        };
        let eph = ephemeris(push_all(&mut GpsLnav::new(), 5, &p));
        assert_eq!(eph.group_delay, GroupDelay::Tgd(-127.0 * two(-31)));
    }

    /// Outcome rule 1: the ionosphere page gives the eight Klobuchar values. Scales:
    /// alpha 2^-30, 2^-27, 2^-24, 2^-24 and beta 2^11, 2^14, 2^16, 2^16 (C:
    /// `src/rcvraw.c:1225-1232`).
    #[test]
    fn ion_page_gives_klobuchar() {
        let mut decoder = GpsLnav::new();
        let event = decoder.push(gps(5), &ion_page(4, 2, 56, ALPHA, BETA), now());
        let Some(NavEvent::Klobuchar(k)) = event else {
            panic!("expected Klobuchar, got {event:?}");
        };
        let alpha_scale = [two(-30), two(-27), two(-24), two(-24)];
        let beta_scale = [two(11), two(14), two(16), two(16)];
        for n in 0..4 {
            assert_eq!(k.alpha[n], ALPHA[n] as f64 * alpha_scale[n], "alpha {n}");
            assert_eq!(k.beta[n], BETA[n] as f64 * beta_scale[n], "beta {n}");
        }
    }

    /// Source: `decode_nav`, `src/rcv/ublox.c:901-904`: a first word with the top byte
    /// 0x8B is a CNAV message and is skipped. The same words without the preamble give
    /// the ephemeris.
    #[test]
    fn cnav_preamble_is_skipped() {
        let p = params();
        let mut decoder = GpsLnav::new();
        assert!(decoder.push(gps(5), &p.sf1(), now()).is_none());
        assert!(decoder.push(gps(5), &p.sf2(), now()).is_none());
        let mut cnav = p.sf3();
        cnav[0] = 0x8B00_0000 | (cnav[0] & 0x00ff_ffff);
        assert!(decoder.push(gps(5), &cnav, now()).is_none());
        // the skipped message did not change a slot: the real subframe 3 gives the
        // ephemeris
        assert!(matches!(
            decoder.push(gps(5), &p.sf3(), now()),
            Some(NavEvent::Ephemeris(_))
        ));
        // a top byte that is not 0x8B is not skipped: 0x8A in the first word
        let mut other = p.sf3();
        other[0] = (other[0] & 0x00ff_ffff) | 0x8A00_0000;
        let mut decoder = GpsLnav::new();
        decoder.push(gps(5), &p.sf1(), now());
        decoder.push(gps(5), &p.sf2(), now());
        assert!(decoder.push(gps(5), &other, now()).is_some());
    }

    /// Source: `decode_nav`, `src/rcv/ublox.c:909-912`: the id must be 1 to 5. Ids 0
    /// and 6 give nothing and change no slot (the page below would give an ephemeris).
    #[test]
    fn subframe_id_zero_and_six_are_rejected() {
        let p = params();
        for id in [0_i64, 6, 7] {
            let mut decoder = GpsLnav::new();
            decoder.push(gps(5), &p.sf1(), now());
            decoder.push(gps(5), &p.sf2(), now());
            let mut s = Subframe::new(p.tow1_count + 2, id);
            s.put(10, 1, 8, p.iode3);
            assert!(decoder.push(gps(5), &s.words(), now()).is_none(), "id {id}");
            // no slot changed: the real subframe 3 still gives the first ephemeris
            assert!(decoder.push(gps(5), &p.sf3(), now()).is_some(), "id {id}");
        }
        // ids 1 to 5 are accepted: a page with id 4 or 5 and another SV id gives
        // nothing, but it is not an error and clears its slot
        let mut decoder = GpsLnav::new();
        assert!(
            decoder
                .push(gps(5), &ion_page(4, 2, 25, ALPHA, BETA), now())
                .is_none()
        );
    }

    /// Source: `decode_eph`, `src/rcv/ublox.c:861-868`: no second record for the same
    /// IODE, IODC, `toe` and `toc` (line 861 is the test of the receiver option
    /// `-EPHALL`, 862-865 the four comparisons, 868 the store); a change in any one of
    /// them gives a record.
    #[test]
    fn same_data_gives_no_second_event() {
        let p = params();
        let mut decoder = GpsLnav::new();
        assert!(push_all(&mut decoder, 5, &p).is_some());
        // subframe 3 again, and the whole set again
        assert!(decoder.push(gps(5), &p.sf3(), now()).is_none());
        assert!(push_all(&mut decoder, 5, &p).is_none());
        // another satellite has its own state
        assert!(push_all(&mut decoder, 6, &p).is_some());
    }

    /// Source: `decode_eph`, `src/rcv/ublox.c:861-868`: the IODE differs, so the record
    /// is stored and returned (the comparison at 862 is false).
    #[test]
    fn a_new_iode_gives_one_event() {
        let p = params();
        let mut decoder = GpsLnav::new();
        assert!(push_all(&mut decoder, 5, &p).is_some());
        let next = Params {
            iodc: 0x2A6,
            iode2: 0xA6,
            iode3: 0xA6,
            ..p
        };
        let eph = ephemeris(push_all(&mut decoder, 5, &next));
        assert_eq!((eph.iode, eph.iodc), (0xA6, 0x2A6));
        assert!(decoder.push(gps(5), &next.sf3(), now()).is_none());
    }

    /// Each of IODC (with the same low byte), `toc` and `toe` alone makes a record.
    #[test]
    fn iodc_toc_and_toe_each_make_a_record() {
        let p = params();
        // IODC high bits only: 0x2A5 -> 0x0A5, the low byte (the IODE) is the same
        let mut d = GpsLnav::new();
        assert!(push_all(&mut d, 5, &p).is_some());
        let q = Params {
            iodc: 0x0A5,
            ..p.clone()
        };
        assert!(d.push(gps(5), &q.sf1(), now()).is_none());
        assert!(d.push(gps(5), &q.sf3(), now()).is_some());
        // toc only
        let mut d = GpsLnav::new();
        assert!(push_all(&mut d, 5, &p).is_some());
        let q = Params {
            toc_raw: 30_001,
            ..p.clone()
        };
        assert!(d.push(gps(5), &q.sf1(), now()).is_none());
        assert!(d.push(gps(5), &q.sf3(), now()).is_some());
        // toe only
        let mut d = GpsLnav::new();
        assert!(push_all(&mut d, 5, &p).is_some());
        let q = Params {
            toe_raw: 30_001,
            ..p.clone()
        };
        assert!(d.push(gps(5), &q.sf2(), now()).is_none());
        assert!(d.push(gps(5), &q.sf3(), now()).is_some());
    }

    /// Source: `decode_frame_eph`, `src/rcvraw.c:1074-1083`: the three slots must hold
    /// the ids 1, 2 and 3, and IODE (subframe 2), IODE (subframe 3) and the low byte of
    /// the IODC must be equal. Otherwise there is no record.
    #[test]
    fn inconsistent_subframes_give_nothing() {
        let p = params();
        // subframe 3 alone: the slots 1 and 2 are empty, their ids are 0
        assert!(GpsLnav::new().push(gps(5), &p.sf3(), now()).is_none());
        // subframes 2 and 3 only
        let mut d = GpsLnav::new();
        d.push(gps(5), &p.sf2(), now());
        assert!(d.push(gps(5), &p.sf3(), now()).is_none());
        // IODE of subframe 3 differs
        let q = Params {
            iode3: 0xA6,
            ..p.clone()
        };
        assert!(push_all(&mut GpsLnav::new(), 5, &q).is_none());
        // IODE of subframe 2 differs
        let q = Params {
            iode2: 0xA6,
            ..p.clone()
        };
        assert!(push_all(&mut GpsLnav::new(), 5, &q).is_none());
        // low byte of the IODC differs
        let q = Params {
            iodc: 0x2A6,
            ..p.clone()
        };
        assert!(push_all(&mut GpsLnav::new(), 5, &q).is_none());
    }

    /// Source: `decode_frame_ion`, `src/rcvraw.c:1221-1223`: a page of subframe 4 or 5
    /// that is not SV id 56 gives nothing; for subframe 5 the data id 1 is skipped
    /// (`src/rcvraw.c:1222`) and every other data id is used. The slot of the subframe
    /// is cleared after the try (`src/rcv/ublox.c:920`).
    #[test]
    fn other_pages_give_nothing() {
        let mut d = GpsLnav::new();
        for sv_id in [0, 25, 55, 57, 63] {
            assert!(
                d.push(gps(5), &ion_page(4, 2, sv_id, ALPHA, BETA), now())
                    .is_none()
            );
            assert!(
                d.push(gps(5), &ion_page(5, 2, sv_id, ALPHA, BETA), now())
                    .is_none()
            );
        }
        // subframe 5, SV id 56, data id 1: skipped
        assert!(
            d.push(gps(5), &ion_page(5, 1, 56, ALPHA, BETA), now())
                .is_none()
        );
        // data id 0 and 2 and 3: used
        for data_id in [0, 2, 3] {
            assert!(
                matches!(
                    d.push(gps(5), &ion_page(5, data_id, 56, ALPHA, BETA), now()),
                    Some(NavEvent::Klobuchar(_))
                ),
                "data id {data_id}"
            );
        }
        // subframe 4 does not look at the data id
        assert!(
            d.push(gps(5), &ion_page(4, 1, 56, ALPHA, BETA), now())
                .is_some()
        );
    }

    /// Source: `src/rcv/ublox.c:918-921`: after the ionosphere decoder, the slot of the
    /// subframe that came in is cleared. A page with the id 4 that is stored in slot 4
    /// does not give a second result when a page of subframe 5 arrives.
    #[test]
    fn the_slot_is_cleared_after_the_try() {
        let mut d = GpsLnav::new();
        assert!(
            d.push(gps(5), &ion_page(4, 2, 56, ALPHA, BETA), now())
                .is_some()
        );
        // slot 4 is empty again: a non-ION page 5 gives nothing
        assert!(
            d.push(gps(5), &ion_page(5, 2, 25, ALPHA, BETA), now())
                .is_none()
        );
        // an ION page 4 followed by the same page gives a second result: C has no
        // duplicate test for the ionosphere
        assert!(
            d.push(gps(5), &ion_page(4, 2, 56, ALPHA, BETA), now())
                .is_some()
        );
    }

    /// Source: `adjgpsweek`, `src/rtkcmn.c:2029-2035`, with `time` for the clock. The
    /// week of the time is w; the result is `week + (w - week + 1) / 1024 * 1024`.
    ///
    /// Hand calculation for 2026/12/05: GPS week 2447 (17135 days after 1980/01/06,
    /// 17135 = 2447 * 7 + 6). 2447 = 2 * 1024 + 399, so the 10-bit week of the time is
    /// 399.
    ///
    /// - bits 399: 399 + (2447 - 399 + 1) / 1024 * 1024 = 399 + 2 * 1024 = 2447;
    /// - bits 400: 400 + (2447 - 400 + 1) / 1024 * 1024 = 400 + 2 * 1024 = 2448, one
    ///   week after the time;
    /// - bits 398: (2447 - 398 + 1) = 2050, 2050 / 1024 = 2: 398 + 2048 = 2446;
    /// - bits 401: (2447 - 401 + 1) = 2047, 2047 / 1024 = 1: 401 + 1024 = 1425, a week
    ///   in 2007 (the rule picks the window w - 1022 .. w + 1);
    /// - bits 0: (2447 - 0 + 1) = 2448, 2448 / 1024 = 2: 0 + 2048 = 2048, which is the
    ///   week of 2019/04/07 (not of 2026: week 0 mod 1024 is not a week of 2026).
    #[test]
    fn week_number_is_resolved_with_the_given_time() {
        for (bits, week) in [
            (399, 2447),
            (400, 2448),
            (398, 2446),
            (401, 1425),
            (0, 2048),
        ] {
            let p = Params {
                week_bits: bits,
                ..params()
            };
            let eph = ephemeris(push_all(&mut GpsLnav::new(), 5, &p));
            assert_eq!(eph.week, week, "bits {bits}");
        }
    }

    /// Source: `adjgpsweek`, `src/rtkcmn.c:2033`: a time before week 1560 (2009/12/1)
    /// is replaced by that week. The time 2005/04/02 is in week 1316, so w = 1560:
    ///
    /// - bits 536: 536 + (1560 - 536 + 1) / 1024 * 1024 = 536 + 1 * 1024 = 1560;
    /// - bits 537: 537 + (1560 - 537 + 1) / 1024 * 1024 = 537 + 1 * 1024 = 1561;
    /// - bits 538: 538 + (1560 - 538 + 1) / 1024 * 1024 = 538 + 0 = 538 (1023 / 1024
    ///   is 0).
    #[test]
    fn week_resolution_uses_week_1560_for_an_early_time() {
        let early = Time::from_calendar([2005.0, 4.0, 2.0, 0.0, 0.0, 0.0]).unwrap();
        assert_eq!(early.to_gps_week().0, 1316);
        for (bits, week) in [(536, 1560), (537, 1561), (538, 538)] {
            let p = Params {
                week_bits: bits,
                ..params()
            };
            let mut d = GpsLnav::new();
            d.push(gps(5), &p.sf1(), early);
            d.push(gps(5), &p.sf2(), early);
            let eph = ephemeris(d.push(gps(5), &p.sf3(), early));
            assert_eq!(eph.week, week, "bits {bits}");
        }
    }

    /// Source: `decode_frame_eph`, `src/rcvraw.c:1084-1089`: `ttr` uses the week of the
    /// week number; then the week of `toe` and `toc` moves by one when `toes` is more
    /// than half a week from `tow1`.
    ///
    /// tow count 100000 is 600000 s. `toes` 1600 s is below 600000 - 302400 = 297600,
    /// so the week goes up by one (2448). With tow count 1000 (6000 s) and `toes`
    /// 500000 s, which is above 6000 + 302400 = 308400, the week goes down (2446).
    #[test]
    fn toe_week_follows_the_half_week_rule() {
        let p = Params {
            toe_raw: 100,
            toc_raw: 100,
            ..params()
        }; // 1600 s
        let eph = ephemeris(push_all(&mut GpsLnav::new(), 5, &p));
        assert_eq!(eph.week, 2448);
        assert_eq!(eph.ttr, Time::from_gps_week(2447, 600_000.0).unwrap());
        assert_eq!(eph.toe, Time::from_gps_week(2448, 1600.0).unwrap());
        assert_eq!(eph.toc, Time::from_gps_week(2448, 1600.0).unwrap());

        let p = Params {
            tow1_count: 1000,
            toe_raw: 31_250,
            toc_raw: 31_250,
            ..params()
        };
        let eph = ephemeris(push_all(&mut GpsLnav::new(), 5, &p));
        assert_eq!(eph.week, 2446);
        assert_eq!(eph.ttr, Time::from_gps_week(2447, 6000.0).unwrap());
        assert_eq!(eph.toe, Time::from_gps_week(2446, 500_000.0).unwrap());
    }

    /// Source: `src/rcvraw.c:1086-1087`: the tests are strict, `toes<tow1-302400.0`
    /// and `toes>tow1+302400.0`. By hand:
    ///
    /// - `tow1` count 100000 is 600000 s; the lower limit is 600000 - 302400 = 297600.
    ///   `toe` raw 18600 is 18600 * 16 = 297600 s: not below, the week stays 2447.
    ///   Raw 18599 is 297584 s: below, the week goes to 2448.
    /// - `tow1` count 1000 is 6000 s; the upper limit is 6000 + 302400 = 308400.
    ///   `toe` raw 19275 is 19275 * 16 = 308400 s: not above, the week stays 2447.
    ///   Raw 19276 is 308416 s: above, the week goes to 2446.
    #[test]
    fn half_week_edges_are_strict() {
        for (tow1_count, toe_raw, week) in [
            (100_000, 18_600, 2447),
            (100_000, 18_599, 2448),
            (1000, 19_275, 2447),
            (1000, 19_276, 2446),
        ] {
            let p = Params {
                tow1_count,
                toe_raw,
                toc_raw: toe_raw,
                ..params()
            };
            let eph = ephemeris(push_all(&mut GpsLnav::new(), 5, &p));
            assert_eq!(eph.week, week, "tow1 {tow1_count} toe {toe_raw}");
            assert_eq!(
                eph.toe,
                Time::from_gps_week(week, toe_raw as f64 * 16.0).unwrap()
            );
        }
    }

    /// The decoder takes only GPS and QZSS satellites: a Galileo and a BeiDou satellite give
    /// nothing, also for subframe 3.
    #[test]
    fn other_systems_are_ignored() {
        let p = params();
        let mut d = GpsLnav::new();
        for system in [System::Galileo, System::BeiDou] {
            let sat = Satellite::new(system, 5).unwrap();
            for words in [p.sf1(), p.sf2(), p.sf3()] {
                assert!(d.push(sat, &words, now()).is_none());
            }
        }
        // nothing was stored for the PRN 5 of GPS either
        assert!(d.push(gps(5), &p.sf3(), now()).is_none());
    }

    fn qzss(prn: u8) -> Satellite {
        Satellite::new(System::Qzss, prn).unwrap()
    }

    fn push_all_qzss(decoder: &mut GpsLnav, prn: u8, p: &Params) -> Option<NavEvent> {
        assert!(decoder.push(qzss(prn), &p.sf1(), now()).is_none());
        assert!(decoder.push(qzss(prn), &p.sf2(), now()).is_none());
        decoder.push(qzss(prn), &p.sf3(), now())
    }

    /// Outcome rule A9: the subframes of the GPS tests, pushed for the QZSS satellite 193, give
    /// every field as for GPS (the same layout, `src/rcvraw.c:1015-1093` for both) except `fit`:
    /// 4 h with the fit flag 1 and 2 h with the flag 0 (C `getbitu(buff,i,1)?4:2`,
    /// `src/rcvraw.c:1053-1054`; GPS 6 h and 4 h). `assert_fields` checks all other values
    /// against the integers.
    #[test]
    fn qzss_gives_the_fields_of_gps_and_its_own_fit() {
        for (fit_flag, fit) in [(1, 4.0), (0, 2.0)] {
            let p = Params {
                fit_flag,
                ..params()
            };
            let eph = ephemeris(push_all_qzss(&mut GpsLnav::new(), 193, &p));
            assert_eq!(eph.satellite, qzss(193));
            assert_eq!(eph.fit, fit);
            let mut as_gps = eph.clone();
            as_gps.fit = if fit_flag == 1 { 6.0 } else { 4.0 };
            assert_fields(&as_gps, &p, 2447);
        }
        // The GPS tests keep their values: 6 h and 4 h.
        let eph = ephemeris(push_all(&mut GpsLnav::new(), 5, &params()));
        assert_eq!(eph.fit, 6.0);
        let p = Params {
            fit_flag: 0,
            ..params()
        };
        assert_eq!(ephemeris(push_all(&mut GpsLnav::new(), 5, &p)).fit, 4.0);
    }

    /// Outcome rule A9: a QZSS ionosphere page gives `None` (KQ1) and its slot is cleared (C
    /// `src/rcv/ublox.c:918-921`, as `the_slot_is_cleared_after_the_try`), also the page that
    /// GPS would decode (subframe 4, data id 2, SV id 56). The page of GPS gives the values.
    #[test]
    fn a_qzss_ionosphere_page_gives_none_and_clears_its_slot() {
        let mut d = GpsLnav::new();
        for id in [4, 5] {
            let page = ion_page(id, 2, 56, ALPHA, BETA);
            assert!(d.push(qzss(193), &page, now()).is_none());
            let slot = usize::try_from(id - 1).unwrap() * 30;
            assert!(
                d.subframes[&193][slot..slot + 30]
                    .iter()
                    .all(|byte| *byte == 0)
            );
            assert!(d.push(gps(5), &page, now()).is_some());
        }
    }

    /// A GPS and a QZSS satellite pushed in turn keep their own subframes and last record:
    /// each gives its event once, and the same words again give nothing for each.
    #[test]
    fn gps_and_qzss_keep_their_own_state() {
        let p = params();
        let mut d = GpsLnav::new();
        for words in [p.sf1(), p.sf2()] {
            assert!(d.push(gps(5), &words, now()).is_none());
            assert!(d.push(qzss(193), &words, now()).is_none());
        }
        let first = ephemeris(d.push(gps(5), &p.sf3(), now()));
        let second = ephemeris(d.push(qzss(193), &p.sf3(), now()));
        assert_eq!((first.satellite, second.satellite), (gps(5), qzss(193)));
        assert!(d.push(gps(5), &p.sf3(), now()).is_none());
        assert!(d.push(qzss(193), &p.sf3(), now()).is_none());
    }
}
