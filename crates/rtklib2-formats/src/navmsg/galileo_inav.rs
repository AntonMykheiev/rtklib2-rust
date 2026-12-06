// Derived from RTKLIB-EX (commit 62d4677), Copyright (c) 2007-2020, T. Takasu. BSD 2-Clause license, see LICENSE.

//! Decoder of the Galileo I/NAV pages.
//!
//! [`GalileoInav`] keeps the word types 0 to 6 of every Galileo satellite. [`GalileoInav::push`]
//! takes the eight data words of one page (the even and the odd part) as a receiver
//! delivers them and gives a [`NavEvent::Ephemeris`] when the word type 5 completes a new
//! ephemeris. The pages of E1-B and of E5b-I are the same data, and the decoder does not
//! ask which signal a page came from.
//!
//! It ports these functions of the reference commit (RTKLIB-EX `62d4677`):
//!
//! - `decode_inav` (`src/rcv/ublox.c:926-994`): the eight words go, most significant bit
//!   first, into a buffer of 32 bytes (`src/rcv/ublox.c:940-942`), so the even part is the
//!   bits 0 to 127 and the odd part the bits 128 to 255; the first bit of the even part must
//!   be 0 and the first bit of the odd part 1 (`src/rcv/ublox.c:943-951`); an alert page
//!   (the page type bit 1 of a part) is dropped (`src/rcv/ublox.c:952`); the CRC-24Q is
//!   made over 4 zero bits, the first 114 bits of the even part and the first 82 bits of
//!   the odd part and must equal the 24 bits that follow these 82 bits
//!   (`src/rcv/ublox.c:954-960`); the word type (6 bits at bit 2) must be at most 6
//!   (`src/rcv/ublox.c:961-963`); the 128 bits of the word (112 bits of the even part from
//!   bit 2 and 16 bits of the odd part from bit 130) go to the slot of the word type
//!   (`src/rcv/ublox.c:965-971`); only a word of type 5 starts the ephemeris decoder
//!   (`src/rcv/ublox.c:972-973`); the satellite of the record must be the satellite of the
//!   message (`src/rcv/ublox.c:975-978`); a record whose `iode`, `toe` and `toc` equal those
//!   of the last record of the satellite is not new (`src/rcv/ublox.c:985-989`, C without the
//!   receiver option `-EPHALL`);
//! - `decode_gal_inav` (`src/rcvraw.c:392-401`), `decode_gal_inav_eph`
//!   (`src/rcvraw.c:253-339`), `decode_gal_inav_ion` (`src/rcvraw.c:341-354`) and
//!   `decode_gal_inav_utc` (`src/rcvraw.c:356-373`): the fields of the words 1 to 5 and the
//!   times.
//!
//! The buffer of the words and the last record are kept for each satellite and not for each
//! signal, as in C (`raw->subfrm[sat-1]` and `raw->nav.eph[sat-1]`): the pages of E1-B and of
//! E5b-I of one satellite mix in one buffer.
//!
//! The words of the buffer that no page replaced stay in it. This is the C memory of earlier
//! messages, and the decoder keeps it as C does: a record can take the word 6, and the words 1
//! to 4, from an older time and from the other signal. The test of the IODnav covers only the
//! words 1 to 4. The word 6 is needed once: C starts a record only when the type field of the
//! slot of the word 6 is 6 (`src/rcvraw.c:362`).
//!
//! # Sources of the layout
//!
//! The Galileo OS SIS ICD, issue 2.1 (November 2023,
//! <https://www.gsc-europa.eu/sites/default/files/sites/all/files/Galileo_OS_SIS_ICD_v2.1.pdf>),
//! agrees with the C lines above. The test encoder was written from the tables of that
//! document (see the test module for the tables and pages that the implementer read). The
//! u-blox document UBX-22008968 R01 (3.17.9) does not describe the layout of the words of a
//! Galileo page: for the packing of the eight words (even part at bit 0, odd part at bit 128)
//! C is the only source.
//!
//! # Differences from C
//!
//! - KE1: a page with wrong even/odd bits, a page with a wrong CRC and a record whose SVID is
//!   not the satellite of the message give `None` here. C returns -1, an error
//!   (`src/rcv/ublox.c:948-951`, `957-960` and `975-978`). `convbin` skips such a message
//!   too, so no record differs. (A word count below 8 is an error in both: see
//!   [`SfrbxDecoder`](crate::ubx::sfrbx::SfrbxDecoder).)
//! - KE2: F/NAV (E5a, `sigId` 3) is not decoded: `SfrbxDecoder` gives `Ok(None)` for it (C
//!   `decode_fnav`, `src/rcv/ublox.c:996-1045`).
//! - KE3: the ionosphere values ai0 to ai2 and the flags (`src/rcvraw.c:341-354`) and the
//!   GST-UTC values (`src/rcvraw.c:356-373`, `adj_utcweek` at `src/rcv/ublox.c:981`) are
//!   read past: no type of the library holds them. The record still needs a word of type 6
//!   that was stored once, as in C.
//! - KE4: the receiver options `-EPHALL`, `-GALFNAV` and `-GALINAV` (`src/rcv/ublox.c:928`,
//!   `985-989`, `998`) are not ported. The decoder works as C without them.
//! - KE5: the scale factors are exact powers of two, not the decimal literals of C (rule X1
//!   of the epic). `P2_32`, `P2_33` and `P2_43` (`src/rtklib.h:548`, `549`, `554`) and
//!   `P2_34`, `P2_46` and `P2_59` (`src/rcvraw.c:57`, `59`, `61`) differ from the exact
//!   powers: 1 ulp below (`P2_32`, `P2_33`, `P2_34`), 2 ulp below (`P2_43`, `P2_46`) and 8
//!   ulp above (`P2_59`). `P2_5`, `P2_19`, `P2_29` and `P2_31` (`src/rtklib.h:534`, `539`,
//!   `545`, `547`) are exact. A check against the RINEX text of C compares numbers within
//!   half a unit of the last printed digit, not the text.
//! - KE6: `iodc` is 0, as the rustdoc of the core type says and as the RINEX reader gives
//!   for Galileo. C sets it to IODnav (`src/rcvraw.c:327`).
//!
//! Not a difference: `code` is 513 (the bits 0 and 9) also for a page of E5b-I, because C
//! sets the bit 0 for every I/NAV page (`src/rcv/ublox.c:979`); and the 12-bit GST week is
//! not resolved for the rollover of 4096 weeks, as in C.
//!
//! # Time
//!
//! The decoder needs no receiver time: the times of a record come from the GST week and the
//! time of week of the word 5. The Galileo system time starts at 1999-08-22 00:00:00 (C
//! `gst0`, `src/rtkcmn.c:168`), the start of the GPS week 1024, and runs with GPS time, so
//! the GPS week is the GST week plus 1024 (`src/rcvraw.c:335`) and `toe`, `toc` and `ttr` are
//! GPS times.
//!
//! # Example
//!
//! ```
//! use rtklib2_core::sat::{Satellite, System};
//! use rtklib2_formats::navmsg::galileo_inav::{GalileoInav, WORDS_PER_PAGE};
//!
//! let mut decoder = GalileoInav::new();
//! let sat = Satellite::new(System::Galileo, 5)?;
//! // Eight words that are all zero: the first bit of the odd part is 0 and not 1, so the
//! // page is dropped.
//! assert!(decoder.push(sat, &[0; WORDS_PER_PAGE]).is_none());
//! # Ok::<(), rtklib2_core::Error>(())
//! ```

use alloc::collections::BTreeMap;

use rtklib2_core::ephemeris::{Ephemeris, GroupDelay};
use rtklib2_core::sat::{Satellite, System};
use rtklib2_core::time::Time;

use super::NavEvent;
use super::bits::{Cursor, SC2RAD, crc24q, get_bitu, p2_neg, set_bitu, week_of_toe};

/// Number of words of a page (C: the loop `i<8`, `src/rcv/ublox.c:940`; the length test
/// `raw->len<40+off`, `src/rcv/ublox.c:934`).
pub const WORDS_PER_PAGE: usize = 8;

/// Number of bits of a word of the message.
const WORD_BITS: usize = 32;

/// Number of bits of the page buffer: the even part and the odd part of 128 bits each (C:
/// `buff[32]`, `src/rcv/ublox.c:931`).
const PAGE_BITS: usize = WORDS_PER_PAGE * WORD_BITS;

/// Number of bytes of the page buffer.
const PAGE_BYTES: usize = PAGE_BITS / 8;

/// Bit position of the odd part in the page buffer (C: `getbitu(buff,128,1)`,
/// `src/rcv/ublox.c:945`).
const ODD_PART_AT: usize = PAGE_BITS / 2;

/// Bit position of the even/odd bit of the even part, and its value 0 (C:
/// `getbitu(buff,0,1)`, `src/rcv/ublox.c:943`).
const EVEN_FLAG_AT: usize = 0;

/// Position of the page type bit in a part (C: `getbitu(buff,1,1)`, `src/rcv/ublox.c:944`).
const PAGE_TYPE_OFFSET: usize = 1;

/// Number of bytes of the CRC buffer (C: `crc_buff[26]`, `src/rcv/ublox.c:931`).
const CRC_BUFFER_BYTES: usize = 26;

/// Number of zero bits at the start of the CRC buffer (C: `j=4`, `src/rcv/ublox.c:955`).
const CRC_PAD_BITS: usize = 4;

/// Number of bytes of the even part that go to the CRC buffer (C: `i<15`,
/// `src/rcv/ublox.c:955`). The bits 118 to 123 of the buffer (the page bits 114 to 119) are
/// overwritten by the next copy.
const CRC_EVEN_BYTES: usize = 15;

/// Bit position in the CRC buffer where the copy of the odd part starts (C: `j=118`,
/// `src/rcv/ublox.c:956`), and the number of bytes that it copies (C: `i<11`).
const CRC_ODD_AT: usize = 118;
const CRC_ODD_BYTES: usize = 11;

/// Number of bytes of the CRC buffer that the CRC reads: 4 + 114 + 82 bits (C:
/// `rtk_crc24q(crc_buff,25)`, `src/rcv/ublox.c:957`).
const CRC_INPUT_BYTES: usize = 25;

/// Bit position of the 24 CRC bits in the page buffer: 128 + 82 (C: `getbitu(buff,128+82,24)`,
/// `src/rcv/ublox.c:957`), and their number.
const CRC_AT: usize = ODD_PART_AT + 82;
const CRC_BITS: usize = 24;

/// Bit position and width of the word type (C: `getbitu(buff,2,6)`, `src/rcv/ublox.c:961`).
const WORD_TYPE_AT: usize = 2;
const WORD_TYPE_BITS: usize = 6;

/// The largest word type that is kept (C: `type>6`, `src/rcv/ublox.c:963`).
const MAX_WORD_TYPE: u32 = 6;

/// The word type that slot 6 must hold when a record is made: the GST-UTC conversion word
/// (C: `getbitu(buff,i,6)!=6`, `src/rcvraw.c:362`).
const UTC_WORD_TYPE: u32 = 6;

/// The word type that completes an ephemeris (C: `type!=5`, `src/rcv/ublox.c:972`).
const EPHEMERIS_WORD_TYPE: u32 = 5;

/// Number of bytes of the slot of one word type in the buffer of a satellite: 128 bits (C:
/// `type*16`, `src/rcv/ublox.c:967`).
const SLOT_BYTES: usize = 16;

/// Number of bits of a slot.
const SLOT_BITS: usize = SLOT_BYTES * 8;

/// Number of slots that are kept: the word types 0 to 6 (the buffer `raw->subfrm[sat-1]` is
/// larger, C uses its bytes 0 to 111, `src/rcvraw.c:374-383`).
const SLOT_COUNT: usize = MAX_WORD_TYPE as usize + 1;

/// Size of the word buffer of a satellite in bytes.
const BUFFER_BYTES: usize = SLOT_COUNT * SLOT_BYTES;

/// Number of bytes of the word that come from the even part, from the bit 2 (C: `i<14`,
/// `j=2`, `src/rcv/ublox.c:966`), and the bit position of the first one.
const EVEN_DATA_BYTES: usize = 14;
const EVEN_DATA_AT: usize = 2;

/// Bit position of the 16 bits of the word that come from the odd part (C: `j=130`,
/// `src/rcv/ublox.c:969`), and their number of bytes.
const ODD_DATA_AT: usize = ODD_PART_AT + 2;
const ODD_DATA_BYTES: usize = SLOT_BYTES - EVEN_DATA_BYTES;

/// Number of bits of a byte.
const BYTE_BITS: usize = 8;

/// The GPS week is the GST week plus 1024 (C: `week+1024`, `src/rcvraw.c:335`; the start of
/// GST is the start of the GPS week 1024, `gst0`, `src/rtkcmn.c:168`).
const GST_WEEK_OFFSET: i64 = 1024;

/// Unit of `toe` and `toc` (s): ICD issue 2.1, Tables 65 and 68 (C: `*60.0`,
/// `src/rcvraw.c:264`, `294`).
const TOE_TOC_UNIT_S: f64 = 60.0;

/// The bit of `code` for the clock of I/NAV (E5b/E1): C `(1<<9)`, `src/rcvraw.c:336`.
const CODE_INAV_CLOCK: i32 = 1 << 9;

/// The bit of `code` for the data source E1: C `(1<<0)`, `src/rcv/ublox.c:979`.
const CODE_SOURCE_E1: i32 = 1 << 0;

/// The `iodc` of a record: 0 (KE6).
const IODC_NOT_USED: i32 = 0;

const P2_5: f64 = p2_neg(5);
const P2_19: f64 = p2_neg(19);
const P2_29: f64 = p2_neg(29);
const P2_31: f64 = p2_neg(31);
const P2_32: f64 = p2_neg(32);
const P2_33: f64 = p2_neg(33);
const P2_34: f64 = p2_neg(34);
const P2_43: f64 = p2_neg(43);
const P2_46: f64 = p2_neg(46);
const P2_59: f64 = p2_neg(59);

/// The words of a satellite as C keeps them: 7 slots of 16 bytes (`raw->subfrm[sat-1]`).
type Words = [u8; BUFFER_BYTES];

/// Reads the words 1 to 5 of the buffer and makes the ephemeris.
///
/// C: `decode_gal_inav_eph`, `src/rcvraw.c:253-339`, then the test of the type of the
/// word 6 of `decode_gal_inav_utc`, `src/rcvraw.c:362` (KE3: its values are not read). The
/// type of the word 5 is tested again by `decode_gal_inav_ion` (`src/rcvraw.c:347`) and is
/// always 5 here. Gives `None` where C returns 0: a word type that is not the number of its
/// slot, IODnav values that are not equal, an SVID that is no Galileo satellite.
fn decode_ephemeris(words: &Words) -> Option<Ephemeris> {
    // Word type 1 (`src/rcvraw.c:261-267`).
    let mut c = Cursor::at(words, SLOT_BITS);
    let type1 = c.unsigned(6)?;
    let iod_nav1 = c.unsigned(10)?;
    let toes = f64::from(c.unsigned(14)?) * TOE_TOC_UNIT_S;
    let m0 = f64::from(c.signed(32)?) * P2_31 * SC2RAD;
    let e = f64::from(c.unsigned(32)?) * P2_33;
    let sqrt_a = f64::from(c.unsigned(32)?) * P2_19;

    // Word type 2 (`src/rcvraw.c:269-275`).
    let mut c = Cursor::at(words, 2 * SLOT_BITS);
    let type2 = c.unsigned(6)?;
    let iod_nav2 = c.unsigned(10)?;
    let omg0 = f64::from(c.signed(32)?) * P2_31 * SC2RAD;
    let i0 = f64::from(c.signed(32)?) * P2_31 * SC2RAD;
    let omg = f64::from(c.signed(32)?) * P2_31 * SC2RAD;
    let idot = f64::from(c.signed(14)?) * P2_43 * SC2RAD;

    // Word type 3 (`src/rcvraw.c:277-286`).
    let mut c = Cursor::at(words, 3 * SLOT_BITS);
    let type3 = c.unsigned(6)?;
    let iod_nav3 = c.unsigned(10)?;
    let omgd = f64::from(c.signed(24)?) * P2_43 * SC2RAD;
    let deln = f64::from(c.signed(16)?) * P2_43 * SC2RAD;
    let cuc = f64::from(c.signed(16)?) * P2_29;
    let cus = f64::from(c.signed(16)?) * P2_29;
    let crc = f64::from(c.signed(16)?) * P2_5;
    let crs = f64::from(c.signed(16)?) * P2_5;
    let sva = c.unsigned(8)?;

    // Word type 4 (`src/rcvraw.c:288-297`).
    let mut c = Cursor::at(words, 4 * SLOT_BITS);
    let type4 = c.unsigned(6)?;
    let iod_nav4 = c.unsigned(10)?;
    let svid = c.unsigned(6)?;
    let cic = f64::from(c.signed(16)?) * P2_29;
    let cis = f64::from(c.signed(16)?) * P2_29;
    let toc = f64::from(c.unsigned(14)?) * TOE_TOC_UNIT_S;
    let f0 = f64::from(c.signed(31)?) * P2_34;
    let f1 = f64::from(c.signed(21)?) * P2_46;
    let f2 = f64::from(c.signed(6)?) * P2_59;

    // Word type 5 (`src/rcvraw.c:299-308`): the type, the ionosphere values (11 + 11 + 14
    // bits) and the 5 storm flags are skipped.
    let mut c = Cursor::at(words, 5 * SLOT_BITS);
    let type5 = c.unsigned(6)?;
    c.skip(11 + 11 + 14 + 5);
    let bgd_e5a = f64::from(c.signed(10)?) * P2_32;
    let bgd_e5b = f64::from(c.signed(10)?) * P2_32;
    let e5b_hs = c.unsigned(2)?;
    let e1b_hs = c.unsigned(2)?;
    let e5b_dvs = c.unsigned(1)?;
    let e1b_dvs = c.unsigned(1)?;
    let gst_week = c.unsigned(12)?;
    let tow = f64::from(c.unsigned(20)?);

    // The test of the word types (`src/rcvraw.c:311-315`), of the IODnav values
    // (`src/rcvraw.c:317-321`) and of the SVID (`src/rcvraw.c:322-325`).
    if (type1, type2, type3, type4, type5) != (1, 2, 3, 4, 5) {
        return None;
    }
    if iod_nav1 != iod_nav2 || iod_nav1 != iod_nav3 || iod_nav1 != iod_nav4 {
        return None;
    }
    let satellite = Satellite::new(System::Galileo, u8::try_from(svid).ok()?).ok()?;

    // The word 6 must have been stored once (`src/rcvraw.c:362`).
    if get_bitu(words, 6 * SLOT_BITS, WORD_TYPE_BITS)? != UTC_WORD_TYPE {
        return None;
    }

    // Times (`src/rcvraw.c:329-335`): C takes `tt` of two times of the same GST week, so the
    // rule is the one of `week_of_toe`.
    let gps_week = i64::from(gst_week) + GST_WEEK_OFFSET;
    let ttr = Time::from_gps_week(i32::try_from(gps_week).ok()?, tow).ok()?;
    let week = i32::try_from(week_of_toe(gps_week, tow, toes)).ok()?;
    let toe = Time::from_gps_week(week, toes).ok()?;
    let toc = Time::from_gps_week(week, toc).ok()?;

    Some(Ephemeris {
        satellite,
        iode: i32::try_from(iod_nav1).ok()?,
        iodc: IODC_NOT_USED,
        sva: u8::try_from(sva).ok()?,
        // `src/rcvraw.c:328`.
        svh: (e5b_hs << 7) | (e5b_dvs << 6) | (e1b_hs << 1) | e1b_dvs,
        week,
        code: CODE_INAV_CLOCK | CODE_SOURCE_E1,
        flag: 0,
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
        fit: 0.0,
        f0,
        f1,
        f2,
        group_delay: GroupDelay::Galileo {
            e1_e5a: bgd_e5a,
            e1_e5b: bgd_e5b,
        },
    })
}

/// The state of one satellite: the word buffer and the last record (C:
/// `raw->subfrm[sat-1]` and `raw->nav.eph[sat-1]`; `None` is C `iode` -1 of `eph0`).
#[derive(Clone, Debug)]
struct SatelliteState {
    words: Words,
    last: Option<Ephemeris>,
}

impl SatelliteState {
    fn new() -> SatelliteState {
        SatelliteState {
            words: [0; BUFFER_BYTES],
            last: None,
        }
    }
}

/// Decoder state of the Galileo I/NAV message: the words and the last ephemeris of every
/// satellite.
#[derive(Clone, Debug, Default)]
pub struct GalileoInav {
    /// Indexed by the PRN.
    satellites: BTreeMap<u8, SatelliteState>,
}

impl GalileoInav {
    /// A decoder with no data.
    pub fn new() -> GalileoInav {
        GalileoInav::default()
    }

    /// Takes the eight words of one page of `satellite`.
    ///
    /// Each word is a 32-bit value as UBX-RXM-SFRBX delivers it: the first word holds the
    /// first 32 bits of the even part. C: `decode_inav`, `src/rcv/ublox.c:926-994`, in this
    /// order:
    ///
    /// - the even/odd bits must be 0 and 1, else `None` (KE1);
    /// - a page with the page type bit 1 in the even or in the odd part is an alert page and
    ///   gives `None`;
    /// - a wrong CRC gives `None` (KE1);
    /// - a word type above 6 gives `None`, and the buffer stays as it is; a word of type 0
    ///   to 6 replaces the slot of its type;
    /// - only a word of type 5 can give a result: the result is a [`NavEvent::Ephemeris`]
    ///   when the words 1 to 5 are consistent (their types, equal IODnav values in the words
    ///   1 to 4, a valid SVID), a word of type 6 was stored once, the SVID is the one of
    ///   `satellite` (else `None`, KE1) and the record differs from the last one of the
    ///   satellite in the IODnav, `toe` or `toc`.
    ///
    /// `None` also for a satellite of another system.
    pub fn push(
        &mut self,
        satellite: Satellite,
        words: &[u32; WORDS_PER_PAGE],
    ) -> Option<NavEvent> {
        if satellite.system() != System::Galileo {
            return None;
        }
        let mut page = [0_u8; PAGE_BYTES];
        for (index, word) in words.iter().enumerate() {
            set_bitu(&mut page, WORD_BITS * index, WORD_BITS, *word)?;
        }
        // The even/odd bits (`src/rcv/ublox.c:943-951`) and the alert page
        // (`src/rcv/ublox.c:952`).
        if get_bitu(&page, EVEN_FLAG_AT, 1)? != 0 || get_bitu(&page, ODD_PART_AT, 1)? != 1 {
            return None;
        }
        if get_bitu(&page, PAGE_TYPE_OFFSET, 1)? == 1
            || get_bitu(&page, ODD_PART_AT + PAGE_TYPE_OFFSET, 1)? == 1
        {
            return None;
        }
        // The CRC (`src/rcv/ublox.c:954-960`): both copies as C does them, the second one
        // overwrites the bits 118 to 123 of the first one.
        let mut crc_buff = [0_u8; CRC_BUFFER_BYTES];
        for index in 0..CRC_EVEN_BYTES {
            let byte = get_bitu(&page, index * BYTE_BITS, BYTE_BITS)?;
            set_bitu(
                &mut crc_buff,
                CRC_PAD_BITS + index * BYTE_BITS,
                BYTE_BITS,
                byte,
            )?;
        }
        for index in 0..CRC_ODD_BYTES {
            let byte = get_bitu(&page, ODD_PART_AT + index * BYTE_BITS, BYTE_BITS)?;
            set_bitu(
                &mut crc_buff,
                CRC_ODD_AT + index * BYTE_BITS,
                BYTE_BITS,
                byte,
            )?;
        }
        if crc24q(&crc_buff[..CRC_INPUT_BYTES]) != get_bitu(&page, CRC_AT, CRC_BITS)? {
            return None;
        }
        // The word type and the slot (`src/rcv/ublox.c:961-971`).
        let word_type = get_bitu(&page, WORD_TYPE_AT, WORD_TYPE_BITS)?;
        if word_type > MAX_WORD_TYPE {
            return None;
        }
        let state = self
            .satellites
            .entry(satellite.prn())
            .or_insert_with(SatelliteState::new);
        let slot = usize::try_from(word_type).ok()? * SLOT_BYTES;
        for index in 0..EVEN_DATA_BYTES {
            state.words[slot + index] = u8::try_from(get_bitu(
                &page,
                EVEN_DATA_AT + index * BYTE_BITS,
                BYTE_BITS,
            )?)
            .ok()?;
        }
        for index in 0..ODD_DATA_BYTES {
            state.words[slot + EVEN_DATA_BYTES + index] =
                u8::try_from(get_bitu(&page, ODD_DATA_AT + index * BYTE_BITS, BYTE_BITS)?).ok()?;
        }
        if word_type != EPHEMERIS_WORD_TYPE {
            return None;
        }
        // The record (`src/rcv/ublox.c:973-993`).
        let eph = decode_ephemeris(&state.words)?;
        if eph.satellite != satellite {
            return None;
        }
        if let Some(last) = &state.last
            && eph.iode == last.iode
            && eph.toe - last.toe == 0.0
            && eph.toc - last.toc == 0.0
        {
            return None;
        }
        state.last = Some(eph.clone());
        Some(NavEvent::Ephemeris(eph))
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    // The test pages are made by an encoder with the layout of the Galileo OS SIS ICD, issue
    // 2.1 (November 2023). The implementer read these places of the PDF (the text of the
    // pages, and page 37 also as an image; the copy at the address of the module doc carries
    // a "Superseded" mark on the pages that were viewed as an image) and compared them with
    // the lists below, and every entry is equal:
    //
    // - section 4.3.2 and Table 36 (pages 37 and 38): a page part has 120 bits; the even part
    //   is the even/odd bit 0, the page type bit, 112 bits of the data (1/2) and 6 tail bits;
    //   the odd part is the even/odd bit 1, the page type bit, 16 bits of the data (2/2), 64
    //   bits (E1-B: OSNMA 40, SAR 22, spare 2; E5b-I: Reserved 1), the 24 CRC bits, 8 bits (E1-B:
    //   SSP; E5b-I: Reserved 2, not covered by the CRC) and 6 tail bits; the CRC covers the
    //   even/odd bits, the page types, the data and the 64 bits, not the tail, SSP and
    //   Reserved 2;
    // - Tables 40 to 45 (pages 43 to 45): the fields of the word types 1 to 6, each of 128
    //   bits (the word types of this encoder: the order and the width of every field);
    // - Table 65 (page 54): the widths, signs and scale factors of the ephemeris values;
    //   Table 66 (page 55): the value of pi; Table 67 (page 56): the GST week of 12 bits and
    //   the time of week of 20 bits, and the GST start; Table 68 (page 57): the clock values;
    //   Table 70 (page 59): the two BGD values; Table 72 (page 59): the ionosphere values;
    // - Tables 75 to 82 (pages 63 to 65): the SVID of 6 bits with the values 1 to 36 defined,
    //   the IODnav of 10 bits, the validity bits and the health bits;
    // - section 5.1.9.4 (page 65), Eq. 24 and 25: the CRC. The encoder divides by G(X) bit by
    //   bit, over the 196 bits that the CRC covers (no pad bits and not `crc24q`).
    //
    // Only the packing of the page into the 8 words of UBX-RXM-SFRBX (the even part at the bit
    // 0 and the odd part at the bit 128, most significant bit first, 8 pad bits after each
    // part) comes from C (`src/rcv/ublox.c:940-946`), because UBX-22008968 R01 (3.17.9) does
    // not describe the Galileo words. The expected values of a record are the chosen integers
    // times the exact power of two of the tables and, for a semi-circle, times the pi of
    // Table 66, in the order of C; no constant of the decoder is used.

    /// The pi of Table 66 (page 55) of the ICD, as `PI_GPS` of the tests of `gps_lnav`.
    #[allow(
        clippy::approx_constant,
        reason = "the value is the pi of the ICD (Table 66), not core::f64::consts::PI"
    )]
    const PI_ICD: f64 = 3.1415926535898;

    /// The exact power of two `2^n`.
    fn two(n: i32) -> f64 {
        2.0_f64.powi(n)
    }

    // ----- The layout of the encoder (ICD Tables 35, 36 and 40 to 45) -----

    /// Bits of a word of the ICD (Tables 40 to 45).
    const WORD_BITS_ICD: usize = 128;
    /// Bits of the data (1/2) in the even part and of the data (2/2) in the odd part.
    const DATA_EVEN_BITS: usize = 112;
    /// The positions in the 256 bits of the page (the even part from 0, the odd part from 128,
    /// as C packs the words).
    const EVEN_DATA_FROM: usize = 2;
    const EVEN_TAIL_FROM: usize = 114;
    const EVEN_PAD_FROM: usize = 120;
    const ODD_FROM: usize = 128;
    const ODD_DATA_FROM: usize = 130;
    const ODD_FILL_FROM: usize = 146;
    const ODD_CRC_FROM: usize = 210;
    const ODD_SSP_FROM: usize = 234;
    const ODD_TAIL_FROM: usize = 242;
    const ODD_PAD_FROM: usize = 248;
    const PAGE_BITS_ICD: usize = 256;

    /// A word of 128 bits made field by field, most significant bit first.
    struct WordBits(Vec<bool>);

    impl WordBits {
        fn new() -> WordBits {
            WordBits(Vec::new())
        }

        fn bits(&mut self, width: usize, pattern: u64) -> &mut WordBits {
            for shift in (0..width).rev() {
                self.0.push(pattern >> shift & 1 == 1);
            }
            self
        }

        fn unsigned(&mut self, width: usize, value: u64) -> &mut WordBits {
            assert!(value < 1 << width, "a field value is too wide");
            self.bits(width, value)
        }

        fn signed(&mut self, width: usize, value: i64) -> &mut WordBits {
            let limit = 1_i64 << (width - 1);
            assert!(
                -limit <= value && value < limit,
                "a field value is too wide"
            );
            self.bits(width, value as u64 & ((1 << width) - 1))
        }

        /// The reserved and spare bits: all ones, so that a decoder that reads them shows it.
        fn spare(&mut self, width: usize) -> &mut WordBits {
            self.0.extend(core::iter::repeat_n(true, width));
            self
        }

        fn done(&self) -> Vec<bool> {
            assert_eq!(self.0.len(), WORD_BITS_ICD);
            self.0.clone()
        }
    }

    /// The raw integers of the fields of the words 1 to 6.
    #[derive(Clone, Copy)]
    struct Raw {
        iod: u64,
        toe: u64,
        m0: i64,
        e: u64,
        sqrt_a: u64,
        omg0: i64,
        i0: i64,
        omg: i64,
        idot: i64,
        omgd: i64,
        deln: i64,
        cuc: i64,
        cus: i64,
        crc: i64,
        crs: i64,
        sisa: u64,
        svid: u64,
        cic: i64,
        cis: i64,
        toc: u64,
        f0: i64,
        f1: i64,
        f2: i64,
        ion: [u64; 3],
        storm: u64,
        bgd_e5a: i64,
        bgd_e5b: i64,
        e5b_hs: u64,
        e1b_hs: u64,
        e5b_dvs: u64,
        e1b_dvs: u64,
        wn: u64,
        tow: u64,
        utc: [u64; 8],
    }

    /// The widths of the GST-UTC fields of the word 6 (Table 45): A0, A1, dtLS, tot, WN0t,
    /// WNLSF, DN, dtLSF.
    const UTC_WIDTHS: [usize; 8] = [32, 24, 8, 8, 8, 8, 3, 8];

    /// Record A: every signed field is negative, every unsigned field has its top bit set, and
    /// the fields of one unit have different values.
    fn raw_a() -> Raw {
        Raw {
            iod: 1 << 9 | 5,
            toe: 1 << 13 | 11,
            m0: -(1 << 28) - 7,
            e: 1 << 31 | 9,
            sqrt_a: 1 << 31 | 21,
            omg0: -(1 << 27) - 5,
            i0: -(1 << 29) - 13,
            omg: -(1 << 26) - 17,
            idot: -(1 << 12) - 19,
            omgd: -(1 << 22) - 23,
            deln: -(1 << 14) - 29,
            cuc: -(1 << 13) - 31,
            cus: -(1 << 12) - 37,
            crc: -(1 << 14) - 41,
            crs: -(1 << 13) - 43,
            sisa: 1 << 7 | 3,
            svid: 1 << 5 | 1,
            cic: -(1 << 12) - 47,
            cis: -(1 << 11) - 53,
            toc: 1 << 13 | 17,
            f0: -(1 << 29) - 59,
            f1: -(1 << 19) - 61,
            f2: -(1 << 4) - 3,
            ion: [1 << 10 | 9, 1 << 10 | 3, 1 << 13 | 5],
            storm: 0b1_0101,
            bgd_e5a: -(1 << 8) - 5,
            bgd_e5b: -(1 << 7) - 9,
            e5b_hs: 1,
            e1b_hs: 2,
            e5b_dvs: 1,
            e1b_dvs: 0,
            wn: 1 << 11 | 3,
            tow: 1 << 19 | 17,
            utc: [
                1 << 31 | 1,
                1 << 23 | 3,
                1 << 7 | 5,
                1 << 7 | 7,
                1 << 7 | 9,
                1 << 7 | 11,
                5,
                1 << 7 | 13,
            ],
        }
    }

    /// Record B: every signed field is positive, and the values differ from those of A.
    fn raw_b() -> Raw {
        Raw {
            iod: 7,
            toe: 90,
            m0: (1 << 27) + 4,
            e: 1 << 20 | 6,
            sqrt_a: (1 << 30) + 8,
            omg0: (1 << 26) + 6,
            i0: (1 << 28) + 14,
            omg: (1 << 25) + 18,
            idot: (1 << 11) + 20,
            omgd: (1 << 21) + 24,
            deln: (1 << 13) + 30,
            cuc: (1 << 12) + 32,
            cus: (1 << 11) + 38,
            crc: (1 << 13) + 42,
            crs: (1 << 12) + 44,
            sisa: 12,
            svid: 5,
            cic: (1 << 11) + 48,
            cis: (1 << 10) + 54,
            toc: 80,
            f0: (1 << 28) + 60,
            f1: (1 << 18) + 62,
            f2: (1 << 3) + 2,
            ion: [4, 5, 6],
            storm: 0b0_1010,
            bgd_e5a: (1 << 7) + 6,
            bgd_e5b: (1 << 6) + 10,
            e5b_hs: 2,
            e1b_hs: 1,
            e5b_dvs: 0,
            e1b_dvs: 1,
            wn: 100,
            tow: 1 << 12 | 1 << 9,
            utc: [3, 4, 5, 6, 7, 8, 1, 9],
        }
    }

    /// The word types 1 to 6 of `raw`, in the layout of Tables 40 to 45.
    fn word(kind: usize, raw: &Raw) -> Vec<bool> {
        let mut w = WordBits::new();
        match kind {
            1 => {
                w.unsigned(6, 1)
                    .unsigned(10, raw.iod)
                    .unsigned(14, raw.toe)
                    .signed(32, raw.m0)
                    .unsigned(32, raw.e)
                    .unsigned(32, raw.sqrt_a)
                    .spare(2);
            }
            2 => {
                w.unsigned(6, 2)
                    .unsigned(10, raw.iod)
                    .signed(32, raw.omg0)
                    .signed(32, raw.i0)
                    .signed(32, raw.omg)
                    .signed(14, raw.idot)
                    .spare(2);
            }
            3 => {
                w.unsigned(6, 3)
                    .unsigned(10, raw.iod)
                    .signed(24, raw.omgd)
                    .signed(16, raw.deln)
                    .signed(16, raw.cuc)
                    .signed(16, raw.cus)
                    .signed(16, raw.crc)
                    .signed(16, raw.crs)
                    .unsigned(8, raw.sisa);
            }
            4 => {
                w.unsigned(6, 4)
                    .unsigned(10, raw.iod)
                    .unsigned(6, raw.svid)
                    .signed(16, raw.cic)
                    .signed(16, raw.cis)
                    .unsigned(14, raw.toc)
                    .signed(31, raw.f0)
                    .signed(21, raw.f1)
                    .signed(6, raw.f2)
                    .spare(2);
            }
            5 => {
                w.unsigned(6, 5)
                    .unsigned(11, raw.ion[0])
                    .unsigned(11, raw.ion[1])
                    .unsigned(14, raw.ion[2])
                    .unsigned(5, raw.storm)
                    .signed(10, raw.bgd_e5a)
                    .signed(10, raw.bgd_e5b)
                    .unsigned(2, raw.e5b_hs)
                    .unsigned(2, raw.e1b_hs)
                    .unsigned(1, raw.e5b_dvs)
                    .unsigned(1, raw.e1b_dvs)
                    .unsigned(12, raw.wn)
                    .unsigned(20, raw.tow)
                    .spare(23);
            }
            6 => {
                w.unsigned(6, 6);
                for (width, value) in UTC_WIDTHS.iter().zip(raw.utc) {
                    w.unsigned(*width, value);
                }
                w.unsigned(20, raw.tow).spare(3);
            }
            _ => panic!("no such word type"),
        }
        w.done()
    }

    /// A word of another type than 1 to 6: the type, then ones.
    fn other_word(kind: u64) -> Vec<bool> {
        WordBits::new().unsigned(6, kind).spare(122).done()
    }

    /// The bits of the page that a variant changes before the CRC is made.
    #[derive(Clone, Copy, Default)]
    struct Variant {
        /// The even/odd bit of the even part is 1.
        even_flag: bool,
        /// The even/odd bit of the odd part is 0.
        odd_flag: bool,
        /// The page type bit of the even part is 1 (alert page).
        alert_even: bool,
        /// The page type bit of the odd part is 1 (alert page).
        alert_odd: bool,
    }

    /// The CRC of the ICD (5.1.9.4, Eq. 24 and 25): the remainder of m(X) X^24 divided by
    /// G(X) = (1+X)P(X), bit by bit; the 24 bits are p1 (the coefficient of X^23) first.
    fn icd_crc(message: &[bool]) -> u32 {
        // P(X) of Eq. 25 and G(X) of Eq. 24.
        let p = [23_u32, 17, 13, 12, 11, 9, 8, 7, 5, 3, 0]
            .iter()
            .fold(0_u32, |sum, exponent| sum | 1 << exponent);
        let generator = p ^ (p << 1);
        let mut remainder = 0_u32;
        for bit in message {
            let feedback = (remainder >> 23 & 1) ^ u32::from(*bit);
            remainder = remainder << 1 & 0xFF_FFFF;
            if feedback == 1 {
                remainder ^= generator & 0xFF_FFFF;
            }
        }
        remainder
    }

    /// The 256 bits of a page made from the word of 128 bits (Tables 35 and 36), with the CRC.
    fn page_bits(word: &[bool], variant: Variant) -> Vec<bool> {
        assert_eq!(word.len(), WORD_BITS_ICD);
        let mut page = vec![false; PAGE_BITS_ICD];
        page[0] = variant.even_flag;
        page[1] = variant.alert_even;
        page[EVEN_DATA_FROM..EVEN_TAIL_FROM].copy_from_slice(&word[..DATA_EVEN_BITS]);
        // The tail bits are 0 (4.3.2.2); the pad bits of the packing are 1.
        page[EVEN_PAD_FROM..ODD_FROM].fill(true);
        page[ODD_FROM] = !variant.odd_flag;
        page[ODD_FROM + 1] = variant.alert_odd;
        page[ODD_DATA_FROM..ODD_FILL_FROM].copy_from_slice(&word[DATA_EVEN_BITS..]);
        // OSNMA, SAR and spare (E1-B) or Reserved 1 (E5b-I): 64 bits, covered by the CRC.
        for (index, bit) in page[ODD_FILL_FROM..ODD_CRC_FROM].iter_mut().enumerate() {
            *bit = index % 3 == 0;
        }
        // SSP (E1-B) or Reserved 2 (E5b-I): 8 bits, not covered by the CRC.
        page[ODD_SSP_FROM..ODD_TAIL_FROM].fill(true);
        page[ODD_PAD_FROM..].fill(true);
        let mut covered = page[..EVEN_TAIL_FROM].to_vec();
        covered.extend_from_slice(&page[ODD_FROM..ODD_CRC_FROM]);
        assert_eq!(covered.len(), 114 + 82);
        let crc = icd_crc(&covered);
        for (index, bit) in page[ODD_CRC_FROM..ODD_SSP_FROM].iter_mut().enumerate() {
            *bit = crc >> (23 - index) & 1 == 1;
        }
        page
    }

    /// The 8 words of UBX-RXM-SFRBX of a page (C `src/rcv/ublox.c:940-942`: 32 bits each,
    /// most significant bit first).
    fn words_of(page: &[bool]) -> [u32; WORDS_PER_PAGE] {
        let mut words = [0_u32; WORDS_PER_PAGE];
        for (index, word) in words.iter_mut().enumerate() {
            *word = page[index * 32..(index + 1) * 32]
                .iter()
                .fold(0, |sum, bit| sum << 1 | u32::from(*bit));
        }
        words
    }

    /// The page of a word, nominal.
    fn page(word: &[bool]) -> [u32; WORDS_PER_PAGE] {
        words_of(&page_bits(word, Variant::default()))
    }

    /// The pages of the words 1 to 6 of `raw`, in the order 1, 2, 3, 4, 6, 5 (the order of
    /// the broadcast that completes a record at the word 5).
    pub(crate) fn pages_in_order(raw_kind: char, svid: u64) -> [[u32; WORDS_PER_PAGE]; 6] {
        let mut raw = if raw_kind == 'a' { raw_a() } else { raw_b() };
        raw.svid = svid;
        let w = |kind| page(&word(kind, &raw));
        [w(1), w(2), w(3), w(4), w(6), w(5)]
    }

    /// The satellite of the tests.
    fn galileo(prn: u8) -> Satellite {
        Satellite::new(System::Galileo, prn).unwrap()
    }

    /// The record that the pages of `raw` give, from the chosen integers (A1). `shift` is
    /// the change of the week of `toe` and `toc` (A3).
    fn expected(raw: &Raw, shift: i32) -> Ephemeris {
        let week = i32::try_from(raw.wn).unwrap() + 1024;
        let time = |w: i32, s: f64| Time::from_gps_week(w, s).unwrap();
        let sqrt_a = raw.sqrt_a as f64 * two(-19);
        Ephemeris {
            satellite: galileo(u8::try_from(raw.svid).unwrap()),
            iode: i32::try_from(raw.iod).unwrap(),
            iodc: 0,
            sva: u8::try_from(raw.sisa).unwrap(),
            svh: u32::try_from(raw.e5b_hs << 7 | raw.e5b_dvs << 6 | raw.e1b_hs << 1 | raw.e1b_dvs)
                .unwrap(),
            week: week + shift,
            code: 513,
            flag: 0,
            toe: time(week + shift, raw.toe as f64 * 60.0),
            toc: time(week + shift, raw.toc as f64 * 60.0),
            ttr: time(week, raw.tow as f64),
            a: sqrt_a * sqrt_a,
            e: raw.e as f64 * two(-33),
            i0: raw.i0 as f64 * two(-31) * PI_ICD,
            omg0: raw.omg0 as f64 * two(-31) * PI_ICD,
            omg: raw.omg as f64 * two(-31) * PI_ICD,
            m0: raw.m0 as f64 * two(-31) * PI_ICD,
            deln: raw.deln as f64 * two(-43) * PI_ICD,
            omgd: raw.omgd as f64 * two(-43) * PI_ICD,
            idot: raw.idot as f64 * two(-43) * PI_ICD,
            crc: raw.crc as f64 * two(-5),
            crs: raw.crs as f64 * two(-5),
            cuc: raw.cuc as f64 * two(-29),
            cus: raw.cus as f64 * two(-29),
            cic: raw.cic as f64 * two(-29),
            cis: raw.cis as f64 * two(-29),
            toes: raw.toe as f64 * 60.0,
            fit: 0.0,
            f0: raw.f0 as f64 * two(-34),
            f1: raw.f1 as f64 * two(-46),
            f2: raw.f2 as f64 * two(-59),
            group_delay: GroupDelay::Galileo {
                e1_e5a: raw.bgd_e5a as f64 * two(-32),
                e1_e5b: raw.bgd_e5b as f64 * two(-32),
            },
        }
    }

    /// Pushes the pages in order and gives the results.
    fn feed(
        decoder: &mut GalileoInav,
        satellite: Satellite,
        pages: &[[u32; WORDS_PER_PAGE]],
    ) -> Vec<Option<NavEvent>> {
        pages
            .iter()
            .map(|words| decoder.push(satellite, words))
            .collect()
    }

    /// The event of the pages, which must be the last result and the only one.
    fn only_last(results: Vec<Option<NavEvent>>) -> Ephemeris {
        let (last, before) = results.split_last().unwrap();
        assert!(
            before.iter().all(Option::is_none),
            "an event before the word 5"
        );
        match last {
            Some(NavEvent::Ephemeris(eph)) => eph.clone(),
            _ => panic!("no event at the word 5"),
        }
    }

    // ----- Rule A1: the fields -----

    /// Every field of the record, from the words of record A (negative signed values, unsigned
    /// values with the top bit set) and of record B (positive values). Source: ICD Tables 40 to
    /// 45, 65, 68, 70 (the bits and the scale factors) and C `src/rcvraw.c:261-336`; the
    /// comparison is exact (`assert_eq!`), as the scale factors are exact powers of two (KE5).
    /// The ionosphere fields and the fields of the word 6 are not zero and must not reach a
    /// field.
    #[test]
    fn every_field_is_decoded() {
        for (raw_kind, raw) in [('a', raw_a()), ('b', raw_b())] {
            let mut decoder = GalileoInav::new();
            let pages = pages_in_order(raw_kind, raw.svid);
            let eph = only_last(feed(
                &mut decoder,
                galileo(u8::try_from(raw.svid).unwrap()),
                &pages,
            ));
            assert_eq!(eph, expected(&raw, 0), "record {raw_kind}");
        }
    }

    // ----- Rule A2: the health -----

    /// `svh` of `src/rcvraw.c:328`, `(e5b_hs<<7)|(e5b_dvs<<6)|(e1b_hs<<1)|e1b_dvs`, one field
    /// at a time (ICD Tables 78, 81 and 82), worked by hand.
    #[test]
    fn health_bits_are_placed_by_the_c_formula() {
        // (e5b_hs, e1b_hs, e5b_dvs, e1b_dvs, svh)
        let cases = [
            (1, 0, 0, 0, 128),
            (2, 0, 0, 0, 256),
            (3, 0, 0, 0, 384),
            (0, 1, 0, 0, 2),
            (0, 2, 0, 0, 4),
            (0, 3, 0, 0, 6),
            (0, 0, 1, 0, 64),
            (0, 0, 0, 1, 1),
            (0, 0, 0, 0, 0),
        ];
        for (e5b_hs, e1b_hs, e5b_dvs, e1b_dvs, svh) in cases {
            let mut raw = raw_b();
            (raw.e5b_hs, raw.e1b_hs, raw.e5b_dvs, raw.e1b_dvs) = (e5b_hs, e1b_hs, e5b_dvs, e1b_dvs);
            let w = |kind| page(&word(kind, &raw));
            let pages = [w(1), w(2), w(3), w(4), w(6), w(5)];
            let eph = only_last(feed(&mut GalileoInav::new(), galileo(5), &pages));
            assert_eq!(eph.svh, svh, "health {e5b_hs} {e1b_hs} {e5b_dvs} {e1b_dvs}");
        }
    }

    // ----- Rule A3: the times -----

    /// The week of `toe` and `toc` (C `src/rcvraw.c:329-335`, ICD Table 67 and 5.1.2: the GST
    /// week plus 1024 is the GPS week). The expected times are written by hand as
    /// `Time::from_gps_week(GST week + 1024, s)`.
    #[test]
    fn toe_week_follows_the_half_week_rule() {
        // The limit of half a week by hand: 84 hours of 3600 s, so the raw `toe` of the
        // limit is 84 * 60 and the time of week of the limit is 84 * 3600.
        let half_week_toe: u64 = 84 * 60;
        let half_week_tow: u64 = 84 * 3600;
        // (toe, tow, toc, change of the week); `toe - tow` in the comments, in s.
        let cases: [(u64, u64, u64, i32); 7] = [
            // T1: `toe` a little after the time of week: the same week
            (90, 1 << 12, 80, 0),
            // T2: below -302400: `toe`, `toc` and `week` are in the next week
            (90, 3 << 17, 80, 1),
            // T3: above 302400: the week before
            (1 << 13, 1 << 17, 70, -1),
            // T4: exactly 302400: no change (C uses `>`)
            (half_week_toe, 0, 70, 0),
            // T5: exactly -302400: no change (C uses `<`)
            (0, half_week_tow, 70, 0),
            // one second beyond the limit, both ways
            (half_week_toe + 1, 0, 70, -1),
            (0, half_week_tow + 60, 70, 1),
        ];
        for (toe, tow, toc, shift) in cases {
            let mut raw = raw_b();
            (raw.toe, raw.tow, raw.toc) = (toe, tow, toc);
            let w = |kind| page(&word(kind, &raw));
            let pages = [w(1), w(2), w(3), w(4), w(6), w(5)];
            let eph = only_last(feed(&mut GalileoInav::new(), galileo(5), &pages));
            let gps_week = i32::try_from(raw.wn).unwrap() + 1024;
            let hand = |week: i32, seconds: u64| Time::from_gps_week(week, seconds as f64).unwrap();
            assert_eq!(eph.week, gps_week + shift, "toe {toe} tow {tow}");
            assert_eq!(
                eph.toe,
                hand(gps_week + shift, toe * 60),
                "toe {toe} tow {tow}"
            );
            assert_eq!(
                eph.toc,
                hand(gps_week + shift, toc * 60),
                "toc {toe} tow {tow}"
            );
            // `ttr` stays in the week of the message
            assert_eq!(eph.ttr, hand(gps_week, tow), "ttr {toe} tow {tow}");
            assert_ne!(eph.toe, eph.toc);
        }
    }

    // ----- Rule A4: records and buffer -----

    /// A new decoder with the record of `raw_b` already given; returns the decoder, the pages
    /// and the satellite.
    fn decoder_with_record() -> (GalileoInav, [[u32; WORDS_PER_PAGE]; 6], Satellite) {
        let mut decoder = GalileoInav::new();
        let pages = pages_in_order('b', 5);
        let eph = only_last(feed(&mut decoder, galileo(5), &pages));
        assert_eq!(eph, expected(&raw_b(), 0));
        (decoder, pages, galileo(5))
    }

    /// The words 1, 2, 3, 4, 6 and 5 give one event, at the word 5 (C
    /// `src/rcv/ublox.c:972-973`); words 1 to 5 without a word 6 give nothing at the word 5,
    /// the word 6 gives nothing, and the next word 5 gives the event (C
    /// `src/rcvraw.c:362`); without the word 2 the word 5 gives nothing (C
    /// `src/rcvraw.c:311-315`).
    #[test]
    fn the_word_5_gives_the_event_when_the_words_1_to_4_and_6_are_there() {
        let pages = pages_in_order('b', 5);
        let results = feed(&mut GalileoInav::new(), galileo(5), &pages);
        assert!(results[..5].iter().all(Option::is_none));
        assert!(results[5].is_some());

        let mut decoder = GalileoInav::new();
        let w = |kind| page(&word(kind, &raw_b()));
        let sat = galileo(5);
        for kind in [1, 2, 3, 4, 5] {
            assert!(decoder.push(sat, &w(kind)).is_none(), "word {kind}");
        }
        assert!(decoder.push(sat, &w(6)).is_none());
        let eph = match decoder.push(sat, &w(5)) {
            Some(NavEvent::Ephemeris(eph)) => eph,
            _ => panic!("no event"),
        };
        assert_eq!(eph, expected(&raw_b(), 0));

        let mut decoder = GalileoInav::new();
        for kind in [1, 3, 4, 6, 5] {
            assert!(decoder.push(sat, &w(kind)).is_none(), "word {kind}");
        }
        // the missing word arrives: the next word 5 gives the event
        assert!(decoder.push(sat, &w(2)).is_none());
        assert!(decoder.push(sat, &w(5)).is_some());
    }

    /// The word types 7, 10, 16 and 63 give nothing and change no slot (C
    /// `src/rcv/ublox.c:963`): their data are all ones, so a slot that they changed would
    /// change the record.
    #[test]
    fn word_types_above_6_change_nothing() {
        let w = |kind| page(&word(kind, &raw_b()));
        let mut decoder = GalileoInav::new();
        let sat = galileo(5);
        for kind in [1, 2, 3, 4, 6] {
            assert!(decoder.push(sat, &w(kind)).is_none());
        }
        for kind in [7, 10, 16, 63] {
            assert!(
                decoder.push(sat, &page(&other_word(kind))).is_none(),
                "type {kind}"
            );
        }
        let eph = match decoder.push(sat, &w(5)) {
            Some(NavEvent::Ephemeris(eph)) => eph,
            _ => panic!("no event"),
        };
        assert_eq!(eph, expected(&raw_b(), 0));
    }

    /// The same record again gives nothing; a new `toc` (a new word 4), a new `toe` (a new
    /// word 1) and a new IODnav in the words 1 to 4 each give an event (C
    /// `src/rcv/ublox.c:985-989`).
    #[test]
    fn a_record_is_new_by_toc_toe_or_iodnav() {
        // the same pages again
        let (mut decoder, pages, sat) = decoder_with_record();
        assert!(feed(&mut decoder, sat, &pages).iter().all(Option::is_none));

        // only a new toc
        let mut raw = raw_b();
        raw.toc = 81;
        let w = |kind| page(&word(kind, &raw));
        assert!(decoder.push(sat, &w(4)).is_none());
        let eph = match decoder.push(sat, &w(5)) {
            Some(NavEvent::Ephemeris(eph)) => eph,
            _ => panic!("no event for a new toc"),
        };
        assert_eq!(eph, expected(&raw, 0));
        // and nothing more for the same data
        assert!(decoder.push(sat, &w(5)).is_none());

        // only a new toe, in the same decoder (the last record has the new toc)
        raw.toe = 91;
        let w = |kind| page(&word(kind, &raw));
        assert!(decoder.push(sat, &w(1)).is_none());
        let eph = match decoder.push(sat, &w(5)) {
            Some(NavEvent::Ephemeris(eph)) => eph,
            _ => panic!("no event for a new toe"),
        };
        assert_eq!(eph, expected(&raw, 0));

        // a new IODnav in the words 1 to 4: the same toe and toc
        raw.iod = 8;
        let w = |kind| page(&word(kind, &raw));
        for kind in [1, 2, 3, 4] {
            assert!(decoder.push(sat, &w(kind)).is_none());
        }
        let eph = match decoder.push(sat, &w(5)) {
            Some(NavEvent::Ephemeris(eph)) => eph,
            _ => panic!("no event for a new IODnav"),
        };
        assert_eq!(eph, expected(&raw, 0));
    }

    /// An IODnav of one of the words 1 to 4 that differs from the others gives nothing (C
    /// `src/rcvraw.c:317-321`), for each of the four words; then a good word and the word 5
    /// give the event.
    #[test]
    fn a_different_iodnav_in_one_word_gives_nothing() {
        let good = raw_b();
        let mut bad = raw_b();
        bad.iod = 6;
        for wrong in [1_usize, 2, 3, 4] {
            let mut decoder = GalileoInav::new();
            let sat = galileo(5);
            for kind in [1, 2, 3, 4] {
                let source = if kind == wrong { &bad } else { &good };
                assert!(decoder.push(sat, &page(&word(kind, source))).is_none());
            }
            assert!(decoder.push(sat, &page(&word(6, &good))).is_none());
            assert!(
                decoder.push(sat, &page(&word(5, &good))).is_none(),
                "word {wrong}"
            );
            // a good word again and the word 5
            assert!(decoder.push(sat, &page(&word(wrong, &good))).is_none());
            let eph = match decoder.push(sat, &page(&word(5, &good))) {
                Some(NavEvent::Ephemeris(eph)) => eph,
                _ => panic!("no event after the good word {wrong}"),
            };
            assert_eq!(eph, expected(&good, 0));
        }
    }

    /// Two satellites keep their own buffer and their own last record (C `raw->subfrm[sat-1]`
    /// and `raw->nav.eph[sat-1]`); a satellite of another system gives nothing.
    #[test]
    fn satellites_keep_their_own_state() {
        let a = pages_in_order('a', 33);
        let b = pages_in_order('b', 5);
        let (sat_a, sat_b) = (galileo(33), galileo(5));
        let mut decoder = GalileoInav::new();
        // the words of the satellites are mixed; a buffer shared by both would break a record
        for index in 0..4 {
            assert!(decoder.push(sat_a, &a[index]).is_none());
            assert!(decoder.push(sat_b, &b[index]).is_none());
        }
        assert!(decoder.push(sat_a, &a[4]).is_none());
        assert!(decoder.push(sat_b, &b[4]).is_none());
        let eph_b = match decoder.push(sat_b, &b[5]) {
            Some(NavEvent::Ephemeris(eph)) => eph,
            _ => panic!("no event for E05"),
        };
        let eph_a = match decoder.push(sat_a, &a[5]) {
            Some(NavEvent::Ephemeris(eph)) => eph,
            _ => panic!("no event for E33"),
        };
        assert_eq!(eph_a, expected(&raw_a(), 0));
        assert_eq!(eph_b, expected(&raw_b(), 0));
        // each satellite has its own last record: both repeat without an event
        assert!(decoder.push(sat_a, &a[5]).is_none());
        assert!(decoder.push(sat_b, &b[5]).is_none());
        // a GPS satellite gives nothing
        let gps = Satellite::new(System::Gps, 5).unwrap();
        assert!(feed(&mut decoder, gps, &b).iter().all(Option::is_none));
    }

    // ----- Rule A5: the page checks -----

    /// Whether a page is stored. The decoder has the record of A; the page under test is a
    /// word 4 with a new `toc`; the word 5 that follows gives an event only when that page
    /// was stored (C `src/rcv/ublox.c:961-973`).
    fn stores_word4(page: &[u32; WORDS_PER_PAGE]) -> bool {
        let raw = raw_a();
        let pages = pages_in_order('a', raw.svid);
        let sat = galileo(u8::try_from(raw.svid).unwrap());
        let mut decoder = GalileoInav::new();
        assert!(feed(&mut decoder, sat, &pages)[5].is_some());
        assert!(decoder.push(sat, page).is_none());
        decoder.push(sat, &pages[5]).is_some()
    }

    /// The same for a word 6, whose fields no record uses (KE3): a flipped bit that is not
    /// found by a check cannot change anything else. The decoder has the words 1 to 5; the
    /// word 5 after the page under test gives an event only when that word 6 was stored.
    fn stores_word6(page: &[u32; WORDS_PER_PAGE]) -> bool {
        let raw = raw_b();
        let sat = galileo(5);
        let mut decoder = GalileoInav::new();
        for kind in [1, 2, 3, 4, 5] {
            assert!(decoder.push(sat, &self::page(&word(kind, &raw))).is_none());
        }
        assert!(decoder.push(sat, page).is_none());
        decoder.push(sat, &self::page(&word(5, &raw))).is_some()
    }

    /// The word 4 of A with a new `toc`.
    fn word4_new_toc() -> Vec<bool> {
        let mut raw = raw_a();
        raw.toc = 1 << 13 | 19;
        word(4, &raw)
    }

    fn with_flip(mut bits: Vec<bool>, position: usize) -> [u32; WORDS_PER_PAGE] {
        bits[position] = !bits[position];
        words_of(&bits)
    }

    /// The even/odd bits (C `src/rcv/ublox.c:948-951`): a 1 in the even part and a 0 in the
    /// odd part, each with a correct CRC. The control page is stored.
    #[test]
    fn wrong_even_odd_bits_are_rejected() {
        let word = word4_new_toc();
        assert!(stores_word4(&words_of(&page_bits(
            &word,
            Variant::default()
        ))));
        for variant in [
            Variant {
                even_flag: true,
                ..Variant::default()
            },
            Variant {
                odd_flag: true,
                ..Variant::default()
            },
        ] {
            assert!(!stores_word4(&words_of(&page_bits(&word, variant))));
        }
    }

    /// An alert page (C `src/rcv/ublox.c:952`): the page type bit in the even part or in the
    /// odd part, with a correct CRC, is not stored.
    #[test]
    fn alert_pages_are_rejected() {
        let word = word4_new_toc();
        for variant in [
            Variant {
                alert_even: true,
                ..Variant::default()
            },
            Variant {
                alert_odd: true,
                ..Variant::default()
            },
        ] {
            assert!(!stores_word4(&words_of(&page_bits(&word, variant))));
        }
    }

    /// One flipped bit in each part that the CRC covers (ICD 4.3.2.3 and 5.1.9.4; C
    /// `src/rcv/ublox.c:954-960`) is rejected: the data of the even part, the data of the odd
    /// part, the 64 bits between the data and the CRC, and the CRC field itself, at the first
    /// and the last bit of the part where the word 4 allows it (the bits before 24 are the
    /// type, the IODnav and the SVID, and a flip there changes the word); the word 6, whose
    /// fields are read past, gives the bits from 8.
    #[test]
    fn a_flipped_covered_bit_is_rejected() {
        let word4 = page_bits(&word4_new_toc(), Variant::default());
        assert!(stores_word4(&words_of(&word4)));
        for position in [24, 42, 113, 130, 145, 146, 177, 209, 210, 221, 233] {
            assert!(
                !stores_word4(&with_flip(word4.clone(), position)),
                "bit {position}"
            );
        }
        let word6 = page_bits(&word(6, &raw_b()), Variant::default());
        assert!(stores_word6(&words_of(&word6)));
        for position in [8, 9, 20, 113, 130, 145, 209, 210, 233] {
            assert!(
                !stores_word6(&with_flip(word6.clone(), position)),
                "bit {position}"
            );
        }
    }

    /// One flipped bit in each part that the CRC does not cover (even tail, even pad, odd SSP
    /// or Reserved 2, odd tail, odd pad) is accepted: the page is stored.
    #[test]
    fn a_flipped_uncovered_bit_is_accepted() {
        let word4 = page_bits(&word4_new_toc(), Variant::default());
        for position in [114, 117, 119, 120, 127, 234, 238, 241, 242, 247, 248, 255] {
            assert!(
                stores_word4(&with_flip(word4.clone(), position)),
                "bit {position}"
            );
        }
        let word6 = page_bits(&word(6, &raw_b()), Variant::default());
        for position in [114, 119, 120, 127, 234, 241, 242, 247, 248, 255] {
            assert!(
                stores_word6(&with_flip(word6.clone(), position)),
                "bit {position}"
            );
        }
    }

    // ----- Rule A6: the satellite -----

    /// An SVID that is no Galileo satellite (0, 37 and 63; ICD Table 75: 1 to 36 are
    /// defined) gives nothing (C `src/rcvraw.c:322-325`). An SVID of another satellite gives
    /// nothing (C `src/rcv/ublox.c:975-978`) and does not change the state: the pages with the
    /// right SVID then give the event.
    #[test]
    fn the_svid_must_be_the_satellite_of_the_message() {
        for svid in [0, 37, 63] {
            let pages = pages_in_order('b', svid);
            let results = feed(&mut GalileoInav::new(), galileo(5), &pages);
            assert!(results.iter().all(Option::is_none), "SVID {svid}");
        }
        let mut decoder = GalileoInav::new();
        let sat = galileo(5);
        let wrong = pages_in_order('b', 7);
        assert!(feed(&mut decoder, sat, &wrong).iter().all(Option::is_none));
        let right = pages_in_order('b', 5);
        assert!(decoder.push(sat, &right[3]).is_none());
        let eph = match decoder.push(sat, &right[5]) {
            Some(NavEvent::Ephemeris(eph)) => eph,
            _ => panic!("no event for the right SVID"),
        };
        assert_eq!(eph, expected(&raw_b(), 0));
    }
}
