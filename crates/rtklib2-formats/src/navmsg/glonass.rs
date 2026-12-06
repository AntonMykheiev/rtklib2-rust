// Derived from RTKLIB-EX (commit 62d4677), Copyright (c) 2007-2020, T. Takasu. BSD 2-Clause license, see LICENSE.

//! Decoder of the GLONASS navigation strings.
//!
//! [`GlonassNav`] keeps the strings 1 to 4 of every GLONASS satellite.
//! [`GlonassNav::push`] takes the four data words of one string as a receiver delivers
//! them and gives a [`NavEvent::GlonassEphemeris`] when the string 4 completes a new
//! ephemeris.
//!
//! It ports these functions of the reference commit (RTKLIB-EX `62d4677`):
//!
//! - `decode_gnav` (`src/rcv/ublox.c:1110-1166`): the four words go big-endian into a
//!   16-byte buffer (`src/rcv/ublox.c:1123-1125`); a string with a wrong Hamming code
//!   is dropped (`src/rcv/ublox.c:1127-1130`); the string number (4 bits) must be 1 to
//!   15 (`src/rcv/ublox.c:1131-1135`); a change of the frame id, the two bytes 12 and
//!   13 of the buffer, clears the strings 1 to 4 of the satellite
//!   (`src/rcv/ublox.c:1136-1141`); the first 10 bytes of the string are stored
//!   (`src/rcv/ublox.c:1142`); the string 4 starts the ephemeris decoder
//!   (`src/rcv/ublox.c:1144-1159`); a record whose `iode` equals the `iode` of the last
//!   record of the satellite is not new (`src/rcv/ublox.c:1153`, C without the receiver
//!   option `-EPHALL`);
//! - `test_glostr` (`src/rcvraw.c:866-898`): the Hamming code of the string;
//! - `decode_glostr_eph` (`src/rcvraw.c:900-973`): the fields of the strings 1 to 4 and
//!   the times.
//!
//! The source of every bit position, scale factor and time rule is the C code at the
//! reference commit. The GLONASS interface control document, edition 5.1 (2008), Table
//! 4.5 (scale factors), Table 4.6 (the bits of the strings) and Table 4.13 (the Hamming
//! code), agrees with it for every field: the planner and the reviewer of task RR-30
//! compared them with the C lines, and the implementer compared the layout of the test
//! encoder with the pages of the PDF (see the test module). The
//! u-blox document UBX-22008968 R01 (3.17.9.1) does not describe the layout of the
//! words or the frame id: C is the only source for them.
//!
//! # Bit positions
//!
//! The words of a string are put into a buffer of 16 bytes. The position p of a bit of
//! the buffer (0 is the most significant bit of byte 0) is the bit 85 - p of the string
//! in the interface document. The positions 0 to 84 hold the 85 bits of the string; the
//! position 0 is the idle bit 85. The decoder keeps the first 10 bytes of each string
//! (positions 0 to 79, so without the five Hamming check bits beta1 to beta5 of the
//! string, which are only needed for the check). Bytes 12 and 13 are the frame id.
//!
//! # Differences from C
//!
//! - KG1: `gamn` uses the exact power of two 2^-40. C has the literal `P2_40`
//!   (`src/rtklib.h:553`), which is 2 ulp below 2^-40. So `gamn` can differ from C by 2
//!   ulp, and in rare cases the twelfth digit of the RINEX text of C differs by 1 unit.
//!   A check against C compares numbers with the bound of the printed digits, not the
//!   text. All other scale factors are the same numbers as in C (`P2_11`, `P2_20` and
//!   `P2_30` are exact, `src/rtklib.h:536`, `540` and `546`).
//! - KG2: a string with a wrong Hamming code or a string number outside 1 to 15 gives
//!   `None` here. C returns -1, an error (`src/rcv/ublox.c:1127-1135`). The other
//!   reasons that give no record (the string numbers 1 to 4 are not all there, the slot
//!   is not a GLONASS satellite or not the satellite of the message, an `iode` that is
//!   not new) are no difference: C returns 0 there (`src/rcv/ublox.c:1147-1154`), which
//!   is no error, and this decoder gives `None` as C gives no record.
//! - KG3: the UTC parameters of the string 5 are not read (C
//!   `src/rcv/ublox.c:1160-1164`): no type of the library holds them.
//! - KG4: a time before 1980 follows the floor division of `Time::to_gps_week` of
//!   `rtklib2-core`. C truncates toward zero there.
//! - KG5: there is no option `-EPHALL`: the `iode` rule always applies.
//!
//! The receiver time comes from the caller, as C `raw->time`: the day of the times of a
//! record is the UTC day of `time`.
//!
//! # Example
//!
//! ```
//! use rtklib2_core::sat::{Satellite, System};
//! use rtklib2_core::time::Time;
//! use rtklib2_formats::navmsg::glonass::{GlonassNav, WORDS_PER_STRING};
//!
//! let mut decoder = GlonassNav::new();
//! let sat = Satellite::new(System::Glonass, 5)?;
//! let time = Time::from_calendar([2026.0, 12.0, 5.0, 0.0, 0.0, 0.0])?;
//! // Four words that are all zero: the string number is 0, so nothing is made.
//! assert!(decoder.push(sat, &[0; WORDS_PER_STRING], 0, time).is_none());
//! # Ok::<(), rtklib2_core::Error>(())
//! ```

use alloc::collections::BTreeMap;

use rtklib2_core::ephemeris::GlonassEphemeris;
use rtklib2_core::sat::{Satellite, System};
use rtklib2_core::time::Time;

use super::NavEvent;
use super::bits::{Cursor, get_bitu, p2_neg};

/// Number of words of a string (C: `raw->len<24+off`, 4 words of 4 bytes,
/// `src/rcv/ublox.c:1119` and the loop `i<4`, `src/rcv/ublox.c:1123`).
pub const WORDS_PER_STRING: usize = 4;

/// Number of bytes of a word.
const WORD_BYTES: usize = 4;

/// Size of the buffer of one string in bytes (C: `buff[64]`, of which the 16 bytes of
/// the four words are used, `src/rcv/ublox.c:1115`, `1123-1125`).
const STRING_BYTES: usize = WORDS_PER_STRING * WORD_BYTES;

/// Number of bytes of a string that are stored (C: `memcpy(..,buff,10)`,
/// `src/rcv/ublox.c:1142`).
const STORED_BYTES: usize = 10;

/// Number of strings that make an ephemeris (C: `decode_glostr_eph` reads the strings 1
/// to 4, `src/rcvraw.c:909-947`).
const EPH_STRINGS: usize = 4;

/// Size of the stored strings 1 to 4 in bytes.
const STORED_STRINGS_BYTES: usize = EPH_STRINGS * STORED_BYTES;

/// Byte offset of the frame id in the buffer of a string (C: `buff+12`,
/// `src/rcv/ublox.c:1138-1140`).
const FRAME_ID_AT: usize = 12;

/// Number of bytes of the frame id (C: `memcpy(fid,buff+12,2)`,
/// `src/rcv/ublox.c:1140`).
const FRAME_ID_BYTES: usize = 2;

/// The decoder of the fields starts at the bit position 1, after the idle bit 85 of the
/// string (C: `int i=1`, `src/rcvraw.c:905`).
const FIRST_BIT: usize = 1;

/// Bit position of the string number (C: `getbitu(buff,1,4)`, `src/rcv/ublox.c:1131`).
const STRING_NO_AT: usize = 1;

/// Width of the string number.
const STRING_NO_BITS: usize = 4;

/// The string that completes an ephemeris (C: `m==4`, `src/rcv/ublox.c:1144`).
const LAST_EPH_STRING: usize = 4;

/// The largest string number (C: `15<m`, `src/rcv/ublox.c:1132`).
const MAX_STRING_NO: usize = 15;

/// Number of bytes of the string that the Hamming check reads (C: the loop `j<11`,
/// `src/rcvraw.c:892`).
const HAMMING_BYTES: usize = 11;

/// Number of sums of the Hamming check (C: the loop `i<8`, `src/rcvraw.c:891`): the
/// seven check sums C1 to C7 and the sum of all bits.
const HAMMING_SUMS: usize = 8;

/// Number of sums that are 1 when one check bit beta1 to beta7 is wrong (C: `n==2`,
/// `src/rcvraw.c:897`): the sum of the bit and the sum of all bits.
const HAMMING_ONE_CHECK_BIT_SUMS: usize = 2;

/// The masks of the Hamming code: the bits of the string that go into each sum (C:
/// `mask_hamming`, `src/rcvraw.c:878-887`). The last row is the sum of all bits.
const MASK_HAMMING: [[u8; HAMMING_BYTES]; HAMMING_SUMS] = [
    [
        0x55, 0x55, 0x5A, 0xAA, 0xAA, 0xAA, 0xB5, 0x55, 0x6A, 0xD8, 0x08,
    ],
    [
        0x66, 0x66, 0x6C, 0xCC, 0xCC, 0xCC, 0xD9, 0x99, 0xB3, 0x68, 0x10,
    ],
    [
        0x87, 0x87, 0x8F, 0x0F, 0x0F, 0x0F, 0x1E, 0x1E, 0x3C, 0x70, 0x20,
    ],
    [
        0x07, 0xF8, 0x0F, 0xF0, 0x0F, 0xF0, 0x1F, 0xE0, 0x3F, 0x80, 0x40,
    ],
    [
        0xF8, 0x00, 0x0F, 0xFF, 0xF0, 0x00, 0x1F, 0xFF, 0xC0, 0x00, 0x80,
    ],
    [
        0x00, 0x00, 0x0F, 0xFF, 0xFF, 0xFF, 0xE0, 0x00, 0x00, 0x01, 0x00,
    ],
    [
        0xFF, 0xFF, 0xF0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x02, 0x00,
    ],
    [
        0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xF8,
    ],
];

/// Scale of a position (C: `P2_11`, `src/rtklib.h:536`).
const SCALE_POS: f64 = p2_neg(11);
/// Scale of a velocity (C: `P2_20`, `src/rtklib.h:540`).
const SCALE_VEL: f64 = p2_neg(20);
/// Scale of an acceleration, of `taun` and of `dtaun` (C: `P2_30`, `src/rtklib.h:546`).
const SCALE_ACC: f64 = p2_neg(30);
/// Scale of `gamn` (C: `P2_40`, `src/rtklib.h:553`; see KG1).
const SCALE_GAMN: f64 = p2_neg(40);

/// Factor from km to m of a position, velocity or acceleration (C: `1E3`,
/// `src/rcvraw.c:915-917`).
const KM_TO_M: f64 = 1E3;

/// Seconds of a day (C: `86400.0`, `src/rcvraw.c:962`).
const DAY_SECS: f64 = 86400.0;

/// Half a day, the window around the receiver time (C: `43200.0`,
/// `src/rcvraw.c:964-965`).
const HALF_DAY_SECS: f64 = 43200.0;

/// Seconds of the Moscow time before UTC (C: `10800.0`, `src/rcvraw.c:963`, `967`).
const MOSCOW_SECS: f64 = 10800.0;

/// Seconds of an hour (C: `3600.0`, `src/rcvraw.c:963`).
const HOUR_SECS: f64 = 3600.0;

/// Seconds of a minute (C: `60.0`, `src/rcvraw.c:963`).
const MINUTE_SECS: f64 = 60.0;

/// Seconds of the 30-second bit of `tk` (C: `*30`, `src/rcvraw.c:914`).
const HALF_MINUTE_SECS: f64 = 30.0;

/// Seconds of one step of `tb` (C: `tb*900.0`, `src/rcvraw.c:967`).
const TB_STEP_SECS: f64 = 900.0;

/// The state of one satellite: what C keeps in `raw->subfrm[sat-1]` and in
/// `raw->nav.geph[prn-1]`.
#[derive(Clone, Debug)]
struct SatelliteState {
    /// The strings 1 to 4, 10 bytes each (C: `raw->subfrm[sat-1]`).
    strings: [u8; STORED_STRINGS_BYTES],
    /// The frame id of the stored strings; starts as 0, 0 (C: `fid`,
    /// `src/rcv/ublox.c:1137`, cleared by `init_raw`, `src/rcvraw.c:1317`).
    frame_id: [u8; FRAME_ID_BYTES],
    /// The `iode` of the last record; `None` is the -1 of C
    /// (`src/rcvraw.c:1377-1378`).
    iode: Option<i32>,
}

impl SatelliteState {
    fn new() -> SatelliteState {
        SatelliteState {
            strings: [0; STORED_STRINGS_BYTES],
            frame_id: [0; FRAME_ID_BYTES],
            iode: None,
        }
    }
}

/// Decoder of the GLONASS strings. It keeps the state that the strings of one
/// satellite need over time. The strings of the two signals (L1OF and L2OF) of one
/// satellite share the state, as in C.
#[derive(Clone, Debug, Default)]
pub struct GlonassNav {
    /// The state of each satellite, by slot number.
    states: BTreeMap<u8, SatelliteState>,
}

impl GlonassNav {
    /// A decoder with no data.
    pub fn new() -> GlonassNav {
        GlonassNav::default()
    }

    /// Takes the four words of one string of `satellite`. `channel` is the frequency
    /// channel number (-7 to 6). `time` is the receiver time (GPS time, for example from
    /// UBX-RXM-RAWX); the times of the record get the UTC day of `time`, see the module
    /// documentation.
    ///
    /// Gives `Some` when the string 4 completes a record that differs in `iode` from the
    /// last record of the satellite. Gives `None` for every other string and for every
    /// string that is not accepted (module documentation, KG2).
    pub fn push(
        &mut self,
        satellite: Satellite,
        words: &[u32; WORDS_PER_STRING],
        channel: i32,
        time: Time,
    ) -> Option<NavEvent> {
        let mut buff = [0_u8; STRING_BYTES];
        for (bytes, word) in buff.as_chunks_mut::<WORD_BYTES>().0.iter_mut().zip(words) {
            *bytes = word.to_be_bytes();
        }
        if !test_glostr(&buff) {
            return None;
        }
        let number = get_bitu(&buff, STRING_NO_AT, STRING_NO_BITS)? as usize;
        if !(1..=MAX_STRING_NO).contains(&number) {
            return None;
        }
        let state = self
            .states
            .entry(satellite.prn())
            .or_insert_with(SatelliteState::new);
        let frame_id = &buff[FRAME_ID_AT..FRAME_ID_AT + FRAME_ID_BYTES];
        if state.frame_id != frame_id {
            state.strings = [0; STORED_STRINGS_BYTES];
            state.frame_id.copy_from_slice(frame_id);
        }
        // C also stores the strings 5 to 15 (`src/rcv/ublox.c:1142`); only the string 5
        // is read, for the UTC parameters (KG3), so they are not kept here.
        if number > LAST_EPH_STRING {
            return None;
        }
        let at = (number - 1) * STORED_BYTES;
        state.strings[at..at + STORED_BYTES].copy_from_slice(&buff[..STORED_BYTES]);
        if number != LAST_EPH_STRING {
            return None;
        }
        let mut ephemeris = decode_ephemeris(&state.strings, time)?;
        if ephemeris.satellite != satellite {
            return None;
        }
        ephemeris.channel = channel;
        if state.iode == Some(ephemeris.iode) {
            return None;
        }
        state.iode = Some(ephemeris.iode);
        Some(NavEvent::GlonassEphemeris(ephemeris))
    }
}

/// Checks the Hamming code of a string.
///
/// C: `test_glostr`, `src/rcvraw.c:866-898`. Each of the 8 sums is the parity of the bits
/// that its mask selects. C accepts the string when no sum is 1, or when exactly two
/// sums are 1 and the last one (all bits) is one of them (`src/rcvraw.c:897`): this is a
/// string with one wrong check bit beta1 to beta7. C never corrects a bit; a wrong data
/// bit sets three or more sums and the string is rejected.
fn test_glostr(buff: &[u8; STRING_BYTES]) -> bool {
    let mut ones = 0;
    let mut last = false;
    for mask in &MASK_HAMMING {
        let parity = buff
            .iter()
            .zip(mask)
            .map(|(byte, mask)| (byte & mask).count_ones())
            .sum::<u32>()
            % 2;
        last = parity == 1;
        if last {
            ones += 1;
        }
    }
    ones == 0 || (ones == HAMMING_ONE_CHECK_BIT_SUMS && last)
}

/// The time of a time of day `secs` (UTC, from the day start `tow` of the week `week`),
/// moved by a day so that it lies within half a day of the receiver time of day `tod`.
///
/// C: `src/rcvraw.c:964-966` and `968-970`. The result is in GPS time.
fn day_time(week: i32, tow: f64, tod: f64, secs: f64) -> Option<Time> {
    let mut secs = secs;
    if secs < tod - HALF_DAY_SECS {
        secs += DAY_SECS;
    } else if secs > tod + HALF_DAY_SECS {
        secs -= DAY_SECS;
    }
    Some(Time::from_gps_week(week, tow + secs).ok()?.utc_to_gps())
}

/// Decodes the ephemeris of the strings 1 to 4 and sets the times from `time`.
///
/// C: `decode_glostr_eph`, `src/rcvraw.c:900-973`. Gives `None` where C returns 0:
/// the string numbers are not 1, 2, 3, 4 (`src/rcvraw.c:949-952`) or the slot is not a
/// GLONASS satellite (`src/rcvraw.c:953-956`). `channel` is 0 (C: `geph_glo.frq=0`,
/// `src/rcvraw.c:957`); the caller sets it.
fn decode_ephemeris(strings: &[u8; STORED_STRINGS_BYTES], time: Time) -> Option<GlonassEphemeris> {
    let mut c = Cursor::at(strings, FIRST_BIT);
    // String 1, `src/rcvraw.c:910-917`.
    let frn1 = c.unsigned(4)?;
    c.skip(2);
    let p1 = c.unsigned(2)?;
    let tk_h = c.unsigned(5)?;
    let tk_m = c.unsigned(6)?;
    let tk_s = c.unsigned(1)?;
    let vel_x = c.sign_magnitude(24)? * SCALE_VEL * KM_TO_M;
    let acc_x = c.sign_magnitude(5)? * SCALE_ACC * KM_TO_M;
    let pos_x = c.sign_magnitude(27)? * SCALE_POS * KM_TO_M;
    c.skip(4);
    // String 2, `src/rcvraw.c:920-926`. Of the three bits of Bn only the first is read.
    let frn2 = c.unsigned(4)?;
    let bn = c.unsigned(1)?;
    c.skip(2);
    let p2 = c.unsigned(1)?;
    let tb = c.unsigned(7)?;
    c.skip(5);
    let vel_y = c.sign_magnitude(24)? * SCALE_VEL * KM_TO_M;
    let acc_y = c.sign_magnitude(5)? * SCALE_ACC * KM_TO_M;
    let pos_y = c.sign_magnitude(27)? * SCALE_POS * KM_TO_M;
    c.skip(4);
    // String 3, `src/rcvraw.c:929-936`.
    let frn3 = c.unsigned(4)?;
    let p3 = c.unsigned(1)?;
    let gamn = c.sign_magnitude(11)? * SCALE_GAMN;
    c.skip(1);
    let p = c.unsigned(2)?;
    let ln = c.unsigned(1)?;
    let vel_z = c.sign_magnitude(24)? * SCALE_VEL * KM_TO_M;
    let acc_z = c.sign_magnitude(5)? * SCALE_ACC * KM_TO_M;
    let pos_z = c.sign_magnitude(27)? * SCALE_POS * KM_TO_M;
    c.skip(4);
    // String 4, `src/rcvraw.c:939-947`. The day number NT (11 bits, `src/rcvraw.c:945`) is read
    // by C and not used.
    let frn4 = c.unsigned(4)?;
    let taun = c.sign_magnitude(22)? * SCALE_ACC;
    let dtaun = c.sign_magnitude(5)? * SCALE_ACC;
    let age = c.unsigned(5)?;
    c.skip(14);
    let p4 = c.unsigned(1)?;
    let sva = c.unsigned(4)?;
    // 3 bits skipped, then the 11 bits of NT (`src/rcvraw.c:944-945`).
    c.skip(3 + 11);
    let slot = c.unsigned(5)?;
    let m = c.unsigned(2)?;
    if frn1 != 1 || frn2 != 2 || frn3 != 3 || frn4 != 4 {
        return None;
    }
    let satellite = Satellite::new(System::Glonass, u8::try_from(slot).ok()?).ok()?;
    // Times, `src/rcvraw.c:961-970`.
    let (week, utc_tow) = time.gps_to_utc().to_gps_week();
    let tod = utc_tow % DAY_SECS;
    let tow = utc_tow - tod;
    let tof_secs = f64::from(tk_h) * HOUR_SECS
        + f64::from(tk_m) * MINUTE_SECS
        + f64::from(tk_s) * HALF_MINUTE_SECS
        - MOSCOW_SECS;
    let toe_secs = f64::from(tb) * TB_STEP_SECS - MOSCOW_SECS;
    Some(GlonassEphemeris {
        satellite,
        iode: i32::try_from(tb).ok()?,
        channel: 0,
        // `src/rcvraw.c:959`: `(ln << 3) | Bn`.
        svh: (ln << 3) | bn,
        sva: Some(i32::try_from(sva).ok()?),
        age: i32::try_from(age).ok()?,
        // `src/rcvraw.c:960`.
        flags: Some(
            i32::try_from((m << 7) | (p4 << 6) | (p3 << 5) | (p2 << 4) | (p1 << 2) | p).ok()?,
        ),
        toe: day_time(week, tow, tod, toe_secs)?,
        tof: day_time(week, tow, tod, tof_secs)?,
        position: [pos_x, pos_y, pos_z],
        velocity: [vel_x, vel_y, vel_z],
        acceleration: [acc_x, acc_y, acc_z],
        taun,
        gamn,
        dtaun: Some(dtaun),
    })
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    // The receiver time of most tests: 2026-12-05 12:00:00 GPS time.
    use crate::navmsg::gps_lnav::tests::now;

    // The test strings are made by an encoder with the layout of the GLONASS interface
    // control document, edition 5.1 (2008). The index lists and the bit ranges below were
    // first written down from memory, then compared one by one with the document (the
    // PDF named in the task record, read as page images, 2026-12-06), and every entry is
    // equal: Table 4.5 on pages 33 and 34 of the PDF, Table 4.6 on page 35, Table 4.13 on
    // pages 42 and 43. The encoder does not use the C positions or the C mask table:
    //
    // - Table 4.6 gives the bits of each field of the strings 1 to 4 (bit 85 is the
    //   first bit of a string, bit 1 the last one);
    // - Table 4.5 gives the sign-magnitude fields and their scale factors (the
    //   expected value is the raw integer times the exact power of two, and times 1E3
    //   for km; the C code does the same with one rounding after each product);
    // - Table 4.13 gives the Hamming code: the data bits of the sums C1 to C7 and the
    //   check bits beta1 to beta8 (bit k of the string is the bit number k).
    //
    // The encoder keeps the string as 85 bits indexed by the bit number of the
    // document and makes the 16-byte buffer of C only at the end: the bit number k goes
    // to the position 85 - k (the bit 85 is the first bit of the buffer).

    /// Sign-magnitude value: the sign (true is minus) and the size.
    type Sm = (bool, u32);

    /// The data bits of the sums C1 to C4 (Table 4.13).
    const C1: [usize; 41] = [
        9, 10, 12, 13, 15, 17, 19, 20, 22, 24, 26, 28, 30, 32, 34, 35, 37, 39, 41, 43, 45, 47, 49,
        51, 53, 55, 57, 59, 61, 63, 65, 66, 68, 70, 72, 74, 76, 78, 80, 82, 84,
    ];
    const C2: [usize; 41] = [
        9, 11, 12, 14, 15, 18, 19, 21, 22, 25, 26, 29, 30, 33, 34, 36, 37, 40, 41, 44, 45, 48, 49,
        52, 53, 56, 57, 60, 61, 64, 65, 67, 68, 71, 72, 75, 76, 79, 80, 83, 84,
    ];
    const C3: [usize; 40] = [
        10, 11, 12, 16, 17, 18, 19, 23, 24, 25, 26, 31, 32, 33, 34, 38, 39, 40, 41, 46, 47, 48, 49,
        54, 55, 56, 57, 62, 63, 64, 65, 69, 70, 71, 72, 77, 78, 79, 80, 85,
    ];
    const C4: [usize; 39] = [
        13, 14, 15, 16, 17, 18, 19, 27, 28, 29, 30, 31, 32, 33, 34, 42, 43, 44, 45, 46, 47, 48, 49,
        58, 59, 60, 61, 62, 63, 64, 65, 73, 74, 75, 76, 77, 78, 79, 80,
    ];

    /// The data bits of the sums C5 to C7 are ranges (Table 4.13).
    fn c5(bit: usize) -> bool {
        (20..=34).contains(&bit) || (50..=65).contains(&bit) || (81..=85).contains(&bit)
    }
    fn c6(bit: usize) -> bool {
        (35..=65).contains(&bit)
    }
    fn c7(bit: usize) -> bool {
        (66..=85).contains(&bit)
    }

    /// The bits of one string: `bits[k]` is the bit number k of the document (1 to 85).
    #[derive(Clone)]
    struct Str {
        bits: [bool; 86],
    }

    impl Str {
        fn new() -> Str {
            Str { bits: [false; 86] }
        }

        /// Puts `value` in the field of `width` bits whose first (most significant) bit
        /// has the bit number `first`.
        fn put(&mut self, first: usize, width: usize, value: u32) {
            for k in 0..width {
                self.bits[first - k] = (value >> (width - 1 - k)) & 1 == 1;
            }
        }

        /// Puts a sign-magnitude value: the sign in the first bit, the size after it.
        fn put_sm(&mut self, first: usize, width: usize, (negative, size): Sm) {
            assert!(u64::from(size) < 1 << (width - 1));
            self.bits[first] = negative;
            self.put(first - 1, width - 1, size);
        }

        /// Makes the check bits beta1 to beta8 (Table 4.13): beta_i is the sum of the
        /// data bits of the list C_i for i = 1 to 7, so that C_i is 0; beta8 is the sum
        /// of the other 84 bits, so that the sum of all bits is 0.
        fn hamming(&mut self) {
            let sum = |bits: &[bool; 86], list: &dyn Fn(usize) -> bool| {
                (9..=85)
                    .filter(|&k| list(k))
                    .fold(false, |s, k| s ^ bits[k])
            };
            let lists: [&dyn Fn(usize) -> bool; 7] = [
                &|k| C1.contains(&k),
                &|k| C2.contains(&k),
                &|k| C3.contains(&k),
                &|k| C4.contains(&k),
                &c5,
                &c6,
                &c7,
            ];
            for (n, list) in lists.iter().enumerate() {
                self.bits[n + 1] = sum(&self.bits, list);
            }
            self.bits[8] = false;
            self.bits[8] = (1..=85).fold(false, |s, k| s ^ self.bits[k]);
        }

        /// Flips the bit with the number `k` (a bit of the document, 1 to 85).
        fn flip(&mut self, k: usize) {
            self.bits[k] = !self.bits[k];
        }

        /// The 16-byte buffer of C: the bit 85 is the first bit, the frame id is in
        /// bytes 12 and 13, the idle bits after the bit 1 and the bytes 11, 14 and 15 are
        /// `junk`.
        fn buffer(&self, frame_id: [u8; 2], junk: u8) -> [u8; 16] {
            let mut buff = [junk; 16];
            for (k, bit) in self.bits.iter().enumerate().skip(1) {
                let pos = 85 - k;
                let mask = 0x80_u8 >> (pos % 8);
                if *bit {
                    buff[pos / 8] |= mask;
                } else {
                    buff[pos / 8] &= !mask;
                }
            }
            buff[12] = frame_id[0];
            buff[13] = frame_id[1];
            buff
        }
    }

    /// The four words of a 16-byte buffer, as the receiver delivers them.
    fn words(buff: &[u8; 16]) -> [u32; 4] {
        let mut words = [0_u32; 4];
        for (word, bytes) in words.iter_mut().zip(buff.as_chunks::<4>().0) {
            *word = u32::from_be_bytes(*bytes);
        }
        words
    }

    /// The chosen raw values of the four strings of an ephemeris.
    #[derive(Clone)]
    struct Raw {
        p1: u32,
        tk_h: u32,
        tk_m: u32,
        tk_s: u32,
        vel: [Sm; 3],
        acc: [Sm; 3],
        pos: [Sm; 3],
        bn: u32,
        p2: u32,
        tb: u32,
        p3: u32,
        gamn: Sm,
        p: u32,
        ln: u32,
        taun: Sm,
        dtaun: Sm,
        age: u32,
        p4: u32,
        ft: u32,
        nt: u32,
        slot: u32,
        m: u32,
    }

    /// Time of the first test record (case B): the unsigned fields are small and the
    /// signed fields are positive.
    fn raw_b() -> Raw {
        Raw {
            p1: 2,
            tk_h: 9,
            tk_m: 14,
            tk_s: 0,
            vel: [(false, 1 << 22 | 5), (false, 1 << 10 | 3), (false, 17)],
            acc: [(false, 1 << 3 | 1), (false, 6), (false, 0)],
            pos: [(false, 1 << 25 | 7), (false, 1 << 12 | 9), (false, 33)],
            bn: 0,
            p2: 0,
            tb: 13,
            p3: 0,
            gamn: (false, 1 << 9 | 11),
            p: 1,
            ln: 0,
            taun: (false, 1 << 20 | 1 << 8 | 13),
            dtaun: (false, 1 << 3 | 2),
            age: 5,
            p4: 1,
            ft: 7,
            nt: 1 << 6 | 4,
            slot: 5,
            m: 1,
        }
    }

    /// The other test record (case A): every signed field is negative and every unsigned
    /// field has its top bit set (the 7-bit `tb`, the 5-bit hours and so on). The two
    /// low bits of Bn are set; the decoder must not read them.
    fn raw_a() -> Raw {
        Raw {
            p1: 3,
            tk_h: 1 << 4 | 7,
            tk_m: 1 << 5 | 15,
            tk_s: 1,
            vel: [
                (true, 1 << 22 | 1),
                (true, 1 << 20 | 4),
                (true, 1 << 21 | 2),
            ],
            acc: [(true, 1 << 3 | 2), (true, 1 << 3), (true, 1 << 3 | 7)],
            pos: [
                (true, 1 << 25 | 3),
                (true, 1 << 24 | 1),
                (true, 1 << 25 | 2),
            ],
            bn: 0b111,
            p2: 1,
            tb: 1 << 6 | 12,
            p3: 1,
            gamn: (true, 1 << 9 | 3),
            p: 3,
            ln: 1,
            taun: (true, 1 << 20 | 7),
            dtaun: (true, 1 << 3 | 1),
            age: 1 << 4 | 9,
            p4: 1,
            ft: 1 << 3 | 3,
            nt: 1 << 10 | 9,
            slot: 1 << 4 | 1,
            m: 3,
        }
    }

    /// The four strings of a record (Table 4.6), with the Hamming bits. `number` of
    /// each string is 1 to 4.
    fn strings(raw: &Raw) -> [Str; 4] {
        // String 1: m 84-81, P1 78-77, tk 76-65 (hours 76-72, minutes 71-66, 30 s 65),
        // velocity 64-41, acceleration 40-36, position 35-9.
        let mut s1 = Str::new();
        s1.put(84, 4, 1);
        s1.put(78, 2, raw.p1);
        s1.put(76, 5, raw.tk_h);
        s1.put(71, 6, raw.tk_m);
        s1.put(65, 1, raw.tk_s);
        s1.put_sm(64, 24, raw.vel[0]);
        s1.put_sm(40, 5, raw.acc[0]);
        s1.put_sm(35, 27, raw.pos[0]);
        // String 2: m 84-81, Bn 80-78, P2 77, tb 76-70, velocity, acceleration, position.
        let mut s2 = Str::new();
        s2.put(84, 4, 2);
        s2.put(80, 3, raw.bn);
        s2.put(77, 1, raw.p2);
        s2.put(76, 7, raw.tb);
        s2.put_sm(64, 24, raw.vel[1]);
        s2.put_sm(40, 5, raw.acc[1]);
        s2.put_sm(35, 27, raw.pos[1]);
        // String 3: m, P3 80, gamn 79-69, P 67-66, ln 65, velocity, acceleration,
        // position.
        let mut s3 = Str::new();
        s3.put(84, 4, 3);
        s3.put(80, 1, raw.p3);
        s3.put_sm(79, 11, raw.gamn);
        s3.put(67, 2, raw.p);
        s3.put(65, 1, raw.ln);
        s3.put_sm(64, 24, raw.vel[2]);
        s3.put_sm(40, 5, raw.acc[2]);
        s3.put_sm(35, 27, raw.pos[2]);
        // String 4: m, taun 80-59, dtaun 58-54, En 53-49, P4 34, FT 33-30, NT 26-16,
        // n 15-11, M 10-9.
        let mut s4 = Str::new();
        s4.put(84, 4, 4);
        s4.put_sm(80, 22, raw.taun);
        s4.put_sm(58, 5, raw.dtaun);
        s4.put(53, 5, raw.age);
        s4.put(34, 1, raw.p4);
        s4.put(33, 4, raw.ft);
        s4.put(26, 11, raw.nt);
        s4.put(15, 5, raw.slot);
        s4.put(10, 2, raw.m);
        let mut all = [s1, s2, s3, s4];
        for s in &mut all {
            s.hamming();
        }
        all
    }

    const FRAME: [u8; 2] = [0x5A, 0xC3];
    const OTHER_FRAME: [u8; 2] = [0xA5, 0x3C];

    fn sat(slot: u8) -> Satellite {
        Satellite::new(System::Glonass, slot).unwrap()
    }

    /// Pushes the words of the strings in order and gives the results.
    fn push_all(
        nav: &mut GlonassNav,
        satellite: Satellite,
        strings: &[Str],
        frame: [u8; 2],
        time: Time,
    ) -> Vec<Option<NavEvent>> {
        strings
            .iter()
            .map(|s| nav.push(satellite, &words(&s.buffer(frame, 0)), -3, time))
            .collect()
    }

    /// The only event of a run of four strings.
    fn event_of(results: Vec<Option<NavEvent>>) -> GlonassEphemeris {
        let [a, b, c, d] = <[Option<NavEvent>; 4]>::try_from(results).unwrap();
        assert!(a.is_none() && b.is_none() && c.is_none());
        match d {
            Some(NavEvent::GlonassEphemeris(eph)) => eph,
            other => panic!("expected an ephemeris, got {other:?}"),
        }
    }

    /// The value of an `Sm` field with the scale `2^-n`, as the document says: sign,
    /// size, scale; km become m with `1E3` after the product.
    fn sm(value: Sm, n: u32) -> f64 {
        let size = f64::from(value.1);
        let signed = if value.0 { -size } else { size };
        signed * f64::from(1_u32 << n).recip()
    }

    /// The scale `2^-40` is the product of two exact powers of two.
    fn sm40(value: Sm) -> f64 {
        sm(value, 20) * f64::from(1_u32 << 20).recip()
    }

    fn assert_fields(eph: &GlonassEphemeris, raw: &Raw, channel: i32) {
        // Tables 4.5 and 4.6: velocity 2^-20 km/s, acceleration 2^-30 km/s2, position
        // 2^-11 km, gamn 2^-40, taun and dtaun 2^-30 s.
        for k in 0..3 {
            assert_eq!(eph.velocity[k], sm(raw.vel[k], 20) * 1E3, "vel {k}");
            assert_eq!(eph.acceleration[k], sm(raw.acc[k], 30) * 1E3, "acc {k}");
            assert_eq!(eph.position[k], sm(raw.pos[k], 11) * 1E3, "pos {k}");
        }
        assert_eq!(eph.gamn, sm40(raw.gamn));
        assert_eq!(eph.taun, sm(raw.taun, 30));
        assert_eq!(eph.dtaun, Some(sm(raw.dtaun, 30)));
        assert_eq!(eph.iode, raw.tb as i32);
        // ln is the bit 3 of the health, the first bit of Bn is the bit 0; the two other
        // bits of Bn are not read.
        assert_eq!(eph.svh, raw.ln << 3 | (raw.bn >> 2));
        assert_eq!(eph.sva, Some(raw.ft as i32));
        assert_eq!(eph.age, raw.age as i32);
        assert_eq!(
            eph.flags,
            Some(
                (raw.m << 7 | raw.p4 << 6 | raw.p3 << 5 | raw.p2 << 4 | raw.p1 << 2 | raw.p) as i32
            )
        );
        assert_eq!(eph.channel, channel);
        assert_eq!(eph.satellite, sat(raw.slot as u8));
    }

    /// The words of the four strings of the case-B record of `slot` (for the tests of
    /// `SfrbxDecoder`), with the frame id `FRAME`.
    pub(crate) fn sample_words(slot: u32) -> [[u32; 4]; 4] {
        strings(&Raw { slot, ..raw_b() }).map(|s| words(&s.buffer(FRAME, 0)))
    }

    // ---- A2: fields, case A and case B -------------------------------------------

    #[test]
    fn case_b_fields_with_positive_values() {
        let raw = raw_b();
        let mut nav = GlonassNav::new();
        let eph = event_of(push_all(&mut nav, sat(5), &strings(&raw), FRAME, now()));
        assert_fields(&eph, &raw, -3);
        assert_eq!(eph.svh, 0);
        assert_eq!(eph.flags, Some(1 << 7 | 1 << 6 | 2 << 2 | 1));
    }

    #[test]
    fn case_a_fields_with_negative_values_and_top_bits_set() {
        let raw = raw_a();
        let mut nav = GlonassNav::new();
        let eph = event_of(push_all(&mut nav, sat(17), &strings(&raw), FRAME, now()));
        assert_fields(&eph, &raw, -3);
        // Bn = 0b111: only its first bit reaches the health; ln = 1 is the bit 3.
        assert_eq!(eph.svh, 0b1001);
        assert_eq!(eph.flags, Some(0b1_1111_1111));
        assert_eq!(eph.iode, 76);
        assert!(eph.velocity.iter().all(|v| *v < 0.0));
        assert!(eph.acceleration.iter().all(|v| *v < 0.0));
        assert!(eph.position.iter().all(|v| *v < 0.0));
        assert!(eph.gamn < 0.0 && eph.taun < 0.0 && eph.dtaun.unwrap() < 0.0);
    }

    /// Each flag of `flags` alone: the formula is `(M<<7)|(P4<<6)|(P3<<5)|(P2<<4)|
    /// (P1<<2)|P`, `src/rcvraw.c:960`.
    #[test]
    fn every_flag_is_set_alone() {
        let zero = Raw {
            p1: 0,
            p2: 0,
            p3: 0,
            p4: 0,
            p: 0,
            m: 0,
            ..raw_b()
        };
        let cases: [(&str, Raw, i32); 6] = [
            (
                "p",
                Raw {
                    p: 3,
                    ..zero.clone()
                },
                3,
            ),
            (
                "p1",
                Raw {
                    p1: 3,
                    ..zero.clone()
                },
                3 << 2,
            ),
            (
                "p2",
                Raw {
                    p2: 1,
                    ..zero.clone()
                },
                1 << 4,
            ),
            (
                "p3",
                Raw {
                    p3: 1,
                    ..zero.clone()
                },
                1 << 5,
            ),
            (
                "p4",
                Raw {
                    p4: 1,
                    ..zero.clone()
                },
                1 << 6,
            ),
            (
                "m",
                Raw {
                    m: 3,
                    ..zero.clone()
                },
                3 << 7,
            ),
        ];
        for (name, raw, flags) in cases {
            let mut nav = GlonassNav::new();
            let eph = event_of(push_all(&mut nav, sat(5), &strings(&raw), FRAME, now()));
            assert_eq!(eph.flags, Some(flags), "{name}");
        }
        let mut nav = GlonassNav::new();
        let eph = event_of(push_all(&mut nav, sat(5), &strings(&zero), FRAME, now()));
        assert_eq!(eph.flags, Some(0));
    }

    /// The health: ln alone and Bn alone (the first bit of Bn).
    #[test]
    fn health_is_ln_and_the_first_bit_of_bn() {
        for (ln, bn, svh) in [(0, 0b100, 1), (1, 0, 8), (0, 0b011, 0), (1, 0b100, 9)] {
            let raw = Raw { ln, bn, ..raw_b() };
            let mut nav = GlonassNav::new();
            let eph = event_of(push_all(&mut nav, sat(5), &strings(&raw), FRAME, now()));
            assert_eq!(eph.svh, svh, "ln {ln} bn {bn}");
        }
    }

    // ---- A3: sign and size 0 --------------------------------------------------------

    #[test]
    fn sign_one_with_size_zero_is_minus_zero() {
        // C `getbitg` returns a double: -0.0 (`src/rcvraw.c:110-114`), and the product
        // with a positive scale stays -0.0.
        let raw = Raw {
            vel: [(true, 0), (false, 0), (false, 1)],
            acc: [(true, 0), (false, 0), (false, 1)],
            pos: [(true, 0), (false, 0), (false, 1)],
            gamn: (true, 0),
            taun: (true, 0),
            dtaun: (false, 0),
            ..raw_b()
        };
        let mut nav = GlonassNav::new();
        let eph = event_of(push_all(&mut nav, sat(5), &strings(&raw), FRAME, now()));
        for value in [
            eph.velocity[0],
            eph.acceleration[0],
            eph.position[0],
            eph.gamn,
            eph.taun,
        ] {
            assert_eq!(value, 0.0);
            assert!(value.is_sign_negative());
        }
        for value in [
            eph.velocity[1],
            eph.acceleration[1],
            eph.position[1],
            eph.dtaun.unwrap(),
        ] {
            assert_eq!(value, 0.0);
            assert!(value.is_sign_positive());
        }
    }

    // ---- A4: times -------------------------------------------------------------------

    /// The GPS time of a UTC calendar time of the leap second era: 18 s are added
    /// (`src/rtkcmn.c:172`: {2017,1,1,0,0,0,-18}), worked out by hand.
    fn gpst(cal: [f64; 6]) -> Time {
        Time::from_calendar([cal[0], cal[1], cal[2], cal[3], cal[4], cal[5] + 18.0]).unwrap()
    }

    fn time_case(receiver: [f64; 6], tk: (u32, u32, u32), tb: u32) -> GlonassEphemeris {
        let raw = Raw {
            tk_h: tk.0,
            tk_m: tk.1,
            tk_s: tk.2,
            tb,
            ..raw_b()
        };
        let time = Time::from_calendar(receiver).unwrap();
        let mut nav = GlonassNav::new();
        event_of(push_all(&mut nav, sat(5), &strings(&raw), FRAME, time))
    }

    /// T1: receiver 2026-12-05 12:00:00 GPS time (11:59:42 UTC), tk 14:30:00 Moscow time
    /// is 11:30:00 UTC, tb 59 is 59 * 900 s = 14:45:00 Moscow time is 11:45:00 UTC.
    #[test]
    fn times_on_the_day_of_the_receiver() {
        let eph = time_case([2026.0, 12.0, 5.0, 12.0, 0.0, 0.0], (14, 30, 0), 59);
        assert_eq!(eph.tof, gpst([2026.0, 12.0, 5.0, 11.0, 30.0, 0.0]));
        assert_eq!(eph.toe, gpst([2026.0, 12.0, 5.0, 11.0, 45.0, 0.0]));
    }

    /// T2: receiver 2026-12-05 23:50:18 GPS time (23:50:00 UTC). tk 03:05:30 Moscow time
    /// is 00:05:30 UTC of the next day, tb 13 is 03:15:00 Moscow time is 00:15:00 UTC of
    /// the next day: one day is added, and the time is in the next GPS week.
    #[test]
    fn times_one_day_after_the_receiver_day() {
        let eph = time_case([2026.0, 12.0, 5.0, 23.0, 50.0, 18.0], (3, 5, 1), 13);
        // the 30 s bit is 1, so tk is 03:05:30
        assert_eq!(eph.tof, gpst([2026.0, 12.0, 6.0, 0.0, 5.0, 30.0]));
        assert_eq!(eph.toe, gpst([2026.0, 12.0, 6.0, 0.0, 15.0, 0.0]));
    }

    /// T3: receiver 2026-12-06 00:10:18 GPS time (00:10:00 UTC). tk 23:50:00 Moscow time
    /// is 20:50:00 UTC of the day before: one day is taken off. tb 2 is 00:30:00 Moscow
    /// time is 21:30:00 UTC of the day before (a negative second of the day, no change).
    #[test]
    fn times_one_day_before_the_receiver_day() {
        let eph = time_case([2026.0, 12.0, 6.0, 0.0, 10.0, 18.0], (23, 50, 0), 2);
        assert_eq!(eph.tof, gpst([2026.0, 12.0, 5.0, 20.0, 50.0, 0.0]));
        assert_eq!(eph.toe, gpst([2026.0, 12.0, 5.0, 21.0, 30.0, 0.0]));
    }

    // ---- A1: Hamming code ------------------------------------------------------------

    /// The four strings of case B, with `change` applied to the string `at` (0 to 3).
    fn run_with(at: usize, change: impl Fn(&mut Str)) -> Vec<Option<NavEvent>> {
        let mut all = strings(&raw_b());
        change(&mut all[at]);
        push_all(&mut GlonassNav::new(), sat(5), &all, FRAME, now())
    }

    fn gives_event(results: &[Option<NavEvent>]) -> bool {
        matches!(results[3], Some(NavEvent::GlonassEphemeris(_)))
    }

    /// C `test_glostr` (`src/rcvraw.c:897`): a string with no error is accepted, and so is
    /// a string with one wrong check bit beta1 to beta7 (two sums are 1 and the sum of all
    /// bits is one of them).
    #[test]
    fn hamming_accepts_a_clean_string_and_one_wrong_check_bit() {
        assert!(gives_event(&run_with(1, |_| {})));
        for beta in 1..=7 {
            assert!(gives_event(&run_with(1, |s| s.flip(beta))), "beta{beta}");
        }
    }

    /// Only beta8 wrong: one sum (all bits) is 1, so n is 1 and the string is rejected.
    #[test]
    fn hamming_rejects_a_wrong_beta8() {
        assert!(!gives_event(&run_with(1, |s| s.flip(8))));
    }

    /// A wrong data bit 9 to 85 sets three or more sums (checked by the planner with the
    /// masks of C), so the string is rejected and the record is not made.
    #[test]
    fn hamming_rejects_each_wrong_data_bit() {
        for bit in 9..=85 {
            assert!(!gives_event(&run_with(1, |s| s.flip(bit))), "bit {bit}");
        }
    }

    /// Two wrong bits leave the sum of all bits at 0, so the string is rejected.
    #[test]
    fn hamming_rejects_two_wrong_bits() {
        for (a, b) in [(1, 2), (6, 7), (1, 8), (3, 40), (9, 10), (30, 85), (7, 50)] {
            assert!(
                !gives_event(&run_with(1, |s| {
                    s.flip(a);
                    s.flip(b);
                })),
                "bits {a} {b}"
            );
        }
    }

    /// The bits after the bit 1 of the string and the bytes 11, 14 and 15 are not read.
    #[test]
    fn junk_in_the_padding_is_accepted() {
        let all = strings(&raw_b());
        let mut results = Vec::new();
        let mut nav = GlonassNav::new();
        for s in &all {
            let mut buff = s.buffer(FRAME, 0xFF);
            // the bits 85 to 87 of the 88 bits of the bytes 0 to 10 are the last 3 bits of
            // byte 10
            buff[10] |= 0b111;
            results.push(nav.push(sat(5), &words(&buff), 0, now()));
        }
        assert!(gives_event(&results));
        let mut results = Vec::new();
        let mut nav = GlonassNav::new();
        for s in &all {
            let mut buff = s.buffer(FRAME, 0);
            buff[10] &= !0b111;
            results.push(nav.push(sat(5), &words(&buff), 0, now()));
        }
        assert!(gives_event(&results));
    }

    // ---- A5: records -----------------------------------------------------------------

    #[test]
    fn a_record_is_made_at_string_4_and_only_when_new() {
        let all = strings(&raw_b());
        let mut nav = GlonassNav::new();
        let first = push_all(&mut nav, sat(5), &all, FRAME, now());
        assert!(gives_event(&first));
        assert!(first[..3].iter().all(Option::is_none));
        // the same four strings again: the same iode, no record
        let again = push_all(&mut nav, sat(5), &all, FRAME, now());
        assert!(again.iter().all(Option::is_none));
        // a new tb: a record
        let next = Raw { tb: 14, ..raw_b() };
        let results = push_all(&mut nav, sat(5), &strings(&next), FRAME, now());
        assert!(gives_event(&results));
        // the old tb again differs from the last record: a record
        let results = push_all(&mut nav, sat(5), &all, FRAME, now());
        assert!(gives_event(&results));
    }

    /// C starts with `iode` -1 (`src/rcvraw.c:1377-1378`): the record with `tb` 0 is new.
    #[test]
    fn tb_zero_is_a_new_record_for_a_new_slot() {
        let raw = Raw { tb: 0, ..raw_b() };
        let mut nav = GlonassNav::new();
        let results = push_all(&mut nav, sat(5), &strings(&raw), FRAME, now());
        assert!(gives_event(&results));
        let results = push_all(&mut nav, sat(5), &strings(&raw), FRAME, now());
        assert!(results.iter().all(Option::is_none));
    }

    #[test]
    fn each_slot_keeps_its_own_iode() {
        let raw_5 = raw_b();
        let raw_6 = Raw { slot: 6, ..raw_b() };
        let mut nav = GlonassNav::new();
        assert!(gives_event(&push_all(
            &mut nav,
            sat(5),
            &strings(&raw_5),
            FRAME,
            now()
        )));
        assert!(gives_event(&push_all(
            &mut nav,
            sat(6),
            &strings(&raw_6),
            FRAME,
            now()
        )));
        assert!(!gives_event(&push_all(
            &mut nav,
            sat(5),
            &strings(&raw_5),
            FRAME,
            now()
        )));
        assert!(!gives_event(&push_all(
            &mut nav,
            sat(6),
            &strings(&raw_6),
            FRAME,
            now()
        )));
    }

    // ---- A6: frame id ----------------------------------------------------------------

    /// A change of the frame id between the strings 2 and 3 clears the strings 1 and 2
    /// (`src/rcv/ublox.c:1136-1141`): the string 4 finds no string 1 and no string 2.
    #[test]
    fn a_new_frame_id_clears_the_stored_strings() {
        let all = strings(&raw_b());
        let mut nav = GlonassNav::new();
        let frames = [FRAME, FRAME, OTHER_FRAME, OTHER_FRAME];
        let results: Vec<_> = all
            .iter()
            .zip(frames)
            .map(|(s, f)| nav.push(sat(5), &words(&s.buffer(f, 0)), 0, now()))
            .collect();
        assert!(results.iter().all(Option::is_none));
    }

    /// A string 5 with a new frame id clears the strings as well (C checks the frame id
    /// for the strings 1 to 15, `src/rcv/ublox.c:1136-1141`): the strings 1 and 2 of one
    /// frame, then a string 5 of another frame, then the strings 3 and 4 of the first
    /// frame give no record. Without the clear by the string 5, the string 3 would find
    /// the id of the first frame unchanged and the string 4 would make the record.
    #[test]
    fn a_string_5_with_a_new_frame_id_clears_the_stored_strings() {
        let all = strings(&raw_b());
        let mut s5 = Str::new();
        s5.put(84, 4, 5);
        s5.hamming();
        let mut nav = GlonassNav::new();
        assert_eq!(
            nav.push(sat(5), &words(&all[0].buffer(FRAME, 0)), 0, now()),
            None
        );
        assert_eq!(
            nav.push(sat(5), &words(&all[1].buffer(FRAME, 0)), 0, now()),
            None
        );
        assert_eq!(
            nav.push(sat(5), &words(&s5.buffer(OTHER_FRAME, 0)), 0, now()),
            None
        );
        assert_eq!(
            nav.push(sat(5), &words(&all[2].buffer(FRAME, 0)), 0, now()),
            None
        );
        assert_eq!(
            nav.push(sat(5), &words(&all[3].buffer(FRAME, 0)), 0, now()),
            None
        );
        // without the string 5 the same strings give the record
        let results = push_all(&mut GlonassNav::new(), sat(5), &all, FRAME, now());
        assert!(gives_event(&results));
    }

    /// A string that fails the Hamming check or has the number 0 changes nothing, also
    /// when its frame id is new.
    #[test]
    fn a_rejected_string_does_not_change_the_frame_id() {
        let all = strings(&raw_b());
        let mut bad = all[3].clone();
        bad.flip(20);
        let mut zero = Str::new();
        zero.hamming();
        for rejected in [bad, zero] {
            let mut nav = GlonassNav::new();
            for s in &all[..3] {
                assert_eq!(
                    nav.push(sat(5), &words(&s.buffer(FRAME, 0)), 0, now()),
                    None
                );
            }
            assert_eq!(
                nav.push(sat(5), &words(&rejected.buffer(OTHER_FRAME, 0)), 0, now()),
                None
            );
            let last = nav.push(sat(5), &words(&all[3].buffer(FRAME, 0)), 0, now());
            assert!(matches!(last, Some(NavEvent::GlonassEphemeris(_))));
        }
    }

    /// Strings of two frames that both have the frame id 0, 0 are mixed (C: the stored id
    /// starts as 0, 0 and no change is seen).
    #[test]
    fn strings_with_the_frame_id_zero_mix() {
        let a = strings(&raw_b());
        let b = strings(&Raw {
            pos: [(false, 1), (false, 2), (true, 3)],
            taun: (true, 4),
            ..raw_b()
        });
        let mut nav = GlonassNav::new();
        let mixed = [a[0].clone(), a[1].clone(), b[2].clone(), b[3].clone()];
        let eph = event_of(push_all(&mut nav, sat(5), &mixed, [0, 0], now()));
        assert_eq!(eph.position[0], sm(raw_b().pos[0], 11) * 1E3);
        assert_eq!(eph.position[1], sm(raw_b().pos[1], 11) * 1E3);
        assert_eq!(eph.position[2], -3.0 * f64::from(1_u32 << 11).recip() * 1E3);
        assert_eq!(eph.taun, -4.0 * f64::from(1_u32 << 30).recip());
    }

    // ---- A7: string number -------------------------------------------------------------

    /// The string number 0 gives `None` and stores nothing (`src/rcv/ublox.c:1132`): a
    /// string that has the content of the string 1 of another record and the number 0 does
    /// not replace the string 1.
    #[test]
    fn string_number_zero_stores_nothing() {
        let all = strings(&raw_b());
        let other = strings(&Raw {
            pos: [(true, 99), (true, 98), (true, 97)],
            ..raw_b()
        });
        let mut zero = other[0].clone();
        zero.put(84, 4, 0);
        zero.hamming();
        let mut nav = GlonassNav::new();
        assert_eq!(
            nav.push(sat(5), &words(&all[0].buffer(FRAME, 0)), 0, now()),
            None
        );
        assert_eq!(
            nav.push(sat(5), &words(&zero.buffer(FRAME, 0)), 0, now()),
            None
        );
        for s in &all[1..3] {
            assert_eq!(
                nav.push(sat(5), &words(&s.buffer(FRAME, 0)), 0, now()),
                None
            );
        }
        let last = nav.push(sat(5), &words(&all[3].buffer(FRAME, 0)), 0, now());
        let Some(NavEvent::GlonassEphemeris(eph)) = last else {
            panic!("expected an ephemeris");
        };
        assert_eq!(eph.position[0], sm(raw_b().pos[0], 11) * 1E3);
    }

    /// The numbers 5 to 15 are accepted: they give `None`, they check the frame id, and
    /// they do not clear the strings 1 to 4 of the same frame (`src/rcv/ublox.c:1131-1142`).
    /// (a) The strings 1 to 3, a string 15 of another frame, then the string 4 of the first
    /// frame: the accepted string 15 cleared the strings (`src/rcv/ublox.c:1136-1141`) and
    /// the string 4 gives `None`. With the largest number 14 the string 15 would be
    /// dropped before the check and the string 4 would give the event.
    /// (b) The strings 1 to 3, the strings 5 to 15 of the same frame, then the string 4:
    /// the event.
    #[test]
    fn string_numbers_5_to_15_are_accepted() {
        let all = strings(&raw_b());
        let numbered = |number| {
            let mut s = Str::new();
            s.put(84, 4, number);
            s.hamming();
            s
        };
        let push = |nav: &mut GlonassNav, s: &Str, frame| {
            nav.push(sat(5), &words(&s.buffer(frame, 0)), 0, now())
        };
        let mut nav = GlonassNav::new();
        for s in &all[..3] {
            assert_eq!(push(&mut nav, s, FRAME), None);
        }
        assert_eq!(push(&mut nav, &numbered(15), OTHER_FRAME), None);
        assert_eq!(push(&mut nav, &all[3], FRAME), None);
        // (b)
        let mut nav = GlonassNav::new();
        for s in &all[..3] {
            assert_eq!(push(&mut nav, s, FRAME), None);
        }
        for number in 5..=15 {
            assert_eq!(push(&mut nav, &numbered(number), FRAME), None);
        }
        let last = push(&mut nav, &all[3], FRAME);
        assert!(matches!(last, Some(NavEvent::GlonassEphemeris(_))));
    }

    // ---- A8: slot ----------------------------------------------------------------------

    #[test]
    fn a_slot_that_is_not_a_satellite_or_not_the_called_one_gives_none() {
        // slot 0 and slot 28 are not GLONASS satellites (`src/rcvraw.c:953-956`)
        for slot in [0, 28, 31] {
            let raw = Raw { slot, ..raw_b() };
            let results = push_all(&mut GlonassNav::new(), sat(5), &strings(&raw), FRAME, now());
            assert!(results.iter().all(Option::is_none), "slot {slot}");
        }
        // slot 6 in the message of the satellite 5 (`src/rcv/ublox.c:1147`)
        let other = Raw { slot: 6, ..raw_b() };
        let mut nav = GlonassNav::new();
        let results = push_all(&mut nav, sat(5), &strings(&other), FRAME, now());
        assert!(results.iter().all(Option::is_none));
        // the right slot then gives the record, the failures did not set the iode
        let results = push_all(&mut nav, sat(5), &strings(&raw_b()), FRAME, now());
        assert!(gives_event(&results));
    }
}
