// Derived from RTKLIB-EX (commit 62d4677), Copyright (c) 2007-2020, T. Takasu. BSD 2-Clause license, see LICENSE.

//! Bit fields of a byte buffer, most significant bit first.
//!
//! The functions are the owner of the bit access of all navigation message decoders
//! (GPS and QZSS LNAV, GLONASS, Galileo I/NAV and BeiDou D1/D2 now, RTCM 3 later). They port
//! `getbitu` (`src/rtkcmn.c:848`), `getbits` (`src/rtkcmn.c:855`), `setbitu`
//! (`src/rtkcmn.c:869`), the sign-magnitude reader `getbitg` (`src/rcvraw.c:110-114`) and the
//! readers of a field that is split in parts, `getbitu2`, `getbitu3`, `getbits2` and
//! `getbits3` (`src/rcvraw.c:73-99`), as `get_bitu_parts` and `get_bits_parts`, of the
//! reference commit. It also owns the exact power of two `p2_neg`, the moving reader `Cursor`
//! that the decoders use for the index `i` of the C code, the CRC-24Q `crc24q`
//! (`src/rtkcmn.c:912-921`), the constant `SC2RAD` and the week rule `week_of_toe`, which
//! more than one decoder needs.
//!
//! Known difference from C: the C functions read and write outside the buffer when
//! the position is too large and take `int` arguments; these functions give `None`
//! when the field is not completely inside the buffer or is wider than 32 bits.

/// Widest field in bits (`len<=32`, `src/rtkcmn.c:845`).
pub(crate) const MAX_FIELD_BITS: usize = 32;

/// Number of bits of a byte.
const BYTE_BITS: usize = 8;

/// Checks that the field `pos`, `len` lies inside a buffer of `size` bytes and is not
/// wider than [`MAX_FIELD_BITS`].
fn in_range(size: usize, pos: usize, len: usize) -> bool {
    len <= MAX_FIELD_BITS
        && pos
            .checked_add(len)
            .is_some_and(|end| end <= size.saturating_mul(BYTE_BITS))
}

/// The bit at the bit position `index` (0 is the most significant bit of byte 0).
/// The caller has checked the range.
fn bit_at(buff: &[u8], index: usize) -> u32 {
    let byte = buff[index / BYTE_BITS];
    u32::from((byte >> (BYTE_BITS - 1 - index % BYTE_BITS)) & 1)
}

/// Reads `len` bits at the bit position `pos` as an unsigned number.
///
/// C: `getbitu`, `src/rtkcmn.c:848`. Position 0 is the most significant bit of the
/// first byte. A field of 0 bits is 0. Gives `None` when `len` is above 32 or the
/// field is not inside `buff`.
pub(crate) fn get_bitu(buff: &[u8], pos: usize, len: usize) -> Option<u32> {
    if !in_range(buff.len(), pos, len) {
        return None;
    }
    let mut bits = 0_u32;
    for index in pos..pos + len {
        bits = (bits << 1) + bit_at(buff, index);
    }
    Some(bits)
}

/// Reads `len` bits at the bit position `pos` as a two's complement number.
///
/// C: `getbits`, `src/rtkcmn.c:855`. A field of 0 bits is 0; a field of 32 bits is
/// the `u32` value read as `i32`. Gives `None` as [`get_bitu`] does.
pub(crate) fn get_bits(buff: &[u8], pos: usize, len: usize) -> Option<i32> {
    Some(sign_extend(get_bitu(buff, pos, len)?, len))
}

/// The two's complement number of the low `len` bits of `bits` (`len` is at most 32). A
/// field of 0 bits is 0.
fn sign_extend(bits: u32, len: usize) -> i32 {
    if len == 0 || len >= MAX_FIELD_BITS || bits & (1_u32 << (len - 1)) == 0 {
        return bits as i32;
    }
    // Extend the sign (C: `bits|(~0u<<len)`).
    (bits | (u32::MAX << len)) as i32
}

/// The total width of the parts of a split field (the sum of the lengths).
fn parts_width(parts: &[(usize, usize)]) -> Option<usize> {
    let width = parts
        .iter()
        .try_fold(0_usize, |sum, (_, len)| sum.checked_add(*len))?;
    (width <= MAX_FIELD_BITS).then_some(width)
}

/// Reads a field that is split in parts as an unsigned number. Each part is `(pos, len)`,
/// the most significant part first; the bits of the parts are joined in this order.
///
/// C: `getbitu2` (`src/rcvraw.c:73-76`) for two parts, `getbitu3` (`src/rcvraw.c:85-90`) for
/// three, and `merge_two_u` (`src/rcvraw.c:101-104`) for the join of two values; the join is
/// `(a<<n)+b` there, and here the same number as an OR after the shift. Gives `None` when
/// the total width is above 32 bits or a part is not inside `buff`. No part gives 0.
pub(crate) fn get_bitu_parts(buff: &[u8], parts: &[(usize, usize)]) -> Option<u32> {
    parts_width(parts)?;
    let mut joined = 0_u64;
    for (pos, len) in parts {
        joined = (joined << len) | u64::from(get_bitu(buff, *pos, *len)?);
    }
    u32::try_from(joined).ok()
}

/// Reads a field that is split in parts as a two's complement number of the total width.
/// The first bit of the first part is the sign.
///
/// C: `getbits2` (`src/rcvraw.c:77-83`), `getbits3` (`src/rcvraw.c:91-99`) and
/// `merge_two_s` (`src/rcvraw.c:105-108`): C joins the sign-extended first part with the
/// other parts, which is the two's complement number of the whole width. Gives `None` as
/// [`get_bitu_parts`] does. No part gives 0.
pub(crate) fn get_bits_parts(buff: &[u8], parts: &[(usize, usize)]) -> Option<i32> {
    let width = parts_width(parts)?;
    Some(sign_extend(get_bitu_parts(buff, parts)?, width))
}

/// Reads `len` bits at the bit position `pos` as a sign-magnitude number: the first bit
/// is the sign (1 is minus), the other `len - 1` bits are the size.
///
/// C: `getbitg`, `src/rcvraw.c:110-114`. C returns a `double`, so the sign 1 with the
/// size 0 gives -0.0, and so does this function. Gives `None` when `len` is 0, `len`
/// is above 32 or the field is not inside `buff`.
pub(crate) fn get_bitg(buff: &[u8], pos: usize, len: usize) -> Option<f64> {
    if len == 0 || len > MAX_FIELD_BITS {
        return None;
    }
    let magnitude = f64::from(get_bitu(buff, pos.checked_add(1)?, len - 1)?);
    let negative = get_bitu(buff, pos, 1)? == 1;
    Some(if negative { -magnitude } else { magnitude })
}

/// Power of two, `2^-n`. The C code has a decimal literal of each factor (`P2_5` and so on,
/// `src/rtklib.h:534-557`; `P2P11` and so on, `src/rcvraw.c:64-68`); the factor here is the
/// exact power. The decoders name the literals of C that are not exact in their module
/// documentation (differences from C).
///
/// Each halving is exact, so the result is exact for every `n` up to 1022 (a normal `f64`);
/// BeiDou needs `2^-66` (`P2_66`, `src/rcvraw.c:62`), which does not fit a `u64` shift.
pub(crate) const fn p2_neg(n: u32) -> f64 {
    let mut value = 1.0;
    let mut halvings = 0;
    while halvings < n {
        value /= 2.0;
        halvings += 1;
    }
    value
}

/// A reader of bit fields that moves forward, as the index `i` of the C decoders. A field
/// that is not inside the buffer gives `None`, as the functions above.
pub(crate) struct Cursor<'a> {
    buff: &'a [u8],
    pos: usize,
}

impl<'a> Cursor<'a> {
    /// A reader that starts at the bit position `pos`.
    pub(crate) fn at(buff: &'a [u8], pos: usize) -> Cursor<'a> {
        Cursor { buff, pos }
    }

    /// Unsigned field of `len` bits.
    pub(crate) fn unsigned(&mut self, len: usize) -> Option<u32> {
        let value = get_bitu(self.buff, self.pos, len)?;
        self.pos += len;
        Some(value)
    }

    /// Signed (two's complement) field of `len` bits.
    pub(crate) fn signed(&mut self, len: usize) -> Option<i32> {
        let value = get_bits(self.buff, self.pos, len)?;
        self.pos += len;
        Some(value)
    }

    /// Sign-magnitude field of `len` bits.
    pub(crate) fn sign_magnitude(&mut self, len: usize) -> Option<f64> {
        let value = get_bitg(self.buff, self.pos, len)?;
        self.pos += len;
        Some(value)
    }

    /// Skips `len` bits.
    pub(crate) fn skip(&mut self, len: usize) {
        self.pos += len;
    }
}

/// Number of semi-circles to radians: the value of pi of the GPS interface document
/// (IS-GPS) and of the Galileo OS SIS ICD, issue 2.1, Table 66 (page 55). C: `SC2RAD`,
/// `src/rtklib.h:90` (the same value, 3.1415926535898).
#[allow(
    clippy::approx_constant,
    reason = "the value is the pi of the interface documents that C SC2RAD uses \
              (src/rtklib.h:90), not core::f64::consts::PI"
)]
pub(crate) const SC2RAD: f64 = 3.1415926535898;

/// Half a week (s). C: `302400.0`, `src/rcvraw.c:1086-1087` (GPS), `src/rcvraw.c:331-332`
/// (Galileo) and `src/rcvraw.c:615-616`, `803-804` (BeiDou).
const HALF_WEEK_S: f64 = 302400.0;

/// The week of `toe` for a message that has the week `week` and the time of week `tow`
/// (s): `week` plus 1 when `toes` is more than half a week before `tow`, `week` minus 1
/// when it is more than half a week after, else `week`.
///
/// C: `src/rcvraw.c:1086-1087` for GPS (`toes<tow-302400.0` gives `week++`, `toes>tow+302400.0`
/// gives `week--`). Galileo has the same rule in another form (`src/rcvraw.c:330-332`): C
/// takes `tt=timediff(gst2time(week,toes),ttr)` of two times of one week, and `tt>302400.0`
/// gives `week--`, `tt<-302400.0` gives `week++`. Both `toes` (the raw value times 60) and
/// `tow` (20 bits) are whole seconds, so `tt` is exact and `tt>302400.0` is
/// `toes>tow+302400.0`: one rule serves both. The limits are not part of the change (`>` and
/// `<`, as C).
///
/// BeiDou D1 and D2 use this function too (KB1 of [`beidou`](super::beidou)). C has the
/// opposite form there (`src/rcvraw.c:615-616`, `803-804`: `toes>sow1+302400.0` gives
/// `week++` and `toes<sow1-302400.0` gives `week--`), which moves the week the wrong way
/// when the toe and the transmission lie in two weeks. The rule is a property of the time, not
/// of the system, so one function serves all four systems and the port corrects C.
pub(crate) fn week_of_toe(week: i64, tow: f64, toes: f64) -> i64 {
    if toes < tow - HALF_WEEK_S {
        week + 1
    } else if toes > tow + HALF_WEEK_S {
        week - 1
    } else {
        week
    }
}

/// The generator polynomial of the CRC-24Q with the bit of X^24: `0x1864CFB`. C:
/// `POLYCRC24Q`, `src/rtkcmn.c:162`. It is G(X) = (1+X)P(X) of the Galileo OS SIS ICD,
/// issue 2.1, section 5.1.9.4 (page 65), Eq. 24 and 25, with
/// P(X) = X^23 + X^17 + X^13 + X^12 + X^11 + X^9 + X^8 + X^7 + X^5 + X^3 + 1.
const POLY_CRC24Q: u32 = 0x186_4CFB;

/// The 24 bits of a CRC-24Q.
const CRC24Q_MASK: u32 = 0xFF_FFFF;

/// Number of bits of a CRC-24Q.
const CRC24Q_BITS: u32 = 24;

/// Number of entries of the table of the CRC (one for each value of a byte).
const CRC24Q_TABLE_SIZE: usize = 1 << BYTE_BITS;

/// The table of the CRC-24Q made at compile time from [`POLY_CRC24Q`]. Entry `i` is the CRC
/// of the one byte `i` (C: `tbl_CRC24Q`, `src/rtkcmn.c:316`, the same 256 values).
const CRC24Q_TABLE: [u32; CRC24Q_TABLE_SIZE] = {
    let mut table = [0_u32; CRC24Q_TABLE_SIZE];
    let mut index = 0;
    while index < CRC24Q_TABLE_SIZE {
        let mut crc = (index as u32) << (CRC24Q_BITS - BYTE_BITS as u32);
        let mut bit = 0;
        while bit < BYTE_BITS {
            crc <<= 1;
            if crc >> CRC24Q_BITS & 1 == 1 {
                crc ^= POLY_CRC24Q;
            }
            bit += 1;
        }
        table[index] = crc & CRC24Q_MASK;
        index += 1;
    }
    table
};

/// The CRC-24Q of `data`: start value 0, the most significant bit first, no reflection, no
/// final XOR.
///
/// C: `rtk_crc24q`, `src/rtkcmn.c:912-921`. This is the CRC-24/LTE-A of the CRC catalogue
/// (https://reveng.sourceforge.io/crc-catalogue/17plus.htm#crc.cat.crc-24-lte-a): its check
/// value for the text `123456789` is `0xCDE703`. Galileo I/NAV (ICD 5.1.9.4) and RTCM 3
/// use it. Zero bytes before the data do not change the result, because the start value
/// is 0.
pub(crate) fn crc24q(data: &[u8]) -> u32 {
    let mut crc = 0_u32;
    for byte in data {
        let index = (crc >> (CRC24Q_BITS - BYTE_BITS as u32)) ^ u32::from(*byte);
        crc = (crc << BYTE_BITS) & CRC24Q_MASK ^ CRC24Q_TABLE[index as usize];
    }
    crc
}

/// Writes the low `len` bits of `data` at the bit position `pos`.
///
/// C: `setbitu`, `src/rtkcmn.c:869`. Other bits of the buffer stay as they are.
/// Gives `None` and writes nothing when `len` is above 32 or the field is not inside
/// `buff` (C returns without a write for `len>32` and writes outside the buffer for
/// a large position). A field of 0 bits writes nothing and gives `Some(())`.
pub(crate) fn set_bitu(buff: &mut [u8], pos: usize, len: usize, data: u32) -> Option<()> {
    if !in_range(buff.len(), pos, len) {
        return None;
    }
    for (k, index) in (pos..pos + len).enumerate() {
        let shift = BYTE_BITS - 1 - index % BYTE_BITS;
        let mask = 1_u8 << shift;
        if data >> (len - 1 - k) & 1 == 1 {
            buff[index / BYTE_BITS] |= mask;
        } else {
            buff[index / BYTE_BITS] &= !mask;
        }
    }
    Some(())
}

/// Helpers of the unit tests of the decoders that make a record from chosen integers. They are
/// not code of the decoders: the expected values of a test are an integer times an exact power
/// of two, with the value of pi of the interface documents.
#[cfg(test)]
pub(crate) mod test_support {
    use crate::navmsg::NavEvent;
    use rtklib2_core::ephemeris::Ephemeris;

    /// The value of pi of the interface documents, `SC2RAD` of C (`src/rtklib.h:90`). It is
    /// written again here so that a test does not use the constant of the decoder.
    #[allow(
        clippy::approx_constant,
        reason = "the value is the pi of the interface documents that C SC2RAD uses \
                  (src/rtklib.h:90), not core::f64::consts::PI"
    )]
    pub(crate) const PI_IS: f64 = 3.1415926535898;

    /// The exact power of two `2^n`.
    pub(crate) fn two(n: i32) -> f64 {
        2.0_f64.powi(n)
    }

    /// The integer `raw` times the exact power of two `2^n` (both are exact in `f64`, so the
    /// product is exact).
    pub(crate) fn scaled(raw: i64, n: i32) -> f64 {
        raw as f64 * two(n)
    }

    /// A semi-circle field: the scaled integer times pi (one rounding, as in C
    /// `getbits(...)*P2_n*SC2RAD`, `src/rcvraw.c:1044-1067`).
    pub(crate) fn semicircles(raw: i64, n: i32) -> f64 {
        scaled(raw, n) * PI_IS
    }

    /// The ephemeris of an event that must be one; any other event is a test failure.
    pub(crate) fn ephemeris(event: Option<NavEvent>) -> Ephemeris {
        match event {
            Some(NavEvent::Ephemeris(eph)) => eph,
            other => panic!("expected an ephemeris, got {other:?}"),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The buffer of all tests. Its bits are written out, so that the expected values
    /// come from the patterns and not from the code under test:
    ///
    /// ```text
    /// byte 0: 1000 0001   byte 1: 0111 1110   byte 2: 1111 1111   byte 3: 0000 0000
    /// byte 4: 1010 1010   byte 5: 0101 0101   byte 6: 1100 0011   byte 7: 1000 0000
    /// byte 8: 1111 0000   byte 9: 0000 1111
    /// ```
    const BUFF: [u8; 10] = [
        0b1000_0001,
        0b0111_1110,
        0b1111_1111,
        0b0000_0000,
        0b1010_1010,
        0b0101_0101,
        0b1100_0011,
        0b1000_0000,
        0b1111_0000,
        0b0000_1111,
    ];

    /// The number of a string of binary digits; spaces are ignored.
    fn bin(digits: &str) -> u32 {
        u32::from_str_radix(&digits.replace(' ', ""), 2).unwrap()
    }

    #[test]
    fn unsigned_at_offset_0() {
        // bit 0 is 1
        assert_eq!(get_bitu(&BUFF, 0, 1), Some(1));
        // bits 0..8 are 1000 0001
        assert_eq!(get_bitu(&BUFF, 0, 8), Some(0x81));
        // bits 0..24 are 1000 0001 0111 1110 1111 1111
        assert_eq!(get_bitu(&BUFF, 0, 24), Some(0x81_7eff));
        // bits 0..32 add 0000 0000
        assert_eq!(get_bitu(&BUFF, 0, 32), Some(0x817e_ff00));
    }

    #[test]
    fn unsigned_at_offset_7() {
        // bit 7 is the last bit of byte 0: 1
        assert_eq!(get_bitu(&BUFF, 7, 1), Some(1));
        // bits 7..15: 1, then 0111 111
        assert_eq!(get_bitu(&BUFF, 7, 8), Some(0b1011_1111));
        // bits 7..31: 1 + 0111 1110 + 1111 1111 + 0000 000
        assert_eq!(
            get_bitu(&BUFF, 7, 24),
            Some(bin("1 0111 1110 1111 1111 0000 000"))
        );
        // bits 7..39: 1 + 0111 1110 + 1111 1111 + 0000 0000 + 1010 101
        assert_eq!(
            get_bitu(&BUFF, 7, 32),
            Some(bin("1 0111 1110 1111 1111 0000 0000 1010 101"))
        );
    }

    #[test]
    fn unsigned_at_offset_31() {
        // bit 31 is the last bit of byte 3: 0; bit 32 is the first of byte 4: 1
        assert_eq!(get_bitu(&BUFF, 31, 1), Some(0));
        assert_eq!(get_bitu(&BUFF, 31, 8), Some(0b0101_0101));
        // bits 31..55: 0 + 1010 1010 + 0101 0101 + 1100 001
        assert_eq!(
            get_bitu(&BUFF, 31, 24),
            Some(bin("0 1010 1010 0101 0101 1100 001"))
        );
        assert_eq!(
            get_bitu(&BUFF, 31, 32),
            Some(bin("0 1010 1010 0101 0101 1100 0011 1000 000"))
        );
    }

    #[test]
    fn unsigned_at_offset_63() {
        // bit 63 is the last bit of byte 7: 0 (byte 7 is 1000 0000)
        assert_eq!(get_bitu(&BUFF, 63, 1), Some(0));
        // bits 63..71: 0 + 1111 000
        assert_eq!(get_bitu(&BUFF, 63, 8), Some(bin("0 1111 000")));
        // bits 63..87: 0 + 1111 0000 + 0000 1111 + (nothing: the buffer has 80 bits)
        assert_eq!(get_bitu(&BUFF, 63, 17), Some(bin("0 1111 0000 0000 1111")));
        // 63 + 24 = 87 is above the 80 bits of the buffer
        assert_eq!(get_bitu(&BUFF, 63, 24), None);
    }

    #[test]
    fn signed_values_extend_the_sign() {
        // width 1: bit 0 is 1, which is -1; bit 1 is 0
        assert_eq!(get_bits(&BUFF, 0, 1), Some(-1));
        assert_eq!(get_bits(&BUFF, 1, 1), Some(0));
        // width 8 at 0: 1000 0001 = 0x81 = -127; at 8: 0111 1110 = 126
        assert_eq!(get_bits(&BUFF, 0, 8), Some(-127));
        assert_eq!(get_bits(&BUFF, 8, 8), Some(126));
        // width 24 at 0: 0x817eff has the top bit set: 0x817eff - 2^24
        assert_eq!(get_bits(&BUFF, 0, 24), Some(0x81_7eff - (1 << 24)));
        // width 24 at 8: 0111 1110 1111 1111 0000 0000 = 0x7eff00, top bit clear
        assert_eq!(get_bits(&BUFF, 8, 24), Some(0x7e_ff00));
        // width 32 at 0: 0x817eff00 as i32
        assert_eq!(get_bits(&BUFF, 0, 32), Some(0x817e_ff00_u32 as i32));
        // width 32 at 7: top bit 1
        assert_eq!(
            get_bits(&BUFF, 7, 32),
            Some(bin("1011 1111 0111 1111 1000 0000 0101 0101") as i32)
        );
        // width 8 at 31: 0101 0101 = 85 (top bit clear)
        assert_eq!(get_bits(&BUFF, 31, 8), Some(85));
        // width 8 at 63 with a clear top bit: 0 1111 000 = 120
        assert_eq!(get_bits(&BUFF, 63, 8), Some(120));
    }

    /// A second buffer of 12 bytes (96 bits), for the widths 24 and 32 at offset 63 and
    /// for negative values at offsets 31 and 63. Bit 31 (the last bit of byte 3) and
    /// bit 63 (the last bit of byte 7) are 1:
    ///
    /// ```text
    /// byte 0..2: 0000 0000   byte 3: 0000 0001   byte 4: 0101 0100   byte 5: 1100 1100
    /// byte 6: 0011 1100      byte 7: 0110 0001   byte 8: 1111 0110   byte 9: 1100 0011
    /// byte 10: 0011 0011     byte 11: 1010 1010
    /// ```
    const BUFF12: [u8; 12] = [
        0b0000_0000,
        0b0000_0000,
        0b0000_0000,
        0b0000_0001,
        0b0101_0100,
        0b1100_1100,
        0b0011_1100,
        0b0110_0001,
        0b1111_0110,
        0b1100_0011,
        0b0011_0011,
        0b1010_1010,
    ];

    /// Unsigned widths 24 and 32 at offset 63. Bit 63 is 1, then byte 8, byte 9, byte 10
    /// and the first 7 bits of byte 11.
    #[test]
    fn wide_unsigned_fields_at_offset_63() {
        // 1 + 1111 0110 + 1100 0011 + 0011 001 (7 bits of byte 10)
        assert_eq!(
            get_bitu(&BUFF12, 63, 24),
            Some(bin("1 11110110 11000011 0011001"))
        );
        // 1 + 1111 0110 + 1100 0011 + 0011 0011 + 101 0101 (7 bits of byte 11)
        assert_eq!(
            get_bitu(&BUFF12, 63, 32),
            Some(bin("1 11110110 11000011 00110011 1010101"))
        );
        // offset 64 is byte 8: F6 C3 33 AA; offset 65 plus 32 bits is above 96 bits
        assert_eq!(get_bitu(&BUFF12, 64, 32), Some(0xf6c3_33aa));
        assert_eq!(get_bitu(&BUFF12, 65, 32), None);
    }

    /// Negative signed values at offsets 31 and 63: the sign bit is 1 and the value is
    /// the unsigned value minus 2^width. The unsigned patterns are written by hand.
    #[test]
    fn negative_values_at_offsets_31_and_63() {
        // offset 31: 1 + 0101010 (7 bits of byte 4) = 1010 1010 = 170; 170 - 256 = -86
        assert_eq!(get_bits(&BUFF12, 31, 8), Some(-86));
        // 1 + 0101 0100 + 1100 1100 + 0011 110 (7 bits of byte 6), minus 2^24
        assert_eq!(
            get_bits(&BUFF12, 31, 24),
            Some(bin("1 01010100 11001100 0011110") as i32 - (1 << 24))
        );
        // 1 + 0101 0100 + 1100 1100 + 0011 1100 + 011 0000 (7 bits of byte 7)
        assert_eq!(
            get_bits(&BUFF12, 31, 32),
            Some(bin("1 01010100 11001100 00111100 0110000") as i32)
        );
        // offset 63: 1 + 111 1011 (7 bits of byte 8) = 1111 1011 = 251; 251 - 256 = -5
        assert_eq!(get_bits(&BUFF12, 63, 8), Some(-5));
        assert_eq!(
            get_bits(&BUFF12, 63, 24),
            Some(bin("1 11110110 11000011 0011001") as i32 - (1 << 24))
        );
        assert_eq!(
            get_bits(&BUFF12, 63, 32),
            Some(bin("1 11110110 11000011 00110011 1010101") as i32)
        );
    }

    #[test]
    fn zero_width_and_bad_ranges() {
        assert_eq!(get_bitu(&BUFF, 0, 0), Some(0));
        assert_eq!(get_bits(&BUFF, 0, 0), Some(0));
        // the end of the buffer is bit 80
        assert_eq!(get_bitu(&BUFF, 79, 1), Some(1));
        assert_eq!(get_bitu(&BUFF, 79, 2), None);
        assert_eq!(get_bitu(&BUFF, 80, 0), Some(0));
        assert_eq!(get_bitu(&BUFF, 81, 0), None);
        assert_eq!(get_bitu(&BUFF, 0, 33), None);
        assert_eq!(get_bits(&BUFF, 0, 33), None);
        assert_eq!(get_bitu(&BUFF, usize::MAX, 2), None);
        assert_eq!(get_bitu(&[], 0, 1), None);
    }

    /// Sign-magnitude fields (C `getbitg`, `src/rcvraw.c:110-114`): the sign bit 1 gives
    /// the minus of the size. The patterns are those of `BUFF` and `BUFF12`, written out
    /// above; the sign bits are bit 0 and bit 7 of `BUFF` (1 and 1) and bit 31 and bit
    /// 63 of `BUFF12` (1 and 1); the other offsets have the sign 0.
    #[test]
    fn sign_magnitude_values() {
        // BUFF, offset 0: sign 1, size bits 1..8 = 000 0001 = 1
        assert_eq!(get_bitg(&BUFF, 0, 8), Some(-1.0));
        // offset 7: sign 1 (last bit of byte 0), size bits 8..15 = 0111 111 = 63
        assert_eq!(get_bitg(&BUFF, 7, 8), Some(-63.0));
        // offset 31: sign 0 (last bit of byte 3), size bits 32..39 = 1010 101 = 85
        assert_eq!(get_bitg(&BUFF, 31, 8), Some(85.0));
        // offset 63: sign 0 (last bit of byte 7), size bits 64..71 = 1111 000 = 0b1111000
        assert_eq!(get_bitg(&BUFF, 63, 8), Some(f64::from(0b111_1000)));
        // BUFF12, offset 0 and 7: sign 0, size 0
        assert_eq!(get_bitg(&BUFF12, 0, 8), Some(0.0));
        assert_eq!(get_bitg(&BUFF12, 7, 8), Some(0.0));
        // offset 31: sign 1 (last bit of byte 3), size bits 32..39 = 010 1010 = 42
        assert_eq!(get_bitg(&BUFF12, 31, 8), Some(-42.0));
        // offset 63: sign 1 (last bit of byte 7), size bits 64..71 = 1111 011 = 0b1111011
        assert_eq!(get_bitg(&BUFF12, 63, 8), Some(-f64::from(0b111_1011)));
        // a wide field: sign 1, then 23 size bits 11110110 11000011 0011001
        assert_eq!(
            get_bitg(&BUFF12, 63, 24),
            Some(-f64::from(bin("11110110 11000011 0011001")))
        );
        // the widest field: sign bit 0 of BUFF, then 31 size bits (bits 1..32)
        assert_eq!(
            get_bitg(&BUFF, 0, 32),
            Some(-f64::from(bin("0000001 01111110 11111111 00000000")))
        );
    }

    /// The sign 1 with the size 0 is -0.0 (C `double`), and the sign 0 with the size 0
    /// is +0.0. A field of 1 bit is only the sign.
    #[test]
    fn sign_magnitude_zero_keeps_the_sign() {
        let minus_zero = get_bitg(&BUFF, 0, 1).unwrap();
        assert_eq!(minus_zero, 0.0);
        assert!(minus_zero.is_sign_negative());
        let plus_zero = get_bitg(&BUFF, 1, 1).unwrap();
        assert_eq!(plus_zero, 0.0);
        assert!(plus_zero.is_sign_positive());
        // sign 1 and size 0 in a wide field: BUFF bit 23 is 1 (last bit of byte 2), and
        // the 8 bits of byte 3 after it are 0
        let wide = get_bitg(&BUFF, 23, 9).unwrap();
        assert_eq!(wide, 0.0);
        assert!(wide.is_sign_negative());
        // sign 0 and size 0: BUFF12 bit 7 is the last bit of byte 0, and byte 1 is 0
        assert!(get_bitg(&BUFF12, 7, 9).unwrap().is_sign_positive());
    }

    #[test]
    fn sign_magnitude_bad_ranges() {
        assert_eq!(get_bitg(&BUFF, 0, 0), None);
        assert_eq!(get_bitg(&BUFF, 0, 33), None);
        // the end of the buffer is bit 80
        assert!(get_bitg(&BUFF, 79, 1).unwrap().is_sign_negative());
        assert_eq!(get_bitg(&BUFF, 79, 2), None);
        assert_eq!(get_bitg(&BUFF, 80, 1), None);
        assert_eq!(get_bitg(&BUFF, usize::MAX, 2), None);
        assert_eq!(get_bitg(&[], 0, 1), None);
    }

    /// The cursor moves by the width of each field, also over a skip. The patterns are
    /// those of `BUFF`: byte 0 is 1000 0001, byte 1 is 0111 1110.
    #[test]
    fn cursor_moves_forward() {
        let mut c = Cursor::at(&BUFF, 0);
        assert_eq!(c.unsigned(4), Some(0b1000));
        assert_eq!(c.signed(4), Some(1));
        c.skip(1);
        // bits 9..12 of the buffer: 1111 (two's complement, -1)
        assert_eq!(c.signed(4), Some(-1));
        // bits 13..16: 1, 1, 0 (end of byte 1) and 1 (first bit of byte 2): 1101, the sign
        // 1 and the size 0b101, so -5
        assert_eq!(c.sign_magnitude(4), Some(-5.0));
        // the next field starts at bit 17: bits 17 to 19 are 1, 1, 1 (7); bits 13 to 15
        // would give 1, 1, 0 (6)
        assert_eq!(c.unsigned(3), Some(0b111));
        // a field that is not inside the buffer gives None
        let mut c = Cursor::at(&BUFF, 79);
        assert_eq!(c.unsigned(2), None);
        assert_eq!(Cursor::at(&BUFF, 0).sign_magnitude(0), None);
    }

    #[test]
    fn exact_powers_of_two() {
        assert_eq!(p2_neg(0), 1.0);
        assert_eq!(p2_neg(1), 0.5);
        assert_eq!(p2_neg(10), 1.0 / 1024.0);
        assert_eq!(
            p2_neg(40) * f64::from(1_u32 << 20) * f64::from(1_u32 << 20),
            1.0
        );
        // 2^-66 times 2^30, 2^30 and 2^6 is 1 (the shift of a `u64` cannot make 2^66)
        assert_eq!(
            p2_neg(66) * f64::from(1_u32 << 30) * f64::from(1_u32 << 30) * 64.0,
            1.0
        );
    }

    #[test]
    fn set_writes_the_bits_and_keeps_the_others() {
        let mut buff = [0_u8; 3];
        // 0b101 at bit 6: bits 6, 7 of byte 0 are 1, 0 and bit 0 of byte 1 is 1
        assert_eq!(set_bitu(&mut buff, 6, 3, 0b101), Some(()));
        assert_eq!(buff, [0b0000_0010, 0b1000_0000, 0]);
        // the high bits of `data` above `len` are ignored
        assert_eq!(set_bitu(&mut buff, 8, 3, 0xffff_fff2), Some(()));
        assert_eq!(buff, [0b0000_0010, 0b0100_0000, 0]);
        // 32 bits in a 4 byte buffer
        let mut buff = [0xff_u8; 4];
        assert_eq!(set_bitu(&mut buff, 0, 32, 0x0123_4567), Some(()));
        assert_eq!(buff, [0x01, 0x23, 0x45, 0x67]);
        // nothing is written for a bad range
        assert_eq!(set_bitu(&mut buff, 1, 32, 0), None);
        assert_eq!(set_bitu(&mut buff, 0, 33, 0), None);
        assert_eq!(buff, [0x01, 0x23, 0x45, 0x67]);
        assert_eq!(set_bitu(&mut buff, 0, 0, 7), Some(()));
        assert_eq!(buff, [0x01, 0x23, 0x45, 0x67]);
    }

    #[test]
    fn set_then_get_round_trip() {
        for (pos, len, data) in [(0, 1, 1_u32), (7, 24, 0x00ab_cdef), (13, 32, 0xdead_beef)] {
            let mut buff = [0_u8; 8];
            set_bitu(&mut buff, pos, len, data).unwrap();
            assert_eq!(get_bitu(&buff, pos, len), Some(data));
        }
    }
    /// One part is the plain reader. Bits 7 to 14 of `BUFF` are 1 0111 111 (see the
    /// tests above).
    #[test]
    fn one_part_equals_the_plain_readers() {
        assert_eq!(get_bitu_parts(&BUFF, &[(7, 8)]), get_bitu(&BUFF, 7, 8));
        assert_eq!(get_bitu_parts(&BUFF, &[(7, 8)]), Some(0b1011_1111));
        assert_eq!(get_bits_parts(&BUFF, &[(7, 8)]), get_bits(&BUFF, 7, 8));
        assert_eq!(get_bits_parts(&BUFF, &[(7, 8)]), Some(0b1011_1111 - 256));
        assert_eq!(get_bits_parts(&BUFF, &[(8, 8)]), Some(126));
    }

    /// Two, three and four parts, by hand from the C formulas (`src/rcvraw.c:73-99`): the
    /// parts are joined, the first one is the most significant. Patterns of `BUFF`: byte 0
    /// is 1000 0001, byte 1 is 0111 1110, byte 2 is 1111 1111.
    #[test]
    fn parts_are_joined_most_significant_first() {
        // getbitu2: (0b1000 << 4) + 0b1110 (bits 0 to 3, then bits 12 to 15)
        assert_eq!(get_bitu_parts(&BUFF, &[(0, 4), (12, 4)]), Some(0x8E));
        // the other order gives the other number: (0b1110 << 4) + 0b1000
        assert_eq!(get_bitu_parts(&BUFF, &[(12, 4), (0, 4)]), Some(0xE8));
        // getbitu3: bits 4 to 7 (0001), 8 to 11 (0111), 16 to 19 (1111)
        assert_eq!(
            get_bitu_parts(&BUFF, &[(4, 4), (8, 4), (16, 4)]),
            Some(0b0001_0111_1111)
        );
        // four parts: bits 0 to 1 (10), 6 to 7 (01), 8 to 9 (01), 16 to 17 (11)
        assert_eq!(
            get_bitu_parts(&BUFF, &[(0, 2), (6, 2), (8, 2), (16, 2)]),
            Some(0b1001_0111)
        );
    }

    /// The sign is the first bit of the first part: the value is the two's complement
    /// number of the total width. C: `getbits2` adds the unsigned rest to the sign extended
    /// first part (`src/rcvraw.c:77-83`).
    #[test]
    fn signed_parts_use_the_sign_of_the_first_part() {
        // first part 1, second part 011: 1011 of 4 bits = 11 - 16 = -5; C: (-1 << 3) + 3
        assert_eq!(get_bits_parts(&BUFF, &[(0, 1), (8, 3)]), Some(-5));
        // first part 0, second part 011: 0011 = 3
        assert_eq!(get_bits_parts(&BUFF, &[(1, 1), (8, 3)]), Some(3));
        // first part 10 (-2 of 2 bits), second part 1110 (14): C (-2 << 4) + 14 = -18
        assert_eq!(get_bits_parts(&BUFF, &[(0, 2), (12, 4)]), Some(-18));
        // four parts 1001 0111 of 8 bits: 151 - 256 = -105
        assert_eq!(
            get_bits_parts(&BUFF, &[(0, 2), (6, 2), (8, 2), (16, 2)]),
            Some(-105)
        );
    }

    /// A total of 32 bits, also the pattern of `i32::MIN`; a total of 33 bits gives `None`.
    #[test]
    fn a_total_of_32_bits_is_the_widest() {
        // bits 0 to 31 of `BUFF` are 0x817eff00, in two parts of 16 bits
        assert_eq!(
            get_bitu_parts(&BUFF, &[(0, 16), (16, 16)]),
            Some(0x817e_ff00)
        );
        assert_eq!(
            get_bits_parts(&BUFF, &[(0, 16), (16, 16)]),
            Some(0x817e_ff00_u32 as i32)
        );
        let min = [0x80, 0, 0, 0];
        assert_eq!(get_bitu_parts(&min, &[(0, 8), (8, 24)]), Some(0x8000_0000));
        assert_eq!(get_bits_parts(&min, &[(0, 8), (8, 24)]), Some(i32::MIN));
        assert_eq!(get_bitu_parts(&BUFF, &[(0, 16), (16, 17)]), None);
        assert_eq!(get_bits_parts(&BUFF, &[(0, 16), (16, 17)]), None);
        assert_eq!(get_bitu_parts(&BUFF, &[(0, 32), (32, 1)]), None);
        assert_eq!(get_bits_parts(&BUFF, &[(0, 33)]), None);
        // the total cannot overflow
        assert_eq!(get_bitu_parts(&BUFF, &[(0, usize::MAX), (0, 2)]), None);
    }

    /// A part outside the buffer gives `None`; no part gives 0.
    #[test]
    fn bad_parts_and_no_part() {
        // the end of the buffer is bit 80
        assert_eq!(get_bitu_parts(&BUFF, &[(0, 8), (79, 2)]), None);
        assert_eq!(get_bits_parts(&BUFF, &[(0, 8), (80, 1)]), None);
        assert_eq!(get_bitu_parts(&BUFF, &[(usize::MAX, 1)]), None);
        assert_eq!(
            get_bitu_parts(&BUFF, &[(0, 8), (79, 1)]),
            Some(0x81_u32 << 1 | 1)
        );
        assert_eq!(get_bitu_parts(&BUFF, &[]), Some(0));
        assert_eq!(get_bits_parts(&BUFF, &[]), Some(0));
        // a part of 0 bits adds nothing, also outside the buffer end
        assert_eq!(get_bitu_parts(&BUFF, &[(0, 4), (80, 0)]), Some(0b1000));
    }

    /// The text and the check value of the CRC catalogue entry CRC-24/LTE-A
    /// (https://reveng.sourceforge.io/crc-catalogue/17plus.htm#crc.cat.crc-24-lte-a:
    /// width=24 poly=0x864cfb init=0 refin=false refout=false xorout=0 check=0xcde703
    /// residue=0).
    const CATALOGUE_TEXT: &[u8] = b"123456789";
    const CATALOGUE_CHECK: u32 = 0xCD_E703;

    #[test]
    fn crc24q_has_the_check_value_of_the_catalogue() {
        assert_eq!(crc24q(CATALOGUE_TEXT), CATALOGUE_CHECK);
        assert_eq!(crc24q(&[]), 0);
    }

    /// The residue of the catalogue: the data followed by its CRC (3 bytes, most
    /// significant byte first) gives 0.
    #[test]
    fn crc24q_of_data_and_its_crc_is_zero() {
        let mut framed = CATALOGUE_TEXT.to_vec();
        framed.extend_from_slice(&CATALOGUE_CHECK.to_be_bytes()[1..]);
        assert_eq!(crc24q(&framed), 0);
        // one flipped bit makes the CRC non-zero
        framed[3] ^= 0x10;
        assert_ne!(crc24q(&framed), 0);
    }

    /// Zero bytes before the data do not change the CRC (start value 0): the 4 pad bits of
    /// C `decode_inav` (`src/rcv/ublox.c:954-956`) change nothing.
    #[test]
    fn crc24q_ignores_zero_bytes_before_the_data() {
        let mut padded = vec![0_u8; 3];
        padded.extend_from_slice(CATALOGUE_TEXT);
        assert_eq!(crc24q(&padded), CATALOGUE_CHECK);
    }

    /// The exponents of P(X) of the Galileo OS SIS ICD, issue 2.1, Eq. 25 (page 65).
    const ICD_P_EXPONENTS: [u32; 11] = [23, 17, 13, 12, 11, 9, 8, 7, 5, 3, 0];

    /// G(X) = (1+X)P(X) (ICD Eq. 24) as a number: the product over GF(2) is `P ^ (P << 1)`.
    fn icd_generator() -> u32 {
        let p = ICD_P_EXPONENTS.iter().fold(0_u32, |sum, e| sum | 1 << e);
        p ^ (p << 1)
    }

    #[test]
    fn crc24q_polynomial_is_the_product_of_the_icd() {
        assert_eq!(POLY_CRC24Q, icd_generator());
    }

    /// The remainder of m(X) X^24 divided by G(X) (ICD 5.1.9.4), by the long division bit
    /// by bit, for the bytes of `data` (most significant bit first).
    fn icd_remainder(data: &[u8]) -> u32 {
        let generator = icd_generator();
        let mut remainder = 0_u32;
        for byte in data {
            for shift in (0..8).rev() {
                let feedback = (remainder >> 23 & 1) ^ u32::from(byte >> shift & 1);
                remainder = remainder << 1 & 0xFF_FFFF;
                if feedback == 1 {
                    remainder ^= generator & 0xFF_FFFF;
                }
            }
        }
        remainder
    }

    /// The table version equals the long division for all byte values, in different
    /// positions of a message.
    #[test]
    fn crc24q_equals_the_long_division_of_the_icd() {
        let all: Vec<u8> = (0..=u8::MAX).collect();
        assert_eq!(crc24q(&all), icd_remainder(&all));
        let reversed: Vec<u8> = all.iter().rev().copied().collect();
        assert_eq!(crc24q(&reversed), icd_remainder(&reversed));
        for byte in all {
            assert_eq!(crc24q(&[byte]), icd_remainder(&[byte]));
            assert_eq!(crc24q(&[byte, 0x5a]), icd_remainder(&[byte, 0x5a]));
        }
    }

    /// Half a week in s, by hand: 3.5 days of 24 hours of 3600 s.
    const HALF_WEEK_BY_HAND: f64 = 84.0 * 3600.0;

    /// The five cases of the record of RR-31 (T1 to T5), on plain numbers. C uses `<` and
    /// `>` (`src/rcvraw.c:1086-1087`, `src/rcvraw.c:330-332`), so the limits themselves
    /// do not change the week.
    #[test]
    fn week_of_toe_changes_the_week_beyond_half_a_week() {
        let week = 7;
        // T1: `toes` a little after `tow`, and a little before it
        assert_eq!(week_of_toe(week, 5000.0, 6000.0), week);
        assert_eq!(week_of_toe(week, 6000.0, 5000.0), week);
        // T2: `toes - tow` below -302400: `toe` is in the next week
        assert_eq!(week_of_toe(week, 393_216.0, 6000.0), week + 1);
        // T3: `toes - tow` above 302400: `toe` is in the week before
        assert_eq!(week_of_toe(week, 131_072.0, 540_000.0), week - 1);
        // T4 and T5: exactly the limit gives no change
        assert_eq!(week_of_toe(week, 0.0, HALF_WEEK_BY_HAND), week);
        assert_eq!(week_of_toe(week, HALF_WEEK_BY_HAND, 0.0), week);
        // one second beyond the limit changes the week
        assert_eq!(week_of_toe(week, 0.0, HALF_WEEK_BY_HAND + 1.0), week - 1);
        assert_eq!(week_of_toe(week, HALF_WEEK_BY_HAND + 1.0, 0.0), week + 1);
        assert_eq!(HALF_WEEK_S, HALF_WEEK_BY_HAND);
    }
}
