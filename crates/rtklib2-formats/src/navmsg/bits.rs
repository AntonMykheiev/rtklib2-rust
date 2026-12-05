// Derived from RTKLIB-EX (commit 62d4677), Copyright (c) 2007-2020, T. Takasu. BSD 2-Clause license, see LICENSE.

//! Bit fields of a byte buffer, most significant bit first.
//!
//! The functions are the owner of the bit access of all navigation message decoders
//! (GPS LNAV now, RTCM 3 later). They port `getbitu` (`src/rtkcmn.c:848`), `getbits`
//! (`src/rtkcmn.c:855`) and `setbitu` (`src/rtkcmn.c:869`) of the reference commit.
//!
//! Known difference from C: the C functions read and write outside the buffer when
//! the position is too large and take `int` arguments; these functions give `None`
//! when the field is not completely inside the buffer or is wider than 32 bits.

/// Widest field in bits (`len<=32`, `src/rtkcmn.c:845`).
pub const MAX_FIELD_BITS: usize = 32;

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
///
/// ```
/// use rtklib2_formats::navmsg::bits::get_bitu;
///
/// assert_eq!(get_bitu(&[0b1010_0000], 0, 3), Some(0b101));
/// assert_eq!(get_bitu(&[0xff], 4, 8), None);
/// ```
pub fn get_bitu(buff: &[u8], pos: usize, len: usize) -> Option<u32> {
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
///
/// ```
/// use rtklib2_formats::navmsg::bits::get_bits;
///
/// assert_eq!(get_bits(&[0b1110_0000], 0, 3), Some(-1));
/// assert_eq!(get_bits(&[0b0110_0000], 0, 3), Some(3));
/// ```
pub fn get_bits(buff: &[u8], pos: usize, len: usize) -> Option<i32> {
    let bits = get_bitu(buff, pos, len)?;
    if len == 0 || len >= MAX_FIELD_BITS || bits & (1_u32 << (len - 1)) == 0 {
        return Some(bits as i32);
    }
    // Extend the sign (C: `bits|(~0u<<len)`).
    Some((bits | (u32::MAX << len)) as i32)
}

/// Writes the low `len` bits of `data` at the bit position `pos`.
///
/// C: `setbitu`, `src/rtkcmn.c:869`. Other bits of the buffer stay as they are.
/// Gives `None` and writes nothing when `len` is above 32 or the field is not inside
/// `buff` (C returns without a write for `len>32` and writes outside the buffer for
/// a large position). A field of 0 bits writes nothing and gives `Some(())`.
pub fn set_bitu(buff: &mut [u8], pos: usize, len: usize, data: u32) -> Option<()> {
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
}
