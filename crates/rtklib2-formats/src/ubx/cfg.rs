//! UBX-CFG-VALSET, UBX-CFG-VALGET, UBX-CFG-VALDEL and UBX-CFG-RST, and a waiter for
//! the answer of the receiver.
//!
//! Section numbers are sections of UBX-22008968 R01.
//!
//! A u-blox F9 receiver keeps its configuration as items (6.1, 6.2): a Key ID
//! ([`KeyId`]) and a value ([`RawValue`]). The builders [`valset`], [`valget`] and
//! [`valdel`] make the frames; [`ValGet`] reads the answer of a VALGET poll; [`reset`]
//! makes a UBX-CFG-RST. The module does no input or output: the caller sends the
//! bytes of [`Frame::to_bytes`] and gives the received frames to an [`AckWaiter`].
//!
//! Only the messages of version 0 are used: no transactions (6.6). The caller sends at
//! most 64 items in one message and has one message open at a time. The reason is that
//! an UBX-ACK-ACK or UBX-ACK-NAK names only the class and the id of the message (3.9),
//! not the message itself, so with two open messages of the same kind the caller could
//! not tell which one was answered.
//!
//! Layers (6.3): RAM acts at once and is lost at power off; BBR and Flash are loaded
//! into RAM after a restart; BBR is kept over a power cycle only while a battery
//! backup supply is present during the off period; Default is read only. The receiver
//! builds the RAM layer from the lower layers only when the processor leaves reset (6.7).
//!
//! ```
//! use rtklib2_formats::ubx::cfg::{Layers, keys, valset};
//!
//! // Switch GPS off in the RAM layer. UBX-CFG-VALSET (3.10.26).
//! let off = keys::SIGNAL_GPS_ENA.raw_from_bool(false).unwrap();
//! let ram = Layers { ram: true, ..Layers::default() };
//! let frame = valset(ram, &[(keys::SIGNAL_GPS_ENA.id, off)]).unwrap();
//! assert_eq!((frame.class(), frame.id()), (0x06, 0x8a));
//! assert_eq!(frame.payload(), [0x00, 0x01, 0x00, 0x00, 0x1f, 0x00, 0x31, 0x10, 0x00]);
//! ```

use core::time::Duration;

use super::ack::{AckAck, AckNak};
use super::frame::{Fields, PayloadWriter};
use super::{Frame, MAX_PAYLOAD, Message};
use crate::Error;

pub mod keys;

/// Class of the UBX-CFG messages (3.10).
const CLASS_CFG: u8 = 0x06;

/// Id of UBX-CFG-RST (3.10.19).
const ID_RST: u8 = 0x04;

/// Id of UBX-CFG-VALGET (3.10.25).
const ID_VALGET: u8 = 0x8b;

/// Id of UBX-CFG-VALSET (3.10.26).
const ID_VALSET: u8 = 0x8a;

/// Id of UBX-CFG-VALDEL (3.10.24).
const ID_VALDEL: u8 = 0x8c;

/// Largest number of items or keys in one message (3.10.24, 3.10.25, 3.10.26).
pub const MAX_ITEMS: usize = 64;

/// Version of the messages that this module builds (3.10.24, 3.10.25, 3.10.26: "0x00
/// for this version").
const VERSION_REQUEST: u8 = 0x00;

/// Version of the UBX-CFG-VALGET answer (3.10.25.2: "0x01 for this version").
const VERSION_ANSWER: u8 = 0x01;

/// Byte offset of `version` in the payload of the three messages (3.10.24 to 3.10.26).
const VERSION_AT: usize = 0;

/// Byte offset of `layer` of the VALGET answer (3.10.25.2).
const LAYER_AT: usize = 1;

/// Byte offset of `position` of the VALGET answer (3.10.25.2).
const POSITION_AT: usize = 2;

/// Size of the payload before the configuration data: version, layer or layers, and
/// two bytes (reserved or `position`) (3.10.24 to 3.10.26).
const DATA_AT: usize = 4;

/// The two reserved bytes of VALSET and VALDEL (3.10.24, 3.10.26: `reserved0`).
const RESERVED: [u8; 2] = [0x00, 0x00];

/// Bit of the RAM layer in the `layers` field of VALSET (3.10.26.1).
const LAYER_RAM_BIT: u8 = 1 << 0;

/// Bit of the BBR layer in the `layers` field of VALSET and VALDEL (3.10.26.1,
/// 3.10.24.1).
const LAYER_BBR_BIT: u8 = 1 << 1;

/// Bit of the Flash layer in the `layers` field of VALSET and VALDEL (3.10.26.1,
/// 3.10.24.1).
const LAYER_FLASH_BIT: u8 = 1 << 2;

/// Value of `layer` of VALGET for the RAM layer (3.10.25.1).
const GET_LAYER_RAM: u8 = 0;

/// Value of `layer` of VALGET for the BBR layer (3.10.25.1).
const GET_LAYER_BBR: u8 = 1;

/// Value of `layer` of VALGET for the Flash layer (3.10.25.1).
const GET_LAYER_FLASH: u8 = 2;

/// Value of `layer` of VALGET for the Default layer (3.10.25.1).
const GET_LAYER_DEFAULT: u8 = 7;

/// Shift of the three size bits (bits 30 to 28) of a Key ID (6.2).
const KEY_SIZE_SHIFT: u32 = 28;

/// Mask of the size bits after the shift (6.2: three bits).
const KEY_SIZE_MASK: u32 = 0x7;

/// Shift of the eight group bits (bits 23 to 16) of a Key ID (6.2).
const KEY_GROUP_SHIFT: u32 = 16;

/// Mask of the item bits (bits 11 to 0) of a Key ID (6.2).
const KEY_ITEM_MASK: u32 = 0x0fff;

/// Group number of the CFG-SIGNAL items: bits 23 to 16 of `0x1031001f` and the other
/// keys of 6.9.23.
const GROUP_SIGNAL: u8 = 0x31;

/// Smallest value of the largest difference between the scaled value and the nearest
/// raw integer that [`KeyInfo::raw_from_number`] accepts, in raw units. Own choice,
/// `untested`: it only has to be above the rounding error of `value / scale` for small
/// raw values and far below 0.5.
const RAW_ROUND_TOLERANCE: f64 = 1e-6;

/// Factor of the relative part of the tolerance, in units of `f64::EPSILON` times the
/// size of the scaled value: the error of `value / scale` is about half of that unit
/// per operation, so 4 covers the division with a margin. Own choice, `untested`. It is
/// used only when the key has a scale (`scale` is `Some`).
const RAW_ROUND_RELATIVE: f64 = 4.0;

/// Size of a Key ID in bytes (6.2: a Key ID is a 32-bit integer; 6.5: the key comes
/// before the value in a configuration data pair).
const KEY_LEN: usize = 4;

/// Bits in a byte, for the width of a value.
const BITS_PER_BYTE: u32 = 8;

/// 2 to the power 64 as `f64`: the first value that no 64-bit integer holds.
const TWO_POW_64: f64 = 18_446_744_073_709_551_616.0;

/// Field `navBbrMask` of UBX-CFG-RST (3.10.19): hot start, no BBR section is cleared.
pub const HOT_START: u16 = 0x0000;

/// Field `navBbrMask` of UBX-CFG-RST (3.10.19): warm start.
pub const WARM_START: u16 = 0x0001;

/// Field `navBbrMask` of UBX-CFG-RST (3.10.19): cold start, every BBR section is
/// cleared.
pub const COLD_START: u16 = 0xffff;

/// How long the receiver needs after an UBX-ACK-ACK of a write of a CFG-SIGNAL item
/// before it takes the next command: "wait first for the acknowledgement from the
/// receiver and then 0.5 seconds" (6.9.23).
pub const SIGNAL_SETTLE: Duration = Duration::from_millis(500);

/// A start value for the timeout of an [`AckWaiter`]: 2 s. 3.9.1 says that the receiver
/// answers "as soon as possible but at least within one second" after it has read the
/// message; the second second is for the USB path. `untested` on a receiver.
pub const DEFAULT_ACK_TIMEOUT: Duration = Duration::from_secs(2);

/// An error of a message of this module.
fn error(id: u8, reason: &'static str) -> Error {
    Error::Ubx {
        class: CLASS_CFG,
        id,
        reason,
    }
}

/// The storage size of a configuration value (6.2, bits 30 to 28 of the Key ID).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ValueSize {
    /// Code 0x01: one bit. It is stored in one byte and only the least significant bit
    /// is used.
    Bit,
    /// Code 0x02: one byte.
    One,
    /// Code 0x03: two bytes.
    Two,
    /// Code 0x04: four bytes.
    Four,
    /// Code 0x05: eight bytes.
    Eight,
}

impl ValueSize {
    /// The size from the three size bits of a Key ID. `None` for 0 and for 6 and 7,
    /// which 6.2 does not define.
    fn from_code(code: u32) -> Option<ValueSize> {
        match code {
            0x01 => Some(ValueSize::Bit),
            0x02 => Some(ValueSize::One),
            0x03 => Some(ValueSize::Two),
            0x04 => Some(ValueSize::Four),
            0x05 => Some(ValueSize::Eight),
            _ => None,
        }
    }

    /// The number of bytes that the value takes in the configuration data (6.5).
    pub const fn bytes(self) -> usize {
        match self {
            ValueSize::Bit | ValueSize::One => 1,
            ValueSize::Two => 2,
            ValueSize::Four => 4,
            ValueSize::Eight => 8,
        }
    }

    /// The largest value of [`RawValue::bits`] of this size.
    const fn max_bits(self) -> u64 {
        match self {
            ValueSize::Bit => 1,
            ValueSize::One => u8::MAX as u64,
            ValueSize::Two => u16::MAX as u64,
            ValueSize::Four => u32::MAX as u64,
            ValueSize::Eight => u64::MAX,
        }
    }
}

/// A Key ID of a configuration item (6.2).
///
/// Bits 30 to 28 are the storage size of the value, bits 23 to 16 the group and bits 11
/// to 0 the item inside the group.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct KeyId(u32);

impl KeyId {
    /// The Key ID with this 32-bit value, for example `0x20110021`.
    pub const fn new(value: u32) -> KeyId {
        KeyId(value)
    }

    /// The 32-bit value.
    pub const fn value(self) -> u32 {
        self.0
    }

    /// The storage size of the value, or `None` when the size bits are not 1 to 5.
    pub fn size(self) -> Option<ValueSize> {
        ValueSize::from_code((self.0 >> KEY_SIZE_SHIFT) & KEY_SIZE_MASK)
    }

    /// The group number (bits 23 to 16).
    pub fn group(self) -> u8 {
        // The mask keeps the group in one byte.
        ((self.0 >> KEY_GROUP_SHIFT) & u32::from(u8::MAX)) as u8
    }

    /// The item number inside the group (bits 11 to 0).
    pub fn item(self) -> u16 {
        // The mask keeps the item in 12 bits.
        (self.0 & KEY_ITEM_MASK) as u16
    }
}

/// A configuration value as it is stored in the configuration data (6.5): the
/// little-endian bytes of the value, held in an integer and checked against the size.
///
/// A floating-point value (R4, R8) is held as its IEEE 754 bit pattern and a signed
/// value as its two's complement bit pattern. [`KeyInfo`] converts to and from numbers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RawValue {
    size: ValueSize,
    bits: u64,
}

impl RawValue {
    /// Makes a value. Returns [`Error::Ubx`] when `bits` does not fit the size: for
    /// [`ValueSize::Bit`] only 0 and 1 fit.
    pub fn new(size: ValueSize, bits: u64) -> Result<RawValue, Error> {
        if bits > size.max_bits() {
            return Err(error(ID_VALSET, "value does not fit its size"));
        }
        Ok(RawValue { size, bits })
    }

    /// The storage size.
    pub fn size(&self) -> ValueSize {
        self.size
    }

    /// The bit pattern of the value.
    pub fn bits(&self) -> u64 {
        self.bits
    }

    /// Writes the value as little-endian bytes (6.5).
    fn put(&self, out: &mut PayloadWriter) {
        // `new` keeps `bits` inside the size, so the casts lose nothing.
        match self.size {
            ValueSize::Bit | ValueSize::One => out.put_u1(self.bits as u8),
            ValueSize::Two => out.put_u2(self.bits as u16),
            ValueSize::Four => out.put_u4(self.bits as u32),
            ValueSize::Eight => out.put_u8(self.bits),
        };
    }

    /// Reads a value of `size` at `offset`. A bit is read as the least significant bit
    /// of its byte (6.2).
    fn read(fields: &Fields<'_>, offset: usize, size: ValueSize) -> Result<RawValue, Error> {
        let bits = match size {
            ValueSize::Bit => u64::from(fields.u1(offset)? & 1),
            ValueSize::One => u64::from(fields.u1(offset)?),
            ValueSize::Two => u64::from(fields.u2(offset)?),
            ValueSize::Four => u64::from(fields.u4(offset)?),
            ValueSize::Eight => fields.u8(offset)?,
        };
        Ok(RawValue { size, bits })
    }
}

/// The type of a configuration item (6.2).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ValueKind {
    /// Boolean, stored as one bit.
    L,
    /// Unsigned, 1 byte.
    U1,
    /// Signed, 1 byte.
    I1,
    /// Enumeration, 1 byte.
    E1,
    /// Bit field, 1 byte.
    X1,
    /// Unsigned, 2 bytes.
    U2,
    /// Signed, 2 bytes.
    I2,
    /// Enumeration, 2 bytes.
    E2,
    /// Bit field, 2 bytes.
    X2,
    /// Unsigned, 4 bytes.
    U4,
    /// Signed, 4 bytes.
    I4,
    /// Enumeration, 4 bytes.
    E4,
    /// Bit field, 4 bytes.
    X4,
    /// IEEE 754 single, 4 bytes.
    R4,
    /// Unsigned, 8 bytes.
    U8,
    /// Signed, 8 bytes.
    I8,
    /// Bit field, 8 bytes.
    X8,
    /// IEEE 754 double, 8 bytes.
    R8,
}

impl ValueKind {
    /// The storage size of this type (6.2).
    pub const fn size(self) -> ValueSize {
        match self {
            ValueKind::L => ValueSize::Bit,
            ValueKind::U1 | ValueKind::I1 | ValueKind::E1 | ValueKind::X1 => ValueSize::One,
            ValueKind::U2 | ValueKind::I2 | ValueKind::E2 | ValueKind::X2 => ValueSize::Two,
            ValueKind::U4 | ValueKind::I4 | ValueKind::E4 | ValueKind::X4 | ValueKind::R4 => {
                ValueSize::Four
            }
            ValueKind::U8 | ValueKind::I8 | ValueKind::X8 | ValueKind::R8 => ValueSize::Eight,
        }
    }

    /// `Some(signed)` for an integer type, `None` for L, R4 and R8.
    fn integer_sign(self) -> Option<bool> {
        match self {
            ValueKind::L | ValueKind::R4 | ValueKind::R8 => None,
            ValueKind::I1 | ValueKind::I2 | ValueKind::I4 | ValueKind::I8 => Some(true),
            _ => Some(false),
        }
    }
}

/// A configuration item that the library knows: name, Key ID, type, scale and unit as
/// the tables of 6.9 give them. The items of the GUI are in [`keys`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct KeyInfo {
    /// The key name, for example `CFG-RATE-MEAS`.
    pub name: &'static str,
    /// The Key ID.
    pub id: KeyId,
    /// The type of the value.
    pub kind: ValueKind,
    /// The scale of the table: the number is the raw integer times the scale.
    pub scale: Option<f64>,
    /// The unit of the number, for example `s`.
    pub unit: Option<&'static str>,
}

impl KeyInfo {
    /// The raw value of a boolean (type L). Returns [`Error::Ubx`] for another type.
    pub fn raw_from_bool(&self, value: bool) -> Result<RawValue, Error> {
        if self.kind != ValueKind::L {
            return Err(error(ID_VALSET, "the key is not of type L"));
        }
        RawValue::new(ValueSize::Bit, u64::from(value))
    }

    /// The boolean of a raw value (type L). Returns [`Error::Ubx`] for another type or
    /// a value of another size.
    pub fn to_bool(&self, raw: RawValue) -> Result<bool, Error> {
        if self.kind != ValueKind::L {
            return Err(error(ID_VALGET, "the key is not of type L"));
        }
        if raw.size != ValueSize::Bit {
            return Err(error(ID_VALGET, "the value has another size than the type"));
        }
        Ok(raw.bits == 1)
    }

    /// The raw value of a number in the unit of the key: `value / scale`, rounded to the
    /// nearest integer for an integer type.
    ///
    /// Returns [`Error::Ubx`] for type L, for a number that is not finite, for an
    /// integer type when the scaled number is not an integer or does not fit the type,
    /// and for R4 when the result is not a finite `f32`. "Is an integer" means: the
    /// distance to the nearest integer is at most the larger of a millionth of a raw
    /// unit and 4 times `f64::EPSILON` of the size of the scaled number (a start value,
    /// `untested`), so that the error of `value / scale` of an 8-byte type does not
    /// refuse a good value. The second part applies only when `scale` is `Some`; without
    /// a scale the tolerance is a millionth of a raw unit. With a scale, a scaled value of
    /// size 2^49 or more is rounded to the nearest integer. The rounding is exact (a tie
    /// goes away from zero). Every integer up to 2^53 is exact in an `f64`; above it only
    /// multiples of 2, 4, ... can be given.
    pub fn raw_from_number(&self, value: f64) -> Result<RawValue, Error> {
        let scaled = value / self.scale.unwrap_or(1.0);
        if !scaled.is_finite() {
            return Err(error(ID_VALSET, "the number is not finite"));
        }
        let size = self.kind.size();
        match self.kind {
            ValueKind::L => Err(error(ID_VALSET, "use raw_from_bool for type L")),
            ValueKind::R4 => {
                let single = scaled as f32;
                if !single.is_finite() {
                    return Err(error(ID_VALSET, "the number does not fit R4"));
                }
                RawValue::new(size, u64::from(single.to_bits()))
            }
            ValueKind::R8 => RawValue::new(size, scaled.to_bits()),
            _ => {
                let signed = self.kind.integer_sign().unwrap_or(false);
                if scaled.abs() >= TWO_POW_64 {
                    return Err(error(ID_VALSET, "the number does not fit the type"));
                }
                // Round half away from zero without an addition that could round: `as`
                // cuts toward zero, and the fraction is exact (|scaled| < 2^64).
                let cut = scaled as i128;
                let frac = scaled - cut as f64;
                let nearest = cut + i128::from(frac >= 0.5) - i128::from(frac <= -0.5);
                // The relative part is only for a scaled value, where `value / scale`
                // rounds. Without a scale the number is the raw value and is exact.
                let tolerance = if self.scale.is_some() {
                    RAW_ROUND_TOLERANCE.max(scaled.abs() * RAW_ROUND_RELATIVE * f64::EPSILON)
                } else {
                    RAW_ROUND_TOLERANCE
                };
                if (nearest as f64 - scaled).abs() > tolerance {
                    return Err(error(
                        ID_VALSET,
                        "the number is not a multiple of the scale",
                    ));
                }
                let width = BITS_PER_BYTE * size.bytes() as u32;
                let (low, high) = if signed {
                    (-(1i128 << (width - 1)), (1i128 << (width - 1)) - 1)
                } else {
                    (0, (1i128 << width) - 1)
                };
                if nearest < low || nearest > high {
                    return Err(error(ID_VALSET, "the number does not fit the type"));
                }
                // Two's complement of a negative number, cut to the width of the type.
                RawValue::new(size, (nearest as u64) & size.max_bits())
            }
        }
    }

    /// The number of a raw value, in the unit of the key: the raw value (signed for I
    /// types) times the scale. Returns [`Error::Ubx`] for type L and for a raw value
    /// whose size is not the size of the type. A U8 or I8 value above 2^53 is rounded
    /// in an `f64` (every integer up to 2^53 is exact).
    pub fn to_number(&self, raw: RawValue) -> Result<f64, Error> {
        let size = self.kind.size();
        if raw.size != size {
            return Err(error(ID_VALGET, "the value has another size than the type"));
        }
        let number = match self.kind {
            ValueKind::L => return Err(error(ID_VALGET, "use to_bool for type L")),
            ValueKind::R4 => f64::from(f32::from_bits(raw.bits as u32)),
            ValueKind::R8 => f64::from_bits(raw.bits),
            _ if self.kind.integer_sign() == Some(true) => {
                // Move the sign bit of the type to bit 63, then shift back with sign.
                let shift = u64::BITS - BITS_PER_BYTE * size.bytes() as u32;
                (((raw.bits << shift) as i64) >> shift) as f64
            }
            _ => raw.bits as f64,
        };
        Ok(number * self.scale.unwrap_or(1.0))
    }
}

/// The layers that UBX-CFG-VALSET writes and UBX-CFG-VALDEL deletes from (3.10.26.1,
/// 3.10.24.1).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Layers {
    /// RAM: acts at once. VALDEL does not accept it.
    pub ram: bool,
    /// BBR: acts after a restart; kept over a power cycle only while a battery backup
    /// supply is present during the off period (6.3).
    pub bbr: bool,
    /// Flash: acts after a restart, when the module has a usable flash.
    pub flash: bool,
}

impl Layers {
    /// The `layers` byte of VALSET and VALDEL.
    fn mask(&self) -> u8 {
        [
            (self.ram, LAYER_RAM_BIT),
            (self.bbr, LAYER_BBR_BIT),
            (self.flash, LAYER_FLASH_BIT),
        ]
        .iter()
        .filter(|(set, _)| *set)
        .fold(0, |mask, (_, bit)| mask | bit)
    }
}

/// The layer that UBX-CFG-VALGET reads from (3.10.25.1, 6.3). It is the field `layer`, U1,
/// of CFG-VALGET (3.10.25).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Layer {
    /// RAM: the configuration that the receiver uses now. Value 0 (3.10.25).
    Ram,
    /// BBR. Value 1 (3.10.25).
    Bbr,
    /// Flash. Value 2 (3.10.25).
    Flash,
    /// Default: the values of the firmware, read only. Value 7 (3.10.25).
    Default,
    /// A value of `layer` that 3.10.25 does not list. The raw value is kept. Only a VALGET
    /// answer gives it. `valget` sends the raw value unchanged; the receiver answers a
    /// poll with an invalid layer with UBX-ACK-NAK (3.10.25).
    Other(u8),
}

impl Layer {
    /// The value of `layer` in the message: 0, 1, 2, 7, or the raw value of `Other`.
    pub fn value(self) -> u8 {
        match self {
            Layer::Ram => GET_LAYER_RAM,
            Layer::Bbr => GET_LAYER_BBR,
            Layer::Flash => GET_LAYER_FLASH,
            Layer::Default => GET_LAYER_DEFAULT,
            Layer::Other(value) => value,
        }
    }

    /// The layer of a value of `layer`. It is total: 0, 1, 2 and 7 give the listed
    /// variants, every other value gives `Other(value)`.
    pub fn from_value(value: u8) -> Layer {
        match value {
            GET_LAYER_RAM => Layer::Ram,
            GET_LAYER_BBR => Layer::Bbr,
            GET_LAYER_FLASH => Layer::Flash,
            GET_LAYER_DEFAULT => Layer::Default,
            other => Layer::Other(other),
        }
    }
}

/// Requires 1 to [`MAX_ITEMS`] items or keys.
fn check_count(id: u8, count: usize) -> Result<(), Error> {
    match count {
        0 => Err(error(id, "no item")),
        n if n > MAX_ITEMS => Err(error(id, "more than 64 items")),
        _ => Ok(()),
    }
}

/// The payload start of VALSET, VALGET and VALDEL: version 0, the `layers` or `layer`
/// byte and two more bytes.
fn request_header(layers_byte: u8, last_two: [u8; 2]) -> PayloadWriter {
    let mut payload = PayloadWriter::new();
    payload
        .put_u1(VERSION_REQUEST)
        .put_u1(layers_byte)
        .put_bytes(&last_two);
    payload
}

/// Makes UBX-CFG-VALSET (3.10.26.1), version 0: writes the items to the layers.
///
/// Returns [`Error::Ubx`] when there are no items or more than [`MAX_ITEMS`], when no
/// layer is set, when a key has no valid size bits, or when the size of a value is not
/// the size of its key (6.2). The receiver answers with an UBX-ACK-NAK, and applies
/// nothing, when a key is unknown to it or the new configuration is not valid (checked
/// only for the RAM layer). If a key is in the list twice, the last value is used.
pub fn valset(layers: Layers, items: &[(KeyId, RawValue)]) -> Result<Frame, Error> {
    check_count(ID_VALSET, items.len())?;
    let mask = layers.mask();
    if mask == 0 {
        return Err(error(ID_VALSET, "no layer is set"));
    }
    let mut payload = request_header(mask, RESERVED);
    for (key, value) in items {
        let size = key
            .size()
            .ok_or_else(|| error(ID_VALSET, "key has no valid size bits"))?;
        if size != value.size() {
            return Err(error(ID_VALSET, "value size differs from key size"));
        }
        payload.put_u4(key.value());
        value.put(&mut payload);
    }
    Frame::new(CLASS_CFG, ID_VALSET, payload.finish())
}

/// Makes the poll UBX-CFG-VALGET (3.10.25.1), version 0: asks for the values of `keys`
/// in one layer.
///
/// `position` skips that many key and value pairs of the answer; the answer holds at
/// most 64 pairs. A key can be a group wild-card (item part 0xffff, see 3.10.25.1), so
/// the keys are not checked. Returns [`Error::Ubx`] when there is no key or more than
/// [`MAX_ITEMS`]. The answer is a [`ValGet`] frame; the receiver answers with an
/// UBX-ACK-NAK when a key is unknown or the layer is not valid.
pub fn valget(layer: Layer, position: u16, keys: &[KeyId]) -> Result<Frame, Error> {
    check_count(ID_VALGET, keys.len())?;
    let mut payload = request_header(layer.value(), position.to_le_bytes());
    for key in keys {
        payload.put_u4(key.value());
    }
    Frame::new(CLASS_CFG, ID_VALGET, payload.finish())
}

/// Makes UBX-CFG-VALDEL (3.10.24.1), version 0: deletes the saved values of `keys`
/// from the BBR and Flash layers, so that they go back to the default after a restart.
///
/// Returns [`Error::Ubx`] when there is no key or more than [`MAX_ITEMS`], when
/// `layers.ram` is set (3.10.24.1 has no RAM bit) or when no layer is set.
pub fn valdel(layers: Layers, keys: &[KeyId]) -> Result<Frame, Error> {
    check_count(ID_VALDEL, keys.len())?;
    if layers.ram {
        return Err(error(ID_VALDEL, "the RAM layer cannot be deleted"));
    }
    let mask = layers.mask();
    if mask == 0 {
        return Err(error(ID_VALDEL, "no layer is set"));
    }
    let mut payload = request_header(mask, RESERVED);
    for key in keys {
        payload.put_u4(key.value());
    }
    Frame::new(CLASS_CFG, ID_VALDEL, payload.finish())
}

/// The configuration data of a message: key and value pairs one after the other with
/// no padding (6.5). The iterator gives an error once and then ends.
struct CfgData<'a> {
    fields: Fields<'a>,
    offset: usize,
    failed: bool,
}

impl<'a> CfgData<'a> {
    /// The pairs in `data`, the bytes after the 4 header bytes of the message `id`.
    fn new(id: u8, data: &'a [u8]) -> CfgData<'a> {
        CfgData {
            fields: Fields::new(CLASS_CFG, id, data),
            offset: 0,
            failed: false,
        }
    }

    /// Reads the next pair.
    fn read_pair(&self) -> Result<(KeyId, RawValue, usize), Error> {
        let key = KeyId::new(
            self.fields
                .u4(self.offset)
                .map_err(|_| self.fields.error("cfgData ends inside a key"))?,
        );
        let size = key
            .size()
            .ok_or_else(|| self.fields.error("key has no valid size bits"))?;
        let value_at = self.offset + KEY_LEN;
        let value = RawValue::read(&self.fields, value_at, size)
            .map_err(|_| self.fields.error("cfgData ends inside a value"))?;
        Ok((key, value, value_at + size.bytes()))
    }
}

impl Iterator for CfgData<'_> {
    type Item = Result<(KeyId, RawValue), Error>;

    fn next(&mut self) -> Option<Self::Item> {
        if self.failed || self.offset >= self.fields.len() {
            return None;
        }
        match self.read_pair() {
            Ok((key, value, next)) => {
                self.offset = next;
                Some(Ok((key, value)))
            }
            Err(error) => {
                self.failed = true;
                Some(Err(error))
            }
        }
    }
}

/// The answer of the receiver to a VALGET poll (3.10.25.2, version 1): the layer, the
/// number of skipped pairs and the pairs.
///
/// Read it with `frame.decode::<ValGet>()`. A frame of this class and id with version 0
/// is the poll itself and is an error.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ValGet {
    /// The layer that the values come from.
    pub layer: Layer,
    /// The number of pairs skipped before this message (mirrors `position` of the poll).
    pub position: u16,
    /// The key and value pairs. The answer holds at most 64 (3.10.25.1).
    pub items: Vec<(KeyId, RawValue)>,
}

impl Message for ValGet {
    const CLASS: u8 = CLASS_CFG;
    const ID: u8 = ID_VALGET;
    const NAME: &'static str = "CFG-VALGET";

    fn from_payload(payload: &[u8]) -> Result<ValGet, Error> {
        let fields = Fields::new(CLASS_CFG, ID_VALGET, payload);
        fields.expect_min_len(DATA_AT)?;
        if fields.u1(VERSION_AT)? != VERSION_ANSWER {
            return Err(fields.error("not an answer of version 1"));
        }
        let layer = Layer::from_value(fields.u1(LAYER_AT)?);
        let position = fields.u2(POSITION_AT)?;
        let data = fields.bytes(DATA_AT, fields.len() - DATA_AT)?;
        let items = CfgData::new(ID_VALGET, data).collect::<Result<Vec<_>, _>>()?;
        Ok(ValGet {
            layer,
            position,
            items,
        })
    }
}

/// How the receiver sets itself back (`resetMode` of UBX-CFG-RST, 3.10.19).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ResetMode {
    /// 0x00: hardware reset (watchdog) at once.
    HardwareImmediate,
    /// 0x01: controlled software reset.
    Software,
    /// 0x02: controlled software reset of the GNSS part only.
    SoftwareGnssOnly,
    /// 0x04: hardware reset (watchdog) after shutdown.
    HardwareAfterShutdown,
    /// 0x08: controlled GNSS stop.
    GnssStop,
    /// 0x09: controlled GNSS start.
    GnssStart,
}

impl ResetMode {
    /// The value of `resetMode` (3.10.19).
    pub fn value(self) -> u8 {
        match self {
            ResetMode::HardwareImmediate => 0x00,
            ResetMode::Software => 0x01,
            ResetMode::SoftwareGnssOnly => 0x02,
            ResetMode::HardwareAfterShutdown => 0x04,
            ResetMode::GnssStop => 0x08,
            ResetMode::GnssStart => 0x09,
        }
    }
}

/// Length of the payload of UBX-CFG-RST (3.10.19).
const RESET_PAYLOAD_LEN: usize = 4;

const _: () = assert!(RESET_PAYLOAD_LEN <= MAX_PAYLOAD);

/// Makes UBX-CFG-RST (3.10.19): `nav_bbr_mask` is `navBbrMask`, with the special sets
/// [`HOT_START`], [`WARM_START`] and [`COLD_START`].
///
/// Do not expect an answer: "Do not expect this message to be acknowledged by the
/// receiver" (3.10.19). [`AckWaiter`] does not wait for it.
pub fn reset(nav_bbr_mask: u16, mode: ResetMode) -> Frame {
    let mut payload = PayloadWriter::new();
    payload
        .put_u2(nav_bbr_mask)
        .put_u1(mode.value())
        .put_u1(0x00); // reserved0
    // The payload has 4 bytes, below `MAX_PAYLOAD` (checked at compile time above), so
    // `Frame::new` does not fail; the poll frame is never returned.
    Frame::new(CLASS_CFG, ID_RST, payload.finish())
        .unwrap_or_else(|_| Frame::poll(CLASS_CFG, ID_RST))
}

/// The result of waiting for the answer to a CFG message.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AckOutcome {
    /// UBX-ACK-ACK: the receiver processed the message.
    Acked,
    /// UBX-ACK-NAK: the receiver rejected the message.
    Rejected,
    /// No UBX-ACK-ACK or UBX-ACK-NAK came within the timeout.
    NoAnswer,
}

/// The message that is waiting for its answer.
#[derive(Clone, Copy, Debug)]
struct Pending {
    class: u8,
    id: u8,
    deadline: Duration,
    /// The message writes a CFG-SIGNAL item (6.9.23).
    signal: bool,
}

/// Matches a sent CFG message with its UBX-ACK-ACK or UBX-ACK-NAK (3.5.1, 3.9).
///
/// The waiter does no input or output and reads no clock: every call gets the time
/// `now` as a [`Duration`] since any fixed start, and the calls of one waiter use the
/// same start. The caller:
///
/// 1. sends a frame and calls [`sent`](AckWaiter::sent);
/// 2. gives every received frame to [`on_frame`](AckWaiter::on_frame) and calls
///    [`poll`](AckWaiter::poll) from time to time;
/// 3. sends the next message when [`ready`](AckWaiter::ready) is true.
///
/// One message is open at a time, because an ACK names only class and id. Frames of
/// class CFG wait for an answer, except UBX-CFG-RST (3.10.19); a frame of another class
/// does not wait. The receiver answers every message of class CFG with an UBX-ACK-ACK
/// or UBX-ACK-NAK (3.5.1), so the waiter waits for the ACK of a VALGET like for any
/// other CFG message; that the real receiver sends it after a successful VALGET is
/// `untested`. The caller keeps the waiter until [`on_frame`](AckWaiter::on_frame) or
/// [`poll`](AckWaiter::poll) gives an outcome: a late ACK of a first VALGET would
/// otherwise be taken as the answer of a second one (same class and id).
///
/// Facts for the caller:
///
/// - `on_frame` does not look at the deadline: a matching ACK that comes after it is
///   still accepted when [`poll`](AckWaiter::poll) was not called first.
/// - After [`AckOutcome::NoAnswer`] of a CFG-SIGNAL write there is no hold: the
///   [`SIGNAL_SETTLE`] time starts only after an ACK-ACK.
/// - [`sent`](AckWaiter::sent) does not look at the hold; the caller checks
///   [`ready`](AckWaiter::ready) before it sends.
/// - `sent` refuses every frame, of any class, while a message waits.
///
/// After the UBX-ACK-ACK of a VALSET that has a CFG-SIGNAL key (6.9.23), the receiver
/// resets its GNSS part, and [`ready`](AckWaiter::ready) stays false for
/// [`SIGNAL_SETTLE`]. This holds for every layer: the waiter does not look at the
/// `layers` byte.
#[derive(Clone, Debug)]
pub struct AckWaiter {
    timeout: Duration,
    pending: Option<Pending>,
    /// `ready` is false until this time.
    hold_until: Duration,
}

impl AckWaiter {
    /// Makes a waiter with this timeout. [`DEFAULT_ACK_TIMEOUT`] is a start value.
    pub fn new(timeout: Duration) -> AckWaiter {
        AckWaiter {
            timeout,
            pending: None,
            hold_until: Duration::ZERO,
        }
    }

    /// Tells the waiter that `frame` was sent at time `now`.
    ///
    /// Returns [`Error::Ubx`] when an earlier message still waits for its answer; the
    /// frame is then not waited for. When no message waits, a CFG-RST frame and a frame of
    /// another class than CFG return `Ok` and start no wait.
    pub fn sent(&mut self, frame: &Frame, now: Duration) -> Result<(), Error> {
        if self.pending.is_some() {
            return Err(Error::Ubx {
                class: frame.class(),
                id: frame.id(),
                reason: "the previous message has no answer yet",
            });
        }
        if frame.class() != CLASS_CFG || frame.id() == ID_RST {
            return Ok(());
        }
        self.pending = Some(Pending {
            class: frame.class(),
            id: frame.id(),
            deadline: now.saturating_add(self.timeout),
            signal: writes_signal_item(frame),
        });
        Ok(())
    }

    /// Gives a received frame to the waiter at time `now`. Returns
    /// [`AckOutcome::Acked`] or [`AckOutcome::Rejected`] when the frame is an
    /// UBX-ACK-ACK or UBX-ACK-NAK of the waiting message (same class and id), and
    /// `None` for every other frame. The wait ends with the outcome.
    pub fn on_frame(&mut self, frame: &Frame, now: Duration) -> Option<AckOutcome> {
        let pending = self.pending?;
        let (class, id, outcome) = if let Some(Ok(ack)) = frame.decode::<AckAck>() {
            (ack.class, ack.id, AckOutcome::Acked)
        } else if let Some(Ok(nak)) = frame.decode::<AckNak>() {
            (nak.class, nak.id, AckOutcome::Rejected)
        } else {
            return None;
        };
        if (class, id) != (pending.class, pending.id) {
            return None;
        }
        self.pending = None;
        if outcome == AckOutcome::Acked && pending.signal {
            self.hold_until = now.saturating_add(SIGNAL_SETTLE);
        }
        Some(outcome)
    }

    /// Returns [`AckOutcome::NoAnswer`] once, when the message waits and `now` is at or
    /// after the time of sending plus the timeout; the wait ends. `None` otherwise.
    pub fn poll(&mut self, now: Duration) -> Option<AckOutcome> {
        let pending = self.pending?;
        if now >= pending.deadline {
            self.pending = None;
            Some(AckOutcome::NoAnswer)
        } else {
            None
        }
    }

    /// True when the caller can send the next message: no message waits and the
    /// [`SIGNAL_SETTLE`] time after a CFG-SIGNAL write is over.
    pub fn ready(&self, now: Duration) -> bool {
        self.pending.is_none() && now >= self.hold_until
    }
}

/// The end of one UBX-CFG-VALGET poll, given by [`ValGetPoll::result`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ValGetResult {
    /// The answer of the receiver (3.10.25.2), or `None` when none was taken.
    pub answer: Option<ValGet>,
    /// How the wait for the UBX-ACK-ACK or UBX-ACK-NAK of the poll ended (3.9).
    pub outcome: AckOutcome,
}

/// One open UBX-CFG-VALGET poll (3.10.25): it holds the answer and the outcome of the
/// [`AckWaiter`] until the poll is complete.
///
/// The type does no input or output and reads no clock: the caller gives the time as a
/// [`Duration`] since any fixed start, like for [`AckWaiter`]. The caller:
///
/// 1. sends the poll made by [`valget`], calls [`AckWaiter::sent`] and makes the poll
///    with [`ValGetPoll::new`] at the same time, with the timeout of the waiter;
/// 2. gives every received frame to [`ValGetPoll::on_frame`] and to the waiter, calls
///    [`AckWaiter::poll`] from time to time, and gives each outcome of the waiter to
///    [`ValGetPoll::on_outcome`];
/// 3. sends no next frame until [`ValGetPoll::result`] gives `Some`, also after the
///    UBX-ACK-ACK: the receiver may send the answer after its ACK, and 3.10.25 does
///    not fix the order of the two.
///
/// The poll is complete when the answer and the UBX-ACK-ACK came, in either order; when
/// the UBX-ACK-NAK came; when the waiter gave [`AckOutcome::NoAnswer`], with or without
/// an answer; or when the UBX-ACK-ACK came without an answer and the deadline of the
/// poll is over (the waiter gives no `NoAnswer` after an ACK, so this case ends the
/// poll; the answer may be lost or may not exist).
///
/// An answer is taken when its layer and position are those of the poll. A late answer
/// of an earlier poll with the same layer and position is taken too, so a caller marks
/// the result as not certain when an earlier poll of the session ended without its
/// answer, and its `outcome` is not certain when an earlier UBX-CFG-VALGET ended with
/// [`AckOutcome::NoAnswer`]: its late ACK has the same class and id (3.9). Without an
/// outcome the result stays `None`; a caller that never calls [`AckWaiter::poll`] never
/// sees the end of a poll with no ACK.
#[derive(Clone, Debug)]
pub struct ValGetPoll {
    layer: Layer,
    position: u16,
    deadline: Duration,
    answer: Option<ValGet>,
    outcome: Option<AckOutcome>,
}

impl ValGetPoll {
    /// A poll of `layer` with `position`, sent at `now`. Give it the timeout of the
    /// waiter; the poll then ends at the latest at `now + timeout`, when the caller
    /// calls [`AckWaiter::poll`] and gives the poll its outcome.
    pub fn new(layer: Layer, position: u16, now: Duration, timeout: Duration) -> ValGetPoll {
        ValGetPoll {
            layer,
            position,
            deadline: now.saturating_add(timeout),
            answer: None,
            outcome: None,
        }
    }

    /// Takes a received frame. Returns true when it is the answer of this poll: a
    /// CFG-VALGET of version 1 with the layer and the position of the poll, and no
    /// answer was taken before. Every other frame is not taken.
    pub fn on_frame(&mut self, frame: &Frame) -> bool {
        if self.answer.is_some() {
            return false;
        }
        match frame.decode::<ValGet>() {
            Some(Ok(answer)) if answer.layer == self.layer && answer.position == self.position => {
                self.answer = Some(answer);
                true
            }
            _ => false,
        }
    }

    /// Takes the outcome that [`AckWaiter`] gave for this poll.
    pub fn on_outcome(&mut self, outcome: AckOutcome) {
        self.outcome = Some(outcome);
    }

    /// The result when the poll is complete at `now`, else `None`.
    pub fn result(&self, now: Duration) -> Option<ValGetResult> {
        let outcome = self.outcome?;
        let complete = match outcome {
            AckOutcome::Rejected | AckOutcome::NoAnswer => true,
            AckOutcome::Acked => self.answer.is_some() || now >= self.deadline,
        };
        complete.then(|| ValGetResult {
            answer: self.answer.clone(),
            outcome,
        })
    }
}

/// True when `frame` is a VALSET with an item of the group CFG-SIGNAL (6.9.23). A
/// payload that cannot be read counts only the items before the error.
fn writes_signal_item(frame: &Frame) -> bool {
    if frame.id() != ID_VALSET {
        return false;
    }
    let Some(data) = frame.payload().get(DATA_AT..) else {
        return false;
    };
    CfgData::new(ID_VALSET, data)
        .map_while(Result::ok)
        .any(|(key, _)| key.group() == GROUP_SIGNAL)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Both layer sets of the tests: RAM only (`layers` 0x01) and RAM, BBR and Flash
    /// (`layers` 0x07, 3.10.26.1).
    const RAM: Layers = Layers {
        ram: true,
        bbr: false,
        flash: false,
    };
    const ALL_LAYERS: Layers = Layers {
        ram: true,
        bbr: true,
        flash: true,
    };

    fn raw(size: ValueSize, bits: u64) -> RawValue {
        RawValue::new(size, bits).unwrap()
    }

    fn is_ubx_error<T: core::fmt::Debug>(result: Result<T, Error>, id: u8) -> bool {
        matches!(result, Err(Error::Ubx { class: 0x06, id: got, .. }) if got == id)
    }

    // Source of the keys of the next tests: the tables of 6.9 (the keys are from `keys`
    // or, for the sizes that `keys` does not hold, from 6.9.2 and 6.9.19):
    //   bit    CFG-SIGNAL-GPS_ENA        0x1031001f L   = 1
    //   1 byte CFG-NAVSPG-DYNMODEL       0x20110021 E1  = 4 (AUTOMOT, Table 27)
    //   2 byte CFG-RATE-MEAS             0x30210001 U2  = 200
    //   4 byte CFG-GEOFENCE-FENCE1_RAD   0x40240023 U4  = 1000      (6.9.2, page 229)
    //   8 byte CFG-RINV-CHUNK0           0x50c70004 X8  = 0x0102030405060708 (6.9.19, page 262)
    // The frames are made by hand from 3.2 (frame), 3.10.26.1 (payload: version 0,
    // layers, 2 reserved bytes, then key U4 and value, no padding, 6.5) and 3.4 (checksum
    // over class, id, length and payload). The checksum was added up with the algorithm
    // of 3.4 in a separate script, which also gives `98 C1` for the ACK-ACK of 3.9.1
    // that `frame.rs` checks by hand.
    fn valset_cases() -> Vec<(KeyId, RawValue, Vec<u8>, Vec<u8>)> {
        let bit = KeyId::new(0x1031_001f);
        let one = KeyId::new(0x2011_0021);
        let two = KeyId::new(0x3021_0001);
        let four = KeyId::new(0x4024_0023);
        let eight = KeyId::new(0x50c7_0004);
        vec![
            (
                bit,
                raw(ValueSize::Bit, 1),
                vec![
                    0xb5, 0x62, 0x06, 0x8a, 0x09, 0x00, 0x00, 0x01, 0x00, 0x00, 0x1f, 0x00, 0x31,
                    0x10, 0x01, 0xfb, 0x80,
                ],
                vec![
                    0xb5, 0x62, 0x06, 0x8a, 0x09, 0x00, 0x00, 0x07, 0x00, 0x00, 0x1f, 0x00, 0x31,
                    0x10, 0x01, 0x01, 0xb0,
                ],
            ),
            (
                one,
                raw(ValueSize::One, 4),
                vec![
                    0xb5, 0x62, 0x06, 0x8a, 0x09, 0x00, 0x00, 0x01, 0x00, 0x00, 0x21, 0x00, 0x11,
                    0x20, 0x04, 0xf0, 0x4d,
                ],
                vec![
                    0xb5, 0x62, 0x06, 0x8a, 0x09, 0x00, 0x00, 0x07, 0x00, 0x00, 0x21, 0x00, 0x11,
                    0x20, 0x04, 0xf6, 0x7d,
                ],
            ),
            (
                two,
                raw(ValueSize::Two, 200),
                vec![
                    0xb5, 0x62, 0x06, 0x8a, 0x0a, 0x00, 0x00, 0x01, 0x00, 0x00, 0x01, 0x00, 0x21,
                    0x30, 0xc8, 0x00, 0xb5, 0x81,
                ],
                vec![
                    0xb5, 0x62, 0x06, 0x8a, 0x0a, 0x00, 0x00, 0x07, 0x00, 0x00, 0x01, 0x00, 0x21,
                    0x30, 0xc8, 0x00, 0xbb, 0xb7,
                ],
            ),
            (
                four,
                raw(ValueSize::Four, 1000),
                vec![
                    0xb5, 0x62, 0x06, 0x8a, 0x0c, 0x00, 0x00, 0x01, 0x00, 0x00, 0x23, 0x00, 0x24,
                    0x40, 0xe8, 0x03, 0x00, 0x00, 0x0f, 0x02,
                ],
                vec![
                    0xb5, 0x62, 0x06, 0x8a, 0x0c, 0x00, 0x00, 0x07, 0x00, 0x00, 0x23, 0x00, 0x24,
                    0x40, 0xe8, 0x03, 0x00, 0x00, 0x15, 0x44,
                ],
            ),
            (
                eight,
                raw(ValueSize::Eight, 0x0102_0304_0506_0708),
                vec![
                    0xb5, 0x62, 0x06, 0x8a, 0x10, 0x00, 0x00, 0x01, 0x00, 0x00, 0x04, 0x00, 0xc7,
                    0x50, 0x08, 0x07, 0x06, 0x05, 0x04, 0x03, 0x02, 0x01, 0xe0, 0x77,
                ],
                vec![
                    0xb5, 0x62, 0x06, 0x8a, 0x10, 0x00, 0x00, 0x07, 0x00, 0x00, 0x04, 0x00, 0xc7,
                    0x50, 0x08, 0x07, 0x06, 0x05, 0x04, 0x03, 0x02, 0x01, 0xe6, 0xd1,
                ],
            ),
        ]
    }

    #[test]
    fn valset_one_key_of_each_size() {
        for (key, value, ram_bytes, all_bytes) in valset_cases() {
            let frame = valset(RAM, &[(key, value)]).unwrap();
            assert_eq!(frame.to_bytes(), ram_bytes, "{key:?} to RAM");
            let frame = valset(ALL_LAYERS, &[(key, value)]).unwrap();
            assert_eq!(frame.to_bytes(), all_bytes, "{key:?} to RAM, BBR and Flash");
        }
    }

    // Source: 3.10.26.1 and 6.5: pairs follow each other with no padding. Keys and
    // values of the cases 1 byte, 2 bytes and 4 bytes above, in this order; length 23
    // (4 + 5 + 6 + 8), checksum as above.
    #[test]
    fn valset_pairs_have_no_padding() {
        let items = [
            (KeyId::new(0x2011_0021), raw(ValueSize::One, 4)),
            (KeyId::new(0x3021_0001), raw(ValueSize::Two, 200)),
            (KeyId::new(0x4024_0023), raw(ValueSize::Four, 1000)),
        ];
        assert_eq!(
            valset(RAM, &items).unwrap().to_bytes(),
            [
                0xb5, 0x62, 0x06, 0x8a, 0x17, 0x00, 0x00, 0x01, 0x00, 0x00, 0x21, 0x00, 0x11, 0x20,
                0x04, 0x01, 0x00, 0x21, 0x30, 0xc8, 0x00, 0x23, 0x00, 0x24, 0x40, 0xe8, 0x03, 0x00,
                0x00, 0x8a, 0x1e,
            ]
        );
    }

    // Source: 3.10.25.1 (payload: version 0, layer U1, position U2, keys U4), layer 7 is
    // the Default layer; checksum by 3.4. Keys CFG-RATE-MEAS and CFG-RATE-NAV, position 3.
    #[test]
    fn valget_poll_from_the_default_layer() {
        let frame = valget(Layer::Default, 3, &[keys::RATE_MEAS.id, keys::RATE_NAV.id]).unwrap();
        assert_eq!(
            frame.to_bytes(),
            [
                0xb5, 0x62, 0x06, 0x8b, 0x0c, 0x00, 0x00, 0x07, 0x03, 0x00, 0x01, 0x00, 0x21, 0x30,
                0x02, 0x00, 0x21, 0x30, 0x4c, 0xd0,
            ]
        );
    }

    // Source: 3.10.25.1: layer 2 is Flash; position U2 little-endian (0x0100 is `00 01`);
    // the group wild-card `2011ffff` (valid group, item 0xffff) is passed unchanged.
    #[test]
    fn valget_poll_with_a_wildcard_key_and_a_position() {
        let frame = valget(Layer::Flash, 0x0100, &[KeyId::new(0x2011_ffff)]).unwrap();
        assert_eq!(
            frame.to_bytes(),
            [
                0xb5, 0x62, 0x06, 0x8b, 0x08, 0x00, 0x00, 0x02, 0x00, 0x01, 0xff, 0xff, 0x11, 0x20,
                0xcb, 0xdf,
            ]
        );
    }

    // Source: 3.10.24.1 (payload: version 0, layers X1 with bit 1 BBR and bit 2 Flash,
    // 2 reserved bytes, keys U4); BBR and Flash give 0x06, BBR alone 0x02; checksum by 3.4.
    #[test]
    fn valdel_from_bbr_and_flash() {
        let both = Layers {
            ram: false,
            bbr: true,
            flash: true,
        };
        let frame = valdel(both, &[keys::RATE_MEAS.id, keys::SIGNAL_GPS_ENA.id]).unwrap();
        assert_eq!(
            frame.to_bytes(),
            [
                0xb5, 0x62, 0x06, 0x8c, 0x0c, 0x00, 0x00, 0x06, 0x00, 0x00, 0x01, 0x00, 0x21, 0x30,
                0x1f, 0x00, 0x31, 0x10, 0x56, 0x2a,
            ]
        );
        let bbr = Layers {
            ram: false,
            bbr: true,
            flash: false,
        };
        assert_eq!(
            valdel(bbr, &[keys::RATE_MEAS.id]).unwrap().to_bytes(),
            [
                0xb5, 0x62, 0x06, 0x8c, 0x08, 0x00, 0x00, 0x02, 0x00, 0x00, 0x01, 0x00, 0x21, 0x30,
                0xee, 0x20,
            ]
        );
    }

    // Source: 3.10.19 (length 4: navBbrMask X2, resetMode U1, reserved U1; hot 0x0000,
    // warm 0x0001, cold 0xFFFF; resetMode 0x02 = controlled software reset, GNSS only);
    // checksum by 3.4.
    #[test]
    fn reset_hot_warm_and_cold_gnss_only() {
        let cases = [
            (HOT_START, [0x10, 0x68], [0x00, 0x00]),
            (WARM_START, [0x11, 0x6c], [0x01, 0x00]),
            (COLD_START, [0x0e, 0x61], [0xff, 0xff]),
        ];
        for (mask, ck, mask_bytes) in cases {
            let mut want = vec![0xb5, 0x62, 0x06, 0x04, 0x04, 0x00];
            want.extend_from_slice(&mask_bytes);
            want.extend_from_slice(&[0x02, 0x00]);
            want.extend_from_slice(&ck);
            assert_eq!(
                reset(mask, ResetMode::SoftwareGnssOnly).to_bytes(),
                want,
                "mask {mask:#06x}"
            );
        }
        assert_eq!((HOT_START, WARM_START, COLD_START), (0, 1, 0xffff));
    }

    // Source: 3.10.19 resetMode list: 0x00, 0x01, 0x02, 0x04, 0x08, 0x09. Frames with
    // navBbrMask 0; checksum by 3.4.
    #[test]
    fn reset_modes() {
        let cases = [
            (ResetMode::HardwareImmediate, 0x00, [0x0e, 0x64]),
            (ResetMode::Software, 0x01, [0x0f, 0x66]),
            (ResetMode::SoftwareGnssOnly, 0x02, [0x10, 0x68]),
            (ResetMode::HardwareAfterShutdown, 0x04, [0x12, 0x6c]),
            (ResetMode::GnssStop, 0x08, [0x16, 0x74]),
            (ResetMode::GnssStart, 0x09, [0x17, 0x76]),
        ];
        for (mode, value, ck) in cases {
            let mut want = vec![0xb5, 0x62, 0x06, 0x04, 0x04, 0x00, 0x00, 0x00, value, 0x00];
            want.extend_from_slice(&ck);
            assert_eq!(reset(HOT_START, mode).to_bytes(), want);
        }
    }

    // Source: 3.10.25.2 (payload: version 1, layer, position U2, then cfgData) and 6.5.
    // cfgData: DYNMODEL (1 byte) = 4, RATE-MEAS (2 bytes) = 0x03e8, GPS_ENA (bit) = 1,
    // GEOFENCE-FENCE1_RAD (4 bytes) = 115200 (0x0001c200), RINV-CHUNK0 (8 bytes).
    #[test]
    fn valget_answer_with_mixed_sizes() {
        let payload = [
            0x01, 0x02, 0x40, 0x00, 0x21, 0x00, 0x11, 0x20, 0x04, 0x01, 0x00, 0x21, 0x30, 0xe8,
            0x03, 0x1f, 0x00, 0x31, 0x10, 0x01, 0x23, 0x00, 0x24, 0x40, 0x00, 0xc2, 0x01, 0x00,
            0x04, 0x00, 0xc7, 0x50, 0x08, 0x07, 0x06, 0x05, 0x04, 0x03, 0x02, 0x01,
        ];
        let frame = Frame::new(0x06, 0x8b, payload.to_vec()).unwrap();
        let answer = frame.decode::<ValGet>().unwrap().unwrap();
        assert_eq!(answer.layer, Layer::Flash);
        assert_eq!(answer.position, 0x0040);
        assert_eq!(
            answer.items,
            [
                (KeyId::new(0x2011_0021), raw(ValueSize::One, 4)),
                (KeyId::new(0x3021_0001), raw(ValueSize::Two, 0x03e8)),
                (KeyId::new(0x1031_001f), raw(ValueSize::Bit, 1)),
                (KeyId::new(0x4024_0023), raw(ValueSize::Four, 115_200)),
                (
                    KeyId::new(0x50c7_0004),
                    raw(ValueSize::Eight, 0x0102_0304_0506_0708)
                ),
            ]
        );
    }

    // Source: 3.10.25.2 (4 header bytes, then N pairs, N may be 0).
    #[test]
    fn valget_answer_without_pairs() {
        let answer = ValGet::from_payload(&[0x01, 0x07, 0x00, 0x00]).unwrap();
        assert_eq!(answer.layer, Layer::Default);
        assert!(answer.items.is_empty());
    }

    // Source: 6.2 (bit L is stored in one byte, only the least significant bit is used).
    #[test]
    fn valget_answer_bit_uses_the_least_significant_bit() {
        let answer =
            ValGet::from_payload(&[0x01, 0x00, 0x00, 0x00, 0x1f, 0x00, 0x31, 0x10, 0x02]).unwrap();
        assert_eq!(answer.items[0].1, raw(ValueSize::Bit, 0));
    }

    // Source: 6.5 (key and value without padding) and 6.2 (size bits 1 to 5): bad
    // cfgData is an error, never a panic.
    #[test]
    fn valget_answer_errors() {
        let head = [0x01, 0x00, 0x00, 0x00];
        let cases: [(&str, Vec<u8>); 7] = [
            ("empty payload", vec![]),
            ("short header", vec![0x01, 0x00, 0x00]),
            ("version 0 (the poll)", vec![0x00, 0x00, 0x00, 0x00]),
            (
                "ends inside a key",
                [&head[..], &[0x21, 0x00, 0x11]].concat(),
            ),
            (
                "ends inside a value of 2 bytes",
                [&head[..], &[0x01, 0x00, 0x21, 0x30, 0xc8]].concat(),
            ),
            (
                "ends inside a value of 8 bytes",
                [&head[..], &[0x04, 0x00, 0xc7, 0x50, 1, 2, 3, 4, 5, 6, 7]].concat(),
            ),
            (
                "size bits 6",
                [&head[..], &[0x01, 0x00, 0x21, 0x60, 0x00]].concat(),
            ),
        ];
        for (name, payload) in cases {
            assert!(is_ubx_error(ValGet::from_payload(&payload), 0x8b), "{name}");
        }
        // Size bits 0 and 7 are not defined either, and a good pair before the bad one
        // does not rescue the message.
        for key in [[0x01, 0x00, 0x21, 0x00], [0x01, 0x00, 0x21, 0x70]] {
            let payload = [&head[..], &[0x21, 0x00, 0x11, 0x20, 0x04], &key[..], &[0]].concat();
            assert!(is_ubx_error(ValGet::from_payload(&payload), 0x8b));
        }
    }

    // Source: 3.10.25 (field `layer`, U1: 0 RAM, 1 BBR, 2 Flash, 7 Default; other values
    // are not listed). The values 3 and 255 are kept, the items are read as usual.
    #[test]
    fn valget_answer_layers() {
        for (byte, layer) in [
            (0u8, Layer::Ram),
            (1, Layer::Bbr),
            (2, Layer::Flash),
            (7, Layer::Default),
            (3, Layer::Other(3)),
            (255, Layer::Other(255)),
        ] {
            let payload = [0x01, byte, 0x00, 0x00, 0x01, 0x00, 0x21, 0x30, 0xe8, 0x03];
            let answer = ValGet::from_payload(&payload).unwrap();
            assert_eq!(answer.layer, layer, "{byte}");
            assert_eq!(
                answer.items,
                [(KeyId::new(0x3021_0001), raw(ValueSize::Two, 0x03e8))],
                "{byte}"
            );
        }
    }

    // Source: 3.10.25 (field `layer` is a U1; the listed values are 0, 1, 2 and 7).
    #[test]
    fn layer_value_round_trip() {
        for v in 0..=255u8 {
            assert_eq!(Layer::from_value(v).value(), v);
            if let Layer::Other(raw) = Layer::from_value(v) {
                assert!(![0, 1, 2, 7].contains(&raw), "{v}");
            }
        }
        assert_eq!(Layer::Ram.value(), 0);
        assert_eq!(Layer::Bbr.value(), 1);
        assert_eq!(Layer::Flash.value(), 2);
        assert_eq!(Layer::Default.value(), 7);
    }

    // Source: 3.10.25 (the layer byte is at payload offset 1; the receiver judges the
    // value, so the poll sends it unchanged).
    #[test]
    fn valget_sends_an_unlisted_layer_unchanged() {
        let frame = valget(Layer::Other(3), 0, &[keys::RATE_MEAS.id]).unwrap();
        assert_eq!(frame.payload()[1], 3);
    }

    // Source: 6.2 (a number without a scale is the raw value): a scale-free key keeps
    // the tolerance of a millionth of a raw unit at any size. 2^49 + 0.5 and
    // -(2^49) - 0.5 are exact in an `f64` (hand-written).
    #[test]
    fn raw_from_number_without_scale_has_no_relative_tolerance() {
        let info = |kind| KeyInfo {
            name: "TEST",
            id: KeyId::new(0x5000_0001),
            kind,
            scale: None,
            unit: None,
        };
        let base = (1u64 << 49) as f64;
        let u8 = info(ValueKind::U8);
        assert!(matches!(
            u8.raw_from_number(base + 0.5),
            Err(Error::Ubx { .. })
        ));
        assert_eq!(
            u8.raw_from_number(base + 1.0).unwrap().bits(),
            (1 << 49) + 1
        );
        let i8 = info(ValueKind::I8);
        assert!(matches!(
            i8.raw_from_number(-base - 0.5),
            Err(Error::Ubx { .. })
        ));
    }

    // Source: 3.10.26.1 (64 pairs at most), 3.10.25.1 (64 keys), 3.10.24.1 (64 keys).
    #[test]
    fn counts_are_limited_to_64() {
        let key = keys::RATE_MEAS.id;
        let value = raw(ValueSize::Two, 1000);
        let both = Layers {
            ram: false,
            bbr: true,
            flash: true,
        };
        assert!(valset(RAM, &[(key, value); 64]).is_ok());
        assert!(is_ubx_error(valset(RAM, &[(key, value); 65]), 0x8a));
        assert!(is_ubx_error(valset(RAM, &[]), 0x8a));
        assert!(valget(Layer::Ram, 0, &[key; 64]).is_ok());
        assert!(is_ubx_error(valget(Layer::Ram, 0, &[key; 65]), 0x8b));
        assert!(is_ubx_error(valget(Layer::Ram, 0, &[]), 0x8b));
        assert!(valdel(both, &[key; 64]).is_ok());
        assert!(is_ubx_error(valdel(both, &[key; 65]), 0x8c));
        assert!(is_ubx_error(valdel(both, &[]), 0x8c));
    }

    // Source: 3.10.24.1 (layers has only the bits BBR and Flash; a request with no layer
    // gets a NAK) and 3.10.26.1 (the same for no layer).
    #[test]
    fn layer_rules() {
        let key = keys::RATE_MEAS.id;
        let value = raw(ValueSize::Two, 1000);
        let none = Layers::default();
        assert!(is_ubx_error(valset(none, &[(key, value)]), 0x8a));
        assert!(is_ubx_error(valdel(none, &[key]), 0x8c));
        assert!(is_ubx_error(valdel(RAM, &[key]), 0x8c));
        assert!(is_ubx_error(valdel(ALL_LAYERS, &[key]), 0x8c));
    }

    // Source: 6.2 (the value has the size of the key): RATE-MEAS is 2 bytes; a key
    // without valid size bits (0 and 6) has no size.
    #[test]
    fn value_size_must_match_the_key() {
        let key = keys::RATE_MEAS.id;
        for size in [
            ValueSize::Bit,
            ValueSize::One,
            ValueSize::Four,
            ValueSize::Eight,
        ] {
            assert!(
                is_ubx_error(valset(RAM, &[(key, raw(size, 1))]), 0x8a),
                "{size:?}"
            );
        }
        for bad in [0x0021_0001, 0x6021_0001, 0x7021_0001] {
            let result = valset(RAM, &[(KeyId::new(bad), raw(ValueSize::Two, 1))]);
            assert!(is_ubx_error(result, 0x8a), "{bad:#x}");
        }
    }

    // Source: 6.2: a bit holds 0 or 1, other sizes hold their width.
    #[test]
    fn raw_value_must_fit_its_size() {
        assert!(RawValue::new(ValueSize::Bit, 1).is_ok());
        assert!(is_ubx_error(RawValue::new(ValueSize::Bit, 2), 0x8a));
        assert!(RawValue::new(ValueSize::One, 255).is_ok());
        assert!(is_ubx_error(RawValue::new(ValueSize::One, 256), 0x8a));
        assert!(RawValue::new(ValueSize::Two, 65_535).is_ok());
        assert!(is_ubx_error(RawValue::new(ValueSize::Two, 65_536), 0x8a));
        assert!(RawValue::new(ValueSize::Four, u64::from(u32::MAX)).is_ok());
        assert!(is_ubx_error(
            RawValue::new(ValueSize::Four, u64::from(u32::MAX) + 1),
            0x8a
        ));
        assert!(RawValue::new(ValueSize::Eight, u64::MAX).is_ok());
    }

    // Source: 6.2 (bits 30..28 size, 23..16 group, 11..0 item). Key 0x20110021: size 2,
    // group 0x11, item 0x021. Key 0x1031001f: size 1, group 0x31, item 0x01f.
    #[test]
    fn key_id_fields() {
        let key = KeyId::new(0x2011_0021);
        assert_eq!(key.value(), 0x2011_0021);
        assert_eq!(key.size(), Some(ValueSize::One));
        assert_eq!((key.group(), key.item()), (0x11, 0x021));
        let key = KeyId::new(0x1031_001f);
        assert_eq!(key.size(), Some(ValueSize::Bit));
        assert_eq!((key.group(), key.item()), (0x31, 0x01f));
        let sizes = [
            (0x1000_0000, ValueSize::Bit, 1),
            (0x2000_0000, ValueSize::One, 1),
            (0x3000_0000, ValueSize::Two, 2),
            (0x4000_0000, ValueSize::Four, 4),
            (0x5000_0000, ValueSize::Eight, 8),
        ];
        for (id, size, bytes) in sizes {
            assert_eq!(KeyId::new(id).size(), Some(size));
            assert_eq!(size.bytes(), bytes);
        }
        for id in [0x0000_0000, 0x6000_0000, 0x7000_0000] {
            assert_eq!(KeyId::new(id).size(), None);
        }
        // Bit 31 and the unused bits 27..24 and 15..12 do not change the size, group or item.
        let key = KeyId::new(0xAF11_F021);
        assert_eq!(key.size(), Some(ValueSize::One));
        assert_eq!((key.group(), key.item()), (0x11, 0x021));
    }

    // Source: 6.2 (each size code has a storage width) against the type list of 6.2 (L is
    // one bit, U1 I1 E1 X1 one byte, U2 I2 E2 X2 two, U4 I4 E4 X4 R4 four, U8 I8 X8 R8
    // eight). The table is the doc text, the check is every key of `keys`.
    #[test]
    fn every_key_has_size_bits_that_fit_its_kind() {
        assert_eq!(keys::ALL.len(), 41);
        for info in keys::ALL {
            assert_eq!(info.id.size(), Some(info.kind.size()), "{}", info.name);
        }
    }

    // Source: 6.2 (the entire 32-bit value is the unique Key ID).
    // The names and the Key IDs are all different.
    #[test]
    fn keys_are_unique() {
        for (i, a) in keys::ALL.iter().enumerate() {
            for b in &keys::ALL[i + 1..] {
                assert_ne!(a.id, b.id, "{} and {}", a.name, b.name);
                assert_ne!(a.name, b.name);
            }
        }
    }

    // Source of these five keys, for a comparison with UBX-22008968 R01 (page of the PDF
    // as printed in its footer "Page N of 305"):
    //   CFG-RATE-MEAS            0x30210001 U2  scale 0.001 s   6.9.18, page 261
    //   CFG-NAVSPG-DYNMODEL      0x20110021 E1                  6.9.14, page 256
    //   CFG-SIGNAL-GPS_ENA       0x1031001f L                   6.9.23, page 265
    //   CFG-USBOUTPROT-UBX       0x10780001 L                   6.9.39, page 274
    //   CFG-MSGOUT-UBX_NAV_PVT_USB 0x20910009 U1                6.9.11, page 250
    #[test]
    fn five_keys_as_in_the_document() {
        let table = [
            (keys::RATE_MEAS, "CFG-RATE-MEAS", 0x3021_0001, ValueKind::U2),
            (
                keys::NAVSPG_DYNMODEL,
                "CFG-NAVSPG-DYNMODEL",
                0x2011_0021,
                ValueKind::E1,
            ),
            (
                keys::SIGNAL_GPS_ENA,
                "CFG-SIGNAL-GPS_ENA",
                0x1031_001f,
                ValueKind::L,
            ),
            (
                keys::USBOUTPROT_UBX,
                "CFG-USBOUTPROT-UBX",
                0x1078_0001,
                ValueKind::L,
            ),
            (
                keys::MSGOUT_UBX_NAV_PVT_USB,
                "CFG-MSGOUT-UBX_NAV_PVT_USB",
                0x2091_0009,
                ValueKind::U1,
            ),
        ];
        for (info, name, id, kind) in table {
            assert_eq!((info.name, info.id.value(), info.kind), (name, id, kind));
        }
        assert_eq!(keys::RATE_MEAS.scale, Some(0.001));
        assert_eq!(keys::RATE_MEAS.unit, Some("s"));
        assert_eq!(keys::NAVSPG_INFIL_MINELEV.kind, ValueKind::I1);
        assert_eq!(keys::NAVSPG_INFIL_MINELEV.unit, Some("deg"));
    }

    // Source: the scale of CFG-RATE-MEAS is 0.001 and its type U2 (6.9.18). 0.3 s is 300:
    // 0.3 / 0.001 is 299.99999999999994 in floating point, so a cut instead of a round
    // gives 299.
    #[test]
    fn number_to_raw_with_a_scale() {
        let info = keys::RATE_MEAS;
        assert_eq!(info.raw_from_number(0.3).unwrap().bits(), 300);
        assert_eq!(info.raw_from_number(0.2).unwrap().bits(), 200);
        assert_eq!(info.raw_from_number(65.535).unwrap().bits(), 65_535);
        // Not a multiple of the scale, too large, negative, not finite.
        assert!(info.raw_from_number(0.0255).is_err());
        assert!(is_ubx_error(info.raw_from_number(65.536), 0x8a));
        assert!(info.raw_from_number(-0.001).is_err());
        assert!(info.raw_from_number(f64::NAN).is_err());
        assert!(info.raw_from_number(f64::INFINITY).is_err());
        let raw = raw(ValueSize::Two, 1000);
        assert!((info.to_number(raw).unwrap() - 1.0).abs() < 1e-12);
        assert!(info.to_number(self::raw(ValueSize::One, 1)).is_err());
    }

    // Source: CFG-NAVSPG-INFIL_MINELEV is I1 (6.9.14): -128 to 127, two's complement.
    // -5 is 0xfb. CFG-NAVSPG-INFIL_MINCNO is U1: 0 to 255.
    #[test]
    fn signed_and_unsigned_one_byte_numbers() {
        let elev = keys::NAVSPG_INFIL_MINELEV;
        assert_eq!(elev.raw_from_number(-5.0).unwrap().bits(), 0xfb);
        assert_eq!(elev.raw_from_number(10.0).unwrap().bits(), 10);
        assert_eq!(elev.raw_from_number(-128.0).unwrap().bits(), 0x80);
        assert_eq!(elev.raw_from_number(127.0).unwrap().bits(), 0x7f);
        assert!(elev.raw_from_number(-129.0).is_err());
        assert!(elev.raw_from_number(128.0).is_err());
        assert_eq!(elev.to_number(raw(ValueSize::One, 0xfb)).unwrap(), -5.0);
        assert_eq!(elev.to_number(raw(ValueSize::One, 0x7f)).unwrap(), 127.0);
        let cno = keys::NAVSPG_INFIL_MINCNO;
        assert_eq!(cno.raw_from_number(255.0).unwrap().bits(), 255);
        assert!(cno.raw_from_number(256.0).is_err());
        assert!(cno.raw_from_number(-1.0).is_err());
        assert_eq!(cno.to_number(raw(ValueSize::One, 0xfb)).unwrap(), 251.0);
    }

    // Source: 6.2 (I2: signed little-endian 16-bit, two's complement): raw 0x8000 is
    // -32768 and 0x7fff is 32767 (hand-written). A tie x.5 is refused in both signs (it
    // is not a multiple of the scale). 2^52 + 1 is exact in an `f64` (hand-written) and
    // must not change.
    #[test]
    fn i2_sign_extension_ties_and_wide_values() {
        let info = |kind| KeyInfo {
            name: "TEST",
            id: KeyId::new(0x3000_0001),
            kind,
            scale: None,
            unit: None,
        };
        let i2 = info(ValueKind::I2);
        assert_eq!(i2.to_number(raw(ValueSize::Two, 0x8000)).unwrap(), -32768.0);
        assert_eq!(i2.to_number(raw(ValueSize::Two, 0x7fff)).unwrap(), 32767.0);
        // A tie is not a multiple of the scale: refused in both signs, never a panic.
        assert!(i2.raw_from_number(2.5).is_err());
        assert!(i2.raw_from_number(-2.5).is_err());
        let u8 = info(ValueKind::U8);
        let odd = 4_503_599_627_370_497u64; // 2^52 + 1
        assert_eq!(u8.raw_from_number(odd as f64).unwrap().bits(), odd);
        let i8 = info(ValueKind::I8);
        assert_eq!(
            i8.raw_from_number(-(odd as f64)).unwrap().bits(),
            odd.wrapping_neg()
        );
        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert!(matches!(u8.raw_from_number(bad), Err(Error::Ubx { .. })));
        }
        assert!(matches!(u8.raw_from_number(1e300), Err(Error::Ubx { .. })));
    }

    // Source: 6.2 (I4, R4, R8 and the wide types are stored little-endian; R4 and R8 are
    // IEEE 754). Synthetic keys of the sizes that `keys` does not hold.
    #[test]
    fn four_and_eight_byte_numbers() {
        let info = |kind| KeyInfo {
            name: "TEST",
            id: KeyId::new(0x4000_0001),
            kind,
            scale: None,
            unit: None,
        };
        let i4 = info(ValueKind::I4);
        assert_eq!(i4.raw_from_number(-2.0).unwrap().bits(), 0xffff_fffe);
        assert_eq!(
            i4.to_number(raw(ValueSize::Four, 0xffff_fffe)).unwrap(),
            -2.0
        );
        assert!(i4.raw_from_number(2_147_483_648.0).is_err());
        assert!(i4.raw_from_number(-2_147_483_649.0).is_err());
        let r4 = info(ValueKind::R4);
        // 1.5 is 0x3fc00000 as an IEEE 754 single.
        assert_eq!(r4.raw_from_number(1.5).unwrap().bits(), 0x3fc0_0000);
        assert_eq!(
            r4.to_number(raw(ValueSize::Four, 0x3fc0_0000)).unwrap(),
            1.5
        );
        assert!(r4.raw_from_number(1e300).is_err());
        let r8 = info(ValueKind::R8);
        // 1.5 is 0x3ff8000000000000 as an IEEE 754 double.
        assert_eq!(
            r8.raw_from_number(1.5).unwrap().bits(),
            0x3ff8_0000_0000_0000
        );
        assert_eq!(
            r8.to_number(raw(ValueSize::Eight, 0x3ff8_0000_0000_0000))
                .unwrap(),
            1.5
        );
        let i8 = info(ValueKind::I8);
        assert_eq!(i8.raw_from_number(-1.0).unwrap().bits(), u64::MAX);
        assert_eq!(i8.to_number(raw(ValueSize::Eight, u64::MAX)).unwrap(), -1.0);
        let u8 = info(ValueKind::U8);
        assert!(u8.raw_from_number(TWO_POW_64).is_err());
        assert_eq!(u8.raw_from_number(4_294_967_296.0).unwrap().bits(), 1 << 32);
    }

    // Source: 6.2 (type L: a single-bit boolean, stored as U1).
    #[test]
    fn booleans() {
        let info = keys::SIGNAL_GPS_ENA;
        assert_eq!(info.raw_from_bool(true).unwrap(), raw(ValueSize::Bit, 1));
        assert_eq!(info.raw_from_bool(false).unwrap(), raw(ValueSize::Bit, 0));
        assert!(info.to_bool(raw(ValueSize::Bit, 1)).unwrap());
        assert!(!info.to_bool(raw(ValueSize::Bit, 0)).unwrap());
        // A bool for a key that is not L, and a number for an L key, are errors.
        assert!(keys::RATE_MEAS.raw_from_bool(true).is_err());
        assert!(keys::RATE_MEAS.to_bool(raw(ValueSize::Two, 1)).is_err());
        assert!(info.to_bool(raw(ValueSize::One, 1)).is_err());
        // An L key with a value of another size is refused for its own reason.
        let wrong_size = info.to_bool(raw(ValueSize::One, 1)).unwrap_err();
        assert!(wrong_size.to_string().contains("another size"));
        assert!(info.raw_from_number(1.0).is_err());
        assert!(info.to_number(raw(ValueSize::Bit, 1)).is_err());
    }

    // Source of the sequence tests: 3.5.1 (the receiver answers a CFG message with an
    // ACK-ACK or ACK-NAK), 3.9 (the ACK names class and id), 3.10.19 (CFG-RST is not
    // acknowledged), 6.9.23 (after the ACK of a CFG-SIGNAL write wait 0.5 s). The time is
    // a number of milliseconds since a fixed start.
    const TIMEOUT: Duration = Duration::from_millis(2000);

    fn ms(value: u64) -> Duration {
        Duration::from_millis(value)
    }

    fn ack(class: u8, id: u8) -> Frame {
        Frame::new(0x05, 0x01, vec![class, id]).unwrap()
    }

    fn nak(class: u8, id: u8) -> Frame {
        Frame::new(0x05, 0x00, vec![class, id]).unwrap()
    }

    fn rate_write() -> Frame {
        valset(RAM, &[(keys::RATE_MEAS.id, raw(ValueSize::Two, 200))]).unwrap()
    }

    fn signal_write(layers: Layers) -> Frame {
        let off = keys::SIGNAL_GPS_ENA.raw_from_bool(false).unwrap();
        valset(layers, &[(keys::SIGNAL_GPS_ENA.id, off)]).unwrap()
    }

    #[test]
    fn ack_gives_acked() {
        let mut waiter = AckWaiter::new(TIMEOUT);
        waiter.sent(&rate_write(), ms(100)).unwrap();
        assert!(!waiter.ready(ms(100)));
        assert_eq!(
            waiter.on_frame(&ack(0x06, 0x8a), ms(150)),
            Some(AckOutcome::Acked)
        );
        assert!(waiter.ready(ms(150)));
        // The wait is over: a second ACK is ignored, and there is no timeout later.
        assert_eq!(waiter.on_frame(&ack(0x06, 0x8a), ms(160)), None);
        assert_eq!(waiter.poll(ms(9000)), None);
    }

    #[test]
    fn nak_gives_rejected() {
        let mut waiter = AckWaiter::new(TIMEOUT);
        waiter.sent(&rate_write(), ms(0)).unwrap();
        assert_eq!(
            waiter.on_frame(&nak(0x06, 0x8a), ms(10)),
            Some(AckOutcome::Rejected)
        );
        assert!(waiter.ready(ms(10)));
    }

    // An ACK of another class or id is not the answer. The waiting message is VALSET
    // (0x06 0x8a); the others are VALGET (same class, other id), a CFG-RST ACK and a
    // class that is not CFG (0x0a 0x8a), as an ACK-ACK and as an ACK-NAK. Frames that are
    // not an ACK are ignored too.
    #[test]
    fn ack_of_another_message_is_ignored() {
        let mut waiter = AckWaiter::new(TIMEOUT);
        waiter.sent(&rate_write(), ms(0)).unwrap();
        for (class, id) in [(0x06, 0x8b), (0x06, 0x04), (0x0a, 0x8a), (0x8a, 0x06)] {
            assert_eq!(waiter.on_frame(&ack(class, id), ms(10)), None);
            assert_eq!(waiter.on_frame(&nak(class, id), ms(10)), None);
        }
        let other = Frame::new(0x06, 0x8b, vec![0x01, 0x00, 0x00, 0x00]).unwrap();
        assert_eq!(waiter.on_frame(&other, ms(10)), None);
        let short = Frame::new(0x05, 0x01, vec![0x06]).unwrap();
        assert_eq!(waiter.on_frame(&short, ms(10)), None);
        assert!(!waiter.ready(ms(10)));
        assert_eq!(
            waiter.on_frame(&ack(0x06, 0x8a), ms(20)),
            Some(AckOutcome::Acked)
        );
    }

    #[test]
    fn no_answer_after_the_timeout_and_not_before() {
        let mut waiter = AckWaiter::new(TIMEOUT);
        waiter.sent(&rate_write(), ms(1000)).unwrap();
        // Sent at 1000 ms, timeout 2000 ms: due at 3000 ms.
        assert_eq!(waiter.poll(ms(1000)), None);
        assert_eq!(waiter.poll(ms(2999)), None);
        assert!(!waiter.ready(ms(2999)));
        assert_eq!(waiter.poll(ms(3000)), Some(AckOutcome::NoAnswer));
        // Reported once; then the waiter is free.
        assert_eq!(waiter.poll(ms(3001)), None);
        assert!(waiter.ready(ms(3001)));
        // A late ACK is not an answer to anything now.
        assert_eq!(waiter.on_frame(&ack(0x06, 0x8a), ms(3002)), None);
    }

    #[test]
    fn sent_while_waiting_is_an_error() {
        let mut waiter = AckWaiter::new(TIMEOUT);
        waiter.sent(&rate_write(), ms(0)).unwrap();
        let again = waiter.sent(&rate_write(), ms(5));
        assert!(matches!(
            again,
            Err(Error::Ubx {
                class: 0x06,
                id: 0x8a,
                ..
            })
        ));
        // Even a CFG-RST is refused while the waiter holds a message.
        assert!(
            waiter
                .sent(&reset(HOT_START, ResetMode::Software), ms(5))
                .is_err()
        );
        // The first message still waits.
        assert_eq!(
            waiter.on_frame(&ack(0x06, 0x8a), ms(6)),
            Some(AckOutcome::Acked)
        );
        assert!(waiter.sent(&rate_write(), ms(7)).is_ok());
    }

    #[test]
    fn cfg_rst_and_other_classes_do_not_wait() {
        let mut waiter = AckWaiter::new(TIMEOUT);
        waiter
            .sent(&reset(COLD_START, ResetMode::SoftwareGnssOnly), ms(0))
            .unwrap();
        assert!(waiter.ready(ms(0)));
        assert_eq!(waiter.poll(ms(5000)), None);
        // A poll of UBX-MON-VER (class 0x0a) is not a CFG message.
        waiter.sent(&Frame::poll(0x0a, 0x04), ms(0)).unwrap();
        assert!(waiter.ready(ms(0)));
        // A VALGET poll is a CFG message and waits.
        let get = valget(Layer::Ram, 0, &[keys::RATE_MEAS.id]).unwrap();
        waiter.sent(&get, ms(0)).unwrap();
        assert!(!waiter.ready(ms(0)));
        assert_eq!(
            waiter.on_frame(&ack(0x06, 0x8b), ms(1)),
            Some(AckOutcome::Acked)
        );
    }

    #[test]
    fn signal_write_holds_for_half_a_second_after_the_ack() {
        let mut waiter = AckWaiter::new(TIMEOUT);
        waiter.sent(&signal_write(RAM), ms(100)).unwrap();
        // The ACK comes at 300 ms: hold until 800 ms.
        assert_eq!(
            waiter.on_frame(&ack(0x06, 0x8a), ms(300)),
            Some(AckOutcome::Acked)
        );
        assert!(!waiter.ready(ms(300)));
        assert!(!waiter.ready(ms(799)));
        assert!(waiter.ready(ms(800)));
        assert!(waiter.ready(ms(801)));
    }

    // The 0.5 s is counted from the ACK, not from the send: the send is 1500 ms before.
    #[test]
    fn signal_hold_starts_at_the_ack() {
        let mut waiter = AckWaiter::new(TIMEOUT);
        waiter.sent(&signal_write(ALL_LAYERS), ms(0)).unwrap();
        waiter.on_frame(&ack(0x06, 0x8a), ms(1500));
        assert!(!waiter.ready(ms(1999)));
        assert!(waiter.ready(ms(2000)));
    }

    // A NAK applies nothing, a write of another group needs no hold, and a message that
    // has a CFG-SIGNAL key behind a key of another group does hold.
    #[test]
    fn hold_only_after_an_ack_of_a_signal_write() {
        let mut waiter = AckWaiter::new(TIMEOUT);
        waiter.sent(&signal_write(RAM), ms(0)).unwrap();
        waiter.on_frame(&nak(0x06, 0x8a), ms(10));
        assert!(waiter.ready(ms(10)));

        waiter.sent(&rate_write(), ms(20)).unwrap();
        waiter.on_frame(&ack(0x06, 0x8a), ms(30));
        assert!(waiter.ready(ms(30)));

        let two = valset(
            RAM,
            &[
                (keys::RATE_MEAS.id, raw(ValueSize::Two, 200)),
                (keys::SIGNAL_GPS_ENA.id, raw(ValueSize::Bit, 1)),
            ],
        )
        .unwrap();
        waiter.sent(&two, ms(40)).unwrap();
        waiter.on_frame(&ack(0x06, 0x8a), ms(50));
        assert!(!waiter.ready(ms(549)));
        assert!(waiter.ready(ms(550)));
    }

    // A VALDEL or VALGET with a CFG-SIGNAL key changes no running signal setting.
    #[test]
    fn signal_key_in_delete_or_get_needs_no_hold() {
        let mut waiter = AckWaiter::new(TIMEOUT);
        let bbr = Layers {
            ram: false,
            bbr: true,
            flash: false,
        };
        let del = valdel(bbr, &[keys::SIGNAL_GPS_ENA.id]).unwrap();
        waiter.sent(&del, ms(0)).unwrap();
        waiter.on_frame(&ack(0x06, 0x8c), ms(10));
        assert!(waiter.ready(ms(10)));
        let get = valget(Layer::Ram, 0, &[keys::SIGNAL_GPS_ENA.id]).unwrap();
        waiter.sent(&get, ms(20)).unwrap();
        waiter.on_frame(&ack(0x06, 0x8b), ms(30));
        assert!(waiter.ready(ms(30)));
    }

    // Source: 3.2 (frame layout) and 3.4 (checksum) read by the `FrameReader` of
    // `frame.rs`.
    #[test]
    fn frame_bytes_survive_a_reader() {
        // The frames of this module are good frames for the reader of the module.
        let mut reader = super::super::FrameReader::new();
        reader.push(&rate_write().to_bytes());
        reader.push(&reset(WARM_START, ResetMode::Software).to_bytes());
        assert_eq!(reader.next_frame().unwrap(), rate_write());
        assert_eq!(reader.next_frame().unwrap().id(), 0x04);
        assert_eq!(reader.stats().bad_checksums, 0);
    }

    // Source of the key tests: UBX-22008968 R01, 6.9.28 Table 51 (page 267): CFG-TMODE-MODE
    // 0x20030001 E1; 6.9.8 Table 16 (page 232): CFG-ITFM-ENABLE 0x1041000d L.
    #[test]
    fn time_mode_and_jamming_monitor_keys() {
        assert_eq!(keys::TMODE_MODE.name, "CFG-TMODE-MODE");
        assert_eq!(keys::TMODE_MODE.id, KeyId::new(0x2003_0001));
        assert_eq!(keys::TMODE_MODE.kind, ValueKind::E1);
        assert_eq!(keys::ITFM_ENABLE.name, "CFG-ITFM-ENABLE");
        assert_eq!(keys::ITFM_ENABLE.id, KeyId::new(0x1041_000d));
        assert_eq!(keys::ITFM_ENABLE.kind, ValueKind::L);
        assert!(keys::ALL.contains(&keys::TMODE_MODE));
        assert!(keys::ALL.contains(&keys::ITFM_ENABLE));
    }

    // Source of the value names: the Constant and Value columns of Table 23 (DGNSSMODE,
    // 6.9.13, page 256), Table 25 (FIXMODE, 6.9.14, page 258), Table 27 (DYNMODEL,
    // 6.9.14, page 258) and Table 52 (TMODE-MODE, 6.9.28, page 268), written by hand.
    // The page is the number in the footer "Page N of 305", which is also the number of
    // the page in the PDF file.
    type ValueName = (u64, &'static str);

    #[test]
    fn value_names_of_the_four_keys() {
        let tables: [(KeyInfo, &[ValueName], u64); 4] = [
            (
                keys::NAVHPG_DGNSSMODE,
                &[(2, "RTK_FLOAT"), (3, "RTK_FIXED")],
                0,
            ),
            (
                keys::NAVSPG_FIXMODE,
                &[(1, "2DONLY"), (2, "3DONLY"), (3, "AUTO")],
                0,
            ),
            (
                keys::NAVSPG_DYNMODEL,
                &[
                    (0, "PORT"),
                    (2, "STAT"),
                    (3, "PED"),
                    (4, "AUTOMOT"),
                    (5, "SEA"),
                    (6, "AIR1"),
                    (7, "AIR2"),
                    (8, "AIR4"),
                    (9, "WRIST"),
                    (10, "BIKE"),
                    (11, "MOWER"),
                    (12, "ESCOOTER"),
                ],
                1,
            ),
            (
                keys::TMODE_MODE,
                &[(0, "DISABLED"), (1, "SURVEY_IN"), (2, "FIXED")],
                3,
            ),
        ];
        for (info, pairs, unlisted) in tables {
            assert_eq!(keys::value_names(info.id), pairs, "{}", info.name);
            for (value, name) in pairs {
                assert_eq!(
                    keys::value_name(info.id, *value),
                    Some(*name),
                    "{}",
                    info.name
                );
            }
            assert_eq!(keys::value_name(info.id, unlisted), None, "{}", info.name);
        }
        assert!(keys::value_names(keys::RATE_MEAS.id).is_empty());
        assert_eq!(keys::value_name(keys::RATE_MEAS.id, 0), None);
        assert_eq!(keys::value_name(keys::SIGNAL_GPS_ENA.id, 1), None);
    }

    // Source: 6.9.23 (page 265: the signal enable items are governed by their
    // constellation enable item) and Table 45 (page 265: the Key IDs), written by hand.
    #[test]
    fn constellation_of_each_signal_key() {
        let pairs: [(u32, u32); 12] = [
            (0x1031_0001, 0x1031_001f), // GPS_L1CA_ENA, GPS_ENA
            (0x1031_0003, 0x1031_001f), // GPS_L2C_ENA, GPS_ENA
            (0x1031_0005, 0x1031_0020), // SBAS_L1CA_ENA, SBAS_ENA
            (0x1031_0007, 0x1031_0021), // GAL_E1_ENA, GAL_ENA
            (0x1031_000a, 0x1031_0021), // GAL_E5B_ENA, GAL_ENA
            (0x1031_000d, 0x1031_0022), // BDS_B1_ENA, BDS_ENA
            (0x1031_000e, 0x1031_0022), // BDS_B2_ENA, BDS_ENA
            (0x1031_0012, 0x1031_0024), // QZSS_L1CA_ENA, QZSS_ENA
            (0x1031_0014, 0x1031_0024), // QZSS_L1S_ENA, QZSS_ENA
            (0x1031_0015, 0x1031_0024), // QZSS_L2C_ENA, QZSS_ENA
            (0x1031_0018, 0x1031_0025), // GLO_L1_ENA, GLO_ENA
            (0x1031_001a, 0x1031_0025), // GLO_L2_ENA, GLO_ENA
        ];
        for (signal, constellation) in pairs {
            assert_eq!(
                keys::constellation_enable(KeyId::new(signal)),
                Some(KeyId::new(constellation)),
                "{signal:#x}"
            );
        }
        for id in [
            0x1031_001f,
            0x1031_0020,
            0x1031_0021,
            0x1031_0022,
            0x1031_0024,
            0x1031_0025,
        ] {
            assert_eq!(keys::constellation_enable(KeyId::new(id)), None, "{id:#x}");
        }
        assert_eq!(keys::constellation_enable(keys::RATE_MEAS.id), None);
    }

    // Source of the poll tests: 3.10.25.2 (page 96; answer payload: version 1, layer U1,
    // position U2, then cfgData, 6.5), 3.9.1 (page 62, ACK-ACK) and 3.9.2 (page 63,
    // ACK-NAK) and the rule of the poll type. The answer holds
    // CFG-TMODE-MODE (0x20030001, E1) = `mode`; the polls ask for RAM at position 0
    // unless a test says otherwise, so that layer (byte) and position differ per case.
    fn answer(layer: u8, position: u16, mode: u8) -> Frame {
        let [low, high] = position.to_le_bytes();
        let payload = vec![0x01, layer, low, high, 0x01, 0x00, 0x03, 0x20, mode];
        Frame::new(0x06, 0x8b, payload).unwrap()
    }

    fn ram_poll() -> ValGetPoll {
        // Sent at 100 ms with the timeout of 2000 ms: the deadline is 2100 ms.
        ValGetPoll::new(Layer::Ram, 0, ms(100), TIMEOUT)
    }

    fn mode_answer(layer: Layer, position: u16, mode: u64) -> ValGet {
        ValGet {
            layer,
            position,
            items: vec![(keys::TMODE_MODE.id, raw(ValueSize::One, mode))],
        }
    }

    #[test]
    fn poll_answer_then_ack() {
        let mut poll = ram_poll();
        assert!(poll.on_frame(&answer(0, 0, 2)));
        assert_eq!(poll.result(ms(150)), None);
        poll.on_outcome(AckOutcome::Acked);
        assert_eq!(
            poll.result(ms(150)),
            Some(ValGetResult {
                answer: Some(mode_answer(Layer::Ram, 0, 2)),
                outcome: AckOutcome::Acked,
            })
        );
    }

    #[test]
    fn poll_ack_then_answer() {
        let mut poll = ram_poll();
        poll.on_outcome(AckOutcome::Acked);
        // The ACK came first: the poll stays open before the deadline.
        assert_eq!(poll.result(ms(150)), None);
        assert!(poll.on_frame(&answer(0, 0, 1)));
        assert_eq!(
            poll.result(ms(160)),
            Some(ValGetResult {
                answer: Some(mode_answer(Layer::Ram, 0, 1)),
                outcome: AckOutcome::Acked,
            })
        );
    }

    #[test]
    fn poll_nak_ends_the_poll() {
        let mut poll = ram_poll();
        poll.on_outcome(AckOutcome::Rejected);
        assert_eq!(
            poll.result(ms(120)),
            Some(ValGetResult {
                answer: None,
                outcome: AckOutcome::Rejected
            })
        );
    }

    #[test]
    fn poll_no_answer_with_and_without_an_answer() {
        let mut poll = ram_poll();
        assert!(poll.on_frame(&answer(0, 0, 2)));
        poll.on_outcome(AckOutcome::NoAnswer);
        assert_eq!(
            poll.result(ms(2100)),
            Some(ValGetResult {
                answer: Some(mode_answer(Layer::Ram, 0, 2)),
                outcome: AckOutcome::NoAnswer,
            })
        );
        let mut poll = ram_poll();
        assert_eq!(poll.result(ms(2100)), None);
        poll.on_outcome(AckOutcome::NoAnswer);
        assert_eq!(
            poll.result(ms(2100)),
            Some(ValGetResult {
                answer: None,
                outcome: AckOutcome::NoAnswer
            })
        );
    }

    #[test]
    fn poll_ignores_an_answer_of_another_layer_or_position() {
        let mut poll = ram_poll();
        assert!(!poll.on_frame(&answer(1, 0, 1))); // BBR, not RAM
        assert!(!poll.on_frame(&answer(0, 1, 2))); // position 1, not 0
        poll.on_outcome(AckOutcome::Acked);
        assert_eq!(poll.result(ms(2099)), None);
        // The poll with a position takes only that position.
        let mut poll = ValGetPoll::new(Layer::Flash, 7, ms(0), TIMEOUT);
        assert!(!poll.on_frame(&answer(0, 7, 1)));
        assert!(!poll.on_frame(&answer(2, 0, 1)));
        assert!(poll.on_frame(&answer(2, 7, 1)));
    }

    // The deadline rule: an ACK-ACK with no answer completes the poll at the deadline.
    #[test]
    fn poll_ack_without_answer_ends_at_the_deadline() {
        let mut poll = ram_poll();
        poll.on_outcome(AckOutcome::Acked);
        assert_eq!(poll.result(ms(2099)), None);
        let want = ValGetResult {
            answer: None,
            outcome: AckOutcome::Acked,
        };
        assert_eq!(poll.result(ms(2100)), Some(want.clone()));
        assert_eq!(poll.result(ms(2101)), Some(want));
    }

    #[test]
    fn poll_ignores_other_frames_and_a_second_answer() {
        let mut poll = ram_poll();
        // The poll itself (version 0), a payload that ends inside the value (CFG-RATE-MEAS,
        // 0x30210001, has 2 bytes and 1 follows), a frame of another id and an ACK are not
        // answers.
        let own = valget(Layer::Ram, 0, &[keys::TMODE_MODE.id]).unwrap();
        assert!(!poll.on_frame(&own));
        let cut = Frame::new(
            0x06,
            0x8b,
            vec![0x01, 0x00, 0x00, 0x00, 0x01, 0x00, 0x21, 0x30, 0xc8],
        )
        .unwrap();
        assert!(!poll.on_frame(&cut));
        assert!(!poll.on_frame(&ack(0x06, 0x8b)));
        assert!(!poll.on_frame(&Frame::new(0x06, 0x8a, vec![0x01, 0x00, 0x00, 0x00]).unwrap()));
        assert!(poll.on_frame(&answer(0, 0, 1)));
        assert!(!poll.on_frame(&answer(0, 0, 2)));
        poll.on_outcome(AckOutcome::Acked);
        assert_eq!(
            poll.result(ms(200)).and_then(|result| result.answer),
            Some(mode_answer(Layer::Ram, 0, 1))
        );
    }
}
