//! UBX, the binary protocol of u-blox receivers.
//!
//! The standard is "u-blox F9 HPG 1.32 Interface Description", UBX-22008968 R01
//! (interface version 27.31). Section numbers in this module are sections of that
//! document.
//!
//! This module is the one owner of the UBX frame:
//!
//! - [`Frame`] builds a frame (`to_bytes`), builds a poll frame and gives the class,
//!   the id and the payload (3.2, 3.5.2);
//! - [`checksum`] is the 8-bit Fletcher checksum (3.4);
//! - [`FrameReader`] cuts frames out of a byte stream that can also hold NMEA and
//!   RTCM 3 data (the USB port of a ZED-F9P mixes them);
//! - [`ids`] maps `gnssId`, `svId` and `sigId` to a system, a satellite and a code
//!   (1.5.2 to 1.5.4);
//! - [`ack`] decodes UBX-ACK-ACK and UBX-ACK-NAK (3.9).
//!
//! The decoders take byte slices and use only `core` and `alloc` items. The message
//! decoders live in the modules `nav`, `nav_sat`, `mon`, `cfg`, `rawx` and `sfrbx`;
//! each module documents the messages that it decodes.
//!
//! ```
//! use rtklib2_formats::ubx::{Frame, FrameReader};
//!
//! // The poll of UBX-MON-VER, as the receiver accepts it.
//! let bytes = Frame::poll(0x0a, 0x04).to_bytes();
//! assert_eq!(bytes, [0xb5, 0x62, 0x0a, 0x04, 0x00, 0x00, 0x0e, 0x34]);
//!
//! let mut reader = FrameReader::new();
//! reader.push(b"$GNGGA,junk\r\n");
//! reader.push(&bytes);
//! let frame = reader.next_frame().unwrap();
//! assert_eq!((frame.class(), frame.id()), (0x0a, 0x04));
//! assert_eq!(reader.stats().skipped_bytes, 13);
//! ```

mod frame;

pub mod ack;
pub mod cfg;
pub mod ids;
pub mod mon;
pub mod nav;
pub mod nav_sat;
pub mod rawx;
pub mod sfrbx;

pub use frame::{FRAME_OVERHEAD, Frame, FrameReader, MAX_PAYLOAD, Message, ReaderStats, checksum};

/// The name of a UBX message that this library decodes, for example `NAV-PVT`.
///
/// The name is [`Message::NAME`] of the type with this class and id. Returns `None`
/// for a message that the library does not decode.
pub fn message_name(class: u8, id: u8) -> Option<&'static str> {
    use ack::{AckAck, AckNak};
    use cfg::ValGet;
    use mon::{MonRf, MonVer};
    use nav::{NavDop, NavHpPosLlh, NavPvt};
    use nav_sat::{NavSat, NavSig};
    use rawx::Rawx;
    use sfrbx::Sfrbx;

    // One row per library type with `impl Message`. A task that adds such a type adds
    // its row here and its triple to the test `names_of_decoded_messages`.
    let names: &[(u8, u8, &str)] = &[
        (AckAck::CLASS, AckAck::ID, AckAck::NAME),
        (AckNak::CLASS, AckNak::ID, AckNak::NAME),
        (ValGet::CLASS, ValGet::ID, ValGet::NAME),
        (MonVer::CLASS, MonVer::ID, MonVer::NAME),
        (MonRf::CLASS, MonRf::ID, MonRf::NAME),
        (NavPvt::CLASS, NavPvt::ID, NavPvt::NAME),
        (NavHpPosLlh::CLASS, NavHpPosLlh::ID, NavHpPosLlh::NAME),
        (NavDop::CLASS, NavDop::ID, NavDop::NAME),
        (NavSat::CLASS, NavSat::ID, NavSat::NAME),
        (NavSig::CLASS, NavSig::ID, NavSig::NAME),
        (Rawx::CLASS, Rawx::ID, Rawx::NAME),
        (Sfrbx::CLASS, Sfrbx::ID, Sfrbx::NAME),
    ];
    names
        .iter()
        .find(|(c, i, _)| (*c, *i) == (class, id))
        .map(|(_, _, name)| *name)
}

#[cfg(test)]
mod tests {
    use super::message_name;

    // Source of the triples: UBX-22008968 R01, section titles with class and id:
    // ACK-ACK 05 01 (3.9.1), ACK-NAK 05 00 (3.9.2), CFG-VALGET 06 8b (3.10.25),
    // MON-RF 0a 38 (3.14.9), MON-VER 0a 04 (3.14.15), NAV-DOP 01 04 (3.15.3),
    // NAV-HPPOSLLH 01 14 (3.15.7), NAV-PVT 01 07 (3.15.13), NAV-SAT 01 35 (3.15.16),
    // NAV-SIG 01 43 (3.15.18), RXM-RAWX 02 15 (3.17.6), RXM-SFRBX 02 13 (3.17.9).
    #[test]
    fn names_of_decoded_messages() {
        let expected: [(u8, u8, &str); 12] = [
            (0x05, 0x01, "ACK-ACK"),
            (0x05, 0x00, "ACK-NAK"),
            (0x06, 0x8b, "CFG-VALGET"),
            (0x0a, 0x38, "MON-RF"),
            (0x0a, 0x04, "MON-VER"),
            (0x01, 0x04, "NAV-DOP"),
            (0x01, 0x14, "NAV-HPPOSLLH"),
            (0x01, 0x07, "NAV-PVT"),
            (0x01, 0x35, "NAV-SAT"),
            (0x01, 0x43, "NAV-SIG"),
            (0x02, 0x15, "RXM-RAWX"),
            (0x02, 0x13, "RXM-SFRBX"),
        ];
        for (class, id, name) in expected {
            assert_eq!(message_name(class, id), Some(name));
        }
    }

    // UBX-MON-HW (0x0a 0x09, 3.14.3 in the document) is not decoded by the library.
    #[test]
    fn no_name_for_undecoded_messages() {
        assert_eq!(message_name(0x0a, 0x09), None);
        assert_eq!(message_name(0xff, 0xff), None);
        // UBX-CFG-VALSET (0x06 0x8a, 3.10.26) is only encoded, not decoded.
        assert_eq!(message_name(0x06, 0x8a), None);
    }
}
