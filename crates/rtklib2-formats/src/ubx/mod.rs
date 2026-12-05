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
