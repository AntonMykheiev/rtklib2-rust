// Derived from RTKLIB-EX (commit 62d4677), Copyright (c) 2007-2020, T. Takasu. BSD 2-Clause license, see LICENSE.

//! The UBX frame: build, checksum, split a byte stream into frames, read and write
//! payload fields.
//!
//! The frame layout is section 3.2 of UBX-22008968 R01: the bytes 0xb5 0x62, the class
//! (U1), the id (U1), the payload length (U2, little-endian, payload only), the payload,
//! and the two checksum bytes CK_A and CK_B.

use crate::Error;

/// First sync byte of a frame (3.2).
const SYNC1: u8 = 0xb5;

/// Second sync byte of a frame (3.2).
const SYNC2: u8 = 0x62;

/// Length of the two sync bytes (3.2).
const SYNC_LEN: usize = 2;

/// Byte offset of the second sync byte in a frame (3.2).
const SYNC2_AT: usize = 1;

/// Byte offset of the class in a frame (3.2).
const CLASS_AT: usize = 2;

/// Byte offset of the id in a frame (3.2).
const ID_AT: usize = 3;

/// Byte offset of the U2 payload length in a frame (3.2).
const LENGTH_AT: usize = 4;

/// Length of the header: two sync bytes, class, id and the U2 length (3.2).
const HEADER_LEN: usize = 6;

/// Length of the checksum: CK_A and CK_B (3.4).
const CHECKSUM_LEN: usize = 2;

/// Number of bytes of a frame that are not payload: header and checksum (3.2).
pub const FRAME_OVERHEAD: usize = HEADER_LEN + CHECKSUM_LEN;

/// Longest size of a whole frame that the C reader accepts. C: `MAXRAWLEN`,
/// `src/rtklib.h:289`, used as the limit in `input_ubx`, `src/rcv/ublox.c:1436`.
const MAX_FRAME_LEN: usize = 16384;

/// Largest payload of a frame that this module builds or reads: the C limit
/// `MAXRAWLEN` (16384, `src/rtklib.h:289`) minus the 8 bytes of the frame
/// ([`FRAME_OVERHEAD`]). The value is not tested against a receiver.
pub const MAX_PAYLOAD: usize = MAX_FRAME_LEN - FRAME_OVERHEAD;

/// The 8-bit Fletcher checksum (3.4) of `data`.
///
/// `data` is the frame from the class byte to the end of the payload: the sync bytes
/// and the checksum bytes are not part of it. The result is `[CK_A, CK_B]`. C:
/// `checksum`, `src/rcv/ublox.c:142`.
///
/// ```
/// use rtklib2_formats::ubx::checksum;
///
/// // UBX-MON-VER poll: class 0x0a, id 0x04, length 0.
/// assert_eq!(checksum(&[0x0a, 0x04, 0x00, 0x00]), [0x0e, 0x34]);
/// ```
pub fn checksum(data: &[u8]) -> [u8; 2] {
    let mut ck_a: u8 = 0;
    let mut ck_b: u8 = 0;
    for &byte in data {
        ck_a = ck_a.wrapping_add(byte);
        ck_b = ck_b.wrapping_add(ck_a);
    }
    [ck_a, ck_b]
}

/// A UBX message that can be read from the payload of a [`Frame`].
pub trait Message: Sized {
    /// Message class (3.2).
    const CLASS: u8;
    /// Message id (3.2).
    const ID: u8;
    /// Reads the message from the payload of a frame of this class and id.
    ///
    /// Returns [`Error::Ubx`] when the payload has the wrong size or a field is not
    /// valid.
    fn from_payload(payload: &[u8]) -> Result<Self, Error>;
}

/// One UBX frame: a class, an id and a payload. The sync bytes, the length and the
/// checksum are made by [`to_bytes`](Frame::to_bytes).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Frame {
    class: u8,
    id: u8,
    payload: Vec<u8>,
}

impl Frame {
    /// Makes a frame. Returns [`Error::Ubx`] when the payload is longer than
    /// [`MAX_PAYLOAD`].
    pub fn new(class: u8, id: u8, payload: Vec<u8>) -> Result<Frame, Error> {
        if payload.len() > MAX_PAYLOAD {
            return Err(Error::Ubx {
                class,
                id,
                reason: "payload is too long",
            });
        }
        Ok(Frame { class, id, payload })
    }

    /// Makes a poll frame: the message with an empty payload (3.5.2).
    pub fn poll(class: u8, id: u8) -> Frame {
        Frame {
            class,
            id,
            payload: Vec::new(),
        }
    }

    /// The message class.
    pub fn class(&self) -> u8 {
        self.class
    }

    /// The message id.
    pub fn id(&self) -> u8 {
        self.id
    }

    /// The payload.
    pub fn payload(&self) -> &[u8] {
        &self.payload
    }

    /// The bytes of the frame: sync bytes, class, id, length, payload and checksum
    /// (3.2).
    pub fn to_bytes(&self) -> Vec<u8> {
        let mut bytes = Vec::with_capacity(FRAME_OVERHEAD + self.payload.len());
        bytes.extend_from_slice(&[SYNC1, SYNC2, self.class, self.id]);
        // `new` keeps the payload within `MAX_PAYLOAD`, so the length fits in U2.
        let length = u16::try_from(self.payload.len()).unwrap_or(u16::MAX);
        bytes.extend_from_slice(&length.to_le_bytes());
        bytes.extend_from_slice(&self.payload);
        let ck = checksum(&bytes[CLASS_AT..]);
        bytes.extend_from_slice(&ck);
        bytes
    }

    /// Reads the message `M` from the frame.
    ///
    /// Returns `None` when the class or the id of the frame is not the one of `M`,
    /// and the result of [`Message::from_payload`] otherwise.
    pub fn decode<M: Message>(&self) -> Option<Result<M, Error>> {
        if self.class == M::CLASS && self.id == M::ID {
            Some(M::from_payload(&self.payload))
        } else {
            None
        }
    }
}

/// Counters of a [`FrameReader`].
///
/// The sum of `skipped_bytes`, the bytes of the returned frames and the bytes that
/// the reader still holds is the number of bytes that were pushed.
#[non_exhaustive]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ReaderStats {
    /// Frames with a good checksum that were returned.
    pub frames: u64,
    /// Frames that were dropped because the checksum was wrong.
    pub bad_checksums: u64,
    /// False starts (0xb5 0x62) with a length above [`MAX_PAYLOAD`].
    pub too_long: u64,
    /// Bytes that are not part of a returned frame: NMEA lines, RTCM 3 frames, other
    /// data, and the bytes of the false starts.
    pub skipped_bytes: u64,
}

/// Cuts UBX frames out of a byte stream.
///
/// Push bytes in pieces of any size with [`push`](FrameReader::push) and take frames
/// with [`next_frame`](FrameReader::next_frame) until it gives `None`. The result does
/// not depend on how the stream is split into pieces. The stream can hold other data
/// (NMEA lines, RTCM 3 frames): the reader skips it and counts the bytes. No input is
/// an error and no input makes a panic.
///
/// A frame starts at 0xb5 0x62. After a length above [`MAX_PAYLOAD`] or a wrong
/// checksum the reader searches again from the byte after the 0xb5. The C reader
/// drops the 6 header bytes after a length error (`input_ubx`, `src/rcv/ublox.c:1447-1451`,
/// then `sync_ubx`, 1397-1401, needs a new 0xb5 0x62) and the whole frame after a
/// checksum error (`decode_ubx`, `src/rcv/ublox.c:1374-1377`). This is a deliberate
/// difference: a good frame inside the bytes of a false start is not lost.
///
/// A false start with a length that is not above [`MAX_PAYLOAD`] holds the reader
/// until that many bytes have come, as in C.
///
/// The reader drops the bytes that it has used.
#[derive(Clone, Debug, Default)]
pub struct FrameReader {
    buf: Vec<u8>,
    /// Index of the first byte of `buf` that is not used yet.
    start: usize,
    stats: ReaderStats,
}

impl FrameReader {
    /// Makes a reader with no data.
    pub fn new() -> FrameReader {
        FrameReader::default()
    }

    /// Adds bytes of the stream. An empty slice is allowed.
    pub fn push(&mut self, bytes: &[u8]) {
        if self.start > 0 {
            self.buf.drain(..self.start);
            self.start = 0;
        }
        self.buf.extend_from_slice(bytes);
    }

    /// The next frame with a good checksum, or `None` when the bytes pushed so far
    /// hold no complete frame.
    pub fn next_frame(&mut self) -> Option<Frame> {
        loop {
            let pending = &self.buf[self.start..];
            let Some(offset) = pending.iter().position(|&b| b == SYNC1) else {
                let all = pending.len();
                self.skip(all);
                return None;
            };
            self.skip(offset);
            let pending = &self.buf[self.start..];
            if pending.len() < SYNC_LEN {
                return None;
            }
            if pending[SYNC2_AT] != SYNC2 {
                self.skip(1);
                continue;
            }
            if pending.len() < HEADER_LEN {
                return None;
            }
            let length = usize::from(u16::from_le_bytes([
                pending[LENGTH_AT],
                pending[LENGTH_AT + 1],
            ]));
            if length > MAX_PAYLOAD {
                self.stats.too_long += 1;
                self.skip(1);
                continue;
            }
            let total = FRAME_OVERHEAD + length;
            if pending.len() < total {
                return None;
            }
            let ck_at = total - CHECKSUM_LEN;
            if checksum(&pending[CLASS_AT..ck_at]) != pending[ck_at..total] {
                self.stats.bad_checksums += 1;
                self.skip(1);
                continue;
            }
            let frame = Frame {
                class: pending[CLASS_AT],
                id: pending[ID_AT],
                payload: pending[HEADER_LEN..ck_at].to_vec(),
            };
            self.start += total;
            self.stats.frames += 1;
            return Some(frame);
        }
    }

    /// The counters of the reader.
    pub fn stats(&self) -> ReaderStats {
        self.stats
    }

    /// Drops `count` bytes that are not part of a frame.
    fn skip(&mut self, count: usize) {
        self.start += count;
        self.stats.skipped_bytes += count as u64;
    }
}

/// Reader of the fields of a payload. All offsets are byte offsets in the payload, as
/// in the "Byte offset" column of the message tables (3.3). Every method checks the
/// size and gives [`Error::Ubx`] when the field is outside the payload.
///
/// X fields (bit fields) are read as unsigned integers of the same size.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Fields<'a> {
    class: u8,
    id: u8,
    data: &'a [u8],
}

// Some methods are used only by the tasks of the later UBX messages (see `ubx/mod.rs`).
// `allow`, not `expect`, to match the `allow` on the struct `PayloadWriter` (for that
// struct the lint differs between Rust 1.89 and stable, CI run 47534946401), and an
// unfulfilled `expect` is an error with `-D warnings`. The attribute is under
// `cfg_attr(not(test), ...)`: the test build has no `allow`, so a test must use every
// helper.
#[cfg_attr(
    not(test),
    allow(dead_code, reason = "used by the later UBX message tasks")
)]
impl<'a> Fields<'a> {
    /// Reader of the payload of message `class`, `id`.
    pub(crate) fn new(class: u8, id: u8, data: &'a [u8]) -> Fields<'a> {
        Fields { class, id, data }
    }

    /// The payload size.
    pub(crate) fn len(&self) -> usize {
        self.data.len()
    }

    /// An error of this message with a reason.
    pub(crate) fn error(&self, reason: &'static str) -> Error {
        Error::Ubx {
            class: self.class,
            id: self.id,
            reason,
        }
    }

    /// Requires a payload of exactly `size` bytes.
    pub(crate) fn expect_len(&self, size: usize) -> Result<(), Error> {
        if self.data.len() == size {
            Ok(())
        } else {
            Err(self.error("wrong payload size"))
        }
    }

    /// Requires a payload of at least `size` bytes.
    pub(crate) fn expect_min_len(&self, size: usize) -> Result<(), Error> {
        if self.data.len() >= size {
            Ok(())
        } else {
            Err(self.error("payload is too short"))
        }
    }

    /// `len` bytes at `offset`.
    pub(crate) fn bytes(&self, offset: usize, len: usize) -> Result<&'a [u8], Error> {
        offset
            .checked_add(len)
            .and_then(|end| self.data.get(offset..end))
            .ok_or_else(|| self.error("field is outside the payload"))
    }

    fn array<const N: usize>(&self, offset: usize) -> Result<[u8; N], Error> {
        let mut out = [0u8; N];
        out.copy_from_slice(self.bytes(offset, N)?);
        Ok(out)
    }

    /// U1.
    pub(crate) fn u1(&self, offset: usize) -> Result<u8, Error> {
        Ok(self.array::<1>(offset)?[0])
    }

    /// I1.
    pub(crate) fn i1(&self, offset: usize) -> Result<i8, Error> {
        Ok(i8::from_le_bytes(self.array(offset)?))
    }

    /// U2.
    pub(crate) fn u2(&self, offset: usize) -> Result<u16, Error> {
        Ok(u16::from_le_bytes(self.array(offset)?))
    }

    /// I2.
    pub(crate) fn i2(&self, offset: usize) -> Result<i16, Error> {
        Ok(i16::from_le_bytes(self.array(offset)?))
    }

    /// U4.
    pub(crate) fn u4(&self, offset: usize) -> Result<u32, Error> {
        Ok(u32::from_le_bytes(self.array(offset)?))
    }

    /// I4.
    pub(crate) fn i4(&self, offset: usize) -> Result<i32, Error> {
        Ok(i32::from_le_bytes(self.array(offset)?))
    }

    /// U8.
    pub(crate) fn u8(&self, offset: usize) -> Result<u64, Error> {
        Ok(u64::from_le_bytes(self.array(offset)?))
    }

    /// R4 (IEEE 754 single).
    pub(crate) fn r4(&self, offset: usize) -> Result<f32, Error> {
        Ok(f32::from_le_bytes(self.array(offset)?))
    }

    /// R8 (IEEE 754 double).
    pub(crate) fn r8(&self, offset: usize) -> Result<f64, Error> {
        Ok(f64::from_le_bytes(self.array(offset)?))
    }

    /// X1 (bit field of 1 byte).
    pub(crate) fn x1(&self, offset: usize) -> Result<u8, Error> {
        self.u1(offset)
    }

    /// X2 (bit field of 2 bytes).
    pub(crate) fn x2(&self, offset: usize) -> Result<u16, Error> {
        self.u2(offset)
    }

    /// X4 (bit field of 4 bytes).
    pub(crate) fn x4(&self, offset: usize) -> Result<u32, Error> {
        self.u4(offset)
    }
}

/// Writer of a payload: little-endian fields one after the other (3.3).
// `allow`, not `expect`: this lint fires on stable 1.100 but not on Rust 1.89 (CI run
// 47534946401), and an unfulfilled `expect` is an error with `-D warnings`.
#[cfg_attr(
    not(test),
    allow(dead_code, reason = "used by the later UBX message tasks")
)]
#[derive(Clone, Debug, Default)]
pub(crate) struct PayloadWriter {
    data: Vec<u8>,
}

// `allow`, not `expect`, to match the `allow` on the struct `PayloadWriter` above, and an
// unfulfilled `expect` is an error with `-D warnings`. The attribute is under
// `cfg_attr(not(test), ...)`: the test build has no `allow`, so a test must use every
// helper.
#[cfg_attr(
    not(test),
    allow(dead_code, reason = "used by the later UBX message tasks")
)]
impl PayloadWriter {
    /// A writer with no bytes.
    pub(crate) fn new() -> PayloadWriter {
        PayloadWriter::default()
    }

    /// U1 or X1.
    pub(crate) fn put_u1(&mut self, value: u8) -> &mut Self {
        self.data.push(value);
        self
    }

    /// I1.
    pub(crate) fn put_i1(&mut self, value: i8) -> &mut Self {
        self.put_bytes(&value.to_le_bytes())
    }

    /// U2 or X2.
    pub(crate) fn put_u2(&mut self, value: u16) -> &mut Self {
        self.put_bytes(&value.to_le_bytes())
    }

    /// I2.
    pub(crate) fn put_i2(&mut self, value: i16) -> &mut Self {
        self.put_bytes(&value.to_le_bytes())
    }

    /// U4 or X4.
    pub(crate) fn put_u4(&mut self, value: u32) -> &mut Self {
        self.put_bytes(&value.to_le_bytes())
    }

    /// I4.
    pub(crate) fn put_i4(&mut self, value: i32) -> &mut Self {
        self.put_bytes(&value.to_le_bytes())
    }

    /// U8.
    pub(crate) fn put_u8(&mut self, value: u64) -> &mut Self {
        self.put_bytes(&value.to_le_bytes())
    }

    /// R4.
    pub(crate) fn put_r4(&mut self, value: f32) -> &mut Self {
        self.put_bytes(&value.to_le_bytes())
    }

    /// R8.
    pub(crate) fn put_r8(&mut self, value: f64) -> &mut Self {
        self.put_bytes(&value.to_le_bytes())
    }

    /// A byte array.
    pub(crate) fn put_bytes(&mut self, bytes: &[u8]) -> &mut Self {
        self.data.extend_from_slice(bytes);
        self
    }

    /// The payload written so far.
    pub(crate) fn finish(self) -> Vec<u8> {
        self.data
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// UBX-22008968 R01, 3.4: CK_A = CK_A + byte, CK_B = CK_B + CK_A, both U1.
    /// The UBX-MON-VER poll `0A 04 00 00` (class 0x0a, id 0x04, length 0):
    ///   0A: A=0x0A B=0x0A   04: A=0x0E B=0x18   00: A=0x0E B=0x26   00: A=0x0E B=0x34
    /// so `0E 34`. The receiver answered this frame on 2026-12-05.
    #[test]
    fn checksum_of_the_mon_ver_poll() {
        assert_eq!(checksum(&[0x0a, 0x04, 0x00, 0x00]), [0x0e, 0x34]);
    }

    /// UBX-22008968 R01, 3.4 and 3.9.1: ACK-ACK of CFG-VALSET is `05 01 02 00 06 8A`
    /// (class 5, id 1, length 2, clsID 0x06, msgID 0x8a). By hand, in decimal:
    ///   05: A=5   B=5     01: A=6   B=11    02: A=8   B=19
    ///   00: A=8   B=27    06: A=14  B=41    8A (138): A=152 B=193
    /// 152 = 0x98 and 193 = 0xC1, so `98 C1`.
    #[test]
    fn checksum_of_ack_ack_of_cfg_valset() {
        assert_eq!(
            checksum(&[0x05, 0x01, 0x02, 0x00, 0x06, 0x8a]),
            [0x98, 0xc1]
        );
    }

    /// Both sums wrap at 256 (3.4: "only 8-bit"). 0xFF bytes: after the first A=0xFF,
    /// B=0xFF; after the second A=0xFE (510 mod 256), B=0xFD (255+254=509 mod 256).
    #[test]
    fn checksum_wraps_at_8_bits() {
        assert_eq!(checksum(&[0xff, 0xff]), [0xfe, 0xfd]);
        assert_eq!(checksum(&[]), [0, 0]);
    }

    /// The 8 known bytes of the MON-VER poll (3.2 layout, 3.5.2 poll).
    #[test]
    fn poll_frame_bytes() {
        let frame = Frame::poll(0x0a, 0x04);
        assert_eq!(
            frame.to_bytes(),
            [0xb5, 0x62, 0x0a, 0x04, 0x00, 0x00, 0x0e, 0x34]
        );
        assert!(frame.payload().is_empty());
    }

    /// 3.2: the length is U2 little-endian. An ACK-ACK frame of CFG-VALSET.
    #[test]
    fn frame_with_payload_bytes() {
        let frame = Frame::new(0x05, 0x01, vec![0x06, 0x8a]).unwrap();
        assert_eq!(
            frame.to_bytes(),
            [0xb5, 0x62, 0x05, 0x01, 0x02, 0x00, 0x06, 0x8a, 0x98, 0xc1]
        );
        let long = Frame::new(1, 2, vec![0; 0x0102]).unwrap().to_bytes();
        assert_eq!(&long[4..6], &[0x02, 0x01]);
        assert_eq!(long.len(), 0x0102 + FRAME_OVERHEAD);
    }

    // Source: 3.2 frame layout and the limit `MAX_PAYLOAD` (C `MAXRAWLEN`, `rtklib.h:289`, minus 8).
    #[test]
    fn new_checks_the_payload_size() {
        assert!(Frame::new(1, 2, vec![0; MAX_PAYLOAD]).is_ok());
        assert_eq!(
            Frame::new(1, 2, vec![0; MAX_PAYLOAD + 1])
                .unwrap_err()
                .to_string(),
            "UBX message 0x01 0x02: payload is too long"
        );
    }

    // Source: C `MAXRAWLEN` 16384 (`src/rtklib.h:289`) minus the 8 frame bytes of 3.2.
    #[test]
    fn max_payload_is_the_c_limit_minus_the_frame() {
        assert_eq!(MAX_PAYLOAD, 16384 - 8);
    }

    struct Probe(Vec<u8>);

    impl Message for Probe {
        const CLASS: u8 = 0x01;
        const ID: u8 = 0x02;
        fn from_payload(payload: &[u8]) -> Result<Probe, Error> {
            Ok(Probe(payload.to_vec()))
        }
    }

    // Source: ticket decision 2 (`decode` gives `None` when class or id differ).
    #[test]
    fn decode_checks_class_and_id() {
        let frame = Frame::new(1, 2, vec![7]).unwrap();
        assert_eq!(frame.decode::<Probe>().unwrap().unwrap().0, [7]);
        assert!(
            Frame::new(1, 3, vec![])
                .unwrap()
                .decode::<Probe>()
                .is_none()
        );
        assert!(
            Frame::new(2, 2, vec![])
                .unwrap()
                .decode::<Probe>()
                .is_none()
        );
    }

    fn stream_frames(reader: &mut FrameReader) -> Vec<Frame> {
        let mut frames = Vec::new();
        while let Some(frame) = reader.next_frame() {
            frames.push(frame);
        }
        frames
    }

    fn two_frames() -> (Frame, Frame, Vec<u8>) {
        let a = Frame::new(0x01, 0x07, vec![1, 2, 3, 4, 5]).unwrap();
        let b = Frame::poll(0x0a, 0x04);
        let mut bytes = a.to_bytes();
        bytes.extend(b.to_bytes());
        (a, b, bytes)
    }

    // Source: ticket decision 4 and acceptance 3 (the result does not depend on the split).
    #[test]
    fn two_frames_one_byte_at_a_time() {
        let (a, b, bytes) = two_frames();
        let mut reader = FrameReader::new();
        let mut frames = Vec::new();
        for byte in &bytes {
            reader.push(&[*byte]);
            frames.extend(stream_frames(&mut reader));
        }
        assert_eq!(frames, [a, b]);
        let stats = reader.stats();
        assert_eq!((stats.frames, stats.skipped_bytes), (2, 0));
        assert_eq!(reader.buf.len() - reader.start, 0);
    }

    // Source: ticket decision 4 and acceptance 3 (every split gives the same frames).
    #[test]
    fn two_frames_in_every_split() {
        let (a, b, bytes) = two_frames();
        for first in 0..=bytes.len() {
            for second in first..=bytes.len() {
                let mut reader = FrameReader::new();
                let mut frames = Vec::new();
                for part in [&bytes[..first], &bytes[first..second], &bytes[second..]] {
                    reader.push(part);
                    frames.extend(stream_frames(&mut reader));
                }
                assert_eq!(frames, [a.clone(), b.clone()], "split {first} {second}");
                assert_eq!(reader.stats().frames, 2);
                assert_eq!(reader.stats().skipped_bytes, 0);
            }
        }
    }

    const NMEA_LINE: &[u8] = b"$GNGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M*47\r\n";

    /// Bytes of the shape of an RTCM 3 frame: 0xD3, 6 bits reserved and a 10-bit
    /// length (here 9), then 9 bytes of payload and 3 bytes of CRC, so 15 bytes in all.
    /// The reader does not read RTCM 3. The bytes hold a lone 0xb5 (index 3, followed by
    /// 0x3e) and a false start `b5 62 01 02 ff ff` (indexes 6 to 11, length 0xffff above
    /// the limit). By hand: no byte is part of a frame, so all 15 bytes are skipped, and
    /// the false start counts `too_long` once; the lone 0xb5 counts nothing but its own
    /// byte.
    const RTCM_SHAPED: [u8; 15] = [
        0xd3, 0x00, 0x09, 0xb5, 0x3e, 0xd7, 0xb5, 0x62, 0x01, 0x02, 0xff, 0xff, 0x11, 0x22, 0x33,
    ];

    // Source: ticket decision 4 (bytes outside frames count as `skipped_bytes`).
    #[test]
    fn other_data_between_frames_is_skipped_and_counted() {
        let (a, b, _) = two_frames();
        let mut stream = Vec::new();
        stream.extend_from_slice(NMEA_LINE);
        stream.extend(a.to_bytes());
        stream.extend_from_slice(&RTCM_SHAPED);
        stream.extend(b.to_bytes());
        stream.extend_from_slice(NMEA_LINE);
        let expected = (2 * NMEA_LINE.len() + RTCM_SHAPED.len()) as u64;
        // Whole, and one byte at a time: the same result.
        for chunk in [stream.len(), 1] {
            let mut reader = FrameReader::new();
            let mut frames = Vec::new();
            for part in stream.chunks(chunk) {
                reader.push(part);
                frames.extend(stream_frames(&mut reader));
            }
            assert_eq!(frames, [a.clone(), b.clone()]);
            let stats = reader.stats();
            assert_eq!(stats.skipped_bytes, expected, "chunk {chunk}");
            assert_eq!((stats.bad_checksums, stats.too_long), (0, 1));
        }
    }

    /// A frame with a wrong checksum whose payload holds a good frame: the reader
    /// returns the good frame (deliberate difference from C, which drops the whole
    /// frame).
    #[test]
    fn bad_checksum_frame_that_holds_a_good_frame() {
        let inner = Frame::poll(0x0a, 0x04);
        let mut outer = Frame::new(0x0a, 0x09, inner.to_bytes()).unwrap().to_bytes();
        let last = outer.len() - 1;
        outer[last] ^= 0xff;
        for chunk in [outer.len(), 1] {
            let mut reader = FrameReader::new();
            let mut frames = Vec::new();
            for part in outer.chunks(chunk) {
                reader.push(part);
                frames.extend(stream_frames(&mut reader));
            }
            assert_eq!(frames, core::slice::from_ref(&inner));
            let stats = reader.stats();
            assert_eq!(stats.bad_checksums, 1);
            // Outer header (6 bytes) and outer checksum (2 bytes).
            assert_eq!(stats.skipped_bytes, 8);
        }
    }

    // Source: C `input_ubx` accepts `U2 + 8 == MAXRAWLEN` (`ublox.c:1448` rejects only `>`),
    // `MAXRAWLEN` 16384 (`rtklib.h:289`); so a payload of `MAX_PAYLOAD` is a good frame.
    #[test]
    fn frame_with_the_largest_payload_is_accepted() {
        let frame = Frame::new(1, 2, vec![0; MAX_PAYLOAD]).unwrap();
        let mut reader = FrameReader::new();
        reader.push(&frame.to_bytes());
        assert_eq!(reader.next_frame(), Some(frame));
        let stats = reader.stats();
        assert_eq!(
            (stats.frames, stats.too_long, stats.skipped_bytes),
            (1, 0, 0)
        );
    }

    // Source: ticket decision 4 (`too_long`, search again after the 0xb5); C `ublox.c:1448`.
    #[test]
    fn false_start_with_a_length_above_the_limit() {
        let good = Frame::new(0x01, 0x07, vec![9]).unwrap();
        let length = u16::try_from(MAX_PAYLOAD + 1).unwrap().to_le_bytes();
        let mut stream = vec![0xb5, 0x62, 0x01, 0x02, length[0], length[1]];
        stream.extend(good.to_bytes());
        let mut reader = FrameReader::new();
        reader.push(&stream);
        assert_eq!(stream_frames(&mut reader), [good]);
        let stats = reader.stats();
        assert_eq!((stats.too_long, stats.skipped_bytes), (1, 6));
        assert_eq!(stats.bad_checksums, 0);
    }

    // Source: 3.2 and 3.5.2 (a poll has an empty payload); ticket acceptance 3.
    #[test]
    fn empty_push_and_zero_length_payload() {
        let mut reader = FrameReader::new();
        reader.push(&[]);
        assert!(reader.next_frame().is_none());
        let poll = Frame::poll(0x06, 0x01);
        reader.push(&poll.to_bytes());
        reader.push(&[]);
        assert_eq!(reader.next_frame(), Some(poll));
        assert!(reader.next_frame().is_none());
    }

    /// A first sync byte that is not followed by 0x62 does not hide a frame behind it:
    /// `b5 b5 b5 62 ...` gives the frame and 2 skipped bytes.
    #[test]
    fn repeated_sync_bytes() {
        let good = Frame::poll(0x0a, 0x04);
        let mut stream = vec![0xb5, 0xb5];
        stream.extend(good.to_bytes());
        let mut reader = FrameReader::new();
        reader.push(&stream);
        assert_eq!(stream_frames(&mut reader), [good]);
        assert_eq!(reader.stats().skipped_bytes, 2);
    }

    /// A simple generator with a fixed seed (xorshift32); no crate.
    struct Xorshift(u32);

    impl Xorshift {
        fn next(&mut self) -> u32 {
            self.0 ^= self.0 << 13;
            self.0 ^= self.0 >> 17;
            self.0 ^= self.0 << 5;
            self.0
        }
    }

    /// No input panics, and every byte is counted: skipped, in a frame or held.
    /// Random bytes are rich in 0xb5 and 0x62 so that false starts happen.
    #[test]
    fn random_bytes_do_not_panic_and_every_byte_is_counted() {
        let mut rng = Xorshift(0x1234_5678);
        let mut reader = FrameReader::new();
        let mut pushed = 0u64;
        let mut in_frames = 0u64;
        for round in 0..2000 {
            let len = (rng.next() % 40) as usize;
            let bytes: Vec<u8> = (0..len)
                .map(|_| match rng.next() % 6 {
                    0 => 0xb5,
                    1 => 0x62,
                    2 => 0x00,
                    _ => (rng.next() >> 8) as u8,
                })
                .collect();
            reader.push(&bytes);
            pushed += bytes.len() as u64;
            while let Some(frame) = reader.next_frame() {
                in_frames += (frame.payload().len() + FRAME_OVERHEAD) as u64;
            }
            let held = (reader.buf.len() - reader.start) as u64;
            assert_eq!(
                pushed,
                reader.stats().skipped_bytes + in_frames + held,
                "round {round}"
            );
        }
    }

    // Source: 3.3.5 (little-endian field types U1, I1, U2, I2, U4, I4, X); ticket decision 2 (offset checks).
    #[test]
    fn fields_read_little_endian_with_offset_checks() {
        let data = [
            0x01, 0xff, 0x34, 0x12, 0x00, 0x80, 0x78, 0x56, 0x34, 0x12, 0x00, 0x00, 0x00, 0x80,
        ];
        let f = Fields::new(1, 2, &data);
        assert_eq!(f.u1(0).unwrap(), 1);
        assert_eq!(f.i1(1).unwrap(), -1);
        assert_eq!(f.u2(2).unwrap(), 0x1234);
        assert_eq!(f.i2(4).unwrap(), i16::MIN);
        assert_eq!(f.u4(6).unwrap(), 0x1234_5678);
        assert_eq!(f.i4(10).unwrap(), i32::MIN);
        assert_eq!(f.x1(0).unwrap(), 1);
        assert_eq!(f.x2(2).unwrap(), 0x1234);
        assert_eq!(f.x4(6).unwrap(), 0x1234_5678);
        assert_eq!(f.bytes(2, 2).unwrap(), [0x34, 0x12]);
        assert!(f.u2(13).is_err());
        assert!(f.u4(usize::MAX).is_err());
        assert!(f.bytes(14, 1).is_err());
        assert!(f.bytes(14, 0).is_ok());
        assert!(f.expect_len(14).is_ok());
        assert!(f.expect_len(13).is_err());
        assert!(f.expect_min_len(15).is_err());
    }

    // Source: 3.3.5 (little-endian field types, IEEE 754 R4 and R8); ticket decision 2.
    #[test]
    fn writer_and_reader_agree() {
        let mut w = PayloadWriter::new();
        w.put_u1(7)
            .put_i1(-2)
            .put_u2(0xabcd)
            .put_i2(-300)
            .put_u4(0xdead_beef)
            .put_i4(-70000)
            .put_u8(0x0102_0304_0506_0708)
            .put_r4(1.5)
            .put_r8(-2.25)
            .put_bytes(&[9, 8]);
        let data = w.finish();
        let f = Fields::new(1, 2, &data);
        assert_eq!(f.u1(0).unwrap(), 7);
        assert_eq!(f.i1(1).unwrap(), -2);
        assert_eq!(f.u2(2).unwrap(), 0xabcd);
        assert_eq!(f.i2(4).unwrap(), -300);
        assert_eq!(f.u4(6).unwrap(), 0xdead_beef);
        assert_eq!(f.i4(10).unwrap(), -70000);
        assert_eq!(f.u8(14).unwrap(), 0x0102_0304_0506_0708);
        assert_eq!(f.r4(22).unwrap(), 1.5);
        assert_eq!(f.r8(26).unwrap(), -2.25);
        assert_eq!(f.bytes(34, 2).unwrap(), [9, 8]);
        assert_eq!(f.len(), 36);
    }
}
