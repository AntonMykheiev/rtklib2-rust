//! Checks on a real u-blox receiver (Q4 of the GUI epic).
//!
//! Only the coordinator runs these tests, with the receiver connected. They are
//! ignored by default; no one else runs them with `--ignored`.

use std::collections::BTreeMap;
use std::io::Write;
use std::path::Path;
use std::time::{Duration, Instant};

use rtklib2_formats::ubx::cfg::{AckOutcome, DEFAULT_ACK_TIMEOUT};
use rtklib2_formats::ubx::{Frame, FrameReader};
use rtklib2_stream::serial::{SerialPort, SerialSettings};

// The helpers of the local test data folder (rule "Local data (Q3)" of the GUI epic).
#[path = "../../rtklib2-formats/tests/common/mod.rs"]
mod common;

/// Name of the environment variable with the path of the receiver port.
const PORT_VARIABLE: &str = "RTKLIB2_RECEIVER_PORT";

/// Class of UBX-MON-VER (UBX-22008968 R01, section 3.14.15).
const MON_VER_CLASS: u8 = 0x0a;

/// Message id of UBX-MON-VER (UBX-22008968 R01, section 3.14.15).
const MON_VER_ID: u8 = 0x04;

/// Size of `swVersion` in UBX-MON-VER (UBX-22008968 R01, section 3.14.15.1).
const SW_VERSION_LEN: usize = 30;

/// Size of `hwVersion` in UBX-MON-VER (UBX-22008968 R01, section 3.14.15.1).
const HW_VERSION_LEN: usize = 10;

/// Size of one `extension` entry in UBX-MON-VER (UBX-22008968 R01, section 3.14.15.1).
const EXTENSION_LEN: usize = 30;

/// Hardware version of the ZED-F9P of the operator (epic fact of 2026-12-05).
const EXPECTED_HW_VERSION: &str = "00190000";

/// How long the test reads for the answer.
const READ_WINDOW: Duration = Duration::from_secs(2);

/// Text of a zero-ended field.
fn text(field: &[u8]) -> String {
    let end = field.iter().position(|&b| b == 0).unwrap_or(field.len());
    String::from_utf8_lossy(&field[..end]).into_owned()
}

#[test]
#[ignore = "coordinator check on the receiver (Q4)"]
fn receiver_mon_ver_poll() {
    let path = std::env::var(PORT_VARIABLE)
        .unwrap_or_else(|_| panic!("set the variable {PORT_VARIABLE} to the receiver port"));
    let port = SerialPort::open(&path, &SerialSettings::default()).expect("open the port");
    // The poll is a frame with an empty payload; the codec adds sync chars and checksum.
    let poll = Frame::poll(MON_VER_CLASS, MON_VER_ID).to_bytes();
    port.write_all(&poll).expect("write the poll");

    let start = Instant::now();
    let mut reader = FrameReader::new();
    let mut buffer = [0u8; 512];
    let mut answer: Option<Frame> = None;
    while start.elapsed() < READ_WINDOW && answer.is_none() {
        let count = port.read(&mut buffer).expect("read the port");
        reader.push(&buffer[..count]);
        while let Some(frame) = reader.next_frame() {
            if frame.class() == MON_VER_CLASS && frame.id() == MON_VER_ID {
                answer = Some(frame);
                break;
            }
        }
    }
    let frame = answer.expect("no MON-VER frame in the read window");
    let payload = frame.payload();
    let fixed = SW_VERSION_LEN + HW_VERSION_LEN;
    assert!(payload.len() >= fixed, "payload length {}", payload.len());
    assert_eq!((payload.len() - fixed) % EXTENSION_LEN, 0);

    let hw_version = text(&payload[SW_VERSION_LEN..fixed]);
    println!("swVersion {}", text(&payload[..SW_VERSION_LEN]));
    println!("hwVersion {hw_version}");
    for extension in payload[fixed..].chunks(EXTENSION_LEN) {
        println!("extension {}", text(extension));
    }
    assert_eq!(hw_version, EXPECTED_HW_VERSION);
}

// ---------------------------------------------------------------------------------
// The raw log recorder (P2.0). Only the coordinator runs it on the receiver (Q4).
//
// Safety rules of the operator, kept in one place, the module `recorder`:
//
// - A frame that the recorder writes to the receiver is a UBX-CFG-VALGET poll of the
//   RAM layer or a UBX-CFG-VALSET to the RAM layer only. Every other frame is refused
//   by `check_allowed` before it reaches the port (`Session::send`). The link is a
//   private field of `Session`, so code outside the module cannot write to it.
// - The keys of these frames are `recorder_keys()` and no other: the output rate of
//   UBX-RXM-RAWX and UBX-RXM-SFRBX on USB (CFG-MSGOUT, 6.9.11).
// - Never BBR, never Flash, no reset, no change of the baud rate.
// ---------------------------------------------------------------------------------

/// Name of the variable with the name of the log file, without folder and extension.
const RECORD_NAME_VARIABLE: &str = "RTKLIB2_RECORD_NAME";

/// Name of the variable with the length of the recording in seconds.
const RECORD_SECONDS_VARIABLE: &str = "RTKLIB2_RECORD_SECONDS";

/// Default length of the recording: 20 min. A GPS ionosphere page comes once in 12.5
/// min (IS-GPS-200: 25 pages of 30 s). A start value, `untested`.
const DEFAULT_RECORD_SECONDS: u64 = 1200;

/// Sub-folder of the local test data folder for the files of the receiver (Q3).
const LOG_FOLDER: &str = "ubx";

/// Extension of the log file.
const LOG_EXTENSION: &str = "ubx";

/// Share of the seconds that must have an RXM-RAWX frame, in percent. A start value,
/// `untested`. The rate of CFG-RATE-MEAS is not changed, and its default is 1 Hz.
const MIN_RAWX_PERCENT: u64 = 95;

/// Size of one read from the port, and of one piece that is given to a frame reader
/// (a start value: a USB packet of the receiver is much smaller).
const CHUNK_SIZE: usize = 4096;

/// Exit code of `git check-ignore`: the path is ignored.
const GIT_IGNORED: i32 = 0;

/// Exit code of `git check-ignore`: the path is not ignored, so Git would track it.
const GIT_NOT_IGNORED: i32 = 1;

/// Exit code of `git` for every fatal error, for example "not a git repository" and
/// "dubious ownership". The log folder may lie outside a repository; then no commit can
/// take the file.
const GIT_FATAL: i32 = 128;

/// Part of the message of `git` when the folder is in no repository (with `LC_ALL=C`).
const GIT_NOT_A_REPOSITORY: &str = "not a git repository";

/// The recorder: the frames that may reach the receiver, the guard, and the run.
mod recorder {
    use std::io::Write;
    use std::time::{Duration, Instant};

    use rtklib2_formats::ubx::cfg::{
        AckOutcome, AckWaiter, KeyId, Layer, Layers, RawValue, ValGetPoll, ValGetResult, ValueSize,
        keys, valget, valset,
    };
    use rtklib2_formats::ubx::{Frame, FrameReader};
    use rtklib2_stream::serial::SerialPort;

    use super::CHUNK_SIZE;

    /// The only layers of every UBX-CFG-VALSET that the recorder sends: RAM only. The
    /// RAM layer is lost at power off (UBX-22008968 R01, 6.3).
    pub(super) const RECORDER_LAYERS: Layers = Layers {
        ram: true,
        bbr: false,
        flash: false,
    };

    /// The layer of the VALGET poll: RAM (3.10.25).
    pub(super) const RECORDER_GET_LAYER: Layer = Layer::Ram;

    /// The `layers` byte of a VALSET with only the RAM bit (3.10.26.1).
    const RAM_LAYER_MASK: u8 = 0x01;

    /// The `layer` byte of a VALGET of the RAM layer (3.10.25).
    pub(super) const RAM_GET_LAYER_BYTE: u8 = 0x00;

    /// Class of UBX-CFG (3.10).
    pub(super) const CFG_CLASS: u8 = 0x06;

    /// Id of UBX-CFG-VALSET (3.10.26).
    pub(super) const VALSET_ID: u8 = 0x8a;

    /// Id of UBX-CFG-VALGET (3.10.25).
    pub(super) const VALGET_ID: u8 = 0x8b;

    /// Size of the fixed start of a VALSET or VALGET request: version, layer or
    /// layers, and two more bytes (3.10.25.1, 3.10.26.1).
    pub(super) const REQUEST_HEADER_LEN: usize = 4;

    /// The `position` of the VALGET poll: no pair is skipped (3.10.25.1).
    const VALGET_POSITION: u16 = 0;

    /// Part of the error text of the poll: the poll is the only frame that was sent
    /// (it may not have reached the receiver).
    const NO_SETTING_WRITTEN: &str = "no setting was written (only the VALGET poll)";

    /// Size of a Key ID (6.2).
    const KEY_LEN: usize = 4;

    /// Size of the value of a key of type U1 (6.2).
    const U1_LEN: usize = 1;

    /// The `version` of a request without transaction (3.10.25.1, 3.10.26.1).
    const REQUEST_VERSION: u8 = 0;

    /// The value that switches an output on: one message per navigation epoch (6.9.11).
    const OUTPUT_ON: u64 = 1;

    /// Part of the text of every `Err` of `record` after which the outputs may stay on,
    /// and of the failed restore check `check_restore_acked`, which
    /// `receiver_record_raw_log` runs first after `record` returns `Ok` (the restore has
    /// no certain ACK-ACK). It is not in the errors before the enable was sent, in the
    /// rejected enable (3.10.26: a rejected VALSET applies nothing), and in a log-file
    /// error whose restore has an ACK-ACK that is certain.
    pub(super) const RAM_NOTE: &str = "the outputs of UBX-RXM-RAWX and UBX-RXM-SFRBX may be on \
         in the RAM layer of the receiver; a power cycle of the receiver clears them \
         (UBX-22008968 R01, 6.7: the RAM layer is built again from the lower layers at start)";

    /// The keys that the recorder may write and poll: the USB output rates of
    /// UBX-RXM-RAWX and UBX-RXM-SFRBX (CFG-MSGOUT, 6.9.11). Nothing else is ever sent.
    pub(super) fn recorder_keys() -> [KeyId; 2] {
        [
            keys::MSGOUT_UBX_RXM_RAWX_USB.id,
            keys::MSGOUT_UBX_RXM_SFRBX_USB.id,
        ]
    }

    /// A value of a key of type U1.
    pub(super) fn u1(bits: u64) -> RawValue {
        RawValue::new(ValueSize::One, bits).expect("a U1 value fits in one byte")
    }

    /// The poll of the current values of the recorder keys in the RAM layer.
    pub(super) fn poll_frame() -> Frame {
        valget(RECORDER_GET_LAYER, VALGET_POSITION, &recorder_keys())
            .expect("the poll has two keys")
    }

    /// The VALSET that sets the recorder keys to these values, in the RAM layer only.
    pub(super) fn set_frame(values: [RawValue; 2]) -> Frame {
        let [rawx, sfrbx] = recorder_keys();
        valset(RECORDER_LAYERS, &[(rawx, values[0]), (sfrbx, values[1])])
            .expect("two U1 items in the RAM layer")
    }

    /// The VALSET that switches both outputs on.
    pub(super) fn enable_frame() -> Frame {
        set_frame([u1(OUTPUT_ON), u1(OUTPUT_ON)])
    }

    /// Checks that `frame` is allowed to go to the receiver: a VALGET poll of the RAM
    /// layer or a VALSET to the RAM layer only, with items of the recorder keys of type
    /// U1 only. This reads the bytes of the payload by itself and does not use the
    /// encoder.
    pub(super) fn check_allowed(frame: &Frame) -> Result<(), String> {
        let payload = frame.payload();
        if frame.class() != CFG_CLASS {
            return Err(format!("class {:#04x} is not UBX-CFG", frame.class()));
        }
        if payload.len() < REQUEST_HEADER_LEN || payload[0] != REQUEST_VERSION {
            return Err("not a request of version 0".into());
        }
        let allowed: Vec<u32> = recorder_keys().iter().map(|key| key.value()).collect();
        let data = &payload[REQUEST_HEADER_LEN..];
        let key_ok = |bytes: &[u8]| {
            let value = u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]);
            allowed.contains(&value)
        };
        match frame.id() {
            VALSET_ID => {
                if payload[1] != RAM_LAYER_MASK {
                    return Err(format!("layers {:#04x} is not RAM only", payload[1]));
                }
                let item = KEY_LEN + U1_LEN;
                let mut items = data.chunks_exact(item);
                if data.is_empty() || !items.remainder().is_empty() {
                    return Err("the items are not keys with one-byte values".into());
                }
                if !items.all(key_ok) {
                    return Err("a key is not a recorder key".into());
                }
                Ok(())
            }
            VALGET_ID => {
                if payload[1] != RAM_GET_LAYER_BYTE {
                    return Err(format!("layer {:#04x} is not RAM", payload[1]));
                }
                let (keys, rest) = data.as_chunks::<KEY_LEN>();
                if data.is_empty() || !rest.is_empty() {
                    return Err("the poll holds no whole keys".into());
                }
                if !keys.iter().all(|key| key_ok(key)) {
                    return Err("a key is not a recorder key".into());
                }
                Ok(())
            }
            id => Err(format!("UBX-CFG message {id:#04x} is not allowed")),
        }
    }

    /// Reading and writing bytes of the receiver. The real one is the serial port.
    ///
    /// After an `Err` of either method the link is gone (as the serial port is,
    /// `SerialPort::read`): the caller must not expect a later call to work.
    pub(super) trait Link {
        /// Reads bytes; `Ok(0)` means no data now.
        fn read(&mut self, buffer: &mut [u8]) -> Result<usize, String>;
        /// Writes all bytes.
        fn write_all(&mut self, bytes: &[u8]) -> Result<(), String>;
    }

    /// The serial port as a [`Link`].
    pub(super) struct PortLink(pub(super) SerialPort);

    impl Link for PortLink {
        fn read(&mut self, buffer: &mut [u8]) -> Result<usize, String> {
            self.0.read(buffer).map_err(|error| error.to_string())
        }

        fn write_all(&mut self, bytes: &[u8]) -> Result<(), String> {
            self.0.write_all(bytes).map_err(|error| error.to_string())
        }
    }

    /// The settings of one recording.
    pub(super) struct RecordConfig {
        /// How long the recording runs.
        pub(super) span: Duration,
        /// How long the recorder waits for an ACK.
        pub(super) ack_timeout: Duration,
    }

    /// What the recorder reports.
    #[derive(Debug)]
    pub(super) struct RecordReport {
        /// Outcome of the VALGET poll (printed, not asserted: `untested` on the
        /// receiver).
        pub(super) valget_ack: AckOutcome,
        /// The values that the receiver had before (RAWX, SFRBX), as raw numbers.
        pub(super) kept: [u64; 2],
        /// Outcome of the VALSET that switched the outputs on.
        pub(super) enable_ack: AckOutcome,
        /// Outcome of the VALSET that gave the kept values back.
        pub(super) restore_ack: AckOutcome,
        /// Bytes written to the file.
        pub(super) bytes: u64,
    }

    /// One connection with the frame reader and the ACK waiter. The only way to write
    /// to the receiver is [`Session::send`], and it checks every frame with
    /// [`check_allowed`]. The link is private: no code outside this module can write
    /// to it. The one read of the link outside the waits is [`Session::read_raw`].
    pub(super) struct Session<'a, L: Link> {
        link: &'a mut L,
        reader: FrameReader,
        waiter: AckWaiter,
        ack_timeout: Duration,
        start: Instant,
    }

    impl<'a, L: Link> Session<'a, L> {
        pub(super) fn new(link: &'a mut L, ack_timeout: Duration) -> Session<'a, L> {
            Session {
                link,
                reader: FrameReader::new(),
                waiter: AckWaiter::new(ack_timeout),
                ack_timeout,
                start: Instant::now(),
            }
        }

        /// Sends an allowed frame and starts the wait for its ACK.
        pub(super) fn send(&mut self, frame: &Frame) -> Result<(), String> {
            check_allowed(frame)?;
            if !self.waiter.ready(self.start.elapsed()) {
                return Err("the previous message has no answer yet".into());
            }
            self.waiter
                .sent(frame, self.start.elapsed())
                .map_err(|error| format!("{error:?}"))?;
            self.link.write_all(&frame.to_bytes())
        }

        /// One raw read of the link, for the recording. The bytes do not go to the
        /// frame reader.
        pub(super) fn read_raw(&mut self, buffer: &mut [u8]) -> Result<usize, String> {
            self.link.read(buffer)
        }

        /// Reads until the waiter gives an outcome. Every frame goes to `on_frame`
        /// first.
        fn await_outcome(
            &mut self,
            mut on_frame: impl FnMut(&Frame),
        ) -> Result<AckOutcome, String> {
            let mut buffer = [0u8; CHUNK_SIZE];
            loop {
                let count = self.link.read(&mut buffer)?;
                self.reader.push(&buffer[..count]);
                while let Some(frame) = self.reader.next_frame() {
                    on_frame(&frame);
                    if let Some(outcome) = self.waiter.on_frame(&frame, self.start.elapsed()) {
                        return Ok(outcome);
                    }
                }
                if let Some(outcome) = self.waiter.poll(self.start.elapsed()) {
                    return Ok(outcome);
                }
            }
        }

        /// Reads until the VALGET poll is complete (3.10.25): the answer and the ACK
        /// came in either order, or the ACK-NAK came, or the timeout came. Every frame
        /// goes to the poll and to the waiter. The order of ACK and answer is not fixed
        /// by the document (3.5.1, 3.9, 3.10.25), so both orders must work. A read error
        /// gives the error text and the outcome that was seen before it, if any.
        fn await_poll(
            &mut self,
            poll: &mut ValGetPoll,
        ) -> Result<ValGetResult, (Option<AckOutcome>, String)> {
            let mut buffer = [0u8; CHUNK_SIZE];
            let mut seen = None;
            loop {
                let count = self.link.read(&mut buffer).map_err(|error| (seen, error))?;
                self.reader.push(&buffer[..count]);
                while let Some(frame) = self.reader.next_frame() {
                    poll.on_frame(&frame);
                    if let Some(outcome) = self.waiter.on_frame(&frame, self.start.elapsed()) {
                        seen = Some(outcome);
                        poll.on_outcome(outcome);
                    }
                }
                if let Some(outcome) = self.waiter.poll(self.start.elapsed()) {
                    seen = Some(outcome);
                    poll.on_outcome(outcome);
                }
                if let Some(result) = poll.result(self.start.elapsed()) {
                    return Ok(result);
                }
            }
        }

        /// Reads the kept values of the recorder keys from the RAM layer. Every error
        /// text names the outcome of the poll (`valget_ack=`) and says that no setting
        /// was written (only the VALGET poll).
        fn keep_values(&mut self) -> Result<(AckOutcome, [RawValue; 2]), String> {
            let before = |seen: Option<AckOutcome>, error: String| {
                let outcome = seen.map_or("unknown".to_string(), |outcome| format!("{outcome:?}"));
                format!("valget_ack={outcome}: {error}; {NO_SETTING_WRITTEN}")
            };
            self.send(&poll_frame())
                .map_err(|error| before(None, error))?;
            let mut poll = ValGetPoll::new(
                RECORDER_GET_LAYER,
                VALGET_POSITION,
                self.start.elapsed(),
                self.ack_timeout,
            );
            let result = self
                .await_poll(&mut poll)
                .map_err(|(seen, error)| before(seen, error))?;
            let outcome = result.outcome;
            let fail =
                |reason: String| format!("valget_ack={outcome:?}: {reason}; {NO_SETTING_WRITTEN}");
            if outcome == AckOutcome::Rejected {
                return Err(fail("the receiver rejected the poll (ACK-NAK)".into()));
            }
            let answer = result.answer.ok_or_else(|| {
                fail(format!(
                    "no VALGET answer of layer {RECORDER_GET_LAYER:?} at position {VALGET_POSITION}"
                ))
            })?;
            let find = |key: KeyId| {
                answer
                    .items
                    .iter()
                    .find(|(id, _)| *id == key)
                    .map(|(_, value)| *value)
                    .filter(|value| value.size() == ValueSize::One)
                    .ok_or_else(|| {
                        fail(format!(
                            "the VALGET answer has no U1 value of {:#010x}",
                            key.value()
                        ))
                    })
            };
            let [rawx, sfrbx] = recorder_keys();
            Ok((outcome, [find(rawx)?, find(sfrbx)?]))
        }

        /// Gives the kept values back (RAM layer) and waits for the ACK. It starts with
        /// a new frame reader, so that an old part of a frame cannot hide the ACK.
        fn restore(&mut self, kept: [RawValue; 2]) -> Result<AckOutcome, String> {
            self.reader = FrameReader::new();
            self.send(&set_frame(kept))?;
            self.await_outcome(|_| {})
        }
    }

    /// Why the recording of the span ended early.
    enum Stop {
        /// The write to the log file failed.
        File(String),
        /// A read of the port failed: the port is gone.
        Port(String),
    }

    /// The text of the result of a restore.
    fn describe_restore(result: &Result<AckOutcome, String>) -> String {
        match result {
            Ok(ack) => format!("restore_ack={ack:?}"),
            Err(error) => format!("restore not sent or not answered: {error}"),
        }
    }

    /// The text of the result of a restore that follows an enable with no answer. An
    /// ACK-ACK or ACK-NAK of the restore cannot be told from a late answer of the
    /// enable: both name class 0x06 and id 0x8a only (3.9).
    fn describe_restore_after_silent_enable(result: &Result<AckOutcome, String>) -> String {
        match result {
            Ok(AckOutcome::Acked | AckOutcome::Rejected) => {
                "restore sent; its ACK cannot be told from a late ACK of the enable (3.9)".into()
            }
            other => describe_restore(other),
        }
    }

    /// Checks that the restore ended with an ACK-ACK. The error text names the outcome
    /// and [`RAM_NOTE`], because the outputs may still be on.
    pub(super) fn check_restore_acked(restore_ack: AckOutcome) -> Result<(), String> {
        if restore_ack == AckOutcome::Acked {
            Ok(())
        } else {
            Err(format!("restore_ack={restore_ack:?}; {RAM_NOTE}"))
        }
    }

    /// Records the raw stream of the receiver into `out` for `config.span`.
    ///
    /// Steps: poll the two keys (RAM), switch both outputs on (RAM), write every byte
    /// read for the span, give the kept values back (RAM).
    ///
    /// The kept values are sent back after the span, after an error of the log file
    /// and after an enable with no answer. After an error of the port nothing more can
    /// be sent (the port is gone), so the RAM layer keeps both outputs on until a power
    /// cycle of the receiver; the error text says so. The same holds when the wait for
    /// the ACK of the enable fails.
    ///
    /// The log holds only the bytes read after the wait for the ACK of the enable
    /// ended. What the frame reader still held at that time (frames and a part of a
    /// frame that came in the same read as the ACK) is dropped.
    pub(super) fn record(
        link: &mut impl Link,
        out: &mut impl Write,
        config: &RecordConfig,
    ) -> Result<RecordReport, String> {
        let mut session = Session::new(link, config.ack_timeout);
        let (valget_ack, kept) = session.keep_values()?;
        let kept_bits = [kept[0].bits(), kept[1].bits()];

        session
            .send(&enable_frame())
            .map_err(|error| format!("{error}; {RAM_NOTE}"))?;
        let enable_ack = session
            .await_outcome(|_| {})
            .map_err(|error| format!("{error}; {RAM_NOTE}"))?;
        match enable_ack {
            AckOutcome::Acked => {}
            AckOutcome::Rejected => {
                return Err("the receiver rejected the VALSET (ACK-NAK); nothing changed".into());
            }
            AckOutcome::NoAnswer => {
                // The waiter is free after `NoAnswer`. The receiver may have applied the
                // VALSET, so the kept values go back at once, before any recording.
                let restored = session.restore(kept);
                return Err(format!(
                    "no ACK for the VALSET that switched the outputs on; {}; {}",
                    describe_restore_after_silent_enable(&restored),
                    RAM_NOTE
                ));
            }
        }

        // Rule: the frame reader is not used while recording. Bytes that it still holds
        // are dropped here, and the restore starts with a new reader.
        session.reader = FrameReader::new();
        let mut bytes = 0u64;
        let recording = session.start.elapsed();
        let mut buffer = [0u8; CHUNK_SIZE];
        let stop = loop {
            if session.start.elapsed() - recording >= config.span {
                break None;
            }
            match session.read_raw(&mut buffer) {
                Ok(count) => {
                    if let Err(error) = out.write_all(&buffer[..count]) {
                        break Some(Stop::File(format!("write of the log file: {error}")));
                    }
                    bytes += count as u64;
                }
                Err(error) => break Some(Stop::Port(format!("read of the port: {error}"))),
            }
        };
        let restored = session.restore(kept);
        match (stop, restored) {
            (None, Ok(restore_ack)) => Ok(RecordReport {
                valget_ack,
                kept: kept_bits,
                enable_ack,
                restore_ack,
                bytes,
            }),
            (None, Err(error)) => Err(format!("restore failed: {error}; {RAM_NOTE}")),
            (Some(Stop::File(error)), restored) => {
                // The outputs are off again only when the restore has its ACK-ACK.
                let note = if restored == Ok(AckOutcome::Acked) {
                    String::new()
                } else {
                    format!("; {RAM_NOTE}")
                };
                Err(format!("{error}; {}{note}", describe_restore(&restored)))
            }
            (Some(Stop::Port(error)), restored) => Err(format!(
                "{error}; {RAM_NOTE}; {}",
                describe_restore(&restored)
            )),
        }
    }
}

use recorder::{PortLink, RecordConfig, check_restore_acked, record};

/// What the frame reader finds in a log.
#[derive(Debug, Default)]
struct LogCounts {
    frames: BTreeMap<(u8, u8), u64>,
    bad_checksums: u64,
    skipped_bytes: u64,
}

/// Counts the frames of a log by (class, id).
fn count_frames(data: &[u8]) -> LogCounts {
    let mut reader = FrameReader::new();
    let mut counts = LogCounts::default();
    for chunk in data.chunks(CHUNK_SIZE) {
        reader.push(chunk);
        while let Some(frame) = reader.next_frame() {
            *counts
                .frames
                .entry((frame.class(), frame.id()))
                .or_default() += 1;
        }
    }
    let stats = reader.stats();
    counts.bad_checksums = stats.bad_checksums;
    counts.skipped_bytes = stats.skipped_bytes;
    counts
}

/// The name of a log file: letters, digits, `_` and `-` only, so that the file stays
/// in the folder `ubx/`.
fn valid_record_name(name: &str) -> bool {
    !name.is_empty()
        && name
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || b == b'_' || b == b'-')
}

/// The decision on the exit code of `git check-ignore -q <log file>` (Q3: a receiver log
/// never goes to Git). 0 (ignored) allows the file. 128 is a fatal error of Git for
/// many reasons (for example "dubious ownership"), so it allows the file only when
/// `outside_repository` is true: the folder is known not to be in a Git work tree. 1
/// (Git would track it), 128 with `outside_repository` false, any other code and no code
/// (killed by a signal) refuse the file.
fn log_path_decision(exit_code: Option<i32>, outside_repository: bool) -> Result<(), String> {
    match exit_code {
        Some(GIT_IGNORED) => Ok(()),
        Some(GIT_FATAL) if outside_repository => Ok(()),
        Some(GIT_NOT_IGNORED) => Err(
            "Git would track this log file; receiver logs stay local and outside Git (Q3). \
             Put the folder under an ignored path such as testdata-local/"
                .into(),
        ),
        other => Err(format!(
            "git check-ignore gave the unexpected result {other:?}; the log file is refused"
        )),
    }
}

/// True when `git -C <folder> rev-parse --is-inside-work-tree` fails with the message
/// "not a git repository": the folder is outside every repository. Any other failure
/// (also "dubious ownership") and a start error of `git` give false. The message is
/// read with `LC_ALL=C`, so that a translation does not hide it.
fn folder_is_outside_repository(folder: &Path) -> bool {
    let Ok(output) = std::process::Command::new("git")
        .env("LC_ALL", "C")
        .arg("-C")
        .arg(folder)
        .args(["rev-parse", "--is-inside-work-tree"])
        .output()
    else {
        return false;
    };
    !output.status.success()
        && String::from_utf8_lossy(&output.stderr).contains(GIT_NOT_A_REPOSITORY)
}

/// Refuses a log path that Git would track. It runs `git -C <folder> check-ignore -q
/// <file name>`: the name is relative to `folder`, so a relative `folder` cannot make
/// Git read the path a second time. `file` must lie directly in `folder`; any other
/// file is refused, because Git would check another file. When `git` cannot be started
/// the file is refused too.
fn check_log_path_ignored(folder: &Path, file: &Path) -> Result<(), String> {
    if file.parent() != Some(folder) {
        return Err(format!(
            "the log path {} is not in the folder {}",
            file.display(),
            folder.display()
        ));
    }
    let name = file
        .file_name()
        .ok_or_else(|| format!("the log path {} has no file name", file.display()))?;
    let status = std::process::Command::new("git")
        .arg("-C")
        .arg(folder)
        .args(["check-ignore", "-q"])
        .arg(name)
        .status()
        .map_err(|error| format!("cannot start git to check the log path (Q3): {error}"))?;
    let outside = status.code() == Some(GIT_FATAL) && folder_is_outside_repository(folder);
    log_path_decision(status.code(), outside)
}

/// Class and id of UBX-RXM-RAWX (UBX-22008968 R01, section 3.17.4).
const RXM_RAWX: (u8, u8) = (0x02, 0x15);

/// Class and id of UBX-RXM-SFRBX (UBX-22008968 R01, section 3.17.5).
const RXM_SFRBX: (u8, u8) = (0x02, 0x13);

#[test]
#[ignore = "coordinator check on the receiver (Q4)"]
fn receiver_record_raw_log() {
    let path = std::env::var(PORT_VARIABLE)
        .unwrap_or_else(|_| panic!("set the variable {PORT_VARIABLE} to the receiver port"));
    let name = std::env::var(RECORD_NAME_VARIABLE)
        .unwrap_or_else(|_| panic!("set the variable {RECORD_NAME_VARIABLE} to the log name"));
    assert!(
        valid_record_name(&name),
        "{RECORD_NAME_VARIABLE} may hold letters, digits, _ and - only"
    );
    let seconds = match std::env::var(RECORD_SECONDS_VARIABLE) {
        Ok(text) => text
            .parse::<u64>()
            .unwrap_or_else(|_| panic!("{RECORD_SECONDS_VARIABLE} is not a whole number")),
        Err(_) => DEFAULT_RECORD_SECONDS,
    };
    assert!(seconds > 0, "{RECORD_SECONDS_VARIABLE} must be above 0");

    let folder = common::local_testdata_dir().join(LOG_FOLDER);
    std::fs::create_dir_all(&folder).expect("create the log folder");
    let file_path = folder.join(format!("{name}.{LOG_EXTENSION}"));
    // Q3: refuse a path that Git would track, before any file or port is opened.
    check_log_path_ignored(&folder, &file_path).unwrap_or_else(|error| panic!("{error}"));
    // `create_new` refuses to overwrite a log that exists.
    let file = std::fs::OpenOptions::new()
        .write(true)
        .create_new(true)
        .open(&file_path)
        .unwrap_or_else(|error| panic!("create {}: {error}", file_path.display()));
    let mut out = std::io::BufWriter::new(file);

    let port = SerialPort::open(&path, &SerialSettings::default()).expect("open the port");
    let mut link = PortLink(port);
    let config = RecordConfig {
        span: Duration::from_secs(seconds),
        ack_timeout: DEFAULT_ACK_TIMEOUT,
    };
    let report = record(&mut link, &mut out, &config).expect("record the log");
    // First check after `record`: no panic before it may hide the state of the outputs.
    check_restore_acked(report.restore_ack).unwrap_or_else(|error| panic!("{error}"));
    out.flush().expect("flush the log file");
    drop(out);

    let data = std::fs::read(&file_path).expect("read the log file back");
    let counts = count_frames(&data);
    let count_of = |id: (u8, u8)| counts.frames.get(&id).copied().unwrap_or(0);
    let per_message: Vec<String> = counts
        .frames
        .iter()
        .map(|((class, id), count)| format!("{class:#04x} {id:#04x}: {count}"))
        .collect();
    println!(
        "bytes={} span_s={seconds} frames=[{}] bad_checksums={} skipped_bytes={} \
         kept=[{},{}] valget_ack={:?} enable_ack={:?} restore_ack={:?}",
        data.len(),
        per_message.join(", "),
        counts.bad_checksums,
        counts.skipped_bytes,
        report.kept[0],
        report.kept[1],
        report.valget_ack,
        report.enable_ack,
        report.restore_ack,
    );

    assert_eq!(report.bytes, data.len() as u64);
    assert_eq!(report.enable_ack, AckOutcome::Acked);
    assert!(
        count_of(RXM_RAWX) * 100 >= seconds * MIN_RAWX_PERCENT,
        "RXM-RAWX count {} is below {MIN_RAWX_PERCENT} % of {seconds} s",
        count_of(RXM_RAWX)
    );
    assert!(count_of(RXM_SFRBX) > 0, "no RXM-SFRBX frame");
    assert_eq!(counts.bad_checksums, 0);
}

// ---------------------------------------------------------------------------------
// Tests of the recorder with bytes in memory. They run in CI and touch no port.
// ---------------------------------------------------------------------------------

use std::collections::VecDeque;

use recorder::{
    CFG_CLASS, Link, RAM_GET_LAYER_BYTE, RAM_NOTE, RECORDER_GET_LAYER, RECORDER_LAYERS,
    REQUEST_HEADER_LEN, Session, VALGET_ID, VALSET_ID, check_allowed, enable_frame, poll_frame,
    recorder_keys, set_frame, u1,
};
use rtklib2_formats::ubx::cfg::{Layer, Layers, RawValue, ValueSize, keys, valget, valset};

/// The 8-bit Fletcher checksum of UBX (UBX-22008968 R01, section 3.4), written again
/// here so that the expected bytes do not come from the code under test.
fn fletcher(data: &[u8]) -> [u8; 2] {
    let (mut a, mut b) = (0u8, 0u8);
    for byte in data {
        a = a.wrapping_add(*byte);
        b = b.wrapping_add(a);
    }
    [a, b]
}

/// A whole frame from class, id and payload, with sync chars and checksum.
fn expected_frame(class: u8, id: u8, payload: &[u8]) -> Vec<u8> {
    let mut body = vec![class, id];
    body.extend_from_slice(&(payload.len() as u16).to_le_bytes());
    body.extend_from_slice(payload);
    let mut bytes = vec![0xb5, 0x62];
    bytes.extend_from_slice(&body);
    bytes.extend_from_slice(&fletcher(&body));
    bytes
}

/// Key ID of CFG-MSGOUT-UBX_RXM_RAWX_USB, little endian (6.9.11).
const RAWX_KEY: [u8; 4] = [0xa7, 0x02, 0x91, 0x20];

/// Key ID of CFG-MSGOUT-UBX_RXM_SFRBX_USB, little endian (6.9.11).
const SFRBX_KEY: [u8; 4] = [0x34, 0x02, 0x91, 0x20];

/// The bytes of a VALSET to the RAM layer: version 0, layers 0x01, two reserved bytes,
/// then the keys with one byte each (3.10.26.1, 6.5).
fn expected_set(rawx: u8, sfrbx: u8) -> Vec<u8> {
    let mut payload = vec![0x00, 0x01, 0x00, 0x00];
    payload.extend_from_slice(&RAWX_KEY);
    payload.push(rawx);
    payload.extend_from_slice(&SFRBX_KEY);
    payload.push(sfrbx);
    expected_frame(CFG_CLASS, VALSET_ID, &payload)
}

/// The bytes of the VALGET poll of the RAM layer (3.10.25.1).
fn expected_poll() -> Vec<u8> {
    let mut payload = vec![0x00, 0x00, 0x00, 0x00];
    payload.extend_from_slice(&RAWX_KEY);
    payload.extend_from_slice(&SFRBX_KEY);
    expected_frame(CFG_CLASS, VALGET_ID, &payload)
}

#[test]
fn recorder_frames_are_fixed_bytes() {
    assert_eq!(enable_frame().to_bytes(), expected_set(1, 1));
    assert_eq!(poll_frame().to_bytes(), expected_poll());
    assert_eq!(set_frame([u1(0), u1(1)]).to_bytes(), expected_set(0, 1));
}

#[test]
fn recorder_frames_have_layer_bits_of_ram_only_and_allowed_keys_only() {
    let all = [
        enable_frame(),
        set_frame([u1(0), u1(0)]),
        set_frame([u1(5), u1(255)]),
    ];
    for frame in &all {
        let payload = frame.payload();
        assert_eq!(payload[1], 0x01, "layers byte: RAM bit only (3.10.26.1)");
        assert_eq!(payload[1] & 0x06, 0, "no BBR bit, no Flash bit");
        let keys: Vec<&[u8]> = payload[4..].chunks(5).map(|item| &item[..4]).collect();
        assert_eq!(keys, [&RAWX_KEY[..], &SFRBX_KEY[..]]);
        assert_eq!(check_allowed(frame), Ok(()));
    }
    let poll = poll_frame();
    assert_eq!(poll.payload()[1], 0x00, "VALGET layer 0 is RAM (3.10.25)");
    assert_eq!(check_allowed(&poll), Ok(()));
    // The constants agree with the encoder.
    assert_eq!(
        RECORDER_LAYERS,
        Layers {
            ram: true,
            bbr: false,
            flash: false
        }
    );
    assert_eq!(RECORDER_GET_LAYER.value(), RAM_GET_LAYER_BYTE);
    assert_eq!(
        recorder_keys().map(|key| key.value()),
        [0x209102a7, 0x20910234]
    );
}

#[test]
fn guard_refuses_everything_else() {
    use rtklib2_formats::ubx::cfg::{ResetMode, reset, valdel};
    let on = u1(1);
    let [rawx, _] = recorder_keys();
    let layers = |ram, bbr, flash| Layers { ram, bbr, flash };
    let two_bytes = RawValue::new(ValueSize::Two, 0).unwrap();
    let refused = [
        valset(layers(true, true, false), &[(rawx, on)]).unwrap(),
        valset(layers(true, false, true), &[(rawx, on)]).unwrap(),
        valset(layers(false, true, false), &[(rawx, on)]).unwrap(),
        valset(layers(false, false, true), &[(rawx, on)]).unwrap(),
        valset(RECORDER_LAYERS, &[(keys::MSGOUT_UBX_NAV_PVT_USB.id, on)]).unwrap(),
        valset(
            RECORDER_LAYERS,
            &[(rawx, on), (keys::RATE_MEAS.id, two_bytes)],
        )
        .unwrap(),
        valget(Layer::Bbr, 0, &[rawx]).unwrap(),
        valget(Layer::Flash, 0, &[rawx]).unwrap(),
        valget(Layer::Default, 0, &[rawx]).unwrap(),
        valget(Layer::Ram, 0, &[keys::RATE_MEAS.id]).unwrap(),
        valdel(layers(false, true, true), &[rawx]).unwrap(),
        reset(0xffff, ResetMode::HardwareImmediate),
        Frame::poll(0x0a, 0x04),
        Frame::new(0x06, 0x8a, vec![1, 1, 0, 0, 0xa7, 2, 0x91, 0x20, 1]).unwrap(),
        Frame::new(0x06, 0x8a, vec![0, 1, 0, 0]).unwrap(),
        Frame::new(0x06, 0x8b, vec![0, 0, 0, 0]).unwrap(),
        Frame::new(0x06, 0x00, vec![0; 20]).unwrap(),
    ];
    for frame in &refused {
        assert!(
            check_allowed(frame).is_err(),
            "frame {:02x?} must be refused",
            frame.to_bytes()
        );
    }
}

#[test]
fn guard_refuses_broken_payloads() {
    // A VALSET that ends inside the value (the key is whole, the value byte is missing).
    let inside_value = vec![0, 1, 0, 0, 0xa7, 0x02, 0x91, 0x20];
    // A layers byte with an unknown bit, next to the RAM bit.
    let mut unknown_bit_10 = vec![0, 0x11, 0, 0];
    unknown_bit_10.extend_from_slice(&[0xa7, 0x02, 0x91, 0x20, 1]);
    let mut unknown_bit_80 = vec![0, 0x81, 0, 0];
    unknown_bit_80.extend_from_slice(&[0xa7, 0x02, 0x91, 0x20, 1]);
    // A payload shorter than the 4 bytes of the header.
    let short = vec![0, 1, 0];
    // A VALGET with a part of a key after the whole keys.
    let mut part_key = vec![0, 0, 0, 0];
    part_key.extend_from_slice(&RAWX_KEY);
    part_key.extend_from_slice(&[0x34, 0x02]);
    for (id, payload) in [
        (VALSET_ID, inside_value),
        (VALSET_ID, unknown_bit_10),
        (VALSET_ID, unknown_bit_80),
        (VALSET_ID, short.clone()),
        (VALGET_ID, short),
        (VALGET_ID, part_key),
    ] {
        let frame = Frame::new(CFG_CLASS, id, payload).unwrap();
        assert!(
            check_allowed(&frame).is_err(),
            "payload {:02x?} of id {id:#04x} must be refused",
            frame.payload()
        );
    }
}

/// How the fake receiver answers the VALGET poll.
#[derive(Clone, Copy, PartialEq)]
enum GetMode {
    /// The answer, then ACK-ACK, in one piece.
    AnswerThenAck,
    /// ACK-ACK first; the answer comes in the next read.
    AckThenLateAnswer,
    /// ACK-ACK first and the answer in the same read.
    AckThenAnswer,
    /// ACK-NAK and no answer.
    Nak,
    /// An answer of the layer BBR, then ACK-ACK.
    WrongLayer,
    /// An answer with only the RAWX key, then ACK-ACK.
    MissingKey,
    /// No answer and no ACK.
    Silent,
    /// ACK-ACK only; the next read finds the port gone.
    AckThenBreak,
}

/// A receiver in memory: it answers CFG frames like the receiver (ACK-ACK, or VALGET
/// answer and ACK-ACK) and sends RAWX and SFRBX frames while both outputs are on.
/// After `broken` is set, every read and write fails and nothing is recorded in
/// `written` (as the real port: after an error the port is gone).
struct FakeReceiver {
    inbox: VecDeque<u8>,
    late: Vec<u8>,
    written: Vec<Vec<u8>>,
    parser: FrameReader,
    ram: [u8; 2],
    get_mode: GetMode,
    reject_valset: bool,
    /// The first VALSET is applied but gets no ACK.
    silent_enable: bool,
    /// The first VALSET is applied and gets no ACK in time; its ACK comes later, as soon
    /// as the second VALSET is written (a late ACK has the same class and id, 3.9). The
    /// second VALSET gets no ACK of its own.
    late_enable_ack: bool,
    /// Like `late_enable_ack`, but the late answer is an ACK-NAK.
    late_enable_nak: bool,
    /// The second VALSET is applied and gets no ACK.
    silent_restore: bool,
    /// The second VALSET is applied and gets an ACK-NAK.
    reject_restore: bool,
    /// The port breaks as soon as the first VALSET is written (before any ACK).
    break_on_enable: bool,
    /// The port breaks at the first read while both outputs stream.
    break_while_streaming: bool,
    broken: bool,
    /// The port breaks at the first read that finds no byte waiting.
    break_when_empty: bool,
    valsets_seen: usize,
    streamed_bytes: usize,
}

impl FakeReceiver {
    fn new(ram: [u8; 2]) -> FakeReceiver {
        FakeReceiver {
            inbox: VecDeque::new(),
            late: Vec::new(),
            written: Vec::new(),
            parser: FrameReader::new(),
            ram,
            get_mode: GetMode::AnswerThenAck,
            reject_valset: false,
            silent_enable: false,
            late_enable_ack: false,
            late_enable_nak: false,
            silent_restore: false,
            reject_restore: false,
            break_on_enable: false,
            break_while_streaming: false,
            broken: false,
            break_when_empty: false,
            valsets_seen: 0,
            streamed_bytes: 0,
        }
    }

    fn frame_bytes(class: u8, id: u8, payload: Vec<u8>) -> Vec<u8> {
        Frame::new(class, id, payload).unwrap().to_bytes()
    }

    fn push_frame(&mut self, class: u8, id: u8, payload: Vec<u8>) {
        self.inbox.extend(Self::frame_bytes(class, id, payload));
    }

    fn streaming(&self) -> bool {
        self.ram == [1, 1]
    }

    /// The payload of a VALGET answer (3.10.25.2): version 1, the layer, position 0,
    /// then the key and value pairs.
    fn answer_payload(&self, layer: u8, both_keys: bool) -> Vec<u8> {
        let mut payload = vec![0x01, layer, 0x00, 0x00];
        payload.extend_from_slice(&RAWX_KEY);
        payload.push(self.ram[0]);
        if both_keys {
            payload.extend_from_slice(&SFRBX_KEY);
            payload.push(self.ram[1]);
        }
        payload
    }
}

impl Link for FakeReceiver {
    fn read(&mut self, buffer: &mut [u8]) -> Result<usize, String> {
        if self.broken {
            return Err("device removed".into());
        }
        if self.break_when_empty && self.inbox.is_empty() {
            self.broken = true;
            return Err("device removed".into());
        }
        if self.streaming() && self.break_while_streaming && self.streamed_bytes > 0 {
            self.broken = true;
            return Err("device removed".into());
        }
        if self.inbox.is_empty() && !self.late.is_empty() {
            let late = std::mem::take(&mut self.late);
            self.inbox.extend(late);
        } else if self.inbox.is_empty() && self.streaming() {
            let before = self.inbox.len();
            self.push_frame(RXM_RAWX.0, RXM_RAWX.1, vec![0x55; 16]);
            self.push_frame(RXM_SFRBX.0, RXM_SFRBX.1, vec![0x66; 8]);
            self.streamed_bytes += self.inbox.len() - before;
        }
        let count = buffer.len().min(self.inbox.len());
        for slot in buffer.iter_mut().take(count) {
            *slot = self.inbox.pop_front().unwrap();
        }
        Ok(count)
    }

    fn write_all(&mut self, bytes: &[u8]) -> Result<(), String> {
        if self.broken {
            return Err("device removed".into());
        }
        self.written.push(bytes.to_vec());
        self.parser.push(bytes);
        while let Some(frame) = self.parser.next_frame() {
            let ack = Self::frame_bytes(0x05, 0x01, vec![frame.class(), frame.id()]);
            let nak = Self::frame_bytes(0x05, 0x00, vec![frame.class(), frame.id()]);
            match frame.id() {
                VALGET_ID => {
                    let answer =
                        Self::frame_bytes(CFG_CLASS, VALGET_ID, self.answer_payload(0, true));
                    let bbr = Self::frame_bytes(CFG_CLASS, VALGET_ID, self.answer_payload(1, true));
                    let one_key =
                        Self::frame_bytes(CFG_CLASS, VALGET_ID, self.answer_payload(0, false));
                    match self.get_mode {
                        GetMode::AnswerThenAck => {
                            self.inbox.extend(answer);
                            self.inbox.extend(ack);
                        }
                        GetMode::AckThenAnswer => {
                            self.inbox.extend(ack);
                            self.inbox.extend(answer);
                        }
                        GetMode::AckThenLateAnswer => {
                            self.inbox.extend(ack);
                            self.late = answer;
                        }
                        GetMode::Nak => self.inbox.extend(nak),
                        GetMode::WrongLayer => {
                            self.inbox.extend(bbr);
                            self.inbox.extend(ack);
                        }
                        GetMode::MissingKey => {
                            self.inbox.extend(one_key);
                            self.inbox.extend(ack);
                        }
                        GetMode::Silent => {}
                        GetMode::AckThenBreak => {
                            self.inbox.extend(ack);
                            self.break_when_empty = true;
                        }
                    }
                }
                VALSET_ID => {
                    self.valsets_seen += 1;
                    let data = &frame.payload()[REQUEST_HEADER_LEN..];
                    if !self.reject_valset {
                        for item in data.chunks(5) {
                            if item[..4] == RAWX_KEY {
                                self.ram[0] = item[4];
                            } else if item[..4] == SFRBX_KEY {
                                self.ram[1] = item[4];
                            }
                        }
                    }
                    if self.break_on_enable && self.valsets_seen == 1 {
                        self.broken = true;
                    } else if self.reject_valset {
                        self.inbox.extend(nak);
                    } else if self.silent_enable && self.valsets_seen == 1 {
                        // Applied, no answer.
                    } else if (self.late_enable_ack || self.late_enable_nak)
                        && self.valsets_seen == 1
                    {
                        // Applied, the ACK comes after the second VALSET.
                    } else if self.late_enable_ack && self.valsets_seen == 2 {
                        self.inbox.extend(ack);
                    } else if self.late_enable_nak && self.valsets_seen == 2 {
                        self.inbox.extend(nak);
                    } else if self.silent_restore && self.valsets_seen == 2 {
                        // Applied, no answer.
                    } else if self.reject_restore && self.valsets_seen == 2 {
                        self.inbox.extend(nak);
                    } else {
                        self.inbox.extend(ack);
                    }
                }
                _ => {}
            }
        }
        Ok(())
    }
}

/// A log file that cannot be written.
struct FailingWriter;

impl Write for FailingWriter {
    fn write(&mut self, _: &[u8]) -> std::io::Result<usize> {
        Err(std::io::Error::other("disk full"))
    }

    fn flush(&mut self) -> std::io::Result<()> {
        Ok(())
    }
}

fn test_config() -> RecordConfig {
    RecordConfig {
        span: Duration::from_millis(30),
        ack_timeout: Duration::from_millis(30),
    }
}

#[test]
fn recorder_run_sends_poll_enable_restore_and_writes_the_stream() {
    // The receiver starts with RAWX off and SFRBX at rate 3, to check the values.
    let mut receiver = FakeReceiver::new([0, 3]);
    let mut out = Vec::new();
    let report = record(&mut receiver, &mut out, &test_config()).expect("record");
    assert_eq!(report.valget_ack, AckOutcome::Acked);
    assert_eq!(report.enable_ack, AckOutcome::Acked);
    assert_eq!(report.restore_ack, AckOutcome::Acked);
    assert_eq!(report.kept, [0, 3]);
    // The three frames, in this order, and no other byte.
    assert_eq!(
        receiver.written,
        [expected_poll(), expected_set(1, 1), expected_set(0, 3)]
    );
    // The receiver ends with the values it started with.
    assert_eq!(receiver.ram, [0, 3]);
    // The file holds the stream: whole frames of RAWX and SFRBX, no bad checksum.
    assert_eq!(report.bytes, out.len() as u64);
    let counts = count_frames(&out);
    assert!(counts.frames[&RXM_RAWX] > 0 && counts.frames[&RXM_SFRBX] > 0);
    assert_eq!(counts.bad_checksums, 0);
}

#[test]
fn recorder_takes_the_valget_answer_before_or_after_the_ack() {
    for mode in [
        GetMode::AnswerThenAck,
        GetMode::AckThenAnswer,
        GetMode::AckThenLateAnswer,
    ] {
        let mut receiver = FakeReceiver::new([2, 7]);
        receiver.get_mode = mode;
        let mut out = Vec::new();
        let report = record(&mut receiver, &mut out, &test_config()).expect("record");
        assert_eq!(report.kept, [2, 7]);
        assert_eq!(
            receiver.written,
            [expected_poll(), expected_set(1, 1), expected_set(2, 7)]
        );
        assert_eq!(receiver.ram, [2, 7]);
    }
}

#[test]
fn recorder_stops_with_the_poll_only_on_a_bad_valget() {
    // (mode, a part of the error text)
    let cases = [
        (GetMode::Silent, "no VALGET answer"),
        (GetMode::Nak, "rejected the poll"),
        (GetMode::WrongLayer, "no VALGET answer"),
        (GetMode::MissingKey, "no U1 value"),
    ];
    for (mode, text) in cases {
        let mut receiver = FakeReceiver::new([0, 0]);
        receiver.get_mode = mode;
        let mut out = Vec::new();
        let error = record(&mut receiver, &mut out, &test_config()).unwrap_err();
        assert!(error.contains(text), "{error}");
        assert!(error.contains("valget_ack="), "{error}");
        assert!(
            error.contains("no setting was written (only the VALGET poll)"),
            "{error}"
        );
        assert!(!error.contains("nothing was written"), "{error}");
        assert_eq!(receiver.written, [expected_poll()], "{error}");
        assert!(out.is_empty());
    }
}

#[test]
fn recorder_error_text_names_the_valget_outcome() {
    let cases = [
        (GetMode::Silent, "valget_ack=NoAnswer"),
        (GetMode::Nak, "valget_ack=Rejected"),
        (GetMode::WrongLayer, "valget_ack=Acked"),
        (GetMode::MissingKey, "valget_ack=Acked"),
    ];
    for (mode, text) in cases {
        let mut receiver = FakeReceiver::new([0, 0]);
        receiver.get_mode = mode;
        let error = record(&mut receiver, &mut Vec::new(), &test_config()).unwrap_err();
        assert!(error.contains(text), "{error}");
    }
}

#[test]
fn recorder_rejected_valset_leaves_the_receiver_alone() {
    let mut receiver = FakeReceiver::new([0, 0]);
    receiver.reject_valset = true;
    let mut out = Vec::new();
    let error = record(&mut receiver, &mut out, &test_config()).unwrap_err();
    assert!(error.contains("rejected"), "{error}");
    assert_eq!(receiver.written, [expected_poll(), expected_set(1, 1)]);
    assert!(out.is_empty());
}

#[test]
fn recorder_sends_no_restore_after_a_port_error_and_says_the_ram_state() {
    // The port breaks while both outputs stream. After the error no write works and no
    // restore frame can reach the link.
    let mut receiver = FakeReceiver::new([2, 0]);
    receiver.break_while_streaming = true;
    let mut out = Vec::new();
    let error = record(&mut receiver, &mut out, &test_config()).unwrap_err();
    assert!(error.contains("device removed"), "{error}");
    assert!(error.contains("RAM layer"), "{error}");
    assert!(error.contains("power cycle"), "{error}");
    assert!(error.contains("restore not sent"), "{error}");
    assert_eq!(receiver.written, [expected_poll(), expected_set(1, 1)]);
    // The receiver still has both outputs on: only a power cycle clears that.
    assert_eq!(receiver.ram, [1, 1]);
}

#[test]
fn recorder_sends_no_restore_when_the_wait_for_the_enable_ack_fails() {
    let mut receiver = FakeReceiver::new([2, 0]);
    receiver.break_on_enable = true;
    let mut out = Vec::new();
    let error = record(&mut receiver, &mut out, &test_config()).unwrap_err();
    assert!(error.contains("device removed"), "{error}");
    assert!(error.contains("RAM layer"), "{error}");
    assert!(error.contains("power cycle"), "{error}");
    assert_eq!(receiver.written, [expected_poll(), expected_set(1, 1)]);
    assert!(out.is_empty());
}

#[test]
fn recorder_gives_the_values_back_after_a_log_file_error() {
    let mut receiver = FakeReceiver::new([2, 5]);
    let error = record(&mut receiver, &mut FailingWriter, &test_config()).unwrap_err();
    assert!(error.contains("write of the log file"), "{error}");
    assert!(error.contains("disk full"), "{error}");
    // The real restore path: the VALSET with the kept values, and its ACK.
    assert!(error.contains("restore_ack=Acked"), "{error}");
    assert_eq!(
        receiver.written,
        [expected_poll(), expected_set(1, 1), expected_set(2, 5)]
    );
    assert_eq!(receiver.ram, [2, 5]);
}

#[test]
fn recorder_gives_the_values_back_at_once_when_the_enable_has_no_answer() {
    let mut receiver = FakeReceiver::new([4, 9]);
    receiver.silent_enable = true;
    let mut out = Vec::new();
    let error = record(&mut receiver, &mut out, &test_config()).unwrap_err();
    assert!(error.contains("no ACK for the VALSET"), "{error}");
    // The ACK of the restore cannot be told from a late ACK of the enable (R2-1).
    assert!(
        error.contains("restore sent; its ACK cannot be told"),
        "{error}"
    );
    // The restore was sent before any recording, and nothing was recorded.
    assert_eq!(
        receiver.written,
        [expected_poll(), expected_set(1, 1), expected_set(4, 9)]
    );
    assert!(out.is_empty());
    assert_eq!(receiver.ram, [4, 9]);
}

// R2-1 of RR-44: after an enable with no answer, the ACK of the restore cannot be told
// from the late ACK of the enable (3.9). The fake receiver sends the ACK of the enable
// after the timeout and gives the restore no ACK of its own.
#[test]
fn recorder_does_not_call_a_late_enable_ack_the_restore_ack() {
    let mut receiver = FakeReceiver::new([4, 9]);
    receiver.late_enable_ack = true;
    let error = record(&mut receiver, &mut Vec::new(), &test_config()).unwrap_err();
    assert!(error.contains("no ACK for the VALSET"), "{error}");
    assert!(
        error.contains("restore sent; its ACK cannot be told from a late ACK of the enable (3.9)"),
        "{error}"
    );
    assert!(!error.contains("restore_ack=Acked"), "{error}");
    assert!(error.contains(RAM_NOTE), "{error}");
}

// M1 of the review of RR-59: a late ACK-NAK of the enable is not the NAK of the restore
// either (same class and id, 3.9).
#[test]
fn recorder_does_not_call_a_late_enable_nak_the_restore_nak() {
    let mut receiver = FakeReceiver::new([4, 9]);
    receiver.late_enable_nak = true;
    let error = record(&mut receiver, &mut Vec::new(), &test_config()).unwrap_err();
    assert!(
        error.contains("restore sent; its ACK cannot be told from a late ACK of the enable (3.9)"),
        "{error}"
    );
    assert!(!error.contains("restore_ack=Rejected"), "{error}");
    assert!(error.contains(RAM_NOTE), "{error}");
}

// M2 of the review of RR-59 (R2-3): a write error of the poll. Nothing reaches the
// link, and the text names the unknown outcome and says that no setting was written.
#[test]
fn recorder_poll_write_error_says_no_setting_was_written() {
    let mut receiver = FakeReceiver::new([0, 0]);
    receiver.broken = true;
    let error = record(&mut receiver, &mut Vec::new(), &test_config()).unwrap_err();
    assert!(error.contains("valget_ack=unknown"), "{error}");
    assert!(error.contains("device removed"), "{error}");
    assert!(
        error.contains("no setting was written (only the VALGET poll)"),
        "{error}"
    );
    assert!(receiver.written.is_empty());
}

// N5 of the review of RR-59: the port is gone after the ACK of the poll; the text keeps
// the outcome that was seen.
#[test]
fn recorder_read_error_after_the_poll_ack_names_the_outcome() {
    let mut receiver = FakeReceiver::new([0, 0]);
    receiver.get_mode = GetMode::AckThenBreak;
    let error = record(&mut receiver, &mut Vec::new(), &test_config()).unwrap_err();
    assert!(error.contains("valget_ack=Acked"), "{error}");
    assert!(error.contains("device removed"), "{error}");
    assert!(error.contains("no setting was written"), "{error}");
    assert_eq!(receiver.written, [expected_poll()]);
}

// R2-2 of RR-44: the text of the log-file error names the RAM state unless the restore
// has its ACK-ACK.
#[test]
fn recorder_log_file_error_names_the_ram_state_unless_the_restore_is_acked() {
    let mut receiver = FakeReceiver::new([2, 5]);
    let error = record(&mut receiver, &mut FailingWriter, &test_config()).unwrap_err();
    assert!(error.contains("restore_ack=Acked"), "{error}");
    assert!(!error.contains(RAM_NOTE), "{error}");

    let mut receiver = FakeReceiver::new([2, 5]);
    receiver.silent_restore = true;
    let error = record(&mut receiver, &mut FailingWriter, &test_config()).unwrap_err();
    assert!(error.contains("restore_ack=NoAnswer"), "{error}");
    assert!(error.contains(RAM_NOTE), "{error}");

    let mut receiver = FakeReceiver::new([2, 5]);
    receiver.reject_restore = true;
    let error = record(&mut receiver, &mut FailingWriter, &test_config()).unwrap_err();
    assert!(error.contains("restore_ack=Rejected"), "{error}");
    assert!(error.contains(RAM_NOTE), "{error}");
}

// R2-2 of RR-44: the end-of-span check of the restore names the RAM state.
#[test]
fn restore_check_names_the_ram_state_unless_acked() {
    assert_eq!(check_restore_acked(AckOutcome::Acked), Ok(()));
    for outcome in [AckOutcome::NoAnswer, AckOutcome::Rejected] {
        let error = check_restore_acked(outcome).unwrap_err();
        assert!(
            error.contains(&format!("restore_ack={outcome:?}")),
            "{error}"
        );
        assert!(error.contains(RAM_NOTE), "{error}");
    }
}

#[test]
fn session_never_writes_a_refused_frame() {
    let [rawx, _] = recorder_keys();
    let bbr = Layers {
        ram: true,
        bbr: true,
        flash: false,
    };
    let frame = valset(bbr, &[(rawx, u1(1))]).unwrap();
    let mut receiver = FakeReceiver::new([0, 0]);
    let mut session = Session::new(&mut receiver, Duration::from_millis(30));
    assert!(session.send(&frame).is_err());
    assert!(receiver.written.is_empty());
}

#[test]
fn recorder_bytes_are_spelled_out() {
    // The enable frame and the poll, byte by byte, so that a change shows in a diff.
    //
    // The checksum is the 8-bit Fletcher sum of class, id, length and payload
    // (UBX-22008968 R01, 3.4): A is the sum of the bytes modulo 256, B is the sum of the
    // running values of A modulo 256. Worked by hand.
    //
    // Enable, 18 bytes `06 8a 0e 00 00 01 00 00 a7 02 91 20 01 34 02 91 20 01`:
    //   running A: 06 90 9e 9e 9e 9f 9f 9f 46 48 d9 f9 fa 2e 30 c1 e1 e2
    //   A = e2. The 18 running values add up to 2697 (decimal); 2697 modulo 256 = 137 =
    //   0x89, so B = 89.
    // Poll, 16 bytes `06 8b 0c 00 00 00 00 00 a7 02 91 20 34 02 91 20`:
    //   running A: 06 91 9d 9d 9d 9d 9d 9d 44 46 d7 f7 2b 2d be de
    //   A = de. The 16 running values add up to 2193 (decimal); 2193 modulo 256 = 145 =
    //   0x91, so B = 91.
    let mut enable = vec![
        0xb5, 0x62, 0x06, 0x8a, 0x0e, 0x00, 0x00, 0x01, 0x00, 0x00, 0xa7, 0x02, 0x91, 0x20, 0x01,
        0x34, 0x02, 0x91, 0x20, 0x01,
    ];
    enable.extend_from_slice(&[0xe2, 0x89]);
    assert_eq!(enable_frame().to_bytes(), enable);
    let mut poll = vec![
        0xb5, 0x62, 0x06, 0x8b, 0x0c, 0x00, 0x00, 0x00, 0x00, 0x00, 0xa7, 0x02, 0x91, 0x20, 0x34,
        0x02, 0x91, 0x20,
    ];
    poll.extend_from_slice(&[0xde, 0x91]);
    assert_eq!(poll_frame().to_bytes(), poll);
    // The separate Fletcher routine above agrees with the hand sums.
    assert_eq!(fletcher(&enable[2..enable.len() - 2]), [0xe2, 0x89]);
    assert_eq!(fletcher(&poll[2..poll.len() - 2]), [0xde, 0x91]);
}

#[test]
fn log_counts_bad_checksums_and_skipped_bytes() {
    let good = Frame::new(0x02, 0x15, vec![1, 2, 3]).unwrap().to_bytes();
    let mut bad = good.clone();
    let last = bad.len() - 1;
    bad[last] ^= 0xff;
    let mut data = b"junk".to_vec();
    data.extend_from_slice(&good);
    data.extend_from_slice(&bad);
    let counts = count_frames(&data);
    assert_eq!(counts.frames[&RXM_RAWX], 1);
    assert_eq!(counts.bad_checksums, 1);
    assert!(counts.skipped_bytes >= 4);
}

#[test]
fn record_name_stays_in_its_folder() {
    assert!(valid_record_name("zedf9p_20261205"));
    assert!(valid_record_name("a-b_C9"));
    for bad in ["", "../x", "a/b", "a.b", "a b", "a\\b"] {
        assert!(!valid_record_name(bad), "{bad:?}");
    }
}

#[test]
fn log_path_decision_follows_the_exit_code_of_git() {
    // `git check-ignore -q`: 0 ignored, 1 not ignored, 128 fatal. A fatal error allows
    // the file only for a folder outside every work tree (R2-4 of RR-44).
    for outside in [false, true] {
        assert_eq!(log_path_decision(Some(0), outside), Ok(()));
        let tracked = log_path_decision(Some(1), outside).unwrap_err();
        assert!(tracked.contains("Q3"), "{tracked}");
        for other in [Some(2), Some(127), Some(255), None] {
            assert!(log_path_decision(other, outside).is_err(), "{other:?}");
        }
    }
    assert_eq!(log_path_decision(Some(128), true), Ok(()));
    assert!(log_path_decision(Some(128), false).is_err());
}

// The folder of the next tests is the workspace root, with the ignored name `notes.md`
// (the rule `*.md` of `.gitignore`) and the tracked-looking name `log.ubx`.
#[test]
fn log_path_check_refuses_a_path_that_git_would_track() {
    // Needs `git` and a checkout (CI has both).
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    assert_eq!(
        check_log_path_ignored(&root, &root.join("notes.md")),
        Ok(())
    );
    let error = check_log_path_ignored(&root, &root.join("log.ubx")).unwrap_err();
    assert!(error.contains("Q3"), "{error}");
}

// R2-4 of RR-44: a relative folder must not make Git read the file path twice. The test
// runs in the folder of the crate, so `../..` is the workspace root.
#[test]
fn log_path_check_works_with_a_relative_folder() {
    let folder = Path::new("../..");
    assert_eq!(
        check_log_path_ignored(folder, &folder.join("notes.md")),
        Ok(())
    );
    let error = check_log_path_ignored(folder, &folder.join("log.ubx")).unwrap_err();
    assert!(error.contains("Q3"), "{error}");
}

// R2-4 of RR-44: a folder in no repository allows the file (exit code 128, and
// `rev-parse` says "not a git repository"); a path with no file name is refused.
#[test]
fn log_path_check_allows_a_folder_outside_every_repository() {
    // The folder of temporary files is outside a repository on the CI machines.
    let folder = std::env::temp_dir();
    assert!(folder_is_outside_repository(&folder));
    assert_eq!(
        check_log_path_ignored(&folder, &folder.join("x.ubx")),
        Ok(())
    );
    // A folder inside the work tree is not outside.
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    assert!(!folder_is_outside_repository(&root));
    assert!(check_log_path_ignored(&root, Path::new("..")).is_err());
    // N4 of the review of RR-59: a file in another folder is refused, also when the
    // name alone would be ignored (`notes.md` in the root).
    let other = root.join("crates").join("notes.md");
    let error = check_log_path_ignored(&root, &other).unwrap_err();
    assert!(error.contains("is not in the folder"), "{error}");
}

#[test]
fn ram_note_names_the_ram_layer_and_the_power_cycle() {
    assert!(RAM_NOTE.contains("RAM layer"));
    assert!(RAM_NOTE.contains("power cycle"));
    assert!(RAM_NOTE.contains("6.7"));
}
