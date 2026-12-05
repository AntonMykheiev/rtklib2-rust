//! Checks on a real u-blox receiver (Q4 of the GUI epic).
//!
//! Only the coordinator runs these tests, with the receiver connected. They are
//! ignored by default; no one else runs them with `--ignored`.

use std::collections::BTreeMap;
use std::io::Write;
use std::time::{Duration, Instant};

use rtklib2_formats::ubx::cfg::{
    AckOutcome, AckWaiter, DEFAULT_ACK_TIMEOUT, KeyId, Layer, Layers, RawValue, ValGet, ValueSize,
    keys, valget, valset,
};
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
// Safety rules of the operator, kept in one place:
//
// - A frame that the recorder writes to the receiver is a UBX-CFG-VALGET poll of the
//   RAM layer or a UBX-CFG-VALSET to the RAM layer only. Every other frame is refused
//   by `check_allowed` before it reaches the port (`Session::send`).
// - The keys of these frames are `RECORDER_KEYS` and no other: the output rate of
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

/// The only layers of every UBX-CFG-VALSET that the recorder sends: RAM only. The
/// RAM layer is lost at power off (UBX-22008968 R01, 6.3).
const RECORDER_LAYERS: Layers = Layers {
    ram: true,
    bbr: false,
    flash: false,
};

/// The layer of the VALGET poll: RAM (3.10.25).
const RECORDER_GET_LAYER: Layer = Layer::Ram;

/// The `layers` byte of a VALSET with only the RAM bit (3.10.26.1).
const RAM_LAYER_MASK: u8 = 0x01;

/// The `layer` byte of a VALGET of the RAM layer (3.10.25).
const RAM_GET_LAYER_BYTE: u8 = 0x00;

/// Class of UBX-CFG (3.10).
const CFG_CLASS: u8 = 0x06;

/// Id of UBX-CFG-VALSET (3.10.26).
const VALSET_ID: u8 = 0x8a;

/// Id of UBX-CFG-VALGET (3.10.25).
const VALGET_ID: u8 = 0x8b;

/// Size of the fixed start of a VALSET or VALGET request: version, layer or layers, and
/// two more bytes (3.10.25.1, 3.10.26.1).
const REQUEST_HEADER_LEN: usize = 4;

/// Size of a Key ID (6.2).
const KEY_LEN: usize = 4;

/// Size of the value of a key of type U1 (6.2).
const U1_LEN: usize = 1;

/// The `version` of a request without transaction (3.10.25.1, 3.10.26.1).
const REQUEST_VERSION: u8 = 0;

/// The value that switches an output on: one message per navigation epoch (6.9.11).
const OUTPUT_ON: u64 = 1;

/// The keys that the recorder may write and poll: the USB output rates of UBX-RXM-RAWX
/// and UBX-RXM-SFRBX (CFG-MSGOUT, 6.9.11). Nothing else is ever sent.
fn recorder_keys() -> [KeyId; 2] {
    [
        keys::MSGOUT_UBX_RXM_RAWX_USB.id,
        keys::MSGOUT_UBX_RXM_SFRBX_USB.id,
    ]
}

/// A value of a key of type U1.
fn u1(bits: u64) -> RawValue {
    RawValue::new(ValueSize::One, bits).expect("a U1 value fits in one byte")
}

/// The poll of the current values of the recorder keys in the RAM layer.
fn poll_frame() -> Frame {
    valget(RECORDER_GET_LAYER, 0, &recorder_keys()).expect("the poll has two keys")
}

/// The VALSET that sets the recorder keys to these values, in the RAM layer only.
fn set_frame(values: [RawValue; 2]) -> Frame {
    let [rawx, sfrbx] = recorder_keys();
    valset(RECORDER_LAYERS, &[(rawx, values[0]), (sfrbx, values[1])])
        .expect("two U1 items in the RAM layer")
}

/// The VALSET that switches both outputs on.
fn enable_frame() -> Frame {
    set_frame([u1(OUTPUT_ON), u1(OUTPUT_ON)])
}

/// Checks that `frame` is allowed to go to the receiver: a VALGET poll of the RAM layer
/// or a VALSET to the RAM layer only, with items of the recorder keys of type U1 only.
/// This reads the bytes of the payload by itself and does not use the encoder.
fn check_allowed(frame: &Frame) -> Result<(), String> {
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
trait Link {
    /// Reads bytes; `Ok(0)` means no data now.
    fn read(&mut self, buffer: &mut [u8]) -> Result<usize, String>;
    /// Writes all bytes.
    fn write_all(&mut self, bytes: &[u8]) -> Result<(), String>;
}

/// The serial port as a [`Link`].
struct PortLink(SerialPort);

impl Link for PortLink {
    fn read(&mut self, buffer: &mut [u8]) -> Result<usize, String> {
        self.0.read(buffer).map_err(|error| error.to_string())
    }

    fn write_all(&mut self, bytes: &[u8]) -> Result<(), String> {
        self.0.write_all(bytes).map_err(|error| error.to_string())
    }
}

/// The settings of one recording.
struct RecordConfig {
    /// How long the recording runs.
    span: Duration,
    /// How long the recorder waits for an ACK.
    ack_timeout: Duration,
}

/// What the recorder reports.
#[derive(Debug)]
struct RecordReport {
    /// Outcome of the VALGET poll (printed, not asserted: `untested` on the receiver).
    valget_ack: AckOutcome,
    /// Outcome of the VALSET that switched the outputs on.
    enable_ack: AckOutcome,
    /// Outcome of the VALSET that gave the kept values back.
    restore_ack: AckOutcome,
    /// Bytes written to the file.
    bytes: u64,
}

/// One connection with the frame reader and the ACK waiter. The only way to write to
/// the receiver is [`Session::send`], and it checks every frame with [`check_allowed`].
struct Session<'a, L: Link> {
    link: &'a mut L,
    reader: FrameReader,
    waiter: AckWaiter,
    start: Instant,
}

impl<'a, L: Link> Session<'a, L> {
    fn new(link: &'a mut L, ack_timeout: Duration) -> Session<'a, L> {
        Session {
            link,
            reader: FrameReader::new(),
            waiter: AckWaiter::new(ack_timeout),
            start: Instant::now(),
        }
    }

    /// Sends an allowed frame and starts the wait for its ACK.
    fn send(&mut self, frame: &Frame) -> Result<(), String> {
        check_allowed(frame)?;
        if !self.waiter.ready(self.start.elapsed()) {
            return Err("the previous message has no answer yet".into());
        }
        self.waiter
            .sent(frame, self.start.elapsed())
            .map_err(|error| format!("{error:?}"))?;
        self.link.write_all(&frame.to_bytes())
    }

    /// Reads until the waiter gives an outcome. Every frame goes to `on_frame` first.
    fn await_outcome(&mut self, mut on_frame: impl FnMut(&Frame)) -> Result<AckOutcome, String> {
        let mut buffer = [0u8; 4096];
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

    /// Reads the kept values of the recorder keys from the RAM layer.
    fn keep_values(&mut self) -> Result<(AckOutcome, [RawValue; 2]), String> {
        self.send(&poll_frame())?;
        let mut answer: Option<ValGet> = None;
        let outcome = self.await_outcome(|frame| {
            if let Some(Ok(get)) = frame.decode::<ValGet>() {
                answer = Some(get);
            }
        })?;
        let answer = answer.ok_or("no VALGET answer: nothing was written")?;
        if answer.layer != Layer::Ram {
            return Err(format!("the VALGET answer is of layer {:?}", answer.layer));
        }
        let find = |key: KeyId| {
            answer
                .items
                .iter()
                .find(|(id, _)| *id == key)
                .map(|(_, value)| *value)
                .filter(|value| value.size() == ValueSize::One)
                .ok_or_else(|| {
                    format!("the VALGET answer has no U1 value of {:#010x}", key.value())
                })
        };
        let [rawx, sfrbx] = recorder_keys();
        Ok((outcome, [find(rawx)?, find(sfrbx)?]))
    }

    /// Gives the kept values back (RAM layer) and waits for the ACK.
    fn restore(&mut self, kept: [RawValue; 2]) -> Result<AckOutcome, String> {
        self.send(&set_frame(kept))?;
        self.await_outcome(|_| {})
    }
}

/// Records the raw stream of the receiver into `out` for `config.span`.
///
/// Steps: poll the two keys (RAM), switch both outputs on (RAM), write every byte read
/// for the span, give the kept values back (RAM). After the outputs were switched on,
/// the kept values go back on every way out, also after an error.
fn record(
    link: &mut impl Link,
    out: &mut impl Write,
    config: &RecordConfig,
) -> Result<RecordReport, String> {
    let mut session = Session::new(link, config.ack_timeout);
    let (valget_ack, kept) = session.keep_values()?;

    session.send(&enable_frame())?;
    let enable_ack = session.await_outcome(|_| {}).inspect_err(|_| {
        let _ = session.restore(kept);
    })?;
    if enable_ack == AckOutcome::Rejected {
        return Err("the receiver rejected the VALSET (ACK-NAK); nothing changed".into());
    }

    let mut bytes = 0u64;
    let recording = session.start.elapsed();
    let mut buffer = [0u8; 4096];
    let result = loop {
        if session.start.elapsed() - recording >= config.span {
            break Ok(());
        }
        match session.link.read(&mut buffer) {
            Ok(count) => {
                if let Err(error) = out.write_all(&buffer[..count]) {
                    break Err(format!("write of the log file: {error}"));
                }
                bytes += count as u64;
            }
            Err(error) => break Err(format!("read of the port: {error}")),
        }
    };
    let restore_ack = match (session.restore(kept), result) {
        (Ok(ack), Ok(())) => ack,
        (restored, Err(error)) => return Err(format!("{error}; restore: {restored:?}")),
        (Err(error), Ok(())) => return Err(format!("restore failed: {error}")),
    };
    if enable_ack == AckOutcome::NoAnswer {
        return Err("no ACK for the VALSET that switched the outputs on".into());
    }
    Ok(RecordReport {
        valget_ack,
        enable_ack,
        restore_ack,
        bytes,
    })
}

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
    for chunk in data.chunks(4096) {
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
         valget_ack={:?} enable_ack={:?} restore_ack={:?}",
        data.len(),
        per_message.join(", "),
        counts.bad_checksums,
        counts.skipped_bytes,
        report.valget_ack,
        report.enable_ack,
        report.restore_ack,
    );

    assert_eq!(report.bytes, data.len() as u64);
    assert_eq!(report.enable_ack, AckOutcome::Acked);
    assert_eq!(report.restore_ack, AckOutcome::Acked);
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

/// A receiver in memory: it answers CFG frames like the receiver (ACK-ACK, or VALGET
/// answer and ACK-ACK) and sends RAWX and SFRBX frames while both outputs are on.
struct FakeReceiver {
    inbox: VecDeque<u8>,
    written: Vec<Vec<u8>>,
    parser: FrameReader,
    ram: [u8; 2],
    reject_valset: bool,
    silent_valget: bool,
    fail_reads_after_enable: bool,
    streamed_bytes: usize,
}

impl FakeReceiver {
    fn new(ram: [u8; 2]) -> FakeReceiver {
        FakeReceiver {
            inbox: VecDeque::new(),
            written: Vec::new(),
            parser: FrameReader::new(),
            ram,
            reject_valset: false,
            silent_valget: false,
            fail_reads_after_enable: false,
            streamed_bytes: 0,
        }
    }

    fn push_frame(&mut self, class: u8, id: u8, payload: Vec<u8>) {
        self.inbox
            .extend(Frame::new(class, id, payload).unwrap().to_bytes());
    }

    fn streaming(&self) -> bool {
        self.ram == [1, 1]
    }
}

impl Link for FakeReceiver {
    fn read(&mut self, buffer: &mut [u8]) -> Result<usize, String> {
        if self.streaming() && self.fail_reads_after_enable && self.streamed_bytes > 0 {
            return Err("device removed".into());
        }
        if self.inbox.is_empty() && self.streaming() {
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
        self.written.push(bytes.to_vec());
        self.parser.push(bytes);
        while let Some(frame) = self.parser.next_frame() {
            let ack_payload = vec![frame.class(), frame.id()];
            match frame.id() {
                VALGET_ID => {
                    if self.silent_valget {
                        continue;
                    }
                    let mut payload = vec![0x01, 0x00, 0x00, 0x00];
                    payload.extend_from_slice(&RAWX_KEY);
                    payload.push(self.ram[0]);
                    payload.extend_from_slice(&SFRBX_KEY);
                    payload.push(self.ram[1]);
                    self.push_frame(CFG_CLASS, VALGET_ID, payload);
                    self.push_frame(0x05, 0x01, ack_payload);
                }
                VALSET_ID if self.reject_valset => self.push_frame(0x05, 0x00, ack_payload),
                VALSET_ID => {
                    let data = &frame.payload()[REQUEST_HEADER_LEN..];
                    for item in data.chunks(5) {
                        if item[..4] == RAWX_KEY {
                            self.ram[0] = item[4];
                        } else if item[..4] == SFRBX_KEY {
                            self.ram[1] = item[4];
                        }
                    }
                    self.push_frame(0x05, 0x01, ack_payload);
                }
                _ => {}
            }
        }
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
fn recorder_stops_without_a_write_when_valget_has_no_answer() {
    let mut receiver = FakeReceiver::new([0, 0]);
    receiver.silent_valget = true;
    let mut out = Vec::new();
    let error = record(&mut receiver, &mut out, &test_config()).unwrap_err();
    assert!(error.contains("no VALGET answer"), "{error}");
    assert_eq!(receiver.written, [expected_poll()]);
    assert!(out.is_empty());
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
fn recorder_gives_the_values_back_after_a_read_error() {
    let mut receiver = FakeReceiver::new([2, 0]);
    receiver.fail_reads_after_enable = true;
    let mut out = Vec::new();
    let error = record(&mut receiver, &mut out, &test_config()).unwrap_err();
    assert!(error.contains("device removed"), "{error}");
    // The restore frame was sent after the error, with the kept values.
    assert_eq!(receiver.written.last().unwrap(), &expected_set(2, 0));
    assert_eq!(receiver.ram, [2, 0]);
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
    // Checksums computed by `fletcher` above (an independent code path).
    let mut enable = vec![
        0xb5, 0x62, 0x06, 0x8a, 0x0e, 0x00, 0x00, 0x01, 0x00, 0x00, 0xa7, 0x02, 0x91, 0x20, 0x01,
        0x34, 0x02, 0x91, 0x20, 0x01,
    ];
    enable.extend_from_slice(&fletcher(&enable[2..]));
    assert_eq!(enable_frame().to_bytes(), enable);
    let mut poll = vec![
        0xb5, 0x62, 0x06, 0x8b, 0x0c, 0x00, 0x00, 0x00, 0x00, 0x00, 0xa7, 0x02, 0x91, 0x20, 0x34,
        0x02, 0x91, 0x20,
    ];
    poll.extend_from_slice(&fletcher(&poll[2..]));
    assert_eq!(poll_frame().to_bytes(), poll);
    // The checksums as printed by the first run, checked here as literals.
    assert_eq!(enable[enable.len() - 2..], [0xe2, 0x89]);
    assert_eq!(poll[poll.len() - 2..], [0xde, 0x91]);
}
