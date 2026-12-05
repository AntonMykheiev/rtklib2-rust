//! Checks on a real u-blox receiver (Q4 of the GUI epic).
//!
//! Only the coordinator runs these tests, with the receiver connected. They are
//! ignored by default; no one else runs them with `--ignored`.

use std::time::{Duration, Instant};

use rtklib2_formats::ubx::{Frame, FrameReader};
use rtklib2_stream::serial::{SerialPort, SerialSettings};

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
