//! Checks on a real u-blox receiver (Q4 of the GUI epic).
//!
//! Only the coordinator runs these tests, with the receiver connected. They are
//! ignored by default; no one else runs them with `--ignored`.

use std::time::{Duration, Instant};

use rtklib2_stream::serial::{SerialPort, SerialSettings};

/// Name of the environment variable with the path of the receiver port.
const PORT_VARIABLE: &str = "RTKLIB2_RECEIVER_PORT";

/// UBX-MON-VER poll: sync chars B5 62, class 0A, id 04, length 0, checksum 0E 34
/// (UBX-22008968 R01, UBX-MON-VER; the bytes got a valid answer on 2026-12-05).
const MON_VER_POLL: [u8; 8] = [0xB5, 0x62, 0x0A, 0x04, 0x00, 0x00, 0x0E, 0x34];

/// Start of a UBX-MON-VER frame: sync chars, class, id.
const MON_VER_HEADER: [u8; 4] = [0xB5, 0x62, 0x0A, 0x04];

/// Bytes of a UBX frame before the payload: 2 sync chars, class, id, 2 length bytes.
const FRAME_HEAD_LEN: usize = 6;

/// Bytes of the checksum at the end of a UBX frame.
const FRAME_CHECKSUM_LEN: usize = 2;

/// Size of `swVersion` in UBX-MON-VER (UBX-22008968 R01).
const SW_VERSION_LEN: usize = 30;

/// Size of `hwVersion` in UBX-MON-VER (UBX-22008968 R01).
const HW_VERSION_LEN: usize = 10;

/// Size of one `extension` entry in UBX-MON-VER (UBX-22008968 R01).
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
    port.write_all(&MON_VER_POLL).expect("write the poll");

    let start = Instant::now();
    let mut data: Vec<u8> = Vec::new();
    let mut buffer = [0u8; 512];
    let mut frame: Option<Vec<u8>> = None;
    while start.elapsed() < READ_WINDOW && frame.is_none() {
        let count = port.read(&mut buffer).expect("read the port");
        data.extend_from_slice(&buffer[..count]);
        if let Some(at) = data
            .windows(MON_VER_HEADER.len())
            .position(|w| w == MON_VER_HEADER)
            && data.len() >= at + FRAME_HEAD_LEN
        {
            let length = usize::from(u16::from_le_bytes([data[at + 4], data[at + 5]]));
            let total = FRAME_HEAD_LEN + length + FRAME_CHECKSUM_LEN;
            if data.len() >= at + total {
                frame = Some(data[at..at + total].to_vec());
            }
        }
    }
    let frame = frame.expect("no complete MON-VER frame in the read window");
    let payload = &frame[FRAME_HEAD_LEN..frame.len() - FRAME_CHECKSUM_LEN];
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
