//! A serial port with typed settings.
//!
//! The frame is fixed to the UART frame of u-blox receivers: 8 data bits, no parity,
//! 1 stop bit, no flow control. Only the baud rate and the read timeout are settings.

use std::time::Duration;

use serial2::{CharSize, FlowControl, Parity, StopBits};

use crate::Error;

/// Default baud rate: the factory value of UART1 of a u-blox F9 receiver
/// (UBX-22008968 R01, section 6.9.31, CFG-UART1-BAUDRATE and Table 107).
const DEFAULT_BAUD_RATE: u32 = 38_400;

/// Default read timeout. This is a start value that is not tested on a receiver.
const DEFAULT_READ_TIMEOUT: Duration = Duration::from_millis(50);

/// Settings of a serial port.
///
/// The frame is fixed: 8 data bits, no parity, 1 stop bit, no flow control.
///
/// The default is 38400 baud (the factory value of UART1 of a u-blox F9 receiver,
/// UBX-22008968 R01, section 6.9.31 and Table 107) and a read timeout of 50 ms (a
/// start value that is not tested on a receiver).
#[non_exhaustive]
#[derive(Clone, Debug, PartialEq)]
pub struct SerialSettings {
    /// Baud rate in bits per second.
    pub baud_rate: u32,
    /// How long [`SerialPort::read`] waits for data before it returns `Ok(0)`.
    pub read_timeout: Duration,
}

impl Default for SerialSettings {
    /// 38400 baud (UBX-22008968 R01, section 6.9.31 and Table 107) and a read
    /// timeout of 50 ms (a start value that is not tested on a receiver).
    fn default() -> Self {
        SerialSettings {
            baud_rate: DEFAULT_BAUD_RATE,
            read_timeout: DEFAULT_READ_TIMEOUT,
        }
    }
}

/// Lists the serial ports of the computer, sorted by name.
///
/// The text of an entry is the path (or the name) that [`SerialPort::open`] takes.
/// The list may be empty.
///
/// # Errors
///
/// Returns [`Error::Io`] when the platform does not support the listing or the
/// listing fails.
pub fn available_ports() -> Result<Vec<String>, Error> {
    let mut ports: Vec<String> = serial2::SerialPort::available_ports()?
        .into_iter()
        .map(|path| path.to_string_lossy().into_owned())
        .collect();
    ports.sort();
    Ok(ports)
}

/// An open serial port.
///
/// Reading and writing take `&self`, so one thread can read while another one writes.
///
/// On macOS and iOS the crate `serial2` sets the speed with the IOSSIOSPEED ioctl,
/// which a pseudo terminal does not accept. So a pseudo terminal cannot be opened
/// there; real ports (for example USB CDC) are the use case.
#[derive(Debug)]
pub struct SerialPort {
    inner: serial2::SerialPort,
    path: String,
}

impl SerialPort {
    /// Opens the port at `path` with `settings`.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Io`] when the port does not exist, cannot be opened or
    /// refuses the settings.
    ///
    /// # Example
    ///
    /// ```no_run
    /// use rtklib2_stream::serial::{available_ports, SerialPort, SerialSettings};
    ///
    /// # fn main() -> Result<(), rtklib2_stream::Error> {
    /// let ports = available_ports()?;
    /// if let Some(path) = ports.first() {
    ///     let port = SerialPort::open(path, &SerialSettings::default())?;
    ///     let mut buffer = [0u8; 256];
    ///     let count = port.read(&mut buffer)?;
    ///     println!("{count} bytes: {:02x?}", &buffer[..count]);
    ///     port.write_all(&[0xB5, 0x62])?;
    /// }
    /// # Ok(())
    /// # }
    /// ```
    pub fn open(path: &str, settings: &SerialSettings) -> Result<SerialPort, Error> {
        let baud_rate = settings.baud_rate;
        let mut inner = serial2::SerialPort::open(path, move |mut port: serial2::Settings| {
            port.set_raw();
            port.set_baud_rate(baud_rate)?;
            port.set_char_size(CharSize::Bits8);
            port.set_parity(Parity::None);
            port.set_stop_bits(StopBits::One);
            port.set_flow_control(FlowControl::None);
            Ok(port)
        })?;
        inner.set_read_timeout(settings.read_timeout)?;
        Ok(SerialPort {
            inner,
            path: path.to_owned(),
        })
    }

    /// Reads bytes into `buffer` and returns how many were read.
    ///
    /// - `Ok(n)` with `n > 0`: data.
    /// - `Ok(0)`: the read timeout ended with no data, or `buffer` is empty, or the
    ///   wait was interrupted (`ErrorKind::Interrupted`). The caller reads again.
    /// - End of file (device removed, other end closed; on Windows a broken pipe)
    ///   is an error of kind `ErrorKind::UnexpectedEof`, never `Ok(0)`.
    ///
    /// After any `Err` the port is gone: drop it and open it again.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Io`] for end of file and for every other failure of the read
    /// except the timeout and the interruption.
    pub fn read(&self, buffer: &mut [u8]) -> Result<usize, Error> {
        map_read_result(buffer.len(), self.inner.read(buffer))
    }

    /// Writes all of `bytes`. Writing 0 bytes is `Ok`.
    ///
    /// The write has a timeout of 3 s (serial2 0.2.39, `src/sys/mod.rs` line 13).
    ///
    /// # Errors
    ///
    /// Returns [`Error::Io`] when the write fails. A part of the bytes may have been
    /// sent already (serial2 0.2.39, `src/serial_port.rs` line 225). After an error
    /// the port is gone, as for [`SerialPort::read`].
    pub fn write_all(&self, bytes: &[u8]) -> Result<(), Error> {
        Ok(self.inner.write_all(bytes)?)
    }

    /// The path that the port was opened with.
    pub fn path(&self) -> &str {
        &self.path
    }
}

/// Maps the result of the read of serial2 to the contract of [`SerialPort::read`].
///
/// Source (serial2 0.2.39): on unix `read` returns the result of `read(2)` after
/// `poll`, and a timeout is `ErrorKind::TimedOut` (`src/sys/unix/mod.rs` lines
/// 246-263), so `Ok(0)` for a non-empty buffer is end of file; on Windows a
/// `BrokenPipe` of a read is mapped to `Ok(0)` (`src/sys/windows/mod.rs` lines
/// 235-236 and 385-391). `poll` does not retry EINTR, so `Interrupted` may come.
fn map_read_result(buffer_len: usize, result: std::io::Result<usize>) -> Result<usize, Error> {
    use std::io::ErrorKind;
    match result {
        Ok(0) if buffer_len > 0 => Err(Error::Io(std::io::Error::new(
            ErrorKind::UnexpectedEof,
            "end of file on the serial port",
        ))),
        Ok(count) => Ok(count),
        Err(error) if matches!(error.kind(), ErrorKind::TimedOut | ErrorKind::Interrupted) => Ok(0),
        Err(error) => Err(Error::Io(error)),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // Source: UBX-22008968 R01, section 6.9.31 and Table 107 (UART1 default 38400
    // baud); 50 ms is the start value of the task RR-16 and is untested on a receiver.
    #[test]
    fn default_settings() {
        let settings = SerialSettings::default();
        assert_eq!(settings.baud_rate, 38_400);
        assert_eq!(settings.read_timeout, Duration::from_millis(50));
    }

    // The rustdoc of `SerialPort` claims `Send + Sync` (serial2 0.2.39 `SerialPort`).
    #[test]
    fn serial_port_is_send_and_sync() {
        fn assert_send_sync<T: Send + Sync>() {}
        assert_send_sync::<SerialPort>();
    }

    // Hand-made results; source of the cases: serial2 0.2.39
    // `src/sys/unix/mod.rs` 246-263 and `src/sys/windows/mod.rs` 235-236.
    #[test]
    fn map_read_result_cases() {
        use std::io::{Error as IoError, ErrorKind};
        // Data.
        assert!(matches!(map_read_result(8, Ok(5)), Ok(5)));
        // End of file with a non-empty buffer.
        match map_read_result(8, Ok(0)) {
            Err(Error::Io(error)) => assert_eq!(error.kind(), ErrorKind::UnexpectedEof),
            other => panic!("unexpected {other:?}"),
        }
        // Empty buffer.
        assert!(matches!(map_read_result(0, Ok(0)), Ok(0)));
        // Timeout and interruption.
        let timed_out = Err(IoError::from(ErrorKind::TimedOut));
        assert!(matches!(map_read_result(8, timed_out), Ok(0)));
        let interrupted = Err(IoError::from(ErrorKind::Interrupted));
        assert!(matches!(map_read_result(8, interrupted), Ok(0)));
        // Any other error.
        let other = Err(IoError::from(ErrorKind::BrokenPipe));
        match map_read_result(8, other) {
            Err(Error::Io(error)) => assert_eq!(error.kind(), ErrorKind::BrokenPipe),
            other => panic!("unexpected {other:?}"),
        }
    }

    #[test]
    fn open_of_missing_path_is_an_error() {
        let result = SerialPort::open(
            "/nonexistent/rtklib2-stream-test-port",
            &SerialSettings::default(),
        );
        assert!(matches!(result, Err(Error::Io(_))));
    }

    // The listing must work on every CI system; the list may be empty
    // (serial2 0.2.39: Windows returns an empty list when the registry key is missing).
    #[test]
    fn listing_ports_works() {
        let ports = available_ports().unwrap();
        let mut sorted = ports.clone();
        sorted.sort();
        assert_eq!(ports, sorted);
    }

    // Pseudo terminal tests, Linux only: on macOS and iOS serial2 0.2.39 sets the speed
    // with the IOSSIOSPEED ioctl, which a pseudo terminal does not accept (ENOTTY).
    // Source of the expected behavior: docs and source of serial2 0.2.39: `pair()` is a
    // connected pair of pseudo terminals, `read` returns `ErrorKind::TimedOut` when the
    // read timeout ends.
    #[cfg(target_os = "linux")]
    mod pty {
        use std::os::unix::io::AsRawFd;
        use std::time::Instant;

        use super::*;

        /// How long a pty test waits for data or for the error.
        const DEADLINE: Duration = Duration::from_secs(2);

        /// The raw end `a` of a pair, the second end `b` (kept open so that the pair
        /// stays connected), and our port opened on the path of `b`.
        fn open_pair() -> (serial2::SerialPort, serial2::SerialPort, SerialPort) {
            let (mut a, b) = serial2::SerialPort::pair().expect("pair of pseudo terminals");
            a.set_read_timeout(DEFAULT_READ_TIMEOUT).expect("timeout");
            let path = std::fs::read_link(format!("/proc/self/fd/{}", b.as_raw_fd()))
                .expect("path of the second end");
            let ours = SerialPort::open(
                path.to_str().expect("path text"),
                &SerialSettings::default(),
            )
            .expect("open of the pty path");
            (a, b, ours)
        }

        #[test]
        fn pty_bytes_arrive_in_order() {
            let (a, _b, ours) = open_pair();
            // Bytes written on the other end are read by our port.
            let sent: Vec<u8> = (0..=255).collect();
            a.write_all(&sent).unwrap();
            let mut received = Vec::new();
            let mut buffer = [0u8; 64];
            let start = Instant::now();
            while received.len() < sent.len() {
                assert!(start.elapsed() < DEADLINE, "data is missing");
                let count = ours.read(&mut buffer).unwrap();
                received.extend_from_slice(&buffer[..count]);
            }
            assert_eq!(received, sent);
            // Bytes written by our port are read on the other end.
            ours.write_all(&sent).unwrap();
            let mut received = Vec::new();
            let start = Instant::now();
            while received.len() < sent.len() {
                assert!(start.elapsed() < DEADLINE, "data is missing");
                match a.read(&mut buffer) {
                    Ok(count) => received.extend_from_slice(&buffer[..count]),
                    Err(error) if error.kind() == std::io::ErrorKind::TimedOut => (),
                    Err(error) => panic!("read failed: {error}"),
                }
            }
            assert_eq!(received, sent);
        }

        #[test]
        fn pty_read_without_data_returns_zero() {
            let (_a, _b, ours) = open_pair();
            let mut buffer = [0u8; 16];
            assert_eq!(ours.read(&mut buffer).unwrap(), 0);
        }

        // Source: serial2 0.2.39 `src/sys/unix/mod.rs` 246-263: a hang-up gives
        // `Ok(0)` from `read(2)` or an OS error such as EIO. Either must reach the
        // caller as `Err`, never as `Ok(0)` for ever.
        #[test]
        fn pty_hang_up_gives_an_error() {
            let (a, b, ours) = open_pair();
            drop(a);
            drop(b);
            let mut buffer = [0u8; 16];
            let start = Instant::now();
            loop {
                match ours.read(&mut buffer) {
                    Err(Error::Io(error)) => {
                        println!("hang-up result: kind {:?}, {error}", error.kind());
                        break;
                    }
                    Ok(count) => {
                        assert!(start.elapsed() < DEADLINE, "no error after the hang-up");
                        assert_eq!(count, 0, "no data was sent");
                    }
                }
            }
        }

        #[test]
        fn pty_write_of_no_bytes_is_ok() {
            let (_a, _b, ours) = open_pair();
            ours.write_all(&[]).unwrap();
        }
    }
}
