//! Recording of the raw byte stream of the receiver to a file.
//!
//! The file holds every byte that was read from the port, unchanged and in order. It
//! is a raw log that `convbin -r ubx` can read.

use std::fs::OpenOptions;
use std::io::{self, BufWriter, Write};
use std::path::{Path, PathBuf};
use std::time::{SystemTime, UNIX_EPOCH};

use rtklib2_core::time::Time;

/// Start of the default file name.
const FILE_NAME_PREFIX: &str = "ubx_";

/// Extension of the default file name, with the dot.
const FILE_NAME_EXTENSION: &str = ".ubx";

/// File name when the system clock gives no usable time.
const FALLBACK_FILE_NAME: &str = "ubx_log.ubx";

/// Year, month, day, hour, minute and second of the time 0 of the system clock
/// (1970-01-01 00:00:00 UTC).
const UNIX_EPOCH_CALENDAR: [f64; 6] = [1970.0, 1.0, 1.0, 0.0, 0.0, 0.0];

/// The time at `unix_seconds` whole seconds after 1970-01-01 00:00:00 UTC.
///
/// `Time` counts whole seconds since the same origin, so the calendar functions of
/// `Time` give the UTC date and clock time of a system clock reading.
pub(crate) fn time_from_unix_seconds(unix_seconds: u64) -> Option<Time> {
    let origin = Time::from_calendar(UNIX_EPOCH_CALENDAR).ok()?;
    Some(origin + unix_seconds as f64)
}

/// The default file name for the system clock now (UTC, second resolution). It is
/// [`FALLBACK_FILE_NAME`] when the clock gives no usable time.
pub(crate) fn default_file_name_now() -> String {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .ok()
        .and_then(|elapsed| time_from_unix_seconds(elapsed.as_secs()))
        .map_or_else(|| FALLBACK_FILE_NAME.to_owned(), default_file_name)
}

/// The default file name `ubx_YYYYMMDD_HHMMSS.ubx` for `time` (UTC).
pub(crate) fn default_file_name(time: Time) -> String {
    let calendar = time.to_calendar();
    format!(
        "{FILE_NAME_PREFIX}{:04.0}{:02.0}{:02.0}_{:02.0}{:02.0}{:02.0}{FILE_NAME_EXTENSION}",
        calendar[0], calendar[1], calendar[2], calendar[3], calendar[4], calendar[5]
    )
}

/// Writes the bytes of the stream to a sink.
pub(crate) struct Recorder {
    sink: Box<dyn Write + Send>,
    path: PathBuf,
    written: u64,
}

impl Recorder {
    /// Creates the file at `path` and records into it. An existing file is an error
    /// and stays as it is.
    pub(crate) fn create(path: &Path) -> io::Result<Recorder> {
        let file = OpenOptions::new().write(true).create_new(true).open(path)?;
        Ok(Recorder::from_writer(
            Box::new(BufWriter::new(file)),
            path.to_path_buf(),
        ))
    }

    /// Records into `sink`; `path` is only the name that the program shows.
    pub(crate) fn from_writer(sink: Box<dyn Write + Send>, path: PathBuf) -> Recorder {
        Recorder {
            sink,
            path,
            written: 0,
        }
    }

    /// The path that the recorder shows to the user.
    pub(crate) fn path(&self) -> &Path {
        &self.path
    }

    /// Number of bytes written so far.
    pub(crate) fn bytes_written(&self) -> u64 {
        self.written
    }

    /// Appends `bytes` to the file.
    pub(crate) fn write(&mut self, bytes: &[u8]) -> io::Result<()> {
        self.sink.write_all(bytes)?;
        self.written += bytes.len() as u64;
        Ok(())
    }

    /// Flushes the sink and returns the number of bytes written.
    pub(crate) fn finish(mut self) -> io::Result<u64> {
        self.sink.flush()?;
        Ok(self.written)
    }
}

/// A sink that keeps its bytes where a test can read them.
#[cfg(test)]
pub(crate) mod test_support {
    use std::io::{self, Write};
    use std::sync::{Arc, Mutex};

    /// Shared byte buffer that implements `Write`.
    #[derive(Clone, Default)]
    pub(crate) struct SharedSink(pub(crate) Arc<Mutex<Vec<u8>>>);

    impl Write for SharedSink {
        fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
            self.0
                .lock()
                .map_err(|_| io::Error::other("poisoned"))?
                .extend_from_slice(bytes);
            Ok(bytes.len())
        }
        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }
}

#[cfg(test)]
mod tests {
    use super::test_support::SharedSink;
    use super::*;

    // Expected text: the date 2026-12-05 09:08:07 written by hand as
    // year 2026, month 12, day 05, hour 09, minute 08, second 07.
    #[test]
    fn default_name_of_a_known_time() {
        let time = Time::from_calendar([2026.0, 12.0, 5.0, 9.0, 8.0, 7.0]).unwrap();
        assert_eq!(default_file_name(time), "ubx_20261205_090807.ubx");
    }

    // Known fact: the Unix time 1_000_000_000 is 2001-09-09 01:46:40 UTC; the Unix
    // time 0 is 1970-01-01 00:00:00 UTC.
    #[test]
    fn unix_seconds_give_utc_names() {
        assert_eq!(
            default_file_name(time_from_unix_seconds(0).unwrap()),
            "ubx_19700101_000000.ubx"
        );
        assert_eq!(
            default_file_name(time_from_unix_seconds(1_000_000_000).unwrap()),
            "ubx_20010909_014640.ubx"
        );
    }

    #[test]
    fn file_holds_exactly_the_bytes_in_order_after_stop() {
        let sink = SharedSink::default();
        let mut recorder = Recorder::from_writer(Box::new(sink.clone()), PathBuf::from("x"));
        let mut expected = Vec::new();
        for piece in [&[0xb5u8, 0x62][..], &[], &[0x0a, 0x04, 0x00], &[0xff; 300]] {
            recorder.write(piece).unwrap();
            expected.extend_from_slice(piece);
        }
        assert_eq!(recorder.bytes_written(), expected.len() as u64);
        assert_eq!(recorder.finish().unwrap(), expected.len() as u64);
        assert_eq!(*sink.0.lock().unwrap(), expected);
    }

    #[test]
    fn real_file_holds_the_bytes_after_finish() {
        let path = std::env::temp_dir().join(format!(
            "rtklib2_gui_recorder_test_{}.ubx",
            std::process::id()
        ));
        let mut recorder = Recorder::create(&path).unwrap();
        recorder.write(b"abc").unwrap();
        recorder.write(&[0, 1, 2]).unwrap();
        assert_eq!(recorder.path(), path.as_path());
        recorder.finish().unwrap();
        let content = std::fs::read(&path).unwrap();
        std::fs::remove_file(&path).unwrap();
        assert_eq!(content, b"abc\x00\x01\x02");
    }

    #[test]
    fn existing_file_is_not_overwritten() {
        let path = std::env::temp_dir().join(format!(
            "rtklib2_gui_recorder_existing_{}.ubx",
            std::process::id()
        ));
        std::fs::write(&path, b"old bytes").unwrap();
        let result = Recorder::create(&path);
        let content = std::fs::read(&path).unwrap();
        std::fs::remove_file(&path).unwrap();
        assert_eq!(
            result.err().map(|e| e.kind()),
            Some(io::ErrorKind::AlreadyExists)
        );
        assert_eq!(content, b"old bytes");
    }

    #[test]
    fn create_in_a_missing_folder_is_an_error() {
        let path = std::env::temp_dir()
            .join("rtklib2_gui_missing_folder_for_test")
            .join("x.ubx");
        assert!(Recorder::create(&path).is_err());
    }
}
