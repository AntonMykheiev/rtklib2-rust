use std::fmt;

/// Error of the crate `rtklib2-formats`.
///
/// Line numbers start at 1.
#[non_exhaustive]
#[derive(Debug)]
pub enum Error {
    /// A file or a stream could not be read or written.
    Io(std::io::Error),
    /// A header line is not valid, or the header is not complete.
    Header {
        /// Line number in the file.
        line: usize,
        /// What is wrong.
        reason: &'static str,
    },
    /// A data line is not valid.
    Record {
        /// Line number in the file.
        line: usize,
        /// What is wrong.
        reason: &'static str,
    },
    /// The RINEX version is not supported by the reader.
    UnsupportedVersion {
        /// The version of the file.
        version: f64,
    },
    /// The RINEX file type is not the type that the reader reads.
    WrongFileType {
        /// The file type letter of the file (a blank when the line has none).
        found: char,
    },
    /// A UBX message cannot be read or built.
    Ubx {
        /// Class of the message.
        class: u8,
        /// Id of the message.
        id: u8,
        /// What is wrong.
        reason: &'static str,
    },
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Error::Io(error) => write!(f, "read error: {error}"),
            Error::Header { line, reason } => write!(f, "header line {line}: {reason}"),
            Error::Record { line, reason } => write!(f, "record line {line}: {reason}"),
            Error::UnsupportedVersion { version } => {
                write!(f, "unsupported RINEX version {version}")
            }
            Error::WrongFileType { found } => write!(f, "wrong RINEX file type '{found}'"),
            Error::Ubx { class, id, reason } => {
                write!(f, "UBX message {class:#04x} {id:#04x}: {reason}")
            }
        }
    }
}

impl std::error::Error for Error {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Error::Io(error) => Some(error),
            _ => None,
        }
    }
}

impl From<std::io::Error> for Error {
    fn from(error: std::io::Error) -> Error {
        Error::Io(error)
    }
}
