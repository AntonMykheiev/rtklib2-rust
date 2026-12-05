use std::fmt;

/// Error of the crate `rtklib2-core`.
#[non_exhaustive]
#[derive(Clone, Debug, PartialEq)]
pub enum Error {
    /// A calendar time or a GPS week time is outside the valid range.
    InvalidTime,
    /// A satellite system, PRN number or satellite id is not valid.
    InvalidSatellite,
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Error::InvalidTime => f.write_str("invalid time"),
            Error::InvalidSatellite => f.write_str("invalid satellite"),
        }
    }
}

impl std::error::Error for Error {}
