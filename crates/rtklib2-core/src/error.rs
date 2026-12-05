use core::fmt;

/// Error of the crate `rtklib2-core`.
#[non_exhaustive]
#[derive(Clone, Debug, PartialEq)]
pub enum Error {
    /// A calendar time or a GPS week time is outside the valid range.
    InvalidTime,
    /// A satellite system, PRN number or satellite id is not valid.
    InvalidSatellite,
    /// The epoch has no observation of a system that the engine uses.
    NoObservations,
    /// Too few satellites are usable: fewer than 3 plus one clock state for each system
    /// group with a used satellite (GPS and SBAS are one group). `used` is the number of
    /// satellites that the last iteration used.
    TooFewSatellites {
        /// Number of satellites that the last iteration used.
        used: usize,
    },
    /// The normal matrix of the least squares problem cannot be inverted.
    SingularMatrix,
    /// The iteration did not converge within the limit.
    NotConverged,
    /// The solution has a bad satellite geometry: the GDOP is not above 0 or is
    /// above the limit. `gdop` is `None` when the GDOP cannot be computed.
    BadGeometry {
        /// The GDOP of the used satellites.
        gdop: Option<f64>,
    },
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Error::InvalidTime => f.write_str("invalid time"),
            Error::InvalidSatellite => f.write_str("invalid satellite"),
            Error::NoObservations => f.write_str("no observations"),
            Error::TooFewSatellites { used } => {
                write!(f, "too few satellites: {used} used")
            }
            Error::SingularMatrix => f.write_str("singular matrix"),
            Error::NotConverged => f.write_str("iteration did not converge"),
            Error::BadGeometry { gdop: Some(gdop) } => {
                write!(f, "bad satellite geometry: GDOP {gdop:.1}")
            }
            Error::BadGeometry { gdop: None } => {
                f.write_str("bad satellite geometry: GDOP not available")
            }
        }
    }
}

impl core::error::Error for Error {}
