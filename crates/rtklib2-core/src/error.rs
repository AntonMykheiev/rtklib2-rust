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
    /// An option of the RTK engine is not valid: for example the number of frequencies is
    /// not 1 to 4, the number of iterations is 0, or a number is not finite or is negative
    /// where it must not be. There is no C message: C does not check these options.
    InvalidOptions,
    /// The base station has no observation for the epoch. C: "no base station observation
    /// data for rtk", `src/rtkpos.c:2413`.
    NoBaseObservations,
    /// The base station position is not known. C: "initial base station position error",
    /// `src/rtkpos.c:2016`.
    BasePositionUnknown,
    /// The rover position is not known. C: "rover initial position error",
    /// `src/rtkpos.c:2080`.
    RoverPositionUnknown,
    /// The base observations are too old or too new. C: "age of differential error",
    /// `src/rtkpos.c:2032`. `age` is the time difference in s.
    AgeOfDifferential {
        /// Time difference between the rover and the base epoch (s).
        age: f64,
    },
    /// Rover and base have no satellite in common. C: "no common satellite",
    /// `src/rtkpos.c:2039`.
    NoCommonSatellites,
    /// Fewer than 4 double differences. C: "not enough double-differenced residual",
    /// `src/rtkpos.c:2097`. `count` is the number of double differences.
    TooFewDoubleDifferences {
        /// Number of double differences that the epoch has.
        count: usize,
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
            Error::InvalidOptions => f.write_str("invalid options"),
            Error::NoBaseObservations => f.write_str("no base station observation data"),
            Error::BasePositionUnknown => f.write_str("base station position is not known"),
            Error::RoverPositionUnknown => f.write_str("rover position is not known"),
            Error::AgeOfDifferential { age } => {
                write!(f, "age of differential error: {age:.1} s")
            }
            Error::NoCommonSatellites => f.write_str("no common satellite"),
            Error::TooFewDoubleDifferences { count } => {
                write!(f, "not enough double differences: {count}")
            }
        }
    }
}

impl core::error::Error for Error {}

#[cfg(test)]
mod tests {
    use super::*;
    use alloc::string::ToString;

    /// The text of each variant that the RTK engine adds.
    #[test]
    fn the_rtk_errors_have_a_text() {
        assert_eq!(Error::InvalidOptions.to_string(), "invalid options");
        assert_eq!(
            Error::NoBaseObservations.to_string(),
            "no base station observation data"
        );
        assert_eq!(
            Error::BasePositionUnknown.to_string(),
            "base station position is not known"
        );
        assert_eq!(
            Error::RoverPositionUnknown.to_string(),
            "rover position is not known"
        );
        assert_eq!(
            Error::AgeOfDifferential { age: 31.25 }.to_string(),
            "age of differential error: 31.2 s"
        );
        assert_eq!(Error::NoCommonSatellites.to_string(), "no common satellite");
        assert_eq!(
            Error::TooFewDoubleDifferences { count: 3 }.to_string(),
            "not enough double differences: 3"
        );
    }
}
