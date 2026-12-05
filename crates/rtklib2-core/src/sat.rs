// Derived from RTKLIB-EX (commit 62d4677), Copyright (c) 2007-2020, T. Takasu. BSD 2-Clause license, see LICENSE.

//! Navigation systems and satellites.
//!
//! The C library packs system and PRN into one satellite number (`satno`,
//! `src/rtkcmn.c:398`). Here a [`Satellite`] holds the [`System`] and the PRN, and the
//! derived order of `Satellite` is the order of the C satellite numbers.

use crate::Error;
use std::fmt;
use std::ops::RangeInclusive;
use std::str::FromStr;

/// PRN range of GPS. C: `MINPRNGPS`, `MAXPRNGPS`, `src/rtklib.h:167-168`.
const GPS_PRNS: RangeInclusive<u8> = 1..=32;

/// PRN range of GLONASS (slot numbers). C: `MINPRNGLO`, `MAXPRNGLO`, `src/rtklib.h:173-174`.
const GLONASS_PRNS: RangeInclusive<u8> = 1..=27;

/// PRN range of Galileo. C: `MINPRNGAL`, `MAXPRNGAL`, `src/rtklib.h:184-185`.
const GALILEO_PRNS: RangeInclusive<u8> = 1..=36;

/// PRN range of QZSS. C: `MINPRNQZS`, `MAXPRNQZS`, `src/rtklib.h:195-196`.
const QZSS_PRNS: RangeInclusive<u8> = 193..=202;

/// PRN range of BeiDou. C: `MINPRNCMP`, `MAXPRNCMP`, `src/rtklib.h:210-211`.
const BEIDOU_PRNS: RangeInclusive<u8> = 1..=50;

/// PRN range of NavIC (IRNSS). C: `MINPRNIRN`, `MAXPRNIRN`, `src/rtklib.h:221-222`.
const NAVIC_PRNS: RangeInclusive<u8> = 1..=14;

/// PRN range of SBAS. C: `MINPRNSBS`, `MAXPRNSBS`, `src/rtklib.h:244-245`.
const SBAS_PRNS: RangeInclusive<u8> = 120..=158;

/// Number added to the number of a text id `Snn` to get the SBAS PRN.
/// C: `prn+=100`, `satid2no`, `src/rtkcmn.c:497`.
const SBAS_ID_OFFSET: u32 = 100;

/// A satellite navigation system. The order is the order of the C satellite numbers
/// (`satno`, `src/rtkcmn.c:398`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum System {
    /// GPS. C: `SYS_GPS`, `src/rtklib.h:130`.
    Gps,
    /// GLONASS. C: `SYS_GLO`.
    Glonass,
    /// Galileo. C: `SYS_GAL`.
    Galileo,
    /// QZSS. C: `SYS_QZS`.
    Qzss,
    /// BeiDou. C: `SYS_CMP`.
    BeiDou,
    /// NavIC (IRNSS). C: `SYS_IRN`.
    Navic,
    /// SBAS. C: `SYS_SBS`, `src/rtklib.h:131`.
    Sbas,
}

impl System {
    /// The system letter of a satellite id: `G R E J C I S`. C: `satid2no`,
    /// `src/rtkcmn.c:475`, and `satno2id`, `src/rtkcmn.c:508`.
    pub fn letter(self) -> char {
        match self {
            System::Gps => 'G',
            System::Glonass => 'R',
            System::Galileo => 'E',
            System::Qzss => 'J',
            System::BeiDou => 'C',
            System::Navic => 'I',
            System::Sbas => 'S',
        }
    }

    /// The system of a system letter, or `None` for any other character. The C
    /// letter `L` (LEO) is not supported and gives `None`. C: `satid2no`,
    /// `src/rtkcmn.c:475`.
    pub fn from_letter(c: char) -> Option<System> {
        match c {
            'G' => Some(System::Gps),
            'R' => Some(System::Glonass),
            'E' => Some(System::Galileo),
            'J' => Some(System::Qzss),
            'C' => Some(System::BeiDou),
            'I' => Some(System::Navic),
            'S' => Some(System::Sbas),
            _ => None,
        }
    }

    /// The valid PRN numbers of the system, as the C library numbers them.
    fn prns(self) -> RangeInclusive<u8> {
        match self {
            System::Gps => GPS_PRNS,
            System::Glonass => GLONASS_PRNS,
            System::Galileo => GALILEO_PRNS,
            System::Qzss => QZSS_PRNS,
            System::BeiDou => BEIDOU_PRNS,
            System::Navic => NAVIC_PRNS,
            System::Sbas => SBAS_PRNS,
        }
    }

    /// Number that is added to the number of a text id `Xnn` to get the PRN.
    /// C: `prn+=MINPRN???-1` and `prn+=100`, `satid2no`, `src/rtkcmn.c:490-497`.
    fn id_offset(self) -> u32 {
        match self {
            System::Sbas => SBAS_ID_OFFSET,
            _ => u32::from(*self.prns().start()) - 1,
        }
    }
}

/// A satellite: a system and a PRN number.
///
/// `prn` is the number of the C library: for QZSS 193 to 202 and for SBAS 120 to 158.
/// The derived order is the order of the C satellite numbers (`satno`,
/// `src/rtkcmn.c:398`): GPS, GLONASS, Galileo, QZSS, BeiDou, NavIC, SBAS.
///
/// The text form is the C satellite id: `satno2id` (`src/rtkcmn.c:508`) for
/// [`Display`](fmt::Display) and `satid2no` (`src/rtkcmn.c:475`) for [`FromStr`].
///
/// ```
/// use rtklib2_core::sat::{Satellite, System};
///
/// let sat = Satellite::new(System::Qzss, 193)?;
/// assert_eq!(sat.to_string(), "J01");
/// assert_eq!("S20".parse::<Satellite>()?, Satellite::new(System::Sbas, 120)?);
/// assert!(Satellite::new(System::Gps, 33).is_err());
/// # Ok::<(), rtklib2_core::Error>(())
/// ```
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct Satellite {
    system: System,
    prn: u8,
}

impl Satellite {
    /// Makes a satellite. C: `satno`, `src/rtkcmn.c:398`.
    ///
    /// `prn` is the C PRN (QZSS 193 to 202, SBAS 120 to 158).
    /// Returns [`Error::InvalidSatellite`] when `prn` is outside the range of the system.
    pub fn new(system: System, prn: u8) -> Result<Satellite, Error> {
        if system.prns().contains(&prn) {
            Ok(Satellite { system, prn })
        } else {
            Err(Error::InvalidSatellite)
        }
    }

    /// The system of the satellite.
    pub fn system(self) -> System {
        self.system
    }

    /// The PRN of the satellite, as the C library numbers it: QZSS 193 to 202 and
    /// SBAS 120 to 158.
    pub fn prn(self) -> u8 {
        self.prn
    }
}

impl fmt::Display for Satellite {
    /// The C satellite id of `satno2id` (`src/rtkcmn.c:508`): `G%02d`, `R%02d`,
    /// `E%02d`, `J%02d` (PRN - 192), `C%02d`, `I%02d`, and for SBAS the PRN with
    /// `%03d` and no letter.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if self.system == System::Sbas {
            write!(f, "{:03}", self.prn)
        } else {
            let number = self.prn - self.system.prns().start() + 1;
            write!(f, "{}{:02}", self.system.letter(), number)
        }
    }
}

impl FromStr for Satellite {
    type Err = Error;

    /// Reads a satellite id. C: `satid2no`, `src/rtkcmn.c:475`.
    ///
    /// A text that starts with a digit is a PRN number of GPS (1 to 32), SBAS (120 to
    /// 158) or QZSS (193 to 202). Any other text is a system letter and a number
    /// (`G05`, `G 5`, `J01`, `S20`). Blanks before the id, between the letter and the
    /// number and after the id are skipped.
    ///
    /// Difference from C: `sscanf` ignores any text after the number; this function
    /// returns [`Error::InvalidSatellite`] for it, and also for a sign, for a number
    /// that does not fit, for the letter `L` (LEO) and for an empty text.
    fn from_str(s: &str) -> Result<Satellite, Error> {
        let s = s.trim();
        let first = s.chars().next().ok_or(Error::InvalidSatellite)?;
        if first.is_ascii_digit() {
            let prn = parse_number(s)?;
            let system = [System::Gps, System::Sbas, System::Qzss]
                .into_iter()
                .find(|sys| u8::try_from(prn).is_ok_and(|p| sys.prns().contains(&p)))
                .ok_or(Error::InvalidSatellite)?;
            let prn = u8::try_from(prn).map_err(|_| Error::InvalidSatellite)?;
            return Satellite::new(system, prn);
        }
        let system = System::from_letter(first).ok_or(Error::InvalidSatellite)?;
        let number = parse_number(s[first.len_utf8()..].trim_start())?;
        let prn = number
            .checked_add(system.id_offset())
            .and_then(|p| u8::try_from(p).ok())
            .ok_or(Error::InvalidSatellite)?;
        Satellite::new(system, prn)
    }
}

/// Reads a text of decimal digits only. An error for an empty text, another character
/// or a value that does not fit.
fn parse_number(s: &str) -> Result<u32, Error> {
    if s.is_empty() || !s.bytes().all(|b| b.is_ascii_digit()) {
        return Err(Error::InvalidSatellite);
    }
    s.parse().map_err(|_| Error::InvalidSatellite)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sat(system: System, prn: u8) -> Satellite {
        Satellite::new(system, prn).unwrap()
    }

    // Source of all expected values: reference/RTKLIB-EX/src/rtkcmn.c:398-530
    // (satno, satid2no, satno2id) and src/rtklib.h:167-245 (PRN ranges).

    /// rtklib.h:167-245: first and last PRN of each system.
    const RANGES: [(System, u8, u8); 7] = [
        (System::Gps, 1, 32),
        (System::Glonass, 1, 27),
        (System::Galileo, 1, 36),
        (System::Qzss, 193, 202),
        (System::BeiDou, 1, 50),
        (System::Navic, 1, 14),
        (System::Sbas, 120, 158),
    ];

    /// rtkcmn.c:398-425 satno: first and last PRN are valid, the numbers just outside are not.
    #[test]
    fn new_checks_the_prn_range() {
        for (system, first, last) in RANGES {
            assert!(Satellite::new(system, first).is_ok(), "{system:?} first");
            assert!(Satellite::new(system, last).is_ok(), "{system:?} last");
            assert_eq!(
                Satellite::new(system, first - 1),
                Err(Error::InvalidSatellite),
                "{system:?} below"
            );
            assert_eq!(
                Satellite::new(system, last + 1),
                Err(Error::InvalidSatellite),
                "{system:?} above"
            );
        }
        // rtkcmn.c:400 `prn<=0` is an error.
        assert_eq!(Satellite::new(System::Gps, 0), Err(Error::InvalidSatellite));
        assert_eq!(
            Satellite::new(System::Sbas, u8::MAX),
            Err(Error::InvalidSatellite)
        );
    }

    /// rtkcmn.c:475-501 satid2no.
    #[test]
    fn parse_accepted_ids() {
        let gps5 = sat(System::Gps, 5);
        for id in ["G05", "G 5", " 5", "5", "G5", "  G05", "G05  "] {
            assert_eq!(id.parse::<Satellite>(), Ok(gps5), "{id:?}");
        }
        let sbas120 = sat(System::Sbas, 120);
        for id in ["120", "S20"] {
            assert_eq!(id.parse::<Satellite>(), Ok(sbas120), "{id:?}");
        }
        let qzss193 = sat(System::Qzss, 193);
        for id in ["193", "J01"] {
            assert_eq!(id.parse::<Satellite>(), Ok(qzss193), "{id:?}");
        }
        assert_eq!("R27".parse(), Ok(sat(System::Glonass, 27)));
        assert_eq!("E36".parse(), Ok(sat(System::Galileo, 36)));
        assert_eq!("C50".parse(), Ok(sat(System::BeiDou, 50)));
        assert_eq!("I14".parse(), Ok(sat(System::Navic, 14)));
        assert_eq!("J10".parse(), Ok(sat(System::Qzss, 202)));
        assert_eq!("S58".parse(), Ok(sat(System::Sbas, 158)));
        assert_eq!("158".parse(), Ok(sat(System::Sbas, 158)));
        assert_eq!("202".parse(), Ok(sat(System::Qzss, 202)));
    }

    /// rtkcmn.c:475-501 satid2no: `L01` is LEO (not supported), `X01` is no system,
    /// "" does not scan, `G33` is outside the GPS range.
    #[test]
    fn parse_rejected_ids() {
        for id in [
            "",
            " ",
            "L01",
            "X01",
            "G33",
            "G0",
            "G",
            "R28",
            "E37",
            "J11",
            "C51",
            "I15",
            "S19",
            "S59",
            "0",
            "33",
            "119",
            "159",
            "192",
            "203",
            "256",
            "G-1",
            "G+5",
            "5x",
            "G05x",
            "G5 5",
            "g05",
            "99999999999999999999",
            "G99999999999999999999",
            "é",
        ] {
            assert_eq!(
                id.parse::<Satellite>(),
                Err(Error::InvalidSatellite),
                "{id:?}"
            );
        }
    }

    /// rtkcmn.c:508-521 satno2id.
    #[test]
    fn display_gives_the_c_id() {
        assert_eq!(sat(System::Gps, 5).to_string(), "G05");
        assert_eq!(sat(System::Qzss, 193).to_string(), "J01");
        assert_eq!(sat(System::Sbas, 120).to_string(), "120");
        assert_eq!(sat(System::BeiDou, 50).to_string(), "C50");
        assert_eq!(sat(System::Glonass, 1).to_string(), "R01");
        assert_eq!(sat(System::Galileo, 36).to_string(), "E36");
        assert_eq!(sat(System::Navic, 14).to_string(), "I14");
    }

    /// Display and parse agree for every valid satellite.
    #[test]
    fn display_parse_round_trip() {
        for (system, first, last) in RANGES {
            for prn in first..=last {
                let s = sat(system, prn);
                assert_eq!(s.to_string().parse::<Satellite>(), Ok(s));
            }
        }
    }

    /// rtkcmn.c:398-425 satno: the satellite number grows in the order GPS, GLONASS,
    /// Galileo, QZSS, BeiDou, NavIC, SBAS.
    #[test]
    fn order_is_the_order_of_satno() {
        let ordered = [
            sat(System::Gps, 32),
            sat(System::Glonass, 1),
            sat(System::Galileo, 1),
            sat(System::Qzss, 193),
            sat(System::BeiDou, 1),
            sat(System::Navic, 1),
            sat(System::Sbas, 120),
        ];
        assert!(ordered.windows(2).all(|w| w[0] < w[1]));
        let mut shuffled = [
            ordered[5], ordered[2], ordered[6], ordered[0], ordered[4], ordered[3], ordered[1],
        ];
        shuffled.sort();
        assert_eq!(shuffled, ordered);
        // Inside a system the PRN decides.
        assert!(sat(System::Gps, 4) < sat(System::Gps, 5));
    }

    /// rtkcmn.c:489-499 and 508-521: the letters.
    #[test]
    fn letters_round_trip() {
        for (system, _, _) in RANGES {
            assert_eq!(System::from_letter(system.letter()), Some(system));
        }
        assert_eq!(System::Gps.letter(), 'G');
        assert_eq!(System::Qzss.letter(), 'J');
        assert_eq!(System::from_letter('L'), None);
        assert_eq!(System::from_letter('g'), None);
    }

    #[test]
    fn accessors() {
        let s = sat(System::Qzss, 200);
        assert_eq!((s.system(), s.prn()), (System::Qzss, 200));
    }
}
