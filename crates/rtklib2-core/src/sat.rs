// Derived from RTKLIB-EX (commit 62d4677), Copyright (c) 2007-2020, T. Takasu. BSD 2-Clause license, see LICENSE.

//! Navigation systems and satellites.
//!
//! The C library packs system and PRN into one satellite number (`satno`,
//! `src/rtkcmn.c:398`). Here a [`Satellite`] holds the [`System`] and the PRN, and the
//! derived order of `Satellite` is the order of the C satellite numbers.

use crate::Error;
use core::fmt;
use core::ops::RangeInclusive;
use core::str::FromStr;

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
///
/// The enum is `non_exhaustive`: a later version can add a system, so a `match` on a
/// system outside this crate needs a `_` arm.
#[non_exhaustive]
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

    /// Reads a satellite id. C: `satid2no`, `src/rtkcmn.c:475-501`.
    ///
    /// A text that starts with a digit is a PRN number of GPS (1 to 32), SBAS (120 to
    /// 158) or QZSS (193 to 202). Any other text is a system letter and a number
    /// (`G05`, `G 5`, `J01`, `S20`). Blanks (the ASCII whitespace of C `isspace`:
    /// space, `\t`, `\n`, `\v`, `\f`, `\r`) are skipped before the id, between the
    /// letter and the number and after the id. Other Unicode whitespace is not a
    /// blank.
    ///
    /// Known difference K5 from C `satid2no`. It is on purpose.
    ///
    /// Stricter than C. This function returns [`Error::InvalidSatellite`] for:
    /// - text after the number (`"5x"`, `"G05x"`, `"G5 5"`): C `sscanf` ignores it
    ///   (`src/rtkcmn.c:480` and `487`);
    /// - a sign (`"G+5"`, `"+5"`): the C `%d` accepts it (`src/rtkcmn.c:480` and
    ///   `487`);
    /// - a number that does not fit: the C `%d` has undefined behavior;
    ///
    /// Wider than C: blanks before the system letter are skipped (`"  G05"`). C gives
    /// an error, because `%c` reads the first blank (`src/rtkcmn.c:487`).
    ///
    /// The empty text, a text of blanks, an unknown letter, a PRN outside the range of
    /// the system and the letter `L` (LEO, not supported) also give
    /// [`Error::InvalidSatellite`], as in C. The reference build has no `ENALEO`, so
    /// `MINPRNLEO` and `MAXPRNLEO` are 0 (`src/rtklib.h:237-238`) and `satno` rejects
    /// every LEO number (`src/rtkcmn.c:400` and `421`).
    fn from_str(s: &str) -> Result<Satellite, Error> {
        let s = s.trim_matches(is_c_space);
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
        let number = parse_number(s[first.len_utf8()..].trim_start_matches(is_c_space))?;
        let prn = number
            .checked_add(system.id_offset())
            .and_then(|p| u8::try_from(p).ok())
            .ok_or(Error::InvalidSatellite)?;
        Satellite::new(system, prn)
    }
}

/// True for the characters that C `isspace` accepts in the "C" locale: space, `\t`,
/// `\n`, `\v`, `\f` and `\r` (the codes 9 to 13). Rust `char::is_whitespace` is wider
/// and `char::is_ascii_whitespace` lacks `\v`.
fn is_c_space(c: char) -> bool {
    c == ' ' || ('\t'..='\r').contains(&c)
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

    /// rtkcmn.c:475-501 satid2no (Rust and C agree).
    #[test]
    fn parse_accepted_ids() {
        let gps5 = sat(System::Gps, 5);
        for id in ["G05", "G 5", " 5", "5", "G5", "G05  ", "\t5\n", "G\t5"] {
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

    /// rtkcmn.c:475-501 satid2no (Rust and C agree): `L01` is LEO (not enabled in the reference build, rtklib.h:237-238, so `satno` returns 0, rtkcmn.c:421), `X01` is no system,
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
            "g05",
            "é",
            // C `isspace` in the "C" locale does not know U+00A0 and U+2003, so they
            // are not blanks. Rust and C both reject:
            // - "\u{a0}G05": the first `%d` stops at the byte 0xC2; `%c` reads 0xC2
            //   and `%d` fails on the next byte 0xA0.
            // - "\u{2003}5": the same with the first byte 0xE2 (next byte 0x80).
            // - "G\u{a0}5": the first `%d` stops at 'G'; `%c` reads 'G' and `%d`
            //   fails on the byte 0xC2.
            "\u{a0}G05",
            "\u{2003}5",
            "G\u{a0}5",
        ] {
            assert_eq!(
                id.parse::<Satellite>(),
                Err(Error::InvalidSatellite),
                "{id:?}"
            );
        }
    }

    /// Known difference K5: `FromStr` is stricter than C `satid2no` on purpose, and
    /// wider in one case. Source of the C results: `satid2no`, rtkcmn.c:475-501,
    /// read as `sscanf(id,"%d",&prn)==1` first (rtkcmn.c:480), then
    /// `sscanf(id,"%c%d",&code,&prn)<2` (rtkcmn.c:487). `%d` skips blanks and takes
    /// a sign; `%c` takes the next byte as it is.
    #[test]
    fn parse_differences_from_c() {
        // C: GPS 5. `%c` reads 'G', `%d` reads "+5" (a sign is allowed).
        // Rust: error, K5 (no sign).
        assert_eq!("G+5".parse::<Satellite>(), Err(Error::InvalidSatellite));
        // C: GPS 5. The first `%d` reads "+5". Rust: error, K5 (no sign).
        assert_eq!("+5".parse::<Satellite>(), Err(Error::InvalidSatellite));
        // C: GPS 5. The first `%d` reads "5" and ignores "x". Rust: error, K5
        // (no trailing text).
        assert_eq!("5x".parse::<Satellite>(), Err(Error::InvalidSatellite));
        // C: GPS 5. The first `%d` fails, `%c` reads 'G', `%d` reads "05" and
        // ignores "x". Rust: error, K5 (no trailing text).
        assert_eq!("G05x".parse::<Satellite>(), Err(Error::InvalidSatellite));
        // C: GPS 5. `%c` reads 'G', `%d` reads "5" and ignores " 5". Rust: error,
        // K5 (no trailing text).
        assert_eq!("G5 5".parse::<Satellite>(), Err(Error::InvalidSatellite));
        // C: GPS 1. The first `%d` reads "1" and ignores " 2". Rust: error, K5.
        assert_eq!("1 2".parse::<Satellite>(), Err(Error::InvalidSatellite));
        // C: undefined behavior (`%d` overflows). Rust: error, K5 (a number that
        // does not fit is an error).
        for id in ["99999999999999999999", "G99999999999999999999"] {
            assert_eq!(
                id.parse::<Satellite>(),
                Err(Error::InvalidSatellite),
                "{id:?}"
            );
        }
        // C: error, because the first `%d` fails on 'G' and then `%c` reads the
        // first blank and `%d` fails on 'G' (`sscanf` returns 1, not 2).
        // Rust: GPS 5, K5 (blanks before the system letter are skipped).
        for id in [
            "  G05", " G05", "\tG05", "\nG05", "\u{b}G05", "\u{c}G05", "\rG05",
        ] {
            assert_eq!(id.parse::<Satellite>(), Ok(sat(System::Gps, 5)), "{id:?}");
        }
        // C: GPS 5. The first `%d` fails on 'G'; `%c` reads 'G', `%d` reads "05" and
        // ignores the two bytes 0xC2 0xA0 (U+00A0). Rust: error, K5 (no trailing
        // text; U+00A0 is not a blank for Rust either).
        assert_eq!(
            "G05\u{a0}".parse::<Satellite>(),
            Err(Error::InvalidSatellite)
        );
        // C: GPS 5. The first `%d` reads "5" and ignores the bytes 0xC2 0x85
        // (U+0085). Rust: error, K5 (no trailing text).
        assert_eq!("5\u{85}".parse::<Satellite>(), Err(Error::InvalidSatellite));
    }

    /// Blanks are the ASCII whitespace of C `isspace` in the "C" locale: space,
    /// `\t`, `\n`, `\v`, `\f`, `\r`. Other Unicode whitespace is not a blank. Only
    /// cases where Rust and C agree are here; the others are in
    /// `parse_differences_from_c`.
    #[test]
    fn parse_skips_only_c_whitespace() {
        // C: GPS 5. The first `%d` skips the blanks, reads "5" and ignores the rest.
        for id in ["\t5\n", "\u{b}5\u{c}", "\r5 "] {
            assert_eq!(id.parse::<Satellite>(), Ok(sat(System::Gps, 5)), "{id:?}");
        }
        // C: GPS 5. `%c` reads 'G', `%d` skips the blanks and reads "05"; the blanks
        // after the number are ignored.
        assert_eq!("G \t\u{b}\u{c}05 \r\n".parse(), Ok(sat(System::Gps, 5)));
        // C: error. U+2003 (bytes 0xE2 0x80 0x83) is no blank for `isspace`, so the
        // first `%d` fails at 0xE2 and `%d` after `%c` fails at 0x80; for "G\u{2003}5"
        // `%d` fails at 0xE2 after `%c` has read 'G'.
        // U+3000 (bytes 0xE3 0x80 0x80) is the same. Rust: error.
        for id in ["G\u{2003}5", "\u{3000}5"] {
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
