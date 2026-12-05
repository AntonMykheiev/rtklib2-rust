// Derived from RTKLIB-EX (commit 62d4677), Copyright (c) 2007-2020, T. Takasu. BSD 2-Clause license, see LICENSE.

//! Observation signal codes (RINEX 3.04 observation codes).

use crate::consts::{FREQL1, FREQL2, FREQL5};
use crate::sat::System;
use core::fmt;

/// Highest priority value of a listed code; the next code of the string has one less.
/// C: `14` in `getcodepri`, `src/rtkcmn.c:839`.
const TOP_PRIORITY: u8 = 14;

/// Attribute letters of the GPS codes of each frequency index, best first.
/// C: row 0 (GPS) of `codepris`, `src/rtkcmn.c:269-271`. The indexes 3 to 5 are empty.
const GPS_PRIORITY: [&str; 3] = ["CPYWMNSLX", "CPYWMNDLSX", "IQX"];

/// Makes the enum `Code` and the functions that depend on the table `obscodes`.
macro_rules! codes {
    ($($name:ident = $rinex:literal),* $(,)?) => {
        /// An observation code: a frequency band and an attribute, as in RINEX 3.04.
        ///
        /// The names and the order are the table `obscodes` (`src/rtkcmn.c:259`):
        /// the name is `L` and the RINEX code, as the C constant `CODE_L1C`. The
        /// C code "none" (`CODE_NONE`) is `Option::None` here.
        ///
        /// The enum is `non_exhaustive`: later RINEX versions can add codes.
        ///
        /// ```
        /// use rtklib2_core::sat::System;
        /// use rtklib2_core::signal::Code;
        ///
        /// let code = Code::from_rinex("2W").unwrap();
        /// assert_eq!(code, Code::L2W);
        /// assert_eq!(code.rinex(), "2W");
        /// assert_eq!(code.frequency_index(System::Gps), Some(1));
        /// ```
        #[non_exhaustive]
        #[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
        pub enum Code {
            $(
                #[doc = concat!("RINEX code `", $rinex, "`. C: `CODE_", stringify!($name), "`, `src/rtklib.h:318-387`.")]
                $name,
            )*
        }

        impl Code {
            /// All codes in the order of `obscodes` (`src/rtkcmn.c:259`).
            const ALL: &'static [Code] = &[$(Code::$name),*];

            /// The RINEX observation code, for example `"1C"`. C: `code2obs`,
            /// `src/rtkcmn.c:605`.
            pub fn rinex(self) -> &'static str {
                match self {
                    $(Code::$name => $rinex,)*
                }
            }
        }
    };
}

codes! {
        L1C = "1C", L1P = "1P", L1W = "1W", L1Y = "1Y", L1M = "1M",
        L1N = "1N", L1S = "1S", L1L = "1L", L1E = "1E", L1A = "1A",
        L1B = "1B", L1X = "1X", L1Z = "1Z", L2C = "2C", L2D = "2D",
        L2S = "2S", L2L = "2L", L2X = "2X", L2P = "2P", L2W = "2W",
        L2Y = "2Y", L2M = "2M", L2N = "2N", L5I = "5I", L5Q = "5Q",
        L5X = "5X", L7I = "7I", L7Q = "7Q", L7X = "7X", L6A = "6A",
        L6B = "6B", L6C = "6C", L6X = "6X", L6Z = "6Z", L6S = "6S",
        L6L = "6L", L8I = "8I", L8Q = "8Q", L8X = "8X", L2I = "2I",
        L2Q = "2Q", L6I = "6I", L6Q = "6Q", L3I = "3I", L3Q = "3Q",
        L3X = "3X", L1I = "1I", L1Q = "1Q", L5A = "5A", L5B = "5B",
        L5C = "5C", L9A = "9A", L9B = "9B", L9C = "9C", L9X = "9X",
        L1D = "1D", L5D = "5D", L5P = "5P", L5Z = "5Z", L6E = "6E",
        L7D = "7D", L7P = "7P", L7Z = "7Z", L8D = "8D", L8P = "8P",
        L4A = "4A", L4B = "4B", L4X = "4X", L6D = "6D", L6P = "6P",
}

impl Code {
    /// The code of a RINEX observation code, for example `"1C"` gives `L1C`.
    /// Returns `None` for an unknown text (also for an empty one). C: `obs2code`,
    /// `src/rtkcmn.c:589`.
    pub fn from_rinex(code: &str) -> Option<Code> {
        Code::ALL.iter().copied().find(|c| c.rinex() == code)
    }

    /// The frequency index and the carrier frequency (Hz) of a GPS code, from the
    /// band digit of the RINEX code. C: `code2freq_GPS`, `src/rtkcmn.c:611`.
    fn gps_frequency(self) -> Option<(usize, f64)> {
        match self.rinex().as_bytes().first()? {
            b'1' => Some((0, FREQL1)),
            b'2' => Some((1, FREQL2)),
            b'5' => Some((2, FREQL5)),
            _ => None,
        }
    }

    /// The index of the carrier frequency of the code in the system: 0 is L1, 1 is
    /// L2, 2 is L5 for GPS. C: `code2idx`, `src/rtkcmn.c:722`.
    ///
    /// A code of a band that the system does not have (for example `L7Q` for GPS)
    /// gives `None`.
    ///
    /// Slice S2 covers GPS only. For every other system the result is `None`; slice
    /// S3 adds them in this function.
    pub fn frequency_index(self, system: System) -> Option<usize> {
        match system {
            System::Gps => self.gps_frequency().map(|(index, _)| index),
            _ => None,
        }
    }

    /// The carrier frequency (Hz) of the code in the system. C: `code2freq`,
    /// `src/rtkcmn.c:744`. `None` replaces the C result `0.0`.
    /// A code of a band that the system does not have (for example `L7Q` for GPS)
    /// gives `None`.
    ///
    /// Slice S2 covers GPS only. For every other system the result is `None`; slice
    /// S3 adds them in this function.
    pub fn frequency(self, system: System) -> Option<f64> {
        match system {
            System::Gps => self.gps_frequency().map(|(_, frequency)| frequency),
            _ => None,
        }
    }

    /// The priority of the code among the codes of the same frequency: a larger
    /// number is better. C: `getcodepri` without options, `src/rtkcmn.c:814-839`.
    /// The best listed code has 14 and each next one has one less.
    ///
    /// `None` replaces the C result `0` for a code that the table does not list
    /// and for a code with no frequency in the system. The code options of C
    /// (`-GL1C`) are not supported.
    ///
    /// Slice S2 covers GPS only. For every other system the result is `None`; slice
    /// S3 adds them in this function.
    pub fn priority(self, system: System) -> Option<u8> {
        let index = self.frequency_index(system)?;
        let attribute = char::from(*self.rinex().as_bytes().get(1)?);
        let letters = match system {
            System::Gps => GPS_PRIORITY.get(index)?,
            _ => return None,
        };
        let position = u8::try_from(letters.find(attribute)?).ok()?;
        TOP_PRIORITY.checked_sub(position)
    }
}

impl fmt::Display for Code {
    /// Writes the RINEX observation code, as [`Code::rinex`].
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.rinex())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // Source of all expected values: reference/RTKLIB-EX/src/rtkcmn.c, table
    // `obscodes` (259-268), `codepris` (269-277), `code2freq_GPS` (611-619),
    // and the RINEX 3.04 observation codes.

    /// rtkcmn.c:259-268 obscodes, entries 1 to 70 (entry 0 is the empty text).
    const OBSCODES: [&str; 70] = [
        "1C", "1P", "1W", "1Y", "1M", "1N", "1S", "1L", "1E", "1A", "1B", "1X", "1Z", "2C", "2D",
        "2S", "2L", "2X", "2P", "2W", "2Y", "2M", "2N", "5I", "5Q", "5X", "7I", "7Q", "7X", "6A",
        "6B", "6C", "6X", "6Z", "6S", "6L", "8I", "8Q", "8X", "2I", "2Q", "6I", "6Q", "3I", "3Q",
        "3X", "1I", "1Q", "5A", "5B", "5C", "9A", "9B", "9C", "9X", "1D", "5D", "5P", "5Z", "6E",
        "7D", "7P", "7Z", "8D", "8P", "4A", "4B", "4X", "6D", "6P",
    ];

    /// rtkcmn.c:259-268: 70 codes, in the order of the table.
    #[test]
    fn all_codes_round_trip_in_table_order() {
        assert_eq!(Code::ALL.len(), OBSCODES.len());
        for (i, text) in OBSCODES.iter().enumerate() {
            let code = Code::ALL[i];
            assert_eq!(code.rinex(), *text, "entry {}", i + 1);
            assert_eq!(Code::from_rinex(text), Some(code), "entry {}", i + 1);
            assert_eq!(code.to_string(), *text);
        }
        // The derived order is the table order.
        assert!(Code::ALL.windows(2).all(|w| w[0] < w[1]));
        // rtklib.h:318 CODE_L1C=1 and rtklib.h:387 CODE_L6P=70.
        assert_eq!(Code::ALL[0], Code::L1C);
        assert_eq!(Code::ALL[69], Code::L6P);
    }

    /// rtkcmn.c:589-598 obs2code: unknown text is CODE_NONE.
    #[test]
    fn from_rinex_rejects_unknown_text() {
        assert_eq!(Code::from_rinex("1Q"), Some(Code::L1Q));
        for text in ["", "1", "1c", "0C", "1CC", " 1C", "C1", "9Z", "4C"] {
            assert_eq!(Code::from_rinex(text), None, "{text:?}");
        }
    }

    /// rtkcmn.c:611-619 code2freq_GPS and rtklib.h:103-106 for the frequencies.
    #[test]
    fn gps_frequency() {
        assert_eq!(Code::L1C.frequency_index(System::Gps), Some(0));
        assert_eq!(Code::L1C.frequency(System::Gps), Some(1.57542E9));
        assert_eq!(Code::L2W.frequency_index(System::Gps), Some(1));
        assert_eq!(Code::L2W.frequency(System::Gps), Some(1.22760E9));
        assert_eq!(Code::L5Q.frequency_index(System::Gps), Some(2));
        assert_eq!(Code::L5Q.frequency(System::Gps), Some(1.17645E9));
        // Band 7 is not a GPS band: `code2freq_GPS` returns -1.
        assert_eq!(Code::L7Q.frequency_index(System::Gps), None);
        assert_eq!(Code::L7Q.frequency(System::Gps), None);
        assert_eq!(Code::L7Q.priority(System::Gps), None);
    }

    /// rtkcmn.c:269-271 codepris row 0 and rtkcmn.c:839: priority 14 - position.
    #[test]
    fn gps_priority() {
        // L1 "CPYWMNSLX": C=14, P=13, Y=12, W=11, M=10, N=9, S=8, L=7, X=6.
        let l1 = [
            (Code::L1C, 14),
            (Code::L1P, 13),
            (Code::L1Y, 12),
            (Code::L1W, 11),
            (Code::L1M, 10),
            (Code::L1N, 9),
            (Code::L1S, 8),
            (Code::L1L, 7),
            (Code::L1X, 6),
        ];
        for (code, priority) in l1 {
            assert_eq!(code.priority(System::Gps), Some(priority), "{code}");
        }
        // L1Z, L1E, L1A, L1B, L1I, L1Q, L1D are not in the L1 string.
        for code in [
            Code::L1Z,
            Code::L1E,
            Code::L1A,
            Code::L1B,
            Code::L1I,
            Code::L1Q,
            Code::L1D,
        ] {
            assert_eq!(code.priority(System::Gps), None, "{code}");
        }
        // L2 "CPYWMNDLSX": C=14, P=13, Y=12, W=11, M=10, N=9, D=8, L=7, S=6, X=5.
        let l2 = [
            (Code::L2C, 14),
            (Code::L2P, 13),
            (Code::L2W, 11),
            (Code::L2D, 8),
            (Code::L2L, 7),
            (Code::L2S, 6),
            (Code::L2X, 5),
        ];
        for (code, priority) in l2 {
            assert_eq!(code.priority(System::Gps), Some(priority), "{code}");
        }
        assert_eq!(Code::L2I.priority(System::Gps), None);
        // L5 "IQX": I=14, Q=13, X=12.
        assert_eq!(Code::L5I.priority(System::Gps), Some(14));
        assert_eq!(Code::L5Q.priority(System::Gps), Some(13));
        assert_eq!(Code::L5X.priority(System::Gps), Some(12));
        assert_eq!(Code::L5D.priority(System::Gps), None);
    }

    /// Slice S2 covers GPS only: the other systems give `None`.
    #[test]
    fn other_systems_give_none_in_s2() {
        for system in [
            System::Glonass,
            System::Galileo,
            System::Qzss,
            System::BeiDou,
            System::Navic,
            System::Sbas,
        ] {
            assert_eq!(Code::L1C.frequency_index(system), None);
            assert_eq!(Code::L1C.frequency(system), None);
            assert_eq!(Code::L1C.priority(system), None);
        }
    }
}
