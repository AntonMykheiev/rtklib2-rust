// Derived from RTKLIB-EX (commit 62d4677), Copyright (c) 2007-2020, T. Takasu. BSD 2-Clause license, see LICENSE.

//! Observation signal codes (RINEX 3.04 observation codes).

use crate::consts::{
    DFRQ1_GLO, DFRQ2_GLO, FREQ1_CMP, FREQ1_GLO, FREQ1A_GLO, FREQ2_CMP, FREQ2_GLO, FREQ2A_GLO,
    FREQ3_CMP, FREQ3_GLO, FREQE5AB, FREQE5B, FREQL1, FREQL2, FREQL5, FREQL6, FREQS,
};
use crate::sat::System;
use core::fmt;

/// Highest priority value of a listed code; the next code of the string has one less.
/// C: `14` in `getcodepri`, `src/rtkcmn.c:839`.
const TOP_PRIORITY: u8 = 14;

/// Number of frequency indexes in a row of `codepris`. C: `MAXFREQ`, `src/rtklib.h:101`.
const MAX_FREQ: usize = 6;

/// Attribute letters of the codes of each system and frequency index, best first.
/// C: `codepris`, `src/rtkcmn.c:269-278`. The rows are in the order of the C table
/// (GPS, GLONASS, Galileo, QZSS, SBAS, BeiDou, NavIC); `priority_row` gives the row of
/// a system. An empty text means that no code of that index has a priority.
const CODE_PRIORITIES: [[&str; MAX_FREQ]; 7] = [
    // GPS, src/rtkcmn.c:271
    ["CPYWMNSLX", "CPYWMNDLSX", "IQX", "", "", ""],
    // GLONASS, src/rtkcmn.c:272
    ["CPABX", "CPABX", "IQX", "", "", ""],
    // Galileo, src/rtkcmn.c:273
    ["CABXZ", "XIQ", "XIQ", "ABCXZ", "IQX", ""],
    // QZSS, src/rtkcmn.c:274
    ["CLSXZBE", "LSX", "IQXDPZ", "LSXEZ", "", ""],
    // SBAS, src/rtkcmn.c:275
    ["C", "IQX", "", "", "", ""],
    // BeiDou, src/rtkcmn.c:276
    ["IQX", "IQXDPZ", "DPX", "IQXDPZA", "DPXSLZAN", "DPX"],
    // NavIC, src/rtkcmn.c:277
    ["ABCX", "ABCX", "DPX", "", "", ""],
];

/// The row of `CODE_PRIORITIES` of a system. C: the `switch` of `getcodepri`,
/// `src/rtkcmn.c:820-829`: GPS 0, GLONASS 1, Galileo 2, QZSS 3, SBAS 4, BeiDou 5, NavIC 6.
fn priority_row(system: System) -> usize {
    match system {
        System::Gps => 0,
        System::Glonass => 1,
        System::Galileo => 2,
        System::Qzss => 3,
        System::Sbas => 4,
        System::BeiDou => 5,
        System::Navic => 6,
    }
}

/// The lowest channel number of a GLONASS satellite that `code2freq_GLO` accepts.
/// C: `fcn<-7`, `src/rtkcmn.c:629` and `633`.
const GLONASS_MIN_CHANNEL: i32 = -7;

/// The highest channel number of a GLONASS satellite that `code2freq_GLO` accepts.
/// C: `fcn>6`, `src/rtkcmn.c:629` and `633`.
const GLONASS_MAX_CHANNEL: i32 = 6;

/// The channel number that C `sat2freq` uses for a GLONASS satellite without a known
/// channel. C: `fcn=-8`, `src/rtkcmn.c:768`.
const NO_GLONASS_CHANNEL: i32 = -8;

/// The carrier of a code in a system, before the channel number is known.
#[derive(Clone, Copy)]
enum Carrier {
    /// One frequency (Hz) for every satellite.
    Fixed(f64),
    /// GLONASS FDMA: `base + step * channel` (Hz).
    /// C: `FREQ1_GLO+DFRQ1_GLO*fcn` and `FREQ2_GLO+DFRQ2_GLO*fcn`,
    /// `src/rtkcmn.c:630` and `634`.
    Fdma { base: f64, step: f64 },
}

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

    /// The frequency index and the carrier of the code, from the band digit of the
    /// RINEX code. C: `code2freq_GPS` (`src/rtkcmn.c:611`), `code2freq_GLO` (`:623`),
    /// `code2freq_GAL` (`:643`), `code2freq_QZS` (`:657`), `code2freq_SBS` (`:670`),
    /// `code2freq_BDS` (`:681`) and `code2freq_IRN` (`:696`).
    fn carrier(self, system: System) -> Option<(usize, Carrier)> {
        let band = *self.rinex().as_bytes().first()?;
        let fixed = |index: usize, frequency: f64| Some((index, Carrier::Fixed(frequency)));
        match system {
            System::Gps => match band {
                b'1' => fixed(0, FREQL1),
                b'2' => fixed(1, FREQL2),
                b'5' => fixed(2, FREQL5),
                _ => None,
            },
            System::Glonass => match band {
                // G1 and G2 need the channel number: src/rtkcmn.c:628-635.
                b'1' => Some((
                    0,
                    Carrier::Fdma {
                        base: FREQ1_GLO,
                        step: DFRQ1_GLO,
                    },
                )),
                b'2' => Some((
                    1,
                    Carrier::Fdma {
                        base: FREQ2_GLO,
                        step: DFRQ2_GLO,
                    },
                )),
                b'3' => fixed(2, FREQ3_GLO),
                b'4' => fixed(0, FREQ1A_GLO),
                b'6' => fixed(1, FREQ2A_GLO),
                _ => None,
            },
            System::Galileo => match band {
                b'1' => fixed(0, FREQL1),
                b'7' => fixed(1, FREQE5B),
                b'5' => fixed(2, FREQL5),
                b'6' => fixed(3, FREQL6),
                b'8' => fixed(4, FREQE5AB),
                _ => None,
            },
            System::Qzss => match band {
                b'1' => fixed(0, FREQL1),
                b'2' => fixed(1, FREQL2),
                b'5' => fixed(2, FREQL5),
                b'6' => fixed(3, FREQL6),
                _ => None,
            },
            System::Sbas => match band {
                b'1' => fixed(0, FREQL1),
                b'5' => fixed(1, FREQL5),
                _ => None,
            },
            System::BeiDou => match band {
                b'2' => fixed(0, FREQ1_CMP),
                b'7' => fixed(1, FREQ2_CMP),
                b'5' => fixed(2, FREQL5),
                b'6' => fixed(3, FREQ3_CMP),
                b'1' => fixed(4, FREQL1),
                b'8' => fixed(5, FREQE5AB),
                _ => None,
            },
            System::Navic => match band {
                b'5' => fixed(0, FREQL5),
                b'9' => fixed(1, FREQS),
                b'1' => fixed(2, FREQL1),
                _ => None,
            },
        }
    }

    /// The index of the carrier frequency of the code in the system. C: `code2idx`,
    /// `src/rtkcmn.c:722`.
    ///
    /// | System | 0 | 1 | 2 | 3 | 4 | 5 |
    /// | --- | --- | --- | --- | --- | --- | --- |
    /// | GPS | L1 | L2 | L5 | | | |
    /// | GLONASS | G1, G1a | G2, G2a | G3 | | | |
    /// | Galileo | E1 | E5b | E5a | E6 | E5ab | |
    /// | QZSS | L1 | L2 | L5 | L6 | | |
    /// | SBAS | L1 | L5 | | | | |
    /// | BeiDou | B1I | B2b | B2a | B3 | B1C | B2ab |
    /// | NavIC | L5 | S | L1 | | | |
    ///
    /// A code of a band that the system does not have (for example `L7Q` for GPS)
    /// gives `None`. C returns -1. For GLONASS the index does not depend on the channel
    /// number: C calls `code2freq_GLO` with channel 0 (`src/rtkcmn.c:728`).
    pub fn frequency_index(self, system: System) -> Option<usize> {
        self.carrier(system).map(|(index, _)| index)
    }

    /// The carrier frequency (Hz) of the code in the system. C: `code2freq`,
    /// `src/rtkcmn.c:744`. `None` replaces the C result `0.0`.
    ///
    /// A code of a band that the system does not have (for example `L7Q` for GPS)
    /// gives `None`. GLONASS bands 1 and 2 (FDMA) also give `None`, because the
    /// frequency depends on the channel number of the satellite: use
    /// [`Code::glonass_frequency`] for them. The other GLONASS bands (3, 4 and 6) have one
    /// frequency and are answered here.
    pub fn frequency(self, system: System) -> Option<f64> {
        match self.carrier(system)? {
            (_, Carrier::Fixed(frequency)) => Some(frequency),
            (_, Carrier::Fdma { .. }) => None,
        }
    }

    /// The carrier frequency (Hz) of a GLONASS code for a satellite with the given
    /// channel number. C: `code2freq_GLO`, `src/rtkcmn.c:623-641`, called with this
    /// channel by `code2freq` (`src/rtkcmn.c:750`).
    ///
    /// Bands 1 and 2 give `FREQ1_GLO + DFRQ1_GLO * channel` and
    /// `FREQ2_GLO + DFRQ2_GLO * channel`, and need a channel from -7 to 6; another
    /// channel gives `None` (C returns -1 and the frequency stays `0.0`,
    /// `src/rtkcmn.c:629` and `633`). Bands 3, 4 and 6 do not use the channel, so any
    /// value gives the same frequency. Other bands give `None`.
    ///
    /// ```
    /// use rtklib2_core::signal::Code;
    ///
    /// assert_eq!(Code::L1C.glonass_frequency(0), Some(1.60200E9));
    /// assert_eq!(Code::L1C.glonass_frequency(7), None);
    /// assert_eq!(Code::L3I.glonass_frequency(100), Some(1.202025E9));
    /// ```
    pub fn glonass_frequency(self, channel: i32) -> Option<f64> {
        match self.carrier(System::Glonass)? {
            (_, Carrier::Fixed(frequency)) => Some(frequency),
            (_, Carrier::Fdma { base, step }) => {
                if !(GLONASS_MIN_CHANNEL..=GLONASS_MAX_CHANNEL).contains(&channel) {
                    return None;
                }
                Some(base + step * f64::from(channel))
            }
        }
    }

    /// The carrier frequency (Hz) of the code of a satellite of `system`, as the C
    /// function `sat2freq` finds it (`src/rtkcmn.c:766-785`). GLONASS takes
    /// [`Code::glonass_frequency`] with the channel number of the satellite (the caller
    /// gives the channel of the first record of the satellite); when no channel is known
    /// it takes the C start value -8 (`src/rtkcmn.c:768`), so a band 1 or 2 code gives
    /// `None` (C: `code2freq_GLO` accepts only -7 to 6, `src/rtkcmn.c:629`, `633`) and a
    /// band 3, 4 or 6 code gives its frequency (`src/rtkcmn.c:636-638`). The other systems
    /// take [`Code::frequency`]. `None` replaces the C result 0.0.
    pub(crate) fn carrier_frequency(self, system: System, channel: Option<i32>) -> Option<f64> {
        if system == System::Glonass {
            self.glonass_frequency(channel.unwrap_or(NO_GLONASS_CHANNEL))
        } else {
            self.frequency(system)
        }
    }

    /// The priority of the code among the codes of the same frequency: a larger
    /// number is better. C: `getcodepri` without options, `src/rtkcmn.c:814-839`.
    /// The best listed code has 14 and each next one has one less.
    ///
    /// The letters of each system and frequency index are the table `codepris`
    /// (`src/rtkcmn.c:269-278`); the earlier the letter, the higher the priority.
    /// `None` replaces the C result `0` for a code that the table does not list
    /// and for a code with no frequency in the system. The code options of C
    /// (`-GL1C`) are not supported.
    pub fn priority(self, system: System) -> Option<u8> {
        let index = self.frequency_index(system)?;
        let attribute = char::from(*self.rinex().as_bytes().get(1)?);
        let letters = CODE_PRIORITIES.get(priority_row(system))?.get(index)?;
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
    // `obscodes` (259-268), `codepris` (269-277), `code2freq_GPS` (611-619) and the
    // other `code2freq_*` functions (623-706), and the RINEX 3.04 observation codes.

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

    /// One row per `case` line of the `code2freq_*` functions, rtkcmn.c:611-706:
    /// (system, C line, band digit, frequency index, fixed frequency in Hz). The
    /// frequency of a GLONASS band 1 or 2 is `None` here: it needs a channel
    /// (rtkcmn.c:629 and 633). The frequencies are the literals of rtklib.h:103-119.
    const CASES: [(System, u32, char, usize, Option<f64>); 28] = [
        (System::Gps, 616, '1', 0, Some(1.57542E9)),
        (System::Gps, 617, '2', 1, Some(1.22760E9)),
        (System::Gps, 618, '5', 2, Some(1.17645E9)),
        (System::Glonass, 628, '1', 0, None),
        (System::Glonass, 632, '2', 1, None),
        (System::Glonass, 636, '3', 2, Some(1.202025E9)),
        (System::Glonass, 637, '4', 0, Some(1.600995E9)),
        (System::Glonass, 638, '6', 1, Some(1.248060E9)),
        (System::Galileo, 648, '1', 0, Some(1.57542E9)),
        (System::Galileo, 649, '7', 1, Some(1.20714E9)),
        (System::Galileo, 650, '5', 2, Some(1.17645E9)),
        (System::Galileo, 651, '6', 3, Some(1.27875E9)),
        (System::Galileo, 652, '8', 4, Some(1.191795E9)),
        (System::Qzss, 662, '1', 0, Some(1.57542E9)),
        (System::Qzss, 663, '2', 1, Some(1.22760E9)),
        (System::Qzss, 664, '5', 2, Some(1.17645E9)),
        (System::Qzss, 665, '6', 3, Some(1.27875E9)),
        (System::Sbas, 675, '1', 0, Some(1.57542E9)),
        (System::Sbas, 676, '5', 1, Some(1.17645E9)),
        (System::BeiDou, 686, '2', 0, Some(1.561098E9)),
        (System::BeiDou, 687, '7', 1, Some(1.20714E9)),
        (System::BeiDou, 688, '5', 2, Some(1.17645E9)),
        (System::BeiDou, 689, '6', 3, Some(1.26852E9)),
        (System::BeiDou, 690, '1', 4, Some(1.57542E9)),
        (System::BeiDou, 691, '8', 5, Some(1.191795E9)),
        (System::Navic, 701, '5', 0, Some(1.17645E9)),
        (System::Navic, 702, '9', 1, Some(2.492028E9)),
        (System::Navic, 703, '1', 2, Some(1.57542E9)),
    ];

    const ALL_SYSTEMS: [System; 7] = [
        System::Gps,
        System::Glonass,
        System::Galileo,
        System::Qzss,
        System::Sbas,
        System::BeiDou,
        System::Navic,
    ];

    /// Every code of every system against the rows of `CASES`: the band of a row gives its
    /// index and frequency; a code of any other band gives nothing (rtkcmn.c:620, 640,
    /// 654, 667, 678, 693, 705: `return -1`).
    #[test]
    fn code2freq_table_every_system() {
        for system in ALL_SYSTEMS {
            let mut checked = 0;
            for code in Code::ALL.iter().copied() {
                let band = code.rinex().chars().next().unwrap();
                let row = CASES.iter().find(|r| r.0 == system && r.2 == band);
                match row {
                    Some(&(_, line, _, index, frequency)) => {
                        assert_eq!(
                            code.frequency_index(system),
                            Some(index),
                            "{system:?} {code} rtkcmn.c:{line}"
                        );
                        assert_eq!(
                            code.frequency(system),
                            frequency,
                            "{system:?} {code} rtkcmn.c:{line}"
                        );
                        checked += 1;
                    }
                    None => {
                        assert_eq!(code.frequency_index(system), None, "{system:?} {code}");
                        assert_eq!(code.frequency(system), None, "{system:?} {code}");
                        assert_eq!(code.priority(system), None, "{system:?} {code}");
                    }
                }
            }
            assert!(checked > 0, "{system:?}");
        }
    }

    /// The same code has a different index in each system: `L1C` is band 1 (rtkcmn.c:616,
    /// 628, 648, 662, 675, 690, 703). The rule holds for every system.
    #[test]
    fn same_code_has_the_index_of_its_system() {
        let expected = [
            (System::Gps, 0, Some(1.57542E9)),
            (System::Glonass, 0, None),
            (System::Galileo, 0, Some(1.57542E9)),
            (System::Qzss, 0, Some(1.57542E9)),
            (System::Sbas, 0, Some(1.57542E9)),
            (System::BeiDou, 4, Some(1.57542E9)),
            (System::Navic, 2, Some(1.57542E9)),
        ];
        for (system, index, frequency) in expected {
            assert_eq!(Code::L1C.frequency_index(system), Some(index), "{system:?}");
            assert_eq!(Code::L1C.frequency(system), frequency, "{system:?}");
        }
        // Band 5 is index 2 for GPS, 1 for SBAS and 0 for NavIC (rtkcmn.c:618, 676, 701).
        assert_eq!(Code::L5Q.frequency_index(System::Gps), Some(2));
        assert_eq!(Code::L5Q.frequency_index(System::Sbas), Some(1));
        assert_eq!(Code::L5Q.frequency_index(System::Navic), Some(0));
    }

    /// GLONASS bands 1 and 2 for channels -7..=6, `None` for 7 and -8 (rtkcmn.c:629 and 633
    /// `if (fcn<-7||fcn>6) return -1;`, printed again; the formula is at 630 and 634).
    /// Expected values do not use the code's expression: they are the GLONASS ICD formula
    /// G1 = 1602 MHz + k * 0.5625 MHz and G2 = 1246 MHz + k * 0.4375 MHz, written as
    /// literals in Hz and as integer arithmetic in Hz (1_602_000_000 + k * 562_500 and
    /// 1_246_000_000 + k * 437_500). The integer value is below 2^53, so the conversion
    /// to `f64` is exact, and the code's `f64` sum is exact for the same reason.
    #[test]
    fn glonass_frequency_by_channel() {
        for (code, base, step) in [
            (Code::L1C, 1_602_000_000_i64, 562_500_i64),
            (Code::L1P, 1_602_000_000, 562_500),
            (Code::L2C, 1_246_000_000, 437_500),
            (Code::L2P, 1_246_000_000, 437_500),
        ] {
            for channel in -7..=6 {
                let hertz = base + step * i64::from(channel);
                assert_eq!(
                    code.glonass_frequency(channel),
                    Some(hertz as f64),
                    "{code} channel {channel}"
                );
            }
            for channel in [-8, 7, i32::MIN, i32::MAX] {
                assert_eq!(code.glonass_frequency(channel), None, "{code} {channel}");
            }
            // The channel is needed: no channel-free frequency (rtkcmn.c:629, 633).
            assert_eq!(code.frequency(System::Glonass), None);
        }
        // ICD literals (Hz), checked by hand: 1602 MHz - 7 * 562.5 kHz = 1_598_062_500, and so on.
        for (code, channel, hertz) in [
            (Code::L1C, -7, 1_598_062_500.0),
            (Code::L1C, 0, 1_602_000_000.0),
            (Code::L1C, 6, 1_605_375_000.0),
            (Code::L2C, -7, 1_242_937_500.0),
            (Code::L2C, 0, 1_246_000_000.0),
            (Code::L2C, 6, 1_248_625_000.0),
        ] {
            assert_eq!(
                code.glonass_frequency(channel),
                Some(hertz),
                "{code} {channel}"
            );
        }
    }

    /// Bands 3, 4 and 6 ignore the channel (rtkcmn.c:636-638); other bands have no
    /// GLONASS frequency (rtkcmn.c:640).
    #[test]
    fn glonass_frequency_ignores_channel_for_other_bands() {
        for channel in [-8, -7, 0, 6, 7, 1000] {
            assert_eq!(Code::L3I.glonass_frequency(channel), Some(1.202025E9));
            assert_eq!(Code::L4A.glonass_frequency(channel), Some(1.600995E9));
            assert_eq!(Code::L6A.glonass_frequency(channel), Some(1.248060E9));
            assert_eq!(Code::L5I.glonass_frequency(channel), None);
            assert_eq!(Code::L7Q.glonass_frequency(channel), None);
        }
        assert_eq!(Code::L3I.frequency(System::Glonass), Some(1.202025E9));
    }

    /// One row per line of `codepris`, rtkcmn.c:271-277: (system, C line, frequency index,
    /// band digits of the index, letters). Band digits come from `CASES` (the bands of
    /// that index); the letters are copied from the C line.
    const PRIORITY_ROWS: [(System, u32, usize, &str, &str); 26] = [
        (System::Gps, 271, 0, "1", "CPYWMNSLX"),
        (System::Gps, 271, 1, "2", "CPYWMNDLSX"),
        (System::Gps, 271, 2, "5", "IQX"),
        (System::Glonass, 272, 0, "14", "CPABX"),
        (System::Glonass, 272, 1, "26", "CPABX"),
        (System::Glonass, 272, 2, "3", "IQX"),
        (System::Galileo, 273, 0, "1", "CABXZ"),
        (System::Galileo, 273, 1, "7", "XIQ"),
        (System::Galileo, 273, 2, "5", "XIQ"),
        (System::Galileo, 273, 3, "6", "ABCXZ"),
        (System::Galileo, 273, 4, "8", "IQX"),
        (System::Qzss, 274, 0, "1", "CLSXZBE"),
        (System::Qzss, 274, 1, "2", "LSX"),
        (System::Qzss, 274, 2, "5", "IQXDPZ"),
        (System::Qzss, 274, 3, "6", "LSXEZ"),
        (System::Sbas, 275, 0, "1", "C"),
        (System::Sbas, 275, 1, "5", "IQX"),
        (System::BeiDou, 276, 0, "2", "IQX"),
        (System::BeiDou, 276, 1, "7", "IQXDPZ"),
        (System::BeiDou, 276, 2, "5", "DPX"),
        (System::BeiDou, 276, 3, "6", "IQXDPZA"),
        (System::BeiDou, 276, 4, "1", "DPXSLZAN"),
        (System::BeiDou, 276, 5, "8", "DPX"),
        (System::Navic, 277, 0, "5", "ABCX"),
        (System::Navic, 277, 1, "9", "ABCX"),
        (System::Navic, 277, 2, "1", "DPX"),
    ];

    /// For every row: each letter of the string gives 14 minus its position, every other
    /// code of the bands of that index gives `None` (rtkcmn.c:839).
    #[test]
    fn priority_follows_codepris_strings() {
        for (system, line, index, bands, letters) in PRIORITY_ROWS {
            let mut listed = 0;
            for code in Code::ALL.iter().copied() {
                let mut chars = code.rinex().chars();
                let (band, letter) = (chars.next().unwrap(), chars.next().unwrap());
                if !bands.contains(band) {
                    continue;
                }
                assert_eq!(
                    code.frequency_index(system),
                    Some(index),
                    "{system:?} {code}"
                );
                let expected = letters
                    .find(letter)
                    .map(|position| 14 - u8::try_from(position).unwrap());
                assert_eq!(
                    code.priority(system),
                    expected,
                    "{system:?} {code} rtkcmn.c:{line}"
                );
                listed += usize::from(expected.is_some());
            }
            // Every letter of a string that is a real code was checked: the count is the
            // number of letters that make a code with the band digits of the row.
            let codes = letters
                .chars()
                .flat_map(|l| bands.chars().map(move |b| format!("{b}{l}")))
                .filter(|text| Code::from_rinex(text).is_some())
                .count();
            assert_eq!(listed, codes, "{system:?} index {index} rtkcmn.c:{line}");
        }
    }

    /// Two codes of one band where a reversed order would pick the other one (R5). The
    /// Galileo E5b string is "XIQ" (rtkcmn.c:273), the GPS L5 string is "IQX" (rtkcmn.c:271):
    /// the same three letters rank in a different order.
    #[test]
    fn priority_order_differs_between_systems() {
        assert!(Code::L7X.priority(System::Galileo) > Code::L7I.priority(System::Galileo));
        assert!(Code::L7I.priority(System::Galileo) > Code::L7Q.priority(System::Galileo));
        assert!(Code::L5I.priority(System::Gps) > Code::L5Q.priority(System::Gps));
        assert!(Code::L5Q.priority(System::Gps) > Code::L5X.priority(System::Gps));
        // BeiDou B2a "DPX" (rtkcmn.c:276): D is best, X is last.
        assert_eq!(Code::L5D.priority(System::BeiDou), Some(14));
        assert_eq!(Code::L5X.priority(System::BeiDou), Some(12));
        // Letter `P` of band 1 is in the GPS string (13) but not in the Galileo string.
        assert_eq!(Code::L1P.priority(System::Gps), Some(13));
        assert_eq!(Code::L1P.priority(System::Galileo), None);
        // GLONASS G1 "CPABX": A is better than X (rtkcmn.c:272).
        assert_eq!(Code::L1A.priority(System::Glonass), Some(12));
        assert_eq!(Code::L1X.priority(System::Glonass), Some(10));
    }

    /// `sat2freq` (`src/rtkcmn.c:766-785`) gives `code2freq` of the system and code: one
    /// code per system gives the value of `frequency`, and a GLONASS code gives the
    /// channel value or `None` without a channel. Expected values are the ICD values.
    #[test]
    fn carrier_frequency_follows_sat2freq() {
        let fixed = [
            (System::Gps, Code::L1C, 1.57542E9),
            (System::Galileo, Code::L7Q, 1.20714E9),
            (System::Qzss, Code::L5X, 1.17645E9),
            (System::BeiDou, Code::L2I, 1.561098E9),
            (System::Navic, Code::L5A, 1.17645E9),
        ];
        for (system, code, hertz) in fixed {
            assert_eq!(code.carrier_frequency(system, None), Some(hertz));
            // the channel is ignored outside GLONASS
            assert_eq!(code.carrier_frequency(system, Some(3)), Some(hertz));
            assert_eq!(code.carrier_frequency(system, None), code.frequency(system));
        }
        let channel = Some(-4);
        assert_eq!(
            Code::L1C.carrier_frequency(System::Glonass, channel),
            Some(1_602_000_000.0 - 4.0 * 562_500.0)
        );
        assert_eq!(
            Code::L2C.carrier_frequency(System::Glonass, channel),
            Code::L2C.glonass_frequency(-4)
        );
        assert_eq!(Code::L1C.carrier_frequency(System::Glonass, None), None);
        assert_eq!(Code::L2C.carrier_frequency(System::Glonass, None), None);
        // band 3 needs no channel: `FREQ3_GLO`, `src/rtklib.h:114`
        assert_eq!(
            Code::L3I.carrier_frequency(System::Glonass, None),
            Some(1.202025E9)
        );
    }
}
