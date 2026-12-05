// Derived from RTKLIB-EX (commit 62d4677), Copyright (c) 2007-2020, T. Takasu. BSD 2-Clause license, see LICENSE.

//! UBX identifiers of systems, satellites and signals.
//!
//! The tables are 1.5.2 (GNSS identifiers, `gnssId`), 1.5.3 (satellite identifiers,
//! `svId`) and 1.5.4 (signal identifiers, `sigId`) of UBX-22008968 R01. The mapping of
//! a signal to a [`Code`] is the C function `ubx_sig` (`src/rcv/ublox.c:178`), because
//! the document names the signals and the C library names the codes.
//!
//! The C table has rows that the document table 4 lacks (Galileo E6, BeiDou B3I, B1 Cd,
//! B2 ad and B3I D2). They are kept. No row of the C table gives another signal than the
//! document for a row that both have.

use rtklib2_core::sat::{Satellite, System};
use rtklib2_core::signal::Code;

/// Number that is added to the `svId` of a QZSS satellite to get the C PRN.
/// C: `prn=svid+(sys==SYS_QZS?192:0)`, `src/rcv/ublox.c:464`.
const QZSS_PRN_OFFSET: u8 = 192;

/// The system of a `gnssId` (1.5.2, table 1). C: `ubx_sys`, `src/rcv/ublox.c:164`.
///
/// Returns `None` for IMES (`gnssId` 4) and for an unknown id: the library has no
/// system for them.
pub fn system(gnss_id: u8) -> Option<System> {
    match gnss_id {
        0 => Some(System::Gps),
        1 => Some(System::Sbas),
        2 => Some(System::Galileo),
        3 => Some(System::BeiDou),
        5 => Some(System::Qzss),
        6 => Some(System::Glonass),
        7 => Some(System::Navic),
        _ => None,
    }
}

/// The satellite of a `gnssId` and an `svId` (1.5.3, table 2).
///
/// QZSS `svId` 1 to 10 is PRN 193 to 202 (`svId` + 192, C `src/rcv/ublox.c:464`). The
/// PRN of every other system is the `svId`. Returns `None` for an unknown system, for
/// the unknown GLONASS satellite `svId` 255 (`src/rcv/ublox.c:466`) and for an `svId`
/// outside the PRN range of the system in this library, which is the C range
/// (`src/rtklib.h:167-245`): GLONASS 28 to 32 and BeiDou 51 to 63 are in table 2 but
/// not in the C range.
///
/// ```
/// use rtklib2_formats::ubx::ids::satellite;
///
/// assert_eq!(satellite(5, 1).unwrap().to_string(), "J01");
/// assert_eq!(satellite(5, 1).unwrap().prn(), 193);
/// assert!(satellite(6, 255).is_none());
/// ```
pub fn satellite(gnss_id: u8, sv_id: u8) -> Option<Satellite> {
    let system = system(gnss_id)?;
    let prn = if system == System::Qzss {
        sv_id.checked_add(QZSS_PRN_OFFSET)?
    } else {
        sv_id
    };
    Satellite::new(system, prn).ok()
}

/// The observation code of a `gnssId` and a `sigId` (1.5.4, table 4). C: `ubx_sig`,
/// `src/rcv/ublox.c:178`.
///
/// Returns `None` for a signal that the table does not list.
pub fn signal(gnss_id: u8, sig_id: u8) -> Option<Code> {
    match (system(gnss_id)?, sig_id) {
        (System::Gps, 0) => Some(Code::L1C),
        (System::Gps, 3) => Some(Code::L2L),
        (System::Gps, 4) => Some(Code::L2S),
        (System::Gps, 6) => Some(Code::L5I),
        (System::Gps, 7) => Some(Code::L5Q),
        (System::Glonass, 0) => Some(Code::L1C),
        (System::Glonass, 2) => Some(Code::L2C),
        (System::Galileo, 0) => Some(Code::L1C),
        (System::Galileo, 1) => Some(Code::L1B),
        (System::Galileo, 3) => Some(Code::L5I),
        (System::Galileo, 4) => Some(Code::L5Q),
        (System::Galileo, 5) => Some(Code::L7I),
        (System::Galileo, 6) => Some(Code::L7Q),
        (System::Galileo, 8) => Some(Code::L6B),
        (System::Galileo, 9) => Some(Code::L6C),
        (System::Galileo, 10) => Some(Code::L6A),
        (System::Qzss, 0) => Some(Code::L1C),
        (System::Qzss, 1) => Some(Code::L1Z),
        (System::Qzss, 4) => Some(Code::L2S),
        (System::Qzss, 5) => Some(Code::L2L),
        (System::Qzss, 8) => Some(Code::L5I),
        (System::Qzss, 9) => Some(Code::L5Q),
        (System::BeiDou, 0 | 1) => Some(Code::L2I),
        (System::BeiDou, 2 | 3) => Some(Code::L7I),
        (System::BeiDou, 4 | 10) => Some(Code::L6I),
        (System::BeiDou, 5) => Some(Code::L1P),
        (System::BeiDou, 6) => Some(Code::L1D),
        (System::BeiDou, 7) => Some(Code::L5P),
        (System::BeiDou, 8) => Some(Code::L5D),
        (System::Navic, 0) => Some(Code::L5A),
        (System::Sbas, 0) => Some(Code::L1C),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sat(gnss_id: u8, sv_id: u8) -> Option<(System, u8)> {
        satellite(gnss_id, sv_id).map(|s| (s.system(), s.prn()))
    }

    /// 1.5.2, table 1: the gnssId column. IMES (4) has no system here.
    #[test]
    fn gnss_ids_of_table_1() {
        let rows = [
            (0, Some(System::Gps)),
            (1, Some(System::Sbas)),
            (2, Some(System::Galileo)),
            (3, Some(System::BeiDou)),
            (4, None),
            (5, Some(System::Qzss)),
            (6, Some(System::Glonass)),
            (7, Some(System::Navic)),
            (8, None),
            (255, None),
        ];
        for (gnss_id, expected) in rows {
            assert_eq!(system(gnss_id), expected, "gnssId {gnss_id}");
        }
    }

    /// 1.5.3, table 2, rows as (gnssId, first svId, last svId, system, PRN of the
    /// first svId). The C PRN ranges (`src/rtklib.h:167-245`) are the same, except
    /// where `table_2_rows_outside_the_c_ranges` says.
    const TABLE_2: [(u8, u8, u8, System, u8); 8] = [
        (0, 1, 32, System::Gps, 1),
        (1, 120, 158, System::Sbas, 120),
        (2, 1, 36, System::Galileo, 1),
        (3, 1, 50, System::BeiDou, 1),  // table 2: B1-B63, C: 1 to 50
        (5, 1, 10, System::Qzss, 193),  // Q1-Q10, PRN = svId + 192
        (6, 1, 27, System::Glonass, 1), // table 2: R1-R32, C: 1 to 27
        (7, 1, 7, System::Navic, 1),
        (7, 8, 14, System::Navic, 8), // C range is 1 to 14, table 2 stops at 7
    ];

    #[test]
    fn satellites_of_table_2() {
        for (gnss_id, first, last, system, first_prn) in TABLE_2 {
            for sv_id in first..=last {
                let prn = first_prn + (sv_id - first);
                assert_eq!(
                    sat(gnss_id, sv_id),
                    Some((system, prn)),
                    "{gnss_id}:{sv_id}"
                );
            }
        }
    }

    /// Just outside each range: svId 0, and the first svId above the C range.
    #[test]
    fn satellites_outside_the_ranges() {
        for (gnss_id, last) in [
            (0, 32),
            (1, 158),
            (2, 36),
            (3, 50),
            (5, 10),
            (6, 27),
            (7, 14),
        ] {
            assert_eq!(sat(gnss_id, 0), None, "{gnss_id}:0");
            assert_eq!(sat(gnss_id, last + 1), None, "{gnss_id}:{}", last + 1);
        }
        assert_eq!(sat(1, 119), None);
        // QZSS: svId 200 + 192 does not fit in a byte.
        assert_eq!(sat(5, 200), None);
        assert_eq!(sat(5, 255), None);
    }

    /// Table 2 has rows that the C PRN ranges do not have: R28-R32 and B51-B63.
    /// `satno` (`src/rtkcmn.c:398`) rejects them, so this function does too.
    #[test]
    fn table_2_rows_outside_the_c_ranges() {
        for sv_id in 28..=32 {
            assert_eq!(sat(6, sv_id), None, "GLONASS {sv_id}");
        }
        for sv_id in 51..=63 {
            assert_eq!(sat(3, sv_id), None, "BeiDou {sv_id}");
        }
    }

    /// The task rule: QZSS svId 1 is J193; table 2 `R?` is GLONASS svId 255.
    #[test]
    fn qzss_and_unknown_glonass() {
        let qzss = satellite(5, 1).unwrap();
        assert_eq!(qzss.to_string(), "J01");
        assert_eq!(qzss.prn(), 193);
        assert_eq!(sat(6, 255), None);
        // IMES I1-I10 (table 2) and an unknown gnssId.
        assert_eq!(sat(4, 1), None);
        assert_eq!(sat(9, 1), None);
    }

    /// 1.5.4, table 4: every row as (gnssId, sigId, expected code). The code is the
    /// RINEX 3 code of the signal that the table names: L1C/A is `1C`, E1 C `1C`,
    /// E1 B `1B`, L2 CL `2L`, L2 CM `2S`, L5 I `5I`, L5 Q `5Q`, E5b `7`, B1I `2I`
    /// (RINEX 3 band 2), B2I `7I`, B1C `1P`, B2a `5P`, QZSS L1S `1Z`, GLONASS L1 OF
    /// `1C`, L2 OF `2C`, NavIC L5 A `5A`. The C table agrees for every row.
    const TABLE_4: [(u8, u8, Code); 27] = [
        (0, 0, Code::L1C),
        (0, 3, Code::L2L),
        (0, 4, Code::L2S),
        (0, 6, Code::L5I),
        (0, 7, Code::L5Q),
        (1, 0, Code::L1C),
        (2, 0, Code::L1C),
        (2, 1, Code::L1B),
        (2, 3, Code::L5I),
        (2, 4, Code::L5Q),
        (2, 5, Code::L7I),
        (2, 6, Code::L7Q),
        (3, 0, Code::L2I),
        (3, 1, Code::L2I),
        (3, 2, Code::L7I),
        (3, 3, Code::L7I),
        (3, 5, Code::L1P),
        (3, 7, Code::L5P),
        (5, 0, Code::L1C),
        (5, 1, Code::L1Z),
        (5, 4, Code::L2S),
        (5, 5, Code::L2L),
        (5, 8, Code::L5I),
        (5, 9, Code::L5Q),
        (6, 0, Code::L1C),
        (6, 2, Code::L2C),
        (7, 0, Code::L5A),
    ];

    #[test]
    fn signals_of_table_4() {
        for (gnss_id, sig_id, code) in TABLE_4 {
            assert_eq!(signal(gnss_id, sig_id), Some(code), "{gnss_id}:{sig_id}");
        }
    }

    /// Rows of C `ubx_sig` (`src/rcv/ublox.c:178-229`) that table 4 does not have.
    #[test]
    fn signals_only_in_the_c_table() {
        let rows = [
            (2, 8, Code::L6B),
            (2, 9, Code::L6C),
            (2, 10, Code::L6A),
            (3, 4, Code::L6I),
            (3, 6, Code::L1D),
            (3, 8, Code::L5D),
            (3, 10, Code::L6I),
        ];
        for (gnss_id, sig_id, code) in rows {
            assert_eq!(signal(gnss_id, sig_id), Some(code), "{gnss_id}:{sig_id}");
        }
    }

    /// Every pair that neither table lists gives `None`: all sigIds of IMES and of an
    /// unknown gnssId, and the ids between the listed ones.
    #[test]
    fn unlisted_signals_are_none() {
        for sig_id in 0..=255 {
            assert_eq!(signal(4, sig_id), None);
            assert_eq!(signal(8, sig_id), None);
        }
        for (gnss_id, sig_id) in [
            (0, 1),
            (0, 2),
            (0, 5),
            (0, 8),
            (1, 1),
            (2, 2),
            (2, 7),
            (2, 11),
        ] {
            assert_eq!(signal(gnss_id, sig_id), None, "{gnss_id}:{sig_id}");
        }
        for (gnss_id, sig_id) in [(3, 9), (3, 11), (5, 2), (5, 3), (5, 6), (5, 7), (5, 10)] {
            assert_eq!(signal(gnss_id, sig_id), None, "{gnss_id}:{sig_id}");
        }
        for (gnss_id, sig_id) in [(6, 1), (6, 3), (7, 1), (7, 2), (255, 0)] {
            assert_eq!(signal(gnss_id, sig_id), None, "{gnss_id}:{sig_id}");
        }
    }
}
