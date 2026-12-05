//! The configuration keys that the GUI uses (6.9 of UBX-22008968 R01).
//!
//! Every key has its name, Key ID, type, scale and unit as in the configuration item
//! tables of 6.9: RATE (6.9.18), SIGNAL (6.9.23), NAVSPG (6.9.14), NAVHPG (6.9.13),
//! USBINPROT (6.9.38), USBOUTPROT (6.9.39), MSGOUT (6.9.11), TMODE (6.9.28) and ITFM
//! (6.9.8). [`ALL`] lists them.
//!
//! [`value_names`] and [`value_name`] give the constant names of the coded values of
//! four keys, [`constellation_enable`] gives the constellation key of a signal key, and
//! [`info`] finds the entry of [`ALL`] for a Key ID.

use super::{KeyId, KeyInfo, ValueKind};

/// Makes one `pub const` of type [`KeyInfo`] and the list [`ALL`] of them.
macro_rules! keys {
    ($($const_name:ident, $name:literal, $id:literal, $kind:ident, $scale:expr, $unit:expr;)*) => {
        $(
            #[doc = concat!($name, ": Key ID ", stringify!($id), ", type ", stringify!($kind), ".")]
            pub const $const_name: KeyInfo = KeyInfo {
                name: $name,
                id: KeyId::new($id),
                kind: ValueKind::$kind,
                scale: $scale,
                unit: $unit,
            };
        )*

        /// Every key of this module.
        pub const ALL: &[KeyInfo] = &[$($const_name),*];
    };
}

keys! {
    RATE_MEAS, "CFG-RATE-MEAS", 0x30210001, U2, Some(0.001), Some("s");
    RATE_NAV, "CFG-RATE-NAV", 0x30210002, U2, None, None;
    SIGNAL_GPS_ENA, "CFG-SIGNAL-GPS_ENA", 0x1031001f, L, None, None;
    SIGNAL_GPS_L1CA_ENA, "CFG-SIGNAL-GPS_L1CA_ENA", 0x10310001, L, None, None;
    SIGNAL_GPS_L2C_ENA, "CFG-SIGNAL-GPS_L2C_ENA", 0x10310003, L, None, None;
    SIGNAL_SBAS_ENA, "CFG-SIGNAL-SBAS_ENA", 0x10310020, L, None, None;
    SIGNAL_SBAS_L1CA_ENA, "CFG-SIGNAL-SBAS_L1CA_ENA", 0x10310005, L, None, None;
    SIGNAL_GAL_ENA, "CFG-SIGNAL-GAL_ENA", 0x10310021, L, None, None;
    SIGNAL_GAL_E1_ENA, "CFG-SIGNAL-GAL_E1_ENA", 0x10310007, L, None, None;
    SIGNAL_GAL_E5B_ENA, "CFG-SIGNAL-GAL_E5B_ENA", 0x1031000a, L, None, None;
    SIGNAL_BDS_ENA, "CFG-SIGNAL-BDS_ENA", 0x10310022, L, None, None;
    SIGNAL_BDS_B1_ENA, "CFG-SIGNAL-BDS_B1_ENA", 0x1031000d, L, None, None;
    SIGNAL_BDS_B2_ENA, "CFG-SIGNAL-BDS_B2_ENA", 0x1031000e, L, None, None;
    SIGNAL_QZSS_ENA, "CFG-SIGNAL-QZSS_ENA", 0x10310024, L, None, None;
    SIGNAL_QZSS_L1CA_ENA, "CFG-SIGNAL-QZSS_L1CA_ENA", 0x10310012, L, None, None;
    SIGNAL_QZSS_L1S_ENA, "CFG-SIGNAL-QZSS_L1S_ENA", 0x10310014, L, None, None;
    SIGNAL_QZSS_L2C_ENA, "CFG-SIGNAL-QZSS_L2C_ENA", 0x10310015, L, None, None;
    SIGNAL_GLO_ENA, "CFG-SIGNAL-GLO_ENA", 0x10310025, L, None, None;
    SIGNAL_GLO_L1_ENA, "CFG-SIGNAL-GLO_L1_ENA", 0x10310018, L, None, None;
    SIGNAL_GLO_L2_ENA, "CFG-SIGNAL-GLO_L2_ENA", 0x1031001a, L, None, None;
    NAVSPG_DYNMODEL, "CFG-NAVSPG-DYNMODEL", 0x20110021, E1, None, None;
    NAVSPG_FIXMODE, "CFG-NAVSPG-FIXMODE", 0x20110011, E1, None, None;
    NAVSPG_INFIL_MINELEV, "CFG-NAVSPG-INFIL_MINELEV", 0x201100a4, I1, None, Some("deg");
    NAVSPG_INFIL_MINCNO, "CFG-NAVSPG-INFIL_MINCNO", 0x201100a3, U1, None, Some("dBHz");
    NAVHPG_DGNSSMODE, "CFG-NAVHPG-DGNSSMODE", 0x20140011, E1, None, None;
    USBINPROT_UBX, "CFG-USBINPROT-UBX", 0x10770001, L, None, None;
    USBINPROT_NMEA, "CFG-USBINPROT-NMEA", 0x10770002, L, None, None;
    USBINPROT_RTCM3X, "CFG-USBINPROT-RTCM3X", 0x10770004, L, None, None;
    USBOUTPROT_UBX, "CFG-USBOUTPROT-UBX", 0x10780001, L, None, None;
    USBOUTPROT_NMEA, "CFG-USBOUTPROT-NMEA", 0x10780002, L, None, None;
    USBOUTPROT_RTCM3X, "CFG-USBOUTPROT-RTCM3X", 0x10780004, L, None, None;
    MSGOUT_UBX_NAV_PVT_USB, "CFG-MSGOUT-UBX_NAV_PVT_USB", 0x20910009, U1, None, None;
    MSGOUT_UBX_NAV_HPPOSLLH_USB, "CFG-MSGOUT-UBX_NAV_HPPOSLLH_USB", 0x20910036, U1, None, None;
    MSGOUT_UBX_NAV_DOP_USB, "CFG-MSGOUT-UBX_NAV_DOP_USB", 0x2091003b, U1, None, None;
    MSGOUT_UBX_NAV_SAT_USB, "CFG-MSGOUT-UBX_NAV_SAT_USB", 0x20910018, U1, None, None;
    MSGOUT_UBX_NAV_SIG_USB, "CFG-MSGOUT-UBX_NAV_SIG_USB", 0x20910348, U1, None, None;
    MSGOUT_UBX_MON_RF_USB, "CFG-MSGOUT-UBX_MON_RF_USB", 0x2091035c, U1, None, None;
    MSGOUT_UBX_RXM_RAWX_USB, "CFG-MSGOUT-UBX_RXM_RAWX_USB", 0x209102a7, U1, None, None;
    MSGOUT_UBX_RXM_SFRBX_USB, "CFG-MSGOUT-UBX_RXM_SFRBX_USB", 0x20910234, U1, None, None;
    // 6.9.28, Table 51 (CFG-TMODE-MODE, E1) and 6.9.8, Table 16 (CFG-ITFM-ENABLE, L).
    TMODE_MODE, "CFG-TMODE-MODE", 0x20030001, E1, None, None;
    ITFM_ENABLE, "CFG-ITFM-ENABLE", 0x1041000d, L, None, None;
}

/// CFG-NAVHPG-DGNSSMODE, Table 23 (6.9.13). The names are the Constant column.
const DGNSSMODE_NAMES: &[(u64, &str)] = &[(2, "RTK_FLOAT"), (3, "RTK_FIXED")];

/// CFG-NAVSPG-FIXMODE, Table 25 (6.9.14).
const FIXMODE_NAMES: &[(u64, &str)] = &[(1, "2DONLY"), (2, "3DONLY"), (3, "AUTO")];

/// CFG-NAVSPG-DYNMODEL, Table 27 (6.9.14). Table 27 marks 9 to 12 as "not available in
/// all products".
const DYNMODEL_NAMES: &[(u64, &str)] = &[
    (0, "PORT"),
    (2, "STAT"),
    (3, "PED"),
    (4, "AUTOMOT"),
    (5, "SEA"),
    (6, "AIR1"),
    (7, "AIR2"),
    (8, "AIR4"),
    (9, "WRIST"),
    (10, "BIKE"),
    (11, "MOWER"),
    (12, "ESCOOTER"),
];

/// CFG-TMODE-MODE, Table 52 (6.9.28).
const TMODE_MODE_NAMES: &[(u64, &str)] = &[(0, "DISABLED"), (1, "SURVEY_IN"), (2, "FIXED")];

/// The listed values of an E1 key and their constant names, in the order of the table.
///
/// Sources: Table 23 (CFG-NAVHPG-DGNSSMODE), Table 25 (CFG-NAVSPG-FIXMODE), Table 27
/// (CFG-NAVSPG-DYNMODEL; 9 to 12 are "not available in all products") and Table 52
/// (CFG-TMODE-MODE), all of UBX-22008968 R01. Every other key gives an empty slice.
pub fn value_names(id: KeyId) -> &'static [(u64, &'static str)] {
    if id == NAVHPG_DGNSSMODE.id {
        DGNSSMODE_NAMES
    } else if id == NAVSPG_FIXMODE.id {
        FIXMODE_NAMES
    } else if id == NAVSPG_DYNMODEL.id {
        DYNMODEL_NAMES
    } else if id == TMODE_MODE.id {
        TMODE_MODE_NAMES
    } else {
        &[]
    }
}

/// The constant name of the value `bits` of the key `id`, or `None` when the key has no
/// list in [`value_names`] or the value is not in it (the caller shows the number).
pub fn value_name(id: KeyId, bits: u64) -> Option<&'static str> {
    value_names(id)
        .iter()
        .find(|(value, _)| *value == bits)
        .map(|(_, name)| *name)
}

/// Each signal key and the constellation key that governs it. 6.9.23 (page 265) says:
/// "The enable items for individual signals are governed by their corresponding
/// constellation enable item". The Key IDs are those of Table 45 (page 265).
const CONSTELLATION_OF_SIGNAL: &[(KeyInfo, KeyInfo)] = &[
    (SIGNAL_GPS_L1CA_ENA, SIGNAL_GPS_ENA),
    (SIGNAL_GPS_L2C_ENA, SIGNAL_GPS_ENA),
    (SIGNAL_SBAS_L1CA_ENA, SIGNAL_SBAS_ENA),
    (SIGNAL_GAL_E1_ENA, SIGNAL_GAL_ENA),
    (SIGNAL_GAL_E5B_ENA, SIGNAL_GAL_ENA),
    (SIGNAL_BDS_B1_ENA, SIGNAL_BDS_ENA),
    (SIGNAL_BDS_B2_ENA, SIGNAL_BDS_ENA),
    (SIGNAL_QZSS_L1CA_ENA, SIGNAL_QZSS_ENA),
    (SIGNAL_QZSS_L1S_ENA, SIGNAL_QZSS_ENA),
    (SIGNAL_QZSS_L2C_ENA, SIGNAL_QZSS_ENA),
    (SIGNAL_GLO_L1_ENA, SIGNAL_GLO_ENA),
    (SIGNAL_GLO_L2_ENA, SIGNAL_GLO_ENA),
];

/// The constellation enable key that governs the signal enable key `id` (6.9.23,
/// Table 45), or `None` for every other key, also for the constellation keys.
pub fn constellation_enable(id: KeyId) -> Option<KeyId> {
    CONSTELLATION_OF_SIGNAL
        .iter()
        .find(|(signal, _)| signal.id == id)
        .map(|(_, constellation)| constellation.id)
}

/// The entry of [`ALL`] for the Key ID `id`, or `None` when this module does not list
/// the key.
pub fn info(id: KeyId) -> Option<&'static KeyInfo> {
    ALL.iter().find(|info| info.id == id)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn info_finds_every_listed_key_and_no_other() {
        for listed in ALL {
            let found = info(listed.id).expect("a listed key is found");
            assert_eq!(found.name, listed.name);
            assert_eq!(found.id, listed.id);
        }
        // The Key ID 0x20110021 is CFG-NAVSPG-DYNMODEL (6.9.14, UBX-22008968 R01).
        assert_eq!(
            info(KeyId::new(0x2011_0021)).map(|found| found.name),
            Some("CFG-NAVSPG-DYNMODEL")
        );
        // CFG-UART1-BAUDRATE (0x40520001) is not a key of this module.
        assert!(info(KeyId::new(0x4052_0001)).is_none());
    }
}
