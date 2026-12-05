//! The configuration keys that the GUI uses (6.9 of UBX-22008968 R01).
//!
//! Every key has its name, Key ID, type, scale and unit as in the configuration item
//! tables of 6.9: RATE (6.9.18), SIGNAL (6.9.23), NAVSPG (6.9.14), NAVHPG (6.9.13),
//! USBINPROT (6.9.38), USBOUTPROT (6.9.39) and MSGOUT (6.9.11). [`ALL`] lists them.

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
}
