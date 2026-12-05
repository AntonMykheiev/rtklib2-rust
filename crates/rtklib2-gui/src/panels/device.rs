//! The device panel: the version of the receiver (UBX-MON-VER) and the state of the RF
//! part, one column for each RF block (UBX-MON-RF).

use std::time::Instant;

use eframe::egui;
use rtklib2_formats::ubx::Message;
use rtklib2_formats::ubx::cfg::keys;
use rtklib2_formats::ubx::mon::{
    AntennaPower, AntennaStatus, JammingState, MonRf, MonVer, RfBlock, RfBlockId,
};

use super::{not_listed_text, value_label};
use crate::message::Latest;

/// The largest value of the AGC monitor (`agcCnt`, UBX-22008968 R01, 3.14.9.1).
const AGC_MAX: u16 = 8191;
/// `cwSuppression` when there is no CW jamming (3.14.9.1).
const CW_NONE: u8 = 0;
/// `cwSuppression` when there is strong CW jamming (3.14.9.1).
const CW_STRONG: u8 = 255;
/// Said on the label of the jamming state: the monitor is off by default.
/// The key name comes from the library (rule X3 of RR-13).
pub(crate) fn jamming_hover() -> String {
    format!(
        "The receiver gives 0 (unknown or monitor off) when its interference monitor is off ({}, default false).",
        keys::ITFM_ENABLE.name
    )
}
/// Said while the version values come from a connection that has ended.
const OLD_VERSION_TEXT: &str = "From the last connection";

/// The text of the band of an RF block (3.14.9.1, `blockId`).
pub(crate) fn band_text(id: RfBlockId) -> String {
    match id {
        RfBlockId::L1 => "L1 band".to_owned(),
        RfBlockId::L2OrL5 => "L2 or L5 band".to_owned(),
        RfBlockId::Other(raw) => not_listed_text(raw),
    }
}

/// The text of the jamming state (3.14.9.1, `jammingState`).
pub(crate) fn jamming_text(state: JammingState) -> String {
    match state {
        JammingState::Unknown => "unknown or monitor off",
        JammingState::Ok => "ok, no significant jamming",
        JammingState::Warning => "warning, interference visible, fix ok",
        JammingState::Critical => "critical, interference visible, no fix",
    }
    .to_owned()
}

/// The text of the antenna status (3.14.9.1, `antStatus`).
pub(crate) fn antenna_status_text(status: AntennaStatus) -> String {
    match status {
        AntennaStatus::Init => "init".to_owned(),
        AntennaStatus::DontKnow => "do not know".to_owned(),
        AntennaStatus::Ok => "ok".to_owned(),
        AntennaStatus::Short => "short circuit".to_owned(),
        AntennaStatus::Open => "open circuit".to_owned(),
        AntennaStatus::Other(raw) => not_listed_text(raw),
    }
}

/// The text of the antenna power (3.14.9.1, `antPower`).
pub(crate) fn antenna_power_text(power: AntennaPower) -> String {
    match power {
        AntennaPower::Off => "off".to_owned(),
        AntennaPower::On => "on".to_owned(),
        AntennaPower::DontKnow => "do not know".to_owned(),
        AntennaPower::Other(raw) => not_listed_text(raw),
    }
}

/// The POST status word: `0x` and 8 hex digits (3.14.9.1, `postStatus`).
pub(crate) fn post_status_text(word: u32) -> String {
    format!("0x{word:08x}")
}

/// The rows of the version table: software, hardware, then one row for each extension
/// string in the order of the message, or "none" (3.14.15).
pub(crate) fn version_rows(ver: &MonVer) -> Vec<(String, String)> {
    let mut rows = vec![
        ("Software".to_owned(), ver.software.clone()),
        ("Hardware".to_owned(), ver.hardware.clone()),
    ];
    if ver.extensions.is_empty() {
        rows.push(("Extensions".to_owned(), "none".to_owned()));
    }
    for (index, extension) in ver.extensions.iter().enumerate() {
        rows.push((format!("Extension {}", index + 1), extension.clone()));
    }
    rows
}

/// The label of the row of the jamming state; it carries the hover text.
pub(crate) const JAMMING_LABEL: &str = "Jamming state";

/// The label of the AGC row.
fn agc_label() -> String {
    format!("AGC count (0 to {AGC_MAX})")
}

/// The label of the CW row.
fn cw_label() -> String {
    format!("CW suppression ({CW_NONE} none, {CW_STRONG} strong)")
}

/// The text of each row of one block, in the order of the table of the planner.
fn block_cells(block: &RfBlock) -> Vec<(String, String)> {
    vec![
        ("Band".to_owned(), band_text(block.block_id)),
        (JAMMING_LABEL.to_owned(), jamming_text(block.jamming)),
        (
            "Antenna status".to_owned(),
            antenna_status_text(block.antenna_status),
        ),
        (
            "Antenna power".to_owned(),
            antenna_power_text(block.antenna_power),
        ),
        ("Noise per ms".to_owned(), block.noise_per_ms.to_string()),
        (agc_label(), block.agc_count.to_string()),
        (cw_label(), block.cw_suppression.to_string()),
        ("I offset".to_owned(), block.offset_i.to_string()),
        ("I magnitude".to_owned(), block.magnitude_i.to_string()),
        ("Q offset".to_owned(), block.offset_q.to_string()),
        ("Q magnitude".to_owned(), block.magnitude_q.to_string()),
        (
            "POST status".to_owned(),
            post_status_text(block.post_status),
        ),
    ]
}

/// The table of the RF part: each row has its label and one text for each block, in
/// the order of the message.
pub(crate) fn rf_rows(rf: &MonRf) -> Vec<(String, Vec<String>)> {
    let blocks: Vec<Vec<(String, String)>> = rf.blocks.iter().map(block_cells).collect();
    let Some(first) = blocks.first() else {
        return Vec::new();
    };
    (0..first.len())
        .map(|row| {
            (
                first[row].0.clone(),
                blocks.iter().map(|b| b[row].1.clone()).collect(),
            )
        })
        .collect()
}

/// Draws the device panel. `ended` is true after a disconnect: the version values are
/// then grey at once.
pub(crate) fn show(
    ui: &mut egui::Ui,
    ver: Option<&MonVer>,
    rf: Option<&Latest<MonRf>>,
    ended: bool,
    now: Instant,
) {
    ui.heading("Version");
    match ver {
        Some(ver) => {
            if ended {
                ui.label(OLD_VERSION_TEXT);
            }
            egui::Grid::new("device_version")
                .striped(true)
                .num_columns(2)
                .show(ui, |ui| {
                    for (name, text) in version_rows(ver) {
                        ui.label(name);
                        value_label(ui, text, ended);
                        ui.end_row();
                    }
                });
        }
        None => {
            ui.label(format!(
                "No {} yet (the program polls it when the port opens)",
                MonVer::NAME
            ));
        }
    }
    ui.separator();
    ui.heading("RF");
    match rf {
        Some(rf) => {
            let stale = rf.is_stale(now);
            egui::Grid::new("device_rf").striped(true).show(ui, |ui| {
                for (name, cells) in rf_rows(&rf.value) {
                    let label = ui.label(&name);
                    if name == JAMMING_LABEL {
                        label.on_hover_text(jamming_hover());
                    }
                    for cell in cells {
                        value_label(ui, cell, stale);
                    }
                    ui.end_row();
                }
            });
            if rf.value.blocks.is_empty() {
                ui.label("The message holds no RF block");
            }
        }
        None => {
            ui.label(format!(
                "No {} yet (it comes when the GUI messages are on)",
                MonRf::NAME
            ));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // One assert for each code of the document (3.14.9.1).
    // The hover names the key from the library (rule X3 of RR-13); the words are the old
    // ones.
    #[test]
    fn the_jamming_hover_names_the_key_of_the_library() {
        assert!(jamming_hover().contains(keys::ITFM_ENABLE.name));
        assert_eq!(
            jamming_hover(),
            "The receiver gives 0 (unknown or monitor off) when its interference monitor is off (CFG-ITFM-ENABLE, default false)."
        );
    }

    #[test]
    fn band_texts() {
        assert_eq!(band_text(RfBlockId::L1), "L1 band");
        assert_eq!(band_text(RfBlockId::L2OrL5), "L2 or L5 band");
        assert_eq!(band_text(RfBlockId::Other(7)), "not listed (7)");
    }

    #[test]
    fn jamming_texts() {
        assert_eq!(
            jamming_text(JammingState::Unknown),
            "unknown or monitor off"
        );
        assert_eq!(jamming_text(JammingState::Ok), "ok, no significant jamming");
        assert_eq!(
            jamming_text(JammingState::Warning),
            "warning, interference visible, fix ok"
        );
        assert_eq!(
            jamming_text(JammingState::Critical),
            "critical, interference visible, no fix"
        );
    }

    #[test]
    fn antenna_status_texts() {
        assert_eq!(antenna_status_text(AntennaStatus::Init), "init");
        assert_eq!(antenna_status_text(AntennaStatus::DontKnow), "do not know");
        assert_eq!(antenna_status_text(AntennaStatus::Ok), "ok");
        assert_eq!(antenna_status_text(AntennaStatus::Short), "short circuit");
        assert_eq!(antenna_status_text(AntennaStatus::Open), "open circuit");
        assert_eq!(
            antenna_status_text(AntennaStatus::Other(5)),
            "not listed (5)"
        );
    }

    #[test]
    fn antenna_power_texts() {
        assert_eq!(antenna_power_text(AntennaPower::Off), "off");
        assert_eq!(antenna_power_text(AntennaPower::On), "on");
        assert_eq!(antenna_power_text(AntennaPower::DontKnow), "do not know");
        assert_eq!(antenna_power_text(AntennaPower::Other(3)), "not listed (3)");
    }

    #[test]
    fn post_status_has_eight_hex_digits() {
        assert_eq!(post_status_text(0xa5), "0x000000a5");
        assert_eq!(post_status_text(0xdead_beef), "0xdeadbeef");
    }

    // The MON-VER reply of the operator's receiver: epic comment 19111 of RR-13 (220
    // bytes = 40 + 6 * 30, 3.14.15). `swVersion` at offset 0, `hwVersion` at 30 and the
    // six extension strings at 40, 70, 100, 130, 160 and 190, each ended by a zero byte.
    #[test]
    fn the_version_rows_follow_the_message() {
        let mut payload = vec![0u8; 220];
        let fields: [(usize, &[u8]); 8] = [
            (0, b"EXT CORE 1.00 (0fa0ae)"),
            (30, b"00190000"),
            (40, b"ROM BASE 0x118B2060"),
            (70, b"FWVER=HPG 1.32"),
            (100, b"PROTVER=27.31"),
            (130, b"MOD=ZED-F9P"),
            (160, b"GPS;GLO;GAL;BDS"),
            (190, b"SBAS;QZSS"),
        ];
        for (offset, text) in fields {
            payload[offset..offset + text.len()].copy_from_slice(text);
        }
        let ver = MonVer::from_payload(&payload).unwrap();
        let row = |name: &str, text: &str| (name.to_owned(), text.to_owned());
        assert_eq!(
            version_rows(&ver),
            [
                row("Software", "EXT CORE 1.00 (0fa0ae)"),
                row("Hardware", "00190000"),
                row("Extension 1", "ROM BASE 0x118B2060"),
                row("Extension 2", "FWVER=HPG 1.32"),
                row("Extension 3", "PROTVER=27.31"),
                row("Extension 4", "MOD=ZED-F9P"),
                row("Extension 5", "GPS;GLO;GAL;BDS"),
                row("Extension 6", "SBAS;QZSS"),
            ]
        );
        let bare = MonVer::from_payload(&[0u8; 40]).unwrap();
        assert_eq!(version_rows(&bare)[2], row("Extensions", "none"));
    }

    // The rows have one cell for each block, in the order of the message. Every number
    // field of each block has its own value, so a swap of two fields fails. Layout of a
    // block (3.14.9.1, offsets inside the 24 bytes): blockId 0, flags 1 (jammingState in
    // bits 1..0), antStatus 2, antPower 3, postStatus 4 (U4, little endian), noisePerMS
    // 12 (U2), agcCnt 14 (U2), cwSuppression 16, ofsI 17 (I1), magI 18, ofsQ 19 (I1),
    // magQ 20. A negative I1 is the two's complement byte.
    #[test]
    fn the_rf_rows_have_one_column_for_each_block() {
        let mut payload = vec![0u8; 4 + 2 * 24];
        payload[1] = 2; // nBlocks
        let first: [(usize, &[u8]); 9] = [
            (0, &[0]),
            (1, &[1]),
            (2, &[2]),
            (3, &[1]),
            (4, &[0x04, 0x03, 0x02, 0x01]),
            (12, &1001u16.to_le_bytes()),
            (14, &2002u16.to_le_bytes()),
            (16, &[33]),
            (17, &[0xfb, 61, 7, 71]),
        ];
        let second: [(usize, &[u8]); 9] = [
            (0, &[1]),
            (1, &[3]),
            (2, &[3]),
            (3, &[0]),
            (4, &[0x0d, 0x0c, 0x0b, 0x0a]),
            (12, &3003u16.to_le_bytes()),
            (14, &4004u16.to_le_bytes()),
            (16, &[44]),
            (17, &[0xf7, 81, 11, 91]),
        ];
        for (block, fields) in [(0, &first[..]), (1, &second[..])] {
            for (offset, bytes) in fields {
                let at = 4 + block * 24 + offset;
                payload[at..at + bytes.len()].copy_from_slice(bytes);
            }
        }
        let rf = MonRf::from_payload(&payload).unwrap();
        let rows = rf_rows(&rf);
        let row =
            |name: &str, a: &str, b: &str| (name.to_owned(), vec![a.to_owned(), b.to_owned()]);
        assert_eq!(
            rows,
            [
                row("Band", "L1 band", "L2 or L5 band"),
                row(
                    "Jamming state",
                    "ok, no significant jamming",
                    "critical, interference visible, no fix"
                ),
                row("Antenna status", "ok", "short circuit"),
                row("Antenna power", "on", "off"),
                row("Noise per ms", "1001", "3003"),
                row("AGC count (0 to 8191)", "2002", "4004"),
                row("CW suppression (0 none, 255 strong)", "33", "44"),
                row("I offset", "-5", "-9"),
                row("I magnitude", "61", "81"),
                row("Q offset", "7", "11"),
                row("Q magnitude", "71", "91"),
                row("POST status", "0x01020304", "0x0a0b0c0d"),
            ]
        );
        let empty = MonRf::from_payload(&[0, 0, 0, 0]).unwrap();
        assert!(rf_rows(&empty).is_empty());
    }
}
