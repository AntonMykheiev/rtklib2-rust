//! The panels of the main window, and the small text and colour helpers that they
//! share.

use eframe::egui;
use rtklib2_core::sat::{Satellite, System};
use rtklib2_formats::ubx::nav_sat::{Health, SignalQuality};

pub(crate) mod connection;
pub(crate) mod fix;
pub(crate) mod messages;
pub(crate) mod signals;
pub(crate) mod sky;

/// Colour of a value that is older than the stale limit.
pub(crate) const STALE_COLOR: egui::Color32 = egui::Color32::GRAY;

/// The label of a satellite: the id of the library (`G05`), or the raw `gnssId` and
/// `svId` when the library has no satellite for them.
pub(crate) fn satellite_label(satellite: Option<Satellite>, gnss_id: u8, sv_id: u8) -> String {
    match satellite {
        Some(satellite) => satellite.to_string(),
        None => format!("?{gnss_id}/{sv_id}"),
    }
}

/// The name of a system for the legend; `None` is a satellite that has no system.
pub(crate) fn system_name(system: Option<System>) -> &'static str {
    match system {
        Some(System::Gps) => "GPS",
        Some(System::Glonass) => "GLONASS",
        Some(System::Galileo) => "Galileo",
        Some(System::Qzss) => "QZSS",
        Some(System::BeiDou) => "BeiDou",
        Some(System::Navic) => "NavIC",
        Some(System::Sbas) => "SBAS",
        _ => "other",
    }
}

/// The colour of a system (start values of RR-23, `untested`).
pub(crate) fn system_color(system: Option<System>) -> egui::Color32 {
    match system {
        Some(System::Gps) => egui::Color32::from_rgb(66, 133, 244),
        Some(System::Glonass) => egui::Color32::from_rgb(219, 68, 55),
        Some(System::Galileo) => egui::Color32::from_rgb(15, 157, 88),
        Some(System::Qzss) => egui::Color32::from_rgb(171, 71, 188),
        Some(System::BeiDou) => egui::Color32::from_rgb(244, 160, 0),
        Some(System::Navic) => egui::Color32::from_rgb(0, 172, 193),
        Some(System::Sbas) => egui::Color32::from_rgb(120, 144, 156),
        _ => egui::Color32::from_rgb(158, 158, 158),
    }
}

/// The text of a signal quality indicator (UBX-22008968 R01, 3.15.16, `qualityInd`).
pub(crate) fn quality_text(quality: SignalQuality) -> String {
    match quality {
        SignalQuality::NoSignal => "no signal".to_owned(),
        SignalQuality::Searching => "searching".to_owned(),
        SignalQuality::Acquired => "acquired".to_owned(),
        SignalQuality::Unusable => "unusable".to_owned(),
        SignalQuality::CodeLocked => "code locked".to_owned(),
        SignalQuality::CodeAndCarrierLocked => "code and carrier locked".to_owned(),
        SignalQuality::Other(raw) => format!("unknown ({raw})"),
    }
}

/// The text of a health flag (3.15.16, `health`).
pub(crate) fn health_text(health: Health) -> String {
    match health {
        Health::Unknown => "unknown".to_owned(),
        Health::Healthy => "healthy".to_owned(),
        Health::Unhealthy => "unhealthy".to_owned(),
        Health::Other(raw) => format!("unknown ({raw})"),
    }
}

/// A text label, grey when the value is stale.
pub(crate) fn value_label(ui: &mut egui::Ui, text: impl Into<String>, stale: bool) {
    let text = egui::RichText::new(text);
    ui.label(if stale { text.color(STALE_COLOR) } else { text });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn satellite_label_uses_the_library_id_or_the_raw_ids() {
        // `G05`: the C satellite id of GPS PRN 5 (RTKLIB `satno2id`).
        let gps5 = Satellite::new(System::Gps, 5).unwrap();
        assert_eq!(satellite_label(Some(gps5), 0, 5), "G05");
        assert_eq!(satellite_label(None, 4, 9), "?4/9");
    }

    // Texts of the six listed qualities and of an unlisted value (3.15.16).
    #[test]
    fn quality_and_health_texts() {
        assert_eq!(quality_text(SignalQuality::NoSignal), "no signal");
        assert_eq!(quality_text(SignalQuality::Searching), "searching");
        assert_eq!(quality_text(SignalQuality::Acquired), "acquired");
        assert_eq!(quality_text(SignalQuality::Unusable), "unusable");
        assert_eq!(quality_text(SignalQuality::CodeLocked), "code locked");
        assert_eq!(
            quality_text(SignalQuality::CodeAndCarrierLocked),
            "code and carrier locked"
        );
        assert_eq!(quality_text(SignalQuality::Other(9)), "unknown (9)");
        assert_eq!(health_text(Health::Unknown), "unknown");
        assert_eq!(health_text(Health::Healthy), "healthy");
        assert_eq!(health_text(Health::Unhealthy), "unhealthy");
        assert_eq!(health_text(Health::Other(3)), "unknown (3)");
    }

    #[test]
    fn every_system_has_its_own_name_and_colour() {
        let systems = [
            System::Gps,
            System::Glonass,
            System::Galileo,
            System::Qzss,
            System::BeiDou,
            System::Navic,
            System::Sbas,
        ];
        for (i, a) in systems.iter().enumerate() {
            for b in &systems[i + 1..] {
                assert_ne!(system_name(Some(*a)), system_name(Some(*b)));
                assert_ne!(system_color(Some(*a)), system_color(Some(*b)));
            }
            assert_ne!(system_color(Some(*a)), system_color(None));
        }
        assert_eq!(system_name(None), "other");
    }
}
