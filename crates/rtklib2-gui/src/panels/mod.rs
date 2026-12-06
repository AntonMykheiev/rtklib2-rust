//! The panels of the main window, and the small text and colour helpers that they
//! share.

use eframe::egui;
use rtklib2_core::sat::{Satellite, System};
use rtklib2_formats::ubx::ids;
use rtklib2_formats::ubx::nav_sat::{Health, SignalQuality};

pub(crate) mod config;
pub(crate) mod connection;
pub(crate) mod dashboard;
pub(crate) mod device;
pub(crate) mod fix;
pub(crate) mod messages;
pub(crate) mod rtklib2;
pub(crate) mod signals;
pub(crate) mod sky;

/// A plot that the user cannot move: zoom, drag, scroll and boxed zoom are off. All
/// plots of the program start from it.
pub(crate) fn fixed_plot<'a>(id: impl egui::AsIdSalt) -> egui_plot::Plot<'a> {
    egui_plot::Plot::new(id)
        .allow_zoom(false)
        .allow_drag(false)
        .allow_scroll(false)
        .allow_boxed_zoom(false)
}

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

/// The system of a satellite: the one of the library satellite, or else the one that
/// `gnssId` names (UBX-22008968 R01, 1.5.2). A satellite that the library drops (for
/// example BeiDou above 50 or GLONASS 255) has no library satellite but still has its
/// system.
pub(crate) fn system_of(satellite: Option<Satellite>, gnss_id: u8) -> Option<System> {
    satellite
        .map(|s| s.system())
        .or_else(|| ids::system(gnss_id))
}

/// "yes" or "no".
pub(crate) fn yes_no(flag: bool) -> &'static str {
    if flag { "yes" } else { "no" }
}

/// The text of a value that the document does not list.
pub(crate) fn not_listed_text(raw: u8) -> String {
    format!("not listed ({raw})")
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
        // `System` is `non_exhaustive`, so `Some(_)` needs an arm of its own.
        None | Some(_) => "other",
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
        // `System` is `non_exhaustive`, so `Some(_)` needs an arm of its own.
        None | Some(_) => egui::Color32::from_rgb(158, 158, 158),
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
        SignalQuality::Other(raw) => not_listed_text(raw),
    }
}

/// The text of a health flag (3.15.16, `health`).
pub(crate) fn health_text(health: Health) -> String {
    match health {
        Health::Unknown => "unknown".to_owned(),
        Health::Healthy => "healthy".to_owned(),
        Health::Unhealthy => "unhealthy".to_owned(),
        Health::Other(raw) => not_listed_text(raw),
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
        assert_eq!(quality_text(SignalQuality::Other(9)), "not listed (9)");
        assert_eq!(health_text(Health::Unknown), "unknown");
        assert_eq!(health_text(Health::Healthy), "healthy");
        assert_eq!(health_text(Health::Unhealthy), "unhealthy");
        assert_eq!(health_text(Health::Other(3)), "not listed (3)");
    }

    // A satellite that the library drops keeps the system of its `gnssId` (1.5.2:
    // gnssId 3 is BeiDou, 6 is GLONASS). BeiDou svId 60 and GLONASS svId 255 (1.5.3)
    // have no library satellite.
    #[test]
    fn a_dropped_satellite_keeps_its_system() {
        assert_eq!(ids::satellite(3, 60), None);
        assert_eq!(ids::satellite(6, 255), None);
        assert_eq!(system_of(None, 3), Some(System::BeiDou));
        assert_eq!(system_of(None, 6), Some(System::Glonass));
        assert_eq!(system_of(None, 4), None, "IMES has no system");
        let gps5 = Satellite::new(System::Gps, 5).unwrap();
        assert_eq!(system_of(Some(gps5), 0), Some(System::Gps));
    }

    #[test]
    fn yes_no_texts() {
        assert_eq!(yes_no(true), "yes");
        assert_eq!(yes_no(false), "no");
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
