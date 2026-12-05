//! The signal panel: a bar chart of C/N0 with one bar for each signal, and a table of
//! the fields of UBX-NAV-SIG.

use std::time::Instant;

use eframe::egui;
use egui_plot::{Bar, BarChart, Plot};
use rtklib2_core::sat::System;
use rtklib2_formats::ubx::Message;
use rtklib2_formats::ubx::nav_sat::{CorrectionSource, IonoModel, NavSig, SignalInfo};

use super::{
    STALE_COLOR, health_text, not_listed_text, quality_text, satellite_label, system_color,
    system_of, value_label, yes_no,
};
use crate::message::Latest;

/// Height of the chart in points (start value of RR-23, `untested`).
const CHART_HEIGHT: f32 = 220.0;
/// Width of one bar on the argument axis.
const BAR_WIDTH: f64 = 0.8;
/// The distance of two bars on the argument axis.
const BAR_SPACING: f64 = 1.0;
/// The width of the outline of a bar in points.
const BAR_OUTLINE_WIDTH: f32 = 1.0;
/// The title of the value axis and of the C/N0 column.
const CNO_AXIS_LABEL: &str = "C/N0 (dB-Hz)";
/// The empty space between the bars of two satellites, on the argument axis.
const SATELLITE_GAP: f64 = 1.0;
/// The top of the chart in dB-Hz; the strongest signals are below it (start value).
const CHART_TOP_DBHZ: f64 = 60.0;
/// A bar that is not used in the solution keeps this part of its colour.
const UNUSED_STRENGTH: f32 = 0.35;
/// A mark of the axis belongs to a bar when it is closer than this.
const AXIS_MATCH: f64 = 0.25;

/// One bar of the chart.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct BarSpec {
    /// Place on the argument axis.
    pub(crate) x: f64,
    /// The text of the axis mark and the tooltip, for example `G05 1C`.
    pub(crate) label: String,
    /// Carrier to noise ratio in dB-Hz.
    pub(crate) cno_dbhz: f64,
    /// The pseudorange of the signal is used in the solution (`prUsed`).
    pub(crate) used: bool,
    /// The system of the satellite.
    pub(crate) system: Option<System>,
}

/// The text of the observation code of a signal, or the raw `sigId` when the library
/// has no code for it.
fn code_text(signal: &SignalInfo) -> String {
    match signal.code {
        Some(code) => code.to_string(),
        None => format!("sig{}", signal.sig_id),
    }
}

/// The signals sorted by `gnssId`, `svId` and `sigId`: the order of the bars and of the
/// rows of the table.
fn sorted_signals(signals: &[SignalInfo]) -> Vec<&SignalInfo> {
    let mut sorted: Vec<&SignalInfo> = signals.iter().collect();
    sorted.sort_by_key(|s| (s.gnss_id, s.sv_id, s.sig_id));
    sorted
}

/// The bars of the chart, in the order of [`sorted_signals`], one bar each,
/// [`BAR_SPACING`] apart; a gap of [`SATELLITE_GAP`] stands between two satellites.
pub(crate) fn bar_specs(signals: &[SignalInfo]) -> Vec<BarSpec> {
    let sorted = sorted_signals(signals);
    let mut specs = Vec::with_capacity(sorted.len());
    let mut x = 0.0;
    let mut previous: Option<(u8, u8)> = None;
    for signal in sorted {
        let satellite = (signal.gnss_id, signal.sv_id);
        if previous.is_some_and(|p| p != satellite) {
            x += SATELLITE_GAP;
        }
        previous = Some(satellite);
        specs.push(BarSpec {
            x,
            label: format!(
                "{} {}",
                satellite_label(signal.satellite, signal.gnss_id, signal.sv_id),
                code_text(signal)
            ),
            cno_dbhz: f64::from(signal.cno_dbhz),
            used: signal.pr_used,
            system: system_of(signal.satellite, signal.gnss_id),
        });
        x += BAR_SPACING;
    }
    specs
}

/// The label of the axis mark at `value`, if a bar stands there.
fn axis_label(specs: &[BarSpec], value: f64) -> String {
    specs
        .iter()
        .find(|spec| (spec.x - value).abs() < AXIS_MATCH)
        .map(|spec| spec.label.clone())
        .unwrap_or_default()
}

/// The text of a correction source (3.15.18, `corrSource`).
pub(crate) fn correction_source_text(source: CorrectionSource) -> String {
    match source {
        CorrectionSource::None => "none".to_owned(),
        CorrectionSource::Sbas => "SBAS".to_owned(),
        CorrectionSource::BeiDou => "BeiDou".to_owned(),
        CorrectionSource::Rtcm2 => "RTCM 2".to_owned(),
        CorrectionSource::Rtcm3Osr => "RTCM 3 OSR".to_owned(),
        CorrectionSource::Rtcm3Ssr => "RTCM 3 SSR".to_owned(),
        CorrectionSource::Slas => "QZSS SLAS".to_owned(),
        CorrectionSource::Spartn => "SPARTN".to_owned(),
        CorrectionSource::Clas => "CLAS".to_owned(),
        CorrectionSource::Other(raw) => not_listed_text(raw),
    }
}

/// The text of an ionospheric model (3.15.18, `ionoModel`).
pub(crate) fn iono_model_text(model: IonoModel) -> String {
    match model {
        IonoModel::None => "none".to_owned(),
        IonoModel::KlobucharGps => "Klobuchar (GPS)".to_owned(),
        IonoModel::Sbas => "SBAS".to_owned(),
        IonoModel::KlobucharBeiDou => "Klobuchar (BeiDou)".to_owned(),
        IonoModel::DualFrequency => "dual frequency".to_owned(),
        IonoModel::Other(raw) => not_listed_text(raw),
    }
}

/// Draws the chart.
fn chart(ui: &mut egui::Ui, specs: &[BarSpec], stale: bool) {
    let bars: Vec<Bar> = specs
        .iter()
        .map(|spec| {
            let mut color = if stale {
                STALE_COLOR
            } else {
                system_color(spec.system)
            };
            if !spec.used {
                color = color.gamma_multiply(UNUSED_STRENGTH);
            }
            Bar::new(spec.x, spec.cno_dbhz)
                .name(&spec.label)
                .width(BAR_WIDTH)
                .fill(color)
                .stroke(egui::Stroke::new(BAR_OUTLINE_WIDTH, color))
        })
        .collect();
    let labels = specs.to_vec();
    Plot::new("signal_chart")
        .height(CHART_HEIGHT)
        .allow_zoom(false)
        .allow_drag(false)
        .allow_scroll(false)
        .allow_boxed_zoom(false)
        .show_grid([false, true])
        .include_y(0.0)
        .include_y(CHART_TOP_DBHZ)
        .y_axis_label(CNO_AXIS_LABEL)
        .x_axis_formatter(move |mark, _| axis_label(&labels, mark.value))
        .show(ui, |plot_ui| {
            plot_ui.bar_chart(BarChart::new("C/N0", bars));
        });
}

/// Draws the table of the signals.
fn table(ui: &mut egui::Ui, signals: &[SignalInfo], stale: bool) {
    egui::ScrollArea::both()
        .auto_shrink([false, true])
        .show(ui, |ui| {
            egui::Grid::new("signal_table")
                .striped(true)
                .num_columns(12)
                .show(ui, |ui| {
                    for title in [
                        "Sat",
                        "Signal",
                        "freqId",
                        CNO_AXIS_LABEL,
                        "Quality",
                        "Health",
                        "prRes (m)",
                        "Used (pr/cr/do)",
                        "Corrections",
                        "Corr. source",
                        "Iono model",
                        "Smoothed",
                    ] {
                        ui.strong(title);
                    }
                    ui.end_row();
                    for s in sorted_signals(signals) {
                        let cells = [
                            satellite_label(s.satellite, s.gnss_id, s.sv_id),
                            code_text(s),
                            s.freq_id.to_string(),
                            s.cno_dbhz.to_string(),
                            quality_text(s.quality),
                            health_text(s.health),
                            format!("{:.1}", s.pr_res_m),
                            format!(
                                "{} / {} / {}",
                                yes_no(s.pr_used),
                                yes_no(s.cr_used),
                                yes_no(s.do_used)
                            ),
                            format!(
                                "{} / {} / {}",
                                yes_no(s.pr_corr_used),
                                yes_no(s.cr_corr_used),
                                yes_no(s.do_corr_used)
                            ),
                            correction_source_text(s.correction_source),
                            iono_model_text(s.iono_model),
                            yes_no(s.pr_smoothed).to_owned(),
                        ];
                        for cell in cells {
                            value_label(ui, cell, stale);
                        }
                        ui.end_row();
                    }
                });
        });
}

/// Draws the signal panel.
pub(crate) fn show(ui: &mut egui::Ui, sig: Option<&Latest<NavSig>>, now: Instant) {
    ui.heading("Signals");
    let Some(sig) = sig else {
        ui.label(format!("No {} yet", NavSig::NAME));
        return;
    };
    let stale = sig.is_stale(now);
    let specs = bar_specs(&sig.value.signals);
    ui.label("Dark bar: the signal is used in the solution (prUsed). Pale bar: not used.");
    chart(ui, &specs, stale);
    ui.separator();
    table(ui, &sig.value.signals, stale);
}

#[cfg(test)]
mod tests {
    use super::*;

    fn signal(gnss_id: u8, sv_id: u8, sig_id: u8, cno: u8, used: bool) -> SignalInfo {
        let mut payload = vec![0u8; 8 + 16];
        payload[5] = 1; // numSigs (version 0 at offset 4)
        payload[8] = gnss_id;
        payload[9] = sv_id;
        payload[10] = sig_id;
        let mut info = NavSig::from_payload(&payload).unwrap().signals.remove(0);
        info.cno_dbhz = cno;
        info.pr_used = used;
        info
    }

    // Hand calculation. Input order is shuffled. Sorted by (gnssId, svId, sigId):
    // GPS 5 sig 0, GPS 5 sig 3, GPS 7 sig 0, Galileo 3 sig 0. Positions: 0, 1, then a
    // gap of 1 before the next satellite (2 + 1 = 3), and 3 + 1 + 1 = 5 for Galileo
    // (gnssId 2 comes after GPS). Codes: GPS sigId 0 is 1C, sigId 3 is 2L (1.5.4).
    #[test]
    fn bars_are_sorted_and_grouped_by_satellite() {
        let signals = [
            signal(2, 3, 0, 33, false),
            signal(0, 7, 0, 40, true),
            signal(0, 5, 3, 38, false),
            signal(0, 5, 0, 45, true),
        ];
        let specs = bar_specs(&signals);
        let summary: Vec<_> = specs
            .iter()
            .map(|s| (s.x, s.label.as_str(), s.cno_dbhz, s.used))
            .collect();
        assert_eq!(
            summary,
            [
                (0.0, "G05 1C", 45.0, true),
                (1.0, "G05 2L", 38.0, false),
                (3.0, "G07 1C", 40.0, true),
                (5.0, "E03 1C", 33.0, false),
            ]
        );
        assert_eq!(specs[0].system, Some(System::Gps));
        assert_eq!(specs[3].system, Some(System::Galileo));
    }

    // BeiDou svId 60 has no library satellite (1.5.3); its bar still has the BeiDou
    // system (1.5.2: gnssId 3).
    #[test]
    fn a_dropped_satellite_has_its_system_in_the_chart() {
        let specs = bar_specs(&[signal(3, 60, 0, 30, true)]);
        assert!(specs[0].label.starts_with("?3/60 "), "{}", specs[0].label);
        assert_eq!(specs[0].system, Some(System::BeiDou));
    }

    // Rows and bars come from the same sort, whatever the order of the message.
    #[test]
    fn the_sort_orders_by_gnss_sv_and_sig() {
        let signals = [
            signal(2, 1, 0, 1, false),
            signal(0, 7, 3, 2, false),
            signal(0, 7, 0, 3, false),
            signal(0, 5, 9, 4, false),
        ];
        let order: Vec<_> = sorted_signals(&signals)
            .iter()
            .map(|s| (s.gnss_id, s.sv_id, s.sig_id))
            .collect();
        assert_eq!(order, [(0, 5, 9), (0, 7, 0), (0, 7, 3), (2, 1, 0)]);
    }

    #[test]
    fn a_signal_without_a_code_shows_its_raw_id() {
        // sigId 99 is not in table 4 of 1.5.4.
        let specs = bar_specs(&[signal(0, 5, 99, 20, false)]);
        assert_eq!(specs[0].label, "G05 sig99");
    }

    #[test]
    fn axis_labels_belong_to_the_bar_that_stands_there() {
        let specs = bar_specs(&[signal(0, 5, 0, 45, true), signal(0, 7, 0, 40, true)]);
        assert_eq!(axis_label(&specs, 0.0), "G05 1C");
        assert_eq!(axis_label(&specs, 0.1), "G05 1C");
        assert_eq!(axis_label(&specs, 2.0), "G07 1C");
        assert_eq!(axis_label(&specs, 1.0), "");
    }

    #[test]
    fn correction_and_iono_texts() {
        // Listed values of `corrSource` and `ionoModel` (3.15.18), and an unlisted one.
        let sources = [
            (CorrectionSource::None, "none"),
            (CorrectionSource::Sbas, "SBAS"),
            (CorrectionSource::BeiDou, "BeiDou"),
            (CorrectionSource::Rtcm2, "RTCM 2"),
            (CorrectionSource::Rtcm3Osr, "RTCM 3 OSR"),
            (CorrectionSource::Rtcm3Ssr, "RTCM 3 SSR"),
            (CorrectionSource::Slas, "QZSS SLAS"),
            (CorrectionSource::Spartn, "SPARTN"),
            (CorrectionSource::Clas, "CLAS"),
            (CorrectionSource::Other(42), "not listed (42)"),
        ];
        for (source, text) in sources {
            assert_eq!(correction_source_text(source), text);
        }
        let models = [
            (IonoModel::None, "none"),
            (IonoModel::KlobucharGps, "Klobuchar (GPS)"),
            (IonoModel::Sbas, "SBAS"),
            (IonoModel::KlobucharBeiDou, "Klobuchar (BeiDou)"),
            (IonoModel::DualFrequency, "dual frequency"),
            (IonoModel::Other(5), "not listed (5)"),
        ];
        for (model, text) in models {
            assert_eq!(iono_model_text(model), text);
        }
    }
}
