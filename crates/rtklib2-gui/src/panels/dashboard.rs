//! The dashboard: plots of the live data over the last minutes, and the scatter of the
//! horizontal positions with their numbers.

use std::time::Instant;

use eframe::egui;
use egui_plot::{Legend, Line, Points};
use rtklib2_formats::ubx::Message;
use rtklib2_formats::ubx::nav::NavPvt;
use rtklib2_formats::ubx::nav_sat::NavSig;

use super::fix::{HP_METRE_DECIMALS, PVT_METRE_DECIMALS};
use super::{STALE_COLOR, fixed_plot, value_label};
use crate::history::{EpochSample, HISTORY_WINDOW, History, Reference, local_points, statistics};
use crate::message::{STALE_LIMIT, is_stale};

/// Height of a time plot in points (start value of RR-24, `untested`).
const PLOT_HEIGHT: f32 = 130.0;
/// Height of the scatter in points (start value of RR-24, `untested`).
const SCATTER_HEIGHT: f32 = 300.0;
/// The colour of the first line of a plot (start value of RR-24, `untested`).
const LINE_COLOR: egui::Color32 = egui::Color32::from_rgb(66, 133, 244);
/// The colour of the second accuracy line (start value of RR-24, `untested`).
const SECOND_LINE_COLOR: egui::Color32 = egui::Color32::from_rgb(244, 160, 0);
/// The colour of the scatter points (start value of RR-24, `untested`).
const POINT_COLOR: egui::Color32 = egui::Color32::from_rgb(15, 157, 88);
/// The radius of a scatter point in points (start value of RR-24, `untested`).
const POINT_RADIUS: f32 = 2.5;
/// Decimals of the mean C/N0 in dB-Hz (start value of RR-24, `untested`).
const CNO_DECIMALS: usize = 1;
/// Decimals of the number of satellites: it is a count.
const SATELLITE_DECIMALS: usize = 0;
/// The scale of the scatter: one metre east is as long as one metre north.
const SCATTER_DATA_ASPECT: f32 = 1.0;
/// Decimals of the PDOP: the scale of `pDOP` is 0.01 (UBX-22008968 R01, 3.15.13).
const PDOP_DECIMALS: usize = 2;
/// The label of the time axis.
const TIME_AXIS_LABEL: &str = "s before now";
/// The start reference of the scatter (start value of RR-24, `untested`).
pub(crate) const START_REFERENCE: Reference = Reference::FirstFix;
/// Text of the line that says that no fix epoch has come.
const NO_FIX_TEXT: &str = "No fix yet";
/// Text of the line that says that no signal is used.
const NO_USED_SIGNAL_TEXT: &str = "No used signal yet";

/// The x value of a sample on the time axis: the seconds before the view time, so it
/// is 0 or less. The view time is the time of the disconnect after a disconnect, so the
/// plots stop moving then.
pub(crate) fn x_seconds(at: Instant, view_time: Instant) -> f64 {
    -view_time.saturating_duration_since(at).as_secs_f64()
}

/// True when a plot is grey: its newest sample is older than the stale limit at `now`.
/// A plot with no sample is not grey; it shows its "no value yet" text.
pub(crate) fn plot_is_grey(newest: Option<Instant>, now: Instant) -> bool {
    newest.is_some_and(|at| is_stale(at, now, STALE_LIMIT))
}

/// The samples of one line of a plot.
#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct LineData {
    /// The points: seconds before the view time and the value.
    pub(crate) points: Vec<[f64; 2]>,
    /// Arrival time and value of the newest sample that has a value.
    pub(crate) newest: Option<(Instant, f64)>,
}

/// The line of the samples `(time, value)`, where a sample without a value is left
/// out, seen at `view_time`.
pub(crate) fn line_data<'a>(
    samples: impl Iterator<Item = (Instant, Option<f64>)> + 'a,
    view_time: Instant,
) -> LineData {
    let mut data = LineData::default();
    for (at, value) in samples {
        if let Some(value) = value {
            data.points.push([x_seconds(at, view_time), value]);
            data.newest = Some((at, value));
        }
    }
    data
}

/// A line of the epoch samples; `pick` gives the value of a sample.
fn epoch_line(
    history: &History,
    view_time: Instant,
    pick: fn(&EpochSample) -> Option<f64>,
) -> LineData {
    line_data(
        history.epochs(view_time).map(|(at, s)| (*at, pick(s))),
        view_time,
    )
}

/// The text of the newest value in the title of a plot: the value with `decimals` and
/// the `unit`.
pub(crate) fn newest_text(data: &LineData, decimals: usize, unit: &str) -> Option<String> {
    data.newest
        .map(|(_, value)| format!("{value:.decimals$} {unit}").trim_end().to_owned())
}

/// What a time plot says about itself.
pub(crate) struct PlotSpec<'a> {
    /// Id of the plot.
    pub(crate) id: &'a str,
    /// Title, before the newest values.
    pub(crate) title: &'a str,
    /// Decimals of the newest value.
    pub(crate) decimals: usize,
    /// Unit of the newest value.
    pub(crate) unit: &'a str,
    /// Shown when no line has a value.
    pub(crate) empty_text: &'a str,
}

/// The text of the newest value of one line: the value, with the name of the line before
/// it when the line has a name.
pub(crate) fn line_value_text(name: &str, value: &str) -> String {
    if name.is_empty() {
        value.to_owned()
    } else {
        format!("{name} {value}")
    }
}

/// The lines of the time plots at one view time.
#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct PlotLines {
    /// Satellites used.
    pub(crate) satellites: LineData,
    /// Horizontal accuracy.
    pub(crate) horizontal: LineData,
    /// Vertical accuracy.
    pub(crate) vertical: LineData,
    /// Position DOP.
    pub(crate) pdop: LineData,
    /// Mean C/N0 of the used signals.
    pub(crate) strength: LineData,
}

/// The lines of all time plots as seen at `view_time`. It does not look at `now`: after
/// a disconnect the view time stays at the disconnect, so the lines stop moving.
pub(crate) fn plot_lines(history: &History, view_time: Instant) -> PlotLines {
    PlotLines {
        satellites: epoch_line(history, view_time, |s| Some(f64::from(s.num_sv))),
        horizontal: epoch_line(history, view_time, |s| s.h_acc_m),
        vertical: epoch_line(history, view_time, |s| s.v_acc_m),
        pdop: epoch_line(history, view_time, |s| s.pdop),
        strength: line_data(
            history.strengths(view_time).map(|(at, v)| (*at, Some(*v))),
            view_time,
        ),
    }
}

/// Draws one time plot with a title that shows the newest value of each line. `lines`
/// holds the name, the data and the colour of each line.
pub(crate) fn time_plot(
    ui: &mut egui::Ui,
    spec: &PlotSpec,
    lines: &[(&str, &LineData, egui::Color32)],
    now: Instant,
) {
    let PlotSpec {
        id,
        title,
        decimals,
        unit,
        empty_text,
    } = *spec;
    let newest = lines
        .iter()
        .filter_map(|(_, data, _)| data.newest)
        .map(|n| n.0)
        .max();
    let grey = plot_is_grey(newest, now);
    let values: Vec<String> = lines
        .iter()
        .filter_map(|(name, data, _)| {
            newest_text(data, decimals, unit).map(|text| line_value_text(name, &text))
        })
        .collect();
    let heading = if values.is_empty() {
        format!("{title}: {empty_text}")
    } else {
        format!("{title}: {}", values.join(", "))
    };
    value_label(ui, heading, grey);
    let series: Vec<(String, Vec<[f64; 2]>, egui::Color32)> = lines
        .iter()
        .map(|(name, data, color)| {
            let color = if grey { STALE_COLOR } else { *color };
            ((*name).to_owned(), data.points.clone(), color)
        })
        .collect();
    let mut plot = fixed_plot(id.to_owned()).height(PLOT_HEIGHT);
    // A plot with several named lines needs a legend to tell them apart.
    if lines.len() > 1 {
        plot = plot.legend(Legend::default());
    }
    plot.include_x(-HISTORY_WINDOW.as_secs_f64())
        .include_x(0.0)
        .include_y(0.0)
        .x_axis_label(TIME_AXIS_LABEL)
        .show(ui, move |plot_ui| {
            for (name, points, color) in series {
                plot_ui.line(Line::new(name, points).color(color));
            }
        });
}

/// The local points (east, north, up in m) of the positions in the window at
/// `view_time`, and the reference that they use.
pub(crate) fn local_view(
    history: &History,
    view_time: Instant,
    reference: Reference,
) -> Vec<[f64; 3]> {
    let points: Vec<_> = history.positions(view_time).map(|(_, p)| *p).collect();
    local_points(&points, history.first_position(), reference)
}

/// Draws the scatter and the numbers.
fn scatter(
    ui: &mut egui::Ui,
    history: &History,
    reference: &mut Reference,
    view_time: Instant,
    now: Instant,
) {
    ui.heading("Horizontal position");
    ui.horizontal(|ui| {
        ui.label("Reference:");
        ui.selectable_value(reference, Reference::FirstFix, "first fix");
        ui.selectable_value(reference, Reference::WindowMean, "window mean");
    });
    let newest = history.positions(view_time).last().map(|(at, _)| *at);
    let grey = plot_is_grey(newest, now);
    let local = local_view(history, view_time, *reference);
    if local.is_empty() {
        ui.label(NO_FIX_TEXT);
    }
    let color = if grey { STALE_COLOR } else { POINT_COLOR };
    let points: Vec<[f64; 2]> = local.iter().map(|p| [p[0], p[1]]).collect();
    fixed_plot("dashboard_scatter")
        .height(SCATTER_HEIGHT)
        .data_aspect(SCATTER_DATA_ASPECT)
        .x_axis_label("east (m)")
        .y_axis_label("north (m)")
        .show(ui, move |plot_ui| {
            plot_ui.points(
                Points::new("position", points)
                    .color(color)
                    .radius(POINT_RADIUS),
            );
        });
    let stats = statistics(&local);
    egui::Grid::new("dashboard_statistics")
        .striped(true)
        .num_columns(3)
        .show(ui, |ui| {
            ui.strong("");
            ui.strong("mean (m)");
            ui.strong("std dev (m)");
            ui.end_row();
            value_label(ui, format!("n = {}", stats.map_or(0, |s| s.n)), grey);
            ui.end_row();
            for (axis, name) in ["east", "north", "up"].into_iter().enumerate() {
                ui.label(name);
                match stats {
                    Some(s) => {
                        value_label(ui, format!("{:.*}", HP_METRE_DECIMALS, s.mean[axis]), grey);
                        value_label(
                            ui,
                            format!("{:.*}", HP_METRE_DECIMALS, s.std_dev[axis]),
                            grey,
                        );
                    }
                    None => {
                        ui.label("-");
                        ui.label("-");
                    }
                }
                ui.end_row();
            }
        });
}

/// Draws the dashboard. `view_time` is the time of the disconnect after a disconnect,
/// else `now`; `reference` is the choice of the reference of the scatter.
pub(crate) fn show(
    ui: &mut egui::Ui,
    history: &History,
    reference: &mut Reference,
    view_time: Instant,
    now: Instant,
) {
    let lines = plot_lines(history, view_time);
    let no_pvt = format!("No {} yet", NavPvt::NAME);
    let no_signal = format!("{NO_USED_SIGNAL_TEXT} ({})", NavSig::NAME);
    egui::ScrollArea::vertical()
        .auto_shrink([false, false])
        .show(ui, |ui| {
            ui.columns(2, |columns| {
                let ui = &mut columns[0];
                time_plot(
                    ui,
                    &PlotSpec {
                        id: "dashboard_satellites",
                        title: "Satellites used",
                        decimals: SATELLITE_DECIMALS,
                        unit: "",
                        empty_text: &no_pvt,
                    },
                    &[("", &lines.satellites, LINE_COLOR)],
                    now,
                );
                time_plot(
                    ui,
                    &PlotSpec {
                        id: "dashboard_strength",
                        title: "Mean C/N0 of used signals",
                        decimals: CNO_DECIMALS,
                        unit: "dB-Hz",
                        empty_text: &no_signal,
                    },
                    &[("", &lines.strength, LINE_COLOR)],
                    now,
                );
                time_plot(
                    ui,
                    &PlotSpec {
                        id: "dashboard_accuracy",
                        title: "Accuracy",
                        decimals: PVT_METRE_DECIMALS,
                        unit: "m",
                        empty_text: NO_FIX_TEXT,
                    },
                    &[
                        ("horizontal", &lines.horizontal, LINE_COLOR),
                        ("vertical", &lines.vertical, SECOND_LINE_COLOR),
                    ],
                    now,
                );
                time_plot(
                    ui,
                    &PlotSpec {
                        id: "dashboard_pdop",
                        title: "PDOP",
                        decimals: PDOP_DECIMALS,
                        unit: "",
                        empty_text: NO_FIX_TEXT,
                    },
                    &[("", &lines.pdop, LINE_COLOR)],
                    now,
                );
                scatter(&mut columns[1], history, reference, view_time, now);
            });
        });
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app::Model;
    use crate::message::Decoded;
    use crate::session::Event;
    use rtklib2_formats::ubx::Frame;
    use std::time::Duration;

    #[test]
    fn a_sample_before_the_view_time_has_a_negative_x() {
        let view = Instant::now() + Duration::from_secs(100);
        let sample = view - Duration::from_millis(2500);
        assert_eq!(x_seconds(sample, view), -2.5);
        assert_eq!(x_seconds(view, view), 0.0);
    }

    /// A NAV-PVT event that arrived at `at` (3.15.13: 92 bytes; all zero gives
    /// `numSV` 0).
    fn pvt_event(at: Instant) -> Event {
        let frame = Frame::new(0x01, 0x07, vec![0u8; 92]).unwrap();
        Event::Message(Decoded::from_frame(&frame), at)
    }

    // One NAV-PVT arrived 2 s before the disconnect at t0. The view time is the time of
    // the disconnect, so the lines are the same 1 s and 10 s later, with x = -2. They use
    // `Model::view_time`, so a line that took `now` instead would show x = -3 at t0 + 1 s
    // and x = -12 at t0 + 10 s, and the equality and the value would fail. A model that
    // has not ended follows `now`: x = -12 at t0 + 10 s.
    #[test]
    fn the_lines_stop_at_the_disconnect_and_follow_now_before_it() {
        let t0 = Instant::now() + Duration::from_secs(100);
        let mut model = Model::new();
        model.apply(pvt_event(t0 - Duration::from_secs(2)));
        let live = plot_lines(&model.history, model.view_time(t0));
        assert_eq!(live.satellites.points, [[-2.0, 0.0]]);
        let running = plot_lines(
            &model.history,
            model.view_time(t0 + Duration::from_secs(10)),
        );
        assert_eq!(running.satellites.points, [[-12.0, 0.0]]);
        model.mark_ended(t0);
        let soon = plot_lines(&model.history, model.view_time(t0 + Duration::from_secs(1)));
        let later = plot_lines(
            &model.history,
            model.view_time(t0 + Duration::from_secs(10)),
        );
        assert_eq!(soon, later);
        assert_eq!(later.satellites.points, [[-2.0, 0.0]]);
    }

    #[test]
    fn the_value_text_has_no_extra_space_without_a_name() {
        assert_eq!(line_value_text("", "1.0 m"), "1.0 m");
        assert_eq!(line_value_text("horizontal", "1.0 m"), "horizontal 1.0 m");
    }

    #[test]
    fn a_plot_is_grey_only_when_its_newest_sample_is_older_than_3_s() {
        let base = Instant::now();
        let at = |s: u64| base + Duration::from_secs(s);
        assert!(!plot_is_grey(None, at(100)), "no sample: not grey");
        assert!(!plot_is_grey(Some(at(0)), at(3)), "exactly 3 s is fresh");
        assert!(plot_is_grey(Some(at(0)), at(4)));
        assert!(!plot_is_grey(Some(at(2)), at(4)));
    }

    #[test]
    fn a_sample_without_a_value_is_left_out_and_the_newest_is_the_last_value() {
        let base = Instant::now();
        let samples = [
            (base, Some(1.0)),
            (base + Duration::from_secs(1), None),
            (base + Duration::from_secs(2), Some(3.0)),
            (base + Duration::from_secs(3), None),
        ];
        let data = line_data(samples.into_iter(), base + Duration::from_secs(3));
        assert_eq!(data.points, [[-3.0, 1.0], [-1.0, 3.0]]);
        assert_eq!(data.newest, Some((base + Duration::from_secs(2), 3.0)));
    }

    #[test]
    fn the_newest_value_text_has_its_decimals_and_unit() {
        let base = Instant::now();
        let data = line_data([(base, Some(42.0))].into_iter(), base);
        assert_eq!(
            newest_text(&data, 1, "dB-Hz").as_deref(),
            Some("42.0 dB-Hz")
        );
        assert_eq!(newest_text(&data, 0, "").as_deref(), Some("42"));
        assert_eq!(newest_text(&LineData::default(), 1, "m"), None);
    }
}
