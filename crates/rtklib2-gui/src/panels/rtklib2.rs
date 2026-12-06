//! The view "rtklib2": the live SPP solution of rtklib2 next to the receiver solution
//! (RR-34).
//!
//! [`spp_view`] makes every text of the view from the model, so tests check the texts;
//! [`show`] only draws them. The view makes no request and no status text. It returns the
//! new value of the switch when the user changed it; the program does the steps.

use std::time::Instant;

use eframe::egui;
use rtklib2_core::coord::ecef_to_geodetic;
use rtklib2_core::sat::System;
use rtklib2_core::spp::{Solution, SolutionStatus, SppOptions};
use rtklib2_formats::ubx::Message;
use rtklib2_formats::ubx::nav::NavPvt;
use rtklib2_formats::ubx::rawx::Rawx;
use rtklib2_formats::ubx::sfrbx::Sfrbx;
use rtklib2_stream::session::SessionStats;

use super::dashboard::{PlotSpec, line_data, time_plot};
use super::fix::{PVT_DEGREE_DECIMALS, PVT_METRE_DECIMALS, fix_type_text};
use super::{system_name, value_label, yes_no};
use crate::app::OUTPUTS_STAY_TEXT;
use crate::history::{Difference, History};
use crate::live_spp::{Newest, PAIR_GAP, SppModel, spp_options};

/// The text of the check box.
const SWITCH_LABEL: &str = "rtklib2 SPP";

/// The state text of a switch that is off.
const OFF_TEXT: &str = "rtklib2 SPP is off.";

/// The state text of a switch that is on while no port is open or no run exists.
const STARTS_TEXT: &str = "rtklib2 SPP is on. It starts when a port is open.";

/// The state text of a solution.
const SOLUTION_TEXT: &str = "Solution";

/// The label of the plot and its id.
const PLOT_TITLE: &str = "rtklib2 minus receiver";
const PLOT_ID: &str = "rtklib2_spp_difference";

/// Shown in the title of the plot while no pair exists.
const PLOT_EMPTY_TEXT: &str = "no pair yet";

/// The id of the grid.
const GRID_ID: &str = "rtklib2_spp_grid";

/// The name of the row of the systems other than GPS that the solution used (RR-78).
const OTHER_SYSTEMS_NAME: &str = "other systems";

/// Its value when the solution used no system other than GPS and SBAS.
const NO_OTHER_SYSTEM_TEXT: &str = "none";

/// The unit of the plot and of the differences.
const UNIT: &str = "m";

/// The names of the two lines of the plot and their colours (start values of RR-34,
/// `untested`).
const HORIZONTAL_NAME: &str = "H";
const UP_NAME: &str = "U";
const HORIZONTAL_COLOR: egui::Color32 = egui::Color32::from_rgb(66, 133, 244);
const UP_COLOR: egui::Color32 = egui::Color32::from_rgb(244, 160, 0);

/// Decimals of the time of week of an epoch in s (start value of RR-34, `untested`).
const TOW_DECIMALS: usize = 3;

/// Decimals of `dt` in ms (start value of RR-34, `untested`).
const DT_DECIMALS: usize = 1;

/// Decimals of the gap in the no-pair text in ms: as `dt` (start value of RR-34).
const GAP_DECIMALS: usize = DT_DECIMALS;

/// Decimals of the elevation mask in degrees: the mask is a whole number of degrees.
const MASK_DECIMALS: usize = 0;

/// Milliseconds in a second.
const MS_PER_SECOND: f64 = 1000.0;

/// The texts of the view.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct SppView {
    /// The options of the engine.
    pub(crate) options: String,
    /// The store of ephemerides; only while a run exists.
    pub(crate) ephemerides: Option<String>,
    /// The Klobuchar parameters; only while a run exists.
    pub(crate) klobuchar: Option<String>,
    /// The state text.
    pub(crate) state: String,
    /// The rows of the grid: name and value. Empty before the first epoch.
    pub(crate) rows: Vec<(&'static str, String)>,
    /// The values are older than the stale limit.
    pub(crate) grey: bool,
    /// The plot is drawn.
    pub(crate) plot: bool,
}

/// The options as a text: "GPS, GLONASS, Galileo, QZSS, BeiDou, elevation mask 15 deg,
/// RAIM off".
fn options_text(options: &SppOptions) -> String {
    let systems: Vec<&str> = options
        .systems
        .iter()
        .map(|system| system_name(Some(*system)))
        .collect();
    format!(
        "{}, elevation mask {:.MASK_DECIMALS$} deg, RAIM {}",
        systems.join(", "),
        options.elevation_mask.to_degrees(),
        if options.raim { "on" } else { "off" }
    )
}

/// A length in m with the decimals of a NAV-PVT length. A value that rounds to zero has
/// no minus sign.
fn metres_text(value: f64) -> String {
    let text = format!("{value:.PVT_METRE_DECIMALS$}");
    match text.strip_prefix('-') {
        Some(rest) if rest.chars().all(|c| c == '0' || c == '.') => rest.to_owned(),
        _ => text,
    }
}

/// A position: latitude and longitude in degrees, the height above the ellipsoid in m.
fn position_text(lat_deg: f64, lon_deg: f64, height_m: f64) -> String {
    format!(
        "lat {lat_deg:.PVT_DEGREE_DECIMALS$} deg, lon {lon_deg:.PVT_DEGREE_DECIMALS$} deg, \
         height {} {UNIT}",
        metres_text(height_m)
    )
}

/// The text of a difference: "E 0.750 m N -2.450 m U 1.770 m H 2.560 m 3D 3.100 m".
fn difference_text(difference: &Difference) -> String {
    format!(
        "E {} {UNIT} N {} {UNIT} U {} {UNIT} H {} {UNIT} 3D {} {UNIT}",
        metres_text(difference.east),
        metres_text(difference.north),
        metres_text(difference.up),
        metres_text(difference.horizontal()),
        metres_text(difference.length()),
    )
}

/// The text of the solution row: position, quality, satellites, deviations, RAIM.
fn solution_text(solution: &Solution) -> String {
    let geodetic = ecef_to_geodetic(&solution.position);
    let deviations = solution.enu_deviations();
    let mut parts = vec![
        position_text(
            geodetic[0].to_degrees(),
            geodetic[1].to_degrees(),
            geodetic[2],
        ),
        format!(
            "Q {}{}",
            solution.status.q(),
            // The word "single" only for a single solution.
            if solution.status == SolutionStatus::Single {
                " single"
            } else {
                ""
            }
        ),
        format!("ns {}", solution.satellites),
        format!(
            "sd E {} N {} U {} {UNIT}",
            metres_text(deviations.east),
            metres_text(deviations.north),
            metres_text(deviations.up)
        ),
    ];
    if let Some(satellite) = solution.raim_excluded {
        parts.push(format!("RAIM excluded {satellite}"));
    }
    parts.join(", ")
}

/// The text of the store: "ephemerides: GPS 9, Galileo 4", or "ephemerides: none".
fn ephemerides_text(spp: &SppModel) -> String {
    let systems = &spp.store().systems;
    if systems.is_empty() {
        return "ephemerides: none".to_owned();
    }
    let parts: Vec<String> = systems
        .iter()
        .map(|(system, count)| format!("{} {count}", system_name(Some(*system))))
        .collect();
    format!("ephemerides: {}", parts.join(", "))
}

/// The text of the counters of the library session.
fn library_text(stats: SessionStats) -> String {
    format!(
        "bad messages {}, {} without an epoch {}, dropped subframes {}",
        stats.bad_messages,
        Rawx::NAME,
        stats.rawx_without_epoch,
        stats.dropped_subframes
    )
}

/// The text that says that no NAV-PVT is within the gap.
fn no_pair_text() -> String {
    format!(
        "No {} with gnssFixOK within {:.GAP_DECIMALS$} ms of this epoch",
        NavPvt::NAME,
        PAIR_GAP.as_secs_f64() * MS_PER_SECOND
    )
}

/// The state text of the newest epoch. The store has no satellite of a used system and
/// the epoch has an error: the program waits for ephemerides.
fn state_text(newest: &Newest, spp: &SppModel, options: &SppOptions) -> String {
    match &newest.result {
        Ok(_) => SOLUTION_TEXT.to_owned(),
        Err(error) => {
            let has_ephemeris = options
                .systems
                .iter()
                .any(|system: &System| spp.store().count(*system) > 0);
            if has_ephemeris {
                // The `Display` text of the library, never `Debug`.
                format!("No solution: {error}")
            } else {
                format!("Waiting for ephemerides ({})", Sfrbx::NAME)
            }
        }
    }
}

/// The systems other than GPS and SBAS that the solution used (`Solution::time_offsets`),
/// in the order of `System`: "GLONASS, Galileo, BeiDou", or "none". No field of the
/// solution names GPS.
fn other_systems_text(solution: &Solution) -> String {
    let mut systems: Vec<System> = solution
        .time_offsets
        .iter()
        .map(|offset| offset.system)
        .collect();
    systems.sort();
    if systems.is_empty() {
        return NO_OTHER_SYSTEM_TEXT.to_owned();
    }
    let names: Vec<&str> = systems
        .into_iter()
        .map(|system| system_name(Some(system)))
        .collect();
    names.join(", ")
}

/// The rows of the grid for the newest epoch.
fn rows_of(newest: &Newest, spp: &SppModel) -> Vec<(&'static str, String)> {
    let (week, tow) = newest.time.to_gps_week();
    let mut rows = vec![("Epoch", format!("GPS week {week}, {tow:.TOW_DECIMALS$} s"))];
    if let Ok(solution) = &newest.result {
        rows.push(("rtklib2", solution_text(solution)));
        rows.push((OTHER_SYSTEMS_NAME, other_systems_text(solution)));
        match &newest.pair {
            Some(pair) => {
                rows.push((
                    "receiver",
                    format!(
                        "{}, {}, dt {:.DT_DECIMALS$} ms",
                        position_text(
                            pair.receiver.lat_deg,
                            pair.receiver.lon_deg,
                            pair.receiver.height_m
                        ),
                        fix_type_text(pair.fix_type),
                        pair.dt_s * MS_PER_SECOND
                    ),
                ));
                rows.push(("difference", difference_text(&pair.difference)));
            }
            None => {
                rows.push(("receiver", no_pair_text()));
                rows.push(("difference", String::new()));
            }
        }
    }
    let counts = spp.counts();
    rows.push((
        "epochs",
        format!(
            "{} with a solution, {} without, {} paired",
            counts.with_solution, counts.without_solution, counts.paired
        ),
    ));
    rows.push(("library", library_text(spp.stats().unwrap_or_default())));
    rows
}

/// The texts of the view. `switch_on` is the check box; `connected` tells whether a port
/// is open.
pub(crate) fn spp_view(spp: &SppModel, switch_on: bool, connected: bool, now: Instant) -> SppView {
    let options = spp_options();
    let mut view = SppView {
        options: options_text(&options),
        ephemerides: None,
        klobuchar: None,
        state: OFF_TEXT.to_owned(),
        rows: Vec::new(),
        grey: false,
        plot: false,
    };
    if !switch_on {
        return view;
    }
    if spp.run().is_some() {
        view.ephemerides = Some(ephemerides_text(spp));
        view.klobuchar = Some(format!("Klobuchar: {}", yes_no(spp.store().klobuchar)));
        view.plot = true;
    }
    match spp.newest() {
        None => {
            view.state = if spp.run().is_some() && connected {
                format!("Waiting for {}", Rawx::NAME)
            } else {
                STARTS_TEXT.to_owned()
            };
        }
        Some(newest) => {
            // Without an open port the text says so; the kept values stay and turn grey.
            view.state = if connected {
                state_text(newest, spp, &options)
            } else {
                STARTS_TEXT.to_owned()
            };
            view.rows = rows_of(newest, spp);
            view.grey = spp.is_grey(now);
        }
    }
    view
}

/// The hover text of the check box.
fn hover_text() -> String {
    format!(
        "Solves each epoch with the SPP engine of rtklib2 and compares it with {}. Turns on \
         {} and {} in RAM. {OUTPUTS_STAY_TEXT}",
        NavPvt::NAME,
        Rawx::NAME,
        Sfrbx::NAME
    )
}

/// Draws the view. Returns the new value of the switch when the user changed it. The
/// program does the steps; nothing here makes a request.
pub(crate) fn show(
    ui: &mut egui::Ui,
    spp: &SppModel,
    history: &History,
    switch_on: bool,
    connected: bool,
    view_time: Instant,
    now: Instant,
) -> Option<bool> {
    let view = spp_view(spp, switch_on, connected, now);
    let mut change = None;
    ui.horizontal_wrapped(|ui| {
        let mut on = switch_on;
        let response = ui
            .checkbox(&mut on, SWITCH_LABEL)
            .on_hover_text(hover_text());
        if response.changed() {
            change = Some(on);
        }
        ui.label(&view.options);
        if let Some(text) = &view.ephemerides {
            ui.label(text);
        }
        if let Some(text) = &view.klobuchar {
            ui.label(text);
        }
    });
    ui.label(&view.state);
    if !view.rows.is_empty() {
        egui::Grid::new(GRID_ID)
            .num_columns(2)
            .striped(true)
            .show(ui, |ui| {
                for (name, value) in &view.rows {
                    ui.label(*name);
                    value_label(ui, value.clone(), view.grey);
                    ui.end_row();
                }
            });
    }
    if view.plot {
        let horizontal = line_data(
            history
                .differences(view_time)
                .map(|(at, d)| (*at, Some(d.horizontal()))),
            view_time,
        );
        let up = line_data(
            history
                .differences(view_time)
                .map(|(at, d)| (*at, Some(d.up))),
            view_time,
        );
        time_plot(
            ui,
            &PlotSpec {
                id: PLOT_ID,
                title: PLOT_TITLE,
                decimals: PVT_METRE_DECIMALS,
                unit: UNIT,
                empty_text: PLOT_EMPTY_TEXT,
            },
            &[
                (HORIZONTAL_NAME, &horizontal, HORIZONTAL_COLOR),
                (UP_NAME, &up, UP_COLOR),
            ],
            now,
        );
    }
    change
}

#[cfg(test)]
mod tests {
    use std::time::Duration;

    use rtklib2_core::Error;

    use super::*;
    use crate::live_spp::StoreSummary;
    use crate::live_spp::tests::{
        ecef, failed, live, pvt, solved, solved_with_offsets, started, update,
    };

    /// An update with a GPS store of 9 satellites and a Galileo one of 4.
    fn with_store(
        events: Vec<rtklib2_stream::session::SessionEvent>,
        at: Instant,
    ) -> crate::live_spp::SppUpdate {
        let mut update = update(1, events, at);
        update.store = StoreSummary {
            systems: vec![(System::Gps, 9), (System::Galileo, 4)],
            klobuchar: true,
        };
        update
    }

    // T8: the state text of every state.
    #[test]
    fn the_state_texts_follow_the_record() {
        let now = Instant::now();
        let idle = SppModel::new();
        assert_eq!(
            spp_view(&idle, false, false, now).state,
            "rtklib2 SPP is off."
        );
        // Off with a run: still off.
        assert_eq!(spp_view(&started(), false, true, now).state, OFF_TEXT);
        assert_eq!(
            spp_view(&idle, true, false, now).state,
            "rtklib2 SPP is on. It starts when a port is open."
        );
        assert_eq!(
            spp_view(&started(), true, false, now).state,
            "rtklib2 SPP is on. It starts when a port is open."
        );
        // N1: with an epoch kept and no open port the text says so; the rows stay and
        // are grey once the epoch is stale.
        let mut kept = started();
        kept.on_update(update(1, vec![solved(1.0, ecef(0.0, 0.0, 0.0))], now));
        let later = now + Duration::from_millis(3001);
        let view = spp_view(&kept, true, false, later);
        assert_eq!(view.state, STARTS_TEXT);
        assert!(!view.rows.is_empty(), "the rows stay");
        assert!(view.grey, "and are grey");
        assert_eq!(spp_view(&kept, true, true, later).state, "Solution");
        assert_eq!(
            spp_view(&idle, true, true, now).state,
            "rtklib2 SPP is on. It starts when a port is open.",
            "no run"
        );
        let mut model = started();
        assert_eq!(
            spp_view(&model, true, true, now).state,
            "Waiting for RXM-RAWX"
        );
        // An error and no record of a listed system: waiting for ephemerides.
        let error = Error::TooFewSatellites { used: 3 };
        model.on_update(update(1, vec![failed(1.0, error.clone())], now));
        assert_eq!(
            spp_view(&model, true, true, now).state,
            "Waiting for ephemerides (RXM-SFRBX)"
        );
        // A NavIC record is not a record of a listed system (RR-78 AS4).
        let mut navic = update(1, vec![failed(1.5, error.clone())], now);
        navic.store = StoreSummary {
            systems: vec![(System::Navic, 2)],
            klobuchar: false,
        };
        model.on_update(navic);
        assert_eq!(
            spp_view(&model, true, true, now).state,
            "Waiting for ephemerides (RXM-SFRBX)"
        );
        // A Galileo record is a record of a listed system now (five systems, RR-78): the
        // reason of the library, as `Display` gives it.
        let mut galileo = update(1, vec![failed(2.0, error.clone())], now);
        galileo.store = StoreSummary {
            systems: vec![(System::Galileo, 4)],
            klobuchar: false,
        };
        model.on_update(galileo);
        assert_eq!(
            spp_view(&model, true, true, now).state,
            "No solution: too few satellites: 3 used"
        );
        // GPS records: the reason of the library, as `Display` gives it.
        model.on_update(with_store(vec![failed(3.0, error)], now));
        assert_eq!(
            spp_view(&model, true, true, now).state,
            "No solution: too few satellites: 3 used"
        );
        model.on_update(with_store(
            vec![failed(4.0, Error::BadGeometry { gdop: None })],
            now,
        ));
        assert_eq!(
            spp_view(&model, true, true, now).state,
            "No solution: bad satellite geometry: GDOP not available"
        );
        model.on_update(with_store(vec![solved(5.0, ecef(0.0, 0.0, 0.0))], now));
        assert_eq!(spp_view(&model, true, true, now).state, "Solution");
    }

    // No state text holds the `Debug` form of an error.
    #[test]
    fn no_text_holds_the_debug_form_of_an_error() {
        let now = Instant::now();
        let mut model = started();
        for (n, error) in [
            Error::TooFewSatellites { used: 3 },
            Error::BadGeometry { gdop: None },
            Error::SingularMatrix,
        ]
        .into_iter()
        .enumerate()
        {
            model.on_update(with_store(vec![failed(1.0 + n as f64, error)], now));
            let view = spp_view(&model, true, true, now);
            let all = format!("{} {:?}", view.state, view.rows);
            for debug in ["TooFewSatellites", "BadGeometry", "SingularMatrix"] {
                assert!(!all.contains(debug), "{all}");
            }
        }
    }

    // The options text and the row 1 texts.
    #[test]
    fn the_options_the_store_and_the_klobuchar_texts() {
        let now = Instant::now();
        let mut model = started();
        let view = spp_view(&model, true, true, now);
        // The five systems of run 5, in the order of `System` (RR-78 AS2).
        assert_eq!(
            view.options,
            "GPS, GLONASS, Galileo, QZSS, BeiDou, elevation mask 15 deg, RAIM off"
        );
        assert_eq!(view.ephemerides.as_deref(), Some("ephemerides: none"));
        assert_eq!(view.klobuchar.as_deref(), Some("Klobuchar: no"));
        model.on_update(with_store(vec![failed(1.0, Error::NoObservations)], now));
        let view = spp_view(&model, true, true, now);
        assert_eq!(
            view.ephemerides.as_deref(),
            Some("ephemerides: GPS 9, Galileo 4")
        );
        assert_eq!(view.klobuchar.as_deref(), Some("Klobuchar: yes"));
        // AS3: a store with every listed system (made-up counts).
        let mut all = update(1, vec![failed(2.0, Error::NoObservations)], now);
        all.store = StoreSummary {
            systems: vec![
                (System::Gps, 9),
                (System::Glonass, 7),
                (System::Galileo, 4),
                (System::Qzss, 2),
                (System::BeiDou, 11),
            ],
            klobuchar: false,
        };
        model.on_update(all);
        let view = spp_view(&model, true, true, now);
        assert_eq!(
            view.ephemerides.as_deref(),
            Some("ephemerides: GPS 9, GLONASS 7, Galileo 4, QZSS 2, BeiDou 11")
        );
        assert_eq!(view.klobuchar.as_deref(), Some("Klobuchar: no"));
        // Off: only the options and the state text.
        let off = spp_view(&model, false, true, now);
        assert_eq!(off.ephemerides, None);
        assert_eq!(off.klobuchar, None);
        assert!(off.rows.is_empty());
        assert!(!off.plot);
    }

    /// The row with this name.
    fn row<'a>(view: &'a SppView, name: &str) -> &'a str {
        &view
            .rows
            .iter()
            .find(|(n, _)| *n == name)
            .unwrap_or_else(|| panic!("no row {name}"))
            .1
    }

    // The rows of a solution with a pair. The receiver is at latitude 0 and longitude 0
    // at 10 m, the solution 1e-5 deg north of it at 10 m: north 1.1057 m (the values of
    // T7 in `history.rs`, 1.1057428 m, plus 1.7e-6 m for the height), east 0, up about
    // -1e-7 m, which shows as 0.000 and not as -0.000.
    #[test]
    fn the_rows_of_a_solution_with_a_pair() {
        let now = Instant::now();
        let mut model = started();
        model.observe_fix(&live(pvt(1_000_000, true, Some(0.0)), now));
        model.on_update(with_store(vec![solved(1000.0, ecef(1e-5, 0.0, 10.0))], now));
        let view = spp_view(&model, true, true, now);
        assert_eq!(view.state, "Solution");
        assert!(view.plot);
        assert!(!view.grey);
        assert_eq!(row(&view, "Epoch"), "GPS week 1024, 1000.000 s");
        assert_eq!(
            row(&view, "rtklib2"),
            "lat 0.0000100 deg, lon 0.0000000 deg, height 10.000 m, Q 5 single, ns 9, \
             sd E 0.900 N 1.200 U 2.800 m"
        );
        let names: Vec<&str> = view.rows.iter().map(|(n, _)| *n).collect();
        assert_eq!(
            names,
            [
                "Epoch",
                "rtklib2",
                "other systems",
                "receiver",
                "difference",
                "epochs",
                "library"
            ]
        );
        assert_eq!(row(&view, "other systems"), "none");
        assert_eq!(
            row(&view, "receiver"),
            "lat 0.0000000 deg, lon 0.0000000 deg, height 10.000 m, no fix, dt 0.0 ms"
        );
        assert_eq!(
            row(&view, "difference"),
            "E 0.000 m N 1.106 m U 0.000 m H 1.106 m 3D 1.106 m"
        );
        assert_eq!(
            row(&view, "epochs"),
            "1 with a solution, 0 without, 1 paired"
        );
        assert_eq!(
            row(&view, "library"),
            "bad messages 0, RXM-RAWX without an epoch 0, dropped subframes 0"
        );
    }

    // AS5: the row "other systems" names the systems of `time_offsets` in the order of
    // `System`, not in the order of the solution (GLONASS, Galileo, BeiDou, QZSS is the
    // order of C); an empty list gives "none".
    #[test]
    fn the_other_systems_row_names_the_used_systems_in_the_order_of_the_list() {
        let now = Instant::now();
        let mut model = started();
        let order = [
            System::Glonass,
            System::Galileo,
            System::BeiDou,
            System::Qzss,
        ];
        model.on_update(with_store(
            vec![solved_with_offsets(1.0, ecef(0.0, 0.0, 0.0), &order)],
            now,
        ));
        let view = spp_view(&model, true, true, now);
        assert_eq!(
            row(&view, "other systems"),
            "GLONASS, Galileo, QZSS, BeiDou"
        );
        model.on_update(with_store(vec![solved(2.0, ecef(0.0, 0.0, 0.0))], now));
        let view = spp_view(&model, true, true, now);
        assert_eq!(row(&view, "other systems"), "none");
    }

    // No fix within the gap: the no-pair text with the gap of 12.5 ms, an empty
    // difference row.
    #[test]
    fn a_solution_without_a_pair_says_why() {
        let now = Instant::now();
        let mut model = started();
        model.on_update(with_store(vec![solved(1000.0, ecef(1e-5, 0.0, 10.0))], now));
        let view = spp_view(&model, true, true, now);
        assert_eq!(
            row(&view, "receiver"),
            "No NAV-PVT with gnssFixOK within 12.5 ms of this epoch"
        );
        assert_eq!(row(&view, "difference"), "");
        assert_eq!(
            row(&view, "epochs"),
            "1 with a solution, 0 without, 0 paired"
        );
    }

    // An error epoch has the rows of the epoch and the counts only.
    #[test]
    fn an_error_epoch_has_no_solution_rows() {
        let now = Instant::now();
        let mut model = started();
        model.on_update(with_store(
            vec![failed(1000.0, Error::TooFewSatellites { used: 3 })],
            now,
        ));
        let view = spp_view(&model, true, true, now);
        let names: Vec<&str> = view.rows.iter().map(|(n, _)| *n).collect();
        assert_eq!(names, ["Epoch", "epochs", "library"]);
        assert_eq!(
            row(&view, "epochs"),
            "0 with a solution, 1 without, 0 paired"
        );
    }

    // The values are grey after the stale limit (3 s), not before.
    #[test]
    fn the_values_turn_grey_after_the_stale_limit() {
        let base = Instant::now();
        let mut model = started();
        model.on_update(with_store(vec![solved(1000.0, ecef(0.0, 0.0, 0.0))], base));
        let at = |ms: u64| base + Duration::from_millis(ms);
        assert!(!spp_view(&model, true, true, at(3000)).grey);
        assert!(spp_view(&model, true, true, at(3001)).grey);
    }

    #[test]
    fn the_hover_text_names_the_messages_and_the_ram_rule() {
        let text = hover_text();
        for part in [
            "NAV-PVT",
            "RXM-RAWX",
            "RXM-SFRBX",
            "in RAM",
            "does not turn them off",
        ] {
            assert!(text.contains(part), "{text}");
        }
    }
}
