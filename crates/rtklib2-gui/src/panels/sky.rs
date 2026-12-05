//! The sky view: the satellites of UBX-NAV-SAT on a disc, north up and east right.
//!
//! The centre is the zenith (elevation 90 deg) and the edge is the horizon (elevation
//! 0 deg). Azimuth is counted from north, clockwise (UBX-22008968 R01, 3.15.16).

use std::time::Instant;

use eframe::egui;
use rtklib2_core::sat::System;
use rtklib2_formats::ubx::Message;
use rtklib2_formats::ubx::nav_sat::{NavSat, SatInfo};

use super::{STALE_COLOR, quality_text, satellite_label, system_color, system_name, system_of};
use crate::message::Latest;

/// Elevation of the zenith in degrees.
const ZENITH_DEG: f32 = 90.0;
/// The elevations of the rings, in degrees (decision 5 of RR-23).
const RING_ELEVATIONS_DEG: [f32; 3] = [0.0, 30.0, 60.0];
/// Radius of the mark of a satellite in points.
const MARK_RADIUS: f32 = 6.0;
/// A pointer within this many points of a mark hovers the satellite.
const HOVER_DISTANCE: f32 = 10.0;
/// Space between the horizon ring and the edge of the view, for the compass letters.
const MARGIN: f32 = 22.0;
/// The width of the lines of the rings and the cross, in points.
const GRID_LINE_WIDTH: f32 = 1.0;
/// The width of the ring of a satellite that is not used, in points.
const UNUSED_RING_WIDTH: f32 = 1.5;
/// The size of the font of the letters and labels, in points.
const FONT_SIZE: f32 = 13.0;
/// The space between a mark and its label, in points.
const LABEL_GAP: f32 = 2.0;
/// The rows below the disc (the legend and the note) that the disc leaves free, in
/// heights of a row.
const ROWS_BELOW: f32 = 2.0;
/// The smallest side of the sky view in points.
const MIN_SIDE: f32 = 160.0;

/// The place of a satellite on the disc, relative to its centre: `x` to the east,
/// `y` down (screen coordinates), so north is up.
///
/// `radius` is the distance of the horizon from the centre. The distance of the
/// satellite is `radius * (90 - elevation) / 90`, `x = r sin(azimuth)` and
/// `y = -r cos(azimuth)`. Returns `None` for an elevation below 0 deg (the satellite
/// is below the horizon), above 90 deg or not a number.
pub(crate) fn sky_point(azimuth_deg: f32, elevation_deg: f32, radius: f32) -> Option<(f32, f32)> {
    if !(0.0..=ZENITH_DEG).contains(&elevation_deg) {
        return None;
    }
    let distance = radius * (ZENITH_DEG - elevation_deg) / ZENITH_DEG;
    let azimuth = azimuth_deg.to_radians();
    Some((distance * azimuth.sin(), -distance * azimuth.cos()))
}

/// One satellite on the disc.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Mark {
    /// The satellite id, for example `G05`.
    pub(crate) label: String,
    /// East of the centre, in points.
    pub(crate) x: f32,
    /// Below the centre, in points.
    pub(crate) y: f32,
    /// The system of the satellite.
    pub(crate) system: Option<System>,
    /// The satellite is used in the solution (`svUsed`).
    pub(crate) used: bool,
    /// The text of the tooltip.
    pub(crate) hover: String,
}

/// The text of the tooltip: elevation, azimuth, C/N0 and quality.
fn hover_text(label: &str, sat: &SatInfo, elevation: i8, azimuth: i16) -> String {
    format!(
        "{label}\nelevation {elevation} deg\nazimuth {azimuth} deg\nC/N0 {} dB-Hz\nquality {}",
        sat.cno_dbhz,
        quality_text(sat.quality)
    )
}

/// The marks of the satellites that are above the horizon, and the number of the
/// others (below the horizon, or with no elevation or azimuth).
pub(crate) fn marks(satellites: &[SatInfo], radius: f32) -> (Vec<Mark>, usize) {
    let mut marks = Vec::new();
    let mut hidden = 0;
    for sat in satellites {
        let point = match (sat.elevation_deg, sat.azimuth_deg) {
            (Some(elevation), Some(azimuth)) => {
                sky_point(f32::from(azimuth), f32::from(elevation), radius)
                    .map(|point| (point, elevation, azimuth))
            }
            _ => None,
        };
        let Some(((x, y), elevation, azimuth)) = point else {
            hidden += 1;
            continue;
        };
        let label = satellite_label(sat.satellite, sat.gnss_id, sat.sv_id);
        marks.push(Mark {
            hover: hover_text(&label, sat, elevation, azimuth),
            label,
            x,
            y,
            system: system_of(sat.satellite, sat.gnss_id),
            used: sat.used,
        });
    }
    (marks, hidden)
}

/// The systems that have a mark, once each, in the order of the first mark.
fn systems_of(marks: &[Mark]) -> Vec<Option<System>> {
    let mut systems = Vec::new();
    for mark in marks {
        if !systems.contains(&mark.system) {
            systems.push(mark.system);
        }
    }
    systems
}

/// Draws the sky view.
pub(crate) fn show(ui: &mut egui::Ui, sat: Option<&Latest<NavSat>>, now: Instant) {
    ui.heading("Sky view");
    let Some(sat) = sat else {
        ui.label(format!("No {} yet", NavSat::NAME));
        return;
    };
    let stale = sat.is_stale(now);
    let side = ui
        .available_width()
        .min(ui.available_height() - ui.spacing().interact_size.y * ROWS_BELOW)
        .max(MIN_SIDE);
    let (response, painter) = ui.allocate_painter(egui::vec2(side, side), egui::Sense::hover());
    let centre = response.rect.center();
    let radius = side / 2.0 - MARGIN;
    let line = egui::Stroke::new(GRID_LINE_WIDTH, ui.visuals().weak_text_color());
    for elevation in RING_ELEVATIONS_DEG {
        // The ring of an elevation is the distance of a satellite at azimuth 0 there.
        if let Some((_, y)) = sky_point(0.0, elevation, radius) {
            painter.circle_stroke(centre, -y, line);
        }
    }
    painter.line_segment(
        [
            centre - egui::vec2(radius, 0.0),
            centre + egui::vec2(radius, 0.0),
        ],
        line,
    );
    painter.line_segment(
        [
            centre - egui::vec2(0.0, radius),
            centre + egui::vec2(0.0, radius),
        ],
        line,
    );
    let font = egui::FontId::proportional(FONT_SIZE);
    let text_color = ui.visuals().text_color();
    for (letter, azimuth) in [("N", 0.0), ("E", 90.0), ("S", 180.0), ("W", 270.0)] {
        if let Some((x, y)) = sky_point(azimuth, 0.0, radius + MARGIN / 2.0) {
            painter.text(
                centre + egui::vec2(x, y),
                egui::Align2::CENTER_CENTER,
                letter,
                font.clone(),
                text_color,
            );
        }
    }
    let (marks, hidden) = marks(&sat.value.satellites, radius);
    let mut hovered: Option<&Mark> = None;
    let pointer = response.hover_pos();
    for mark in &marks {
        let place = centre + egui::vec2(mark.x, mark.y);
        let color = if stale {
            STALE_COLOR
        } else {
            system_color(mark.system)
        };
        if mark.used {
            painter.circle_filled(place, MARK_RADIUS, color);
        } else {
            painter.circle_stroke(
                place,
                MARK_RADIUS,
                egui::Stroke::new(UNUSED_RING_WIDTH, color),
            );
        }
        painter.text(
            place + egui::vec2(MARK_RADIUS + LABEL_GAP, -MARK_RADIUS),
            egui::Align2::LEFT_BOTTOM,
            &mark.label,
            font.clone(),
            if stale { STALE_COLOR } else { text_color },
        );
        if pointer.is_some_and(|p| p.distance(place) <= HOVER_DISTANCE) {
            hovered = Some(mark);
        }
    }
    if let Some(mark) = hovered {
        response.on_hover_ui_at_pointer(|ui| {
            ui.label(&mark.hover);
        });
    }
    ui.horizontal_wrapped(|ui| {
        for system in systems_of(&marks) {
            ui.colored_label(
                system_color(system),
                format!("\u{25cf} {}", system_name(system)),
            );
        }
        ui.label("filled: used in the solution, ring: not used");
    });
    if hidden > 0 {
        ui.label(format!(
            "{hidden} satellites below the horizon or with no angles are not drawn"
        ));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rtklib2_formats::ubx::nav_sat::SignalQuality;

    /// Compares with a tolerance of one thousandth of the radius.
    fn near(point: Option<(f32, f32)>, x: f32, y: f32, radius: f32) -> bool {
        let tolerance = radius * 1e-3;
        point.is_some_and(|(px, py)| (px - x).abs() < tolerance && (py - y).abs() < tolerance)
    }

    // Azimuth from north, clockwise, and elevation: UBX-22008968 R01, 3.15.16. North up
    // and east right on the screen, so y grows downwards.
    #[test]
    fn zenith_is_the_centre() {
        assert!(near(sky_point(123.0, 90.0, 100.0), 0.0, 0.0, 100.0));
    }

    #[test]
    fn horizon_points_are_top_right_bottom_left() {
        let r = 100.0;
        assert!(near(sky_point(0.0, 0.0, r), 0.0, -r, r), "north is up");
        assert!(near(sky_point(90.0, 0.0, r), r, 0.0, r), "east is right");
        assert!(near(sky_point(180.0, 0.0, r), 0.0, r, r), "south is down");
        assert!(near(sky_point(270.0, 0.0, r), -r, 0.0, r), "west is left");
    }

    // 45 deg elevation: (90 - 45) / 90 = half of the radius.
    #[test]
    fn elevation_45_is_half_the_radius() {
        let r = 100.0;
        assert!(near(sky_point(0.0, 45.0, r), 0.0, -50.0, r));
        assert!(near(sky_point(90.0, 45.0, r), 50.0, 0.0, r));
        // The ring of 30 deg: (90 - 30) / 90 of the radius.
        assert!(near(sky_point(0.0, 30.0, r), 0.0, -r * 60.0 / 90.0, r));
    }

    #[test]
    fn a_satellite_below_the_horizon_has_no_point() {
        assert_eq!(sky_point(10.0, -0.5, 100.0), None);
        assert_eq!(sky_point(10.0, -90.0, 100.0), None);
        assert_eq!(sky_point(10.0, 90.5, 100.0), None);
        assert_eq!(sky_point(10.0, f32::NAN, 100.0), None);
        assert!(sky_point(10.0, 0.0, 100.0).is_some());
    }

    fn sat(gnss_id: u8, sv_id: u8, elev: Option<i8>, azim: Option<i16>, used: bool) -> SatInfo {
        let mut payload = vec![0u8; 8 + 12];
        payload[4] = 1; // version
        payload[5] = 1; // numSvs
        payload[8] = gnss_id;
        payload[9] = sv_id;
        payload[10] = 41; // cno
        let mut info = NavSat::from_payload(&payload).unwrap().satellites.remove(0);
        info.elevation_deg = elev;
        info.azimuth_deg = azim;
        info.used = used;
        info.quality = SignalQuality::CodeLocked;
        info
    }

    #[test]
    fn marks_skip_satellites_without_angles_or_below_the_horizon() {
        let sats = [
            sat(0, 5, Some(0), Some(90), true),
            sat(2, 3, Some(-10), Some(10), true),
            sat(0, 9, None, None, false),
            sat(6, 4, Some(90), Some(0), false),
        ];
        let (marks, hidden) = marks(&sats, 100.0);
        assert_eq!(hidden, 2);
        assert_eq!(marks.len(), 2);
        assert_eq!(marks[0].label, "G05");
        assert!(marks[0].used);
        assert_eq!(marks[0].system, Some(System::Gps));
        assert!((marks[0].x - 100.0).abs() < 0.1 && marks[0].y.abs() < 0.1);
        assert_eq!(marks[1].label, "R04");
        assert!(!marks[1].used);
        assert!(marks[1].x.abs() < 0.1 && marks[1].y.abs() < 0.1);
        assert_eq!(
            marks[0].hover,
            "G05\nelevation 0 deg\nazimuth 90 deg\nC/N0 41 dB-Hz\nquality code locked"
        );
    }

    // BeiDou svId 60 (1.5.3) has no library satellite; its mark has the system of
    // gnssId 3 (1.5.2), so its colour and legend entry are BeiDou.
    #[test]
    fn a_dropped_satellite_has_its_system_on_the_sky() {
        let (marks, _) = marks(&[sat(3, 60, Some(10), Some(10), true)], 50.0);
        assert_eq!(marks[0].label, "?3/60");
        assert_eq!(marks[0].system, Some(System::BeiDou));
    }

    #[test]
    fn systems_are_listed_once_in_order_of_appearance() {
        let sats = [
            sat(6, 1, Some(10), Some(10), true),
            sat(0, 1, Some(10), Some(10), true),
            sat(6, 2, Some(10), Some(10), true),
        ];
        let (marks, _) = marks(&sats, 50.0);
        assert_eq!(
            systems_of(&marks),
            [Some(System::Glonass), Some(System::Gps)]
        );
    }
}
