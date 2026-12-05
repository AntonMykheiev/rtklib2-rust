//! The fix panel: the position, the quality of the fix, the DOP values and the time,
//! from UBX-NAV-PVT, UBX-NAV-HPPOSLLH and UBX-NAV-DOP.

use std::time::Instant;

use eframe::egui;
use rtklib2_formats::ubx::Message;
use rtklib2_formats::ubx::nav::{
    CarrierSolution, FixType, NavDop, NavHpPosLlh, NavPvt, UtcDate, UtcTime,
};

use super::value_label;
use crate::message::LiveData;

/// Decimals of the degrees of a high precision position: `lon` and `lat` have the unit
/// 1e-7 deg and `lonHp`, `latHp` 1e-9 deg (UBX-22008968 R01, 3.15.7).
const HP_DEGREE_DECIMALS: usize = 9;
/// Decimals of the degrees of a NAV-PVT position: the unit is 1e-7 deg (3.15.13).
const PVT_DEGREE_DECIMALS: usize = 7;
/// Decimals of a high precision length in metres: the unit is 0.1 mm (3.15.7).
const HP_METRE_DECIMALS: usize = 4;
/// Decimals of a NAV-PVT length in metres: the unit is 1 mm (3.15.13).
const PVT_METRE_DECIMALS: usize = 3;
/// Milliseconds in a day.
const DAY_MS: i64 = 86_400_000;
/// Milliseconds in an hour and in a minute.
const HOUR_MS: i64 = 3_600_000;
const MINUTE_MS: i64 = 60_000;
/// The value of `sec` during a leap second (3.15.13: "0..60").
const LEAP_SECOND: u8 = 60;
/// Kilometres per hour for one metre per second.
const KMH_PER_MPS: f64 = 3.6;

/// The text of a fix type (3.15.13, `fixType`).
pub(crate) fn fix_type_text(fix: FixType) -> String {
    match fix {
        FixType::NoFix => "no fix".to_owned(),
        FixType::DeadReckoning => "dead reckoning only".to_owned(),
        FixType::Fix2D => "2D fix".to_owned(),
        FixType::Fix3D => "3D fix".to_owned(),
        FixType::GnssDeadReckoning => "GNSS and dead reckoning".to_owned(),
        FixType::TimeOnly => "time only".to_owned(),
        FixType::Other(raw) => format!("unknown ({raw})"),
    }
}

/// The text of a carrier phase solution (3.15.13, `carrSoln`).
pub(crate) fn carrier_text(carrier: CarrierSolution) -> String {
    match carrier {
        CarrierSolution::None => "none".to_owned(),
        CarrierSolution::Float => "float".to_owned(),
        CarrierSolution::Fixed => "fixed".to_owned(),
        CarrierSolution::Other(raw) => format!("unknown ({raw})"),
    }
}

/// Where the position text comes from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum PositionSource {
    /// UBX-NAV-HPPOSLLH.
    HpPosLlh,
    /// UBX-NAV-PVT.
    Pvt,
}

/// The position values as text.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) struct PositionText {
    /// Latitude in degrees.
    pub(crate) latitude: String,
    /// Longitude in degrees.
    pub(crate) longitude: String,
    /// Height above the ellipsoid in metres.
    pub(crate) height: String,
    /// Height above mean sea level in metres.
    pub(crate) height_msl: String,
    /// Horizontal accuracy estimate in metres.
    pub(crate) h_acc: String,
    /// Vertical accuracy estimate in metres.
    pub(crate) v_acc: String,
    /// The message that gave the values.
    pub(crate) source: PositionSource,
}

/// The position text: 9 decimals of the degrees from NAV-HPPOSLLH when its position is
/// valid, else 7 decimals from NAV-PVT when its position is valid, else `None`.
pub(crate) fn position_text(
    pvt: Option<&NavPvt>,
    hp: Option<&NavHpPosLlh>,
) -> Option<PositionText> {
    if let Some(hp) = hp
        && let Some(position) = &hp.position
    {
        let (d, m) = (HP_DEGREE_DECIMALS, HP_METRE_DECIMALS);
        return Some(PositionText {
            latitude: format!("{:.d$}", position.lat_deg),
            longitude: format!("{:.d$}", position.lon_deg),
            height: format!("{:.m$}", position.height_m),
            height_msl: format!("{:.m$}", position.hmsl_m),
            h_acc: format!("{:.m$}", hp.h_acc_m),
            v_acc: format!("{:.m$}", hp.v_acc_m),
            source: PositionSource::HpPosLlh,
        });
    }
    let pvt = pvt?;
    let position = pvt.position.as_ref()?;
    let (d, m) = (PVT_DEGREE_DECIMALS, PVT_METRE_DECIMALS);
    Some(PositionText {
        latitude: format!("{:.d$}", position.lat_deg),
        longitude: format!("{:.d$}", position.lon_deg),
        height: format!("{:.m$}", position.height_m),
        height_msl: format!("{:.m$}", position.hmsl_m),
        h_acc: format!("{:.m$}", pvt.h_acc_m),
        v_acc: format!("{:.m$}", pvt.v_acc_m),
        source: PositionSource::Pvt,
    })
}

/// The time of day as text, to the millisecond: `sec` plus `nano` (3.15.13). A
/// negative sum or one of 60 s or more moves into the next or the last minute, and
/// past midnight the day wraps; only a leap second (`sec` 60) keeps its own seconds.
fn time_of_day_text(time: &UtcTime) -> String {
    let seconds = f64::from(time.second) + time.fraction_s;
    if time.second == LEAP_SECOND {
        return format!("{:02}:{:02}:{:06.3}", time.hour, time.minute, seconds);
    }
    let base_ms = i64::from(time.hour) * HOUR_MS + i64::from(time.minute) * MINUTE_MS;
    // The sum is below a day plus a minute, so it fits `i64` with no loss.
    let total_ms = (base_ms + (seconds * 1000.0).round() as i64).rem_euclid(DAY_MS);
    format!(
        "{:02}:{:02}:{:06.3}",
        total_ms / HOUR_MS,
        total_ms % HOUR_MS / MINUTE_MS,
        (total_ms % MINUTE_MS) as f64 / 1000.0
    )
}

/// The UTC date and time as text; a part that the receiver marks as not valid reads
/// "not valid".
pub(crate) fn utc_text(date: Option<UtcDate>, time: Option<UtcTime>) -> String {
    let date = date.map(|d| format!("{:04}-{:02}-{:02}", d.year, d.month, d.day));
    let time = time.map(|t| time_of_day_text(&t));
    match (date, time) {
        (Some(date), Some(time)) => format!("{date} {time} UTC"),
        (Some(date), None) => format!("{date}, time not valid"),
        (None, Some(time)) => format!("{time} UTC, date not valid"),
        (None, None) => "not valid".to_owned(),
    }
}

/// "yes" or "no".
fn yes_no(flag: bool) -> &'static str {
    if flag { "yes" } else { "no" }
}

/// The DOP values as one line (3.15.3: values are 0.01 steps).
fn dop_text(dop: &NavDop) -> String {
    format!(
        "g {:.2}   p {:.2}   h {:.2}   v {:.2}   t {:.2}   n {:.2}   e {:.2}",
        dop.gdop, dop.pdop, dop.hdop, dop.vdop, dop.tdop, dop.ndop, dop.edop
    )
}

/// Draws the fix panel. Values older than the stale limit are grey.
pub(crate) fn show(ui: &mut egui::Ui, live: &LiveData, now: Instant) {
    ui.heading("Fix");
    let pvt = live.pvt.as_ref();
    let hp = live.hp_pos.as_ref();
    let dop = live.dop.as_ref();
    if pvt.is_none() && hp.is_none() && dop.is_none() {
        ui.label(format!("No {} yet", NavPvt::NAME));
        return;
    }
    let pvt_stale = pvt.is_some_and(|p| p.is_stale(now));
    egui::Grid::new("fix_grid")
        .num_columns(2)
        .striped(true)
        .show(ui, |ui| {
            let row = |ui: &mut egui::Ui, name: &str, text: Option<String>, stale: bool| {
                ui.label(name);
                value_label(ui, text.unwrap_or_else(|| "-".to_owned()), stale);
                ui.end_row();
            };
            let from_pvt = |f: &dyn Fn(&NavPvt) -> String| pvt.map(|p| f(&p.value));
            row(
                ui,
                "Fix type",
                from_pvt(&|p| fix_type_text(p.fix_type)),
                pvt_stale,
            );
            row(
                ui,
                "Carrier solution",
                from_pvt(&|p| carrier_text(p.carrier_solution)),
                pvt_stale,
            );
            row(
                ui,
                "gnssFixOK",
                from_pvt(&|p| yes_no(p.gnss_fix_ok).to_owned()),
                pvt_stale,
            );
            row(
                ui,
                "diffSoln",
                from_pvt(&|p| yes_no(p.diff_soln).to_owned()),
                pvt_stale,
            );
            row(
                ui,
                "Satellites used",
                from_pvt(&|p| p.num_sv.to_string()),
                pvt_stale,
            );
            let hp_value = hp.map(|h| &h.value);
            let position = position_text(pvt.map(|p| &p.value), hp_value);
            let position_stale = match position.as_ref().map(|p| p.source) {
                Some(PositionSource::HpPosLlh) => hp.is_some_and(|h| h.is_stale(now)),
                _ => pvt_stale,
            };
            let part = |f: &dyn Fn(&PositionText) -> String| position.as_ref().map(f);
            row(
                ui,
                "Latitude (deg)",
                part(&|p| p.latitude.clone()),
                position_stale,
            );
            row(
                ui,
                "Longitude (deg)",
                part(&|p| p.longitude.clone()),
                position_stale,
            );
            row(
                ui,
                "Height, ellipsoid (m)",
                part(&|p| p.height.clone()),
                position_stale,
            );
            row(
                ui,
                "Height, mean sea level (m)",
                part(&|p| p.height_msl.clone()),
                position_stale,
            );
            row(ui, "hAcc (m)", part(&|p| p.h_acc.clone()), position_stale);
            row(ui, "vAcc (m)", part(&|p| p.v_acc.clone()), position_stale);
            row(
                ui,
                "DOP",
                dop.map(|d| dop_text(&d.value)),
                dop.is_some_and(|d| d.is_stale(now)),
            );
            row(
                ui,
                "UTC time",
                from_pvt(&|p| utc_text(p.utc_date, p.utc_time)),
                pvt_stale,
            );
            row(
                ui,
                "Fully resolved",
                from_pvt(&|p| yes_no(p.fully_resolved).to_owned()),
                pvt_stale,
            );
            row(
                ui,
                "Ground speed",
                from_pvt(&|p| {
                    format!(
                        "{:.2} m/s ({:.1} km/h)",
                        p.g_speed_mps,
                        p.g_speed_mps * KMH_PER_MPS
                    )
                }),
                pvt_stale,
            );
            row(
                ui,
                "Heading (deg)",
                from_pvt(&|p| format!("{:.1}", p.head_mot_deg)),
                pvt_stale,
            );
        });
}

#[cfg(test)]
mod tests {
    use super::*;
    use rtklib2_formats::ubx::nav::{HpPosition, Position};

    #[test]
    fn every_fix_type_has_its_label() {
        // The six values of `fixType` (UBX-22008968 R01, 3.15.13).
        assert_eq!(fix_type_text(FixType::NoFix), "no fix");
        assert_eq!(fix_type_text(FixType::DeadReckoning), "dead reckoning only");
        assert_eq!(fix_type_text(FixType::Fix2D), "2D fix");
        assert_eq!(fix_type_text(FixType::Fix3D), "3D fix");
        assert_eq!(
            fix_type_text(FixType::GnssDeadReckoning),
            "GNSS and dead reckoning"
        );
        assert_eq!(fix_type_text(FixType::TimeOnly), "time only");
        assert_eq!(fix_type_text(FixType::Other(7)), "unknown (7)");
    }

    #[test]
    fn every_carrier_solution_has_its_label() {
        // The three values of `carrSoln` (3.15.13).
        assert_eq!(carrier_text(CarrierSolution::None), "none");
        assert_eq!(carrier_text(CarrierSolution::Float), "float");
        assert_eq!(carrier_text(CarrierSolution::Fixed), "fixed");
        assert_eq!(carrier_text(CarrierSolution::Other(3)), "unknown (3)");
    }

    fn pvt_with(position: Option<Position>) -> NavPvt {
        let mut payload = vec![0u8; 92];
        // Unscaled test values are set below on the decoded message.
        payload[20] = 3;
        let mut pvt = NavPvt::from_payload(&payload).unwrap();
        pvt.position = position;
        pvt.h_acc_m = 1.5;
        pvt.v_acc_m = 2.25;
        pvt
    }

    fn hp_with(position: Option<HpPosition>) -> NavHpPosLlh {
        let mut hp = NavHpPosLlh::from_payload(&[0u8; 36]).unwrap();
        hp.position = position;
        hp.h_acc_m = 0.0123;
        hp.v_acc_m = 0.0456;
        hp
    }

    // Hand calculation: 9 decimals of 50.123456789 and 7 decimals of 50.1234568
    // (rounded half up at the 8th decimal: ...6789 -> ...68).
    #[test]
    fn position_uses_the_high_precision_message_when_it_is_valid() {
        let pvt = pvt_with(Some(Position {
            lon_deg: 8.987654321,
            lat_deg: 50.123456789,
            height_m: 120.5,
            hmsl_m: 80.25,
        }));
        let hp = hp_with(Some(HpPosition {
            lon_deg: 8.987654321,
            lat_deg: 50.123456789,
            height_m: 120.5001,
            hmsl_m: 80.2501,
        }));
        let text = position_text(Some(&pvt), Some(&hp)).unwrap();
        assert_eq!(text.source, PositionSource::HpPosLlh);
        assert_eq!(text.latitude, "50.123456789");
        assert_eq!(text.longitude, "8.987654321");
        assert_eq!(text.height, "120.5001");
        assert_eq!(text.height_msl, "80.2501");
        assert_eq!(text.h_acc, "0.0123");
        assert_eq!(text.v_acc, "0.0456");
    }

    #[test]
    fn position_falls_back_to_pvt_with_seven_decimals() {
        let pvt = pvt_with(Some(Position {
            lon_deg: 8.987654321,
            lat_deg: 50.123456789,
            height_m: 120.5,
            hmsl_m: 80.25,
        }));
        let invalid_hp = hp_with(None);
        for hp in [None, Some(&invalid_hp)] {
            let text = position_text(Some(&pvt), hp).unwrap();
            assert_eq!(text.source, PositionSource::Pvt);
            assert_eq!(text.latitude, "50.1234568");
            assert_eq!(text.longitude, "8.9876543");
            assert_eq!(text.height, "120.500");
            assert_eq!(text.height_msl, "80.250");
            assert_eq!(text.h_acc, "1.500");
            assert_eq!(text.v_acc, "2.250");
        }
    }

    #[test]
    fn no_valid_position_gives_none() {
        assert_eq!(position_text(None, None), None);
        let pvt = pvt_with(None);
        assert_eq!(position_text(Some(&pvt), Some(&hp_with(None))), None);
    }

    fn time(hour: u8, minute: u8, second: u8, fraction_s: f64) -> UtcTime {
        UtcTime {
            hour,
            minute,
            second,
            fraction_s,
        }
    }

    // Hand calculations: 21 s + 0.25 s = 21.250 s; 21 s - 0.25 s = 20.750 s;
    // 00:00:00 - 0.25 s = 23:59:59.750 of the day before (the date is not changed);
    // 59 s + 0.75 s = 59.75 s; a leap second keeps `sec` 60: 60 s + 0.5 s = 60.500 s.
    #[test]
    fn time_of_day_is_rounded_to_the_millisecond() {
        assert_eq!(time_of_day_text(&time(18, 3, 21, 0.25)), "18:03:21.250");
        assert_eq!(time_of_day_text(&time(18, 3, 21, -0.25)), "18:03:20.750");
        assert_eq!(time_of_day_text(&time(0, 0, 0, -0.25)), "23:59:59.750");
        assert_eq!(time_of_day_text(&time(7, 8, 59, 0.75)), "07:08:59.750");
        assert_eq!(time_of_day_text(&time(23, 59, 60, 0.5)), "23:59:60.500");
    }

    #[test]
    fn utc_text_tells_what_is_not_valid() {
        let date = UtcDate {
            year: 2026,
            month: 12,
            day: 5,
        };
        let t = time(18, 3, 21, 0.0);
        assert_eq!(utc_text(Some(date), Some(t)), "2026-12-05 18:03:21.000 UTC");
        assert_eq!(utc_text(Some(date), None), "2026-12-05, time not valid");
        assert_eq!(utc_text(None, Some(t)), "18:03:21.000 UTC, date not valid");
        assert_eq!(utc_text(None, None), "not valid");
    }
}
