//! The fix panel: the position, the quality of the fix, the DOP values and the time,
//! from UBX-NAV-PVT, UBX-NAV-HPPOSLLH and UBX-NAV-DOP.

use std::time::Instant;

use eframe::egui;
use rtklib2_core::time::Time;
use rtklib2_formats::ubx::Message;
use rtklib2_formats::ubx::nav::{
    CarrierSolution, FixType, HpPosition, NavDop, NavHpPosLlh, NavPvt, UtcDate, UtcTime,
};

use super::{not_listed_text, value_label, yes_no};
use crate::message::{Latest, LiveData};

/// Decimals of the degrees of a high precision position: `lon` and `lat` have the unit
/// 1e-7 deg and `lonHp`, `latHp` 1e-9 deg (UBX-22008968 R01, 3.15.7).
const HP_DEGREE_DECIMALS: usize = 9;
/// Decimals of the degrees of a NAV-PVT position: the unit is 1e-7 deg (3.15.13).
pub(crate) const PVT_DEGREE_DECIMALS: usize = 7;
/// Decimals of a high precision length in metres: the unit is 0.1 mm (3.15.7).
pub(crate) const HP_METRE_DECIMALS: usize = 4;
/// Decimals of a NAV-PVT length in metres: the unit is 1 mm (3.15.13).
pub(crate) const PVT_METRE_DECIMALS: usize = 3;
/// Milliseconds in a second.
const MS_PER_SECOND: f64 = 1000.0;
/// Milliseconds in a day.
const DAY_MS: i64 = 86_400_000;
/// Milliseconds in an hour and in a minute.
const HOUR_MS: i64 = 3_600_000;
const MINUTE_MS: i64 = 60_000;
/// The value of `sec` during a leap second (3.15.13: "0..60").
const LEAP_SECOND: u8 = 60;
/// The last value that the text shows in the leap second, so that it never reads 61 s.
const LEAP_SECOND_LAST_S: f64 = 60.999;
/// Decimals of the second in the time text (milliseconds).
const SECOND_DECIMALS: usize = 3;
/// Width of the seconds field: two digits, the point and the decimals.
const SECOND_WIDTH: usize = SECOND_DECIMALS + 3;
/// The separator of the date in `Time::format`, and the one that this panel shows.
const LIBRARY_DATE_SEPARATOR: char = '/';
const DATE_SEPARATOR: &str = "-";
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
        FixType::Other(raw) => not_listed_text(raw),
    }
}

/// The text of a carrier phase solution (3.15.13, `carrSoln`).
pub(crate) fn carrier_text(carrier: CarrierSolution) -> String {
    match carrier {
        CarrierSolution::None => "none".to_owned(),
        CarrierSolution::Float => "float".to_owned(),
        CarrierSolution::Fixed => "fixed".to_owned(),
        CarrierSolution::Other(raw) => not_listed_text(raw),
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
    /// The message that gave the values is older than the stale limit.
    pub(crate) stale: bool,
}

/// The text of a valid high precision position.
fn hp_position_text(hp: &NavHpPosLlh, position: &HpPosition, stale: bool) -> PositionText {
    let (d, m) = (HP_DEGREE_DECIMALS, HP_METRE_DECIMALS);
    PositionText {
        latitude: format!("{:.d$}", position.lat_deg),
        longitude: format!("{:.d$}", position.lon_deg),
        height: format!("{:.m$}", position.height_m),
        height_msl: format!("{:.m$}", position.hmsl_m),
        h_acc: format!("{:.m$}", hp.h_acc_m),
        v_acc: format!("{:.m$}", hp.v_acc_m),
        source: PositionSource::HpPosLlh,
        stale,
    }
}

/// The position text, in this order:
///
/// 1. 9 decimals of the degrees from NAV-HPPOSLLH when its position is valid and the
///    message is not stale;
/// 2. else 7 decimals from NAV-PVT when its position is valid (stale or not): a stale
///    NAV-HPPOSLLH does not hide a live NAV-PVT;
/// 3. else the valid but stale NAV-HPPOSLLH, marked stale, so that the last value
///    shows in grey;
/// 4. else `None`.
pub(crate) fn position_text(
    pvt: Option<&Latest<NavPvt>>,
    hp: Option<&Latest<NavHpPosLlh>>,
    now: Instant,
) -> Option<PositionText> {
    let hp_valid = hp.and_then(|h| h.value.position.as_ref().map(|p| (h, p)));
    if let Some((hp, position)) = hp_valid
        && !hp.is_stale(now)
    {
        return Some(hp_position_text(&hp.value, position, false));
    }
    if let Some(pvt) = pvt
        && let Some(position) = pvt.value.position.as_ref()
    {
        let (d, m) = (PVT_DEGREE_DECIMALS, PVT_METRE_DECIMALS);
        return Some(PositionText {
            latitude: format!("{:.d$}", position.lat_deg),
            longitude: format!("{:.d$}", position.lon_deg),
            height: format!("{:.m$}", position.height_m),
            height_msl: format!("{:.m$}", position.hmsl_m),
            h_acc: format!("{:.m$}", pvt.value.h_acc_m),
            v_acc: format!("{:.m$}", pvt.value.v_acc_m),
            source: PositionSource::Pvt,
            stale: pvt.is_stale(now),
        });
    }
    hp_valid.map(|(hp, position)| hp_position_text(&hp.value, position, true))
}

/// The time of day as text, to the millisecond, with no date: `sec` plus `nano`
/// (3.15.13). It does not wrap past midnight, because without a date the day is not
/// known: the value stays between 00:00:00.000 and 23:59:59.999. During a leap second
/// (`sec` 60) the text keeps its own seconds and never reads 61 s.
fn clock_text(time: &UtcTime) -> String {
    let seconds = f64::from(time.second) + time.fraction_s;
    if time.second == LEAP_SECOND {
        let shown = seconds.min(LEAP_SECOND_LAST_S);
        return format!(
            "{:02}:{:02}:{:0w$.p$}",
            time.hour,
            time.minute,
            shown,
            w = SECOND_WIDTH,
            p = SECOND_DECIMALS
        );
    }
    let base_ms = i64::from(time.hour) * HOUR_MS + i64::from(time.minute) * MINUTE_MS;
    // The sum is below a day plus a minute, so it fits `i64` with no loss.
    let total_ms = (base_ms + (seconds * MS_PER_SECOND).round() as i64).clamp(0, DAY_MS - 1);
    format!(
        "{:02}:{:02}:{:0w$.p$}",
        total_ms / HOUR_MS,
        total_ms % HOUR_MS / MINUTE_MS,
        (total_ms % MINUTE_MS) as f64 / MS_PER_SECOND,
        w = SECOND_WIDTH,
        p = SECOND_DECIMALS
    )
}

/// The date as text: `yyyy-mm-dd`.
fn date_text(date: UtcDate) -> String {
    format!("{:04}-{:02}-{:02}", date.year, date.month, date.day)
}

/// The date and the time of day as text, to the millisecond, when both are valid.
///
/// The fraction can carry over a second, a minute or midnight, so the text is made by
/// `Time` of `rtklib2_core` (`from_calendar`, `format(SECOND_DECIMALS)`), which also moves the date.
/// `Time` counts seconds without leap seconds, so a leap second (`sec` 60) is not given
/// to it: its text keeps the given date and its own seconds (`clock_text`). A date that
/// `Time` does not take (outside 1970 to 2099) is shown as the receiver gave it.
fn date_time_text(date: UtcDate, time: &UtcTime) -> String {
    let given = format!("{} {}", date_text(date), clock_text(time));
    if time.second == LEAP_SECOND {
        return given;
    }
    let calendar = [
        f64::from(date.year),
        f64::from(date.month),
        f64::from(date.day),
        f64::from(time.hour),
        f64::from(time.minute),
        f64::from(time.second) + time.fraction_s,
    ];
    match Time::from_calendar(calendar) {
        Ok(moment) => moment
            .format(SECOND_DECIMALS)
            .replace(LIBRARY_DATE_SEPARATOR, DATE_SEPARATOR),
        Err(_) => given,
    }
}

/// The UTC date and time as text; a part that the receiver marks as not valid reads
/// "not valid".
pub(crate) fn utc_text(date: Option<UtcDate>, time: Option<UtcTime>) -> String {
    match (date, time) {
        (Some(date), Some(time)) => format!("{} UTC", date_time_text(date, &time)),
        (Some(date), None) => format!("{}, time not valid", date_text(date)),
        (None, Some(time)) => format!("{} UTC, date not valid", clock_text(&time)),
        (None, None) => "not valid".to_owned(),
    }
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
            let position = position_text(pvt, hp, now);
            let position_stale = position.as_ref().is_some_and(|p| p.stale);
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
    use std::time::Duration;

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
        assert_eq!(fix_type_text(FixType::Other(7)), "not listed (7)");
    }

    #[test]
    fn every_carrier_solution_has_its_label() {
        // The three values of `carrSoln` (3.15.13).
        assert_eq!(carrier_text(CarrierSolution::None), "none");
        assert_eq!(carrier_text(CarrierSolution::Float), "float");
        assert_eq!(carrier_text(CarrierSolution::Fixed), "fixed");
        assert_eq!(carrier_text(CarrierSolution::Other(3)), "not listed (3)");
    }

    fn pvt_with(position: Option<Position>) -> NavPvt {
        let mut payload = vec![0u8; 92];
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

    fn latest<T>(value: T, at: Instant) -> Latest<T> {
        Latest { value, at }
    }

    fn sample_position() -> Position {
        Position {
            lon_deg: 8.987654321,
            lat_deg: 50.123456789,
            height_m: 120.5,
            hmsl_m: 80.25,
        }
    }

    fn sample_hp() -> HpPosition {
        HpPosition {
            lon_deg: 8.987654321,
            lat_deg: 50.123456789,
            height_m: 120.5001,
            hmsl_m: 80.2501,
        }
    }

    // Hand calculation: 9 decimals of 50.123456789, and 7 decimals of the same value:
    // 50.1234567|89 rounds to 50.1234568.
    #[test]
    fn position_uses_the_high_precision_message_when_it_is_valid_and_fresh() {
        let now = Instant::now();
        let pvt = latest(pvt_with(Some(sample_position())), now);
        let hp = latest(hp_with(Some(sample_hp())), now);
        let text = position_text(Some(&pvt), Some(&hp), now).unwrap();
        assert_eq!(text.source, PositionSource::HpPosLlh);
        assert!(!text.stale);
        assert_eq!(text.latitude, "50.123456789");
        assert_eq!(text.longitude, "8.987654321");
        assert_eq!(text.height, "120.5001");
        assert_eq!(text.height_msl, "80.2501");
        assert_eq!(text.h_acc, "0.0123");
        assert_eq!(text.v_acc, "0.0456");
    }

    #[test]
    fn position_falls_back_to_pvt_with_seven_decimals() {
        let now = Instant::now();
        let pvt = latest(pvt_with(Some(sample_position())), now);
        let invalid_hp = latest(hp_with(None), now);
        for hp in [None, Some(&invalid_hp)] {
            let text = position_text(Some(&pvt), hp, now).unwrap();
            assert_eq!(text.source, PositionSource::Pvt);
            assert_eq!(text.latitude, "50.1234568");
            assert_eq!(text.longitude, "8.9876543");
            assert_eq!(text.height, "120.500");
            assert_eq!(text.height_msl, "80.250");
            assert_eq!(text.h_acc, "1.500");
            assert_eq!(text.v_acc, "2.250");
        }
    }

    // A valid NAV-HPPOSLLH that is 4 s old (limit 3 s) does not hide a NAV-PVT that
    // arrived now.
    #[test]
    fn a_stale_high_precision_message_does_not_hide_a_live_pvt() {
        let now = Instant::now();
        let old = now - Duration::from_secs(4);
        let pvt = latest(pvt_with(Some(sample_position())), now);
        let hp = latest(hp_with(Some(sample_hp())), old);
        let text = position_text(Some(&pvt), Some(&hp), now).unwrap();
        assert_eq!(text.source, PositionSource::Pvt);
        assert_eq!(text.latitude, "50.1234568");
        assert!(!text.stale);
        // With no live NAV-PVT, the stale PVT is shown and marked.
        let old_pvt = latest(pvt_with(Some(sample_position())), old);
        let text = position_text(Some(&old_pvt), Some(&hp), now).unwrap();
        assert_eq!(text.source, PositionSource::Pvt);
        assert!(text.stale);
    }

    // The five cases of the review, as (HP, PVT) ages, with the tests that hold them:
    // HP fresh, PVT fresh -> HP, not stale: position_uses_the_high_precision_message...;
    // HP fresh, PVT stale -> HP, not stale: this test;
    // HP stale, PVT fresh -> PVT, not stale: a_stale_high_precision_message_does_not...;
    // HP stale, PVT stale -> PVT, stale: the same test, second half;
    // HP not valid -> PVT: position_falls_back_to_pvt_with_seven_decimals.
    #[test]
    fn a_fresh_high_precision_message_beats_a_stale_pvt() {
        let now = Instant::now();
        let old = now - Duration::from_secs(4);
        let pvt = latest(pvt_with(Some(sample_position())), old);
        let hp = latest(hp_with(Some(sample_hp())), now);
        let text = position_text(Some(&pvt), Some(&hp), now).unwrap();
        assert_eq!(text.source, PositionSource::HpPosLlh);
        assert!(!text.stale);
        assert_eq!(text.latitude, "50.123456789");
    }

    // The last fallback: a valid but stale high precision position shows, marked stale,
    // when NAV-PVT is missing or has no valid position.
    #[test]
    fn a_stale_high_precision_position_is_the_last_fallback() {
        let now = Instant::now();
        let old = now - Duration::from_secs(4);
        let hp = latest(hp_with(Some(sample_hp())), old);
        let no_position = latest(pvt_with(None), now);
        for pvt in [None, Some(&no_position)] {
            let text = position_text(pvt, Some(&hp), now).unwrap();
            assert_eq!(text.source, PositionSource::HpPosLlh);
            assert!(text.stale);
            assert_eq!(text.latitude, "50.123456789");
            assert_eq!(text.longitude, "8.987654321");
            assert_eq!(text.height, "120.5001");
            assert_eq!(text.h_acc, "0.0123");
        }
        // A stale HP with no valid position gives nothing.
        let invalid = latest(hp_with(None), old);
        assert_eq!(position_text(None, Some(&invalid), now), None);
    }

    #[test]
    fn no_valid_position_gives_none() {
        let now = Instant::now();
        assert_eq!(position_text(None, None, now), None);
        let pvt = latest(pvt_with(None), now);
        let hp = latest(hp_with(None), now);
        assert_eq!(position_text(Some(&pvt), Some(&hp), now), None);
    }

    fn time(hour: u8, minute: u8, second: u8, fraction_s: f64) -> UtcTime {
        UtcTime {
            hour,
            minute,
            second,
            fraction_s,
        }
    }

    fn date(year: u16, month: u8, day: u8) -> UtcDate {
        UtcDate { year, month, day }
    }

    // Hand calculations: 21 s + 0.25 s = 21.250 s; 21 s - 0.25 s = 20.750 s;
    // 00:00:00 - 0.25 s is 23:59:59.750 of the day before: the date moves back.
    #[test]
    fn the_fraction_moves_the_time_and_the_date() {
        let day = date(2026, 12, 5);
        assert_eq!(
            utc_text(Some(day), Some(time(18, 3, 21, 0.25))),
            "2026-12-05 18:03:21.250 UTC"
        );
        assert_eq!(
            utc_text(Some(day), Some(time(18, 3, 21, -0.25))),
            "2026-12-05 18:03:20.750 UTC"
        );
        assert_eq!(
            utc_text(Some(date(2026, 12, 6)), Some(time(0, 0, 0, -0.25))),
            "2026-12-05 23:59:59.750 UTC"
        );
        // 59 s + 0.9996 s = 59.9996 s rounds to 60.000 s: the next minute, and at the
        // end of the day the next date.
        assert_eq!(
            utc_text(Some(date(2026, 12, 5)), Some(time(23, 59, 59, 0.9996))),
            "2026-12-06 00:00:00.000 UTC"
        );
        assert_eq!(
            utc_text(Some(date(2026, 12, 31)), Some(time(23, 59, 59, 0.9996))),
            "2027-01-01 00:00:00.000 UTC"
        );
    }

    // `sec` 60 (a leap second) keeps its date and its seconds; the text never reads 61.
    #[test]
    fn a_leap_second_stays_readable() {
        let day = date(2016, 12, 31);
        assert_eq!(
            utc_text(Some(day), Some(time(23, 59, 60, 0.5))),
            "2016-12-31 23:59:60.500 UTC"
        );
        assert_eq!(
            utc_text(Some(day), Some(time(23, 59, 60, 1.0))),
            "2016-12-31 23:59:60.999 UTC"
        );
        assert_eq!(
            utc_text(Some(day), Some(time(23, 59, 60, 0.0))),
            "2016-12-31 23:59:60.000 UTC"
        );
    }

    // With no valid date the day is not known: the time does not wrap past midnight.
    #[test]
    fn without_a_date_the_time_does_not_wrap() {
        assert_eq!(
            utc_text(None, Some(time(0, 0, 0, -0.25))),
            "00:00:00.000 UTC, date not valid"
        );
        assert_eq!(
            utc_text(None, Some(time(23, 59, 59, 0.9996))),
            "23:59:59.999 UTC, date not valid"
        );
        assert_eq!(
            utc_text(None, Some(time(18, 3, 21, 0.25))),
            "18:03:21.250 UTC, date not valid"
        );
    }

    #[test]
    fn utc_text_tells_what_is_not_valid() {
        let day = date(2026, 12, 5);
        assert_eq!(
            utc_text(Some(day), Some(time(18, 3, 21, 0.0))),
            "2026-12-05 18:03:21.000 UTC"
        );
        assert_eq!(utc_text(Some(day), None), "2026-12-05, time not valid");
        assert_eq!(utc_text(None, None), "not valid");
    }

    // A year that `Time` does not take (before 1970) is shown as the receiver gave it.
    #[test]
    fn a_date_outside_the_library_range_is_shown_as_given() {
        assert_eq!(
            utc_text(Some(date(1969, 1, 1)), Some(time(1, 2, 3, 0.5))),
            "1969-01-01 01:02:03.500 UTC"
        );
    }
}
