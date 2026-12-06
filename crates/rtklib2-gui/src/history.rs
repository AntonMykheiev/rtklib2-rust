//! The history of the live data: the samples that the dashboard plots, kept for a time
//! window, and the local coordinates of the positions. It has no drawing code, so tests
//! drive it with fixed times.

use std::collections::VecDeque;
use std::time::{Duration, Instant};

use rtklib2_core::coord::{ecef_to_enu, ecef_to_geodetic, geodetic_to_ecef};

use crate::message::LiveData;

/// How long a sample is kept (start value of RR-24, `untested`): 10 minutes.
pub(crate) const HISTORY_WINDOW: Duration = Duration::from_secs(600);

/// The shortest period of the measurements that the receiver allows: the minimum of
/// `CFG-RATE-MEAS` is 25 ms, with `CFG-RATE-NAV` 1 (UBX-22008968 R01, 6.9.18). So at
/// most 40 navigation solutions come in each second.
pub(crate) const SHORTEST_MEASUREMENT_PERIOD: Duration = Duration::from_millis(25);

/// The most samples of one series. This is a memory bound, not a start value: the
/// window divided by the shortest measurement period. The window is inclusive (a sample
/// that is exactly the window old stays), so at the fastest rate it can hold one sample
/// more than this bound; then the bound drops the oldest one.
pub(crate) const MAX_SAMPLES: usize =
    (HISTORY_WINDOW.as_millis() / SHORTEST_MEASUREMENT_PERIOD.as_millis()) as usize;

/// Samples in the order of their arrival. A sample leaves when it is older than the
/// window, or when the series holds more than [`MAX_SAMPLES`].
#[derive(Clone, Debug)]
struct Series<T> {
    samples: VecDeque<(Instant, T)>,
}

impl<T> Default for Series<T> {
    fn default() -> Series<T> {
        Series {
            samples: VecDeque::new(),
        }
    }
}

impl<T> Series<T> {
    /// Adds a sample that arrived at `at`. First every sample that is older than the
    /// window at `at` leaves (a sample that is exactly the window old stays, as in
    /// `is_stale`), then the oldest ones while the series is too long.
    fn push(&mut self, at: Instant, value: T) {
        self.samples.push_back((at, value));
        while let Some(&(first, _)) = self.samples.front() {
            if at.saturating_duration_since(first) > HISTORY_WINDOW {
                self.samples.pop_front();
            } else {
                break;
            }
        }
        while self.samples.len() > MAX_SAMPLES {
            self.samples.pop_front();
        }
    }

    /// The samples that are inside the window at `view_time`, oldest first.
    fn window(&self, view_time: Instant) -> impl Iterator<Item = &(Instant, T)> {
        self.samples
            .iter()
            .filter(move |(at, _)| view_time.saturating_duration_since(*at) <= HISTORY_WINDOW)
    }
}

/// One navigation epoch from UBX-NAV-PVT.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct EpochSample {
    /// Number of satellites used (`numSV`, 3.15.13).
    pub(crate) num_sv: u8,
    /// Horizontal accuracy in m (`hAcc`); only when `gnssFixOK` is set.
    pub(crate) h_acc_m: Option<f64>,
    /// Vertical accuracy in m (`vAcc`); only when `gnssFixOK` is set.
    pub(crate) v_acc_m: Option<f64>,
    /// Position DOP (`pDOP`); only when `gnssFixOK` is set.
    pub(crate) pdop: Option<f64>,
}

/// A geodetic position.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct GeoPoint {
    /// Latitude in degrees.
    pub(crate) lat_deg: f64,
    /// Longitude in degrees.
    pub(crate) lon_deg: f64,
    /// Height above the ellipsoid in m.
    pub(crate) height_m: f64,
}

impl GeoPoint {
    /// The input of `rtklib2_core::coord`: latitude and longitude in radians, height in
    /// m.
    pub(crate) fn geodetic(&self) -> [f64; 3] {
        [
            self.lat_deg.to_radians(),
            self.lon_deg.to_radians(),
            self.height_m,
        ]
    }

    /// The ECEF position in m.
    pub(crate) fn ecef(&self) -> [f64; 3] {
        geodetic_to_ecef(&self.geodetic())
    }
}

/// The series of the dashboard.
#[derive(Clone, Debug, Default)]
pub(crate) struct History {
    epochs: Series<EpochSample>,
    strengths: Series<f64>,
    positions: Series<GeoPoint>,
    /// The differences of the rtklib2 solution to the receiver (RR-34).
    differences: Series<Difference>,
    /// The `iTOW` of the last sample of each series: a message gives one sample.
    last_epoch_itow: Option<u32>,
    last_strength_itow: Option<u32>,
    last_position_itow: Option<u32>,
    first_position: Option<GeoPoint>,
}

impl History {
    /// Takes the samples that the newest messages of `live` give. Call it after each
    /// message that `LiveData::take` kept; a second call for the same `iTOW` adds
    /// nothing.
    pub(crate) fn observe(&mut self, live: &LiveData) {
        if let Some(pvt) = &live.pvt
            && self.last_epoch_itow != Some(pvt.value.itow_ms)
        {
            self.last_epoch_itow = Some(pvt.value.itow_ms);
            // Without a valid fix the accuracy and the DOP are not values of a fix, and
            // their large values would hide the scale.
            let fix = pvt.value.gnss_fix_ok;
            self.epochs.push(
                pvt.at,
                EpochSample {
                    num_sv: pvt.value.num_sv,
                    h_acc_m: fix.then_some(pvt.value.h_acc_m),
                    v_acc_m: fix.then_some(pvt.value.v_acc_m),
                    pdop: fix.then_some(pvt.value.pdop),
                },
            );
        }
        if let Some(sig) = &live.sig
            && self.last_strength_itow != Some(sig.value.itow_ms)
        {
            self.last_strength_itow = Some(sig.value.itow_ms);
            let used: Vec<f64> = sig
                .value
                .signals
                .iter()
                .filter(|s| s.pr_used)
                .map(|s| f64::from(s.cno_dbhz))
                .collect();
            // No used signal: no sample, never a 0 value.
            if !used.is_empty() {
                self.strengths
                    .push(sig.at, used.iter().sum::<f64>() / used.len() as f64);
            }
        }
        // The join of NAV-PVT and NAV-HPPOSLLH: the same `iTOW`, so the same epoch. The
        // order of the two messages does not matter.
        if let (Some(pvt), Some(hp)) = (&live.pvt, &live.hp_pos)
            && pvt.value.itow_ms == hp.value.itow_ms
            && pvt.value.gnss_fix_ok
            && self.last_position_itow != Some(hp.value.itow_ms)
            && let Some(position) = hp.value.position
        {
            self.last_position_itow = Some(hp.value.itow_ms);
            let point = GeoPoint {
                lat_deg: position.lat_deg,
                lon_deg: position.lon_deg,
                height_m: position.height_m,
            };
            self.positions.push(pvt.at.max(hp.at), point);
            self.first_position.get_or_insert(point);
        }
    }

    /// The epoch samples inside the window at `view_time`.
    pub(crate) fn epochs(
        &self,
        view_time: Instant,
    ) -> impl Iterator<Item = &(Instant, EpochSample)> {
        self.epochs.window(view_time)
    }

    /// The mean C/N0 samples inside the window at `view_time`.
    pub(crate) fn strengths(&self, view_time: Instant) -> impl Iterator<Item = &(Instant, f64)> {
        self.strengths.window(view_time)
    }

    /// The position samples inside the window at `view_time`.
    pub(crate) fn positions(
        &self,
        view_time: Instant,
    ) -> impl Iterator<Item = &(Instant, GeoPoint)> {
        self.positions.window(view_time)
    }

    /// Adds a difference sample that arrived at `at`.
    pub(crate) fn push_difference(&mut self, at: Instant, difference: Difference) {
        self.differences.push(at, difference);
    }

    /// The difference samples inside the window at `view_time`.
    pub(crate) fn differences(
        &self,
        view_time: Instant,
    ) -> impl Iterator<Item = &(Instant, Difference)> {
        self.differences.window(view_time)
    }

    /// The first position sample after the connection. It stays when the sample leaves
    /// the window.
    pub(crate) fn first_position(&self) -> Option<GeoPoint> {
        self.first_position
    }
}

/// The reference point of the local coordinates.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Reference {
    /// The first position sample after the connection.
    FirstFix,
    /// The mean of the points in the window.
    WindowMean,
}

/// East, north and up of each point of `points` from the reference point, in m. The
/// reference is the first fix, or the mean of the ECEF positions of `points`. Only
/// `rtklib2_core::coord` does the geodesy. With no reference (no first fix, or no
/// point) the result is empty.
pub(crate) fn local_points(
    points: &[GeoPoint],
    first: Option<GeoPoint>,
    reference: Reference,
) -> Vec<[f64; 3]> {
    let ecef: Vec<[f64; 3]> = points.iter().map(GeoPoint::ecef).collect();
    let (ref_ecef, ref_geodetic) = match reference {
        Reference::FirstFix => match first {
            Some(first) => (first.ecef(), first.geodetic()),
            None => return Vec::new(),
        },
        Reference::WindowMean => match mean(&ecef) {
            Some(mean) => (mean, ecef_to_geodetic(&mean)),
            None => return Vec::new(),
        },
    };
    ecef.iter()
        .map(|point| enu_offset(point, &ref_ecef, &ref_geodetic))
        .collect()
}

/// East, north and up of `point_ecef` from `reference_ecef`, in m, in the local frame at
/// `reference_geodetic` (latitude and longitude in radians, height in m). The one place
/// that subtracts two ECEF points and turns the result to the local frame; only
/// `rtklib2_core::coord` does the geodesy.
pub(crate) fn enu_offset(
    point_ecef: &[f64; 3],
    reference_ecef: &[f64; 3],
    reference_geodetic: &[f64; 3],
) -> [f64; 3] {
    let delta = [
        point_ecef[0] - reference_ecef[0],
        point_ecef[1] - reference_ecef[1],
        point_ecef[2] - reference_ecef[2],
    ];
    ecef_to_enu(reference_geodetic, &delta)
}

/// The difference of the rtklib2 solution to the receiver position: rtklib2 minus
/// receiver, east, north and up in m, in the local frame at the receiver position. The
/// receiver position is in the datum of the receiver (WGS 84 by default); no datum
/// transformation is applied.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Difference {
    /// East in m.
    pub(crate) east: f64,
    /// North in m.
    pub(crate) north: f64,
    /// Up in m.
    pub(crate) up: f64,
}

impl Difference {
    /// The horizontal distance in m.
    pub(crate) fn horizontal(&self) -> f64 {
        self.east.hypot(self.north)
    }

    /// The three-dimensional distance in m.
    pub(crate) fn length(&self) -> f64 {
        (self.east * self.east + self.north * self.north + self.up * self.up).sqrt()
    }
}

/// The difference of a solution (ECEF in m) to the position of the receiver: solution
/// minus receiver, in the local frame at the receiver.
pub(crate) fn difference(solution_ecef: &[f64; 3], receiver: GeoPoint) -> Difference {
    let [east, north, up] = enu_offset(solution_ecef, &receiver.ecef(), &receiver.geodetic());
    Difference { east, north, up }
}

/// The mean of each axis; `None` for no point.
fn mean(points: &[[f64; 3]]) -> Option<[f64; 3]> {
    if points.is_empty() {
        return None;
    }
    let n = points.len() as f64;
    let sum = points.iter().fold([0.0; 3], |sum, point| {
        [sum[0] + point[0], sum[1] + point[1], sum[2] + point[2]]
    });
    Some(sum.map(|total| total / n))
}

/// Number, mean and standard deviation of local points.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Statistics {
    /// Number of points.
    pub(crate) n: usize,
    /// Mean of east, north and up in m.
    pub(crate) mean: [f64; 3],
    /// Standard deviation of east, north and up in m; the divisor is `n`.
    pub(crate) std_dev: [f64; 3],
}

/// The statistics of `points`; `None` for no point.
pub(crate) fn statistics(points: &[[f64; 3]]) -> Option<Statistics> {
    let mean = mean(points)?;
    let n = points.len() as f64;
    let squares = points.iter().fold([0.0; 3], |sum, point| {
        let mut next = sum;
        for ((total, value), center) in next.iter_mut().zip(point).zip(mean) {
            *total += (value - center).powi(2);
        }
        next
    });
    Some(Statistics {
        n: points.len(),
        mean,
        std_dev: squares.map(|sum| (sum / n).sqrt()),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::message::Latest;
    use rtklib2_formats::ubx::Message;
    use rtklib2_formats::ubx::nav::{HpPosition, NavHpPosLlh, NavPvt, Position};
    use rtklib2_formats::ubx::nav_sat::NavSig;

    fn at(base: Instant, s: u64) -> Instant {
        base + Duration::from_secs(s)
    }

    #[test]
    fn the_series_bound_follows_the_window_and_the_shortest_period() {
        // 600 s / 25 ms (6.9.18) = 24000.
        assert_eq!(MAX_SAMPLES, 24_000);
    }

    // A sample at 0 s leaves when the sample at 601 s comes (601 s > 600 s); the one at
    // 300 s stays.
    #[test]
    fn old_samples_leave_and_the_order_stays() {
        let base = Instant::now();
        let mut series = Series::default();
        series.push(at(base, 0), 0);
        series.push(at(base, 300), 300);
        series.push(at(base, 601), 601);
        let kept: Vec<i32> = series.samples.iter().map(|s| s.1).collect();
        assert_eq!(kept, [300, 601]);
    }

    #[test]
    fn a_sample_exactly_the_window_old_stays() {
        let base = Instant::now();
        let mut series = Series::default();
        series.push(at(base, 0), 0);
        series.push(at(base, 600), 600);
        assert_eq!(series.samples.len(), 2);
        series.push(at(base, 600) + Duration::from_millis(1), 1);
        assert_eq!(
            series.samples.len(),
            2,
            "the sample at 0 s is 600.001 s old"
        );
    }

    // The memory bound: one more sample than the bound, all inside the window.
    #[test]
    fn the_series_cannot_grow_past_the_bound() {
        let base = Instant::now();
        let mut series = Series::default();
        for i in 0..=MAX_SAMPLES {
            series.push(base + Duration::from_millis(i as u64), i);
        }
        assert_eq!(series.samples.len(), MAX_SAMPLES);
        assert_eq!(series.samples.front().map(|s| s.1), Some(1));
        assert_eq!(series.samples.back().map(|s| s.1), Some(MAX_SAMPLES));
    }

    #[test]
    fn reading_leaves_out_what_is_older_than_the_window_at_the_view_time() {
        let base = Instant::now();
        let mut series = Series::default();
        series.push(at(base, 0), 0);
        series.push(at(base, 100), 100);
        let values =
            |view: u64| -> Vec<i32> { series.window(at(base, view)).map(|s| s.1).collect() };
        assert_eq!(values(600), [0, 100]);
        assert_eq!(values(601), [100]);
        assert_eq!(values(700), [100]);
        assert_eq!(values(701), Vec::<i32>::new());
    }

    // Source of the sizes: UBX-22008968 R01, 3.15.13 (NAV-PVT 92 bytes), 3.15.7
    // (NAV-HPPOSLLH 36 bytes), 3.15.18 (NAV-SIG 8 bytes and 16 bytes for each signal).
    fn pvt(itow: u32, fix_ok: bool, num_sv: u8, lat: f64) -> NavPvt {
        let mut pvt = NavPvt::from_payload(&[0u8; 92]).unwrap();
        pvt.itow_ms = itow;
        pvt.gnss_fix_ok = fix_ok;
        pvt.num_sv = num_sv;
        pvt.h_acc_m = 1.5;
        pvt.v_acc_m = 2.5;
        pvt.pdop = 1.25;
        pvt.position = Some(Position {
            lon_deg: 8.0,
            lat_deg: lat,
            height_m: 100.0,
            hmsl_m: 50.0,
        });
        pvt
    }

    fn hp(itow: u32, position: Option<HpPosition>) -> NavHpPosLlh {
        let mut hp = NavHpPosLlh::from_payload(&[0u8; 36]).unwrap();
        hp.itow_ms = itow;
        hp.position = position;
        hp
    }

    fn hp_position(lat: f64) -> HpPosition {
        HpPosition {
            lon_deg: 8.5,
            lat_deg: lat,
            height_m: 120.0,
            hmsl_m: 70.0,
        }
    }

    /// A NAV-SIG with one signal for each entry: (`cno`, `prUsed`, `crUsed`).
    fn sig(itow: u32, signals: &[(u8, bool, bool)]) -> NavSig {
        let mut payload = vec![0u8; 8 + 16 * signals.len()];
        payload[5] = signals.len() as u8; // numSigs
        let mut sig = NavSig::from_payload(&payload).unwrap();
        sig.itow_ms = itow;
        for (info, &(cno, pr, cr)) in sig.signals.iter_mut().zip(signals) {
            info.cno_dbhz = cno;
            info.pr_used = pr;
            info.cr_used = cr;
        }
        sig
    }

    fn live_with(
        pvt: Option<(NavPvt, Instant)>,
        hp: Option<(NavHpPosLlh, Instant)>,
        sig: Option<(NavSig, Instant)>,
    ) -> LiveData {
        LiveData {
            pvt: pvt.map(|(value, at)| Latest { value, at }),
            hp_pos: hp.map(|(value, at)| Latest { value, at }),
            sig: sig.map(|(value, at)| Latest { value, at }),
            ..LiveData::default()
        }
    }

    fn epoch_values(history: &History, view: Instant) -> Vec<EpochSample> {
        history.epochs(view).map(|s| s.1).collect()
    }

    #[test]
    fn one_message_gives_one_epoch_sample() {
        let base = Instant::now();
        let live = live_with(Some((pvt(1000, true, 12, 47.0), base)), None, None);
        let mut history = History::default();
        history.observe(&live);
        history.observe(&live);
        assert_eq!(
            epoch_values(&history, base),
            [EpochSample {
                num_sv: 12,
                h_acc_m: Some(1.5),
                v_acc_m: Some(2.5),
                pdop: Some(1.25),
            }]
        );
    }

    #[test]
    fn without_a_fix_only_the_satellite_count_is_a_value() {
        let base = Instant::now();
        let live = live_with(Some((pvt(1000, false, 7, 47.0), base)), None, None);
        let mut history = History::default();
        history.observe(&live);
        assert_eq!(
            epoch_values(&history, base),
            [EpochSample {
                num_sv: 7,
                h_acc_m: None,
                v_acc_m: None,
                pdop: None,
            }]
        );
    }

    // C/N0 40 (used), 30 (not used), 44 (used): mean (40 + 44) / 2 = 42.
    #[test]
    fn the_mean_strength_counts_only_signals_with_pr_used() {
        let base = Instant::now();
        let signals = [(40, true, false), (30, false, false), (44, true, true)];
        let live = live_with(None, None, Some((sig(5, &signals), base)));
        let mut history = History::default();
        history.observe(&live);
        history.observe(&live);
        let got: Vec<f64> = history.strengths(base).map(|s| s.1).collect();
        assert_eq!(got, [42.0]);
    }

    #[test]
    fn a_signal_with_only_cr_used_does_not_count() {
        let base = Instant::now();
        let signals = [(40, true, false), (50, false, true)];
        let live = live_with(None, None, Some((sig(5, &signals), base)));
        let mut history = History::default();
        history.observe(&live);
        let got: Vec<f64> = history.strengths(base).map(|s| s.1).collect();
        assert_eq!(got, [40.0]);
    }

    #[test]
    fn no_used_signal_gives_no_sample() {
        let base = Instant::now();
        let signals = [(40, false, false), (50, false, true)];
        let live = live_with(None, None, Some((sig(5, &signals), base)));
        let mut history = History::default();
        history.observe(&live);
        assert_eq!(history.strengths(base).count(), 0);
        let empty = live_with(None, None, Some((sig(6, &[]), base)));
        history.observe(&empty);
        assert_eq!(history.strengths(base).count(), 0);
    }

    fn positions_of(history: &History, view: Instant) -> Vec<(Instant, GeoPoint)> {
        history.positions(view).copied().collect()
    }

    // The sample takes the position of NAV-HPPOSLLH (latitude 47.25), not the one of
    // NAV-PVT (47.0); its time is the later arrival. The order of the messages does not
    // matter.
    #[test]
    fn the_position_joins_pvt_and_hp_pos_in_either_order() {
        let base = Instant::now();
        let (early, late) = (at(base, 10), at(base, 11));
        let expected = vec![(
            late,
            GeoPoint {
                lat_deg: 47.25,
                lon_deg: 8.5,
                height_m: 120.0,
            },
        )];
        let mut pvt_first = History::default();
        pvt_first.observe(&live_with(Some((pvt(7, true, 9, 47.0), early)), None, None));
        assert!(positions_of(&pvt_first, late).is_empty());
        pvt_first.observe(&live_with(
            Some((pvt(7, true, 9, 47.0), early)),
            Some((hp(7, Some(hp_position(47.25))), late)),
            None,
        ));
        assert_eq!(positions_of(&pvt_first, late), expected);
        let mut hp_first = History::default();
        hp_first.observe(&live_with(
            None,
            Some((hp(7, Some(hp_position(47.25))), early)),
            None,
        ));
        hp_first.observe(&live_with(
            Some((pvt(7, true, 9, 47.0), late)),
            Some((hp(7, Some(hp_position(47.25))), early)),
            None,
        ));
        assert_eq!(positions_of(&hp_first, late), expected);
    }

    #[test]
    fn no_position_sample_for_another_itow_no_fix_or_an_invalid_position() {
        let base = Instant::now();
        let cases = [
            (pvt(7, true, 9, 47.0), hp(8, Some(hp_position(47.25)))),
            (pvt(7, false, 9, 47.0), hp(7, Some(hp_position(47.25)))),
            (pvt(7, true, 9, 47.0), hp(7, None)),
        ];
        for (pvt, hp) in cases {
            let mut history = History::default();
            history.observe(&live_with(Some((pvt, base)), Some((hp, base)), None));
            assert_eq!(history.positions(base).count(), 0);
            assert_eq!(history.first_position(), None);
        }
    }

    #[test]
    fn the_first_position_stays_after_it_leaves_the_window() {
        let base = Instant::now();
        let mut history = History::default();
        for (i, (itow, lat)) in [(1u32, 47.0), (2, 47.5)].into_iter().enumerate() {
            let t = at(base, 700 * i as u64);
            history.observe(&live_with(
                Some((pvt(itow, true, 9, 0.0), t)),
                Some((hp(itow, Some(hp_position(lat))), t)),
                None,
            ));
        }
        let view = at(base, 700);
        let lats: Vec<f64> = history.positions(view).map(|s| s.1.lat_deg).collect();
        assert_eq!(lats, [47.5], "the first sample is older than the window");
        assert_eq!(history.first_position().map(|p| p.lat_deg), Some(47.0));
    }

    fn geo(lat_deg: f64, lon_deg: f64, height_m: f64) -> GeoPoint {
        GeoPoint {
            lat_deg,
            lon_deg,
            height_m,
        }
    }

    // WGS84: a = 6378137 m, f = 1/298.257223563, e2 = f (2 - f) = 0.00669437999014.
    // North: the meridian radius at the equator M = a (1 - e2) = 6335439.3272928 m,
    // times 1e-5 deg in radians = 1.1057428 m. East: a times 1e-5 deg in radians =
    // 1.11319490793 m. (Hand calculation of the planner, RR-24 comment 19188.)
    #[test]
    fn a_point_north_of_the_reference_at_the_equator() {
        let first = geo(0.0, 0.0, 0.0);
        let local = local_points(&[geo(1e-5, 0.0, 0.0)], Some(first), Reference::FirstFix);
        assert!((local[0][1] - 1.1057428).abs() < 1e-6, "{local:?}");
        assert!(local[0][0].abs() < 1e-9, "{local:?}");
        assert!(local[0][2].abs() < 1e-6, "{local:?}");
    }

    #[test]
    fn a_point_east_of_the_reference_at_the_equator() {
        let first = geo(0.0, 0.0, 0.0);
        let local = local_points(&[geo(0.0, 1e-5, 0.0)], Some(first), Reference::FirstFix);
        assert!((local[0][0] - 1.1131949).abs() < 1e-6, "{local:?}");
        assert!(local[0][1].abs() < 1e-9, "{local:?}");
    }

    // T7 (RR-34): the values of the two tests above, derived again by the planner of
    // RR-34 with 40-digit decimal arithmetic. North: N (1 - e2) sin(1e-5 deg) =
    // 1.105742758215938 m, up -9.649e-8 m. East: a x 1e-5 deg in radians =
    // 1.11319490793 m, up -9.714e-8 m. The tolerance is 1e-6 m (f64 ECEF values near
    // 6.4e6 m have a step of 9.3e-10 m).
    #[test]
    fn difference_of_a_point_north_at_the_equator() {
        let receiver = geo(0.0, 0.0, 0.0);
        let solution = geo(1e-5, 0.0, 0.0).ecef();
        let diff = difference(&solution, receiver);
        assert!((diff.north - 1.1057428).abs() < 1e-6, "{diff:?}");
        assert!(diff.east.abs() < 1e-9, "{diff:?}");
        assert!(diff.up.abs() < 1e-6, "{diff:?}");
        assert!((diff.horizontal() - 1.1057428).abs() < 1e-6, "{diff:?}");
        assert!((diff.length() - 1.1057428).abs() < 1e-6, "{diff:?}");
    }

    #[test]
    fn difference_of_a_point_east_at_the_equator() {
        let receiver = geo(0.0, 0.0, 0.0);
        let solution = geo(0.0, 1e-5, 0.0).ecef();
        let diff = difference(&solution, receiver);
        assert!((diff.east - 1.1131949).abs() < 1e-6, "{diff:?}");
        assert!(diff.north.abs() < 1e-9, "{diff:?}");
        assert!(diff.up.abs() < 1e-6, "{diff:?}");
    }

    // 3-4-12 triangle: horizontal 5, length 13 (Pythagoras).
    #[test]
    fn horizontal_and_length_follow_pythagoras() {
        let diff = Difference {
            east: 3.0,
            north: 4.0,
            up: 12.0,
        };
        assert!((diff.horizontal() - 5.0).abs() < 1e-12);
        assert!((diff.length() - 13.0).abs() < 1e-12);
    }

    #[test]
    fn difference_samples_follow_the_window() {
        let base = Instant::now();
        let mut history = History::default();
        let zero = Difference {
            east: 0.0,
            north: 1.0,
            up: 0.0,
        };
        history.push_difference(at(base, 0), zero);
        history.push_difference(at(base, 601), zero);
        assert_eq!(history.differences(at(base, 601)).count(), 1);
    }

    // The sum of the ECEF differences to the mean is 0, and the rotation to ENU is
    // linear, so the mean of E, N and U is 0.
    #[test]
    fn the_window_mean_reference_gives_a_zero_mean() {
        let points = [
            geo(47.0, 8.0, 400.0),
            geo(47.00001, 8.00002, 401.5),
            geo(46.99999, 8.00001, 399.0),
        ];
        let local = local_points(&points, None, Reference::WindowMean);
        assert_eq!(local.len(), 3);
        for axis in 0..3 {
            let mean = local.iter().map(|p| p[axis]).sum::<f64>() / 3.0;
            assert!(mean.abs() < 1e-8, "axis {axis}: {mean}");
        }
    }

    #[test]
    fn no_reference_gives_no_local_point() {
        assert!(local_points(&[geo(1.0, 1.0, 0.0)], None, Reference::FirstFix).is_empty());
        assert!(local_points(&[], None, Reference::WindowMean).is_empty());
    }

    // Hand values, divisor n: east 0, 1, 2: mean 1, variance (1 + 0 + 1) / 3 = 2/3,
    // std 0.8164966; north 0, 2, 4: mean 2, std 1.6329932; up 0, 3, 6: mean 3, std
    // 2.4494897.
    #[test]
    fn statistics_of_three_points() {
        let stats = statistics(&[[0.0, 0.0, 0.0], [1.0, 2.0, 3.0], [2.0, 4.0, 6.0]]).unwrap();
        assert_eq!(stats.n, 3);
        assert_eq!(stats.mean, [1.0, 2.0, 3.0]);
        for (got, want) in stats.std_dev.iter().zip([0.8164966, 1.6329932, 2.4494897]) {
            assert!((got - want).abs() < 1e-6, "{got} {want}");
        }
    }

    #[test]
    fn statistics_of_no_point_and_of_one_point() {
        assert_eq!(statistics(&[]), None);
        let one = statistics(&[[4.0, 5.0, 6.0]]).unwrap();
        assert_eq!(
            (one.n, one.mean, one.std_dev),
            (1, [4.0, 5.0, 6.0], [0.0; 3])
        );
    }
}
