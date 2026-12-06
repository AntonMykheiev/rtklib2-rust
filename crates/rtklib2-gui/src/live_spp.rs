//! The live rtklib2 SPP solution of the program (RR-34).
//!
//! The I/O thread gives each UBX frame also to a [`SppFeed`], which holds one
//! `UbxSppSession` of `rtklib2-stream`. The feed collects what the session says and the
//! thread sends it to the window as one [`SppUpdate`] for each read. The window keeps the
//! newest epoch and pairs each solution with the UBX-NAV-PVT of the same epoch
//! ([`SppModel`]), so that the panel can show the difference of the two.
//!
//! The file holds:
//!
//! - [`SppRun`], [`spp_options`] and [`spp_outputs_request`];
//! - [`SppFeed`], [`SppUpdate`] and [`StoreSummary`]: the part of the I/O thread;
//! - [`SppSwitch`] and [`SwitchStep`]: the check box of the view and what it causes;
//! - [`SppModel`]: what the window knows about the live solution.
//!
//! Receiver rule (RR-34, hard). The only frame that the SPP switch can cause is the
//! UBX-CFG-VALSET that turns on RXM-RAWX and RXM-SFRBX on USB, in the RAM layer only. It
//! is the request [`spp_outputs_request`]; [`crate::session::request_frame`] makes its
//! frame. `UbxSppSession` has no output. Switching SPP off writes nothing.
//!
//! Privacy rule. The positions that this module handles are live data: nothing here
//! prints or logs a value, and no value goes into the status text.

use std::collections::{BTreeSet, VecDeque};
use std::time::{Duration, Instant};

use rtklib2_core::Error;
use rtklib2_core::ephemeris::Navigation;
use rtklib2_core::sat::{Satellite, System};
use rtklib2_core::spp::{Solution, SppOptions};
use rtklib2_core::time::Time;
use rtklib2_formats::ubx::Frame;
use rtklib2_formats::ubx::nav::FixType;
use rtklib2_stream::session::{SessionEvent, SessionStats, UbxSppSession};

use crate::history::{Difference, GeoPoint, SHORTEST_MEASUREMENT_PERIOD, difference};
use crate::message::{LiveData, STALE_LIMIT, is_stale};
use crate::session::{MessageSet, Request};

/// The most NAV-PVT fixes that wait for a solution (start value of RR-34, `untested`).
pub(crate) const FIX_BUFFER: usize = 16;

/// The most solutions that wait for a NAV-PVT fix (start value of RR-34, `untested`).
pub(crate) const OPEN_BUFFER: usize = 16;

/// The largest time difference of a solution and a fix that make a pair: half of the
/// shortest period of the measurements (25 ms, UBX-22008968 R01, 6.9.18), so that a fix
/// of another epoch is never nearer than the fix of the same epoch. That the real offset
/// on a receiver is below it is `untested` (U1 of RR-34). Half of 25000 us is 12500 us.
pub(crate) const PAIR_GAP: Duration =
    Duration::from_micros((SHORTEST_MEASUREMENT_PERIOD.as_micros() / 2) as u64);

/// The number of a start of the SPP session. A new start has a new number, so that the
/// window can drop an event of an earlier run.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct SppRun(u32);

impl SppRun {
    /// A run with this number, for tests.
    #[cfg(test)]
    pub(crate) fn test(number: u32) -> SppRun {
        SppRun(number)
    }
}

/// The systems of the live SPP, in the order of `System`: the five systems of run 5 of
/// section 10 of `testdata/reference/commands.txt` (`rnx2rtkp -p 0 -sys G,R,E,J,C`; the
/// letters are `case 'G'` to `case 'C'` at `app/consapp/rnx2rtkp/rnx2rtkp.c:145-149`).
const LIVE_SYSTEMS: [System; 5] = [
    System::Gps,
    System::Glonass,
    System::Galileo,
    System::Qzss,
    System::BeiDou,
];

/// The options of the live SPP: the defaults of the library with the five systems of run
/// 5 (RR-78; GPS only before, RR-34). The list is fixed and has no user choice, because
/// the live path is checked against C only with fixed lists (RR-35, runs 4 and 5). The
/// elevation mask of 15 degrees and RAIM off stay as the library gives them.
///
/// A system without records does not block the others. In C the position of a satellite
/// without a record stays 0 (`src/ephemeris.c:792-794`); `ephclk` finds no record, so
/// there is no broadcast clock and `satposs` goes on (`:818-821`; `:825-829` is the other
/// exit, a record exists and `satpos` fails). `rescode` skips the satellite
/// (`src/pntpos.c:310`; `geodist` gives -1, `src/rtkcmn.c:3604`), and a clock group
/// without a used satellite only gets a constraint row (`src/pntpos.c:361-367`). The
/// library does the same; the test
/// `a_system_without_ephemerides_does_not_block_the_others` checks it.
pub(crate) fn spp_options() -> SppOptions {
    let mut options = SppOptions::default();
    options.systems = LIVE_SYSTEMS.to_vec();
    options
}

/// The one request that the SPP code makes: the RAM-only VALSET that turns on RXM-RAWX
/// and RXM-SFRBX on USB (the receiver rule in the module documentation).
pub(crate) fn spp_outputs_request() -> Request {
    Request::MessagesOn(MessageSet::Raw)
}

/// The navigation data that the session holds, as the panel shows it.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub(crate) struct StoreSummary {
    /// For each system with a record: the number of different satellites that have a
    /// record. In the order of `System`.
    pub(crate) systems: Vec<(System, usize)>,
    /// The Klobuchar parameters are known.
    pub(crate) klobuchar: bool,
}

impl StoreSummary {
    /// The summary of the store of a session.
    fn of(navigation: &Navigation) -> StoreSummary {
        let mut satellites: BTreeSet<Satellite> = BTreeSet::new();
        satellites.extend(navigation.ephemerides().iter().map(|e| e.satellite));
        satellites.extend(navigation.glonass_ephemerides().iter().map(|e| e.satellite));
        let mut systems: Vec<(System, usize)> = Vec::new();
        // The set is sorted by system first, so equal systems are next to each other.
        for satellite in satellites {
            let system = satellite.system();
            match systems.last_mut() {
                Some((last, count)) if *last == system => *count += 1,
                _ => systems.push((system, 1)),
            }
        }
        StoreSummary {
            systems,
            klobuchar: navigation.klobuchar().is_some(),
        }
    }

    /// The number of satellites of `system` that have a record.
    pub(crate) fn count(&self, system: System) -> usize {
        self.systems
            .iter()
            .find(|(s, _)| *s == system)
            .map_or(0, |(_, count)| *count)
    }
}

/// What the I/O thread tells the window about the SPP session after one read.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct SppUpdate {
    /// The run that made it.
    pub(crate) run: SppRun,
    /// The events of the session, as the library gave them, in order.
    pub(crate) events: Vec<SessionEvent>,
    /// The store after the events.
    pub(crate) store: StoreSummary,
    /// The counters of the session. The field `reader` is zero: the feed cuts the frames
    /// itself and uses `push_frame`.
    pub(crate) stats: SessionStats,
    /// When the bytes of this update arrived.
    pub(crate) arrived: Instant,
}

/// The SPP session of the I/O thread and the events that it has not sent yet.
pub(crate) struct SppFeed {
    run: SppRun,
    session: UbxSppSession,
    events: Vec<SessionEvent>,
    /// The counters of the last update that was taken.
    last_stats: SessionStats,
}

impl SppFeed {
    /// A feed with a new session and an empty store.
    pub(crate) fn new(run: SppRun) -> SppFeed {
        SppFeed {
            run,
            session: UbxSppSession::new(spp_options()),
            events: Vec::new(),
            last_stats: SessionStats::default(),
        }
    }

    /// Gives one frame to the session. The session does no input or output.
    pub(crate) fn push_frame(&mut self, frame: &Frame) {
        self.session.push_frame(frame, &mut self.events);
    }

    /// The update of the frames since the last call, or `None` when they gave no event
    /// and no counter changed. `arrived` is the time of the read.
    pub(crate) fn take_update(&mut self, arrived: Instant) -> Option<SppUpdate> {
        let stats = self.session.stats();
        if self.events.is_empty() && stats == self.last_stats {
            return None;
        }
        self.last_stats = stats;
        Some(SppUpdate {
            run: self.run,
            events: std::mem::take(&mut self.events),
            store: StoreSummary::of(self.session.navigation()),
            stats,
            arrived,
        })
    }
}

/// One thing that the program does after a change of the switch or a connect.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum SwitchStep {
    /// Start the SPP session of the I/O thread and the model with this run.
    Start(SppRun),
    /// Stop the SPP session and the model.
    Stop,
    /// Queue [`spp_outputs_request`].
    RawOutputsOn,
}

/// The check box "rtklib2 SPP": its state and the runs that it gave. The state stays
/// across connections.
#[derive(Clone, Debug, Default)]
pub(crate) struct SppSwitch {
    on: bool,
    last_run: u32,
}

impl SppSwitch {
    /// The switch is off.
    pub(crate) fn new() -> SppSwitch {
        SppSwitch::default()
    }

    /// True when the switch is on.
    pub(crate) fn is_on(&self) -> bool {
        self.on
    }

    /// The next run. The number grows with each start; it would wrap only after 2^32
    /// starts.
    fn next_run(&mut self) -> SppRun {
        self.last_run = self.last_run.wrapping_add(1);
        SppRun(self.last_run)
    }

    /// The steps of the start: the run and the raw message outputs.
    fn start_steps(&mut self) -> Vec<SwitchStep> {
        vec![SwitchStep::Start(self.next_run()), SwitchStep::RawOutputsOn]
    }

    /// The user sets the switch to `on`; `has_session` tells whether a port is open.
    /// Without a session nothing starts now: [`SppSwitch::on_connect`] does it.
    pub(crate) fn set(&mut self, on: bool, has_session: bool) -> Vec<SwitchStep> {
        if on == self.on {
            return Vec::new();
        }
        self.on = on;
        if !has_session {
            return Vec::new();
        }
        if on {
            self.start_steps()
        } else {
            vec![SwitchStep::Stop]
        }
    }

    /// A session was opened: with the switch on, start again.
    pub(crate) fn on_connect(&mut self) -> Vec<SwitchStep> {
        if self.on {
            self.start_steps()
        } else {
            Vec::new()
        }
    }
}

/// A NAV-PVT fix that waits for a solution.
#[derive(Clone, Copy, Debug)]
struct StoredFix {
    itow_ms: u32,
    fix_type: FixType,
    point: GeoPoint,
    arrived: Instant,
}

/// A solution that waits for a fix.
#[derive(Clone, Copy, Debug)]
struct OpenSolution {
    seq: u64,
    time: Time,
    position: [f64; 3],
    arrived: Instant,
}

/// The seconds from the fix to the solution: the time of the solution minus the time of
/// the fix. The fix has a time of week only, so its week is the one of the solution and
/// then `adjust_week` (C `adjweek`) moves it by one week when that is nearer. `None` when
/// the time of week of the fix is not valid.
fn fix_dt(solution_time: Time, itow_ms: u32) -> Option<f64> {
    let (week, _) = solution_time.to_gps_week();
    let tow = Duration::from_millis(u64::from(itow_ms)).as_secs_f64();
    let fix_time = Time::from_gps_week(week, tow)
        .ok()?
        .adjust_week(solution_time);
    Some(solution_time - fix_time)
}

/// A pair of a solution and a fix, as the panel shows it.
#[derive(Clone, Copy, Debug)]
pub(crate) struct PairView {
    /// The fix type of the NAV-PVT.
    pub(crate) fix_type: FixType,
    /// The position of the NAV-PVT.
    pub(crate) receiver: GeoPoint,
    /// The time of the solution minus the time of the fix, in s.
    pub(crate) dt_s: f64,
    /// The solution minus the receiver.
    pub(crate) difference: Difference,
}

/// The newest epoch of the run.
#[derive(Clone, Debug)]
pub(crate) struct Newest {
    seq: u64,
    /// The time of the epoch (the receiver time of the RAWX message).
    pub(crate) time: Time,
    /// The solution, or the reason why there is none.
    pub(crate) result: Result<Solution, Error>,
    /// When the bytes of the epoch arrived.
    pub(crate) arrived: Instant,
    /// The pair of the solution; `None` while no fix is within the gap, and for an error.
    pub(crate) pair: Option<PairView>,
}

/// The counts of the epochs of the run.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct EpochCounts {
    /// Epochs with a solution.
    pub(crate) with_solution: u64,
    /// Epochs without a solution.
    pub(crate) without_solution: u64,
    /// Solutions that have a pair.
    pub(crate) paired: u64,
}

/// A new pair: the sample for the history of the differences.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct NewPair {
    /// The later arrival time of the two messages.
    pub(crate) at: Instant,
    /// The difference of the pair.
    pub(crate) difference: Difference,
}

/// What the window knows about the live solution.
pub(crate) struct SppModel {
    /// The current run; `None` while stopped.
    run: Option<SppRun>,
    store: StoreSummary,
    stats: Option<SessionStats>,
    newest: Option<Newest>,
    counts: EpochCounts,
    /// The last [`FIX_BUFFER`] fixes, in order of arrival.
    fixes: VecDeque<StoredFix>,
    /// The last [`OPEN_BUFFER`] solutions without a pair.
    open: VecDeque<OpenSolution>,
    /// The `iTOW` of the last fix that was stored.
    last_itow: Option<u32>,
    next_seq: u64,
}

impl SppModel {
    /// A model that is stopped and holds nothing.
    pub(crate) fn new() -> SppModel {
        SppModel {
            run: None,
            store: StoreSummary::default(),
            stats: None,
            newest: None,
            counts: EpochCounts::default(),
            fixes: VecDeque::new(),
            open: VecDeque::new(),
            last_itow: None,
            next_seq: 0,
        }
    }

    /// Starts `run`: the data of an earlier run goes.
    pub(crate) fn start(&mut self, run: SppRun) {
        *self = SppModel::new();
        self.run = Some(run);
    }

    /// Stops: the model holds nothing and takes no update.
    pub(crate) fn stop(&mut self) {
        *self = SppModel::new();
    }

    /// The current run.
    pub(crate) fn run(&self) -> Option<SppRun> {
        self.run
    }

    /// The store as the newest update gave it.
    pub(crate) fn store(&self) -> &StoreSummary {
        &self.store
    }

    /// The counters of the session.
    pub(crate) fn stats(&self) -> Option<SessionStats> {
        self.stats
    }

    /// The newest epoch.
    pub(crate) fn newest(&self) -> Option<&Newest> {
        self.newest.as_ref()
    }

    /// The counts of the epochs.
    pub(crate) fn counts(&self) -> EpochCounts {
        self.counts
    }

    /// True when the newest epoch is older than the stale limit at `now`. Without an
    /// epoch nothing is grey.
    pub(crate) fn is_grey(&self, now: Instant) -> bool {
        self.newest
            .as_ref()
            .is_some_and(|n| is_stale(n.arrived, now, STALE_LIMIT))
    }

    /// True when there is a newest epoch and it is not stale yet: only then the view can
    /// change by itself (a value turns grey).
    pub(crate) fn any_fresh(&self, now: Instant) -> bool {
        self.newest
            .as_ref()
            .is_some_and(|n| !is_stale(n.arrived, now, STALE_LIMIT))
    }

    /// Takes an update. An update of another run, and every update while stopped, change
    /// nothing. Returns the pairs that the update made.
    pub(crate) fn on_update(&mut self, update: SppUpdate) -> Vec<NewPair> {
        if self.run != Some(update.run) {
            return Vec::new();
        }
        self.store = update.store;
        self.stats = Some(update.stats);
        let mut pairs = Vec::new();
        for event in update.events {
            match event {
                SessionEvent::Epoch { time, result } => {
                    pairs.extend(self.on_epoch(time, result, update.arrived));
                }
                // The store summary of this update already shows these two.
                SessionEvent::Ephemeris { .. } | SessionEvent::Klobuchar => {}
                // `SessionEvent` is `#[non_exhaustive]` and lives in another crate: an
                // event of a kind that this program does not know changes nothing in the
                // view, and the counters of the update still show its effect.
                _ => {}
            }
        }
        pairs
    }

    /// Takes the epoch of the session.
    fn on_epoch(
        &mut self,
        time: Time,
        result: Result<Solution, Error>,
        arrived: Instant,
    ) -> Option<NewPair> {
        let seq = self.next_seq;
        self.next_seq += 1;
        let mut newest = Newest {
            seq,
            time,
            result,
            arrived,
            pair: None,
        };
        let mut new_pair = None;
        match &newest.result {
            Err(_) => self.counts.without_solution += 1,
            Ok(solution) => {
                self.counts.with_solution += 1;
                match self.nearest_fix(solution.time) {
                    Some((index, dt_s)) => {
                        let fix = self.fixes[index];
                        let pair = pair_of(&solution.position, &fix, dt_s);
                        self.counts.paired += 1;
                        new_pair = Some(NewPair {
                            at: arrived.max(fix.arrived),
                            difference: pair.difference,
                        });
                        newest.pair = Some(pair);
                    }
                    None => {
                        self.open.push_back(OpenSolution {
                            seq,
                            time: solution.time,
                            position: solution.position,
                            arrived,
                        });
                        while self.open.len() > OPEN_BUFFER {
                            self.open.pop_front();
                        }
                    }
                }
            }
        }
        self.newest = Some(newest);
        new_pair
    }

    /// The stored fix that is nearest to `time` within [`PAIR_GAP`], with its `dt`. On
    /// equal distance the fix that came first wins.
    fn nearest_fix(&self, time: Time) -> Option<(usize, f64)> {
        let gap = PAIR_GAP.as_secs_f64();
        let mut best: Option<(usize, f64)> = None;
        for (index, fix) in self.fixes.iter().enumerate() {
            let Some(dt) = fix_dt(time, fix.itow_ms) else {
                continue;
            };
            if dt.abs() <= gap && best.is_none_or(|(_, b)| dt.abs() < b.abs()) {
                best = Some((index, dt));
            }
        }
        best
    }

    /// Takes the newest NAV-PVT of `live`: only a fix with `gnssFixOK` and a position, once
    /// for each `iTOW`, and only while a run exists. Returns the pairs that it made with
    /// the solutions that waited.
    pub(crate) fn observe_fix(&mut self, live: &LiveData) -> Vec<NewPair> {
        if self.run.is_none() {
            return Vec::new();
        }
        let Some(pvt) = &live.pvt else {
            return Vec::new();
        };
        let value = &pvt.value;
        let Some(position) = value.position else {
            return Vec::new();
        };
        if !value.gnss_fix_ok || self.last_itow == Some(value.itow_ms) {
            return Vec::new();
        }
        let tow = Duration::from_millis(u64::from(value.itow_ms)).as_secs_f64();
        if Time::from_gps_week(0, tow).is_err() {
            return Vec::new();
        }
        self.last_itow = Some(value.itow_ms);
        let fix = StoredFix {
            itow_ms: value.itow_ms,
            fix_type: value.fix_type,
            point: GeoPoint {
                lat_deg: position.lat_deg,
                lon_deg: position.lon_deg,
                height_m: position.height_m,
            },
            arrived: pvt.at,
        };
        self.fixes.push_back(fix);
        while self.fixes.len() > FIX_BUFFER {
            self.fixes.pop_front();
        }
        self.pair_open_solutions(&fix)
    }

    /// Pairs each open solution that has `fix` within the gap with it.
    fn pair_open_solutions(&mut self, fix: &StoredFix) -> Vec<NewPair> {
        let gap = PAIR_GAP.as_secs_f64();
        let mut pairs = Vec::new();
        let waiting = std::mem::take(&mut self.open);
        for open in waiting {
            match fix_dt(open.time, fix.itow_ms) {
                Some(dt) if dt.abs() <= gap => {
                    let pair = pair_of(&open.position, fix, dt);
                    self.counts.paired += 1;
                    pairs.push(NewPair {
                        at: open.arrived.max(fix.arrived),
                        difference: pair.difference,
                    });
                    if let Some(newest) = self.newest.as_mut()
                        && newest.seq == open.seq
                    {
                        newest.pair = Some(pair);
                    }
                }
                _ => self.open.push_back(open),
            }
        }
        pairs
    }
}

/// The pair of a solution position and a fix.
fn pair_of(position: &[f64; 3], fix: &StoredFix, dt_s: f64) -> PairView {
    PairView {
        fix_type: fix.fix_type,
        receiver: fix.point,
        dt_s,
        difference: difference(position, fix.point),
    }
}

/// Made-up data for the tests of this module and of the panel, the model and the draw
/// tests. No value of a real receiver.
#[cfg(test)]
pub(crate) mod tests {
    use std::path::{Path, PathBuf};
    use std::time::Duration;

    use rtklib2_core::obs::ObsEpoch;
    use rtklib2_core::spp::{SolutionStatus, Spp, TimeOffset};
    use rtklib2_formats::rinex::{read_nav_file, read_obs_file};
    use rtklib2_formats::ubx::Message;
    use rtklib2_formats::ubx::nav::{NavPvt, Position};

    use super::*;
    use crate::message::Latest;

    /// The week of the made-up epochs.
    pub(crate) const TEST_WEEK: i32 = 1024;

    /// The time of a made-up epoch: `TEST_WEEK` and this time of week.
    pub(crate) fn epoch_time(tow: f64) -> Time {
        Time::from_gps_week(TEST_WEEK, tow).unwrap()
    }

    /// A made-up solution of the given time and position (ECEF in m). The covariance is
    /// diagonal: x 7.84, y 0.81, z 1.44 m2, so at latitude 0 and longitude 0 (up is x,
    /// east is y, north is z) the deviations are east 0.9, north 1.2 and up 2.8 m.
    pub(crate) fn solution(time: Time, position: [f64; 3]) -> Solution {
        Solution {
            time,
            position,
            covariance: [[7.84, 0.0, 0.0], [0.0, 0.81, 0.0], [0.0, 0.0, 1.44]],
            clock_bias: 0.0,
            time_offsets: Vec::new(),
            status: SolutionStatus::Single,
            satellites: 9,
            age: None,
            ratio: None,
            raim_excluded: None,
            velocity: None,
        }
    }

    /// The ECEF position of a made-up point.
    pub(crate) fn ecef(lat_deg: f64, lon_deg: f64, height_m: f64) -> [f64; 3] {
        GeoPoint {
            lat_deg,
            lon_deg,
            height_m,
        }
        .ecef()
    }

    /// An update of `run` with these events, made-up counters and an empty store.
    pub(crate) fn update(run: u32, events: Vec<SessionEvent>, arrived: Instant) -> SppUpdate {
        SppUpdate {
            run: SppRun::test(run),
            events,
            store: StoreSummary::default(),
            stats: SessionStats::default(),
            arrived,
        }
    }

    /// An epoch event with a solution.
    pub(crate) fn solved(tow: f64, position: [f64; 3]) -> SessionEvent {
        solved_with_offsets(tow, position, &[])
    }

    /// An epoch event with a solution whose `time_offsets` hold these systems, in the
    /// given order, each with a made-up offset. Made-up data.
    pub(crate) fn solved_with_offsets(
        tow: f64,
        position: [f64; 3],
        systems: &[System],
    ) -> SessionEvent {
        let time = epoch_time(tow);
        let mut made = solution(time, position);
        made.time_offsets = systems
            .iter()
            .map(|&system| TimeOffset {
                system,
                offset: 1e-7,
            })
            .collect();
        SessionEvent::Epoch {
            time,
            result: Ok(made),
        }
    }

    /// An epoch event without a solution.
    pub(crate) fn failed(tow: f64, error: Error) -> SessionEvent {
        SessionEvent::Epoch {
            time: epoch_time(tow),
            result: Err(error),
        }
    }

    /// A made-up NAV-PVT with this `iTOW` and position (latitude only; longitude 0,
    /// height 10 m).
    pub(crate) fn pvt(itow_ms: u32, fix_ok: bool, position: Option<f64>) -> NavPvt {
        // 3.15.13: 92 bytes.
        let mut pvt = NavPvt::from_payload(&[0u8; 92]).expect("92 zero bytes decode");
        pvt.itow_ms = itow_ms;
        pvt.gnss_fix_ok = fix_ok;
        pvt.position = position.map(|lat_deg| Position {
            lon_deg: 0.0,
            lat_deg,
            height_m: 10.0,
            hmsl_m: 10.0,
        });
        pvt
    }

    /// Live data that holds this NAV-PVT, arrived at `at`.
    pub(crate) fn live(pvt: NavPvt, at: Instant) -> LiveData {
        LiveData {
            pvt: Some(Latest { value: pvt, at }),
            ..LiveData::default()
        }
    }

    /// A started model (run 1).
    pub(crate) fn started() -> SppModel {
        let mut model = SppModel::new();
        model.start(SppRun::test(1));
        model
    }

    /// A made-up solution at latitude 1e-5 deg, as `solved` takes.
    fn north_point() -> [f64; 3] {
        ecef(1e-5, 0.0, 10.0)
    }

    /// The `dt` of the pair of the newest epoch.
    fn newest_dt(model: &SppModel) -> Option<f64> {
        model.newest().and_then(|n| n.pair).map(|p| p.dt_s)
    }

    const MS: f64 = 1e-3;

    // ---- T1: the switch and the receiver rule ---------------------------------------

    /// The actions of T1: the user sets the switch (to on or off, with or without a
    /// session), or a session opens.
    #[derive(Clone, Copy, Debug)]
    enum Action {
        Set(bool, bool),
        Connect,
    }

    const ACTIONS: [Action; 5] = [
        Action::Set(true, true),
        Action::Set(true, false),
        Action::Set(false, true),
        Action::Set(false, false),
        Action::Connect,
    ];

    fn sequences(length: usize) -> Vec<Vec<Action>> {
        let mut all: Vec<Vec<Action>> = vec![Vec::new()];
        for _ in 0..length {
            all = all
                .into_iter()
                .flat_map(|prefix| {
                    ACTIONS.iter().map(move |action| {
                        let mut next = prefix.clone();
                        next.push(*action);
                        next
                    })
                })
                .collect();
        }
        all
    }

    // Every sequence of up to 4 actions: the steps follow the rules of the record. The
    // only request of the SPP code is the RAM-only raw message request.
    #[test]
    fn the_switch_makes_only_the_raw_output_request() {
        assert_eq!(spp_outputs_request(), Request::MessagesOn(MessageSet::Raw));
        let mut checked = 0;
        for length in 1..=4 {
            for sequence in sequences(length) {
                let mut switch = SppSwitch::new();
                let mut last_run = 0;
                for action in sequence {
                    let was_on = switch.is_on();
                    let steps = match action {
                        Action::Set(on, has_session) => {
                            let steps = switch.set(on, has_session);
                            if on == was_on || !has_session {
                                assert!(steps.is_empty(), "{action:?}");
                            }
                            if on && !was_on && has_session {
                                assert_eq!(steps.len(), 2, "{action:?}");
                            }
                            if !on {
                                assert!(!steps.contains(&SwitchStep::RawOutputsOn));
                            }
                            if !on && was_on && has_session {
                                assert_eq!(steps, [SwitchStep::Stop]);
                            }
                            assert_eq!(switch.is_on(), on);
                            steps
                        }
                        Action::Connect => {
                            let steps = switch.on_connect();
                            assert_eq!(steps.is_empty(), !was_on, "{action:?}");
                            if was_on {
                                // Two steps: one start and one write of the raw outputs.
                                assert!(
                                    matches!(
                                        steps[..],
                                        [SwitchStep::Start(_), SwitchStep::RawOutputsOn]
                                    ),
                                    "{steps:?}"
                                );
                            }
                            assert_eq!(switch.is_on(), was_on);
                            steps
                        }
                    };
                    for (index, step) in steps.iter().enumerate() {
                        match step {
                            SwitchStep::Start(run) => {
                                assert!(run.0 > last_run, "the runs grow");
                                last_run = run.0;
                                assert_eq!(steps.get(index + 1), Some(&SwitchStep::RawOutputsOn));
                            }
                            SwitchStep::RawOutputsOn => {
                                assert!(index > 0);
                                assert!(matches!(steps[index - 1], SwitchStep::Start(_)));
                            }
                            SwitchStep::Stop => assert!(!switch.is_on()),
                        }
                    }
                    checked += 1;
                }
            }
        }
        // 5 + 25 + 125 + 625 sequences, with 1, 2, 3 and 4 actions each.
        assert_eq!(checked, 5 + 2 * 25 + 3 * 125 + 4 * 625);
    }

    // ---- T6: the pairing ------------------------------------------------------------

    // (a) The same time: a pair with dt 0, and the difference of the two positions.
    #[test]
    fn a_fix_and_a_solution_of_the_same_time_make_a_pair() {
        let now = Instant::now();
        let mut model = started();
        assert!(
            model
                .observe_fix(&live(pvt(1000, true, Some(0.0)), now))
                .is_empty()
        );
        let pairs = model.on_update(update(1, vec![solved(1.0, north_point())], now));
        assert_eq!(pairs.len(), 1);
        assert!(newest_dt(&model).unwrap().abs() < 1e-9);
        // The point is 1e-5 deg north of the fix (T7 of history.rs: 1.1057428 m).
        assert!(
            (pairs[0].difference.north - 1.1057428).abs() < 1e-5,
            "{pairs:?}"
        );
        assert_eq!(model.counts().paired, 1);
        assert_eq!(model.counts().with_solution, 1);
    }

    // (b) The gap is 12.5 ms: +12 ms and -12 ms pair, +13 ms and -13 ms do not.
    #[test]
    fn the_gap_is_twelve_and_a_half_milliseconds() {
        let now = Instant::now();
        for (offset_ms, paired) in [(12, true), (-12, true), (13, false), (-13, false)] {
            let mut model = started();
            model.observe_fix(&live(pvt(1000, true, Some(0.0)), now));
            let tow = 1.0 + f64::from(offset_ms) * MS;
            model.on_update(update(1, vec![solved(tow, north_point())], now));
            assert_eq!(newest_dt(&model).is_some(), paired, "offset {offset_ms} ms");
            if paired {
                // dt is the solution minus the fix.
                let dt = newest_dt(&model).unwrap();
                assert!((dt - f64::from(offset_ms) * MS).abs() < 1e-9, "{dt}");
            }
            assert_eq!(model.counts().paired, u64::from(paired));
        }
    }

    // (c) Fix first or solution first: the same pair and the same dt.
    #[test]
    fn the_order_of_arrival_does_not_change_the_pair() {
        let now = Instant::now();
        let later = now + Duration::from_millis(5);
        let mut fix_first = started();
        fix_first.observe_fix(&live(pvt(1000, true, Some(0.0)), now));
        let first_pairs = fix_first.on_update(update(1, vec![solved(1.004, north_point())], later));
        let mut solution_first = started();
        let no_pairs = solution_first.on_update(update(1, vec![solved(1.004, north_point())], now));
        assert!(no_pairs.is_empty());
        assert_eq!(newest_dt(&solution_first), None, "no fix yet");
        let second_pairs = solution_first.observe_fix(&live(pvt(1000, true, Some(0.0)), later));
        assert_eq!(first_pairs, second_pairs);
        assert_eq!(first_pairs[0].at, later, "the later arrival of the two");
        let (a, b) = (
            newest_dt(&fix_first).unwrap(),
            newest_dt(&solution_first).unwrap(),
        );
        assert!((a - b).abs() < 1e-12 && (a - 0.004).abs() < 1e-9, "{a} {b}");
        assert_eq!(solution_first.counts().paired, 1);
    }

    // (d) A week change between the messages: the solution at 604799.995 s of week 1024
    // and the fix with iTOW 0 (the start of week 1025): dt = -0.005 s.
    #[test]
    fn a_week_change_between_the_two_messages_still_pairs() {
        let now = Instant::now();
        let mut model = started();
        model.observe_fix(&live(pvt(0, true, Some(0.0)), now));
        model.on_update(update(1, vec![solved(604_799.995, north_point())], now));
        let dt = newest_dt(&model).expect("a pair");
        assert!((dt + 0.005).abs() < 1e-9, "{dt}");
        // The same with the fix at the end of the week and the solution after it.
        let mut model = started();
        model.observe_fix(&live(pvt(604_799_995, true, Some(0.0)), now));
        model.on_update(update(
            1,
            vec![SessionEvent::Epoch {
                time: Time::from_gps_week(TEST_WEEK + 1, 0.0).unwrap(),
                result: Ok(solution(
                    Time::from_gps_week(TEST_WEEK + 1, 0.0).unwrap(),
                    north_point(),
                )),
            }],
            now,
        ));
        let dt = newest_dt(&model).expect("a pair");
        assert!((dt - 0.005).abs() < 1e-9, "{dt}");
    }

    // (e) The nearest fix wins, whichever came first: fixes at 1.000 s and 1.010 s, the
    // solution at 1.006 s gives the fix at 1.010 s (dt -4 ms; the other gives +6 ms), the
    // solution at 1.002 s gives the fix at 1.000 s (dt +2 ms; the other gives -8 ms).
    // Both fixes are within the gap each time.
    #[test]
    fn the_nearest_fix_wins() {
        let now = Instant::now();
        let mut model = started();
        model.observe_fix(&live(pvt(1000, true, Some(0.0)), now));
        model.observe_fix(&live(pvt(1010, true, Some(0.0)), now));
        model.on_update(update(1, vec![solved(1.006, north_point())], now));
        let dt = newest_dt(&model).unwrap();
        assert!((dt + 0.004).abs() < 1e-9, "{dt}");
        model.on_update(update(1, vec![solved(1.002, north_point())], now));
        let dt = newest_dt(&model).unwrap();
        assert!((dt - 0.002).abs() < 1e-9, "{dt}");
    }

    // O1: a tie. Two fixes 10 ms apart; the solution time is the first fix time plus half
    // of the distance, made with `Time` arithmetic. The first fix time has the fraction 0.0
    // and the distance is a fraction `d`; half of `d` is exact in f64, so the two distances
    // are `d / 2` and `d / 2 - d = -d / 2`, bit equal. The first fix (in order of arrival)
    // wins: dt is positive.
    #[test]
    fn on_a_tie_the_first_fix_wins() {
        let now = Instant::now();
        let seconds = |ms: u64| Duration::from_millis(ms).as_secs_f64();
        let first = Time::from_gps_week(TEST_WEEK, seconds(1000)).unwrap();
        let second = Time::from_gps_week(TEST_WEEK, seconds(1010)).unwrap();
        let time = first + (second - first) / 2.0;
        assert_eq!(
            (time - first).to_bits(),
            (second - time).to_bits(),
            "premise: bit-equal distances"
        );
        let event = SessionEvent::Epoch {
            time,
            result: Ok(solution(time, north_point())),
        };
        let mut model = started();
        model.observe_fix(&live(pvt(1000, true, Some(0.0)), now));
        model.observe_fix(&live(pvt(1010, true, Some(0.0)), now));
        model.on_update(update(1, vec![event.clone()], now));
        let dt = newest_dt(&model).expect("a pair");
        assert_eq!(dt, time - first, "the first fix wins");
        assert!(dt > 0.0);
        // The same with the fixes in the other order of arrival: the fix that came
        // first wins, so this is the fix at 1010 ms (dt negative).
        let mut model = started();
        model.observe_fix(&live(pvt(1010, true, Some(0.0)), now));
        model.observe_fix(&live(pvt(1000, true, Some(0.0)), now));
        model.on_update(update(1, vec![event], now));
        assert!(newest_dt(&model).unwrap() < 0.0);
    }

    // (f) A fix without gnssFixOK, or without a position, is never used.
    #[test]
    fn a_fix_without_fix_ok_or_a_position_is_never_used() {
        let now = Instant::now();
        let mut model = started();
        model.observe_fix(&live(pvt(1000, false, Some(0.0)), now));
        model.observe_fix(&live(pvt(1000, true, None), now));
        model.on_update(update(1, vec![solved(1.0, north_point())], now));
        assert_eq!(newest_dt(&model), None);
        assert_eq!(model.counts().paired, 0);
        // A good fix of the same iTOW still pairs: the bad ones did not use the iTOW.
        let pairs = model.observe_fix(&live(pvt(1000, true, Some(0.0)), now));
        assert_eq!(pairs.len(), 1);
    }

    // (g) A second NAV-PVT with the same iTOW adds nothing.
    #[test]
    fn a_second_nav_pvt_with_the_same_itow_adds_nothing() {
        let now = Instant::now();
        let mut model = started();
        model.observe_fix(&live(pvt(1000, true, Some(0.0)), now));
        model.observe_fix(&live(pvt(1000, true, Some(1.0)), now));
        assert_eq!(model.fixes.len(), 1);
        assert_eq!(model.fixes[0].point.lat_deg, 0.0, "the first one stays");
    }

    // (h) An update of another run, and every update while stopped, change nothing.
    #[test]
    fn an_update_of_another_run_or_after_stop_changes_nothing() {
        let now = Instant::now();
        let mut model = started();
        model.observe_fix(&live(pvt(1000, true, Some(0.0)), now));
        let pairs = model.on_update(update(2, vec![solved(1.0, north_point())], now));
        assert!(pairs.is_empty());
        assert!(model.newest().is_none());
        assert_eq!(model.counts(), EpochCounts::default());
        model.on_update(update(1, vec![solved(1.0, north_point())], now));
        assert_eq!(model.counts().with_solution, 1);
        model.stop();
        assert_eq!(model.run(), None);
        let pairs = model.on_update(update(1, vec![solved(2.0, north_point())], now));
        assert!(pairs.is_empty());
        assert!(model.newest().is_none());
        assert!(
            model
                .observe_fix(&live(pvt(2000, true, Some(0.0)), now))
                .is_empty()
        );
        assert!(model.fixes.is_empty(), "a stopped model keeps no fix");
        // A new start clears the data of the old run.
        model.start(SppRun::test(3));
        assert_eq!(model.counts(), EpochCounts::default());
        assert!(
            model
                .on_update(update(1, vec![solved(1.0, north_point())], now))
                .is_empty()
        );
        assert!(model.newest().is_none());
    }

    // (i) An epoch with an error is never paired and counts as "without".
    #[test]
    fn an_epoch_with_an_error_is_never_paired() {
        let now = Instant::now();
        let mut model = started();
        model.observe_fix(&live(pvt(1000, true, Some(0.0)), now));
        let pairs = model.on_update(update(
            1,
            vec![failed(1.0, Error::TooFewSatellites { used: 3 })],
            now,
        ));
        assert!(pairs.is_empty());
        assert_eq!(model.counts().without_solution, 1);
        assert_eq!(model.counts().paired, 0);
        assert!(model.newest().unwrap().result.is_err());
        assert!(model.open.is_empty(), "an error does not wait for a fix");
    }

    // ---- T9: grey -------------------------------------------------------------------

    // 3 s is not grey, 3 s + 1 ms is grey, as `is_stale`; `any_fresh` is the opposite
    // while there is an epoch.
    #[test]
    fn the_newest_epoch_turns_grey_after_the_stale_limit() {
        let base = Instant::now();
        let mut model = started();
        assert!(!model.is_grey(base), "no epoch: not grey");
        assert!(!model.any_fresh(base), "no epoch: nothing is fresh");
        model.on_update(update(1, vec![solved(1.0, north_point())], base));
        let at = |ms: u64| base + Duration::from_millis(ms);
        assert!(!model.is_grey(at(3000)));
        assert!(model.any_fresh(at(3000)));
        assert!(model.is_grey(at(3001)));
        assert!(!model.any_fresh(at(3001)));
    }

    // ---- T10: the bounds ------------------------------------------------------------

    // 100 fixes and 100 solutions without a pair leave 16 in each buffer.
    #[test]
    fn the_buffers_hold_at_most_sixteen_entries() {
        let now = Instant::now();
        let mut model = started();
        // Fixes at 0, 1, .. 99 s (the buffer keeps 84 to 99 s). The solutions below are at
        // 1000.5 s and later, far from every stored fix, so none pairs.
        for n in 0..100u32 {
            model.observe_fix(&live(pvt(n * 1000, true, Some(0.0)), now));
        }
        assert_eq!(model.fixes.len(), FIX_BUFFER);
        assert_eq!(model.fixes[0].itow_ms, (100 - 16) * 1000, "the oldest went");
        for n in 0..100u32 {
            let tow = f64::from(n) + 0.5 + 1000.0;
            model.on_update(update(1, vec![solved(tow, north_point())], now));
        }
        assert_eq!(model.open.len(), OPEN_BUFFER);
        assert_eq!(model.counts().paired, 0);
        assert_eq!(model.counts().with_solution, 100);
        assert_eq!(FIX_BUFFER, 16);
        assert_eq!(OPEN_BUFFER, 16);
    }

    // The gap is half of the shortest period, 25 ms.
    #[test]
    fn the_pair_gap_is_half_of_the_shortest_period() {
        assert_eq!(PAIR_GAP, Duration::from_micros(12_500));
    }

    // The options of the live SPP: the five systems of run 5 (`-sys G,R,E,J,C`, section 10
    // of `testdata/reference/commands.txt`; letters at `rnx2rtkp.c:145-149`), 15 deg, RAIM
    // off.
    #[test]
    fn the_options_are_the_systems_of_run_5_with_the_library_defaults() {
        let options = spp_options();
        let defaults = SppOptions::default();
        assert_eq!(
            options.systems,
            [
                System::Gps,
                System::Glonass,
                System::Galileo,
                System::Qzss,
                System::BeiDou
            ]
        );
        assert_eq!(options.elevation_mask, defaults.elevation_mask);
        assert!((options.elevation_mask.to_degrees() - 15.0).abs() < 1e-9);
        assert!(!options.raim);
    }

    /// The folder `testdata/<folder>` of the workspace.
    fn testdata(folder: &str) -> PathBuf {
        Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../testdata")
            .join(folder)
    }

    /// A copy of the store with the records of the listed systems only (the pattern of
    /// `changed_nav` in `crates/rtklib2-formats/tests/spp_multi_reference.rs`).
    fn store_of(nav: &Navigation, systems: &[System]) -> Navigation {
        let records = nav
            .ephemerides()
            .iter()
            .filter(|record| systems.contains(&record.satellite.system()))
            .cloned()
            .collect();
        let mut store = Navigation::new(records, nav.klobuchar().cloned());
        if systems.contains(&System::Glonass) {
            for record in nav.glonass_ephemerides() {
                store.insert_glonass(record.clone());
            }
        }
        store
    }

    /// The options of the live SPP with another list of systems.
    fn options_with(systems: &[System]) -> SppOptions {
        let mut options = spp_options();
        options.systems = systems.to_vec();
        options
    }

    /// One `Spp` over the epochs in order.
    fn run(
        options: SppOptions,
        epochs: &[ObsEpoch],
        nav: &Navigation,
    ) -> Vec<Result<Solution, Error>> {
        let mut spp = Spp::new(options);
        epochs.iter().map(|epoch| spp.solve(epoch, nav)).collect()
    }

    // A system without records does not block the others (RR-78). Public data: the
    // station STR1 (`testdata/rinex`). The expected result of the run with the five
    // systems of the GUI and a store of the subset S is the run with only the systems of
    // S: a satellite without a record has position 0 (`src/ephemeris.c:792-794`) and no
    // broadcast clock (`:818-821`), `rescode` skips it (`src/pntpos.c:310`, `geodist`
    // gives -1 at `src/rtkcmn.c:3604`), and an empty clock group only gets a constraint
    // row (`src/pntpos.c:361-367`). A system that is not listed is not read
    // (`src/rtkcmn.c:540`). For S2 that run is the one that
    // `four_systems_without_gps_agree_with_the_c_program` checks against the C output
    // `testdata/reference/spp_nogps_str1.pos`.
    #[test]
    fn a_system_without_ephemerides_does_not_block_the_others() {
        let epochs =
            read_obs_file(testdata("rinex").join("STR100AUS_R_20263000000_01H_30S_MO.rnx"))
                .expect("stored observation file")
                .epochs;
        let nav = read_nav_file(testdata("rinex").join("STR100AUS_R_20263000000_01D_MN.rnx"))
            .expect("stored navigation file");
        assert!(!epochs.is_empty(), "AS6A: the epochs are empty");
        let subsets: [(&str, &[System]); 2] = [
            ("S1 [Gps]", &[System::Gps]),
            (
                "S2 [Glonass, Galileo, Qzss, BeiDou]",
                &[
                    System::Glonass,
                    System::Galileo,
                    System::Qzss,
                    System::BeiDou,
                ],
            ),
        ];
        for (name, subset) in subsets {
            let store = store_of(&nav, subset);
            assert!(
                !store.ephemerides().is_empty() || !store.glonass_ephemerides().is_empty(),
                "AS6A {name}: the store has no record"
            );
            let listed = spp_options().systems;
            assert!(
                epochs
                    .iter()
                    .any(|epoch| epoch.satellites.iter().any(|obs| {
                        let system = obs.satellite.system();
                        listed.contains(&system) && !subset.contains(&system)
                    })),
                "AS6A {name}: no satellite without a record in the epochs"
            );
            let a = run(spp_options(), &epochs, &store);
            let b = run(options_with(subset), &epochs, &store);
            let c = run(options_with(subset), &epochs, &nav);
            assert_eq!(a.len(), epochs.len(), "AS6B {name}: length of a");
            assert_eq!(b.len(), epochs.len(), "AS6B {name}: length of b");
            assert_eq!(c.len(), epochs.len(), "AS6B {name}: length of c");
            for k in 0..epochs.len() {
                assert_eq!(a[k], b[k], "AS6B {name} k={k}: five systems against subset");
                assert_eq!(
                    b[k], c[k],
                    "AS6C {name} k={k}: subset store against full store"
                );
            }
            let solutions: Vec<&Solution> = a.iter().filter_map(|r| r.as_ref().ok()).collect();
            assert!(
                !solutions.is_empty(),
                "AS6D {name}: no epoch has a solution"
            );
            for (k, solution) in a.iter().enumerate() {
                if let Ok(solution) = solution {
                    // S1 has no other system; S2 has at least one.
                    assert_eq!(
                        solution.time_offsets.is_empty(),
                        subset == [System::Gps],
                        "AS6E {name} k={k}: the other systems of the solution"
                    );
                }
            }
        }
    }
}
