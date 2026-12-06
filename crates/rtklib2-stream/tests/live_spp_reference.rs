//! Checks of the live SPP session (`rtklib2_stream::session`, task RR-33).
//!
//! `start_position_does_not_change_the_result` (rule C8) runs on public data. The two
//! tests that start with `local_` read the local receiver log (Q3). They are ignored and
//! run only with `--ignored` and the variable `RTKLIB2_LOCAL_TESTDATA`.
//!
//! The local tests stay silent about data. A failing test writes only the location of the
//! failed check (see `quiet_panics`), so no value of the local files reaches the output.
//! They compare with `assert!` and a fixed text that starts with a rule id, and each cause
//! has a line of its own. No type of this file derives `Debug`.
//!
//! The oracle is the chain of the tests of `rtklib2-formats`: `decode_ubx_log`, the store
//! `Navigation::new` of the Kepler records (`NavEvent::Ephemeris`) of the log with the last
//! Klobuchar values and `Navigation::insert_glonass` of the GLONASS records, and `run_spp`
//! with the same options. The oracle is not the `.pos` file of `rnx2rtkp`: the
//! 2.11 files round their values. The link to the C program is the test `local_spp` of
//! `tests/ubx_reference.rs` of `rtklib2-formats`.

#[path = "../../rtklib2-formats/tests/common/mod.rs"]
mod common;
#[path = "../../rtklib2-formats/tests/convbin/mod.rs"]
mod convbin;
#[path = "../../rtklib2-formats/tests/local_record/mod.rs"]
mod local_record;

use convbin::{UbxLog, decode_ubx_log, run_spp};
use local_record::{ZEDF9P_20261205, local_file, quiet_panics, ubx_log_relative};
use rtklib2_core::Error;
use rtklib2_core::ephemeris::Navigation;
use rtklib2_core::obs::ObsEpoch;
use rtklib2_core::sat::System;
use rtklib2_core::spp::{Solution, Spp, SppOptions};
use rtklib2_core::time::Time;
use rtklib2_formats::navmsg::NavEvent;
use rtklib2_formats::rinex::{read_nav_file, read_obs_file};
use rtklib2_formats::ubx::FrameReader;
use rtklib2_stream::session::{SessionEvent, SessionStats, UbxSppSession};

/// The bound of a coordinate of two positions of the same epoch, in m (a start value,
/// `untested`; one constant for the rules C8 and L5). The two runs differ only in the
/// start position of the iteration. The last step of the iteration is below 1e-4 m
/// (`CONVERGENCE_LIMIT` of `spp.rs`). The step after it would be smaller by about the
/// ratio of the residuals to the distance of a satellite, which is far below 0.01. Each
/// iteration also takes the elevation mask, the weights, the troposphere and the
/// ionosphere at the current position (about 1e-4 of the troposphere delay per m of
/// height), and these changes with the position set the size of the next step too, but
/// they stay far below 0.01. So two runs that end near the same point differ by much less
/// than 1e-6 m, plus the rounding of a coordinate of 6.4e6 m in f64 (about 1e-9 m). This is
/// a sketch, not a proof. The rule C8 checks two starts only: (0, 0, 0) and the converged
/// position of the epoch before, on public data.
const LIVE_POSITION_BOUND: f64 = 1e-6;

/// The piece sizes of the epic RR-13 for the byte stream: 1, 7, 10 * 10 and 1 << 12 bytes.
const PIECE_SIZES: [usize; 4] = [1, 7, 10 * 10, 1 << 12];

/// The two results of one epoch must agree: both `Ok` or both `Err`; two errors of the
/// same variant; two solutions with the same status, the same number of satellites and
/// each ECEF coordinate within `LIVE_POSITION_BOUND`. It is not `#[track_caller]` on
/// purpose: the line of each assert names its cause.
fn same_result(live: &Result<Solution, Error>, expected: &Result<Solution, Error>) {
    assert!(
        live.is_ok() == expected.is_ok(),
        "L5A one result is Ok and the other is Err"
    );
    if let (Err(live), Err(expected)) = (live, expected) {
        assert!(
            core::mem::discriminant(live) == core::mem::discriminant(expected),
            "L5B the errors have different variants"
        );
    }
    if let (Ok(live), Ok(expected)) = (live, expected) {
        assert!(live.status == expected.status, "L5C the statuses differ");
        assert!(
            live.satellites == expected.satellites,
            "L5D the numbers of satellites differ"
        );
        assert!(
            live.position
                .iter()
                .zip(expected.position.iter())
                .all(|(a, b)| (a - b).abs() <= LIVE_POSITION_BOUND),
            "L5E a coordinate is outside the bound"
        );
    }
}

/// C8 (public data): the start position of `Spp` does not change the result beyond
/// `LIVE_POSITION_BOUND`. For each epoch k of 1 or more of the stored observation file,
/// with the full stored navigation file: a new `Spp` that solves only epoch k, and a new
/// `Spp` that solves epoch k-1 and then epoch k, agree (`same_result`). This is the basis
/// of L5: the session starts each epoch where the last epoch ended, the oracle run starts
/// them in another way. Only a pair where both epochs give `Ok` counts, because after an
/// epoch with an error the second `Spp` still starts at (0, 0, 0). The test proves the
/// agreement within the bound for these files, not for every input.
#[test]
fn start_position_does_not_change_the_result() {
    let epochs = read_obs_file(common::testdata("rinex/07590920.05o"))
        .expect("stored observation file")
        .epochs;
    let nav =
        read_nav_file(common::testdata("rinex/07590920.05n")).expect("stored navigation file");
    assert!(epochs.len() >= 2, "C8 the stored file has two epochs");
    let mut pairs_ok = 0;
    for pair in epochs.windows(2) {
        let alone = Spp::new(SppOptions::default()).solve(&pair[1], &nav);
        let mut after_previous = Spp::new(SppOptions::default());
        let previous = after_previous.solve(&pair[0], &nav);
        let chained = after_previous.solve(&pair[1], &nav);
        same_result(&alone, &chained);
        if previous.is_ok() && alone.is_ok() {
            pairs_ok += 1;
        }
    }
    assert!(
        pairs_ok >= 1,
        "C8 at least one pair where both epochs give Ok"
    );
}

/// What the local tests need, read once (premises L0).
struct LocalLog {
    bytes: Vec<u8>,
    log: UbxLog,
    /// The store of the oracle: the Kepler records and the GLONASS records of the log, the
    /// last Klobuchar values.
    full: Navigation,
    options: SppOptions,
}

/// Reads the log and runs the oracle (rule L0, and the set-up causes).
fn read_local_log() -> LocalLog {
    quiet_panics();
    let folder = common::local_testdata_dir();
    let log_file = local_file(&folder, &ubx_log_relative(ZEDF9P_20261205));
    let bytes = std::fs::read(log_file);
    assert!(bytes.is_ok(), "K-LOG the log can be read");
    let bytes = bytes.unwrap_or_default();
    let log = decode_ubx_log(&bytes);
    assert!(!log.epochs.is_empty(), "L0A the oracle gives an epoch");
    assert!(
        log.nav.iter().any(
            |event| matches!(event, NavEvent::Ephemeris(eph) if eph.satellite.system() == System::Gps)
        ),
        "L0B the oracle gives a GPS ephemeris event"
    );
    assert!(
        log.nav
            .iter()
            .any(|event| matches!(event, NavEvent::Klobuchar(_))),
        "L0C the oracle gives a Klobuchar event"
    );
    let records = log
        .nav
        .iter()
        .filter_map(|event| match event {
            NavEvent::Ephemeris(eph) => Some(eph.clone()),
            _ => None,
        })
        .collect();
    let mut full = Navigation::new(records, log.last_klobuchar().copied());
    for glonass in log.glonass_ephemerides() {
        full.insert_glonass(glonass.clone());
    }
    LocalLog {
        bytes,
        log,
        full,
        options: convbin::gps_options(),
    }
}

/// The result of one run of a session over the log.
struct LiveRun {
    events: Vec<SessionEvent>,
    navigation: Navigation,
    stats: SessionStats,
    /// For each `Epoch` event, in order: whether the store of the session gives the same
    /// inputs as the full store (see `is_complete`).
    complete: Vec<bool>,
    /// The frames that the reader cut.
    frames: u64,
}

/// An epoch is complete when, for each satellite of the epoch of the oracle whose system
/// is in the options, the session and the full store select the same record at the epoch
/// time and hold the same first record of the satellite (that one gives the group delay),
/// and both hold the same Klobuchar values. An epoch that the oracle does not have is not
/// complete (the rule L1A fails then).
fn is_complete(
    epoch: Option<&ObsEpoch>,
    time: Time,
    live: &Navigation,
    full: &Navigation,
    options: &SppOptions,
) -> bool {
    let Some(epoch) = epoch else {
        return false;
    };
    live.klobuchar() == full.klobuchar()
        && epoch
            .satellites
            .iter()
            .filter(|obs| options.systems.contains(&obs.satellite.system()))
            .all(|obs| {
                let satellite = obs.satellite;
                let first = |nav: &Navigation| {
                    nav.ephemerides()
                        .iter()
                        .find(|eph| eph.satellite == satellite)
                        .cloned()
                };
                live.select(satellite, time) == full.select(satellite, time)
                    && first(live) == first(full)
            })
}

/// Cuts the log into frames with one `FrameReader` and gives each frame to
/// `push_frame` of one session.
fn run_frames(local: &LocalLog) -> LiveRun {
    let mut reader = FrameReader::new();
    reader.push(&local.bytes);
    let mut session = UbxSppSession::new(local.options.clone());
    let mut events = Vec::new();
    let mut complete = Vec::new();
    let mut frames = 0;
    while let Some(frame) = reader.next_frame() {
        frames += 1;
        let before = events.len();
        session.push_frame(&frame, &mut events);
        for event in &events[before..] {
            if let SessionEvent::Epoch { time, .. } = event {
                let epoch = local.log.epochs.get(complete.len());
                complete.push(is_complete(
                    epoch,
                    *time,
                    session.navigation(),
                    &local.full,
                    &local.options,
                ));
            }
        }
    }
    LiveRun {
        events,
        navigation: session.navigation().clone(),
        stats: session.stats(),
        complete,
        frames,
    }
}

/// The `Epoch` events of a run, as (time, result).
fn epoch_events(events: &[SessionEvent]) -> Vec<(Time, &Result<Solution, Error>)> {
    events
        .iter()
        .filter_map(|event| match event {
            SessionEvent::Epoch { time, result } => Some((*time, result)),
            _ => None,
        })
        .collect()
}

/// Rules L0 to L5: the session, run frame by frame over the local log, against the oracle.
///
/// * L1 the `Epoch` events come in the order and with the times of the epochs of the
///   oracle;
/// * L2 after the log the Kepler records (`ephemerides()`), the GLONASS records
///   (`glonass_ephemerides()`) and the Klobuchar values of the store equal those of the
///   full store, and the numbers of `Ephemeris` and `Klobuchar` events equal those of the
///   oracle (L2C counts the `Ephemeris` events of the session, Kepler and GLONASS, against
///   the events of the log that are not Klobuchar events);
/// * L3 no waiting message was dropped (the log is within `EARLY_SUBFRAME_LIMIT`);
/// * L4 the log has a complete epoch, and one where both runs give `Ok`;
/// * L5 for each complete epoch the session and `run_spp` over the full store agree
///   (`same_result`, within `LIVE_POSITION_BOUND`).
///
/// The test does not prove that an incomplete epoch is right, and a pass says only
/// "within the bound".
#[test]
#[ignore = "local data (Q3)"]
fn local_live_spp() {
    let local = read_local_log();
    let run = run_frames(&local);
    let epochs = epoch_events(&run.events);

    // L1
    assert!(
        epochs.len() == local.log.epochs.len(),
        "L1A the number of epochs differs from the oracle"
    );
    assert!(
        epochs
            .iter()
            .zip(local.log.epochs.iter())
            .all(|((time, _), epoch)| *time == epoch.time),
        "L1B an epoch time differs from the oracle"
    );

    // L2
    assert!(
        run.navigation.ephemerides() == local.full.ephemerides(),
        "L2A the records of the store differ from the oracle"
    );
    assert!(
        run.navigation.klobuchar() == local.full.klobuchar(),
        "L2B the Klobuchar values differ from the oracle"
    );
    assert!(
        run.navigation.glonass_ephemerides() == local.full.glonass_ephemerides(),
        "L2E the GLONASS records of the store differ from the oracle"
    );
    let oracle_ephemeris = local
        .log
        .nav
        .iter()
        .filter(|event| !matches!(event, NavEvent::Klobuchar(_)))
        .count();
    let live_ephemeris = run
        .events
        .iter()
        .filter(|event| matches!(event, SessionEvent::Ephemeris { .. }))
        .count();
    assert!(
        live_ephemeris == oracle_ephemeris,
        "L2C the number of Ephemeris events differs from the oracle"
    );
    let oracle_klobuchar = local
        .log
        .nav
        .iter()
        .filter(|event| matches!(event, NavEvent::Klobuchar(_)))
        .count();
    let live_klobuchar = run
        .events
        .iter()
        .filter(|event| matches!(event, SessionEvent::Klobuchar))
        .count();
    assert!(
        live_klobuchar == oracle_klobuchar,
        "L2D the number of Klobuchar events differs from the oracle"
    );

    // L3
    assert!(
        run.stats.dropped_subframes == 0,
        "L3 a waiting message was dropped"
    );

    // L4 and L5
    let expected = run_spp(local.options.clone(), &local.log.epochs, &local.full);
    assert!(
        run.complete.len() == epochs.len() && expected.len() == epochs.len(),
        "L5F the lists of epochs have different lengths"
    );
    assert!(
        run.complete.iter().any(|complete| *complete),
        "L4A the log has no complete epoch"
    );
    let both_ok = run
        .complete
        .iter()
        .zip(epochs.iter().zip(expected.iter()))
        .filter(|(complete, ((_, live), expected))| **complete && live.is_ok() && expected.is_ok())
        .count();
    assert!(both_ok >= 1, "L4B no complete epoch gives Ok in both runs");
    for (complete, ((_, live), expected)) in
        run.complete.iter().zip(epochs.iter().zip(expected.iter()))
    {
        if *complete {
            same_result(live, expected);
        }
    }
}

/// Rule L6: the byte stream pushed with `push_bytes` in pieces of the sizes of
/// `PIECE_SIZES` gives the events of the frame run, the same store, and a reader that
/// cut the same number of frames.
#[test]
#[ignore = "local data (Q3)"]
fn local_live_chunks() {
    let local = read_local_log();
    let run = run_frames(&local);
    for size in PIECE_SIZES {
        let mut session = UbxSppSession::new(local.options.clone());
        let mut events = Vec::new();
        for piece in local.bytes.chunks(size) {
            session.push_bytes(piece, &mut events);
        }
        assert!(events == run.events, "L6A the events depend on the pieces");
        assert!(
            session.navigation().ephemerides() == run.navigation.ephemerides(),
            "L6B the store depends on the pieces"
        );
        assert!(
            session.stats().reader.frames == run.frames,
            "L6C the number of frames depends on the pieces"
        );
    }
}
