// Derived from RTKLIB-EX (commit 62d4677), Copyright (c) 2007-2020, T. Takasu. BSD 2-Clause license, see LICENSE.

//! A live SPP session for the byte stream of a u-blox receiver.
//!
//! [`UbxSppSession`] takes the bytes (or the frames) of a receiver as they come. For each
//! UBX-RXM-RAWX epoch it gives the result of the SPP engine ([`Spp`]) with the navigation
//! data that came before: a [`Solution`], or the typed reason why there is none. The
//! session does no input or output itself: the caller reads a port and pushes the bytes.
//!
//! It joins the owners `FrameReader`, `RawxDecoder`, `SfrbxDecoder`, [`Navigation`] and
//! [`Spp`] and adds no decoding or positioning logic.
//!
//! # Events
//!
//! Each push appends [`SessionEvent`] values to a list of the caller, in the order of the
//! frames. The navigation events of a frame come before the epoch event that uses them.
//!
//! # Routing
//!
//! * RAWX: a payload that does not decode counts in [`SessionStats::bad_messages`]. A
//!   message that gives no epoch (week 0, a time that is not valid) counts in
//!   [`SessionStats::rawx_without_epoch`]. An epoch is solved at once; the result goes
//!   into [`SessionEvent::Epoch`] unchanged, also an error. Before the solve, the
//!   satellites of the epoch are sorted by [`Satellite`] (the order of the C satellite
//!   numbers), as C `update_obs` does (`sortobs`, `src/rtksvr.c:175`; the order is that of
//!   `cmpobs`, `src/rtkcmn.c:3097-3104`). C `sortobs` also removes a satellite that
//!   comes twice (`src/rtkcmn.c:3121-3127`); the decoder never gives one. One [`Spp`]
//!   lives as long as the session, so it starts each epoch at the last converged position.
//! * SFRBX: a payload that does not decode counts in `bad_messages`. Before the first
//!   epoch the message waits (at most [`EARLY_SUBFRAME_LIMIT`] messages; when the queue is
//!   full the oldest message is dropped and [`SessionStats::dropped_subframes`] counts
//!   it). The waiting messages are decoded, in order, with the time of the first epoch.
//!   Later messages are decoded with the time of the last epoch. A decoder error counts in
//!   `bad_messages`.
//! * Every other frame is ignored.
//! * A navigation result of a kind that this version does not know is ignored.
//!
//! The store keeps every record that it receives, except a duplicate of a held record
//! (the rule of [`Navigation::insert`]), and removes no record to save memory: the group
//! delay comes from the first record of a satellite that the store holds, so a removal
//! would change a result. The store keeps every system, also when the options use GPS only.
//!
//! The rules of the routing are those of the test oracle `decode_ubx_log` of the tests of
//! `rtklib2-formats` (the input loop of the C program `convbin`), except the limit of the
//! waiting queue and the sort of the satellites before the solve.
//!
//! # C and the known differences
//!
//! C: the real-time server `rtksvrthread` (`src/rtksvr.c:641`) calls `decoderaw`
//! (`src/rtksvr.c:394`), which calls `input_raw` for each byte (`src/rtksvr.c:429`). For
//! each rover epoch it copies at most `MAXOBS*2` observations (`src/rtksvr.c:715`) and
//! calls `rtkpos` (`src/rtksvr.c:727`). It writes a solution only when the status is not
//! `SOLQ_NONE` (`src/rtksvr.c:730-738`). The store of the server keeps a current and a
//! previous record of each satellite (`update_eph`, `src/rtksvr.c:188-199`) and copies
//! the ionosphere parameters at each message (`update_ionutc`, `src/rtksvr.c:251`).
//! `update_obs` sorts the observations of each epoch by satellite (`sortobs`,
//! `src/rtksvr.c:175`). RAWX with week 0 gives no epoch (`src/rcv/ublox.c:403-406`); SFRBX
//! goes to the decoder of its system (`src/rcv/ublox.c:1200-1217`).
//!
//! Known differences from C `rtksvr`:
//!
//! * LD1 The GPS week of a subframe comes from the receiver time. C gets it from the
//!   computer clock (`adjgpsweek`, `src/rtkcmn.c:2029-2034`).
//! * LD2 SFRBX messages before the first RAWX epoch wait (at most
//!   [`EARLY_SUBFRAME_LIMIT`]) and are decoded with the time of the first epoch. C decodes
//!   them at once, with the clock.
//! * LD3 The store keeps every record, except a duplicate of a held record. C keeps a
//!   current and a previous record of each satellite (`src/rtksvr.c:188-199`). So
//!   `select` can find an older record that C has dropped.
//! * LD4 The group delay is the one of the first record received. C takes the one of the
//!   current record (`gettgd`, `src/pntpos.c:89-92`). For GLONASS it is the same: C
//!   takes `dtaun` of the current record of the slot (`gettgd`, `src/pntpos.c:82-86`, on
//!   the store of the server, which `update_eph` fills, `src/rtksvr.c:205-220`).
//! * LD5 There is no limit of `MAXOBS*2` observations (`src/rtksvr.c:715`).
//! * LD6 There is an event for every epoch, also without a solution. C writes a solution
//!   only when the status is not `SOLQ_NONE` (`src/rtksvr.c:730-738`), and a null
//!   solution at most once a second when there is none (`src/rtksvr.c:744-748`).
//! * LD7 The session does not set the computer clock (`timeset`, `src/rtksvr.c:733-734`).
//! * LD8 (removed by RR-35) The session sorts the satellites as C does.
//! * LD9 An epoch uses only the navigation data of the frames before it. C decodes all
//!   bytes of one read first and then solves the epochs of that read
//!   (`src/rtksvr.c:697`, `713-727`), so it also uses navigation data that came after
//!   the epoch in the same read.
//! * LD10 The engine gets `code_selection` `None`, so each satellite uses its best code of
//!   index 0 that has a pseudorange. C uses the code in slot 0 (`src/pntpos.c:118`). That
//!   is E1C with `-MULTICODE` (`src/rcv/ublox.c:192`, `:292`), and E1B or E1C, the later
//!   one, without it (`src/rcv/ublox.c:245-246`). So a Galileo satellite with E1B and no
//!   E1C is used here and not by C with `-MULTICODE`.
//!
//! Same as C `rtksvr`, different from `rnx2rtkp`: the inputs are not rounded.
//!
//! An epoch that is earlier than the one before (a receiver reset) is solved as it comes,
//! as C does (`src/rtksvr.c:715-727` has no time check).
//!
//! # Example
//!
//! ```
//! use rtklib2_core::spp::SppOptions;
//! use rtklib2_stream::session::UbxSppSession;
//!
//! let mut session = UbxSppSession::new(SppOptions::default());
//! let mut events = Vec::new();
//! session.push_bytes(&[], &mut events);
//! assert!(events.is_empty());
//! ```

use std::collections::VecDeque;

use rtklib2_core::Error;
use rtklib2_core::ephemeris::Navigation;
use rtklib2_core::obs::ObsEpoch;
use rtklib2_core::sat::Satellite;
use rtklib2_core::spp::{Solution, Spp, SppOptions};
use rtklib2_core::time::Time;
use rtklib2_formats::navmsg::NavEvent;
use rtklib2_formats::ubx::rawx::{Rawx, RawxDecoder};
use rtklib2_formats::ubx::sfrbx::{Sfrbx, SfrbxDecoder};
use rtklib2_formats::ubx::{Frame, FrameReader, ReaderStats};

/// The most SFRBX messages that wait for the first epoch (rule D5 of the task RR-33). When
/// the queue is full the oldest message is dropped. A start value that is not tested on a
/// receiver: a receiver that sends SFRBX and no RAWX must not make the memory grow
/// without end.
pub const EARLY_SUBFRAME_LIMIT: usize = 1 << 8;

/// One result of the session. See the module documentation for the order.
#[non_exhaustive]
#[derive(Clone, Debug, PartialEq)]
#[allow(
    clippy::large_enum_variant,
    reason = "an event is moved once to the caller; a Box would add one allocation per epoch"
)]
pub enum SessionEvent {
    /// The navigation decoder gave a new ephemeris record of this satellite. The store
    /// adds it with the rule of [`Navigation::insert`] (GLONASS:
    /// [`Navigation::insert_glonass`]): a duplicate of a held record is not added.
    Ephemeris {
        /// The satellite of the record.
        satellite: Satellite,
    },
    /// New Klobuchar values replaced the old ones.
    Klobuchar,
    /// One RAWX epoch: its time and the result of [`Spp::solve`].
    Epoch {
        /// The time of the epoch (the receiver time of the RAWX message).
        time: Time,
        /// The solution, or the reason why the epoch gives none.
        result: Result<Solution, Error>,
    },
}

/// Counters of a [`UbxSppSession`].
#[non_exhaustive]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SessionStats {
    /// Counters of the reader of `push_bytes` (zero when only `push_frame` is used).
    pub reader: ReaderStats,
    /// RAWX or SFRBX messages whose payload does not decode, and SFRBX messages that the
    /// navigation decoder rejects.
    pub bad_messages: u64,
    /// RAWX messages that give no epoch (week 0, a time that is not valid).
    pub rawx_without_epoch: u64,
    /// SFRBX messages before the first epoch that were dropped (the queue was full).
    pub dropped_subframes: u64,
}

/// The live SPP session of a u-blox receiver. See the module documentation.
#[derive(Debug)]
pub struct UbxSppSession {
    reader: FrameReader,
    rawx: RawxDecoder,
    sfrbx: SfrbxDecoder,
    navigation: Navigation,
    spp: Spp,
    /// The time of the last epoch; `None` until the first epoch.
    last_time: Option<Time>,
    /// The SFRBX messages that wait for the first epoch.
    waiting: VecDeque<Sfrbx>,
    stats: SessionStats,
}

impl UbxSppSession {
    /// A session with an empty store. `options` go to the one [`Spp`] of the session.
    pub fn new(options: SppOptions) -> UbxSppSession {
        UbxSppSession {
            reader: FrameReader::new(),
            rawx: RawxDecoder::new(),
            sfrbx: SfrbxDecoder::new(),
            navigation: Navigation::new(Vec::new(), None),
            spp: Spp::new(options),
            last_time: None,
            waiting: VecDeque::new(),
            stats: SessionStats::default(),
        }
    }

    /// Appends the events of the frames that are complete now to `out`; `out` is not
    /// cleared. The result does not depend on how the stream is split into pieces.
    pub fn push_bytes(&mut self, bytes: &[u8], out: &mut Vec<SessionEvent>) {
        self.reader.push(bytes);
        while let Some(frame) = self.reader.next_frame() {
            self.push_frame(&frame, out);
        }
    }

    /// Appends the events of one frame to `out`. For a caller that cuts the frames itself.
    /// This is the one place of the routing; `push_bytes` calls it.
    pub fn push_frame(&mut self, frame: &Frame, out: &mut Vec<SessionEvent>) {
        if let Some(decoded) = frame.decode::<Rawx>() {
            match decoded {
                Err(_) => self.stats.bad_messages += 1,
                Ok(rawx) => match self.rawx.decode(&rawx) {
                    None => self.stats.rawx_without_epoch += 1,
                    Some(epoch) => self.take_epoch(epoch, out),
                },
            }
        } else if let Some(decoded) = frame.decode::<Sfrbx>() {
            match decoded {
                Err(_) => self.stats.bad_messages += 1,
                Ok(sfrbx) => match self.last_time {
                    Some(time) => self.decode_sfrbx(&sfrbx, time, out),
                    None => self.wait(sfrbx),
                },
            }
        }
    }

    /// The navigation data received so far.
    pub fn navigation(&self) -> &Navigation {
        &self.navigation
    }

    /// The counters of the session.
    pub fn stats(&self) -> SessionStats {
        SessionStats {
            reader: self.reader.stats(),
            ..self.stats
        }
    }

    /// Puts an SFRBX message in the waiting queue; the oldest message goes when it is full.
    fn wait(&mut self, sfrbx: Sfrbx) {
        if self.waiting.len() >= EARLY_SUBFRAME_LIMIT {
            self.waiting.pop_front();
            self.stats.dropped_subframes += 1;
        }
        self.waiting.push_back(sfrbx);
    }

    /// An epoch from the RAWX decoder: at the first one, the waiting messages are decoded
    /// with its time; then the epoch is solved.
    fn take_epoch(&mut self, epoch: ObsEpoch, out: &mut Vec<SessionEvent>) {
        if self.last_time.is_none() {
            let waiting = std::mem::take(&mut self.waiting);
            for sfrbx in &waiting {
                self.decode_sfrbx(sfrbx, epoch.time, out);
            }
        }
        self.last_time = Some(epoch.time);
        self.solve_epoch(epoch, out);
    }

    /// Decodes one SFRBX message with `time` and applies the result.
    fn decode_sfrbx(&mut self, sfrbx: &Sfrbx, time: Time, out: &mut Vec<SessionEvent>) {
        match self.sfrbx.decode(sfrbx, time) {
            Ok(Some(event)) => self.apply_nav_event(event, out),
            Ok(None) => {}
            Err(_) => self.stats.bad_messages += 1,
        }
    }

    /// Puts the result of a navigation decoder into the store (the one `match` on
    /// [`NavEvent`] of the library outside the decoders).
    fn apply_nav_event(&mut self, event: NavEvent, out: &mut Vec<SessionEvent>) {
        match event {
            NavEvent::Ephemeris(ephemeris) => {
                let satellite = ephemeris.satellite;
                self.navigation.insert(ephemeris);
                out.push(SessionEvent::Ephemeris { satellite });
            }
            NavEvent::Klobuchar(klobuchar) => {
                self.navigation
                    .merge(Navigation::new(Vec::new(), Some(klobuchar)));
                out.push(SessionEvent::Klobuchar);
            }
            NavEvent::GlonassEphemeris(ephemeris) => {
                let satellite = ephemeris.satellite;
                self.navigation.insert_glonass(ephemeris);
                out.push(SessionEvent::Ephemeris { satellite });
            }
            // `NavEvent` is `#[non_exhaustive]` and lives in another crate, so the match
            // needs this arm. A variant that a later task adds is ignored until that task
            // adds its own arm.
            _ => {}
        }
    }

    /// Solves one epoch with the store and appends the event.
    fn solve_epoch(&mut self, mut epoch: ObsEpoch, out: &mut Vec<SessionEvent>) {
        sort_satellites(&mut epoch);
        let result = self.spp.solve(&epoch, &self.navigation);
        out.push(SessionEvent::Epoch {
            time: epoch.time,
            result,
        });
    }
}

/// Sorts the satellites of an epoch by [`Satellite`], the order of the C satellite numbers
/// (`satno`, `src/rtkcmn.c:398-430`), which `cmpobs` uses (`src/rtkcmn.c:3097-3104`). The
/// satellites of a decoder epoch are unique, so an unstable sort gives one order.
fn sort_satellites(epoch: &mut ObsEpoch) {
    epoch.satellites.sort_unstable_by_key(|obs| obs.satellite);
}

#[cfg(test)]
mod tests {
    use std::path::PathBuf;

    use rtklib2_core::ephemeris::Ephemeris;
    use rtklib2_core::obs::{SatObs, SignalObs};
    use rtklib2_core::sat::System;
    use rtklib2_core::signal::Code;
    use rtklib2_formats::rinex::{read_nav_file, read_obs_file};
    use rtklib2_formats::ubx::Message;

    use super::*;

    // The made-up frames use the public `Frame::new`. Sources of the payloads: the
    // layout of UBX-RXM-RAWX is 3.17.6 and the one of UBX-RXM-SFRBX is 3.17.9.1 of
    // UBX-22008968 R01. The rules of the routing are the module documentation.

    /// Size of the RAWX header: rcvTow (8), week (2), leapS (1), numMeas (1), recStat
    /// (1), version (1), reserved (2) (3.17.6).
    const RAWX_HEADER_LEN: usize = 16;
    /// Byte offset of `week` in the RAWX payload (3.17.6).
    const RAWX_WEEK_AT: usize = 8;
    /// Size of the SFRBX header before the words (3.17.9.1).
    const SFRBX_HEADER_LEN: usize = 8;
    /// Byte offset of `numWords` in the SFRBX payload (3.17.9.1).
    const SFRBX_NUM_WORDS_AT: usize = 4;
    /// `gnssId` of GPS (UBX-22008968 R01, section 1.5.4).
    const GNSS_GPS: u8 = 0;
    /// GPS words of one subframe (10 words, `src/rcv/ublox.c:897-900`).
    const SUBFRAME_WORDS: usize = 10;
    /// A GPS week of the made-up RAWX messages.
    const TEST_WEEK: u16 = 1 << 10;
    /// A time of week of the made-up RAWX messages (s).
    const TEST_TOW: f64 = 1e3;
    /// A class that is not RXM, for a frame that the session must ignore.
    const OTHER_CLASS: u8 = 0x01;
    /// The piece sizes of the epic: 1, 7, 10 * 10 and 1 << 12 bytes.
    const PIECE_SIZES: [usize; 4] = [1, 7, 10 * 10, 1 << 12];

    fn rawx_frame(week: u16, tow: f64) -> Frame {
        let mut payload = vec![0u8; RAWX_HEADER_LEN];
        payload[..RAWX_WEEK_AT].copy_from_slice(&tow.to_le_bytes());
        payload[RAWX_WEEK_AT..RAWX_WEEK_AT + 2].copy_from_slice(&week.to_le_bytes());
        Frame::new(Rawx::CLASS, Rawx::ID, payload).unwrap()
    }

    fn rawx_frame_bad_length() -> Frame {
        Frame::new(Rawx::CLASS, Rawx::ID, vec![0u8; 4]).unwrap()
    }

    fn sfrbx_frame(words: usize) -> Frame {
        let mut payload = vec![0u8; SFRBX_HEADER_LEN + 4 * words];
        payload[0] = GNSS_GPS;
        payload[1] = 1;
        payload[SFRBX_NUM_WORDS_AT] = u8::try_from(words).unwrap();
        Frame::new(Sfrbx::CLASS, Sfrbx::ID, payload).unwrap()
    }

    fn other_frame() -> Frame {
        Frame::new(OTHER_CLASS, 0, vec![0u8; 4]).unwrap()
    }

    fn t1() -> Time {
        Time::from_gps_week(i32::from(TEST_WEEK), TEST_TOW).unwrap()
    }

    fn epoch_event(time: Time) -> SessionEvent {
        SessionEvent::Epoch {
            time,
            result: Err(Error::NoObservations),
        }
    }

    fn testdata(name: &str) -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("..")
            .join("..")
            .join("testdata")
            .join("rinex")
            .join(name)
    }

    /// The frames of C3, in the order of the record, and the bytes that start them.
    fn c3_frames() -> Vec<Frame> {
        vec![
            sfrbx_frame(SUBFRAME_WORDS - 1),
            sfrbx_frame(SUBFRAME_WORDS),
            rawx_frame(0, TEST_TOW),
            rawx_frame(TEST_WEEK, TEST_TOW),
            rawx_frame_bad_length(),
            sfrbx_frame(SUBFRAME_WORDS - 1),
            other_frame(),
            rawx_frame(TEST_WEEK, TEST_TOW + 1.0),
        ]
    }

    /// Three bytes that are no frame (no 0xb5), then the frames of C3.
    fn c3_bytes() -> Vec<u8> {
        let mut bytes = vec![1u8, 2, 3];
        for frame in c3_frames() {
            bytes.extend_from_slice(&frame.to_bytes());
        }
        bytes
    }

    fn c3_events() -> Vec<SessionEvent> {
        vec![epoch_event(t1()), epoch_event(t1() + 1.0)]
    }

    /// C1 and C2: the epochs follow the store, and the store holds the records given.
    /// Expected values: a second loop with a new `Spp` and `Navigation::new` of the records
    /// given before each epoch (rule of `Navigation::insert`, doc of `ephemeris.rs`: a chain
    /// of `insert` calls gives the list of `new`), on the public files `07590920.05o` and
    /// `07590920.05n`.
    #[test]
    fn c1_c2_epochs_and_store_follow_the_records() {
        let obs = read_obs_file(testdata("07590920.05o")).unwrap();
        let nav = read_nav_file(testdata("07590920.05n")).unwrap();
        let records: Vec<Ephemeris> = nav.ephemerides().to_vec();
        let klobuchar = nav.klobuchar().copied();
        assert!(klobuchar.is_some());

        let mut session = UbxSppSession::new(SppOptions::default());
        let mut events = Vec::new();
        let mut expected = Vec::new();
        let mut oracle_spp = Spp::new(SppOptions::default());
        let mut given_records: Vec<Ephemeris> = Vec::new();
        let mut given = vec![false; records.len()];
        let mut given_klobuchar = None;
        let mut first_ok = None;
        let mut given_after_ok = 0;
        let (mut errors, mut oks) = (0, 0);
        for (k, epoch) in obs.epochs.iter().enumerate() {
            if k >= 1 {
                if given_klobuchar.is_none() {
                    given_klobuchar = klobuchar;
                    session.apply_nav_event(NavEvent::Klobuchar(klobuchar.unwrap()), &mut events);
                    expected.push(SessionEvent::Klobuchar);
                }
                for (n, record) in records.iter().enumerate() {
                    if !given[n] && record.ttr <= epoch.time {
                        given[n] = true;
                        given_records.push(record.clone());
                        session.apply_nav_event(NavEvent::Ephemeris(record.clone()), &mut events);
                        expected.push(SessionEvent::Ephemeris {
                            satellite: record.satellite,
                        });
                        if first_ok.is_some_and(|first| k > first) {
                            given_after_ok += 1;
                        }
                    }
                }
            }
            session.solve_epoch(epoch.clone(), &mut events);
            let oracle_nav = Navigation::new(given_records.clone(), given_klobuchar);
            let result = oracle_spp.solve(epoch, &oracle_nav);
            if result.is_ok() {
                oks += 1;
                first_ok.get_or_insert(k);
            } else {
                errors += 1;
            }
            expected.push(SessionEvent::Epoch {
                time: epoch.time,
                result,
            });
        }
        assert!(errors >= 1, "premise: an epoch without a solution");
        assert!(oks >= 1, "premise: an epoch with a solution");
        assert!(given_after_ok >= 1, "premise: a record after the first Ok");
        assert_eq!(events, expected);

        // C2: the store after C1.
        let all = Navigation::new(given_records, None);
        assert_eq!(session.navigation().ephemerides(), all.ephemerides());
        assert_eq!(session.navigation().klobuchar().copied(), given_klobuchar);
    }

    /// C3: the routing and the counters. Sources: week 0 gives no epoch
    /// (`src/rcv/ublox.c:403-406`), the decoder rejects fewer than 10 words
    /// (`src/rcv/ublox.c:897-900`), subframe id 0 gives no event, an epoch with no
    /// measurement gives `Error::NoObservations` (doc of `Spp::solve`).
    #[test]
    fn c3_routing_and_counters() {
        let mut session = UbxSppSession::new(SppOptions::default());
        let mut events = Vec::new();
        session.push_bytes(&c3_bytes(), &mut events);
        assert_eq!(events, c3_events());
        let stats = session.stats();
        assert_eq!(stats.bad_messages, 3);
        assert_eq!(stats.rawx_without_epoch, 1);
        assert_eq!(stats.dropped_subframes, 0);
        assert_eq!(stats.reader.frames, 8);
        assert_eq!(stats.reader.skipped_bytes, 3);
    }

    /// C4: the pieces do not change the result (doc of `FrameReader`).
    #[test]
    fn c4_pieces_give_the_same_result() {
        let bytes = c3_bytes();
        let mut whole = UbxSppSession::new(SppOptions::default());
        let mut whole_events = Vec::new();
        whole.push_bytes(&bytes, &mut whole_events);
        for size in PIECE_SIZES {
            let mut session = UbxSppSession::new(SppOptions::default());
            let mut events = Vec::new();
            for piece in bytes.chunks(size) {
                session.push_bytes(piece, &mut events);
            }
            assert_eq!(events, whole_events, "piece size {size}");
            assert_eq!(session.stats(), whole.stats(), "piece size {size}");
        }
    }

    /// C5: frames cut by the caller give the events of `push_bytes`.
    #[test]
    fn c5_frames_give_the_same_events() {
        let mut reader = FrameReader::new();
        reader.push(&c3_bytes());
        let mut session = UbxSppSession::new(SppOptions::default());
        let mut events = Vec::new();
        while let Some(frame) = reader.next_frame() {
            session.push_frame(&frame, &mut events);
        }
        assert_eq!(events, c3_events());
        let mut bytes_session = UbxSppSession::new(SppOptions::default());
        bytes_session.push_bytes(&c3_bytes(), &mut Vec::new());
        let expected = SessionStats {
            reader: ReaderStats::default(),
            ..bytes_session.stats()
        };
        assert_eq!(session.stats(), expected);
    }

    fn run_waiting(extra: usize) -> UbxSppSession {
        let mut session = UbxSppSession::new(SppOptions::default());
        let mut events = Vec::new();
        session.push_frame(&sfrbx_frame(SUBFRAME_WORDS - 1), &mut events);
        for _ in 0..EARLY_SUBFRAME_LIMIT - 1 + extra {
            session.push_frame(&sfrbx_frame(SUBFRAME_WORDS), &mut events);
        }
        assert!(events.is_empty());
        assert_eq!(session.stats().bad_messages, 0);
        session.push_frame(&rawx_frame(TEST_WEEK, TEST_TOW), &mut events);
        assert_eq!(events, vec![epoch_event(t1())]);
        session
    }

    /// C6: the waiting queue (rule D5). The oldest message is the one with 9 words, which
    /// the decoder rejects: it counts as bad when it is kept, and as dropped when the queue
    /// is one message too long.
    #[test]
    fn c6_waiting_queue_has_a_limit() {
        let kept = run_waiting(0).stats();
        assert_eq!((kept.bad_messages, kept.dropped_subframes), (1, 0));
        let dropped = run_waiting(1).stats();
        assert_eq!((dropped.bad_messages, dropped.dropped_subframes), (0, 1));
    }

    /// C7: RAWX only. No SFRBX gives an empty store and an error for each epoch.
    #[test]
    fn c7_rawx_only() {
        let mut session = UbxSppSession::new(SppOptions::default());
        let mut events = Vec::new();
        for n in 0..3 {
            session.push_frame(&rawx_frame(TEST_WEEK, TEST_TOW + f64::from(n)), &mut events);
        }
        assert_eq!(
            events,
            vec![
                epoch_event(t1()),
                epoch_event(t1() + 1.0),
                epoch_event(t1() + 2.0)
            ]
        );
        assert!(session.navigation().ephemerides().is_empty());
        assert!(session.navigation().klobuchar().is_none());
    }

    /// A made-up satellite observation with one signal (the values are not used).
    fn made_up_obs(id: &str) -> SatObs {
        SatObs {
            satellite: id.parse().unwrap(),
            signals: vec![SignalObs {
                code: Code::L1C,
                pseudorange: Some(2.0e7),
                phase: None,
                doppler: None,
                snr: None,
                lli: 0,
            }],
        }
    }

    /// A1: the sort gives the order of the C satellite numbers. The expected list is written
    /// by hand from `satno` (`src/rtkcmn.c:398-430`): GPS, GLONASS, Galileo, QZSS, BeiDou,
    /// NavIC, then SBAS (this build has no LEO). The test does not sort to make it.
    #[test]
    fn sort_follows_the_c_satellite_numbers() {
        let mut epoch = ObsEpoch {
            time: t1(),
            satellites: ["S20", "C11", "J01", "E03", "R01", "G05", "I02", "G02"]
                .into_iter()
                .map(made_up_obs)
                .collect(),
            code_selection: None,
        };
        sort_satellites(&mut epoch);
        let expected: Vec<Satellite> = ["G02", "G05", "R01", "E03", "J01", "C11", "I02", "S20"]
            .into_iter()
            .map(|id| id.parse().unwrap())
            .collect();
        let sorted: Vec<Satellite> = epoch.satellites.iter().map(|obs| obs.satellite).collect();
        assert_eq!(sorted, expected);
    }

    /// The systems of the run `-sys G,R,E,J,C` (`app/consapp/rnx2rtkp/rnx2rtkp.c:145-149`).
    const RUN_5_SYSTEMS: [System; 5] = [
        System::Gps,
        System::Glonass,
        System::Galileo,
        System::Qzss,
        System::BeiDou,
    ];

    fn epoch_results(events: &[SessionEvent]) -> Vec<Result<Solution, Error>> {
        events
            .iter()
            .filter_map(|event| match event {
                SessionEvent::Epoch { result, .. } => Some(result.clone()),
                _ => None,
            })
            .collect()
    }

    /// A2: the session solves an epoch with reversed satellites as it solves the sorted
    /// epoch (C sorts before it solves, `src/rtksvr.c:175`). Data: the public files of the
    /// station STR1. Premise A2P: the engine alone gives another result for the reversed
    /// epochs in at least one epoch, so the data can see a missing sort (`untested` before
    /// the first run).
    #[test]
    fn reversed_epoch_gives_the_result_of_the_sorted_epoch() {
        let obs = read_obs_file(testdata("STR100AUS_R_20263000000_01H_30S_MO.rnx")).unwrap();
        let nav = read_nav_file(testdata("STR100AUS_R_20263000000_01D_MN.rnx")).unwrap();
        let mut options = SppOptions::default();
        options.systems = RUN_5_SYSTEMS.to_vec();

        let mut session = UbxSppSession::new(options.clone());
        let mut events = Vec::new();
        // The public navigation file has no Klobuchar values, so the engine uses the
        // default ones (as C does); the session store gets them only when the file has them.
        if let Some(klobuchar) = nav.klobuchar().copied() {
            session.apply_nav_event(NavEvent::Klobuchar(klobuchar), &mut events);
        }
        for record in nav.ephemerides() {
            session.apply_nav_event(NavEvent::Ephemeris(record.clone()), &mut events);
        }
        for record in nav.glonass_ephemerides() {
            session.apply_nav_event(NavEvent::GlonassEphemeris(record.clone()), &mut events);
        }
        let reversed: Vec<ObsEpoch> = obs
            .epochs
            .iter()
            .map(|epoch| {
                let mut epoch = epoch.clone();
                epoch.satellites.reverse();
                epoch
            })
            .collect();
        events.clear();
        for epoch in &reversed {
            session.solve_epoch(epoch.clone(), &mut events);
        }
        let from_session = epoch_results(&events);

        let mut sorted_spp = Spp::new(options.clone());
        let sorted: Vec<_> = obs
            .epochs
            .iter()
            .map(|epoch| sorted_spp.solve(epoch, session.navigation()))
            .collect();
        let mut reversed_spp = Spp::new(options);
        let unsorted: Vec<_> = reversed
            .iter()
            .map(|epoch| reversed_spp.solve(epoch, session.navigation()))
            .collect();

        assert_eq!(from_session.len(), obs.epochs.len());
        assert!(sorted.iter().any(Result::is_ok), "premise: a result Ok");
        assert!(
            sorted != unsorted,
            "premise A2P: the order changes a result"
        );
        assert_eq!(from_session, sorted);
    }
}
