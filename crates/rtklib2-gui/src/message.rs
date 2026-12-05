//! The UBX messages that the program shows, and the counters of the message table.

use std::collections::{BTreeMap, VecDeque};
use std::time::{Duration, Instant};

use rtklib2_formats::ubx::ack::{AckAck, AckNak};
use rtklib2_formats::ubx::mon::{MonRf, MonVer};
use rtklib2_formats::ubx::nav::{NavDop, NavHpPosLlh, NavPvt};
use rtklib2_formats::ubx::nav_sat::{NavSat, NavSig};
use rtklib2_formats::ubx::{Frame, Message};

/// Width of the window of the rate counter (start value of RR-22, `untested`).
pub(crate) const RATE_WINDOW: Duration = Duration::from_secs(5);

/// A value of the live data that is older than this is shown grey (start value of
/// RR-23, `untested`).
pub(crate) const STALE_LIMIT: Duration = Duration::from_secs(3);

/// A frame that the program has looked at. One arm for each message that the program
/// shows; later tasks add arms.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum Decoded {
    /// UBX-ACK-ACK.
    AckAck(AckAck),
    /// UBX-ACK-NAK.
    AckNak(AckNak),
    /// UBX-MON-RF.
    MonRf(MonRf),
    /// UBX-MON-VER.
    MonVer(MonVer),
    /// UBX-NAV-PVT. Boxed: it is much larger than the other arms.
    NavPvt(Box<NavPvt>),
    /// UBX-NAV-HPPOSLLH.
    NavHpPosLlh(NavHpPosLlh),
    /// UBX-NAV-DOP.
    NavDop(NavDop),
    /// UBX-NAV-SAT.
    NavSat(NavSat),
    /// UBX-NAV-SIG.
    NavSig(NavSig),
    /// Any other frame, and a frame of a known kind whose payload does not decode.
    Other {
        /// Class of the frame.
        class: u8,
        /// Id of the frame.
        id: u8,
    },
}

impl Decoded {
    /// Decodes `frame`. A payload that does not decode gives `Other`: the message is
    /// still counted by its class and id.
    pub(crate) fn from_frame(frame: &Frame) -> Decoded {
        if let Some(Ok(ack)) = frame.decode::<AckAck>() {
            return Decoded::AckAck(ack);
        }
        if let Some(Ok(nak)) = frame.decode::<AckNak>() {
            return Decoded::AckNak(nak);
        }
        if let Some(Ok(ver)) = frame.decode::<MonVer>() {
            return Decoded::MonVer(ver);
        }
        if let Some(Ok(rf)) = frame.decode::<MonRf>() {
            return Decoded::MonRf(rf);
        }
        if let Some(Ok(pvt)) = frame.decode::<NavPvt>() {
            return Decoded::NavPvt(Box::new(pvt));
        }
        if let Some(Ok(hp)) = frame.decode::<NavHpPosLlh>() {
            return Decoded::NavHpPosLlh(hp);
        }
        if let Some(Ok(dop)) = frame.decode::<NavDop>() {
            return Decoded::NavDop(dop);
        }
        if let Some(Ok(sat)) = frame.decode::<NavSat>() {
            return Decoded::NavSat(sat);
        }
        if let Some(Ok(sig)) = frame.decode::<NavSig>() {
            return Decoded::NavSig(sig);
        }
        Decoded::Other {
            class: frame.class(),
            id: frame.id(),
        }
    }

    /// Class and id of the frame that gave this value.
    pub(crate) fn class_id(&self) -> (u8, u8) {
        match self {
            Decoded::AckAck(_) => (AckAck::CLASS, AckAck::ID),
            Decoded::AckNak(_) => (AckNak::CLASS, AckNak::ID),
            Decoded::MonRf(_) => (MonRf::CLASS, MonRf::ID),
            Decoded::MonVer(_) => (MonVer::CLASS, MonVer::ID),
            Decoded::NavPvt(_) => (NavPvt::CLASS, NavPvt::ID),
            Decoded::NavHpPosLlh(_) => (NavHpPosLlh::CLASS, NavHpPosLlh::ID),
            Decoded::NavDop(_) => (NavDop::CLASS, NavDop::ID),
            Decoded::NavSat(_) => (NavSat::CLASS, NavSat::ID),
            Decoded::NavSig(_) => (NavSig::CLASS, NavSig::ID),
            Decoded::Other { class, id } => (*class, *id),
        }
    }
}

/// A value of the live data and the time when its message arrived.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Latest<T> {
    /// The decoded message.
    pub(crate) value: T,
    /// When the message arrived.
    pub(crate) at: Instant,
}

impl<T> Latest<T> {
    /// True when the message is older than [`STALE_LIMIT`] at `now`.
    pub(crate) fn is_stale(&self, now: Instant) -> bool {
        is_stale(self.at, now, STALE_LIMIT)
    }
}

/// True when a message that arrived at `at` is older than `limit` at `now`. A message
/// that is exactly `limit` old is not stale yet.
pub(crate) fn is_stale(at: Instant, now: Instant, limit: Duration) -> bool {
    now.saturating_duration_since(at) > limit
}

/// The newest message of each kind that the panels show. A new message replaces the
/// old one, so it also clears the grey mark of the old one.
#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct LiveData {
    /// The last UBX-NAV-PVT.
    pub(crate) pvt: Option<Latest<NavPvt>>,
    /// The last UBX-NAV-HPPOSLLH.
    pub(crate) hp_pos: Option<Latest<NavHpPosLlh>>,
    /// The last UBX-NAV-DOP.
    pub(crate) dop: Option<Latest<NavDop>>,
    /// The last UBX-NAV-SAT.
    pub(crate) sat: Option<Latest<NavSat>>,
    /// The last UBX-NAV-SIG.
    pub(crate) sig: Option<Latest<NavSig>>,
    /// The last UBX-MON-RF.
    pub(crate) rf: Option<Latest<MonRf>>,
}

impl LiveData {
    /// True when at least one of the six messages is not stale at `now`. Only then can
    /// the window change by itself (a value turns grey).
    pub(crate) fn any_fresh(&self, now: Instant) -> bool {
        let ages = [
            self.pvt.as_ref().map(|l| l.at),
            self.hp_pos.as_ref().map(|l| l.at),
            self.dop.as_ref().map(|l| l.at),
            self.sat.as_ref().map(|l| l.at),
            self.sig.as_ref().map(|l| l.at),
            self.rf.as_ref().map(|l| l.at),
        ];
        ages.into_iter()
            .flatten()
            .any(|at| !is_stale(at, now, STALE_LIMIT))
    }

    /// Keeps `decoded` when it is one of the six messages and returns `None`; gives
    /// any other message back.
    pub(crate) fn take(&mut self, decoded: Decoded, at: Instant) -> Option<Decoded> {
        match decoded {
            Decoded::NavPvt(value) => self.pvt = Some(Latest { value: *value, at }),
            Decoded::NavHpPosLlh(value) => self.hp_pos = Some(Latest { value, at }),
            Decoded::NavDop(value) => self.dop = Some(Latest { value, at }),
            Decoded::NavSat(value) => self.sat = Some(Latest { value, at }),
            Decoded::NavSig(value) => self.sig = Some(Latest { value, at }),
            Decoded::MonRf(value) => self.rf = Some(Latest { value, at }),
            other => return Some(other),
        }
        None
    }
}

/// The text of the version for the status bar: module, firmware and protocol version
/// from the extension strings `MOD`, `FWVER` and `PROTVER` of UBX-MON-VER (3.14.15).
/// A missing part is left out; with no part the software and hardware versions show.
pub(crate) fn version_text(ver: &MonVer) -> String {
    let mut parts = Vec::new();
    if let Some(module) = ver.extension("MOD") {
        parts.push(module.to_owned());
    }
    if let Some(firmware) = ver.extension("FWVER") {
        parts.push(firmware.to_owned());
    }
    if let Some(protocol) = ver.extension("PROTVER") {
        parts.push(format!("protocol {protocol}"));
    }
    if parts.is_empty() {
        format!("software {}, hardware {}", ver.software, ver.hardware)
    } else {
        parts.join(", ")
    }
}

/// Arrival times of one kind of message and its count.
#[derive(Clone, Debug)]
struct Counter {
    total: u64,
    /// Arrival times inside the rate window, oldest first.
    recent: VecDeque<Instant>,
    last: Instant,
}

/// One row of the message table.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct CountRow {
    /// Class of the message.
    pub(crate) class: u8,
    /// Id of the message.
    pub(crate) id: u8,
    /// How many came.
    pub(crate) count: u64,
    /// Messages per second over the last [`RATE_WINDOW`].
    pub(crate) rate: f64,
    /// Time since the last one.
    pub(crate) since_last: Duration,
}

/// Counts the messages by class and id.
#[derive(Clone, Debug, Default)]
pub(crate) struct MessageCounts {
    counters: BTreeMap<(u8, u8), Counter>,
}

impl MessageCounts {
    /// Notes a message of `class` and `id` that arrived at `at`.
    pub(crate) fn record(&mut self, class: u8, id: u8, at: Instant) {
        let counter = self.counters.entry((class, id)).or_insert_with(|| Counter {
            total: 0,
            recent: VecDeque::new(),
            last: at,
        });
        counter.total += 1;
        counter.recent.push_back(at);
        counter.last = at;
        // Keep the queue short: drop what is older than the window at `at`.
        while let Some(&first) = counter.recent.front() {
            if at.saturating_duration_since(first) >= RATE_WINDOW {
                counter.recent.pop_front();
            } else {
                break;
            }
        }
    }

    /// The rows, sorted by class and id, as seen at `now`.
    ///
    /// The rate is the number of messages that arrived in the window
    /// `(now - RATE_WINDOW, now]`, divided by the width of the window in seconds.
    pub(crate) fn rows(&self, now: Instant) -> Vec<CountRow> {
        self.counters
            .iter()
            .map(|(&(class, id), counter)| {
                let inside = counter
                    .recent
                    .iter()
                    .filter(|&&at| now.saturating_duration_since(at) < RATE_WINDOW)
                    .count();
                CountRow {
                    class,
                    id,
                    count: counter.total,
                    rate: inside as f64 / RATE_WINDOW.as_secs_f64(),
                    since_last: now.saturating_duration_since(counter.last),
                }
            })
            .collect()
    }

    /// Total number of messages counted.
    #[cfg(test)]
    pub(crate) fn total(&self) -> u64 {
        self.counters.values().map(|c| c.total).sum()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rtklib2_formats::ubx::Frame;

    fn frame_with_payload(class: u8, id: u8, payload: &[u8]) -> Frame {
        Frame::new(class, id, payload.to_vec()).unwrap()
    }

    // Source of the payload: UBX-22008968 R01, 3.9.1: clsID and msgID.
    #[test]
    fn ack_frames_decode() {
        let ack = frame_with_payload(0x05, 0x01, &[0x06, 0x8a]);
        assert_eq!(
            Decoded::from_frame(&ack),
            Decoded::AckAck(AckAck {
                class: 0x06,
                id: 0x8a
            })
        );
        let nak = frame_with_payload(0x05, 0x00, &[0x06, 0x8a]);
        assert_eq!(
            Decoded::from_frame(&nak),
            Decoded::AckNak(AckNak {
                class: 0x06,
                id: 0x8a
            })
        );
    }

    // Source: UBX-22008968 R01, 3.14.15: 30 bytes swVersion, 10 bytes hwVersion,
    // 30 bytes for each extension.
    fn mon_ver_payload() -> Vec<u8> {
        let mut payload = vec![0u8; 40 + 3 * 30];
        payload[..4].copy_from_slice(b"SW 1");
        payload[30..38].copy_from_slice(b"00190000");
        payload[40..54].copy_from_slice(b"FWVER=HPG 1.32");
        payload[70..83].copy_from_slice(b"PROTVER=27.31");
        payload[100..110].copy_from_slice(b"MOD=ZED-F9");
        payload
    }

    #[test]
    fn mon_ver_decodes_and_gives_the_status_text() {
        let frame = frame_with_payload(0x0a, 0x04, &mon_ver_payload());
        match Decoded::from_frame(&frame) {
            Decoded::MonVer(ver) => {
                assert_eq!(version_text(&ver), "ZED-F9, HPG 1.32, protocol 27.31");
            }
            other => panic!("unexpected {other:?}"),
        }
    }

    #[test]
    fn version_text_falls_back_to_software_and_hardware() {
        let mut payload = vec![0u8; 40];
        payload[..4].copy_from_slice(b"SW 1");
        payload[30..32].copy_from_slice(b"HW");
        let frame = frame_with_payload(0x0a, 0x04, &payload);
        match Decoded::from_frame(&frame) {
            Decoded::MonVer(ver) => assert_eq!(version_text(&ver), "software SW 1, hardware HW"),
            other => panic!("unexpected {other:?}"),
        }
    }

    // A bad MON-VER payload (51 bytes: not 40 plus a multiple of 30) is still counted.
    #[test]
    fn undecodable_payload_is_other() {
        let frame = frame_with_payload(0x0a, 0x04, &[0u8; 51]);
        assert_eq!(
            Decoded::from_frame(&frame),
            Decoded::Other {
                class: 0x0a,
                id: 0x04
            }
        );
    }

    #[test]
    fn unknown_message_is_other() {
        let frame = frame_with_payload(0x01, 0x07, &[]);
        assert_eq!(
            Decoded::from_frame(&frame),
            Decoded::Other {
                class: 0x01,
                id: 0x07
            }
        );
        assert_eq!(Decoded::from_frame(&frame).class_id(), (0x01, 0x07));
    }

    // Sizes: UBX-22008968 R01 3.15.13 (NAV-PVT 92), 3.15.7 (NAV-HPPOSLLH 36), 3.15.3
    // (NAV-DOP 18), 3.15.16 (NAV-SAT 8, version 1 at offset 4) and 3.15.18 (NAV-SIG 8,
    // version 0 at offset 4). Class 0x01 for all; ids 0x07, 0x14, 0x04, 0x35, 0x43.
    #[test]
    fn nav_frames_decode_to_their_arms() {
        let pvt = frame_with_payload(0x01, 0x07, &[0u8; 92]);
        assert!(matches!(Decoded::from_frame(&pvt), Decoded::NavPvt(_)));
        let hp = frame_with_payload(0x01, 0x14, &[0u8; 36]);
        assert!(matches!(Decoded::from_frame(&hp), Decoded::NavHpPosLlh(_)));
        let dop = frame_with_payload(0x01, 0x04, &[0u8; 18]);
        assert!(matches!(Decoded::from_frame(&dop), Decoded::NavDop(_)));
        let sat = frame_with_payload(0x01, 0x35, &[0, 0, 0, 0, 1, 0, 0, 0]);
        assert!(matches!(Decoded::from_frame(&sat), Decoded::NavSat(_)));
        let sig = frame_with_payload(0x01, 0x43, &[0u8; 8]);
        assert!(matches!(Decoded::from_frame(&sig), Decoded::NavSig(_)));
        for (frame, expected) in [
            (&pvt, (0x01, 0x07)),
            (&hp, (0x01, 0x14)),
            (&dop, (0x01, 0x04)),
            (&sat, (0x01, 0x35)),
            (&sig, (0x01, 0x43)),
        ] {
            assert_eq!(Decoded::from_frame(frame).class_id(), expected);
        }
    }

    // A NAV-PVT with a wrong size is counted as a message of its kind, nothing more.
    #[test]
    fn nav_frame_with_a_bad_size_is_other() {
        let pvt = frame_with_payload(0x01, 0x07, &[0u8; 91]);
        assert_eq!(
            Decoded::from_frame(&pvt),
            Decoded::Other {
                class: 0x01,
                id: 0x07
            }
        );
    }

    // The limit is 3 s. A value that is exactly 3 s old is not stale; 1 ms more is.
    #[test]
    fn stale_limit_is_exclusive() {
        let base = Instant::now();
        let limit = Duration::from_secs(3);
        assert!(!is_stale(base, base, limit));
        assert!(!is_stale(base, base + limit, limit));
        assert!(is_stale(
            base,
            base + limit + Duration::from_millis(1),
            limit
        ));
        // A clock that went back gives no stale value.
        assert!(!is_stale(base + limit, base, limit));
    }

    // A value older than the limit is marked; a new message of its kind clears the
    // mark; a message of another kind does not.
    #[test]
    fn a_new_message_clears_the_stale_mark() {
        let base = Instant::now();
        let at = |s: u64| base + Duration::from_secs(s);
        let dop = frame_with_payload(0x01, 0x04, &[0u8; 18]);
        let sat = frame_with_payload(0x01, 0x35, &[0, 0, 0, 0, 1, 0, 0, 0]);
        let mut live = LiveData::default();
        assert!(live.take(Decoded::from_frame(&dop), at(0)).is_none());
        assert!(!live.dop.as_ref().unwrap().is_stale(at(3)));
        assert!(live.dop.as_ref().unwrap().is_stale(at(4)));
        assert!(live.take(Decoded::from_frame(&sat), at(4)).is_none());
        assert!(live.dop.as_ref().unwrap().is_stale(at(4)));
        assert!(!live.sat.as_ref().unwrap().is_stale(at(4)));
        assert!(live.take(Decoded::from_frame(&dop), at(4)).is_none());
        assert!(!live.dop.as_ref().unwrap().is_stale(at(4)));
        assert!(live.dop.as_ref().unwrap().is_stale(at(8)));
    }

    // Source: UBX-22008968 R01, 3.14.9.1: a MON-RF payload is 4 bytes (version 0,
    // nBlocks, 2 reserved) and 24 bytes per block; class 0x0a, id 0x38.
    #[test]
    fn mon_rf_decodes_and_is_kept() {
        let frame = frame_with_payload(0x0a, 0x38, &[0, 0, 0, 0]);
        let decoded = Decoded::from_frame(&frame);
        assert!(matches!(decoded, Decoded::MonRf(_)));
        assert_eq!(decoded.class_id(), (0x0a, 0x38));
        let mut live = LiveData::default();
        let at = Instant::now();
        assert!(live.take(decoded, at).is_none());
        assert_eq!(live.rf.as_ref().map(|l| l.at), Some(at));
    }

    // Version 1 is not known to the library: the frame is counted, nothing more.
    #[test]
    fn mon_rf_with_version_one_is_other() {
        let frame = frame_with_payload(0x0a, 0x38, &[1, 0, 0, 0]);
        assert_eq!(
            Decoded::from_frame(&frame),
            Decoded::Other {
                class: 0x0a,
                id: 0x38
            }
        );
    }

    #[test]
    fn any_fresh_with_only_rf() {
        let base = Instant::now();
        let at = |s: u64| base + Duration::from_secs(s);
        let mut live = LiveData::default();
        live.take(
            Decoded::from_frame(&frame_with_payload(0x0a, 0x38, &[0, 0, 0, 0])),
            at(0),
        );
        assert!(live.any_fresh(at(3)));
        assert!(!live.any_fresh(at(4)));
    }

    #[test]
    fn any_fresh_looks_at_all_five_nav_messages() {
        let base = Instant::now();
        let at = |s: u64| base + Duration::from_secs(s);
        let frames = [
            frame_with_payload(0x01, 0x07, &[0u8; 92]),
            frame_with_payload(0x01, 0x14, &[0u8; 36]),
            frame_with_payload(0x01, 0x04, &[0u8; 18]),
            frame_with_payload(0x01, 0x35, &[0, 0, 0, 0, 1, 0, 0, 0]),
            frame_with_payload(0x01, 0x43, &[0u8; 8]),
        ];
        assert!(!LiveData::default().any_fresh(at(0)));
        for frame in &frames {
            // One message only, arrived at 0 s: fresh at 3 s, stale at 4 s.
            let mut live = LiveData::default();
            live.take(Decoded::from_frame(frame), at(0));
            assert!(live.any_fresh(at(3)));
            assert!(!live.any_fresh(at(4)));
        }
    }

    #[test]
    fn take_gives_other_messages_back() {
        let mut live = LiveData::default();
        let other = Decoded::Other {
            class: 0x0a,
            id: 0x09,
        };
        assert_eq!(live.take(other.clone(), Instant::now()), Some(other));
        assert_eq!(live, LiveData::default());
    }

    // Hand calculation. Times are seconds after a base instant. Messages arrive at
    // 1, 2, 3, 4, 5, 6, 7, 8, 9 s; now = 10 s. The window is (5 s, 10 s]: the
    // arrivals at 6, 7, 8 and 9 are inside (4 messages); the arrival at 5 s is
    // exactly 5 s old and is outside. Rate = 4 / 5 s = 0.8 per second. Total 9.
    // A second kind arrives only at 0.5 s: 0 inside the window, rate 0, count 1,
    // 9.5 s since the last.
    #[test]
    fn rate_over_the_last_five_seconds() {
        let base = Instant::now();
        let at = |s: f64| base + Duration::from_secs_f64(s);
        let mut counts = MessageCounts::default();
        counts.record(0x01, 0x07, at(1.0));
        counts.record(0x02, 0x15, at(0.5));
        for s in 2..=9 {
            counts.record(0x01, 0x07, at(f64::from(s)));
        }
        let rows = counts.rows(at(10.0));
        assert_eq!(rows.len(), 2);
        let first = rows[0];
        assert_eq!((first.class, first.id, first.count), (0x01, 0x07, 9));
        assert!((first.rate - 0.8).abs() < 1e-12);
        assert_eq!(first.since_last, Duration::from_secs(1));
        let second = rows[1];
        assert_eq!((second.class, second.id, second.count), (0x02, 0x15, 1));
        assert_eq!(second.rate, 0.0);
        assert_eq!(second.since_last, Duration::from_secs_f64(9.5));
        assert_eq!(counts.total(), 10);
    }
}
