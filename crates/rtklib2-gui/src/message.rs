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

/// Class of UBX-RXM (UBX-22008968 R01, section 3.17) and ids of RXM-RAWX (3.17.6) and
/// RXM-SFRBX (3.17.9). Their decoders come with later tasks; here they only get names.
const CLASS_RXM: u8 = 0x02;
const ID_RXM_RAWX: u8 = 0x15;
const ID_RXM_SFRBX: u8 = 0x13;

/// A frame that the program has looked at. One arm for each message that the program
/// shows; later tasks add arms.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum Decoded {
    /// UBX-ACK-ACK.
    AckAck(AckAck),
    /// UBX-ACK-NAK.
    AckNak(AckNak),
    /// UBX-MON-VER.
    MonVer(MonVer),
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
            Decoded::MonVer(_) => (MonVer::CLASS, MonVer::ID),
            Decoded::Other { class, id } => (*class, *id),
        }
    }
}

/// The name of a message, for the messages that the library or the design knows.
pub(crate) fn message_name(class: u8, id: u8) -> Option<&'static str> {
    let key = (class, id);
    let names: &[((u8, u8), &str)] = &[
        ((AckAck::CLASS, AckAck::ID), "ACK-ACK"),
        ((AckNak::CLASS, AckNak::ID), "ACK-NAK"),
        ((NavPvt::CLASS, NavPvt::ID), "NAV-PVT"),
        ((NavHpPosLlh::CLASS, NavHpPosLlh::ID), "NAV-HPPOSLLH"),
        ((NavDop::CLASS, NavDop::ID), "NAV-DOP"),
        ((NavSat::CLASS, NavSat::ID), "NAV-SAT"),
        ((NavSig::CLASS, NavSig::ID), "NAV-SIG"),
        ((MonVer::CLASS, MonVer::ID), "MON-VER"),
        ((MonRf::CLASS, MonRf::ID), "MON-RF"),
        ((CLASS_RXM, ID_RXM_RAWX), "RXM-RAWX"),
        ((CLASS_RXM, ID_RXM_SFRBX), "RXM-SFRBX"),
    ];
    names.iter().find(|(k, _)| *k == key).map(|(_, name)| *name)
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

    // Source of the names and numbers: UBX-22008968 R01 section 6 of the GUI design
    // (NAV-PVT 01 07, NAV-SAT 01 35, MON-VER 0A 04, RXM-RAWX 02 15, RXM-SFRBX 02 13).
    #[test]
    fn names_of_known_messages() {
        assert_eq!(message_name(0x01, 0x07), Some("NAV-PVT"));
        assert_eq!(message_name(0x01, 0x35), Some("NAV-SAT"));
        assert_eq!(message_name(0x0a, 0x04), Some("MON-VER"));
        assert_eq!(message_name(0x02, 0x15), Some("RXM-RAWX"));
        assert_eq!(message_name(0x02, 0x13), Some("RXM-SFRBX"));
        assert_eq!(message_name(0x05, 0x01), Some("ACK-ACK"));
        assert_eq!(message_name(0x05, 0x00), Some("ACK-NAK"));
        assert_eq!(message_name(0x06, 0x8a), None);
        assert_eq!(message_name(0xff, 0xff), None);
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
