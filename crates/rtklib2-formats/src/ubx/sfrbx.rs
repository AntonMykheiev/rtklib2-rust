// Derived from RTKLIB-EX (commit 62d4677), Copyright (c) 2007-2020, T. Takasu. BSD 2-Clause license, see LICENSE.

//! UBX-RXM-SFRBX (3.17.9 of UBX-22008968 R01).
//!
//! The message carries one subframe of broadcast navigation data that the receiver
//! decoded from one signal. [`Sfrbx`] holds the fields of the payload as they are.
//! [`SfrbxDecoder`] turns the words of GPS LNAV subframes into an [`Ephemeris`] and
//! the [`Klobuchar`] values, with the decoder of [`navmsg::gps_lnav`]. Other
//! systems give nothing yet (GLONASS, Galileo, BeiDou, QZSS and SBAS have their own
//! tasks).
//!
//! C: `decode_rxmsfrbx`, `src/rcv/ublox.c:1189-1246`. C returns an error for a
//! system that it does not know (`src/rcv/ublox.c:1200-1203`) and for a satellite
//! number that is not valid (`src/rcv/ublox.c:1205-1211`), and `0` for the GLONASS
//! `svId` 255 (`src/rcv/ublox.c:1206-1208`). This decoder gives `Ok(None)` for
//! all of them: the message is well formed and has no navigation result. The same
//! holds for a subframe id outside 1 to 5, where C returns -1
//! (`src/rcv/ublox.c:909-912`). An error is given only for a malformed message: a
//! wrong payload size, or fewer than 10 words for a GPS satellite (C: -1 too,
//! `src/rcv/ublox.c:897-900`).
//!
//! [`Ephemeris`]: rtklib2_core::ephemeris::Ephemeris
//! [`Klobuchar`]: rtklib2_core::atmos::Klobuchar
//! [`navmsg::gps_lnav`]: crate::navmsg::gps_lnav

use rtklib2_core::sat::System;
use rtklib2_core::time::Time;

use super::Message;
use super::frame::Fields;
use super::ids;
use crate::Error;
use crate::navmsg::gps_lnav::{GpsLnav, WORDS_PER_SUBFRAME};

use crate::navmsg::NavEvent;

/// Class of UBX-RXM (3.17).
const CLASS_RXM: u8 = 0x02;

/// Id of UBX-RXM-SFRBX (3.17.9).
const ID_SFRBX: u8 = 0x13;

/// Byte offset of `gnssId` (3.17.9.1).
const GNSS_ID_AT: usize = 0;

/// Byte offset of `svId` (3.17.9.1).
const SV_ID_AT: usize = 1;

/// Byte offset of `sigId` (3.17.9.1).
const SIG_ID_AT: usize = 2;

/// Byte offset of `freqId` (3.17.9.1).
const FREQ_ID_AT: usize = 3;

/// Byte offset of `numWords` (3.17.9.1).
const NUM_WORDS_AT: usize = 4;

/// Byte offset of `chn` (3.17.9.1).
const CHN_AT: usize = 5;

/// Byte offset of `version` (3.17.9.1).
const VERSION_AT: usize = 6;

/// Size of the part before the repeated group (3.17.9.1: the length is
/// `8 + numWords * 4`).
const HEADER_LEN: usize = 8;

/// Size of one word `dwrd` (U4, 3.17.9.1).
const WORD_LEN: usize = 4;

/// UBX-RXM-SFRBX (0x02 0x13, 3.17.9): one subframe of broadcast navigation data.
///
/// The fields are the raw values of the payload. `freq_id` is the GLONASS frequency
/// slot plus 7 and has no meaning for other systems. `version` is 0x02 for the
/// document that this module follows; it is not checked, as C does not check it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Sfrbx {
    /// GNSS identifier (`gnssId`, see [`ids::system`]).
    pub gnss_id: u8,
    /// Satellite identifier (`svId`, see [`ids::satellite`]).
    pub sv_id: u8,
    /// Signal identifier (`sigId`).
    pub sig_id: u8,
    /// Frequency slot plus 7 for GLONASS (`freqId`, 0 to 13).
    pub freq_id: u8,
    /// Tracking channel number (`chn`).
    pub chn: u8,
    /// Message version (`version`).
    pub version: u8,
    /// The data words `dwrd`. Their number is `numWords`.
    pub words: Vec<u32>,
}

impl Message for Sfrbx {
    const CLASS: u8 = CLASS_RXM;
    const ID: u8 = ID_SFRBX;
    const NAME: &'static str = "RXM-SFRBX";

    /// Reads the payload. Gives [`Error::Ubx`] when the payload is shorter than the 8
    /// bytes before the words or its size is not `8 + numWords * 4` (3.17.9.1). C has
    /// no such check; it uses the length of the frame (`src/rcv/ublox.c:897`).
    fn from_payload(payload: &[u8]) -> Result<Sfrbx, Error> {
        let fields = Fields::new(CLASS_RXM, ID_SFRBX, payload);
        fields.expect_min_len(HEADER_LEN)?;
        let num_words = usize::from(fields.u1(NUM_WORDS_AT)?);
        fields.expect_len(HEADER_LEN + num_words * WORD_LEN)?;
        let words = (0..num_words)
            .map(|n| fields.u4(HEADER_LEN + n * WORD_LEN))
            .collect::<Result<Vec<u32>, Error>>()?;
        Ok(Sfrbx {
            gnss_id: fields.u1(GNSS_ID_AT)?,
            sv_id: fields.u1(SV_ID_AT)?,
            sig_id: fields.u1(SIG_ID_AT)?,
            freq_id: fields.u1(FREQ_ID_AT)?,
            chn: fields.u1(CHN_AT)?,
            version: fields.u1(VERSION_AT)?,
            words,
        })
    }
}

/// Decoder of the navigation data of UBX-RXM-SFRBX messages. It keeps the state that
/// the subframes of one satellite need over time.
#[derive(Clone, Debug, Default)]
pub struct SfrbxDecoder {
    gps: GpsLnav,
}

impl SfrbxDecoder {
    /// A decoder with no data.
    pub fn new() -> SfrbxDecoder {
        SfrbxDecoder::default()
    }

    /// Takes one message. `time` is the receiver time (for example from
    /// UBX-RXM-RAWX); it resolves the 10-bit GPS week number, see
    /// [`navmsg::gps_lnav`](crate::navmsg::gps_lnav).
    ///
    /// Gives `Ok(None)` for a system other than GPS, for a satellite that the
    /// library has no number for (for example GLONASS `svId` 255), and when the
    /// subframe gives no new result. Gives [`Error::Ubx`] for a GPS satellite with
    /// fewer than 10 words (C: `raw->len<48+off`, `src/rcv/ublox.c:897-900`).
    pub fn decode(&mut self, sfrbx: &Sfrbx, time: Time) -> Result<Option<NavEvent>, Error> {
        if ids::system(sfrbx.gnss_id) != Some(System::Gps) {
            return Ok(None);
        }
        let Some(satellite) = ids::satellite(sfrbx.gnss_id, sfrbx.sv_id) else {
            return Ok(None);
        };
        let words: &[u32; WORDS_PER_SUBFRAME] = sfrbx
            .words
            .get(..WORDS_PER_SUBFRAME)
            .and_then(|words| words.try_into().ok())
            .ok_or(Error::Ubx {
                class: CLASS_RXM,
                id: ID_SFRBX,
                reason: "too few words for a GPS subframe",
            })?;
        Ok(self.gps.push(satellite, words, time))
    }
}

#[cfg(test)]
mod tests {
    use super::super::Frame;
    use super::*;
    use crate::navmsg::gps_lnav::tests::{now, sample_words};

    // Source of the payload layout: 3.17.9.1 (gnssId, svId, sigId, freqId, numWords,
    // chn, version, reserved, then numWords U4 words, little-endian). The rules of the
    // dispatch are C `decode_rxmsfrbx`, `src/rcv/ublox.c:1200-1217`, and `decode_nav`,
    // `src/rcv/ublox.c:897-900`. The words come from the encoder of `gps_lnav` tests.

    fn payload(gnss_id: u8, sv_id: u8, words: &[u32]) -> Vec<u8> {
        let mut bytes = vec![
            gnss_id,
            sv_id,
            0,
            0,
            u8::try_from(words.len()).unwrap(),
            7,
            2,
            0,
        ];
        for word in words {
            bytes.extend_from_slice(&word.to_le_bytes());
        }
        bytes
    }

    fn message(gnss_id: u8, sv_id: u8, words: &[u32]) -> Sfrbx {
        Sfrbx::from_payload(&payload(gnss_id, sv_id, words)).unwrap()
    }

    #[test]
    fn payload_fields_are_read() {
        let mut bytes = payload(0, 5, &[0x0102_0304, 0xaabb_ccdd]);
        bytes[2] = 3; // sigId
        bytes[3] = 9; // freqId
        let sfrbx = Sfrbx::from_payload(&bytes).unwrap();
        assert_eq!(
            sfrbx,
            Sfrbx {
                gnss_id: 0,
                sv_id: 5,
                sig_id: 3,
                freq_id: 9,
                chn: 7,
                version: 2,
                words: vec![0x0102_0304, 0xaabb_ccdd],
            }
        );
        // through a frame: class 0x02, id 0x13
        let frame = Frame::new(0x02, 0x13, bytes).unwrap();
        assert_eq!(frame.decode::<Sfrbx>().unwrap().unwrap(), sfrbx);
        assert!(Frame::poll(0x02, 0x15).decode::<Sfrbx>().is_none());
    }

    /// Source: 3.17.9.1: the length is `8 + numWords * 4`.
    #[test]
    fn payload_size_must_match_num_words() {
        assert!(Sfrbx::from_payload(&[]).is_err());
        assert!(Sfrbx::from_payload(&[0; 7]).is_err());
        assert_eq!(Sfrbx::from_payload(&[0; 8]).unwrap().words.len(), 0);
        let mut bytes = payload(0, 5, &[1, 2]);
        bytes.pop();
        assert!(Sfrbx::from_payload(&bytes).is_err());
        let mut bytes = payload(0, 5, &[1, 2]);
        bytes.push(0);
        assert!(Sfrbx::from_payload(&bytes).is_err());
        let mut bytes = payload(0, 5, &[1, 2]);
        bytes[4] = 3; // numWords says 3, the payload holds 2
        assert!(Sfrbx::from_payload(&bytes).is_err());
    }

    #[test]
    fn gps_words_give_an_ephemeris_and_klobuchar() {
        let (sf1, sf2, sf3, ion) = sample_words();
        let mut decoder = SfrbxDecoder::new();
        for words in [sf1, sf2] {
            assert_eq!(decoder.decode(&message(0, 5, &words), now()).unwrap(), None);
        }
        let event = decoder.decode(&message(0, 5, &sf3), now()).unwrap();
        let Some(NavEvent::Ephemeris(eph)) = event else {
            panic!("expected an ephemeris, got {event:?}");
        };
        assert_eq!(eph.satellite.to_string(), "G05");
        assert_eq!(
            (eph.iode, eph.iodc, eph.svh, eph.week),
            (0xA5, 0x2A5, 5, 2447)
        );
        // a second set of the same words gives nothing
        assert_eq!(decoder.decode(&message(0, 5, &sf3), now()).unwrap(), None);
        let event = decoder.decode(&message(0, 5, &ion), now()).unwrap();
        assert!(matches!(event, Some(NavEvent::Klobuchar(_))), "{event:?}");
    }

    /// Source: `src/rcv/ublox.c:897-900`: fewer than 10 words is an error for GPS; more
    /// words are ignored (C reads the first ten).
    #[test]
    fn too_few_words_is_an_error() {
        let (sf1, ..) = sample_words();
        let mut decoder = SfrbxDecoder::new();
        for n in 0..10 {
            let result = decoder.decode(&message(0, 5, &sf1[..n]), now());
            assert!(
                matches!(
                    result,
                    Err(Error::Ubx {
                        class: 0x02,
                        id: 0x13,
                        ..
                    })
                ),
                "{n} words: {result:?}"
            );
        }
        assert_eq!(decoder.decode(&message(0, 5, &sf1), now()).unwrap(), None);
        let mut long = sf1.to_vec();
        long.extend_from_slice(&[0xffff_ffff, 0xffff_ffff]);
        assert_eq!(decoder.decode(&message(0, 5, &long), now()).unwrap(), None);
    }

    /// Systems other than GPS and satellites without a number give `Ok(None)`: QZSS
    /// (5), GLONASS (6, also `svId` 255, `src/rcv/ublox.c:1206-1208`), Galileo (2),
    /// BeiDou (3), SBAS (1), an unknown `gnssId` 9 and a GPS `svId` 0 or 33 (C
    /// `satno` gives 0, `src/rcv/ublox.c:1205`). No error even for 2 words.
    #[test]
    fn other_systems_and_bad_satellites_give_none() {
        let (sf1, sf2, sf3, _) = sample_words();
        let mut decoder = SfrbxDecoder::new();
        for words in [sf1, sf2, sf3] {
            for (gnss_id, sv_id) in [
                (5, 1),
                (6, 255),
                (6, 3),
                (2, 4),
                (3, 6),
                (1, 120),
                (9, 1),
                (0, 0),
                (0, 33),
            ] {
                assert_eq!(
                    decoder
                        .decode(&message(gnss_id, sv_id, &words), now())
                        .unwrap(),
                    None,
                    "gnss {gnss_id} sv {sv_id}"
                );
                assert_eq!(
                    decoder
                        .decode(&message(gnss_id, sv_id, &words[..2]), now())
                        .unwrap(),
                    None
                );
            }
        }
        // the same words for GPS svId 5 still need all three subframes: nothing of the
        // calls above was stored
        let event = decoder
            .decode(&message(0, 5, &sample_words().2), now())
            .unwrap();
        assert_eq!(event, None);
    }
}
