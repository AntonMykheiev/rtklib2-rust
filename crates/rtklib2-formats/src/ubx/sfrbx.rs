// Derived from RTKLIB-EX (commit 62d4677), Copyright (c) 2007-2020, T. Takasu. BSD 2-Clause license, see LICENSE.

//! UBX-RXM-SFRBX (3.17.9 of UBX-22008968 R01).
//!
//! The message carries one subframe of broadcast navigation data that the receiver
//! decoded from one signal. [`Sfrbx`] holds the fields of the payload as they are.
//! [`SfrbxDecoder`] turns the words of GPS and QZSS LNAV subframes into an [`Ephemeris`] and
//! (GPS only) the [`Klobuchar`] values, with the decoder of [`navmsg::gps_lnav`], the words of
//! GLONASS strings into a [`GlonassEphemeris`], with the decoder of [`navmsg::glonass`],
//! the words of Galileo I/NAV pages (E1-B, `sigId` 1, and E5b-I, `sigId` 5) into an
//! [`Ephemeris`], with the decoder of [`navmsg::galileo_inav`], and the words of BeiDou D1 and
//! D2 subframes into an [`Ephemeris`], with the decoder of [`navmsg::beidou`]. SBAS gives
//! nothing yet.
//!
//! C: `decode_rxmsfrbx`, `src/rcv/ublox.c:1189-1246`. C returns an error for a
//! system that it does not know (`src/rcv/ublox.c:1200-1203`) and for a satellite
//! number that is not valid (`src/rcv/ublox.c:1205-1211`), and `0` for the GLONASS
//! `svId` 255 (`src/rcv/ublox.c:1206-1208`). This decoder gives `Ok(None)` for
//! all of them: the message is well formed and has no navigation result. The same
//! holds for a subframe id outside 1 to 5, where C returns -1
//! (`src/rcv/ublox.c:909-912`), for a GLONASS string with a wrong Hamming code or a
//! string number outside 1 to 15 (`src/rcv/ublox.c:1127-1135`, KG2 of
//! [`navmsg::glonass`]), and for a Galileo page with wrong even/odd bits, a wrong CRC or
//! an SVID that is not the satellite of the message (`src/rcv/ublox.c:948-951`, `957-960`,
//! `975-978`, KE1 of [`navmsg::galileo_inav`]). An error is given only for a malformed
//! message: a wrong payload size, fewer than 10 words for a GPS satellite (C: -1 too,
//! `src/rcv/ublox.c:897-900`), fewer than 4 words for a GLONASS satellite (C: -1 too,
//! `src/rcv/ublox.c:1119-1122`), or fewer than 8 words for a Galileo satellite (C: -1 too,
//! `src/rcv/ublox.c:934-937`, and for F/NAV `src/rcv/ublox.c:1000-1003`), fewer than 10
//! words for a BeiDou satellite (C: -1 too, `src/rcv/ublox.c:1054-1057`), or fewer than 9 words
//! for a QZSS satellite (the GPS length test, `src/rcv/ublox.c:897-900`; exactly 9 words give
//! `Ok(None)`, KQ2 below). GLONASS goes to
//! `decode_gnav` with `freqId` (`src/rcv/ublox.c:1242`); the channel number is
//! `freqId - 7` (`src/rcv/ublox.c:1150`).
//!
//! Galileo: the signal E6 (`sigId` 8) gives `Ok(None)` before the length is checked (C
//! returns 0, `src/rcv/ublox.c:1220-1224`). The signal E5a (`sigId` 3) is F/NAV, which this
//! decoder does not decode: `Ok(None)` (KE2 of [`navmsg::galileo_inav`]; C
//! `decode_fnav`, `src/rcv/ublox.c:1225-1228`). Every other `sigId` goes to the I/NAV
//! decoder (`src/rcv/ublox.c:1229`). The pages of E1-B and of E5b-I of one satellite share
//! one buffer, as in C. The message UBX-TRK-SFRBX (C `decode_trksfrbx`,
//! `src/rcv/ublox.c:1266-1270`) has no decoder in this library.
//!
//! BeiDou: the signals B1C (`sigId` 6) and B2a (`sigId` 8) give `Ok(None)` before the length is
//! checked (C returns 0, `src/rcv/ublox.c:1231-1240`); every other `sigId` goes to the decoder
//! of [`navmsg::beidou`] (`src/rcv/ublox.c:1241`), and the subframes of B1I and B2I of one
//! satellite share one buffer, as in C. A subframe id outside 1 to 5 gives `Ok(None)` where C
//! returns -1 (KB4 of [`navmsg::beidou`], `src/rcv/ublox.c:1062-1065`). The decoder needs no
//! receiver time for BeiDou.
//!
//! QZSS: the satellite number is `svId + 192` (`src/rcv/ublox.c:1204`) and the message goes to
//! the GPS decoder (`src/rcv/ublox.c:1218`). A message of exactly 9 words (the frame length 52,
//! the signal L1S) gives `Ok(None)`: C sends it to the SBAS decoder (KQ2 of
//! [`navmsg::gps_lnav`], `src/rcv/ublox.c:1212-1215`, `1448`).
//!
//! [`Ephemeris`]: rtklib2_core::ephemeris::Ephemeris
//! [`GlonassEphemeris`]: rtklib2_core::ephemeris::GlonassEphemeris
//! [`navmsg::glonass`]: crate::navmsg::glonass
//! [`navmsg::galileo_inav`]: crate::navmsg::galileo_inav
//! [`Klobuchar`]: rtklib2_core::atmos::Klobuchar
//! [`navmsg::gps_lnav`]: crate::navmsg::gps_lnav
//! [`navmsg::beidou`]: crate::navmsg::beidou

use rtklib2_core::sat::System;
use rtklib2_core::time::Time;

use super::Message;
use super::frame::Fields;
use super::ids;
use crate::Error;
use crate::navmsg::beidou::{BeidouNav, WORDS_PER_SUBFRAME as WORDS_PER_BEIDOU_SUBFRAME};
use crate::navmsg::galileo_inav::{GalileoInav, WORDS_PER_PAGE};
use crate::navmsg::glonass::{GlonassNav, WORDS_PER_STRING};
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

/// The `freqId` of a GLONASS message is the frequency slot plus 7 (3.17.9.1; C:
/// `geph.frq=frq-7`, `src/rcv/ublox.c:1150`).
const GLONASS_FREQ_ID_OFFSET: i32 = 7;

/// The `sigId` of Galileo E5a (F/NAV): C `U1(p + 2) == 3`, `src/rcv/ublox.c:1225`.
const GALILEO_SIG_ID_E5A: u8 = 3;

/// The `sigId` of Galileo E6-B (E6 CNAV): C `U1(p + 2) == 8`, `src/rcv/ublox.c:1220`.
const GALILEO_SIG_ID_E6B: u8 = 8;

/// The `sigId` of BeiDou B1C (B-CNAV1): C `U1(p + 2) == 6`, `src/rcv/ublox.c:1231`.
const BEIDOU_SIG_ID_B1C: u8 = 6;

/// The `sigId` of BeiDou B2a (B-CNAV2): C `U1(p + 2) == 8`, `src/rcv/ublox.c:1236`.
const BEIDOU_SIG_ID_B2A: u8 = 8;

/// The number of words of a QZSS message that C sends to the SBAS decoder: the frame length 52
/// is 16 bytes plus 9 words (C: `raw->len==52`, `src/rcv/ublox.c:1212`; the length is the
/// payload length plus 8, `src/rcv/ublox.c:1448`; the payload is 8 bytes plus the words).
const QZSS_L1S_WORDS: usize = 9;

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
    glonass: GlonassNav,
    galileo: GalileoInav,
    beidou: BeidouNav,
}

impl SfrbxDecoder {
    /// A decoder with no data.
    pub fn new() -> SfrbxDecoder {
        SfrbxDecoder::default()
    }

    /// Takes one message. `time` is the receiver time (for example from
    /// UBX-RXM-RAWX); it resolves the 10-bit GPS week number, see
    /// [`navmsg::gps_lnav`](crate::navmsg::gps_lnav), and gives the UTC day of a GLONASS
    /// record, see [`navmsg::glonass`](crate::navmsg::glonass) (C: `raw->time`). A Galileo
    /// page does not use it: the times of its record come from the GST week of the page. A
    /// BeiDou subframe does not use it either: the BeiDou week has 13 bits.
    ///
    /// Gives `Ok(None)` for a system other than GPS, QZSS, GLONASS, Galileo and BeiDou, for a
    /// satellite that the library has no number for (for example GLONASS `svId` 255), and when the
    /// subframe, string or page gives no new result. This includes a GLONASS string with a
    /// wrong Hamming code or a string number outside 1 to 15 (`src/rcv/ublox.c:1127-1135`,
    /// where C returns -1; KG2 of [`navmsg::glonass`](crate::navmsg::glonass)), a Galileo
    /// page with wrong even/odd bits, a wrong CRC or an SVID that is not the satellite of the
    /// message (C returns -1; KE1 of [`navmsg::galileo_inav`](crate::navmsg::galileo_inav)),
    /// a Galileo message of E6 (`sigId` 8, before the length is checked,
    /// `src/rcv/ublox.c:1220-1224`) and a Galileo message of E5a (`sigId` 3, F/NAV, which is
    /// not decoded: KE2 of [`navmsg::galileo_inav`](crate::navmsg::galileo_inav)), a BeiDou
    /// message of B1C or B2a (`sigId` 6 and 8, before the length is checked,
    /// `src/rcv/ublox.c:1231-1240`), a BeiDou subframe with an id outside 1 to 5 and the other
    /// cases of KB3 and KB4 of [`navmsg::beidou`](crate::navmsg::beidou), a QZSS message of
    /// exactly 9 words (KQ2 of [`navmsg::gps_lnav`](crate::navmsg::gps_lnav), checked after the
    /// satellite, `src/rcv/ublox.c:1205-1215`) and the ionosphere page of a QZSS satellite
    /// (KQ1). Gives
    /// [`Error::Ubx`] for a GPS satellite with fewer than 10 words (C: `raw->len<48+off`,
    /// `src/rcv/ublox.c:897-900`), for a GLONASS satellite with fewer than 4 words (C:
    /// `raw->len<24+off`, `src/rcv/ublox.c:1119-1122`) and for a Galileo satellite with fewer
    /// than 8 words (C: `raw->len<40+off`, `src/rcv/ublox.c:934-937`; for E5a
    /// `src/rcv/ublox.c:1000-1003`), for a BeiDou satellite with fewer than 10 words (C:
    /// `raw->len<48+off`, `src/rcv/ublox.c:1054-1057`) and for a QZSS satellite with fewer than
    /// 9 words (the GPS length test, `src/rcv/ublox.c:897-900`; 9 words give `Ok(None)`, KQ2);
    /// more words are ignored.
    pub fn decode(&mut self, sfrbx: &Sfrbx, time: Time) -> Result<Option<NavEvent>, Error> {
        let Some(system) = ids::system(sfrbx.gnss_id) else {
            return Ok(None);
        };
        if !matches!(
            system,
            System::Gps | System::Qzss | System::Glonass | System::Galileo | System::BeiDou
        ) {
            return Ok(None);
        }
        let Some(satellite) = ids::satellite(sfrbx.gnss_id, sfrbx.sv_id) else {
            return Ok(None);
        };
        // A QZSS message of 9 words is L1S: C sends it to the SBAS decoder, after the
        // satellite test (`src/rcv/ublox.c:1205-1215`, KQ2).
        if system == System::Qzss && sfrbx.words.len() == QZSS_L1S_WORDS {
            return Ok(None);
        }
        if system == System::BeiDou {
            // B1C and B2a give 0 before the length test (`src/rcv/ublox.c:1231-1240`).
            if sfrbx.sig_id == BEIDOU_SIG_ID_B1C || sfrbx.sig_id == BEIDOU_SIG_ID_B2A {
                return Ok(None);
            }
            let words: &[u32; WORDS_PER_BEIDOU_SUBFRAME] = sfrbx
                .words
                .get(..WORDS_PER_BEIDOU_SUBFRAME)
                .and_then(|words| words.try_into().ok())
                .ok_or(Error::Ubx {
                    class: CLASS_RXM,
                    id: ID_SFRBX,
                    reason: "too few words for a BeiDou subframe",
                })?;
            return Ok(self.beidou.push(satellite, words));
        }
        if system == System::Galileo {
            // E6 gives 0 before the length test (`src/rcv/ublox.c:1220-1224`).
            if sfrbx.sig_id == GALILEO_SIG_ID_E6B {
                return Ok(None);
            }
            let words: &[u32; WORDS_PER_PAGE] = sfrbx
                .words
                .get(..WORDS_PER_PAGE)
                .and_then(|words| words.try_into().ok())
                .ok_or(Error::Ubx {
                    class: CLASS_RXM,
                    id: ID_SFRBX,
                    reason: "too few words for a Galileo page",
                })?;
            if sfrbx.sig_id == GALILEO_SIG_ID_E5A {
                return Ok(None);
            }
            return Ok(self.galileo.push(satellite, words));
        }
        if system == System::Glonass {
            let words: &[u32; WORDS_PER_STRING] = sfrbx
                .words
                .get(..WORDS_PER_STRING)
                .and_then(|words| words.try_into().ok())
                .ok_or(Error::Ubx {
                    class: CLASS_RXM,
                    id: ID_SFRBX,
                    reason: "too few words for a GLONASS string",
                })?;
            let channel = i32::from(sfrbx.freq_id) - GLONASS_FREQ_ID_OFFSET;
            return Ok(self.glonass.push(satellite, words, channel, time));
        }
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
    use crate::navmsg::beidou::tests::{d1_sample, d2_sample};
    use crate::navmsg::galileo_inav::tests::pages_in_order as galileo_pages;
    use crate::navmsg::glonass::tests::sample_words as glonass_words;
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

    /// Systems that have no decoder here and satellites without a number give
    /// `Ok(None)`: GLONASS `svId` 255 (`src/rcv/ublox.c:1206-1208`) and 28 (C `satno` gives
    /// 0, `src/rcv/ublox.c:1205`), SBAS (1), an unknown `gnssId` 9, a GPS `svId` 0 or 33, a
    /// Galileo `svId` 0 or 37, a QZSS `svId` 0 (the PRN 192) or 11 (the PRN 203) and a BeiDou
    /// `svId` 0 or 51 (also `satno` 0). No error even for 2 words: the satellite check comes
    /// before the length check (`src/rcv/ublox.c:1205-1211` before `src/rcv/ublox.c:1119`,
    /// `src/rcv/ublox.c:934`, `src/rcv/ublox.c:1054` and `src/rcv/ublox.c:897`).
    #[test]
    fn other_systems_and_bad_satellites_give_none() {
        let (sf1, sf2, sf3, _) = sample_words();
        let mut decoder = SfrbxDecoder::new();
        for words in [sf1, sf2, sf3] {
            for (gnss_id, sv_id) in [
                (5, 0),
                (5, 11),
                (6, 255),
                (6, 28),
                (2, 0),
                (2, 37),
                (3, 0),
                (3, 51),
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

    /// A message of a GLONASS string with `freqId` and `sigId`.
    fn glonass_message(sv_id: u8, sig_id: u8, freq_id: u8, words: &[u32]) -> Sfrbx {
        let mut sfrbx = message(6, sv_id, words);
        sfrbx.sig_id = sig_id;
        sfrbx.freq_id = freq_id;
        sfrbx
    }

    /// The channel is `freqId - 7` (3.17.9.1; C `geph.frq=frq-7`,
    /// `src/rcv/ublox.c:1150`): `freqId` 0 gives -7 and 13 gives 6.
    #[test]
    fn glonass_words_give_an_ephemeris_with_the_channel() {
        for (freq_id, channel) in [(0, -7), (7, 0), (13, 6)] {
            let mut decoder = SfrbxDecoder::new();
            let mut events = Vec::new();
            for words in glonass_words(5) {
                let sfrbx = glonass_message(5, 0, freq_id, &words);
                events.push(decoder.decode(&sfrbx, now()).unwrap());
            }
            assert!(events[..3].iter().all(Option::is_none));
            let Some(NavEvent::GlonassEphemeris(eph)) = &events[3] else {
                panic!("expected a GLONASS ephemeris, got {:?}", events[3]);
            };
            assert_eq!(eph.satellite.to_string(), "R05");
            assert_eq!(eph.channel, channel);
            // the same strings again give nothing
            for words in glonass_words(5) {
                let sfrbx = glonass_message(5, 0, freq_id, &words);
                assert_eq!(decoder.decode(&sfrbx, now()).unwrap(), None);
            }
        }
    }

    /// Source: `src/rcv/ublox.c:1119-1122`: fewer than 4 words is an error for GLONASS;
    /// more words are ignored (C reads the first four words).
    #[test]
    fn too_few_glonass_words_is_an_error() {
        let strings = glonass_words(5);
        let mut decoder = SfrbxDecoder::new();
        for n in 0..4 {
            let result = decoder.decode(&glonass_message(5, 0, 7, &strings[0][..n]), now());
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
        // five words: the first four are read, the fifth is ignored
        let mut events = Vec::new();
        for words in strings {
            let mut long = words.to_vec();
            long.push(0xffff_ffff);
            events.push(
                decoder
                    .decode(&glonass_message(5, 0, 7, &long), now())
                    .unwrap(),
            );
        }
        assert!(matches!(events[3], Some(NavEvent::GlonassEphemeris(_))));
    }

    /// The `svId` that u-blox gives for a GLONASS satellite whose slot it does not know
    /// (`src/rcv/ublox.c:1206-1208`).
    const SV_ID_UNKNOWN_GLONASS: u8 = u8::MAX;

    /// The unknown GLONASS satellite `svId` 255 is no error, also with 2 words
    /// (`src/rcv/ublox.c:1206-1208`).
    #[test]
    fn glonass_sv_id_255_gives_none_without_an_error() {
        let strings = glonass_words(5);
        let mut decoder = SfrbxDecoder::new();
        assert_eq!(
            decoder
                .decode(
                    &glonass_message(SV_ID_UNKNOWN_GLONASS, 0, 7, &strings[0][..2]),
                    now()
                )
                .unwrap(),
            None
        );
        assert_eq!(
            decoder
                .decode(
                    &glonass_message(SV_ID_UNKNOWN_GLONASS, 0, 7, &strings[0]),
                    now()
                )
                .unwrap(),
            None
        );
    }

    /// The strings of the signals L1OF (`sigId` 0) and L2OF (`sigId` 2) of one satellite
    /// share the buffer, as in C (the buffer is per satellite, `src/rcv/ublox.c:1137`).
    #[test]
    fn glonass_strings_of_two_signals_share_the_state() {
        let strings = glonass_words(5);
        let mut decoder = SfrbxDecoder::new();
        let mut events = Vec::new();
        for (words, sig_id) in strings.iter().zip([0, 0, 2, 2]) {
            events.push(
                decoder
                    .decode(&glonass_message(5, sig_id, 7, words), now())
                    .unwrap(),
            );
        }
        assert!(events[..3].iter().all(Option::is_none));
        assert!(matches!(events[3], Some(NavEvent::GlonassEphemeris(_))));
    }
    /// A message of a Galileo page with `sigId`.
    fn galileo_message(sv_id: u8, sig_id: u8, words: &[u32]) -> Sfrbx {
        let mut sfrbx = message(2, sv_id, words);
        sfrbx.sig_id = sig_id;
        sfrbx
    }

    /// The results of the six pages of a Galileo satellite (the order 1, 2, 3, 4, 6, 5 of
    /// `navmsg::galileo_inav`), each with its `sigId`.
    fn galileo_results(
        decoder: &mut SfrbxDecoder,
        sv_id: u8,
        sig_ids: [u8; 6],
    ) -> Vec<Result<Option<NavEvent>, Error>> {
        galileo_pages('b', u64::from(sv_id))
            .iter()
            .zip(sig_ids)
            .map(|(words, sig_id)| decoder.decode(&galileo_message(sv_id, sig_id, words), now()))
            .collect()
    }

    /// E1-B (`sigId` 1) and E5b-I (`sigId` 5) give the event at the word 5 (C
    /// `src/rcv/ublox.c:1229`); the same pages with another `sigId` of I/NAV are decoded in
    /// the same way (C decodes every `sigId` other than 3 and 8 as I/NAV).
    #[test]
    fn galileo_pages_of_e1b_and_e5b_give_an_ephemeris() {
        for sig_id in [1, 5, 0] {
            let mut decoder = SfrbxDecoder::new();
            let results = galileo_results(&mut decoder, 5, [sig_id; 6]);
            assert!(results[..5].iter().all(|result| matches!(result, Ok(None))));
            let Ok(Some(NavEvent::Ephemeris(eph))) = &results[5] else {
                panic!("expected a Galileo ephemeris, got {:?}", results[5]);
            };
            assert_eq!(eph.satellite.to_string(), "E05");
            assert_eq!(eph.code, 513);
        }
    }

    /// The words of E1-B and of E5b-I of one satellite share one buffer, as in C
    /// (`raw->subfrm[sat-1]`, `src/rcv/ublox.c:967`): the words 1 to 3 come on `sigId` 1 and
    /// the words 4, 6 and 5 on `sigId` 5, and give one event.
    #[test]
    fn galileo_pages_of_two_signals_share_the_state() {
        let mut decoder = SfrbxDecoder::new();
        let results = galileo_results(&mut decoder, 5, [1, 1, 1, 5, 5, 5]);
        assert!(results[..5].iter().all(|result| matches!(result, Ok(None))));
        assert!(matches!(results[5], Ok(Some(NavEvent::Ephemeris(_)))));
    }

    /// E5a (`sigId` 3, F/NAV) with 8 words gives `Ok(None)` for every page, also the one that
    /// would complete a record on another signal (KE2, C `src/rcv/ublox.c:1225-1228`); E6
    /// (`sigId` 8) gives `Ok(None)` for every page too (C `src/rcv/ublox.c:1220-1224`), and
    /// also for 2 words, because C tests the signal before the length.
    #[test]
    fn galileo_e5a_and_e6_give_none() {
        for sig_id in [3, 8] {
            let mut decoder = SfrbxDecoder::new();
            let results = galileo_results(&mut decoder, 5, [sig_id; 6]);
            assert!(results.iter().all(|result| matches!(result, Ok(None))));
            // the state of the decoder is empty: the word 5 alone gives nothing on I/NAV
            let pages = galileo_pages('b', 5);
            assert!(matches!(
                decoder.decode(&galileo_message(5, 1, &pages[5]), now()),
                Ok(None)
            ));
        }
        let mut decoder = SfrbxDecoder::new();
        let pages = galileo_pages('b', 5);
        assert!(matches!(
            decoder.decode(&galileo_message(5, 8, &pages[0][..2]), now()),
            Ok(None)
        ));
    }

    /// Source: `src/rcv/ublox.c:934-937` (and `src/rcv/ublox.c:1000-1003` for E5a): fewer
    /// than 8 words is an error for a Galileo satellite; more words are ignored (C reads the
    /// first eight).
    #[test]
    fn too_few_galileo_words_is_an_error() {
        let pages = galileo_pages('b', 5);
        let mut decoder = SfrbxDecoder::new();
        for sig_id in [1, 5, 3] {
            for n in 0..8 {
                let result = decoder.decode(&galileo_message(5, sig_id, &pages[0][..n]), now());
                assert!(
                    matches!(
                        result,
                        Err(Error::Ubx {
                            class: 0x02,
                            id: 0x13,
                            ..
                        })
                    ),
                    "sigId {sig_id}, {n} words: {result:?}"
                );
            }
        }
        // nine words: the first eight are read, the ninth is ignored (a decoder that took
        // the last eight would see a wrong page)
        let mut results = Vec::new();
        for words in pages {
            let mut long = words.to_vec();
            long.push(0xffff_ffff);
            results.push(decoder.decode(&galileo_message(5, 1, &long), now()));
        }
        assert!(matches!(results[5], Ok(Some(NavEvent::Ephemeris(_)))));
    }

    /// A Galileo `svId` of 0 or 37 gives `Ok(None)` for a full page and for 2 words
    /// (`src/rcv/ublox.c:1205-1211`).
    #[test]
    fn galileo_sv_id_outside_1_to_36_gives_none() {
        let pages = galileo_pages('b', 5);
        let mut decoder = SfrbxDecoder::new();
        for sv_id in [0, 37] {
            for words in [&pages[5][..], &pages[5][..2]] {
                assert!(matches!(
                    decoder.decode(&galileo_message(sv_id, 1, words), now()),
                    Ok(None)
                ));
            }
        }
    }

    /// A message of BeiDou with the `sigId`.
    fn beidou_message(sv_id: u8, sig_id: u8, words: &[u32]) -> Sfrbx {
        let mut sfrbx = message(3, sv_id, words);
        sfrbx.sig_id = sig_id;
        sfrbx
    }

    /// Outcome rule A8: `gnssId` 3 with `sigId` 0 and the D1 words gives the event at the
    /// subframe 3 (C `decode_cnav`, `src/rcv/ublox.c:1241`); a GEO `svId` 3 with the D2 pages
    /// gives the event at the page 10; the same frames on `sigId` 2 give no second event, and
    /// the subframes of two signals share one buffer (C has one buffer for each satellite).
    #[test]
    fn beidou_words_give_an_ephemeris() {
        let [sf1, sf2, sf3] = d1_sample();
        let mut decoder = SfrbxDecoder::new();
        for words in [sf1, sf2] {
            assert!(matches!(
                decoder.decode(&beidou_message(8, 0, &words), now()),
                Ok(None)
            ));
        }
        let event = decoder.decode(&beidou_message(8, 0, &sf3), now()).unwrap();
        let Some(NavEvent::Ephemeris(eph)) = event else {
            panic!("expected an ephemeris, got {event:?}");
        };
        assert_eq!(eph.satellite.to_string(), "C08");
        assert_eq!((eph.flag, eph.code), (1, 0));
        // the same frames on `sigId` 2 give no second event
        for words in [sf1, sf2, sf3] {
            assert!(matches!(
                decoder.decode(&beidou_message(8, 2, &words), now()),
                Ok(None)
            ));
        }
        // one buffer: the subframes 1 and 2 on `sigId` 0 and the subframe 3 on `sigId` 2
        let mut decoder = SfrbxDecoder::new();
        for words in [sf1, sf2] {
            assert!(matches!(
                decoder.decode(&beidou_message(8, 0, &words), now()),
                Ok(None)
            ));
        }
        let event = decoder.decode(&beidou_message(8, 2, &sf3), now()).unwrap();
        assert!(matches!(event, Some(NavEvent::Ephemeris(_))));
        // D2: the GEO `svId` 3
        let pages = d2_sample();
        let mut decoder = SfrbxDecoder::new();
        for words in &pages[..9] {
            assert!(matches!(
                decoder.decode(&beidou_message(3, 0, words), now()),
                Ok(None)
            ));
        }
        let event = decoder
            .decode(&beidou_message(3, 0, &pages[9]), now())
            .unwrap();
        let Some(NavEvent::Ephemeris(eph)) = event else {
            panic!("expected an ephemeris, got {event:?}");
        };
        assert_eq!((eph.satellite.to_string().as_str(), eph.flag), ("C03", 2));
    }

    /// Outcome rule A8: B1C (`sigId` 6) and B2a (`sigId` 8) give `Ok(None)` for 2 words and
    /// for the 10 words that would give a record on another signal (C
    /// `src/rcv/ublox.c:1231-1240`, before the length test), and nothing is stored.
    #[test]
    fn beidou_b1c_and_b2a_give_none() {
        let [sf1, sf2, sf3] = d1_sample();
        for sig_id in [6, 8] {
            let mut decoder = SfrbxDecoder::new();
            for words in [sf1, sf2, sf3] {
                assert!(matches!(
                    decoder.decode(&beidou_message(8, sig_id, &words[..2]), now()),
                    Ok(None)
                ));
                assert!(matches!(
                    decoder.decode(&beidou_message(8, sig_id, &words), now()),
                    Ok(None)
                ));
            }
            // nothing was stored: the subframe 3 alone gives nothing
            assert!(matches!(
                decoder.decode(&beidou_message(8, 0, &sf3), now()),
                Ok(None)
            ));
        }
    }

    /// Source: `src/rcv/ublox.c:1054-1057`: fewer than 10 words is an error for BeiDou; more
    /// words are ignored (C reads the first ten).
    #[test]
    fn too_few_beidou_words_is_an_error() {
        let [sf1, sf2, sf3] = d1_sample();
        let mut decoder = SfrbxDecoder::new();
        for n in 0..10 {
            let result = decoder.decode(&beidou_message(8, 0, &sf1[..n]), now());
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
        // eleven words: the first ten are read, the last is ignored
        let mut results = Vec::new();
        for words in [sf1, sf2, sf3] {
            let mut long = words.to_vec();
            long.push(u32::MAX);
            results.push(decoder.decode(&beidou_message(8, 0, &long), now()));
        }
        assert!(matches!(results[2], Ok(Some(NavEvent::Ephemeris(_)))));
    }

    /// A message of QZSS.
    fn qzss_message(sv_id: u8, words: &[u32]) -> Sfrbx {
        message(5, sv_id, words)
    }

    /// Outcome rule A8, QZSS: `gnssId` 5 `svId` 1 with the words of the GPS tests gives a record
    /// of `Satellite::new(System::Qzss, 193)` (C `decode_nav`, `src/rcv/ublox.c:1218`); 9 words
    /// give `Ok(None)` (L1S, KQ2, `src/rcv/ublox.c:1212-1215`); 0 to 8 words give an error; the
    /// ionosphere page gives `Ok(None)` (KQ1); more words are ignored.
    #[test]
    fn qzss_words_give_an_ephemeris() {
        let (sf1, sf2, sf3, ion) = sample_words();
        let mut decoder = SfrbxDecoder::new();
        for words in [sf1, sf2] {
            assert!(matches!(
                decoder.decode(&qzss_message(1, &words), now()),
                Ok(None)
            ));
        }
        let event = decoder.decode(&qzss_message(1, &sf3), now()).unwrap();
        let Some(NavEvent::Ephemeris(eph)) = event else {
            panic!("expected an ephemeris, got {event:?}");
        };
        assert_eq!(eph.satellite.to_string(), "J01");
        assert_eq!(eph.satellite.prn(), 193);
        assert_eq!((eph.iode, eph.iodc, eph.week), (0xA5, 0x2A5, 2447));
        assert!(matches!(
            decoder.decode(&qzss_message(1, &sf3), now()),
            Ok(None)
        ));
        assert!(matches!(
            decoder.decode(&qzss_message(1, &ion), now()),
            Ok(None)
        ));
        // eleven words: the first ten are read
        let mut decoder = SfrbxDecoder::new();
        for words in [sf1, sf2, sf3] {
            let mut long = words.to_vec();
            long.push(u32::MAX);
            let result = decoder.decode(&qzss_message(1, &long), now()).unwrap();
            assert_eq!(result.is_some(), words == sf3);
        }
    }

    /// QZSS with 9 words gives `Ok(None)` also for the words that make a record with 10 words
    /// (the frame length 52, KQ2), and stores nothing; 0 to 8 words give an error, and `svId`
    /// 0 and 11 give `Ok(None)` (the PRN 192 and 203 have no satellite number).
    #[test]
    fn qzss_l1s_and_short_messages() {
        let (sf1, sf2, sf3, _) = sample_words();
        let mut decoder = SfrbxDecoder::new();
        for words in [sf1, sf2, sf3] {
            assert!(matches!(
                decoder.decode(&qzss_message(1, &words[..9]), now()),
                Ok(None)
            ));
            for n in 0..9 {
                let result = decoder.decode(&qzss_message(1, &words[..n]), now());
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
        }
        // nothing was stored by the calls above
        assert!(matches!(
            decoder.decode(&qzss_message(1, &sf3), now()),
            Ok(None)
        ));
        for sv_id in [0, 11] {
            for words in [&sf1[..], &sf1[..2]] {
                assert!(matches!(
                    decoder.decode(&qzss_message(sv_id, words), now()),
                    Ok(None)
                ));
            }
        }
    }
}
