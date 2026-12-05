//! UBX-MON-VER and UBX-MON-RF (3.14.15 and 3.14.9 of UBX-22008968 R01).
//!
//! The C reference does not decode these messages. [`MonVer`] gives the software,
//! the hardware and the extension strings of the receiver; [`MonRf`] gives the
//! state of the RF blocks (jamming, antenna).

use super::Message;
use super::frame::Fields;
use crate::Error;

/// Class of the UBX-MON messages (3.14).
const CLASS_MON: u8 = 0x0a;

/// Id of UBX-MON-VER (3.14.15).
const ID_VER: u8 = 0x04;

/// Id of UBX-MON-RF (3.14.9).
const ID_RF: u8 = 0x38;

/// Byte offset of `swVersion` in UBX-MON-VER (3.14.15.1).
const SW_VERSION_AT: usize = 0;

/// Size of `swVersion`, `CH[30]` (3.14.15.1).
const SW_VERSION_LEN: usize = 30;

/// Byte offset of `hwVersion` in UBX-MON-VER (3.14.15.1).
const HW_VERSION_AT: usize = 30;

/// Size of `hwVersion`, `CH[10]` (3.14.15.1).
const HW_VERSION_LEN: usize = 10;

/// Size of the fixed part of UBX-MON-VER, and the offset of the first extension
/// (3.14.15.1: length 40 + N·30).
const VER_FIXED_LEN: usize = 40;

/// Size of one extension string, `CH[30]` (3.14.15.1).
const EXTENSION_LEN: usize = 30;

/// Byte offset of `version` in UBX-MON-RF (3.14.9.1).
const RF_VERSION_AT: usize = 0;

/// Byte offset of `nBlocks` in UBX-MON-RF (3.14.9.1).
const RF_N_BLOCKS_AT: usize = 1;

/// The message version of UBX-MON-RF that this decoder reads (3.14.9.1).
const RF_VERSION: u8 = 0x00;

/// Size of the fixed part of UBX-MON-RF, and the offset of the first block
/// (3.14.9.1: length 4 + nBlocks·24).
const RF_FIXED_LEN: usize = 4;

/// Size of one RF block (3.14.9.1).
const RF_BLOCK_LEN: usize = 24;

/// Offset of `blockId` in an RF block (3.14.9.1: 4 + n·24).
const BLOCK_ID_AT: usize = 0;

/// Offset of `flags` in an RF block (3.14.9.1: 5 + n·24).
const FLAGS_AT: usize = 1;

/// Mask of `jammingState`, bits 1..0 of `flags` (3.14.9.1).
const JAMMING_STATE_MASK: u8 = 0x03;

/// Offset of `antStatus` in an RF block (3.14.9.1: 6 + n·24).
const ANT_STATUS_AT: usize = 2;

/// Offset of `antPower` in an RF block (3.14.9.1: 7 + n·24).
const ANT_POWER_AT: usize = 3;

/// Offset of `postStatus` in an RF block (3.14.9.1: 8 + n·24).
const POST_STATUS_AT: usize = 4;

/// Offset of `noisePerMS` in an RF block (3.14.9.1: 16 + n·24).
const NOISE_PER_MS_AT: usize = 12;

/// Offset of `agcCnt` in an RF block (3.14.9.1: 18 + n·24).
const AGC_CNT_AT: usize = 14;

/// Offset of `cwSuppression` in an RF block (3.14.9.1: 20 + n·24).
const CW_SUPPRESSION_AT: usize = 16;

/// Offset of `ofsI` in an RF block (3.14.9.1: 21 + n·24).
const OFS_I_AT: usize = 17;

/// Offset of `magI` in an RF block (3.14.9.1: 22 + n·24).
const MAG_I_AT: usize = 18;

/// Offset of `ofsQ` in an RF block (3.14.9.1: 23 + n·24).
const OFS_Q_AT: usize = 19;

/// Offset of `magQ` in an RF block (3.14.9.1: 24 + n·24).
const MAG_Q_AT: usize = 20;

/// Reads a nul-terminated string out of a fixed field: the text ends at the first
/// zero byte or at the end of the field. Bytes that are not valid UTF-8 become the
/// replacement character.
fn text(field: &[u8]) -> String {
    let end = field.iter().position(|&b| b == 0).unwrap_or(field.len());
    String::from_utf8_lossy(&field[..end]).into_owned()
}

/// UBX-MON-VER (0x0a 0x04, 3.14.15): receiver and software version.
///
/// ```
/// use rtklib2_formats::ubx::{Frame, mon::MonVer};
///
/// # fn main() -> Result<(), rtklib2_formats::Error> {
/// // A small reply: 30 bytes of software version, 10 bytes of hardware version and
/// // one extension of 30 bytes. Every text field ends with zero bytes.
/// let mut payload = vec![0u8; 70];
/// payload[..4].copy_from_slice(b"SW 1");
/// payload[30..38].copy_from_slice(b"00190000");
/// payload[40..54].copy_from_slice(b"PROTVER=27.31\0");
///
/// let frame = Frame::new(0x0a, 0x04, payload)?;
/// if let Some(ver) = frame.decode::<MonVer>() {
///     assert_eq!(ver?.extension("PROTVER"), Some("27.31"));
/// }
/// # Ok(())
/// # }
/// ```
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct MonVer {
    /// Software version (`swVersion`).
    pub software: String,
    /// Hardware version (`hwVersion`), for example `00190000`.
    pub hardware: String,
    /// The extension strings, in the order of the message, for example
    /// `FWVER=HPG 1.32`, `PROTVER=27.31`, `MOD=ZED-F9P`.
    pub extensions: Vec<String>,
}

impl MonVer {
    /// The text after `KEY=` of the first extension string that starts with
    /// `KEY=`, for example `extension("PROTVER")` gives `Some("27.31")`.
    pub fn extension(&self, key: &str) -> Option<&str> {
        self.extensions.iter().find_map(|ext| {
            ext.strip_prefix(key)
                .and_then(|rest| rest.strip_prefix('='))
        })
    }
}

impl Message for MonVer {
    const CLASS: u8 = CLASS_MON;
    const ID: u8 = ID_VER;
    const NAME: &'static str = "MON-VER";

    fn from_payload(payload: &[u8]) -> Result<MonVer, Error> {
        let fields = Fields::new(CLASS_MON, ID_VER, payload);
        fields.expect_min_len(VER_FIXED_LEN)?;
        let count = (fields.len() - VER_FIXED_LEN) / EXTENSION_LEN;
        fields.expect_len(VER_FIXED_LEN + count * EXTENSION_LEN)?;
        let software = text(fields.bytes(SW_VERSION_AT, SW_VERSION_LEN)?);
        let hardware = text(fields.bytes(HW_VERSION_AT, HW_VERSION_LEN)?);
        let extensions = payload[VER_FIXED_LEN..]
            .chunks(EXTENSION_LEN)
            .map(text)
            .collect();
        Ok(MonVer {
            software,
            hardware,
            extensions,
        })
    }
}

/// Output of the jamming and interference monitor (`jammingState`, 3.14.9.1).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum JammingState {
    /// 0: unknown or the feature is disabled.
    Unknown,
    /// 1: ok, no significant jamming.
    Ok,
    /// 2: warning, interference is visible but the fix is ok.
    Warning,
    /// 3: critical, interference is visible and there is no fix.
    Critical,
}

impl JammingState {
    /// The state of the two bits of `jammingState`; higher bits are ignored.
    fn from_bits(bits: u8) -> JammingState {
        match bits & JAMMING_STATE_MASK {
            1 => JammingState::Ok,
            2 => JammingState::Warning,
            3 => JammingState::Critical,
            _ => JammingState::Unknown,
        }
    }
}

/// State of the antenna supervisor (`antStatus`, 3.14.9.1).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AntennaStatus {
    /// 0x00: init.
    Init,
    /// 0x01: do not know.
    DontKnow,
    /// 0x02: ok.
    Ok,
    /// 0x03: short circuit.
    Short,
    /// 0x04: open circuit.
    Open,
    /// A value that the standard does not list.
    Other(u8),
}

impl AntennaStatus {
    fn from_code(code: u8) -> AntennaStatus {
        match code {
            0x00 => AntennaStatus::Init,
            0x01 => AntennaStatus::DontKnow,
            0x02 => AntennaStatus::Ok,
            0x03 => AntennaStatus::Short,
            0x04 => AntennaStatus::Open,
            other => AntennaStatus::Other(other),
        }
    }
}

/// Power status of the antenna (`antPower`, 3.14.9.1).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AntennaPower {
    /// 0x00: off.
    Off,
    /// 0x01: on.
    On,
    /// 0x02: do not know.
    DontKnow,
    /// A value that the standard does not list.
    Other(u8),
}

impl AntennaPower {
    fn from_code(code: u8) -> AntennaPower {
        match code {
            0x00 => AntennaPower::Off,
            0x01 => AntennaPower::On,
            0x02 => AntennaPower::DontKnow,
            other => AntennaPower::Other(other),
        }
    }
}

/// Id of an RF block (`blockId`, UBX-22008968 R01, section 3.14.9.1).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RfBlockId {
    /// 0: L1 band.
    L1,
    /// 1: L2 or L5 band, depending on the product configuration.
    L2OrL5,
    /// A value that the standard does not list.
    Other(u8),
}

impl RfBlockId {
    fn from_code(code: u8) -> RfBlockId {
        match code {
            0 => RfBlockId::L1,
            1 => RfBlockId::L2OrL5,
            other => RfBlockId::Other(other),
        }
    }
}

/// One RF block of UBX-MON-RF (3.14.9.1).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RfBlock {
    /// RF block id (`blockId`): the band of the block.
    pub block_id: RfBlockId,
    /// Output of the jamming and interference monitor.
    pub jamming: JammingState,
    /// State of the antenna supervisor.
    pub antenna_status: AntennaStatus,
    /// Power status of the antenna.
    pub antenna_power: AntennaPower,
    /// POST status word (`postStatus`).
    pub post_status: u32,
    /// Noise level as measured by the GPS core (`noisePerMS`).
    pub noise_per_ms: u16,
    /// AGC monitor (`agcCnt`), range 0 to 8191.
    pub agc_count: u16,
    /// CW interference suppression level, 0 (none) to 255 (strong)
    /// (`cwSuppression`).
    pub cw_suppression: u8,
    /// Imbalance of the I part of the complex signal (`ofsI`).
    pub offset_i: i8,
    /// Magnitude of the I part of the complex signal (`magI`).
    pub magnitude_i: u8,
    /// Imbalance of the Q part of the complex signal (`ofsQ`).
    pub offset_q: i8,
    /// Magnitude of the Q part of the complex signal (`magQ`).
    pub magnitude_q: u8,
}

/// UBX-MON-RF (0x0a 0x38, 3.14.9): RF information, one block per band.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct MonRf {
    /// The RF blocks, in the order of the message.
    pub blocks: Vec<RfBlock>,
}

impl Message for MonRf {
    const CLASS: u8 = CLASS_MON;
    const ID: u8 = ID_RF;
    const NAME: &'static str = "MON-RF";

    fn from_payload(payload: &[u8]) -> Result<MonRf, Error> {
        let fields = Fields::new(CLASS_MON, ID_RF, payload);
        fields.expect_min_len(RF_FIXED_LEN)?;
        if fields.u1(RF_VERSION_AT)? != RF_VERSION {
            return Err(fields.error("unsupported message version"));
        }
        let count = usize::from(fields.u1(RF_N_BLOCKS_AT)?);
        fields.expect_len(RF_FIXED_LEN + count * RF_BLOCK_LEN)?;
        let blocks = payload[RF_FIXED_LEN..]
            .chunks(RF_BLOCK_LEN)
            .map(|block| {
                let b = Fields::new(CLASS_MON, ID_RF, block);
                Ok(RfBlock {
                    block_id: RfBlockId::from_code(b.u1(BLOCK_ID_AT)?),
                    jamming: JammingState::from_bits(b.x1(FLAGS_AT)?),
                    antenna_status: AntennaStatus::from_code(b.u1(ANT_STATUS_AT)?),
                    antenna_power: AntennaPower::from_code(b.u1(ANT_POWER_AT)?),
                    post_status: b.u4(POST_STATUS_AT)?,
                    noise_per_ms: b.u2(NOISE_PER_MS_AT)?,
                    agc_count: b.u2(AGC_CNT_AT)?,
                    cw_suppression: b.u1(CW_SUPPRESSION_AT)?,
                    offset_i: b.i1(OFS_I_AT)?,
                    magnitude_i: b.u1(MAG_I_AT)?,
                    offset_q: b.i1(OFS_Q_AT)?,
                    magnitude_q: b.u1(MAG_Q_AT)?,
                })
            })
            .collect::<Result<Vec<_>, Error>>()?;
        Ok(MonRf { blocks })
    }
}

#[cfg(test)]
mod tests {
    use super::super::Frame;
    use super::*;

    /// A fixed text field of `size` bytes: the text, then zero bytes.
    fn field(text: &str, size: usize) -> Vec<u8> {
        let mut out = text.as_bytes().to_vec();
        out.resize(size, 0);
        out
    }

    // Source of the layout: 3.14.15.1 (swVersion CH[30], hwVersion CH[10], N times
    // extension CH[30]). Strings of the document, section 1.2 (page 16, rows with a
    // check mark in column M): `00190000`, `EXT CORE 1.00 (61b2dd)`, `ROM BASE
    // 0x118B2060`, `FWVER=HPG 1.12`, `PROTVER=34.00`, `MOD=ZED-F9P`,
    // `GPS;GLO;GAL;BDS`, `SBAS;QZSS`. Section 1.2, page 17, pairs `HPG 1.32` with
    // `EXT CORE 1.00 (0fa0ae)` and protocol 27.31. Facts of the epic RR-13 (the
    // reply of the receiver of the operator, 220 bytes, polled on 2026-12-05):
    // `FWVER=HPG 1.32`, `PROTVER=27.31`, `MOD=ZED-F9P`, hardware `00190000`.

    fn ver_payload(software: &str, extensions: &[&str]) -> Vec<u8> {
        let mut p = field(software, 30);
        p.extend(field("00190000", 10));
        for ext in extensions {
            p.extend(field(ext, 30));
        }
        p
    }

    #[test]
    fn mon_ver_document_strings() {
        let exts = [
            "ROM BASE 0x118B2060",
            "FWVER=HPG 1.12",
            "PROTVER=34.00",
            "MOD=ZED-F9P",
            "GPS;GLO;GAL;BDS",
            "SBAS;QZSS",
        ];
        let payload = ver_payload("EXT CORE 1.00 (61b2dd)", &exts);
        assert_eq!(payload.len(), 40 + 6 * 30);
        let frame = Frame::new(0x0a, 0x04, payload).unwrap();
        let ver = frame.decode::<MonVer>().unwrap().unwrap();
        assert_eq!(ver.software, "EXT CORE 1.00 (61b2dd)");
        assert_eq!(ver.hardware, "00190000");
        assert_eq!(ver.extensions, exts);
        assert_eq!(ver.extension("FWVER"), Some("HPG 1.12"));
        assert_eq!(ver.extension("MOD"), Some("ZED-F9P"));
        assert_eq!(ver.extension("ROM BASE"), None);
        assert_eq!(ver.extension("NOPE"), None);
    }

    #[test]
    fn mon_ver_receiver_of_the_operator() {
        // Page 17 of the document: `EXT CORE 1.00 (0fa0ae)` and `PROTVER` 27.31 go
        // with `HPG 1.32`. The other strings are the ones of the document list
        // above and the facts of the epic RR-13.
        let payload = ver_payload(
            "EXT CORE 1.00 (0fa0ae)",
            &[
                "ROM BASE 0x118B2060",
                "FWVER=HPG 1.32",
                "PROTVER=27.31",
                "MOD=ZED-F9P",
                "GPS;GLO;GAL;BDS",
                "SBAS;QZSS",
            ],
        );
        assert_eq!(payload.len(), 220);
        let ver = MonVer::from_payload(&payload).unwrap();
        assert_eq!(ver.software, "EXT CORE 1.00 (0fa0ae)");
        assert_eq!(ver.hardware, "00190000");
        assert_eq!(ver.extension("MOD"), Some("ZED-F9P"));
        assert_eq!(ver.extension("PROTVER"), Some("27.31"));
        assert_eq!(ver.extension("FWVER"), Some("HPG 1.32"));
        // A key that is only the start of another key does not match.
        assert_eq!(ver.extension("PROT"), None);
        assert_eq!(ver.extension("PROTVER=27"), None);
    }

    #[test]
    fn mon_ver_without_extensions() {
        let ver = MonVer::from_payload(&ver_payload("SW 1", &[])).unwrap();
        assert_eq!(ver.software, "SW 1");
        assert_eq!(ver.hardware, "00190000");
        assert!(ver.extensions.is_empty());
    }

    #[test]
    fn mon_ver_string_that_fills_its_field() {
        // 30 characters with no zero byte, and 10 characters of hardware.
        let sw = "0123456789012345678901234567AB";
        let mut p = sw.as_bytes().to_vec();
        p.extend_from_slice(b"HW12345678");
        let ext = "EXTENSION=0123456789012345678X";
        assert_eq!(ext.len(), 30);
        p.extend_from_slice(ext.as_bytes());
        let ver = MonVer::from_payload(&p).unwrap();
        assert_eq!(ver.software, sw);
        assert_eq!(ver.hardware, "HW12345678");
        assert_eq!(ver.extensions, [ext]);
        assert_eq!(ver.extension("EXTENSION"), Some("0123456789012345678X"));
    }

    #[test]
    fn mon_ver_text_ends_at_the_first_zero_and_bad_bytes_are_replaced() {
        let mut p = field("A", 30);
        p[5] = b'Z'; // after the zero byte: not part of the text
        let mut hw = field("", 10);
        hw[0] = 0xff; // not UTF-8
        hw[1] = b'x';
        p.extend(hw);
        let ver = MonVer::from_payload(&p).unwrap();
        assert_eq!(ver.software, "A");
        assert_eq!(ver.hardware, "\u{fffd}x");
    }

    #[test]
    fn mon_ver_wrong_length_is_an_error() {
        // 39 is below 40; 41 and 69 are not 40 + n * 30; 70 is correct.
        for len in [0usize, 39, 41, 69, 71, 99] {
            let frame = Frame::new(0x0a, 0x04, vec![b'a'; len]).unwrap();
            assert!(
                matches!(
                    frame.decode::<MonVer>(),
                    Some(Err(Error::Ubx {
                        class: 0x0a,
                        id: 0x04,
                        ..
                    }))
                ),
                "length {len}"
            );
        }
        assert!(MonVer::from_payload(&[b'a'; 70]).is_ok());
    }

    // Source of the layout: 3.14.9.1 (offsets 0 version, 1 nBlocks, 4 + n*24
    // blockId, 5 flags, 6 antStatus, 7 antPower, 8 postStatus U4, 16 noisePerMS
    // U2, 18 agcCnt U2, 20 cwSuppression U1, 21 ofsI I1, 22 magI U1, 23 ofsQ I1,
    // 24 magQ U1). The values are chosen by hand, each field differs.

    #[allow(clippy::too_many_arguments)]
    fn block(
        id: u8,
        flags: u8,
        ant_status: u8,
        ant_power: u8,
        post: u32,
        noise: u16,
        agc: u16,
        cw: u8,
        ofs_i: i8,
        mag_i: u8,
        ofs_q: i8,
        mag_q: u8,
    ) -> Vec<u8> {
        let mut b = vec![id, flags, ant_status, ant_power];
        b.extend(post.to_le_bytes());
        b.extend([0xee; 4]); // reserved1
        b.extend(noise.to_le_bytes());
        b.extend(agc.to_le_bytes());
        b.extend([cw, ofs_i as u8, mag_i, ofs_q as u8, mag_q]);
        b.extend([0xee; 3]); // reserved2
        assert_eq!(b.len(), 24);
        b
    }

    fn rf_payload(version: u8, blocks: &[Vec<u8>]) -> Vec<u8> {
        let mut p = vec![version, blocks.len() as u8, 0, 0];
        for b in blocks {
            p.extend(b);
        }
        p
    }

    #[test]
    fn mon_rf_two_blocks_every_field() {
        let first = block(
            0,
            0x01,
            0x02,
            0x01,
            0x0102_0304,
            87,
            4095,
            12,
            -128,
            200,
            127,
            3,
        );
        let second = block(
            1,
            0x02,
            0x04,
            0x00,
            0xdead_beef,
            65535,
            8191,
            255,
            -1,
            0,
            1,
            255,
        );
        let payload = rf_payload(0, &[first, second]);
        assert_eq!(payload.len(), 4 + 2 * 24);
        let frame = Frame::new(0x0a, 0x38, payload).unwrap();
        let rf = frame.decode::<MonRf>().unwrap().unwrap();
        assert_eq!(rf.blocks.len(), 2);
        assert_eq!(
            rf.blocks[0],
            RfBlock {
                block_id: RfBlockId::L1,
                jamming: JammingState::Ok,
                antenna_status: AntennaStatus::Ok,
                antenna_power: AntennaPower::On,
                post_status: 0x0102_0304,
                noise_per_ms: 87,
                agc_count: 4095,
                cw_suppression: 12,
                offset_i: -128,
                magnitude_i: 200,
                offset_q: 127,
                magnitude_q: 3,
            }
        );
        assert_eq!(
            rf.blocks[1],
            RfBlock {
                block_id: RfBlockId::L2OrL5,
                jamming: JammingState::Warning,
                antenna_status: AntennaStatus::Open,
                antenna_power: AntennaPower::Off,
                post_status: 0xdead_beef,
                noise_per_ms: 65535,
                agc_count: 8191,
                cw_suppression: 255,
                offset_i: -1,
                magnitude_i: 0,
                offset_q: 1,
                magnitude_q: 255,
            }
        );
    }

    #[test]
    fn mon_rf_block_id_codes() {
        // Source: UBX-22008968 R01, 3.14.9.1: blockId 0 = L1 band, 1 = L2 or L5 band.
        let blocks: Vec<Vec<u8>> = [0u8, 1, 2, 0xff]
            .iter()
            .map(|&id| block(id, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0))
            .collect();
        let rf = MonRf::from_payload(&rf_payload(0, &blocks)).unwrap();
        let ids: Vec<RfBlockId> = rf.blocks.iter().map(|b| b.block_id).collect();
        assert_eq!(
            ids,
            [
                RfBlockId::L1,
                RfBlockId::L2OrL5,
                RfBlockId::Other(2),
                RfBlockId::Other(0xff)
            ]
        );
    }

    #[test]
    fn mon_rf_coded_values() {
        let jamming = [
            (0u8, JammingState::Unknown),
            (1, JammingState::Ok),
            (2, JammingState::Warning),
            (3, JammingState::Critical),
            // Bits above jammingState (bits 1..0) are not part of the state.
            (0xfc, JammingState::Unknown),
            (0xfd, JammingState::Ok),
        ];
        let status = [
            (0u8, AntennaStatus::Init),
            (1, AntennaStatus::DontKnow),
            (2, AntennaStatus::Ok),
            (3, AntennaStatus::Short),
            (4, AntennaStatus::Open),
            (5, AntennaStatus::Other(5)),
            (0xff, AntennaStatus::Other(0xff)),
        ];
        let power = [
            (0u8, AntennaPower::Off),
            (1, AntennaPower::On),
            (2, AntennaPower::DontKnow),
            (3, AntennaPower::Other(3)),
            (0x80, AntennaPower::Other(0x80)),
        ];
        for (code, expected) in jamming {
            let p = rf_payload(0, &[block(0, code, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)]);
            assert_eq!(MonRf::from_payload(&p).unwrap().blocks[0].jamming, expected);
        }
        for (code, expected) in status {
            let p = rf_payload(0, &[block(0, 0, code, 0, 0, 0, 0, 0, 0, 0, 0, 0)]);
            assert_eq!(
                MonRf::from_payload(&p).unwrap().blocks[0].antenna_status,
                expected
            );
        }
        for (code, expected) in power {
            let p = rf_payload(0, &[block(0, 0, 0, code, 0, 0, 0, 0, 0, 0, 0, 0)]);
            assert_eq!(
                MonRf::from_payload(&p).unwrap().blocks[0].antenna_power,
                expected
            );
        }
    }

    #[test]
    fn mon_rf_without_blocks() {
        let rf = MonRf::from_payload(&[0, 0, 0, 0]).unwrap();
        assert!(rf.blocks.is_empty());
    }

    fn is_ubx_error(result: Result<MonRf, Error>) -> bool {
        matches!(
            result,
            Err(Error::Ubx {
                class: 0x0a,
                id: 0x38,
                ..
            })
        )
    }

    #[test]
    fn mon_rf_wrong_version_is_an_error() {
        let b = block(0, 1, 2, 1, 0, 0, 0, 0, 0, 0, 0, 0);
        assert!(is_ubx_error(MonRf::from_payload(&rf_payload(
            1,
            std::slice::from_ref(&b)
        ))));
        assert!(is_ubx_error(MonRf::from_payload(&rf_payload(0xff, &[b]))));
    }

    #[test]
    fn mon_rf_wrong_length_is_an_error() {
        let b = block(0, 1, 2, 1, 0, 0, 0, 0, 0, 0, 0, 0);
        let good = rf_payload(0, &[b]);
        assert!(MonRf::from_payload(&good).is_ok());
        // Every length below the good one, and one byte more.
        for len in 0..good.len() {
            assert!(is_ubx_error(MonRf::from_payload(&good[..len])), "len {len}");
        }
        let mut longer = good.clone();
        longer.push(0);
        assert!(is_ubx_error(MonRf::from_payload(&longer)));
        // nBlocks says 2, the payload holds 1; and nBlocks 255 with no data.
        let mut two = good.clone();
        two[1] = 2;
        assert!(is_ubx_error(MonRf::from_payload(&two)));
        assert!(is_ubx_error(MonRf::from_payload(&[0, 255, 0, 0])));
        // nBlocks says 0, the payload holds 1.
        let mut zero = good;
        zero[1] = 0;
        assert!(is_ubx_error(MonRf::from_payload(&zero)));
    }
}
