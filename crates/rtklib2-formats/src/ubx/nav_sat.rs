//! UBX-NAV-SAT and UBX-NAV-SIG (3.15.16 and 3.15.18 of UBX-22008968 R01).
//!
//! [`NavSat`] lists the satellites that the receiver sees or tracks, with elevation,
//! azimuth, C/N0 and the use of each satellite. [`NavSig`] lists the tracked signals,
//! with C/N0, quality and use of each signal. The C library does not decode either
//! message.
//!
//! Every entry keeps the raw `gnss_id` and `sv_id` next to [`Option<Satellite>`]: the
//! library has no [`Satellite`] for every legal pair (for example BeiDou above 50,
//! GLONASS above 27 and the GLONASS slot 255 "unknown"), and such an entry is kept.

use rtklib2_core::sat::Satellite;
use rtklib2_core::signal::Code;

use super::Message;
use super::frame::Fields;
use super::ids;
use crate::Error;

/// Class of both messages: UBX-NAV (3.15).
const CLASS_NAV: u8 = 0x01;

/// Id of UBX-NAV-SAT (3.15.16).
const ID_NAV_SAT: u8 = 0x35;

/// Id of UBX-NAV-SIG (3.15.18).
const ID_NAV_SIG: u8 = 0x43;

/// Version of UBX-NAV-SAT that this module decodes (3.15.16, offset 4).
const SAT_VERSION: u8 = 0x01;

/// Version of UBX-NAV-SIG that this module decodes (3.15.18, offset 4).
const SIG_VERSION: u8 = 0x00;

/// Byte offset of `iTOW` (3.15.16, 3.15.18).
const ITOW_AT: usize = 0;

/// Byte offset of `version` (3.15.16, 3.15.18).
const VERSION_AT: usize = 4;

/// Byte offset of `numSvs` and `numSigs` (3.15.16, 3.15.18).
const COUNT_AT: usize = 5;

/// Size of the part before the repeated group (3.15.16, 3.15.18).
const HEADER_LEN: usize = 8;

/// Size of one satellite entry of UBX-NAV-SAT (3.15.16).
const SAT_ENTRY_LEN: usize = 12;

/// Size of one signal entry of UBX-NAV-SIG (3.15.18).
const SIG_ENTRY_LEN: usize = 16;

// Offsets inside a satellite entry (3.15.16, "8 + n*12" and so on, minus 8).
const SAT_GNSS_ID_AT: usize = 0;
const SAT_SV_ID_AT: usize = 1;
const SAT_CNO_AT: usize = 2;
const SAT_ELEV_AT: usize = 3;
const SAT_AZIM_AT: usize = 4;
const SAT_PR_RES_AT: usize = 6;
const SAT_FLAGS_AT: usize = 8;

// Offsets inside a signal entry (3.15.18, "8 + n*16" and so on, minus 8).
const SIG_GNSS_ID_AT: usize = 0;
const SIG_SV_ID_AT: usize = 1;
const SIG_SIG_ID_AT: usize = 2;
const SIG_FREQ_ID_AT: usize = 3;
const SIG_PR_RES_AT: usize = 4;
const SIG_CNO_AT: usize = 6;
const SIG_QUALITY_AT: usize = 7;
const SIG_CORR_SOURCE_AT: usize = 8;
const SIG_IONO_MODEL_AT: usize = 9;
const SIG_FLAGS_AT: usize = 10;

/// Largest absolute elevation in degrees; `elev` outside -90..=90 is "unknown"
/// (3.15.16: `elev`, "range: +/-90, unknown if out of range").
const ELEV_MAX_DEG: i8 = 90;

/// Scale of `prRes`: 0.1 m per count (3.15.16, 3.15.18).
const PR_RES_SCALE: f64 = 0.1;

// Bits of the `flags` field of a satellite (X4, 3.15.16).
const SAT_QUALITY_MASK: u32 = 0b111;
const SAT_USED_BIT: u32 = 1 << 3;
const SAT_HEALTH_SHIFT: u32 = 4;
const SAT_HEALTH_MASK: u32 = 0b11;
const SAT_DIFF_CORR_BIT: u32 = 1 << 6;
const SAT_SMOOTHED_BIT: u32 = 1 << 7;
const SAT_ORBIT_SHIFT: u32 = 8;
const SAT_ORBIT_MASK: u32 = 0b111;
const SAT_EPH_AVAIL_BIT: u32 = 1 << 11;
const SAT_ALM_AVAIL_BIT: u32 = 1 << 12;
const SAT_ANO_AVAIL_BIT: u32 = 1 << 13;
const SAT_AOP_AVAIL_BIT: u32 = 1 << 14;
const SAT_SBAS_CORR_BIT: u32 = 1 << 16;
const SAT_RTCM_CORR_BIT: u32 = 1 << 17;
const SAT_SLAS_CORR_BIT: u32 = 1 << 18;
const SAT_SPARTN_CORR_BIT: u32 = 1 << 19;
const SAT_PR_CORR_BIT: u32 = 1 << 20;
const SAT_CR_CORR_BIT: u32 = 1 << 21;
const SAT_DO_CORR_BIT: u32 = 1 << 22;
const SAT_CLAS_CORR_BIT: u32 = 1 << 23;

// Bits of the `sigFlags` field of a signal (X2, 3.15.18).
const SIG_HEALTH_MASK: u32 = 0b11;
const SIG_PR_SMOOTHED_BIT: u32 = 1 << 2;
const SIG_PR_USED_BIT: u32 = 1 << 3;
const SIG_CR_USED_BIT: u32 = 1 << 4;
const SIG_DO_USED_BIT: u32 = 1 << 5;
const SIG_PR_CORR_BIT: u32 = 1 << 6;
const SIG_CR_CORR_BIT: u32 = 1 << 7;
const SIG_DO_CORR_BIT: u32 = 1 << 8;

/// Signal quality indicator, `qualityInd` (3.15.16 bits 2..0, 3.15.18 offset 15).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SignalQuality {
    /// 0: no signal.
    NoSignal,
    /// 1: searching signal.
    Searching,
    /// 2: signal acquired.
    Acquired,
    /// 3: signal detected but unusable.
    Unusable,
    /// 4: code locked and time synchronized.
    CodeLocked,
    /// 5, 6 or 7: code and carrier locked and time synchronized.
    CodeAndCarrierLocked,
    /// A value that the document does not list. Only NAV-SIG can give it
    /// (`qualityInd` is a U1 there); in NAV-SAT the field has 3 bits and every value
    /// is listed.
    Other(u8),
}

impl SignalQuality {
    fn from_raw(raw: u8) -> SignalQuality {
        match raw {
            0 => SignalQuality::NoSignal,
            1 => SignalQuality::Searching,
            2 => SignalQuality::Acquired,
            3 => SignalQuality::Unusable,
            4 => SignalQuality::CodeLocked,
            5..=7 => SignalQuality::CodeAndCarrierLocked,
            other => SignalQuality::Other(other),
        }
    }
}

/// Health flag of a satellite or a signal (3.15.16 bits 5..4, 3.15.18 bits 1..0).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Health {
    /// 0: unknown.
    Unknown,
    /// 1: healthy.
    Healthy,
    /// 2: unhealthy.
    Unhealthy,
    /// A value that the document does not list.
    Other(u8),
}

impl Health {
    fn from_raw(raw: u8) -> Health {
        match raw {
            0 => Health::Unknown,
            1 => Health::Healthy,
            2 => Health::Unhealthy,
            other => Health::Other(other),
        }
    }
}

/// Source of the orbit of a satellite, `orbitSource` (3.15.16 bits 10..8).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OrbitSource {
    /// 0: no orbit information is available.
    None,
    /// 1: ephemeris is used.
    Ephemeris,
    /// 2: almanac is used.
    Almanac,
    /// 3: AssistNow Offline orbit is used.
    AssistNowOffline,
    /// 4: AssistNow Autonomous orbit is used.
    AssistNowAutonomous,
    /// 5, 6 or 7: other orbit information is used. The value is the raw one.
    OtherOrbitInfo(u8),
}

impl OrbitSource {
    fn from_raw(raw: u8) -> OrbitSource {
        match raw & SAT_ORBIT_MASK as u8 {
            0 => OrbitSource::None,
            1 => OrbitSource::Ephemeris,
            2 => OrbitSource::Almanac,
            3 => OrbitSource::AssistNowOffline,
            4 => OrbitSource::AssistNowAutonomous,
            // The masked value has 3 bits, so this arm is 5, 6 and 7 (3.15.16: "other
            // orbit information is used"); every value of the field is listed.
            other => OrbitSource::OtherOrbitInfo(other),
        }
    }
}

/// Source of the corrections of a signal, `corrSource` (3.15.18 offset 16).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CorrectionSource {
    /// 0: no corrections.
    None,
    /// 1: SBAS corrections.
    Sbas,
    /// 2: BeiDou corrections.
    BeiDou,
    /// 3: RTCM 2 corrections.
    Rtcm2,
    /// 4: RTCM 3 OSR corrections.
    Rtcm3Osr,
    /// 5: RTCM 3 SSR corrections.
    Rtcm3Ssr,
    /// 6: QZSS SLAS corrections.
    Slas,
    /// 7: SPARTN corrections.
    Spartn,
    /// 8: CLAS corrections.
    Clas,
    /// A value that the document does not list.
    Other(u8),
}

impl CorrectionSource {
    fn from_raw(raw: u8) -> CorrectionSource {
        match raw {
            0 => CorrectionSource::None,
            1 => CorrectionSource::Sbas,
            2 => CorrectionSource::BeiDou,
            3 => CorrectionSource::Rtcm2,
            4 => CorrectionSource::Rtcm3Osr,
            5 => CorrectionSource::Rtcm3Ssr,
            6 => CorrectionSource::Slas,
            7 => CorrectionSource::Spartn,
            8 => CorrectionSource::Clas,
            other => CorrectionSource::Other(other),
        }
    }
}

/// Ionospheric model of a signal, `ionoModel` (3.15.18 offset 17).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum IonoModel {
    /// 0: no model.
    None,
    /// 1: Klobuchar model transmitted by GPS.
    KlobucharGps,
    /// 2: SBAS model.
    Sbas,
    /// 3: Klobuchar model transmitted by BeiDou.
    KlobucharBeiDou,
    /// 8: ionospheric delay derived from dual frequency observations.
    DualFrequency,
    /// A value that the document does not list.
    Other(u8),
}

impl IonoModel {
    fn from_raw(raw: u8) -> IonoModel {
        match raw {
            0 => IonoModel::None,
            1 => IonoModel::KlobucharGps,
            2 => IonoModel::Sbas,
            3 => IonoModel::KlobucharBeiDou,
            8 => IonoModel::DualFrequency,
            other => IonoModel::Other(other),
        }
    }
}

/// One satellite of UBX-NAV-SAT (3.15.16).
#[derive(Clone, Debug, PartialEq)]
pub struct SatInfo {
    /// Raw `gnssId` (1.5.2).
    pub gnss_id: u8,
    /// Raw `svId` (1.5.3).
    pub sv_id: u8,
    /// The satellite of the library; `None` when the library has none for the ids
    /// (see [`ids::satellite`]).
    pub satellite: Option<Satellite>,
    /// Carrier to noise ratio in dB-Hz (`cno`).
    pub cno_dbhz: u8,
    /// Elevation in degrees (`elev`). `None` when `elev` is outside -90..=90: the
    /// document calls it unknown then (3.15.16).
    pub elevation_deg: Option<i8>,
    /// Azimuth in degrees (`azim`, range 0 to 360). `None` when `elevation_deg` is
    /// `None`: the document calls it unknown if the elevation is out of range
    /// (3.15.16).
    pub azimuth_deg: Option<i16>,
    /// Pseudorange residual in metres (`prRes`, 0.1 m per count).
    pub pr_res_m: f64,
    /// Signal quality indicator (`qualityInd`).
    pub quality: SignalQuality,
    /// The satellite is used for navigation (`svUsed`).
    pub used: bool,
    /// Health flag (`health`).
    pub health: Health,
    /// Differential correction data is available (`diffCorr`).
    pub diff_corr: bool,
    /// Carrier smoothed pseudorange is used (`smoothed`).
    pub smoothed: bool,
    /// Source of the orbit (`orbitSource`).
    pub orbit_source: OrbitSource,
    /// Ephemeris is available (`ephAvail`).
    pub eph_avail: bool,
    /// Almanac is available (`almAvail`).
    pub alm_avail: bool,
    /// AssistNow Offline data is available (`anoAvail`).
    pub ano_avail: bool,
    /// AssistNow Autonomous data is available (`aopAvail`).
    pub aop_avail: bool,
    /// SBAS corrections have been used (`sbasCorrUsed`).
    pub sbas_corr_used: bool,
    /// RTCM corrections have been used (`rtcmCorrUsed`).
    pub rtcm_corr_used: bool,
    /// QZSS SLAS corrections have been used (`slasCorrUsed`).
    pub slas_corr_used: bool,
    /// SPARTN corrections have been used (`spartnCorrUsed`).
    pub spartn_corr_used: bool,
    /// Pseudorange corrections have been used (`prCorrUsed`).
    pub pr_corr_used: bool,
    /// Carrier range corrections have been used (`crCorrUsed`).
    pub cr_corr_used: bool,
    /// Range rate (Doppler) corrections have been used (`doCorrUsed`).
    pub do_corr_used: bool,
    /// CLAS corrections have been used (`clasCorrUsed`).
    pub clas_corr_used: bool,
}

/// UBX-NAV-SAT (0x01 0x35, 3.15.16, version 1): the satellites of the receiver.
#[derive(Clone, Debug, PartialEq)]
pub struct NavSat {
    /// GPS time of week of the navigation epoch in ms (`iTOW`).
    pub itow_ms: u32,
    /// The satellites, in the order of the message.
    pub satellites: Vec<SatInfo>,
}

/// One signal of UBX-NAV-SIG (3.15.18).
#[derive(Clone, Debug, PartialEq)]
pub struct SignalInfo {
    /// Raw `gnssId` (1.5.2).
    pub gnss_id: u8,
    /// Raw `svId` (1.5.3).
    pub sv_id: u8,
    /// Raw `sigId` (1.5.4).
    pub sig_id: u8,
    /// Raw `freqId`: for GLONASS the frequency slot + 7 (0 to 13), else unused.
    pub freq_id: u8,
    /// The satellite of the library; `None` when the library has none for the ids
    /// (see [`ids::satellite`]).
    pub satellite: Option<Satellite>,
    /// The observation code; `None` for a signal that [`ids::signal`] does not list.
    pub code: Option<Code>,
    /// Pseudorange residual in metres (`prRes`, 0.1 m per count).
    pub pr_res_m: f64,
    /// Carrier to noise ratio in dB-Hz (`cno`).
    pub cno_dbhz: u8,
    /// Signal quality indicator (`qualityInd`).
    pub quality: SignalQuality,
    /// Source of the corrections (`corrSource`).
    pub correction_source: CorrectionSource,
    /// Ionospheric model (`ionoModel`).
    pub iono_model: IonoModel,
    /// Health flag (`sigFlags` bits 1..0).
    pub health: Health,
    /// The pseudorange has been smoothed (`prSmoothed`).
    pub pr_smoothed: bool,
    /// The pseudorange has been used (`prUsed`).
    pub pr_used: bool,
    /// The carrier range has been used (`crUsed`).
    pub cr_used: bool,
    /// The range rate (Doppler) has been used (`doUsed`).
    pub do_used: bool,
    /// Pseudorange corrections have been used (`prCorrUsed`).
    pub pr_corr_used: bool,
    /// Carrier range corrections have been used (`crCorrUsed`).
    pub cr_corr_used: bool,
    /// Range rate (Doppler) corrections have been used (`doCorrUsed`).
    pub do_corr_used: bool,
}

/// UBX-NAV-SIG (0x01 0x43, 3.15.18, version 0): the signals of the receiver.
#[derive(Clone, Debug, PartialEq)]
pub struct NavSig {
    /// GPS time of week of the navigation epoch in ms (`iTOW`).
    pub itow_ms: u32,
    /// The signals, in the order of the message.
    pub signals: Vec<SignalInfo>,
}

/// Checks the version and the size, and gives `iTOW` and the number of entries.
fn split<'a>(fields: &Fields<'a>, version: u8, entry_len: usize) -> Result<(u32, usize), Error> {
    fields.expect_min_len(HEADER_LEN)?;
    if fields.u1(VERSION_AT)? != version {
        return Err(fields.error("unsupported version"));
    }
    let count = usize::from(fields.u1(COUNT_AT)?);
    // `count` is at most 255, so this cannot overflow.
    fields.expect_len(HEADER_LEN + count * entry_len)?;
    Ok((fields.u4(ITOW_AT)?, count))
}

/// Bit test of a flag word.
fn bit(flags: u32, mask: u32) -> bool {
    flags & mask != 0
}

fn sat_entry(fields: &Fields<'_>, n: usize) -> Result<SatInfo, Error> {
    let base = HEADER_LEN + n * SAT_ENTRY_LEN;
    let gnss_id = fields.u1(base + SAT_GNSS_ID_AT)?;
    let sv_id = fields.u1(base + SAT_SV_ID_AT)?;
    let flags = fields.x4(base + SAT_FLAGS_AT)?;
    let elev = fields.i1(base + SAT_ELEV_AT)?;
    let known = (-ELEV_MAX_DEG..=ELEV_MAX_DEG).contains(&elev);
    let azim = fields.i2(base + SAT_AZIM_AT)?;
    Ok(SatInfo {
        gnss_id,
        sv_id,
        satellite: ids::satellite(gnss_id, sv_id),
        cno_dbhz: fields.u1(base + SAT_CNO_AT)?,
        elevation_deg: known.then_some(elev),
        azimuth_deg: known.then_some(azim),
        pr_res_m: f64::from(fields.i2(base + SAT_PR_RES_AT)?) * PR_RES_SCALE,
        quality: SignalQuality::from_raw((flags & SAT_QUALITY_MASK) as u8),
        used: bit(flags, SAT_USED_BIT),
        health: Health::from_raw(((flags >> SAT_HEALTH_SHIFT) & SAT_HEALTH_MASK) as u8),
        diff_corr: bit(flags, SAT_DIFF_CORR_BIT),
        smoothed: bit(flags, SAT_SMOOTHED_BIT),
        orbit_source: OrbitSource::from_raw((flags >> SAT_ORBIT_SHIFT) as u8),
        eph_avail: bit(flags, SAT_EPH_AVAIL_BIT),
        alm_avail: bit(flags, SAT_ALM_AVAIL_BIT),
        ano_avail: bit(flags, SAT_ANO_AVAIL_BIT),
        aop_avail: bit(flags, SAT_AOP_AVAIL_BIT),
        sbas_corr_used: bit(flags, SAT_SBAS_CORR_BIT),
        rtcm_corr_used: bit(flags, SAT_RTCM_CORR_BIT),
        slas_corr_used: bit(flags, SAT_SLAS_CORR_BIT),
        spartn_corr_used: bit(flags, SAT_SPARTN_CORR_BIT),
        pr_corr_used: bit(flags, SAT_PR_CORR_BIT),
        cr_corr_used: bit(flags, SAT_CR_CORR_BIT),
        do_corr_used: bit(flags, SAT_DO_CORR_BIT),
        clas_corr_used: bit(flags, SAT_CLAS_CORR_BIT),
    })
}

fn sig_entry(fields: &Fields<'_>, n: usize) -> Result<SignalInfo, Error> {
    let base = HEADER_LEN + n * SIG_ENTRY_LEN;
    let gnss_id = fields.u1(base + SIG_GNSS_ID_AT)?;
    let sv_id = fields.u1(base + SIG_SV_ID_AT)?;
    let sig_id = fields.u1(base + SIG_SIG_ID_AT)?;
    let flags = u32::from(fields.x2(base + SIG_FLAGS_AT)?);
    Ok(SignalInfo {
        gnss_id,
        sv_id,
        sig_id,
        freq_id: fields.u1(base + SIG_FREQ_ID_AT)?,
        satellite: ids::satellite(gnss_id, sv_id),
        code: ids::signal(gnss_id, sig_id),
        pr_res_m: f64::from(fields.i2(base + SIG_PR_RES_AT)?) * PR_RES_SCALE,
        cno_dbhz: fields.u1(base + SIG_CNO_AT)?,
        quality: SignalQuality::from_raw(fields.u1(base + SIG_QUALITY_AT)?),
        correction_source: CorrectionSource::from_raw(fields.u1(base + SIG_CORR_SOURCE_AT)?),
        iono_model: IonoModel::from_raw(fields.u1(base + SIG_IONO_MODEL_AT)?),
        health: Health::from_raw((flags & SIG_HEALTH_MASK) as u8),
        pr_smoothed: bit(flags, SIG_PR_SMOOTHED_BIT),
        pr_used: bit(flags, SIG_PR_USED_BIT),
        cr_used: bit(flags, SIG_CR_USED_BIT),
        do_used: bit(flags, SIG_DO_USED_BIT),
        pr_corr_used: bit(flags, SIG_PR_CORR_BIT),
        cr_corr_used: bit(flags, SIG_CR_CORR_BIT),
        do_corr_used: bit(flags, SIG_DO_CORR_BIT),
    })
}

impl Message for NavSat {
    const CLASS: u8 = CLASS_NAV;
    const ID: u8 = ID_NAV_SAT;
    const NAME: &'static str = "NAV-SAT";

    fn from_payload(payload: &[u8]) -> Result<NavSat, Error> {
        let fields = Fields::new(CLASS_NAV, ID_NAV_SAT, payload);
        let (itow_ms, count) = split(&fields, SAT_VERSION, SAT_ENTRY_LEN)?;
        let satellites = (0..count)
            .map(|n| sat_entry(&fields, n))
            .collect::<Result<Vec<_>, _>>()?;
        Ok(NavSat {
            itow_ms,
            satellites,
        })
    }
}

impl Message for NavSig {
    const CLASS: u8 = CLASS_NAV;
    const ID: u8 = ID_NAV_SIG;
    const NAME: &'static str = "NAV-SIG";

    fn from_payload(payload: &[u8]) -> Result<NavSig, Error> {
        let fields = Fields::new(CLASS_NAV, ID_NAV_SIG, payload);
        let (itow_ms, count) = split(&fields, SIG_VERSION, SIG_ENTRY_LEN)?;
        let signals = (0..count)
            .map(|n| sig_entry(&fields, n))
            .collect::<Result<Vec<_>, _>>()?;
        Ok(NavSig { itow_ms, signals })
    }
}

#[cfg(test)]
mod tests {
    use super::super::Frame;
    use super::*;
    use rtklib2_core::sat::System;

    // Source of every payload below: the field tables of 3.15.16 (UBX-NAV-SAT) and
    // 3.15.18 (UBX-NAV-SIG) of UBX-22008968 R01, written byte by byte, little endian.

    fn sat(system: System, prn: u8) -> Satellite {
        Satellite::new(system, prn).unwrap()
    }

    /// Header of UBX-NAV-SAT (3.15.16 offsets 0 to 7): iTOW, version 1, numSvs,
    /// reserved0.
    fn sat_header(itow: u32, count: u8) -> Vec<u8> {
        let mut out = itow.to_le_bytes().to_vec();
        out.extend([0x01, count, 0x00, 0x00]);
        out
    }

    /// One NAV-SAT entry: gnssId, svId, cno, elev, azim, prRes (3.15.16 offsets 8 to
    /// 15 of the entry) and flags (offset 16).
    fn sat_bytes(
        gnss: u8,
        sv: u8,
        cno: u8,
        elev: i8,
        azim: i16,
        pr_res: i16,
        flags: u32,
    ) -> Vec<u8> {
        let mut out = vec![gnss, sv, cno, elev as u8];
        out.extend(azim.to_le_bytes());
        out.extend(pr_res.to_le_bytes());
        out.extend(flags.to_le_bytes());
        out
    }

    fn decode_sat(payload: Vec<u8>) -> Result<NavSat, Error> {
        Frame::new(0x01, 0x35, payload)
            .unwrap()
            .decode::<NavSat>()
            .unwrap()
    }

    fn decode_sig(payload: Vec<u8>) -> Result<NavSig, Error> {
        Frame::new(0x01, 0x43, payload)
            .unwrap()
            .decode::<NavSig>()
            .unwrap()
    }

    /// Payload of NAV-SAT with the three entries of the field test.
    fn sat_payload() -> Vec<u8> {
        // iTOW 0x01020304 = 16909060 ms, numSvs 3 (offsets 0 to 7).
        let mut p = sat_header(0x0102_0304, 3);
        // Entry 0 (offsets 8 to 19): GPS (gnssId 0) svId 5, cno 42, elev -10 (0xf6),
        // azim 300 (0x012c), prRes -25 = -2.5 m (0xffe7), flags 0x0011199c:
        // qualityInd 4, svUsed, health 1, smoothed (0x9c); orbitSource 1, ephAvail,
        // almAvail (0x1900); sbasCorrUsed (0x10000); prCorrUsed (0x100000).
        p.extend([
            0x00, 0x05, 0x2a, 0xf6, 0x2c, 0x01, 0xe7, 0xff, 0x9c, 0x19, 0x11, 0x00,
        ]);
        // Entry 1 (offsets 20 to 31): Galileo (gnssId 2) svId 11, cno 37, elev 90,
        // azim 45, prRes 1234 = 123.4 m (0x04d2), flags 0x00ee7266: qualityInd 6,
        // health 2, diffCorr (0x66); orbitSource 2, almAvail, anoAvail, aopAvail
        // (0x7200); rtcm, slas, spartn corrections (0xe0000); cr, do, clas corrections
        // (0xe00000).
        p.extend([
            0x02, 0x0b, 0x25, 0x5a, 0x2d, 0x00, 0xd2, 0x04, 0x66, 0x72, 0xee, 0x00,
        ]);
        // Entry 2 (offsets 32 to 43): BeiDou (gnssId 3) svId 60, cno 20, elev -1 (0xff),
        // azim 359 (0x0167), prRes -300 = -30 m (0xfed4), flags 0x00000330: health 3
        // (not listed), orbitSource 3.
        p.extend([
            0x03, 0x3c, 0x14, 0xff, 0x67, 0x01, 0xd4, 0xfe, 0x30, 0x03, 0x00, 0x00,
        ]);
        p
    }

    #[test]
    fn nav_sat_all_fields_of_three_satellites() {
        let nav = decode_sat(sat_payload()).unwrap();
        assert_eq!(nav.itow_ms, 16_909_060);
        assert_eq!(nav.satellites.len(), 3);

        let a = &nav.satellites[0];
        assert_eq!((a.gnss_id, a.sv_id), (0, 5));
        assert_eq!(a.satellite, Some(sat(System::Gps, 5)));
        assert_eq!(a.cno_dbhz, 42);
        assert_eq!(a.elevation_deg, Some(-10));
        assert_eq!(a.azimuth_deg, Some(300));
        assert!((a.pr_res_m - -2.5).abs() < 1e-12);
        assert_eq!(a.quality, SignalQuality::CodeLocked);
        assert_eq!(a.health, Health::Healthy);
        assert_eq!(a.orbit_source, OrbitSource::Ephemeris);
        let set = [
            a.used,
            a.smoothed,
            a.eph_avail,
            a.alm_avail,
            a.sbas_corr_used,
            a.pr_corr_used,
        ];
        assert!(set.iter().all(|&f| f));
        let clear = [
            a.diff_corr,
            a.ano_avail,
            a.aop_avail,
            a.rtcm_corr_used,
            a.slas_corr_used,
            a.spartn_corr_used,
            a.cr_corr_used,
            a.do_corr_used,
            a.clas_corr_used,
        ];
        assert!(clear.iter().all(|&f| !f));

        let b = &nav.satellites[1];
        assert_eq!((b.gnss_id, b.sv_id), (2, 11));
        assert_eq!(b.satellite, Some(sat(System::Galileo, 11)));
        assert_eq!(b.cno_dbhz, 37);
        assert_eq!(b.elevation_deg, Some(90));
        assert_eq!(b.azimuth_deg, Some(45));
        assert!((b.pr_res_m - 123.4).abs() < 1e-12);
        assert_eq!(b.quality, SignalQuality::CodeAndCarrierLocked);
        assert_eq!(b.health, Health::Unhealthy);
        assert_eq!(b.orbit_source, OrbitSource::Almanac);
        let set = [
            b.diff_corr,
            b.alm_avail,
            b.ano_avail,
            b.aop_avail,
            b.rtcm_corr_used,
            b.slas_corr_used,
            b.spartn_corr_used,
            b.cr_corr_used,
            b.do_corr_used,
            b.clas_corr_used,
        ];
        assert!(set.iter().all(|&f| f));
        let clear = [
            b.used,
            b.smoothed,
            b.eph_avail,
            b.sbas_corr_used,
            b.pr_corr_used,
        ];
        assert!(clear.iter().all(|&f| !f));

        // Planner change of RR-19: BeiDou svId 60 has no library satellite (the C range
        // is 1 to 50) but the entry is kept with its raw ids.
        let c = &nav.satellites[2];
        assert_eq!((c.gnss_id, c.sv_id), (3, 60));
        assert_eq!(c.satellite, None);
        assert_eq!(c.cno_dbhz, 20);
        assert_eq!(c.elevation_deg, Some(-1));
        assert_eq!(c.azimuth_deg, Some(359));
        assert!((c.pr_res_m - -30.0).abs() < 1e-12);
        assert_eq!(c.quality, SignalQuality::NoSignal);
        assert_eq!(c.health, Health::Other(3));
        assert_eq!(c.orbit_source, OrbitSource::AssistNowOffline);
        // flags 0x00000330 has no flag bit set.
        assert_eq!(sat_flag_bools(c), [false; 15]);
    }

    /// The 15 single-bit flags of a satellite, in the order of the table of 3.15.16.
    fn sat_flag_bools(e: &SatInfo) -> [bool; 15] {
        [
            e.used,
            e.diff_corr,
            e.smoothed,
            e.eph_avail,
            e.alm_avail,
            e.ano_avail,
            e.aop_avail,
            e.sbas_corr_used,
            e.rtcm_corr_used,
            e.slas_corr_used,
            e.spartn_corr_used,
            e.pr_corr_used,
            e.cr_corr_used,
            e.do_corr_used,
            e.clas_corr_used,
        ]
    }

    #[test]
    fn nav_sat_each_flag_bit_sets_exactly_its_field() {
        // (bit number in `flags`, index in `sat_flag_bools`), by hand from the table of
        // 3.15.16: svUsed 3, diffCorr 6, smoothed 7, ephAvail 11, almAvail 12, anoAvail
        // 13, aopAvail 14, sbasCorrUsed 16, rtcmCorrUsed 17, slasCorrUsed 18,
        // spartnCorrUsed 19, prCorrUsed 20, crCorrUsed 21, doCorrUsed 22, clasCorrUsed 23.
        let bits = [
            (3, 0),
            (6, 1),
            (7, 2),
            (11, 3),
            (12, 4),
            (13, 5),
            (14, 6),
            (16, 7),
            (17, 8),
            (18, 9),
            (19, 10),
            (20, 11),
            (21, 12),
            (22, 13),
            (23, 14),
        ];
        for (bit, index) in bits {
            let mut p = sat_header(0, 1);
            p.extend(sat_bytes(0, 1, 0, 0, 0, 0, 1u32 << bit));
            let e = decode_sat(p).unwrap().satellites.remove(0);
            let mut want = [false; 15];
            want[index] = true;
            assert_eq!(sat_flag_bools(&e), want, "bit {bit}");
        }
    }

    #[test]
    fn nav_sig_each_flag_bit_sets_exactly_its_field() {
        // (bit number in `sigFlags`, index in the array below), by hand from the table of
        // 3.15.18: prSmoothed 2, prUsed 3, crUsed 4, doUsed 5, prCorrUsed 6, crCorrUsed
        // 7, doCorrUsed 8.
        let bits = [(2, 0), (3, 1), (4, 2), (5, 3), (6, 4), (7, 5), (8, 6)];
        for (bit, index) in bits {
            let mut p = sig_header(0, 1);
            p.extend(sig_bytes(0, 1, 0, 0, 0, 0, 0, 0, 0, 1u16 << bit));
            let e = decode_sig(p).unwrap().signals.remove(0);
            let got = [
                e.pr_smoothed,
                e.pr_used,
                e.cr_used,
                e.do_used,
                e.pr_corr_used,
                e.cr_corr_used,
                e.do_corr_used,
            ];
            let mut want = [false; 7];
            want[index] = true;
            assert_eq!(got, want, "bit {bit}");
            assert_eq!(e.health, Health::Unknown, "bit {bit}");
        }
    }

    #[test]
    fn nav_sat_unknown_elevation_gives_no_elevation_and_no_azimuth() {
        // 3.15.16: elev range +/-90, unknown if out of range; azim unknown if the
        // elevation is out of range. The azimuth bytes hold 123 in every case.
        let one = |elev: i8| {
            let mut p = sat_header(0, 1);
            p.extend(sat_bytes(0, 1, 0, elev, 123, 0, 0));
            decode_sat(p).unwrap().satellites.remove(0)
        };
        for elev in [-91, 91, -128, 127] {
            let e = one(elev);
            assert_eq!(e.elevation_deg, None, "elev {elev}");
            assert_eq!(e.azimuth_deg, None, "elev {elev}");
        }
        for elev in [-90, 90] {
            let e = one(elev);
            assert_eq!(e.elevation_deg, Some(elev), "elev {elev}");
            assert_eq!(e.azimuth_deg, Some(123), "elev {elev}");
        }
    }

    #[test]
    fn nav_sat_zero_entries() {
        let nav = decode_sat(sat_header(5000, 0)).unwrap();
        assert_eq!(nav.itow_ms, 5000);
        assert!(nav.satellites.is_empty());
    }

    #[test]
    fn nav_sat_coded_fields_every_value() {
        // flags: qualityInd bits 2..0, health bits 5..4, orbitSource bits 10..8 (3.15.16).
        let one = |flags: u32| {
            let mut p = sat_header(0, 1);
            p.extend(sat_bytes(0, 1, 0, 0, 0, 0, flags));
            decode_sat(p).unwrap().satellites.remove(0)
        };
        let quality = [
            SignalQuality::NoSignal,
            SignalQuality::Searching,
            SignalQuality::Acquired,
            SignalQuality::Unusable,
            SignalQuality::CodeLocked,
            SignalQuality::CodeAndCarrierLocked,
            SignalQuality::CodeAndCarrierLocked,
            SignalQuality::CodeAndCarrierLocked,
        ];
        for (raw, want) in quality.into_iter().enumerate() {
            assert_eq!(one(raw as u32).quality, want, "quality {raw}");
        }
        let health = [
            Health::Unknown,
            Health::Healthy,
            Health::Unhealthy,
            Health::Other(3),
        ];
        for (raw, want) in health.into_iter().enumerate() {
            assert_eq!(one((raw as u32) << 4).health, want, "health {raw}");
        }
        let orbit = [
            OrbitSource::None,
            OrbitSource::Ephemeris,
            OrbitSource::Almanac,
            OrbitSource::AssistNowOffline,
            OrbitSource::AssistNowAutonomous,
            OrbitSource::OtherOrbitInfo(5),
            OrbitSource::OtherOrbitInfo(6),
            OrbitSource::OtherOrbitInfo(7),
        ];
        for (raw, want) in orbit.into_iter().enumerate() {
            assert_eq!(one((raw as u32) << 8).orbit_source, want, "orbit {raw}");
        }
        // A field must not leak into its neighbours: all quality, health and orbit
        // bits set, no flag bit set.
        let all = one(0b111 | (0b11 << 4) | (0b111 << 8));
        assert!(!all.used && !all.diff_corr && !all.smoothed && !all.eph_avail);
    }

    #[test]
    fn nav_sat_glonass_unknown_slot_is_kept() {
        // GLONASS is gnssId 6; svId 255 is "unknown" (1.5.3, table 2).
        let mut p = sat_header(0, 1);
        p.extend(sat_bytes(6, 255, 30, 12, 100, 0, 0));
        let nav = decode_sat(p).unwrap();
        let e = &nav.satellites[0];
        assert_eq!((e.gnss_id, e.sv_id), (6, 255));
        assert_eq!(e.satellite, None);
        assert_eq!(e.cno_dbhz, 30);
    }

    #[test]
    fn nav_sat_bad_size_and_version_are_errors() {
        let good = sat_payload();
        assert!(decode_sat(good.clone()).is_ok());
        let mut short = good.clone();
        short.pop();
        let mut long = good.clone();
        long.push(0);
        let mut version0 = good.clone();
        version0[4] = 0;
        let mut version2 = good.clone();
        version2[4] = 2;
        let mut more = good.clone();
        more[5] = 4;
        for bad in [short, long, version0, version2, more] {
            assert!(matches!(
                decode_sat(bad),
                Err(Error::Ubx {
                    class: 0x01,
                    id: 0x35,
                    ..
                })
            ));
        }
        // Every truncation, also below the 8 byte header, is an error and no panic.
        for len in 0..good.len() {
            assert!(decode_sat(good[..len].to_vec()).is_err(), "len {len}");
        }
    }

    /// Header of UBX-NAV-SIG (3.15.18 offsets 0 to 7): iTOW, version 0, numSigs,
    /// reserved0.
    fn sig_header(itow: u32, count: u8) -> Vec<u8> {
        let mut out = itow.to_le_bytes().to_vec();
        out.extend([0x00, count, 0x00, 0x00]);
        out
    }

    /// One NAV-SIG entry (3.15.18, offsets 8 to 23 of n = 0), reserved1 is zero.
    #[allow(clippy::too_many_arguments)]
    fn sig_bytes(
        gnss: u8,
        sv: u8,
        sig: u8,
        freq: u8,
        pr_res: i16,
        cno: u8,
        quality: u8,
        corr: u8,
        iono: u8,
        flags: u16,
    ) -> Vec<u8> {
        let mut out = vec![gnss, sv, sig, freq];
        out.extend(pr_res.to_le_bytes());
        out.extend([cno, quality, corr, iono]);
        out.extend(flags.to_le_bytes());
        out.extend([0; 4]);
        out
    }

    /// Payload of NAV-SIG with the three entries of the field test (3.15.18).
    fn sig_payload() -> Vec<u8> {
        // Header (3.15.18, offsets 0 to 7): iTOW 0x0a0b0c0d = 168496141 ms, numSigs 3.
        let mut p = sig_header(0x0a0b_0c0d, 3);
        // Entry 0 (offsets 8 to 23): GPS svId 13, sigId 3 (L2 CL), freqId 0, prRes -45 = -4.5 m (0xffd3),
        // cno 44, qualityInd 5, corrSource 4 (RTCM3 OSR), ionoModel 8, sigFlags 0x003d:
        // health 1, prSmoothed, prUsed, crUsed, doUsed.
        p.extend([
            0x00, 0x0d, 0x03, 0x00, 0xd3, 0xff, 0x2c, 0x05, 0x04, 0x08, 0x3d, 0x00, 0x00, 0x00,
            0x00, 0x00,
        ]);
        // Entry 1 (offsets 24 to 39): GLONASS (gnssId 6) svId 255, sigId 2, freqId 13, prRes 777 = 77.7 m
        // (0x0309), cno 31, qualityInd 4, corrSource 1, ionoModel 2, sigFlags 0x01c2:
        // health 2, prCorrUsed, crCorrUsed, doCorrUsed.
        p.extend([
            0x06, 0xff, 0x02, 0x0d, 0x09, 0x03, 0x1f, 0x04, 0x01, 0x02, 0xc2, 0x01, 0x00, 0x00,
            0x00, 0x00,
        ]);
        // Entry 2 (offsets 40 to 55): Galileo (gnssId 2) svId 30, sigId 4, freqId 0, prRes 0, cno 27,
        // qualityInd 9, corrSource 9, ionoModel 5 (the last three are not listed),
        // sigFlags 0x0007: health 3 (not listed), prSmoothed.
        p.extend([
            0x02, 0x1e, 0x04, 0x00, 0x00, 0x00, 0x1b, 0x09, 0x09, 0x05, 0x07, 0x00, 0x00, 0x00,
            0x00, 0x00,
        ]);
        p
    }

    #[test]
    fn nav_sig_all_fields_of_three_signals() {
        let nav = decode_sig(sig_payload()).unwrap();
        assert_eq!(nav.itow_ms, 168_496_141);
        assert_eq!(nav.signals.len(), 3);

        let a = &nav.signals[0];
        assert_eq!((a.gnss_id, a.sv_id, a.sig_id, a.freq_id), (0, 13, 3, 0));
        assert_eq!(a.satellite, Some(sat(System::Gps, 13)));
        assert_eq!(a.code, Some(Code::L2L));
        assert!((a.pr_res_m - -4.5).abs() < 1e-12);
        assert_eq!(a.cno_dbhz, 44);
        assert_eq!(a.quality, SignalQuality::CodeAndCarrierLocked);
        assert_eq!(a.correction_source, CorrectionSource::Rtcm3Osr);
        assert_eq!(a.iono_model, IonoModel::DualFrequency);
        assert_eq!(a.health, Health::Healthy);
        assert!(a.pr_smoothed && a.pr_used && a.cr_used && a.do_used);
        assert!(!a.pr_corr_used && !a.cr_corr_used && !a.do_corr_used);

        let b = &nav.signals[1];
        assert_eq!((b.gnss_id, b.sv_id, b.sig_id, b.freq_id), (6, 255, 2, 13));
        assert_eq!(b.satellite, None);
        assert_eq!(b.code, Some(Code::L2C));
        assert!((b.pr_res_m - 77.7).abs() < 1e-12);
        assert_eq!(b.cno_dbhz, 31);
        assert_eq!(b.quality, SignalQuality::CodeLocked);
        assert_eq!(b.correction_source, CorrectionSource::Sbas);
        assert_eq!(b.iono_model, IonoModel::Sbas);
        assert_eq!(b.health, Health::Unhealthy);
        assert!(b.pr_corr_used && b.cr_corr_used && b.do_corr_used);
        assert!(!b.pr_smoothed && !b.pr_used && !b.cr_used && !b.do_used);

        let c = &nav.signals[2];
        assert_eq!((c.gnss_id, c.sv_id, c.sig_id, c.freq_id), (2, 30, 4, 0));
        assert_eq!(c.satellite, Some(sat(System::Galileo, 30)));
        assert_eq!(c.code, Some(Code::L5Q));
        assert_eq!(c.pr_res_m, 0.0);
        assert_eq!(c.cno_dbhz, 27);
        assert_eq!(c.quality, SignalQuality::Other(9));
        assert_eq!(c.correction_source, CorrectionSource::Other(9));
        assert_eq!(c.iono_model, IonoModel::Other(5));
        assert_eq!(c.health, Health::Other(3));
        assert!(c.pr_smoothed);
        assert!(!c.pr_used && !c.cr_used && !c.do_used);
        assert!(!c.pr_corr_used && !c.cr_corr_used && !c.do_corr_used);
    }

    #[test]
    fn nav_sig_zero_entries() {
        let nav = decode_sig(sig_header(7, 0)).unwrap();
        assert_eq!(nav.itow_ms, 7);
        assert!(nav.signals.is_empty());
    }

    #[test]
    fn nav_sig_coded_fields_every_value() {
        let one = |sig: u8, quality: u8, corr: u8, iono: u8, flags: u16| {
            let mut p = sig_header(0, 1);
            p.extend(sig_bytes(0, 1, sig, 0, 0, 0, quality, corr, iono, flags));
            decode_sig(p).unwrap().signals.remove(0)
        };
        let quality = [
            SignalQuality::NoSignal,
            SignalQuality::Searching,
            SignalQuality::Acquired,
            SignalQuality::Unusable,
            SignalQuality::CodeLocked,
            SignalQuality::CodeAndCarrierLocked,
            SignalQuality::CodeAndCarrierLocked,
            SignalQuality::CodeAndCarrierLocked,
            SignalQuality::Other(8),
        ];
        for (raw, want) in quality.into_iter().enumerate() {
            assert_eq!(one(0, raw as u8, 0, 0, 0).quality, want, "quality {raw}");
        }
        let corr = [
            CorrectionSource::None,
            CorrectionSource::Sbas,
            CorrectionSource::BeiDou,
            CorrectionSource::Rtcm2,
            CorrectionSource::Rtcm3Osr,
            CorrectionSource::Rtcm3Ssr,
            CorrectionSource::Slas,
            CorrectionSource::Spartn,
            CorrectionSource::Clas,
            CorrectionSource::Other(9),
        ];
        for (raw, want) in corr.into_iter().enumerate() {
            assert_eq!(
                one(0, 0, raw as u8, 0, 0).correction_source,
                want,
                "corr {raw}"
            );
        }
        // ionoModel 0, 1, 2, 3 and 8 are listed; 4 and 255 are not.
        let iono = [
            (0, IonoModel::None),
            (1, IonoModel::KlobucharGps),
            (2, IonoModel::Sbas),
            (3, IonoModel::KlobucharBeiDou),
            (8, IonoModel::DualFrequency),
            (4, IonoModel::Other(4)),
            (255, IonoModel::Other(255)),
        ];
        for (raw, want) in iono {
            assert_eq!(one(0, 0, 0, raw, 0).iono_model, want, "iono {raw}");
        }
        let health = [
            Health::Unknown,
            Health::Healthy,
            Health::Unhealthy,
            Health::Other(3),
        ];
        for (raw, want) in health.into_iter().enumerate() {
            assert_eq!(one(0, 0, 0, 0, raw as u16).health, want, "health {raw}");
        }
        // A signal id that the table of 1.5.4 does not list has no code, but the entry
        // is kept with its raw id.
        let unknown = one(99, 0, 0, 0, 0);
        assert_eq!((unknown.sig_id, unknown.code), (99, None));
        // Health bits alone do not set a flag.
        let h = one(0, 0, 0, 0, 0b11);
        assert!(!h.pr_smoothed && !h.pr_used && !h.cr_used && !h.do_used);
    }

    #[test]
    fn nav_sig_bad_size_and_version_are_errors() {
        let good = sig_payload();
        assert!(decode_sig(good.clone()).is_ok());
        let mut short = good.clone();
        short.pop();
        let mut long = good.clone();
        long.push(0);
        let mut version1 = good.clone();
        version1[4] = 1;
        let mut more = good.clone();
        more[5] = 4;
        for bad in [short, long, version1, more] {
            assert!(matches!(
                decode_sig(bad),
                Err(Error::Ubx {
                    class: 0x01,
                    id: 0x43,
                    ..
                })
            ));
        }
        for len in 0..good.len() {
            assert!(decode_sig(good[..len].to_vec()).is_err(), "len {len}");
        }
    }

    #[test]
    fn both_messages_have_their_class_and_id() {
        // 3.15.16 and 3.15.18: 0x01 0x35 and 0x01 0x43. A frame with the other id is
        // not decoded.
        let sat = Frame::new(0x01, 0x35, sat_header(0, 0)).unwrap();
        assert!(sat.decode::<NavSat>().is_some());
        assert!(sat.decode::<NavSig>().is_none());
    }
}
