//! UBX-NAV-PVT, UBX-NAV-HPPOSLLH and UBX-NAV-DOP (3.15.13, 3.15.7 and 3.15.3 of
//! UBX-22008968 R01).
//!
//! The three messages describe the fix of the receiver. The C reference does not
//! decode them; the interface description is the only source.
//!
//! Values come in natural units as `f64`: degrees, metres, metres per second and
//! seconds. A value that a flag of the message marks as not valid is an `Option`.
//! A coded field has an enum with a variant `Other` for a value that the document
//! does not list, so a newer firmware does not make the whole message fail.
//!
//! ```
//! use rtklib2_formats::ubx::Frame;
//! use rtklib2_formats::ubx::nav::NavDop;
//!
//! // UBX-NAV-DOP (3.15.3): iTOW 1000 ms, then seven DOP values of scale 0.01.
//! let mut payload = 1000u32.to_le_bytes().to_vec();
//! for dop in [156u16, 100, 50, 120, 90, 60, 70] {
//!     payload.extend_from_slice(&dop.to_le_bytes());
//! }
//! let frame = Frame::new(0x01, 0x04, payload).unwrap();
//! let dop = frame.decode::<NavDop>().unwrap().unwrap();
//! assert_eq!(dop.gdop, 1.56);
//! assert_eq!(dop.itow_ms, 1000);
//! ```

use super::Message;
use super::frame::Fields;
use crate::Error;

/// Class of the UBX-NAV messages (3.15).
const CLASS_NAV: u8 = 0x01;

// The scale constants below hold the inverse of a documented scale (for example 1e7
// for the scale 1e-7 deg), and the code divides by them. The values 1e2 to 1e9 are
// exact in `f64`, so a division of an integer by one of them gives the `f64` that is
// nearest to the documented decimal value. The tests compare with hand-written
// decimals for this reason.

/// Milliseconds in a second (unit of `iTOW`, 3.15.3, 3.15.7, 3.15.13).
const MS_PER_S: f64 = 1e3;

/// Nanoseconds in a second (unit of `tAcc` and `nano`, 3.15.13).
const NS_PER_S: f64 = 1e9;

/// `lon` and `lat` have the scale 1e-7 deg (3.15.7, 3.15.13): this is its inverse.
const LON_LAT_PER_DEG: f64 = 1e7;

/// The high precision parts of `lon` and `lat` have the scale 1e-9 deg (3.15.7).
const LON_LAT_HP_PER_DEG: f64 = 1e9;

/// Millimetres in a metre. Unit of `height`, `hMSL`, `hAcc` and `vAcc` (mm), and of
/// `velN`, `velE`, `velD`, `gSpeed` and `sAcc` (mm/s) of 3.15.13, and of `height` and
/// `hMSL` of 3.15.7.
const MM_PER_M: f64 = 1e3;

/// A unit of 0.1 mm per metre (`hAcc` and `vAcc` of 3.15.7, `heightHp` and `hMSLHp`).
const TENTH_MM_PER_M: f64 = 1e4;

/// `headMot`, `headAcc` and `headVeh` have the scale 1e-5 deg (3.15.13).
const HEADING_PER_DEG: f64 = 1e5;

/// `magDec` and `magAcc` have the scale 1e-2 deg (3.15.13).
const MAG_PER_DEG: f64 = 1e2;

/// All DOP values have the scale 0.01 (3.15.3, `pDOP` in 3.15.13): this is its
/// inverse.
const DOP_STEPS_PER_UNIT: f64 = 1e2;

/// Time of week in seconds from `iTOW` in milliseconds (3.15.3, 3.15.7, 3.15.13).
fn time_of_week_s(itow_ms: u32) -> f64 {
    f64::from(itow_ms) / MS_PER_S
}

/// The last value of `lastCorrectionAge` that has its own range: 11 is 90 to 120 s
/// (3.15.13). The value 12 and above means 120 s or more.
const CORRECTION_AGE_LAST_RANGE: u8 = 11;

/// Lower bounds in seconds of the ranges of `lastCorrectionAge` 1 to 12 (3.15.13);
/// the upper bound of a range is the lower bound of the next one.
const CORRECTION_AGE_BOUNDS_S: [f64; 12] = [
    0.0, 1.0, 2.0, 5.0, 10.0, 15.0, 20.0, 30.0, 45.0, 60.0, 90.0, 120.0,
];

// Offsets, sizes and masks of UBX-NAV-PVT (3.15.13).
mod pvt {
    /// Size of the payload.
    pub(super) const LEN: usize = 92;
    /// `iTOW`, U4.
    pub(super) const ITOW: usize = 0;
    /// `year`, U2.
    pub(super) const YEAR: usize = 4;
    /// `month`, U1.
    pub(super) const MONTH: usize = 6;
    /// `day`, U1.
    pub(super) const DAY: usize = 7;
    /// `hour`, U1.
    pub(super) const HOUR: usize = 8;
    /// `min`, U1.
    pub(super) const MIN: usize = 9;
    /// `sec`, U1.
    pub(super) const SEC: usize = 10;
    /// `valid`, X1.
    pub(super) const VALID: usize = 11;
    /// `tAcc`, U4.
    pub(super) const T_ACC: usize = 12;
    /// `nano`, I4.
    pub(super) const NANO: usize = 16;
    /// `fixType`, U1.
    pub(super) const FIX_TYPE: usize = 20;
    /// `flags`, X1.
    pub(super) const FLAGS: usize = 21;
    /// `flags2`, X1.
    pub(super) const FLAGS2: usize = 22;
    /// `numSV`, U1.
    pub(super) const NUM_SV: usize = 23;
    /// `lon`, I4.
    pub(super) const LON: usize = 24;
    /// `lat`, I4.
    pub(super) const LAT: usize = 28;
    /// `height`, I4.
    pub(super) const HEIGHT: usize = 32;
    /// `hMSL`, I4.
    pub(super) const HMSL: usize = 36;
    /// `hAcc`, U4.
    pub(super) const H_ACC: usize = 40;
    /// `vAcc`, U4.
    pub(super) const V_ACC: usize = 44;
    /// `velN`, I4.
    pub(super) const VEL_N: usize = 48;
    /// `velE`, I4.
    pub(super) const VEL_E: usize = 52;
    /// `velD`, I4.
    pub(super) const VEL_D: usize = 56;
    /// `gSpeed`, I4.
    pub(super) const G_SPEED: usize = 60;
    /// `headMot`, I4.
    pub(super) const HEAD_MOT: usize = 64;
    /// `sAcc`, U4.
    pub(super) const S_ACC: usize = 68;
    /// `headAcc`, U4.
    pub(super) const HEAD_ACC: usize = 72;
    /// `pDOP`, U2.
    pub(super) const P_DOP: usize = 76;
    /// `flags3`, X2.
    pub(super) const FLAGS3: usize = 78;
    /// `headVeh`, I4 (the bytes 80 to 83 are `reserved0`).
    pub(super) const HEAD_VEH: usize = 84;
    /// `magDec`, I2.
    pub(super) const MAG_DEC: usize = 88;
    /// `magAcc`, U2.
    pub(super) const MAG_ACC: usize = 90;

    /// `valid` bit 0, `validDate`.
    pub(super) const VALID_DATE: u8 = 1 << 0;
    /// `valid` bit 1, `validTime`.
    pub(super) const VALID_TIME: u8 = 1 << 1;
    /// `valid` bit 2, `fullyResolved`.
    pub(super) const FULLY_RESOLVED: u8 = 1 << 2;
    /// `valid` bit 3, `validMag`.
    pub(super) const VALID_MAG: u8 = 1 << 3;

    /// `flags` bit 0, `gnssFixOK`.
    pub(super) const GNSS_FIX_OK: u8 = 1 << 0;
    /// `flags` bit 1, `diffSoln`.
    pub(super) const DIFF_SOLN: u8 = 1 << 1;
    /// `flags` bits 4 to 2, `psmState`: shift.
    pub(super) const PSM_SHIFT: u32 = 2;
    /// `flags` bits 4 to 2, `psmState`: mask after the shift (3 bits).
    pub(super) const PSM_MASK: u8 = 0b111;
    /// `flags` bit 5, `headVehValid`.
    pub(super) const HEAD_VEH_VALID: u8 = 1 << 5;
    /// `flags` bits 7 to 6, `carrSoln`: shift.
    pub(super) const CARR_SHIFT: u32 = 6;
    /// `flags` bits 7 to 6, `carrSoln`: mask after the shift (2 bits).
    pub(super) const CARR_MASK: u8 = 0b11;

    /// `flags2` bit 5, `confirmedAvai`.
    pub(super) const CONFIRMED_AVAI: u8 = 1 << 5;
    /// `flags2` bit 6, `confirmedDate`.
    pub(super) const CONFIRMED_DATE: u8 = 1 << 6;
    /// `flags2` bit 7, `confirmedTime`.
    pub(super) const CONFIRMED_TIME: u8 = 1 << 7;

    /// `flags3` bit 0, `invalidLlh`.
    pub(super) const INVALID_LLH: u16 = 1 << 0;
    /// `flags3` bits 4 to 1, `lastCorrectionAge`: shift.
    pub(super) const CORR_AGE_SHIFT: u32 = 1;
    /// `flags3` bits 4 to 1, `lastCorrectionAge`: mask after the shift (4 bits).
    pub(super) const CORR_AGE_MASK: u16 = 0b1111;
}

// Offsets, sizes and masks of UBX-NAV-HPPOSLLH (3.15.7).
mod hp {
    /// Size of the payload.
    pub(super) const LEN: usize = 36;
    /// `version`, U1 (the bytes 1 and 2 are `reserved0`).
    pub(super) const VERSION: usize = 0;
    /// The only version that the document describes (`0x00`).
    pub(super) const VERSION_VALUE: u8 = 0x00;
    /// `flags`, X1.
    pub(super) const FLAGS: usize = 3;
    /// `iTOW`, U4.
    pub(super) const ITOW: usize = 4;
    /// `lon`, I4.
    pub(super) const LON: usize = 8;
    /// `lat`, I4.
    pub(super) const LAT: usize = 12;
    /// `height`, I4.
    pub(super) const HEIGHT: usize = 16;
    /// `hMSL`, I4.
    pub(super) const HMSL: usize = 20;
    /// `lonHp`, I1.
    pub(super) const LON_HP: usize = 24;
    /// `latHp`, I1.
    pub(super) const LAT_HP: usize = 25;
    /// `heightHp`, I1.
    pub(super) const HEIGHT_HP: usize = 26;
    /// `hMSLHp`, I1.
    pub(super) const HMSL_HP: usize = 27;
    /// `hAcc`, U4.
    pub(super) const H_ACC: usize = 28;
    /// `vAcc`, U4.
    pub(super) const V_ACC: usize = 32;
    /// `flags` bit 0, `invalidLlh`.
    pub(super) const INVALID_LLH: u8 = 1 << 0;
}

// Offsets and size of UBX-NAV-DOP (3.15.3).
mod dop {
    /// Size of the payload.
    pub(super) const LEN: usize = 18;
    /// `iTOW`, U4.
    pub(super) const ITOW: usize = 0;
    /// `gDOP`, U2.
    pub(super) const G_DOP: usize = 4;
    /// `pDOP`, U2.
    pub(super) const P_DOP: usize = 6;
    /// `tDOP`, U2.
    pub(super) const T_DOP: usize = 8;
    /// `vDOP`, U2.
    pub(super) const V_DOP: usize = 10;
    /// `hDOP`, U2.
    pub(super) const H_DOP: usize = 12;
    /// `nDOP`, U2.
    pub(super) const N_DOP: usize = 14;
    /// `eDOP`, U2.
    pub(super) const E_DOP: usize = 16;
}

/// Type of the fix, `fixType` of UBX-NAV-PVT (3.15.13).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FixType {
    /// 0, no fix.
    NoFix,
    /// 1, dead reckoning only.
    DeadReckoning,
    /// 2, 2D fix.
    Fix2D,
    /// 3, 3D fix.
    Fix3D,
    /// 4, GNSS and dead reckoning combined.
    GnssDeadReckoning,
    /// 5, time only fix.
    TimeOnly,
    /// A value that the document does not list.
    Other(u8),
}

impl FixType {
    fn from_code(code: u8) -> FixType {
        match code {
            0 => FixType::NoFix,
            1 => FixType::DeadReckoning,
            2 => FixType::Fix2D,
            3 => FixType::Fix3D,
            4 => FixType::GnssDeadReckoning,
            5 => FixType::TimeOnly,
            other => FixType::Other(other),
        }
    }
}

/// Carrier phase solution status, `carrSoln` of UBX-NAV-PVT (3.15.13).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CarrierSolution {
    /// 0, no carrier phase range solution.
    None,
    /// 1, carrier phase range solution with floating ambiguities.
    Float,
    /// 2, carrier phase range solution with fixed ambiguities.
    Fixed,
    /// A value that the document does not list.
    Other(u8),
}

impl CarrierSolution {
    fn from_code(code: u8) -> CarrierSolution {
        match code {
            0 => CarrierSolution::None,
            1 => CarrierSolution::Float,
            2 => CarrierSolution::Fixed,
            other => CarrierSolution::Other(other),
        }
    }
}

/// Power save mode state, `psmState` of UBX-NAV-PVT (3.15.13).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PowerSaveState {
    /// 0, power save mode is not active.
    NotActive,
    /// 1, enabled (an intermediate state before acquisition).
    Enabled,
    /// 2, acquisition.
    Acquisition,
    /// 3, tracking.
    Tracking,
    /// 4, power optimized tracking.
    PowerOptimizedTracking,
    /// 5, inactive.
    Inactive,
    /// A value that the document does not list.
    Other(u8),
}

impl PowerSaveState {
    fn from_code(code: u8) -> PowerSaveState {
        match code {
            0 => PowerSaveState::NotActive,
            1 => PowerSaveState::Enabled,
            2 => PowerSaveState::Acquisition,
            3 => PowerSaveState::Tracking,
            4 => PowerSaveState::PowerOptimizedTracking,
            5 => PowerSaveState::Inactive,
            other => PowerSaveState::Other(other),
        }
    }
}

/// UTC date of UBX-NAV-PVT, valid when `validDate` is set.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct UtcDate {
    /// Year (`year`).
    pub year: u16,
    /// Month, 1 to 12 (`month`).
    pub month: u8,
    /// Day of month, 1 to 31 (`day`).
    pub day: u8,
}

/// UTC time of day of UBX-NAV-PVT, valid when `validTime` is set.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct UtcTime {
    /// Hour of day, 0 to 23 (`hour`).
    pub hour: u8,
    /// Minute of hour, 0 to 59 (`min`).
    pub minute: u8,
    /// Second of minute, 0 to 60; 60 is a leap second (`sec`).
    pub second: u8,
    /// Fraction of the second in seconds, -1 to 1 (`nano` in ns, scaled).
    pub fraction_s: f64,
}

/// Geodetic position of UBX-NAV-PVT, valid when `invalidLlh` is not set.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Position {
    /// Longitude in degrees (`lon`).
    pub lon_deg: f64,
    /// Latitude in degrees (`lat`).
    pub lat_deg: f64,
    /// Height above the ellipsoid in metres (`height`).
    pub height_m: f64,
    /// Height above mean sea level in metres (`hMSL`).
    pub hmsl_m: f64,
}

/// Age of the most recent differential correction, `lastCorrectionAge` of
/// UBX-NAV-PVT (3.15.13). The receiver gives a range, not a value.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CorrectionAge {
    /// Lower bound of the age in seconds (inclusive).
    pub min_s: f64,
    /// Upper bound of the age in seconds (exclusive); `None` for 120 s or more.
    pub max_s: Option<f64>,
}

impl CorrectionAge {
    /// The range of a code 1 or more; `None` for 0 (not available).
    fn from_code(code: u8) -> Option<CorrectionAge> {
        if code == 0 {
            return None;
        }
        let index = usize::from(code.min(CORRECTION_AGE_LAST_RANGE + 1));
        let min_s = CORRECTION_AGE_BOUNDS_S[index - 1];
        let max_s = if code > CORRECTION_AGE_LAST_RANGE {
            None
        } else {
            Some(CORRECTION_AGE_BOUNDS_S[index])
        };
        Some(CorrectionAge { min_s, max_s })
    }
}

/// UBX-NAV-PVT (0x01 0x07, 3.15.13): position, velocity and time of the fix.
///
/// Distances are in metres, speeds in metres per second, angles in degrees and
/// times in seconds. The 4 reserved bytes (80 to 83) are not read.
#[derive(Clone, Debug, PartialEq)]
pub struct NavPvt {
    /// GPS time of week of the epoch in milliseconds (`iTOW`).
    pub itow_ms: u32,
    /// GPS time of week of the epoch in seconds (`iTOW`).
    pub time_of_week_s: f64,
    /// UTC date; `None` when `validDate` is 0.
    pub utc_date: Option<UtcDate>,
    /// UTC time of day; `None` when `validTime` is 0.
    pub utc_time: Option<UtcTime>,
    /// `fullyResolved`: the time of day has no seconds uncertainty.
    pub fully_resolved: bool,
    /// Time accuracy estimate (UTC) in seconds (`tAcc`).
    pub time_accuracy_s: f64,
    /// Type of the fix (`fixType`).
    pub fix_type: FixType,
    /// `gnssFixOK`: the fix is valid (within the DOP and accuracy masks).
    pub gnss_fix_ok: bool,
    /// `diffSoln`: differential corrections were applied.
    pub diff_soln: bool,
    /// Power save mode state (`psmState`).
    pub power_save_state: PowerSaveState,
    /// Carrier phase solution status (`carrSoln`).
    pub carrier_solution: CarrierSolution,
    /// `confirmedAvai`: the validity confirmation of date and time is available.
    pub confirmed_avai: bool,
    /// `confirmedDate`: the UTC date could be confirmed.
    pub confirmed_date: bool,
    /// `confirmedTime`: the UTC time of day could be confirmed.
    pub confirmed_time: bool,
    /// Number of satellites used in the solution (`numSV`).
    pub num_sv: u8,
    /// Position; `None` when `invalidLlh` is set.
    pub position: Option<Position>,
    /// Horizontal accuracy estimate in metres (`hAcc`).
    pub h_acc_m: f64,
    /// Vertical accuracy estimate in metres (`vAcc`).
    pub v_acc_m: f64,
    /// North velocity in metres per second (`velN`).
    pub vel_n_mps: f64,
    /// East velocity in metres per second (`velE`).
    pub vel_e_mps: f64,
    /// Down velocity in metres per second (`velD`).
    pub vel_d_mps: f64,
    /// Ground speed (2D) in metres per second (`gSpeed`).
    pub g_speed_mps: f64,
    /// Heading of motion (2D) in degrees (`headMot`).
    pub head_mot_deg: f64,
    /// Speed accuracy estimate in metres per second (`sAcc`).
    pub s_acc_mps: f64,
    /// Heading accuracy estimate in degrees (`headAcc`).
    pub head_acc_deg: f64,
    /// Position DOP (`pDOP`).
    pub pdop: f64,
    /// Age of the last differential correction; `None` when not available.
    pub correction_age: Option<CorrectionAge>,
    /// Heading of the vehicle (2D) in degrees; `None` when `headVehValid` is 0.
    pub head_veh_deg: Option<f64>,
    /// Magnetic declination in degrees; `None` when `validMag` is 0.
    pub mag_dec_deg: Option<f64>,
    /// Accuracy of the magnetic declination in degrees; `None` when `validMag` is 0.
    pub mag_acc_deg: Option<f64>,
}

impl Message for NavPvt {
    const CLASS: u8 = CLASS_NAV;
    const ID: u8 = 0x07;
    const NAME: &'static str = "NAV-PVT";

    fn from_payload(payload: &[u8]) -> Result<NavPvt, Error> {
        let f = Fields::new(Self::CLASS, Self::ID, payload);
        f.expect_len(pvt::LEN)?;
        let itow_ms = f.u4(pvt::ITOW)?;
        let valid = f.x1(pvt::VALID)?;
        let flags = f.x1(pvt::FLAGS)?;
        let flags2 = f.x1(pvt::FLAGS2)?;
        let flags3 = f.x2(pvt::FLAGS3)?;

        let utc_date = if valid & pvt::VALID_DATE != 0 {
            Some(UtcDate {
                year: f.u2(pvt::YEAR)?,
                month: f.u1(pvt::MONTH)?,
                day: f.u1(pvt::DAY)?,
            })
        } else {
            None
        };
        let utc_time = if valid & pvt::VALID_TIME != 0 {
            Some(UtcTime {
                hour: f.u1(pvt::HOUR)?,
                minute: f.u1(pvt::MIN)?,
                second: f.u1(pvt::SEC)?,
                fraction_s: f64::from(f.i4(pvt::NANO)?) / NS_PER_S,
            })
        } else {
            None
        };
        let position = if flags3 & pvt::INVALID_LLH == 0 {
            Some(Position {
                lon_deg: f64::from(f.i4(pvt::LON)?) / LON_LAT_PER_DEG,
                lat_deg: f64::from(f.i4(pvt::LAT)?) / LON_LAT_PER_DEG,
                height_m: f64::from(f.i4(pvt::HEIGHT)?) / MM_PER_M,
                hmsl_m: f64::from(f.i4(pvt::HMSL)?) / MM_PER_M,
            })
        } else {
            None
        };
        let head_veh_deg = if flags & pvt::HEAD_VEH_VALID != 0 {
            Some(f64::from(f.i4(pvt::HEAD_VEH)?) / HEADING_PER_DEG)
        } else {
            None
        };
        let (mag_dec_deg, mag_acc_deg) = if valid & pvt::VALID_MAG != 0 {
            (
                Some(f64::from(f.i2(pvt::MAG_DEC)?) / MAG_PER_DEG),
                Some(f64::from(f.u2(pvt::MAG_ACC)?) / MAG_PER_DEG),
            )
        } else {
            (None, None)
        };
        let correction_age =
            CorrectionAge::from_code(((flags3 >> pvt::CORR_AGE_SHIFT) & pvt::CORR_AGE_MASK) as u8);

        Ok(NavPvt {
            itow_ms,
            time_of_week_s: time_of_week_s(itow_ms),
            utc_date,
            utc_time,
            fully_resolved: valid & pvt::FULLY_RESOLVED != 0,
            time_accuracy_s: f64::from(f.u4(pvt::T_ACC)?) / NS_PER_S,
            fix_type: FixType::from_code(f.u1(pvt::FIX_TYPE)?),
            gnss_fix_ok: flags & pvt::GNSS_FIX_OK != 0,
            diff_soln: flags & pvt::DIFF_SOLN != 0,
            power_save_state: PowerSaveState::from_code((flags >> pvt::PSM_SHIFT) & pvt::PSM_MASK),
            carrier_solution: CarrierSolution::from_code(
                (flags >> pvt::CARR_SHIFT) & pvt::CARR_MASK,
            ),
            confirmed_avai: flags2 & pvt::CONFIRMED_AVAI != 0,
            confirmed_date: flags2 & pvt::CONFIRMED_DATE != 0,
            confirmed_time: flags2 & pvt::CONFIRMED_TIME != 0,
            num_sv: f.u1(pvt::NUM_SV)?,
            position,
            h_acc_m: f64::from(f.u4(pvt::H_ACC)?) / MM_PER_M,
            v_acc_m: f64::from(f.u4(pvt::V_ACC)?) / MM_PER_M,
            vel_n_mps: f64::from(f.i4(pvt::VEL_N)?) / MM_PER_M,
            vel_e_mps: f64::from(f.i4(pvt::VEL_E)?) / MM_PER_M,
            vel_d_mps: f64::from(f.i4(pvt::VEL_D)?) / MM_PER_M,
            g_speed_mps: f64::from(f.i4(pvt::G_SPEED)?) / MM_PER_M,
            head_mot_deg: f64::from(f.i4(pvt::HEAD_MOT)?) / HEADING_PER_DEG,
            s_acc_mps: f64::from(f.u4(pvt::S_ACC)?) / MM_PER_M,
            head_acc_deg: f64::from(f.u4(pvt::HEAD_ACC)?) / HEADING_PER_DEG,
            pdop: f64::from(f.u2(pvt::P_DOP)?) / DOP_STEPS_PER_UNIT,
            correction_age,
            head_veh_deg,
            mag_dec_deg,
            mag_acc_deg,
        })
    }
}

/// High precision position of UBX-NAV-HPPOSLLH, valid when `invalidLlh` is not set.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HpPosition {
    /// Longitude in degrees: `lon` * 1e-7 + `lonHp` * 1e-9.
    pub lon_deg: f64,
    /// Latitude in degrees: `lat` * 1e-7 + `latHp` * 1e-9.
    pub lat_deg: f64,
    /// Height above the ellipsoid in metres: `height` mm + `heightHp` * 0.1 mm.
    pub height_m: f64,
    /// Height above mean sea level in metres: `hMSL` mm + `hMSLHp` * 0.1 mm.
    pub hmsl_m: f64,
}

/// UBX-NAV-HPPOSLLH (0x01 0x14, 3.15.7): high precision geodetic position.
///
/// The document describes only version `0x00`; another version is an error. The
/// reserved bytes 1 and 2 are not read. The position is in the ellipsoid that the
/// receiver uses (WGS 84 by default).
#[derive(Clone, Debug, PartialEq)]
pub struct NavHpPosLlh {
    /// GPS time of week of the epoch in milliseconds (`iTOW`).
    pub itow_ms: u32,
    /// GPS time of week of the epoch in seconds (`iTOW`).
    pub time_of_week_s: f64,
    /// Position; `None` when `invalidLlh` is set.
    pub position: Option<HpPosition>,
    /// Horizontal accuracy estimate in metres (`hAcc`, unit 0.1 mm).
    pub h_acc_m: f64,
    /// Vertical accuracy estimate in metres (`vAcc`, unit 0.1 mm).
    pub v_acc_m: f64,
}

impl Message for NavHpPosLlh {
    const CLASS: u8 = CLASS_NAV;
    const ID: u8 = 0x14;
    const NAME: &'static str = "NAV-HPPOSLLH";

    fn from_payload(payload: &[u8]) -> Result<NavHpPosLlh, Error> {
        let f = Fields::new(Self::CLASS, Self::ID, payload);
        f.expect_len(hp::LEN)?;
        if f.u1(hp::VERSION)? != hp::VERSION_VALUE {
            return Err(f.error("unsupported message version"));
        }
        let itow_ms = f.u4(hp::ITOW)?;
        let position = if f.x1(hp::FLAGS)? & hp::INVALID_LLH == 0 {
            Some(HpPosition {
                lon_deg: f64::from(f.i4(hp::LON)?) / LON_LAT_PER_DEG
                    + f64::from(f.i1(hp::LON_HP)?) / LON_LAT_HP_PER_DEG,
                lat_deg: f64::from(f.i4(hp::LAT)?) / LON_LAT_PER_DEG
                    + f64::from(f.i1(hp::LAT_HP)?) / LON_LAT_HP_PER_DEG,
                height_m: f64::from(f.i4(hp::HEIGHT)?) / MM_PER_M
                    + f64::from(f.i1(hp::HEIGHT_HP)?) / TENTH_MM_PER_M,
                hmsl_m: f64::from(f.i4(hp::HMSL)?) / MM_PER_M
                    + f64::from(f.i1(hp::HMSL_HP)?) / TENTH_MM_PER_M,
            })
        } else {
            None
        };
        Ok(NavHpPosLlh {
            itow_ms,
            time_of_week_s: time_of_week_s(itow_ms),
            position,
            h_acc_m: f64::from(f.u4(hp::H_ACC)?) / TENTH_MM_PER_M,
            v_acc_m: f64::from(f.u4(hp::V_ACC)?) / TENTH_MM_PER_M,
        })
    }
}

/// UBX-NAV-DOP (0x01 0x04, 3.15.3): dilution of precision. All values are
/// dimensionless.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NavDop {
    /// GPS time of week of the epoch in milliseconds (`iTOW`).
    pub itow_ms: u32,
    /// GPS time of week of the epoch in seconds (`iTOW`).
    pub time_of_week_s: f64,
    /// Geometric DOP (`gDOP`).
    pub gdop: f64,
    /// Position DOP (`pDOP`).
    pub pdop: f64,
    /// Time DOP (`tDOP`).
    pub tdop: f64,
    /// Vertical DOP (`vDOP`).
    pub vdop: f64,
    /// Horizontal DOP (`hDOP`).
    pub hdop: f64,
    /// Northing DOP (`nDOP`).
    pub ndop: f64,
    /// Easting DOP (`eDOP`).
    pub edop: f64,
}

impl Message for NavDop {
    const CLASS: u8 = CLASS_NAV;
    const ID: u8 = 0x04;
    const NAME: &'static str = "NAV-DOP";

    fn from_payload(payload: &[u8]) -> Result<NavDop, Error> {
        let f = Fields::new(Self::CLASS, Self::ID, payload);
        f.expect_len(dop::LEN)?;
        let value = |offset: usize| -> Result<f64, Error> {
            Ok(f64::from(f.u2(offset)?) / DOP_STEPS_PER_UNIT)
        };
        let itow_ms = f.u4(dop::ITOW)?;
        Ok(NavDop {
            itow_ms,
            time_of_week_s: time_of_week_s(itow_ms),
            gdop: value(dop::G_DOP)?,
            pdop: value(dop::P_DOP)?,
            tdop: value(dop::T_DOP)?,
            vdop: value(dop::V_DOP)?,
            hdop: value(dop::H_DOP)?,
            ndop: value(dop::N_DOP)?,
            edop: value(dop::E_DOP)?,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::super::Frame;
    use super::super::frame::PayloadWriter;
    use super::*;

    /// A test value close to the given one; the high precision sums are not exact.
    fn near(a: f64, b: f64) -> bool {
        (a - b).abs() < 1e-12
    }

    // Source of every payload below: the field tables of 3.15.13 (NAV-PVT, 92 bytes),
    // 3.15.7 (NAV-HPPOSLLH, 36 bytes) and 3.15.3 (NAV-DOP, 18 bytes) of UBX-22008968
    // R01, built by hand byte by byte. The expected values are the table values
    // scaled by hand, not taken from the decoder.

    /// The values of one NAV-PVT payload, in the units of the table.
    struct PvtRaw {
        itow: u32,
        year: u16,
        month: u8,
        day: u8,
        hour: u8,
        min: u8,
        sec: u8,
        valid: u8,
        t_acc: u32,
        nano: i32,
        fix_type: u8,
        flags: u8,
        flags2: u8,
        num_sv: u8,
        lon: i32,
        h_acc: u32,
        v_acc: u32,
        s_acc: u32,
        head_acc: u32,
        p_dop: u16,
        flags3: u16,
        mag_acc: u16,
    }

    fn pvt_payload(r: &PvtRaw) -> Vec<u8> {
        let mut w = PayloadWriter::new();
        w.put_u4(r.itow) // 0 iTOW
            .put_u2(r.year) // 4 year
            .put_u1(r.month) // 6 month
            .put_u1(r.day) // 7 day
            .put_u1(r.hour) // 8 hour
            .put_u1(r.min) // 9 min
            .put_u1(r.sec) // 10 sec
            .put_u1(r.valid) // 11 valid
            .put_u4(r.t_acc) // 12 tAcc
            .put_i4(r.nano) // 16 nano
            .put_u1(r.fix_type) // 20 fixType
            .put_u1(r.flags) // 21 flags
            .put_u1(r.flags2) // 22 flags2
            .put_u1(r.num_sv) // 23 numSV
            .put_i4(r.lon) // 24 lon
            .put_i4(-452_345_678) // 28 lat
            .put_i4(-1_234_567) // 32 height
            .put_i4(-2_345_678) // 36 hMSL
            .put_u4(r.h_acc) // 40 hAcc
            .put_u4(r.v_acc) // 44 vAcc
            .put_i4(-1_500) // 48 velN
            .put_i4(-2_500) // 52 velE
            .put_i4(-3_500) // 56 velD
            .put_i4(-4_500) // 60 gSpeed
            .put_i4(-17_250_000) // 64 headMot
            .put_u4(r.s_acc) // 68 sAcc
            .put_u4(r.head_acc) // 72 headAcc
            .put_u2(r.p_dop) // 76 pDOP
            .put_u2(r.flags3) // 78 flags3
            .put_bytes(&[0xaa; 4]) // 80 reserved0
            .put_i4(-9_000_000) // 84 headVeh
            .put_i2(-1_234) // 88 magDec
            .put_u2(r.mag_acc); // 90 magAcc
        w.finish()
    }

    /// All flags set; every field has its own value; signed fields are negative,
    /// except `lon` (negative in `nav_pvt_extreme_signed_values`).
    fn pvt_distinct() -> PvtRaw {
        PvtRaw {
            itow: 345_600_123,
            year: 2026,
            month: 12,
            day: 5,
            hour: 14,
            min: 37,
            sec: 59,
            // validDate, validTime, fullyResolved, validMag
            valid: 0b1111,
            t_acc: 12_345,
            nano: -123_456_789,
            fix_type: 3,
            // gnssFixOK, diffSoln, psmState 3, headVehValid, carrSoln 2
            flags: 0b1000_0000 | 0b0010_0000 | (3 << 2) | 0b11,
            // confirmedAvai, confirmedDate, confirmedTime
            flags2: 0b1110_0000,
            num_sv: 23,
            lon: 987_654_321,
            h_acc: 1_111,
            v_acc: 2_222,
            s_acc: 3_333,
            head_acc: 4_444_444,
            p_dop: 155,
            // invalidLlh 0, lastCorrectionAge 7
            flags3: 7 << 1,
            mag_acc: 321,
        }
    }

    #[test]
    fn nav_pvt_every_field() {
        let frame = Frame::new(0x01, 0x07, pvt_payload(&pvt_distinct())).unwrap();
        let p = frame.decode::<NavPvt>().unwrap().unwrap();
        assert_eq!(p.itow_ms, 345_600_123);
        assert_eq!(p.time_of_week_s, 345_600.123);
        assert_eq!(
            p.utc_date,
            Some(UtcDate {
                year: 2026,
                month: 12,
                day: 5
            })
        );
        assert_eq!(
            p.utc_time,
            Some(UtcTime {
                hour: 14,
                minute: 37,
                second: 59,
                fraction_s: -0.123_456_789
            })
        );
        assert!(p.fully_resolved);
        assert_eq!(p.time_accuracy_s, 0.000_012_345);
        assert_eq!(p.fix_type, FixType::Fix3D);
        assert!(p.gnss_fix_ok);
        assert!(p.diff_soln);
        assert_eq!(p.power_save_state, PowerSaveState::Tracking);
        assert_eq!(p.carrier_solution, CarrierSolution::Fixed);
        assert!(p.confirmed_avai && p.confirmed_date && p.confirmed_time);
        assert_eq!(p.num_sv, 23);
        assert_eq!(
            p.position,
            Some(Position {
                lon_deg: 98.765_432_1,
                lat_deg: -45.234_567_8,
                height_m: -1_234.567,
                hmsl_m: -2_345.678
            })
        );
        assert_eq!(p.h_acc_m, 1.111);
        assert_eq!(p.v_acc_m, 2.222);
        assert_eq!(p.vel_n_mps, -1.5);
        assert_eq!(p.vel_e_mps, -2.5);
        assert_eq!(p.vel_d_mps, -3.5);
        assert_eq!(p.g_speed_mps, -4.5);
        assert_eq!(p.head_mot_deg, -172.5);
        assert_eq!(p.s_acc_mps, 3.333);
        assert_eq!(p.head_acc_deg, 44.444_44);
        assert_eq!(p.pdop, 1.55);
        // lastCorrectionAge 7: 20 (inclusive) to 30 s.
        assert_eq!(
            p.correction_age,
            Some(CorrectionAge {
                min_s: 20.0,
                max_s: Some(30.0)
            })
        );
        assert_eq!(p.head_veh_deg, Some(-90.0));
        assert_eq!(p.mag_dec_deg, Some(-12.34));
        assert_eq!(p.mag_acc_deg, Some(3.21));
    }

    #[test]
    fn nav_pvt_largest_unsigned_values() {
        let raw = PvtRaw {
            itow: u32::MAX,
            year: u16::MAX,
            month: u8::MAX,
            day: u8::MAX,
            hour: u8::MAX,
            min: u8::MAX,
            sec: u8::MAX,
            num_sv: u8::MAX,
            t_acc: u32::MAX,
            h_acc: u32::MAX,
            v_acc: u32::MAX,
            s_acc: u32::MAX,
            head_acc: u32::MAX,
            p_dop: u16::MAX,
            mag_acc: u16::MAX,
            ..pvt_distinct()
        };
        let frame = Frame::new(0x01, 0x07, pvt_payload(&raw)).unwrap();
        let p = frame.decode::<NavPvt>().unwrap().unwrap();
        assert_eq!(p.itow_ms, 4_294_967_295);
        assert_eq!(p.time_of_week_s, 4_294_967.295);
        let date = p.utc_date.unwrap();
        assert_eq!((date.year, date.month, date.day), (65_535, 255, 255));
        let time = p.utc_time.unwrap();
        assert_eq!((time.hour, time.minute, time.second), (255, 255, 255));
        assert_eq!(p.num_sv, 255);
        assert_eq!(p.time_accuracy_s, 4.294_967_295);
        assert_eq!(p.h_acc_m, 4_294_967.295);
        assert_eq!(p.v_acc_m, 4_294_967.295);
        assert_eq!(p.s_acc_mps, 4_294_967.295);
        assert_eq!(p.head_acc_deg, 42_949.672_95);
        assert_eq!(p.pdop, 655.35);
        assert_eq!(p.mag_acc_deg, Some(655.35));
    }

    #[test]
    fn nav_pvt_extreme_signed_values() {
        // 3.15.13: nano has the range -1e9 to 1e9; lon is I4.
        let raw = PvtRaw {
            nano: -1_000_000_000,
            lon: i32::MIN,
            ..pvt_distinct()
        };
        let frame = Frame::new(0x01, 0x07, pvt_payload(&raw)).unwrap();
        let p = frame.decode::<NavPvt>().unwrap().unwrap();
        assert_eq!(p.utc_time.unwrap().fraction_s, -1.0);
        assert_eq!(p.position.unwrap().lon_deg, -214.748_364_8);
    }

    #[test]
    fn nav_pvt_every_listed_fix_type_and_one_unlisted() {
        // fixType values of 3.15.13 (offset 20) and the value 6 that is not listed.
        let table = [
            (0, FixType::NoFix),
            (1, FixType::DeadReckoning),
            (2, FixType::Fix2D),
            (3, FixType::Fix3D),
            (4, FixType::GnssDeadReckoning),
            (5, FixType::TimeOnly),
            (6, FixType::Other(6)),
            (255, FixType::Other(255)),
        ];
        for (code, expected) in table {
            let raw = PvtRaw {
                fix_type: code,
                ..pvt_distinct()
            };
            let frame = Frame::new(0x01, 0x07, pvt_payload(&raw)).unwrap();
            let p = frame.decode::<NavPvt>().unwrap().unwrap();
            assert_eq!(p.fix_type, expected, "fixType {code}");
        }
    }

    #[test]
    fn nav_pvt_every_carrier_solution_and_psm_state() {
        // carrSoln is flags bits 7 to 6 (0 none, 1 float, 2 fixed; 3 is not listed);
        // psmState is flags bits 4 to 2 (0 to 5 listed; 6 and 7 are not).
        let carrier = [
            (0u8, CarrierSolution::None),
            (1, CarrierSolution::Float),
            (2, CarrierSolution::Fixed),
            (3, CarrierSolution::Other(3)),
        ];
        let psm = [
            (0u8, PowerSaveState::NotActive),
            (1, PowerSaveState::Enabled),
            (2, PowerSaveState::Acquisition),
            (3, PowerSaveState::Tracking),
            (4, PowerSaveState::PowerOptimizedTracking),
            (5, PowerSaveState::Inactive),
            (6, PowerSaveState::Other(6)),
            (7, PowerSaveState::Other(7)),
        ];
        for (c, carrier_expected) in carrier {
            for (s, psm_expected) in psm {
                // The other bits (0, 1 and 5) are 0, so a wrong shift shows.
                let raw = PvtRaw {
                    flags: (c << 6) | (s << 2),
                    ..pvt_distinct()
                };
                let frame = Frame::new(0x01, 0x07, pvt_payload(&raw)).unwrap();
                let p = frame.decode::<NavPvt>().unwrap().unwrap();
                assert_eq!(p.carrier_solution, carrier_expected, "carrSoln {c}");
                assert_eq!(p.power_save_state, psm_expected, "psmState {s}");
                assert!(!p.gnss_fix_ok && !p.diff_soln);
                assert_eq!(p.head_veh_deg, None);
            }
        }
    }

    #[test]
    fn nav_pvt_single_flag_bits() {
        // Each bit alone sets only its own field.
        let one = |flags: u8| {
            let raw = PvtRaw {
                flags,
                ..pvt_distinct()
            };
            let frame = Frame::new(0x01, 0x07, pvt_payload(&raw)).unwrap();
            frame.decode::<NavPvt>().unwrap().unwrap()
        };
        let p = one(0b01);
        assert!(p.gnss_fix_ok && !p.diff_soln);
        let p = one(0b10);
        assert!(!p.gnss_fix_ok && p.diff_soln);
        let p = one(0b0010_0000);
        assert_eq!(p.head_veh_deg, Some(-90.0));
        assert_eq!(p.power_save_state, PowerSaveState::NotActive);
        assert_eq!(p.carrier_solution, CarrierSolution::None);
    }

    #[test]
    fn nav_pvt_invalid_llh_hides_the_position() {
        // flags3 bit 0 (invalidLlh) set; lastCorrectionAge 0 (not available).
        let raw = PvtRaw {
            flags3: 1,
            ..pvt_distinct()
        };
        let frame = Frame::new(0x01, 0x07, pvt_payload(&raw)).unwrap();
        let p = frame.decode::<NavPvt>().unwrap().unwrap();
        assert_eq!(p.position, None);
        assert_eq!(p.correction_age, None);
        // The other values stay.
        assert_eq!(p.num_sv, 23);
        assert_eq!(p.h_acc_m, 1.111);
    }

    #[test]
    fn nav_pvt_validity_flags_of_the_utc_time() {
        // valid bits of 3.15.13: 0 validDate, 1 validTime, 2 fullyResolved, 3 validMag.
        let decode = |valid: u8| {
            let raw = PvtRaw {
                valid,
                ..pvt_distinct()
            };
            let frame = Frame::new(0x01, 0x07, pvt_payload(&raw)).unwrap();
            frame.decode::<NavPvt>().unwrap().unwrap()
        };
        let p = decode(0b0001);
        assert!(p.utc_date.is_some());
        assert_eq!(p.utc_time, None);
        assert!(!p.fully_resolved);
        assert_eq!((p.mag_dec_deg, p.mag_acc_deg), (None, None));
        let p = decode(0b0010);
        assert_eq!(p.utc_date, None);
        assert!(p.utc_time.is_some());
        let p = decode(0b0100);
        assert_eq!((p.utc_date, p.utc_time), (None, None));
        assert!(p.fully_resolved);
        let p = decode(0b1000);
        assert_eq!(p.mag_dec_deg, Some(-12.34));
        assert_eq!(p.mag_acc_deg, Some(3.21));
        assert!(!p.fully_resolved);
    }

    #[test]
    fn nav_pvt_flags2_bits() {
        // flags2 bits 5, 6 and 7 are confirmedAvai, confirmedDate, confirmedTime;
        // bits 0 to 4 are not in the table and must not set them.
        let decode = |flags2: u8| {
            let raw = PvtRaw {
                flags2,
                ..pvt_distinct()
            };
            let frame = Frame::new(0x01, 0x07, pvt_payload(&raw)).unwrap();
            let p = frame.decode::<NavPvt>().unwrap().unwrap();
            (p.confirmed_avai, p.confirmed_date, p.confirmed_time)
        };
        assert_eq!(decode(0b0001_1111), (false, false, false));
        assert_eq!(decode(0b0010_0000), (true, false, false));
        assert_eq!(decode(0b0100_0000), (false, true, false));
        assert_eq!(decode(0b1000_0000), (false, false, true));
    }

    #[test]
    fn nav_pvt_correction_age_ranges() {
        // lastCorrectionAge, flags3 bits 4 to 1 (3.15.13). Bit 0 (invalidLlh) is 0.
        let range = |min_s: f64, max_s: Option<f64>| Some(CorrectionAge { min_s, max_s });
        let table = [
            (0, None),
            (1, range(0.0, Some(1.0))),
            (2, range(1.0, Some(2.0))),
            (3, range(2.0, Some(5.0))),
            (4, range(5.0, Some(10.0))),
            (5, range(10.0, Some(15.0))),
            (6, range(15.0, Some(20.0))),
            (7, range(20.0, Some(30.0))),
            (8, range(30.0, Some(45.0))),
            (9, range(45.0, Some(60.0))),
            (10, range(60.0, Some(90.0))),
            (11, range(90.0, Some(120.0))),
            // 12 and above: 120 s or more.
            (12, range(120.0, None)),
            (13, range(120.0, None)),
            (14, range(120.0, None)),
            (15, range(120.0, None)),
        ];
        for (code, expected) in table {
            let raw = PvtRaw {
                flags3: code << 1,
                ..pvt_distinct()
            };
            let frame = Frame::new(0x01, 0x07, pvt_payload(&raw)).unwrap();
            let p = frame.decode::<NavPvt>().unwrap().unwrap();
            assert_eq!(p.correction_age, expected, "lastCorrectionAge {code}");
            assert!(p.position.is_some());
        }
    }

    /// The values of one NAV-HPPOSLLH payload.
    struct HpRaw {
        version: u8,
        flags: u8,
        itow: u32,
        lat: i32,
        lat_hp: i8,
        hmsl: i32,
        hmsl_hp: i8,
        h_acc: u32,
        v_acc: u32,
    }

    fn hp_payload(r: &HpRaw) -> Vec<u8> {
        let mut w = PayloadWriter::new();
        w.put_u1(r.version) // 0 version
            .put_bytes(&[0xaa; 2]) // 1 reserved0
            .put_u1(r.flags) // 3 flags
            .put_u4(r.itow) // 4 iTOW
            .put_i4(-987_654_321) // 8 lon
            .put_i4(r.lat) // 12 lat
            .put_i4(-1_234_567) // 16 height
            .put_i4(r.hmsl) // 20 hMSL
            .put_i1(-99) // 24 lonHp
            .put_i1(r.lat_hp) // 25 latHp
            .put_i1(-9) // 26 heightHp
            .put_i1(r.hmsl_hp) // 27 hMSLHp
            .put_u4(r.h_acc) // 28 hAcc
            .put_u4(r.v_acc); // 32 vAcc
        w.finish()
    }

    fn hp_distinct() -> HpRaw {
        HpRaw {
            version: 0,
            flags: 0,
            itow: 345_600_456,
            lat: -452_345_678,
            lat_hp: -57,
            hmsl: -2_345_678,
            hmsl_hp: -4,
            h_acc: 12_345,
            v_acc: 54_321,
        }
    }

    #[test]
    fn nav_hpposllh_every_field() {
        let frame = Frame::new(0x01, 0x14, hp_payload(&hp_distinct())).unwrap();
        let p = frame.decode::<NavHpPosLlh>().unwrap().unwrap();
        assert_eq!(p.itow_ms, 345_600_456);
        assert_eq!(p.time_of_week_s, 345_600.456);
        let pos = p.position.unwrap();
        // 3.15.7: precise lon in deg * 1e-7 = lon + lonHp * 1e-2, so
        // -987654321 * 1e-7 + (-99) * 1e-9 = -98.7654321 - 0.000000099.
        assert!(near(pos.lon_deg, -98.765_432_199));
        // -452345678 * 1e-7 + (-57) * 1e-9 = -45.2345678 - 0.000000057.
        assert!(near(pos.lat_deg, -45.234_567_857));
        // Precise height in mm = height + heightHp * 0.1:
        // -1234567 + (-9) * 0.1 = -1234567.9 mm.
        assert!(near(pos.height_m, -1_234.567_9));
        // -2345678 + (-4) * 0.1 = -2345678.4 mm.
        assert!(near(pos.hmsl_m, -2_345.678_4));
        // hAcc and vAcc have the unit 0.1 mm.
        assert!(near(p.h_acc_m, 1.2345));
        assert!(near(p.v_acc_m, 5.4321));
    }

    #[test]
    fn nav_hpposllh_mixed_signs_of_value_and_high_precision_part() {
        // lat 452345678 * 1e-7 + (-57) * 1e-9 = 45.2345678 - 0.000000057
        // = 45.234567743 deg; hMSL 2345678 + (-4) * 0.1 = 2345677.6 mm.
        let raw = HpRaw {
            lat: 452_345_678,
            hmsl: 2_345_678,
            ..hp_distinct()
        };
        let frame = Frame::new(0x01, 0x14, hp_payload(&raw)).unwrap();
        let pos = frame
            .decode::<NavHpPosLlh>()
            .unwrap()
            .unwrap()
            .position
            .unwrap();
        assert!(near(pos.lat_deg, 45.234_567_743));
        assert!(near(pos.hmsl_m, 2_345.677_6));
        // The reverse: lat -452345678 with latHp +57 = -45.234567743 deg;
        // hMSL -2345678 with hMSLHp +4 = -2345677.6 mm.
        let raw = HpRaw {
            lat_hp: 57,
            hmsl_hp: 4,
            ..hp_distinct()
        };
        let frame = Frame::new(0x01, 0x14, hp_payload(&raw)).unwrap();
        let pos = frame
            .decode::<NavHpPosLlh>()
            .unwrap()
            .unwrap()
            .position
            .unwrap();
        assert!(near(pos.lat_deg, -45.234_567_743));
        assert!(near(pos.hmsl_m, -2_345.677_6));
    }

    #[test]
    fn nav_hpposllh_largest_unsigned_values() {
        let raw = HpRaw {
            itow: u32::MAX,
            h_acc: u32::MAX,
            v_acc: u32::MAX,
            ..hp_distinct()
        };
        let frame = Frame::new(0x01, 0x14, hp_payload(&raw)).unwrap();
        let p = frame.decode::<NavHpPosLlh>().unwrap().unwrap();
        assert_eq!(p.itow_ms, 4_294_967_295);
        assert_eq!(p.time_of_week_s, 4_294_967.295);
        // 4294967295 * 0.1 mm = 429496.7295 m.
        assert!(near(p.h_acc_m, 429_496.729_5));
        assert!(near(p.v_acc_m, 429_496.729_5));
    }

    #[test]
    fn nav_hpposllh_invalid_llh_hides_the_position() {
        // flags bit 0 (offset 3) is invalidLlh; the other bits do not count.
        let raw = HpRaw {
            flags: 0b0000_0001,
            ..hp_distinct()
        };
        let frame = Frame::new(0x01, 0x14, hp_payload(&raw)).unwrap();
        let p = frame.decode::<NavHpPosLlh>().unwrap().unwrap();
        assert_eq!(p.position, None);
        assert!(near(p.h_acc_m, 1.2345));
        let raw = HpRaw {
            flags: 0b1111_1110,
            ..hp_distinct()
        };
        let frame = Frame::new(0x01, 0x14, hp_payload(&raw)).unwrap();
        let p = frame.decode::<NavHpPosLlh>().unwrap().unwrap();
        assert!(p.position.is_some());
    }

    #[test]
    fn nav_hpposllh_wrong_version_is_an_error() {
        // 3.15.7: the version is 0x00 for this layout.
        for version in [1u8, 2, 0xff] {
            let raw = HpRaw {
                version,
                ..hp_distinct()
            };
            let frame = Frame::new(0x01, 0x14, hp_payload(&raw)).unwrap();
            assert!(matches!(
                frame.decode::<NavHpPosLlh>(),
                Some(Err(Error::Ubx {
                    class: 0x01,
                    id: 0x14,
                    reason: "unsupported message version"
                }))
            ));
        }
    }

    #[test]
    fn nav_dop_every_field() {
        let mut w = PayloadWriter::new();
        w.put_u4(345_600_789) // 0 iTOW
            .put_u2(101) // 4 gDOP
            .put_u2(202) // 6 pDOP
            .put_u2(303) // 8 tDOP
            .put_u2(404) // 10 vDOP
            .put_u2(505) // 12 hDOP
            .put_u2(606) // 14 nDOP
            .put_u2(707); // 16 eDOP
        let frame = Frame::new(0x01, 0x04, w.finish()).unwrap();
        let d = frame.decode::<NavDop>().unwrap().unwrap();
        assert_eq!(d.itow_ms, 345_600_789);
        assert_eq!(d.time_of_week_s, 345_600.789);
        assert_eq!(d.gdop, 1.01);
        assert_eq!(d.pdop, 2.02);
        assert_eq!(d.tdop, 3.03);
        assert_eq!(d.vdop, 4.04);
        assert_eq!(d.hdop, 5.05);
        assert_eq!(d.ndop, 6.06);
        assert_eq!(d.edop, 7.07);
    }

    #[test]
    fn nav_dop_largest_values() {
        let mut w = PayloadWriter::new();
        w.put_u4(u32::MAX);
        for _ in 0..7 {
            w.put_u2(u16::MAX);
        }
        let frame = Frame::new(0x01, 0x04, w.finish()).unwrap();
        let d = frame.decode::<NavDop>().unwrap().unwrap();
        assert_eq!(d.itow_ms, u32::MAX);
        assert_eq!(d.time_of_week_s, 4_294_967.295);
        assert_eq!(d.gdop, 655.35);
        assert_eq!(d.edop, 655.35);
    }

    #[test]
    fn wrong_length_is_an_error() {
        // The documented lengths are 92, 36 and 18; one byte less and one more fail.
        let cases: [(u8, usize); 3] = [(0x07, 92), (0x14, 36), (0x04, 18)];
        for (id, len) in cases {
            for bad in [len - 1, len + 1] {
                let frame = Frame::new(0x01, id, vec![0; bad]).unwrap();
                let failed = match id {
                    0x07 => matches!(
                        frame.decode::<NavPvt>(),
                        Some(Err(Error::Ubx { class: 0x01, id: got, reason: "wrong payload size" }))
                            if got == id
                    ),
                    0x14 => matches!(
                        frame.decode::<NavHpPosLlh>(),
                        Some(Err(Error::Ubx { class: 0x01, id: got, reason: "wrong payload size" }))
                            if got == id
                    ),
                    _ => matches!(
                        frame.decode::<NavDop>(),
                        Some(Err(Error::Ubx { class: 0x01, id: got, reason: "wrong payload size" }))
                            if got == id
                    ),
                };
                assert!(failed, "id {id:#04x} length {bad}");
            }
        }
    }

    #[test]
    fn no_payload_panics() {
        for len in 0..=120 {
            for fill in [0x00u8, 0x55, 0xff] {
                let payload = vec![fill; len];
                let _ = NavPvt::from_payload(&payload);
                let _ = NavHpPosLlh::from_payload(&payload);
                let _ = NavDop::from_payload(&payload);
            }
        }
        // All bits set: every flag, the largest codes, the smallest signed values.
        let all = NavPvt::from_payload(&[0xff; 92]).unwrap();
        assert_eq!(all.fix_type, FixType::Other(255));
        assert_eq!(all.position, None);
    }

    #[test]
    fn other_ids_are_not_decoded() {
        let frame = Frame::new(0x01, 0x04, vec![0; 18]).unwrap();
        assert!(frame.decode::<NavPvt>().is_none());
        assert!(frame.decode::<NavHpPosLlh>().is_none());
        assert!(frame.decode::<NavDop>().is_some());
    }
}
