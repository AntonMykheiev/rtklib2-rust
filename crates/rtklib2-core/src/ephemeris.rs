// Derived from RTKLIB-EX (commit 62d4677), Copyright (c) 2007-2020, T. Takasu. BSD 2-Clause license, see LICENSE.

//! Broadcast ephemerides, the navigation data container and satellite states.
//!
//! [`Ephemeris`] serves the systems with a Kepler orbit: GPS, Galileo, BeiDou, QZSS and
//! NavIC. [`GlonassEphemeris`] serves GLONASS, whose orbit is found by numerical
//! integration. The container keeps the C rules for sorting, choosing a record
//! (`cmpeph`, `seleph`, `cmpgeph`, `selgeph`) and for the group delay and the channel
//! of a satellite (`gettgd`, `sat2freq`). It removes duplicates by one key rule for each
//! kind of record (known difference D11, see [`Navigation::new`] and
//! [`Navigation::insert_glonass`]). For SBAS the functions give `None`.

mod glonass;

pub use glonass::GlonassEphemeris;

use crate::atmos::Klobuchar;
use crate::consts::{CLIGHT, OMGE};
use crate::math;
use crate::sat::{Satellite, System};
use crate::time::Time;
use alloc::collections::BTreeSet;
use alloc::vec::Vec;
use core::cmp::Ordering;

/// Gravitational constant of GPS (m^3/s^2). C: `MU_GPS`, `src/ephemeris.c:81`. It is
/// also used for QZSS and NavIC (the default branch of `eph2pos`, `src/ephemeris.c:241`).
const MU_GPS: f64 = 3.9860050E14;

/// Gravitational constant of Galileo (m^3/s^2). C: `MU_GAL`, `src/ephemeris.c:83`.
const MU_GAL: f64 = 3.986004418E14;

/// Gravitational constant of BeiDou (m^3/s^2). C: `MU_CMP`, `src/ephemeris.c:84`.
const MU_CMP: f64 = 3.986004418E14;

/// Earth angular velocity of Galileo (rad/s). C: `OMGE_GAL`, `src/ephemeris.c:88`.
const OMGE_GAL: f64 = 7.2921151467E-5;

/// Earth angular velocity of BeiDou (rad/s). C: `OMGE_CMP`, `src/ephemeris.c:89`.
const OMGE_CMP: f64 = 7.292115E-5;

/// Sine of the angle -5 degrees. C: `SIN_5`, `src/ephemeris.c:91`.
const SIN_5: f64 = -0.0871557427476582;

/// Cosine of the angle -5 degrees. C: `COS_5`, `src/ephemeris.c:92`.
const COS_5: f64 = 0.9961946980917456;

/// Largest PRN of a BeiDou GEO satellite at the low end. C: `prn<=5`,
/// `src/ephemeris.c:265`.
const BEIDOU_GEO_LAST_LOW_PRN: u8 = 5;

/// Smallest PRN of a BeiDou GEO satellite at the high end. C: `prn>=59`,
/// `src/ephemeris.c:265`.
const BEIDOU_GEO_FIRST_HIGH_PRN: u8 = 59;

/// Step of the difference that gives the satellite velocity and the clock drift (s).
/// C: `tt=1E-3`, `src/ephemeris.c:554`.
const VELOCITY_STEP: f64 = 1E-3;

/// Standard deviation of the Galileo SISA when no accurate prediction is available
/// (m). C: `STD_GAL_NAPA`, `src/ephemeris.c:104`.
const STD_GAL_NAPA: f64 = 500.0;

/// Largest index of the first SISA range (0 to 49). C: `ura<= 49`,
/// `src/ephemeris.c:121`.
const SISA_LAST_INDEX_1: u8 = 49;

/// Largest index of the second SISA range (50 to 74). C: `ura<= 74`,
/// `src/ephemeris.c:122`.
const SISA_LAST_INDEX_2: u8 = 74;

/// Largest index of the third SISA range (75 to 99). C: `ura<= 99`,
/// `src/ephemeris.c:123`.
const SISA_LAST_INDEX_3: u8 = 99;

/// Largest index of the fourth SISA range (100 to 125). C: `ura<=125`,
/// `src/ephemeris.c:124`.
const SISA_LAST_INDEX_4: u8 = 125;

/// Step (m) of the first SISA range. C: `sisa*0.01`, `src/rinex.c:219`.
const SISA_STEP_1: f64 = 0.01;

/// Start (m) and step (m) of the second SISA range. C: `0.5+(sisa- 50)*0.02`,
/// `src/rinex.c:220`.
const SISA_START_2: f64 = 0.5;
const SISA_STEP_2: f64 = 0.02;

/// Start (m) and step (m) of the third SISA range. C: `1.0+(sisa- 75)*0.04`,
/// `src/rinex.c:221`.
const SISA_START_3: f64 = 1.0;
const SISA_STEP_3: f64 = 0.04;

/// Start (m) and step (m) of the fourth SISA range. C: `2.0+(sisa-100)*0.16`,
/// `src/rinex.c:222`.
const SISA_START_4: f64 = 2.0;
const SISA_STEP_4: f64 = 0.16;

/// Largest SISA value (m) of the first, second and third range of `sisa_index`. C:
/// `value<=0.49`, `value<=0.98`, `value<=1.96`, `src/rinex.c:237-239`.
const SISA_LIMIT_1: f64 = 0.49;
const SISA_LIMIT_2: f64 = 0.98;
const SISA_LIMIT_3: f64 = 1.96;

/// Largest SISA value (m) that has an index; a larger value gives the unknown index.
/// C: `value>6.0`, `src/rinex.c:236`.
const SISA_MAX_VALUE: f64 = 6.0;

/// Value of the SISA index that means unknown or "no accurate prediction available".
/// C: `return 255`, `src/rinex.c:236`.
const SISA_UNKNOWN: u8 = 255;

/// Fraction at which the rounding of `sisa_index` goes up (half away from zero). C:
/// `round`, `src/rinex.c:237-240`.
const ROUND_HALF: f64 = 0.5;

/// Bits of the Galileo data source (`code`) that mark the F/NAV set of a record. C:
/// `((1 << 8) | (1 << 1))`, `src/rtkcmn.c:2965`.
const GALILEO_FNAV_BITS: i32 = (1 << 8) | (1 << 1);

/// Largest time difference between `toe` and the time for a QZSS ephemeris (s). C:
/// `MAXDTOE_QZS`, `src/rtklib.h:263`.
const MAXDTOE_QZS: f64 = 7200.0;

/// Largest time difference between `toe` and the time for a Galileo ephemeris (s). C:
/// `MAXDTOE_GAL`, `src/rtklib.h:264`.
const MAXDTOE_GAL: f64 = 14400.0;

/// Largest time difference between `toe` and the time for a BeiDou ephemeris (s). C:
/// `MAXDTOE_CMP`, `src/rtklib.h:265`.
const MAXDTOE_CMP: f64 = 21600.0;

/// Largest time difference between `toe` and the time for a NavIC ephemeris (s). C:
/// `MAXDTOE_IRN`, `src/rtklib.h:267`.
const MAXDTOE_IRN: f64 = 7200.0;

/// Largest time difference between `toe` and the time for a GLONASS ephemeris (s). C:
/// `MAXDTOE_GLO`, `src/rtklib.h:266`. `selgeph` adds no margin (`src/ephemeris.c:475`).
const MAXDTOE_GLO: f64 = 1800.0;

/// Largest `|taun|` of a GLONASS record that gives a clock; a record with a larger value
/// gives no state. C: `fabs(geph->taun) > 1`, `src/ephemeris.c:536`.
const MAX_GLONASS_TAUN: f64 = 1.0;

/// The part of the limit that `seleph` adds for every system but Galileo (s). C:
/// `MAXDTOE+1.0`, `src/ephemeris.c:442`.
const MAXDTOE_MARGIN: f64 = 1.0;

/// Relative tolerance of the Kepler iteration. C: `RTOL_KEPLER`, `src/ephemeris.c:96`.
const RTOL_KEPLER: f64 = 1E-13;

/// Largest number of Kepler iterations. C: `MAX_ITER_KEPLER`, `src/ephemeris.c:106`.
/// C only writes a trace line when the limit is reached and goes on with the last
/// value; so does this code.
const MAX_ITER_KEPLER: usize = 30;

/// Number of iterations of the clock polynomial. C: `for (i=0;i<2;i++)`,
/// `src/ephemeris.c:201`.
const CLOCK_ITERATIONS: usize = 2;

/// Largest time difference between `toe` and the time for a GPS ephemeris (s). C:
/// `MAXDTOE`, `src/rtklib.h:262`.
const MAXDTOE: f64 = 7200.0;

/// URA values (m) of the GPS URA index 0 to 14 (IS-GPS-200 20.3.3.3.1.1). C: `ura_eph`
/// (`src/rinex.c:141`) and `ura_value` (`src/ephemeris.c:116`); both tables hold the
/// same 15 values.
const URA_VALUES: [f64; 15] = [
    2.4, 3.4, 4.85, 6.85, 9.65, 13.65, 24.0, 48.0, 96.0, 192.0, 384.0, 768.0, 1536.0, 3072.0,
    6144.0,
];

/// Value of the URA index for an unknown or too large URA: the number of table values.
/// C: the loop end `i<15` of `uraindex`, `src/rinex.c:212`.
const URA_UNKNOWN: u8 = 15;

/// URA value (m) that is used for a URA index above 14. C: `SQR(6144.0)`,
/// `src/ephemeris.c:128`.
const URA_MAX_VALUE: f64 = 6144.0;

/// Group delay of a satellite as the broadcast message gives it (s).
///
/// For the Kepler systems C keeps these values in the array `tgd[]` of `eph_t`, and the
/// meaning of each slot depends on the system (`decode_eph`, `src/rinex.c:1197`). GLONASS
/// has its own field `dtaun` in `geph_t` (`decode_geph`, `src/rinex.c:1354`). This type
/// names the values by their meaning. A variant is chosen by the system of the record.
///
/// More variants can be added, so a `match` on this type needs a wildcard arm.
#[non_exhaustive]
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum GroupDelay {
    /// TGD (s) of GPS, QZSS and NavIC. C: `tgd[0]`.
    Tgd(f64),
    /// Galileo broadcast group delays (s).
    Galileo {
        /// BGD E5a/E1. C: `tgd[0]`.
        e1_e5a: f64,
        /// BGD E5b/E1. C: `tgd[1]`.
        e1_e5b: f64,
    },
    /// BeiDou broadcast group delays (s).
    BeiDou {
        /// TGD1 B1/B3. C: `tgd[0]`.
        tgd1: f64,
        /// TGD2 B2/B3. C: `tgd[1]`.
        tgd2: f64,
    },
    /// GLONASS group delay.
    Glonass {
        /// The value `dtaun` of the record (s): the time difference between the L2 and
        /// the L1 signal. C takes the negative of `dtaun` times the speed of light as
        /// the group delay (`gettgd`, `src/pntpos.c:86`). `None` when the record has no
        /// value (a file before RINEX 3.05); C then uses 0.
        dtaun: Option<f64>,
    },
}

/// A broadcast ephemeris record with a Kepler orbit: GPS, Galileo, BeiDou, QZSS or NavIC.
///
/// This is the C type `eph_t` (`src/rtklib.h`), limited to the fields of these
/// systems. `a` is the semi-major axis (m, the square of the broadcast square root of
/// `a`). All fields of the type `Time` are GPS time, also for BeiDou: the decoder
/// converts the BeiDou times (BDT, 14 s behind GPS time) when it fills the record, as
/// C `decode_eph` does (`src/rinex.c:1272-1280`).
///
/// A field has the meaning that C `decode_eph` gives it (`src/rinex.c:1197-1305`) for
/// the system of the satellite.
#[derive(Clone, Debug, PartialEq)]
pub struct Ephemeris {
    /// Satellite. A record of GLONASS or SBAS gives no results.
    pub satellite: Satellite,
    /// Issue of data of the ephemeris. GPS and QZSS: IODE. Galileo: IODnav. BeiDou:
    /// AODE. NavIC: IODEC.
    pub iode: i32,
    /// Issue of data of the clock. GPS and QZSS: IODC. BeiDou: AODC. Galileo and NavIC:
    /// not used (0).
    pub iodc: i32,
    /// Accuracy index. GPS, QZSS, BeiDou and NavIC: the URA index, 0 to 14 (15:
    /// unknown), see [`ura_index`]. Galileo: the SISA index, 0 to 125 (255: unknown or
    /// no accurate prediction), see [`sisa_index`].
    pub sva: u8,
    /// Satellite health of the navigation message; 0 is healthy. The bits depend on the
    /// system; the value is the one of the message.
    pub svh: u32,
    /// Week number of `toe` and `ttr`. GPS, QZSS, Galileo and NavIC: the GPS week.
    /// BeiDou: the BeiDou week.
    pub week: i32,
    /// GPS and QZSS: codes on the L2 channel. Galileo: the data sources (bit 0: I/NAV
    /// E1-B, bit 1: F/NAV E5a-I, bit 2: I/NAV E5b-I, bit 8: the clock is for E5a/E1,
    /// bit 9: the clock is for E5b/E1). Other systems: not used.
    pub code: i32,
    /// L2 P data flag (GPS and QZSS).
    pub flag: i32,
    /// Time of ephemeris (GPS time).
    pub toe: Time,
    /// Time of clock (GPS time).
    pub toc: Time,
    /// Transmission time of the message (GPS time).
    pub ttr: Time,
    /// Semi-major axis (m).
    pub a: f64,
    /// Eccentricity.
    pub e: f64,
    /// Inclination at `toe` (rad).
    pub i0: f64,
    /// Longitude of the ascending node at the weekly epoch (rad).
    pub omg0: f64,
    /// Argument of perigee (rad).
    pub omg: f64,
    /// Mean anomaly at `toe` (rad).
    pub m0: f64,
    /// Mean motion difference (rad/s).
    pub deln: f64,
    /// Rate of right ascension (rad/s).
    pub omgd: f64,
    /// Rate of inclination (rad/s).
    pub idot: f64,
    /// Cosine correction to the orbit radius (m).
    pub crc: f64,
    /// Sine correction to the orbit radius (m).
    pub crs: f64,
    /// Cosine correction to the argument of latitude (rad).
    pub cuc: f64,
    /// Sine correction to the argument of latitude (rad).
    pub cus: f64,
    /// Cosine correction to the inclination (rad).
    pub cic: f64,
    /// Sine correction to the inclination (rad).
    pub cis: f64,
    /// Time of ephemeris in the week of the system (s). For BeiDou this is the time of
    /// week in BDT, as the message has it.
    pub toes: f64,
    /// Fit interval (h).
    pub fit: f64,
    /// Clock bias (s).
    pub f0: f64,
    /// Clock drift (s/s).
    pub f1: f64,
    /// Clock drift rate (s/s^2).
    pub f2: f64,
    /// Group delay of the satellite. See [`GroupDelay`].
    pub group_delay: GroupDelay,
}

/// Satellite position and clock from one ephemeris record at one time.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SatPosition {
    /// Satellite position in ECEF (m).
    pub position: [f64; 3],
    /// Satellite clock bias without the group delay (s). A Kepler record includes the
    /// relativity correction; a GLONASS record has none (C `geph2pos`,
    /// `src/ephemeris.c:369`).
    pub clock_bias: f64,
    /// Variance of the position and clock error (m^2).
    pub variance: f64,
}

/// The gravitational constant and the earth angular velocity that C `eph2pos` uses for
/// the system of the record (`src/ephemeris.c:238-242`), or `None` for a system that
/// has no Kepler record.
fn kepler_constants(system: System) -> Option<(f64, f64)> {
    match system {
        System::Galileo => Some((MU_GAL, OMGE_GAL)),
        System::BeiDou => Some((MU_CMP, OMGE_CMP)),
        // C: the default branch gives the GPS values to GPS, QZSS and NavIC.
        System::Gps | System::Qzss | System::Navic => Some((MU_GPS, OMGE)),
        _ => None,
    }
}

impl Ephemeris {
    /// Satellite clock bias (s) at `time`, without the relativity correction and
    /// without the group delay. `time` is the time by the satellite clock (GPS time).
    ///
    /// C: `eph2clk`, `src/ephemeris.c:191`. The order of the operations is the one of
    /// C. The function uses the same formula for a record of any system, as C
    /// `eph2clk` does (it has no test of the system, `src/ephemeris.c:191-207`).
    /// A value that is not finite in `time` or in the clock terms gives a result
    /// that is not finite; the function does not panic.
    pub fn clock_bias(&self, time: Time) -> f64 {
        let ts = time - self.toc;
        let mut t = ts;
        for _ in 0..CLOCK_ITERATIONS {
            t = ts - (self.f0 + self.f1 * t + self.f2 * t * t);
        }
        self.f0 + self.f1 * t + self.f2 * t * t
    }

    /// Satellite position, clock bias and variance at `time` (GPS time).
    ///
    /// C: `eph2pos`, `src/ephemeris.c:222`. The order of the floating-point
    /// operations is the one of C. The constants depend on the system: Galileo
    /// (`MU_GAL`, `OMGE_GAL`), BeiDou (`MU_CMP`, `OMGE_CMP`), and GPS, QZSS and NavIC
    /// (`MU_GPS`, `OMGE`, the default branch of C). A BeiDou GEO satellite (PRN 5 or
    /// less, or 59 or more) uses its own rotation (`src/ephemeris.c:264-275`).
    /// The clock bias includes the relativity correction and no group delay. The
    /// variance is [`sisa_variance`] of `sva` for Galileo and [`ura_variance`] of
    /// `sva` for the other systems.
    ///
    /// Gives `None` when `a <= 0` (C writes zeros to the outputs, `src/ephemeris.c:232`)
    /// and for a record of GLONASS or SBAS (these have no Kepler orbit). When `a` is
    /// NaN, C goes on and so does this function: the result then holds NaN. When the
    /// Kepler iteration does not converge in `MAX_ITER_KEPLER` (30) steps, the function
    /// goes on with the last value, as C does (`src/ephemeris.c:245-250`). A NaN or
    /// infinite input gives a result with NaN or infinite values; the function never
    /// panics and always ends.
    pub fn position(&self, time: Time) -> Option<SatPosition> {
        let system = self.satellite.system();
        let (mu, omge) = kepler_constants(system)?;
        if self.a <= 0.0 {
            return None;
        }
        let tk = time - self.toe;
        let m = self.m0 + (math::sqrt(mu / (self.a * self.a * self.a)) + self.deln) * tk;

        let mut ea = m;
        let mut ek = 0.0;
        let mut n = 0;
        while (ea - ek).abs() > RTOL_KEPLER && n < MAX_ITER_KEPLER {
            ek = ea;
            ea -= (ea - self.e * math::sin(ea) - m) / (1.0 - self.e * math::cos(ea));
            n += 1;
        }
        let sin_e = math::sin(ea);
        let cos_e = math::cos(ea);

        let mut u =
            math::atan2(math::sqrt(1.0 - self.e * self.e) * sin_e, cos_e - self.e) + self.omg;
        let mut r = self.a * (1.0 - self.e * cos_e);
        let mut i = self.i0 + self.idot * tk;
        let sin2u = math::sin(2.0 * u);
        let cos2u = math::cos(2.0 * u);
        u += self.cus * sin2u + self.cuc * cos2u;
        r += self.crs * sin2u + self.crc * cos2u;
        i += self.cis * sin2u + self.cic * cos2u;
        let x = r * math::cos(u);
        let y = r * math::sin(u);
        let cosi = math::cos(i);

        let prn = self.satellite.prn();
        let position = if system == System::BeiDou
            && (prn <= BEIDOU_GEO_LAST_LOW_PRN || prn >= BEIDOU_GEO_FIRST_HIGH_PRN)
        {
            // BeiDou GEO satellite: the orbit is in a frame that is turned by -5 degrees
            let o = self.omg0 + self.omgd * tk - omge * self.toes;
            let sin_o = math::sin(o);
            let cos_o = math::cos(o);
            let xg = x * cos_o - y * cosi * sin_o;
            let yg = x * sin_o + y * cosi * cos_o;
            let zg = y * math::sin(i);
            let sino = math::sin(omge * tk);
            let coso = math::cos(omge * tk);
            [
                xg * coso + yg * sino * COS_5 + zg * sino * SIN_5,
                -xg * sino + yg * coso * COS_5 + zg * coso * SIN_5,
                -yg * SIN_5 + zg * COS_5,
            ]
        } else {
            let o = self.omg0 + (self.omgd - omge) * tk - omge * self.toes;
            let sin_o = math::sin(o);
            let cos_o = math::cos(o);
            [
                x * cos_o - y * cosi * sin_o,
                x * sin_o + y * cosi * cos_o,
                y * math::sin(i),
            ]
        };

        let tk = time - self.toc;
        let mut clock_bias = self.f0 + self.f1 * tk + self.f2 * tk * tk;
        // relativity correction
        clock_bias -= 2.0 * math::sqrt(mu * self.a) * self.e * sin_e / (CLIGHT * CLIGHT);

        let variance = if system == System::Galileo {
            sisa_variance(self.sva)
        } else {
            ura_variance(self.sva)
        };
        Some(SatPosition {
            position,
            clock_bias,
            variance,
        })
    }
}

/// Converts a URA value (m) to the URA index: the first index of the table whose
/// value is not below `ura`, and 15 when there is none (also for NaN).
///
/// C: `uraindex`, `src/rinex.c:209`, with the table `ura_eph` (`src/rinex.c:141`).
/// The table `[2.4, 3.4, 4.85, 6.85, 9.65, 13.65, 24, 48, 96, 192, 384, 768, 1536,
/// 3072, 6144]` is owned here.
pub fn ura_index(ura: f64) -> u8 {
    URA_VALUES
        .iter()
        .position(|&value| value >= ura)
        .and_then(|index| u8::try_from(index).ok())
        .unwrap_or(URA_UNKNOWN)
}

/// Variance (m^2) of the URA index `sva` of GPS, QZSS, BeiDou and NavIC: the square of
/// the table value for 0 to 14 and the square of 6144 for a larger index.
///
/// C: `var_uraeph`, `src/ephemeris.c:114`, for every system but Galileo
/// (`src/ephemeris.c:127-128`).
pub fn ura_variance(sva: u8) -> f64 {
    let value = URA_VALUES
        .get(usize::from(sva))
        .copied()
        .unwrap_or(URA_MAX_VALUE);
    value * value
}

/// Rounds half away from zero, as the C function `round` does. The difference
/// `a - floor(a)` is exact for the values of this module.
fn round_half_away(x: f64) -> f64 {
    let a = x.abs();
    let whole = math::floor(a);
    let rounded = if a - whole >= ROUND_HALF {
        whole + 1.0
    } else {
        whole
    };
    if x < 0.0 { -rounded } else { rounded }
}

/// Converts a Galileo SISA value (m) to the SISA index: 255 (unknown or no accurate
/// prediction) for a value below 0 or above 6.0 and for NaN, else the index of the range
/// that holds the value, rounded to the nearest index.
///
/// C: `sisa_index`, `src/rinex.c:226-241`. A NaN gives 255 here; C casts the rounded NaN
/// to `int`, which is not defined.
pub fn sisa_index(sisa: f64) -> u8 {
    // The range test is false for NaN, so NaN gives the unknown index.
    if !(0.0..=SISA_MAX_VALUE).contains(&sisa) {
        return SISA_UNKNOWN;
    }
    let index = if sisa <= SISA_LIMIT_1 {
        round_half_away(sisa / SISA_STEP_1)
    } else if sisa <= SISA_LIMIT_2 {
        round_half_away((sisa - SISA_START_2) / SISA_STEP_2) + f64::from(SISA_LAST_INDEX_1 + 1)
    } else if sisa <= SISA_LIMIT_3 {
        round_half_away((sisa - SISA_START_3) / SISA_STEP_3) + f64::from(SISA_LAST_INDEX_2 + 1)
    } else {
        round_half_away((sisa - SISA_START_4) / SISA_STEP_4) + f64::from(SISA_LAST_INDEX_3 + 1)
    };
    // The index is at most 125 (6.0 gives 125), so the conversion keeps the value.
    index as u8
}

/// Variance (m^2) of the Galileo SISA index: the square of the SISA value of the index
/// for 0 to 125 and the square of 500 m (no accurate prediction) for a larger index.
///
/// C: `var_uraeph`, `src/ephemeris.c:114`, for a Galileo satellite.
pub fn sisa_variance(index: u8) -> f64 {
    let step = |first: u8, start: f64, size: f64| start + f64::from(index - first) * size;
    let value = if index <= SISA_LAST_INDEX_1 {
        f64::from(index) * SISA_STEP_1
    } else if index <= SISA_LAST_INDEX_2 {
        step(SISA_LAST_INDEX_1 + 1, SISA_START_2, SISA_STEP_2)
    } else if index <= SISA_LAST_INDEX_3 {
        step(SISA_LAST_INDEX_2 + 1, SISA_START_3, SISA_STEP_3)
    } else if index <= SISA_LAST_INDEX_4 {
        step(SISA_LAST_INDEX_3 + 1, SISA_START_4, SISA_STEP_4)
    } else {
        STD_GAL_NAPA
    };
    value * value
}

/// Navigation data: the broadcast ephemeris records and the ionosphere parameters.
///
/// [`Navigation::new`] sorts the records and removes duplicates (see there for the
/// known difference D11 from C `uniqeph`); [`Navigation::insert`] and
/// [`Navigation::merge`] add records with the same rules.
/// [`Navigation::select`] chooses the record for a satellite and a time as C
/// `seleph` does, and [`Navigation::satellite_state`] gives the satellite position
/// and clock at the signal transmission time as C `satposs` does.
///
/// GLONASS records are a second list, [`GlonassEphemeris`], with the same kind of rules
/// (C `cmpgeph`, `uniqgeph`, `selgeph`): [`Navigation::insert_glonass`],
/// [`Navigation::glonass_ephemerides`], [`Navigation::select_glonass`] and
/// [`Navigation::glonass_channel`].
///
/// The example builds the record of GPS satellite 3 from the navigation file
/// `testdata/rinex/07590920.05n` (lines 21 to 28) and gets the satellite state for
/// the epoch 2005/04/02 00:00:00 with a pseudorange of 24767686.375 m. The expected
/// values are the line `4 satposs: 3,...` of `testdata/reference/spp_gps_0759_trace.txt`.
///
/// ```
/// use rtklib2_core::ephemeris::{Ephemeris, GroupDelay, Navigation};
/// use rtklib2_core::sat::{Satellite, System};
/// use rtklib2_core::time::Time;
///
/// let toc = Time::from_calendar([2005.0, 4.0, 2.0, 0.0, 0.0, 0.0])?;
/// let sqrt_a = 5.153730749130E+03;
/// let eph = Ephemeris {
///     satellite: Satellite::new(System::Gps, 3)?,
///     iode: 83,
///     iodc: 595,
///     sva: 0,
///     svh: 0,
///     week: 1316,
///     code: 1,
///     flag: 0,
///     toe: Time::from_gps_week(1316, 5.184000000000E+05)?.adjust_week(toc),
///     toc,
///     ttr: Time::from_gps_week(1316, 5.112180000000E+05)?.adjust_week(toc),
///     a: sqrt_a * sqrt_a,
///     e: 6.735791102980E-03,
///     i0: 9.274337998890E-01,
///     omg0: 5.354931929380E-01,
///     omg: 6.038989687590E-01,
///     m0: 2.471116819930E+00,
///     deln: 5.376652456590E-09,
///     omgd: -8.278916219240E-09,
///     idot: -1.525063547670E-10,
///     crc: 2.158750000000E+02,
///     crs: 1.968750000000E+01,
///     cuc: 1.018866896630E-06,
///     cus: 7.564201951030E-06,
///     cic: -1.005828380580E-07,
///     cis: -6.519258022310E-08,
///     toes: 5.184000000000E+05,
///     fit: 0.0,
///     f0: 9.673088788990E-05,
///     f1: 3.069544618480E-12,
///     f2: 0.0,
///     group_delay: GroupDelay::Tgd(-4.190951585770E-09),
/// };
/// let nav = Navigation::new(vec![eph], None);
///
/// let epoch = Time::from_calendar([2005.0, 4.0, 2.0, 0.0, 0.0, 0.0])?;
/// let state = nav
///     .satellite_state(Satellite::new(System::Gps, 3)?, epoch, 24767686.375)
///     .expect("an ephemeris for G03");
/// // trace line 4: rs=-24595184.341 -10320589.582 1244218.674
/// assert!((state.position[0] - -24595184.341).abs() < 1e-3);
/// assert!((state.position[1] - -10320589.582).abs() < 1e-3);
/// assert!((state.position[2] - 1244218.674).abs() < 1e-3);
/// // trace line 4: dts=96721.355 (ns), var=5.760
/// assert!((state.clock_bias * 1e9 - 96721.355).abs() < 1e-3);
/// assert!((state.variance - 5.76).abs() < 1e-3);
/// # Ok::<(), rtklib2_core::Error>(())
/// ```
#[derive(Clone, Debug, PartialEq)]
pub struct Navigation {
    ephemerides: Vec<Ephemeris>,
    glonass: Vec<GlonassEphemeris>,
    klobuchar: Option<Klobuchar>,
}

/// Satellite state at the signal transmission time, from [`Navigation::satellite_state`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SatState {
    /// Signal transmission time by the satellite clock corrected for the clock bias
    /// (GPS time).
    pub transmit_time: Time,
    /// Satellite position in ECEF at the transmission time (m).
    pub position: [f64; 3],
    /// Satellite velocity in ECEF (m/s). It is the difference of the positions at the
    /// transmission time and 1 ms later, divided by 1 ms, as in C `ephpos`
    /// (`src/ephemeris.c:587-588`).
    pub velocity: [f64; 3],
    /// Satellite clock bias without the group delay (s). A Kepler record includes the
    /// relativity correction; a GLONASS record has none (C `geph2pos`,
    /// `src/ephemeris.c:369`).
    pub clock_bias: f64,
    /// Satellite clock drift (s/s). It is the difference of the clock biases at the
    /// transmission time and 1 ms later, divided by 1 ms, as in C `ephpos`
    /// (`src/ephemeris.c:589`).
    pub clock_drift: f64,
    /// Variance of the position and clock error (m^2).
    pub variance: f64,
    /// Satellite health of the selected record; 0 is healthy.
    pub health: u32,
    /// Group delay of the first record of the satellite in the order of the store
    /// (the earliest `ttr`; for GLONASS the earliest `tof`), as C `gettgd` takes it
    /// (`src/pntpos.c:78-94`). It is not the group delay of the record that
    /// [`Navigation::select`] (for GLONASS [`Navigation::select_glonass`]) chose for the
    /// time.
    ///
    /// For a store that grows during a live session (see [`Navigation::insert`]) it is
    /// the earliest record that the store holds at the time of the call.
    ///
    /// For a GLONASS satellite it is [`GroupDelay::Glonass`] with the `dtaun` of the first
    /// GLONASS record of the satellite (see [`Navigation::insert_glonass`]), as C `gettgd`
    /// does (`src/pntpos.c:82-86`).
    pub group_delay: GroupDelay,
}

/// Order of two records as C `cmpeph` (`src/rtkcmn.c:2958`): whole seconds of `ttr`,
/// then of `toe`, then the satellite, then for Galileo the set of the data source.
fn compare_ephemeris(a: &Ephemeris, b: &Ephemeris) -> Ordering {
    a.ttr
        .secs()
        .cmp(&b.ttr.secs())
        .then_with(|| a.toe.secs().cmp(&b.toe.secs()))
        .then_with(|| a.satellite.cmp(&b.satellite))
        .then_with(|| galileo_set(a).cmp(&galileo_set(b)))
}

/// The set of a Galileo record: 1 for F/NAV (bit 1 or bit 8 of `code`), else 0. Every
/// record of another system gives 0. C: `src/rtkcmn.c:2965` and `2989-2990`.
fn galileo_set(eph: &Ephemeris) -> u8 {
    u8::from(eph.satellite.system() == System::Galileo && eph.code & GALILEO_FNAV_BITS != 0)
}

/// The key that makes two records duplicates (known difference D11): the satellite, the
/// whole seconds of `toe`, `iode` and the Galileo set.
fn duplicate_key(eph: &Ephemeris) -> (Satellite, i64, i32, u8) {
    (eph.satellite, eph.toe.secs(), eph.iode, galileo_set(eph))
}

/// Order of two GLONASS records as C `cmpgeph` (`src/rtkcmn.c:3008-3013`): whole seconds
/// of `tof`, then of `toe`, then the satellite.
fn compare_glonass(a: &GlonassEphemeris, b: &GlonassEphemeris) -> Ordering {
    a.tof
        .secs()
        .cmp(&b.tof.secs())
        .then_with(|| a.toe.secs().cmp(&b.toe.secs()))
        .then_with(|| a.satellite.cmp(&b.satellite))
}

/// The key that makes two GLONASS records duplicates (known difference D11): the
/// satellite, the whole seconds of `toe` and `svh`. C: `src/rtkcmn.c:3027-3029`.
fn glonass_duplicate_key(eph: &GlonassEphemeris) -> (Satellite, i64, u32) {
    (eph.satellite, eph.toe.secs(), eph.svh)
}

/// Sorts `records` with `compare` (a stable sort) and removes every record whose `key`
/// a record before it has. Used for both kinds of records.
fn sort_unique<T, K: Ord>(
    records: &mut Vec<T>,
    compare: impl Fn(&T, &T) -> Ordering,
    key: impl Fn(&T) -> K,
) {
    records.sort_by(&compare);
    let mut seen = BTreeSet::new();
    records.retain(|record| seen.insert(key(record)));
}

/// Adds `record` to the sorted and unique list `records`: it goes after the records with
/// an equal sort key. When the list holds a record with the same `key`, the one that
/// sorts first stays, and for equal sort keys the one that was held.
fn insert_unique<T, K: PartialEq>(
    records: &mut Vec<T>,
    record: T,
    compare: impl Fn(&T, &T) -> Ordering,
    key: impl Fn(&T) -> K,
) {
    let record_key = key(&record);
    if let Some(index) = records.iter().position(|held| key(held) == record_key) {
        if compare(&records[index], &record) != Ordering::Greater {
            return;
        }
        records.remove(index);
    }
    let place = records.partition_point(|held| compare(held, &record) != Ordering::Greater);
    records.insert(place, record);
}

/// The satellite state from the position and clock at the transmission time and 1 ms
/// later: velocity and clock drift are the differences divided by 1 ms (C `ephpos`,
/// `src/ephemeris.c:587-589`).
fn difference_state(
    transmit_time: Time,
    state: SatPosition,
    later: SatPosition,
    health: u32,
    group_delay: GroupDelay,
) -> SatState {
    let mut velocity = [0.0; 3];
    for ((v, now), next) in velocity
        .iter_mut()
        .zip(&state.position)
        .zip(&later.position)
    {
        *v = (next - now) / VELOCITY_STEP;
    }
    SatState {
        transmit_time,
        position: state.position,
        velocity,
        clock_bias: state.clock_bias,
        clock_drift: (later.clock_bias - state.clock_bias) / VELOCITY_STEP,
        variance: state.variance,
        health,
        group_delay,
    }
}

impl Navigation {
    /// Makes the container from the records and the ionosphere parameters.
    ///
    /// C: `cmpeph` and `uniqeph`, `src/rtkcmn.c:2958-3006`. The records are sorted
    /// (stable sort) by the whole seconds of `ttr`, then of `toe`, then by satellite,
    /// then, for Galileo, by the set (a `code` with bit 1 or bit 8 set is the F/NAV set 1,
    /// else the I/NAV set 0). A record is a duplicate of another when both have the
    /// same satellite, the same whole seconds of `toe`, the same `iode` and, for
    /// Galileo, the same set. Of two duplicates the one that sorts first stays: the one
    /// with the earlier `ttr`.
    ///
    /// An empty list is allowed. The container made here holds no GLONASS record; they
    /// are added with [`Navigation::insert_glonass`].
    ///
    /// Known difference D11 from C. C `uniqeph` sorts all records of all satellites in
    /// one list and compares each record only with the last record that it kept
    /// (`src/rtkcmn.c:2980-2993`). Two duplicates with any record between them in the
    /// sorted list that C kept (a record of another satellite, or of the same satellite
    /// with another `toe`, `iode` or set) both stay in C. This code removes the later
    /// one. So the list does not depend on the order in which records are added with
    /// [`Navigation::insert`] and [`Navigation::merge`], with the exception named
    /// below. On the STR1 navigation file
    /// C keeps 3010 records and this code keeps 3002; the 8 more removed records are
    /// the later twins of Galileo I/NAV pairs, they have the same clock, orbit, SISA and
    /// health as the record that stays, and they do not change the satellite state.
    ///
    /// Known difference K9 from C. C `cmpeph` casts the difference of the seconds to
    /// `int` (`src/rtkcmn.c:2961-2962`), which wraps for a difference of
    /// 2^31 s or more (about 68 years); this code compares the seconds exactly. C `uniqeph`
    /// sorts with `qsort` (`src/rtkcmn.c:2978`), which is not stable; this sort is,
    /// so records with equal sort keys keep the order of the input. The Galileo set is
    /// part of the key (`src/rtkcmn.c:2964-2968`).
    ///
    /// Dependence on the order of the input: only records with equal sort keys. They keep
    /// the order in which they were given, and when two of them are duplicates the one
    /// given first stays. [`Navigation::insert`] and [`Navigation::merge`] follow the
    /// same order (the records of `self` come first).
    pub fn new(mut ephemerides: Vec<Ephemeris>, klobuchar: Option<Klobuchar>) -> Navigation {
        sort_unique(&mut ephemerides, compare_ephemeris, duplicate_key);
        Navigation {
            ephemerides,
            glonass: Vec::new(),
            klobuchar,
        }
    }

    /// Adds one record. It goes to its place in the order of [`Navigation::new`] (after
    /// the records with an equal sort key). When the store holds a duplicate of it (the
    /// rule of [`Navigation::new`], known difference D11), the record that sorts
    /// first stays and the other one is dropped; for two duplicates with equal sort keys
    /// the one that was added first stays.
    ///
    /// The list of a chain of `insert` calls is the list that [`Navigation::new`]
    /// makes from the same records in the same order; see there for the dependence on
    /// the order. The function is meant for a live decoder
    /// that adds a record when a message is complete. It needs time linear in the number
    /// of records.
    pub fn insert(&mut self, ephemeris: Ephemeris) {
        insert_unique(
            &mut self.ephemerides,
            ephemeris,
            compare_ephemeris,
            duplicate_key,
        );
    }

    /// Adds one GLONASS record. It goes to its place in the order of C `cmpgeph`
    /// (`src/rtkcmn.c:3008-3013`): whole seconds of `tof`, then of `toe`, then the
    /// satellite; the order is stable and the seconds are compared exactly (known
    /// difference K9, as in [`Navigation::new`]). A record goes after the records with an
    /// equal sort key.
    ///
    /// Known difference K9 from C. C `cmpgeph` casts the difference of the seconds of `tof`
    /// (and of `toe`) to `int` (`src/rtkcmn.c:3010-3011`), which wraps for a difference of
    /// 2^31 s or more, and C sorts with `qsort`, which is not stable
    /// (`src/rtkcmn.c:3024`). This code compares the seconds exactly and keeps the order of
    /// the input for equal sort keys.
    ///
    /// A record is a duplicate of a held record when both have the same satellite, the
    /// same whole seconds of `toe` and the same `svh`; of the two, the one that sorts
    /// first stays (the one with the earlier `tof`), and for equal sort keys the one that
    /// was added first. This is the rule D11 of [`Navigation::new`] with the key of C
    /// `uniqgeph`. C `uniqgeph` compares each record only with the last record that it
    /// kept (`src/rtkcmn.c:3026-3031`); two duplicates with any record between them that C
    /// kept both stay in C, and only the earlier one stays here. So the list does not
    /// depend on the order in which the records are added, with the exception of records
    /// that have equal sort keys: see [`Navigation::new`].
    ///
    /// [`Navigation::new`] takes no GLONASS records; a decoder adds them with this
    /// function, and [`Navigation::merge`] joins two containers with the same rule.
    pub fn insert_glonass(&mut self, ephemeris: GlonassEphemeris) {
        insert_unique(
            &mut self.glonass,
            ephemeris,
            compare_glonass,
            glonass_duplicate_key,
        );
    }

    /// Adds all records of `other` with the rules of [`Navigation::new`]: the result is
    /// the list that `new` makes from the records of `self` followed by those of `other`.
    /// The GLONASS records are joined the same way, with the rule of
    /// [`Navigation::insert_glonass`].
    /// The Klobuchar parameters of `other` replace those of `self` when `other` has
    /// some; otherwise `self` keeps its own.
    ///
    /// C reads the navigation files one after the other (`readobsnav`,
    /// `src/postpos.c:749-770`, calls `readrnxt`, `src/rinex.c:1782-1809`) and each
    /// header with ionosphere parameters overwrites `ion_gps` (`decode_navh`,
    /// `src/rinex.c:530-553`), so the last file that has them wins. C writes the four
    /// alpha values and the four beta values apart; this container holds one set of
    /// both, so a set of `other` replaces the whole set of `self`.
    pub fn merge(&mut self, other: Navigation) {
        let mut all = core::mem::take(&mut self.ephemerides);
        all.extend(other.ephemerides);
        sort_unique(&mut all, compare_ephemeris, duplicate_key);
        self.ephemerides = all;
        let mut all = core::mem::take(&mut self.glonass);
        all.extend(other.glonass);
        sort_unique(&mut all, compare_glonass, glonass_duplicate_key);
        self.glonass = all;
        if other.klobuchar.is_some() {
            self.klobuchar = other.klobuchar;
        }
    }

    /// The Kepler records after sorting and removal of duplicates.
    pub fn ephemerides(&self) -> &[Ephemeris] {
        &self.ephemerides
    }

    /// The GLONASS records after sorting and removal of duplicates.
    pub fn glonass_ephemerides(&self) -> &[GlonassEphemeris] {
        &self.glonass
    }

    /// The Klobuchar ionosphere parameters, when known.
    pub fn klobuchar(&self) -> Option<&Klobuchar> {
        self.klobuchar.as_ref()
    }

    /// Selects the ephemeris of `satellite` for `time`.
    ///
    /// C: `seleph` with `iode=-1`, `src/ephemeris.c:432`. A record is a candidate
    /// when `|toe - time|` is at most the limit of the system: GPS 7201 s, QZSS 7201 s,
    /// BeiDou 21601 s and NavIC 7201 s (the limit of the system plus 1 s), and Galileo 14400 s
    /// (`MAXDTOE_GAL`, no `+1.0`). A Galileo record is only a candidate when its `toe`
    /// is before `time` (C skips a record with `timediff(nav->eph[i].toe,time)>=0.0`,
    /// `src/ephemeris.c:458`).
    /// The candidate with the smallest difference wins; on a tie the later record of the
    /// sorted list wins. C `seleph` can choose between Galileo I/NAV and F/NAV records
    /// (`getseleph`); `rnx2rtkp` never sets this choice, and here it is fixed to "any
    /// record" (`0`). Gives `None` when there is no candidate, when `time` is NaN, and
    /// for GLONASS and SBAS ([`Navigation::select_glonass`] serves GLONASS).
    pub fn select(&self, satellite: Satellite, time: Time) -> Option<&Ephemeris> {
        let system = satellite.system();
        let tmax = match system {
            System::Gps => MAXDTOE + MAXDTOE_MARGIN,
            System::Galileo => MAXDTOE_GAL,
            System::Qzss => MAXDTOE_QZS + MAXDTOE_MARGIN,
            System::BeiDou => MAXDTOE_CMP + MAXDTOE_MARGIN,
            System::Navic => MAXDTOE_IRN + MAXDTOE_MARGIN,
            _ => return None,
        };
        // C: `tmin=tmax+1.0`, `src/ephemeris.c:449`
        let mut tmin = tmax + 1.0;
        let mut selected = None;
        for eph in &self.ephemerides {
            if eph.satellite != satellite {
                continue;
            }
            if system == System::Galileo && eph.toe - time >= 0.0 {
                continue;
            }
            let t = (eph.toe - time).abs();
            if t > tmax {
                continue;
            }
            if t <= tmin {
                selected = Some(eph);
                tmin = t;
            }
        }
        selected
    }

    /// Selects the GLONASS record of `satellite` for `time`.
    ///
    /// C: `selgeph` with `iode=-1`, `src/ephemeris.c:473-495`. A record is a candidate
    /// when `|toe - time|` is at most 1800 s (`MAXDTOE_GLO`, `src/rtklib.h:266`, no
    /// `+1.0`). The candidate with the smallest difference wins; on a tie the later
    /// record of the sorted list wins (`t<=tmin`, `src/ephemeris.c:486`). Gives `None` when
    /// there is no candidate, when `time` is NaN, and for a satellite that is not a
    /// GLONASS satellite.
    pub fn select_glonass(&self, satellite: Satellite, time: Time) -> Option<&GlonassEphemeris> {
        if satellite.system() != System::Glonass {
            return None;
        }
        // C: `tmin=tmax+1.0`, `src/ephemeris.c:475`
        let mut tmin = MAXDTOE_GLO + 1.0;
        let mut selected = None;
        for eph in &self.glonass {
            if eph.satellite != satellite {
                continue;
            }
            let t = (eph.toe - time).abs();
            if t > MAXDTOE_GLO {
                continue;
            }
            if t <= tmin {
                selected = Some(eph);
                tmin = t;
            }
        }
        selected
    }

    /// The frequency channel number of a GLONASS satellite: the channel of the first
    /// record of the satellite in the order of the store (the earliest `tof`), as C
    /// `sat2freq` takes it (`src/rtkcmn.c:772-779`). It is not the channel of the record
    /// that [`Navigation::select_glonass`] chooses for a time.
    ///
    /// Gives `None` for a satellite of another system, also when a record with that
    /// satellite was inserted (C tests the system, `src/rtkcmn.c:772`): it has no channel.
    /// Gives `None` for a GLONASS satellite that has no record. C then uses the channel of
    /// the header line `GLONASS SLOT / FRQ #` (`src/rtkcmn.c:780-782`); the container does
    /// not hold it.
    pub fn glonass_channel(&self, satellite: Satellite) -> Option<i32> {
        if satellite.system() != System::Glonass {
            return None;
        }
        self.glonass
            .iter()
            .find(|held| held.satellite == satellite)
            .map(|held| held.channel)
    }

    /// Satellite state at the signal transmission time for one observation.
    ///
    /// C: `satposs`, `src/ephemeris.c:781`, for one satellite and broadcast
    /// ephemeris, with `ephpos` (`src/ephemeris.c:548`). `time` is the observation time;
    /// it is also the time `teph` that selects the record. [`Navigation::satellite_state_at`]
    /// takes the time that selects the record apart. `pseudorange` is a
    /// pseudorange (m). The steps are
    /// those of C: the transmission time `t = time - pseudorange / CLIGHT`; the clock
    /// bias `dt` of [`Ephemeris::clock_bias`] at `t`; `t = t - dt`; then
    /// [`Ephemeris::position`] at `t` and 1 ms later, which give the velocity and the
    /// clock drift (this is the path of a Kepler record; GLONASS is below). One selection
    /// serves all steps; C selects several times with the same arguments and gets the same record.
    ///
    /// The group delay is the one of the first record of the satellite in the order of
    /// the store, as C `gettgd` takes it; see [`SatState::group_delay`].
    ///
    /// A GLONASS satellite uses [`Navigation::select_glonass`], the clock
    /// [`GlonassEphemeris::clock_bias`] for the transmission time and
    /// [`GlonassEphemeris::position`] for the position (C `ephclk` and `ephpos`,
    /// `src/ephemeris.c:534-538` and `571-577`); its `variance` is 25 m^2. A GLONASS record
    /// whose absolute `taun` is above 1 gives no state (`src/ephemeris.c:536`). The GLONASS
    /// list is searched for a GLONASS satellite only; a [`GlonassEphemeris`] that holds
    /// another satellite is never used, and the Kepler list is not searched for GLONASS.
    ///
    /// Gives `None` when [`Navigation::select`] (for a GLONASS satellite
    /// [`Navigation::select_glonass`]) finds no record, when a GLONASS record has an absolute
    /// `taun` above 1, when a Kepler record has `a <= 0` and for SBAS. A pseudorange that
    /// is NaN or infinite gives a state with NaN values; the function does not panic.
    ///
    /// C `satposs` takes the first non-zero pseudorange of the satellite and gives no
    /// state for a satellite that has none (`src/ephemeris.c:797-801`). This function
    /// computes a state for any value: with 0.0 it gives the state at `time`. The
    /// caller chooses the pseudorange (for example with
    /// [`SatObs::transmission_pseudorange`](crate::obs::SatObs::transmission_pseudorange), the
    /// rule of C)
    /// and skips a satellite that has none.
    ///
    /// Known difference K2 from C: C recomputes the clock with the broadcast clock
    /// when the clock bias from the position step is exactly 0.0, and then writes the
    /// variance `STD_BRDCCLK^2` to the first element `var[0]` instead of the element
    /// of the satellite (`src/ephemeris.c:833-837`). That branch is not ported. For a
    /// record with `a <= 0` C gives a zero position and takes the same branch; this
    /// function gives `None`. A GLONASS record takes the same branch in C when its clock
    /// bias `-taun + gamn * t` is exactly 0.0; it is not ported either.
    pub fn satellite_state(
        &self,
        satellite: Satellite,
        time: Time,
        pseudorange: f64,
    ) -> Option<SatState> {
        self.satellite_state_at(satellite, time, time, pseudorange)
    }

    /// Satellite state as [`Navigation::satellite_state`], with a separate time that
    /// selects the record.
    ///
    /// C: `satposs` (`src/ephemeris.c:781-843`) selects the record with `teph`
    /// (`ephclk(time[i],teph,..)` at 818 and `satpos(time[i],teph,..)` at 825) and takes the
    /// transmission time from each observation. `selection_time` is `teph`; `time` and
    /// `pseudorange` give the transmission time as in [`Navigation::satellite_state`].
    /// For the rover and the base of `relpos`, `selection_time` is the time of the first
    /// rover observation (`src/rtkpos.c:1981`, `2009`). The rules, the known differences
    /// and the `None` cases are those of [`Navigation::satellite_state`].
    pub fn satellite_state_at(
        &self,
        satellite: Satellite,
        selection_time: Time,
        time: Time,
        pseudorange: f64,
    ) -> Option<SatState> {
        let t = time + (-pseudorange / CLIGHT);
        if satellite.system() == System::Glonass {
            let eph = self.select_glonass(satellite, selection_time)?;
            if eph.taun.abs() > MAX_GLONASS_TAUN {
                return None;
            }
            let transmit_time = t + (-eph.clock_bias(t));
            let state = eph.position(transmit_time);
            let later = eph.position(transmit_time + VELOCITY_STEP);
            let first = self
                .glonass
                .iter()
                .find(|held| held.satellite == satellite)
                .unwrap_or(eph);
            let group_delay = GroupDelay::Glonass { dtaun: first.dtaun };
            return Some(difference_state(
                transmit_time,
                state,
                later,
                eph.svh,
                group_delay,
            ));
        }
        let eph = self.select(satellite, selection_time)?;
        let dt = eph.clock_bias(t);
        let transmit_time = t + (-dt);
        let state = eph.position(transmit_time)?;
        let later = eph.position(transmit_time + VELOCITY_STEP)?;
        let first = self
            .ephemerides
            .iter()
            .find(|held| held.satellite == satellite)
            .unwrap_or(eph);
        Some(difference_state(
            transmit_time,
            state,
            later,
            eph.svh,
            first.group_delay,
        ))
    }
}

#[cfg(test)]
mod str1_data;

#[cfg(test)]
mod tests {
    use super::str1_data::{
        CASES as STR1_CASES, GLONASS_CASES, GlonassRecord, L77, L101, L117, L133, L137, L149, L569,
        L829, L877, L19493, Record, TraceCase as Str1Case,
    };
    use super::*;

    fn gps(prn: u8) -> Satellite {
        Satellite::new(System::Gps, prn).unwrap()
    }

    /// One navigation record of the RINEX 2 file, as the 29 numbers of the C
    /// `readrnxnavb` in the order of the file (`data[0]` to `data[28]`) and the
    /// time of clock `toc`. The conversion mirrors the GPS part of C `decode_eph`,
    /// `src/rinex.c:1197-1244`. The file reader is `rinex::read_nav` of `rtklib2-formats`.
    struct RinexRecord {
        prn: u8,
        toc: [f64; 6],
        data: [f64; 29],
    }

    impl RinexRecord {
        fn to_ephemeris(&self) -> Ephemeris {
            let toc = Time::from_calendar(self.toc).unwrap();
            ephemeris_of(gps(self.prn), toc, &self.data)
        }
    }

    /// Makes an `Ephemeris` from the values of a navigation record in the order of the
    /// file (at least `data[0]` to `data[28]`; `decode` passes 31 values), as C
    /// `decode_eph` does for the system of the satellite (`src/rinex.c:1197-1305`).
    /// `toc` is the time of clock of the file. The BeiDou times are BDT in the file and
    /// GPS time in the record: C uses `bdt2gpst(bdt2time(eph->week,data[11]))` for `toe`
    /// and the same with `data[27]` for `ttr` (`src/rinex.c:1277-1278`). `toe` and `ttr`
    /// are then moved to the week of `toc` of the file (`src/rinex.c:1279-1280`). The file
    /// reader is `rinex::read_nav` of `rtklib2-formats`.
    fn ephemeris_of(satellite: Satellite, toc: Time, d: &[f64]) -> Ephemeris {
        let week = d[21] as i32;
        let gps_week_time = |tow: f64| Time::from_gps_week(week, tow).unwrap().adjust_week(toc);
        let mut eph = Ephemeris {
            satellite,
            iode: d[3] as i32,
            iodc: 0,
            sva: 0,
            svh: d[24] as u32,
            week,
            code: 0,
            flag: 0,
            toe: toc,
            toc,
            ttr: toc,
            a: d[10] * d[10],
            e: d[8],
            i0: d[15],
            omg0: d[13],
            omg: d[17],
            m0: d[6],
            deln: d[5],
            omgd: d[18],
            idot: d[19],
            crc: d[16],
            crs: d[4],
            cuc: d[7],
            cus: d[9],
            cic: d[12],
            cis: d[14],
            toes: d[11],
            fit: 0.0,
            f0: d[0],
            f1: d[1],
            f2: d[2],
            group_delay: GroupDelay::Tgd(d[25]),
        };
        match satellite.system() {
            System::Gps | System::Qzss => {
                eph.iodc = d[26] as i32;
                eph.toe = gps_week_time(d[11]);
                eph.ttr = gps_week_time(d[27]);
                eph.code = d[20] as i32;
                eph.sva = ura_index(d[23]);
                eph.flag = d[22] as i32;
                eph.fit = if satellite.system() == System::Gps {
                    d[28]
                } else if d[28] == 0.0 {
                    2.0
                } else {
                    4.0
                };
            }
            System::Galileo => {
                eph.toe = gps_week_time(d[11]);
                eph.ttr = gps_week_time(d[27]);
                eph.code = d[20] as i32;
                eph.sva = sisa_index(d[23]);
                eph.group_delay = GroupDelay::Galileo {
                    e1_e5a: d[25],
                    e1_e5b: d[26],
                };
            }
            System::BeiDou => {
                let bdt = |tow: f64| {
                    Time::from_bdt_week(week, tow)
                        .unwrap()
                        .bdt_to_gps()
                        .adjust_week(toc)
                };
                eph.toc = toc.bdt_to_gps();
                eph.iodc = d[28] as i32;
                eph.toe = bdt(d[11]);
                eph.ttr = bdt(d[27]);
                eph.sva = ura_index(d[23]);
                eph.group_delay = GroupDelay::BeiDou {
                    tgd1: d[25],
                    tgd2: d[26],
                };
            }
            System::Navic => {
                eph.toe = gps_week_time(d[11]);
                eph.ttr = gps_week_time(d[27]);
                eph.sva = ura_index(d[23]);
            }
            _ => panic!("no record of this system"),
        }
        eph
    }

    /// A `4 satposs` line of `testdata/reference/spp_gps_0759_trace.txt` and the
    /// time `teph` of its `3 satposs` line (field names as in `commands.txt`).
    struct TraceCase {
        epoch: [f64; 6],
        prn: u8,
        pr: f64,
        time: f64,
        dt: f64,
        rs: [f64; 3],
        dts: f64,
        var: f64,
    }

    /// The records that the trace cases need: for each satellite of a case, every
    /// record of `testdata/rinex/07590920.05n` with `|toe - teph|` of at most 7201 s
    /// at one of the three epochs. The comment above each record names its file lines.
    const RECORDS: [RinexRecord; 11] = [
        // File lines 13 to 20.
        RinexRecord {
            prn: 1,
            toc: [2005.0, 4.0, 2.0, 2.0, 0.0, 0.0],
            data: [
                3.966595977540E-04,
                1.705302565820E-12,
                0.000000000000E+00,
                1.400000000000E+02,
                -5.218750000000E+01,
                4.026596389650E-09,
                2.871534990340E+00,
                -2.676621079440E-06,
                5.957618006510E-03,
                4.174187779430E-06,
                5.153636478420E+03,
                5.256000000000E+05,
                1.061707735060E-07,
                -2.493184817740E+00,
                -9.313225746150E-08,
                9.833919144490E-01,
                3.093750000000E+02,
                -1.650496813270E+00,
                -7.889971342930E-09,
                -8.571785642400E-12,
                1.000000000000E+00,
                1.316000000000E+03,
                0.000000000000E+00,
                1.000000000000E+00,
                0.000000000000E+00,
                -3.259629011150E-09,
                3.960000000000E+02,
                5.195760000000E+05,
                0.0,
            ],
        },
        // File lines 21 to 28.
        RinexRecord {
            prn: 3,
            toc: [2005.0, 4.0, 2.0, 0.0, 0.0, 0.0],
            data: [
                9.673088788990E-05,
                3.069544618480E-12,
                0.000000000000E+00,
                8.300000000000E+01,
                1.968750000000E+01,
                5.376652456590E-09,
                2.471116819930E+00,
                1.018866896630E-06,
                6.735791102980E-03,
                7.564201951030E-06,
                5.153730749130E+03,
                5.184000000000E+05,
                -1.005828380580E-07,
                5.354931929380E-01,
                -6.519258022310E-08,
                9.274337998890E-01,
                2.158750000000E+02,
                6.038989687590E-01,
                -8.278916219240E-09,
                -1.525063547670E-10,
                1.000000000000E+00,
                1.316000000000E+03,
                0.000000000000E+00,
                0.000000000000E+00,
                0.000000000000E+00,
                -4.190951585770E-09,
                5.950000000000E+02,
                5.112180000000E+05,
                0.0,
            ],
        },
        // File lines 29 to 36.
        RinexRecord {
            prn: 3,
            toc: [2005.0, 4.0, 2.0, 2.0, 0.0, 0.0],
            data: [
                9.675230830910E-05,
                3.069544618480E-12,
                0.000000000000E+00,
                8.400000000000E+01,
                1.865625000000E+01,
                5.365223376690E-09,
                -2.761934047060E+00,
                9.462237358090E-07,
                6.735803675840E-03,
                7.532536983490E-06,
                5.153730754850E+03,
                5.256000000000E+05,
                -1.490116119380E-08,
                5.354335995070E-01,
                -9.499490261080E-08,
                9.274327714580E-01,
                2.173437500000E+02,
                6.039165179240E-01,
                -8.276773044710E-09,
                -1.303625679630E-10,
                1.000000000000E+00,
                1.316000000000E+03,
                0.000000000000E+00,
                0.000000000000E+00,
                0.000000000000E+00,
                -4.190951585770E-09,
                3.400000000000E+02,
                5.184180000000E+05,
                0.0,
            ],
        },
        // File lines 37 to 44.
        RinexRecord {
            prn: 4,
            toc: [2005.0, 4.0, 2.0, 2.0, 0.0, 0.0],
            data: [
                3.068340010940E-04,
                -2.273736754430E-11,
                0.000000000000E+00,
                1.490000000000E+02,
                8.515625000000E+01,
                4.453756918820E-09,
                5.712637943330E-01,
                4.492700099950E-06,
                7.039358024490E-03,
                8.033588528630E-06,
                5.153595203400E+03,
                5.256000000000E+05,
                1.192092895510E-07,
                1.686277835030E+00,
                3.911554813390E-08,
                9.549858547880E-01,
                2.200625000000E+02,
                3.854291015260E-02,
                -8.025691222710E-09,
                -2.275094834750E-10,
                1.000000000000E+00,
                1.316000000000E+03,
                0.000000000000E+00,
                0.000000000000E+00,
                0.000000000000E+00,
                -6.053596735000E-09,
                1.490000000000E+02,
                5.208780000000E+05,
                0.0,
            ],
        },
        // File lines 77 to 84.
        RinexRecord {
            prn: 11,
            toc: [2005.0, 4.0, 2.0, 0.0, 0.0, 0.0],
            data: [
                2.101357094940E-04,
                3.979039320260E-12,
                0.000000000000E+00,
                2.240000000000E+02,
                7.043750000000E+01,
                5.822385240610E-09,
                1.063119868670E+00,
                3.591179847720E-06,
                4.108081571760E-03,
                7.575377821920E-06,
                5.153675613400E+03,
                5.184000000000E+05,
                4.470348358150E-08,
                1.543293829710E+00,
                1.303851604460E-08,
                9.022531351960E-01,
                2.021875000000E+02,
                2.362906364190E-01,
                -8.617144331420E-09,
                -3.150131266950E-10,
                1.000000000000E+00,
                1.316000000000E+03,
                0.000000000000E+00,
                0.000000000000E+00,
                0.000000000000E+00,
                -1.210719347000E-08,
                4.800000000000E+02,
                5.112180000000E+05,
                0.0,
            ],
        },
        // File lines 85 to 92.
        RinexRecord {
            prn: 11,
            toc: [2005.0, 4.0, 2.0, 2.0, 0.0, 0.0],
            data: [
                2.101645804940E-04,
                3.979039320260E-12,
                0.000000000000E+00,
                2.250000000000E+02,
                6.296875000000E+01,
                5.762025523380E-09,
                2.113136624420E+00,
                3.255903720860E-06,
                4.107686574570E-03,
                7.590278983120E-06,
                5.153676961900E+03,
                5.256000000000E+05,
                -3.352761268620E-08,
                1.543231477210E+00,
                5.774199962620E-08,
                9.022511544050E-01,
                2.005625000000E+02,
                2.364631203120E-01,
                -8.586786393040E-09,
                -2.471531590500E-10,
                1.000000000000E+00,
                1.316000000000E+03,
                0.000000000000E+00,
                0.000000000000E+00,
                0.000000000000E+00,
                -1.210719347000E-08,
                4.810000000000E+02,
                5.184180000000E+05,
                0.0,
            ],
        },
        // File lines 125 to 132.
        RinexRecord {
            prn: 20,
            toc: [2005.0, 4.0, 1.0, 23.0, 59.0, 44.0],
            data: [
                -7.536308839920E-05,
                2.273736754430E-12,
                0.000000000000E+00,
                7.300000000000E+01,
                6.643750000000E+01,
                4.570547496030E-09,
                -1.360403297570E+00,
                3.520399332050E-06,
                2.565596834760E-03,
                3.626570105550E-06,
                5.153752218250E+03,
                5.183840000000E+05,
                3.911554813390E-08,
                2.705221236470E+00,
                5.587935447690E-09,
                9.619379867500E-01,
                3.139375000000E+02,
                1.398322896370E+00,
                -8.266415996160E-09,
                6.785996764510E-11,
                1.000000000000E+00,
                1.316000000000E+03,
                0.000000000000E+00,
                0.000000000000E+00,
                0.000000000000E+00,
                -6.984919309620E-09,
                7.300000000000E+01,
                5.132580000000E+05,
                0.0,
            ],
        },
        // File lines 133 to 140.
        RinexRecord {
            prn: 20,
            toc: [2005.0, 4.0, 2.0, 2.0, 0.0, 0.0],
            data: [
                -7.534679025410E-05,
                2.273736754430E-12,
                0.000000000000E+00,
                7.400000000000E+01,
                5.706250000000E+01,
                4.576262035980E-09,
                -3.085393151690E-01,
                2.902001142500E-06,
                2.564652008000E-03,
                4.146248102190E-06,
                5.153748853680E+03,
                5.256000000000E+05,
                1.676380634310E-08,
                2.705161779090E+00,
                3.911554813390E-08,
                9.619385207150E-01,
                3.038125000000E+02,
                1.398927295120E+00,
                -8.240343518650E-09,
                5.000208233570E-11,
                1.000000000000E+00,
                1.316000000000E+03,
                0.000000000000E+00,
                0.000000000000E+00,
                0.000000000000E+00,
                -6.984919309620E-09,
                7.400000000000E+01,
                5.184180000000E+05,
                0.0,
            ],
        },
        // File lines 149 to 156.
        RinexRecord {
            prn: 23,
            toc: [2005.0, 4.0, 2.0, 2.0, 0.0, 0.0],
            data: [
                2.059829421340E-04,
                -2.046363078990E-12,
                0.000000000000E+00,
                2.170000000000E+02,
                -5.781250000000E+01,
                4.597334513080E-09,
                -2.243261010750E+00,
                -2.888962626460E-06,
                3.750981763010E-03,
                4.192814230920E-06,
                5.153699323650E+03,
                5.256000000000E+05,
                -5.215406417850E-08,
                -2.526289084160E+00,
                4.470348358150E-08,
                9.641021429070E-01,
                3.020000000000E+02,
                2.231894652220E+00,
                -8.177840626900E-09,
                2.321525263690E-11,
                1.000000000000E+00,
                1.316000000000E+03,
                0.000000000000E+00,
                2.000000000000E+00,
                0.000000000000E+00,
                -2.142041921620E-08,
                4.730000000000E+02,
                5.215680000000E+05,
                0.0,
            ],
        },
        // File lines 181 to 188.
        RinexRecord {
            prn: 28,
            toc: [2005.0, 4.0, 2.0, 0.0, 0.0, 0.0],
            data: [
                4.686601459980E-05,
                -1.136868377220E-13,
                0.000000000000E+00,
                1.110000000000E+02,
                -2.118750000000E+01,
                4.513045048780E-09,
                -1.942447522480E+00,
                -1.190230250360E-06,
                9.983274503610E-03,
                8.240342140200E-06,
                5.153637123110E+03,
                5.184000000000E+05,
                1.061707735060E-07,
                -4.156684433110E-01,
                -1.341104507450E-07,
                9.596524230210E-01,
                2.193125000000E+02,
                -2.336744732470E+00,
                -7.693177650480E-09,
                3.071556620160E-10,
                1.000000000000E+00,
                1.316000000000E+03,
                0.000000000000E+00,
                0.000000000000E+00,
                0.000000000000E+00,
                -1.024454832080E-08,
                1.110000000000E+02,
                5.117520000000E+05,
                0.0,
            ],
        },
        // File lines 189 to 196.
        RinexRecord {
            prn: 28,
            toc: [2005.0, 4.0, 2.0, 2.0, 0.0, 0.0],
            data: [
                4.686508327720E-05,
                -1.136868377220E-13,
                0.000000000000E+00,
                1.120000000000E+02,
                -1.531250000000E+01,
                4.687338073240E-09,
                -8.923215057780E-01,
                -7.990747690200E-07,
                9.983312920670E-03,
                8.249655365940E-06,
                5.153635662080E+03,
                5.256000000000E+05,
                1.639127731320E-07,
                -4.157236070250E-01,
                2.272427082060E-07,
                9.596528838400E-01,
                2.199062500000E+02,
                -2.336667025180E+00,
                -7.999975792930E-09,
                1.442917313410E-10,
                1.000000000000E+00,
                1.316000000000E+03,
                0.000000000000E+00,
                0.000000000000E+00,
                0.000000000000E+00,
                -1.024454832080E-08,
                1.120000000000E+02,
                5.184180000000E+05,
                0.0,
            ],
        },
    ];

    /// The trace lines that are checked. Source of every number: the named line of
    /// `testdata/reference/spp_gps_0759_trace.txt` (the output of the C program built
    /// from the reference commit). Three epochs: the first (`3 satposs` line 3), one
    /// in the middle (line 537) and the last (line 1065). `epoch` is the `teph` of
    /// the block, `pr` and the other fields are the ones of the `4 satposs` line.
    const CASES: [TraceCase; 8] = [
        // Trace line 4, `3 satposs` line 3.
        TraceCase {
            epoch: [2005.0, 4.0, 2.0, 0.0, 0.0, 0.0],
            prn: 3,
            pr: 24767686.375,
            time: 0.917287160,
            dt: 0.000096731,
            rs: [-24595184.341, -10320589.582, 1244218.674],
            dts: 96721.355,
            var: 5.760,
        },
        // Trace line 9, `3 satposs` line 3.
        TraceCase {
            epoch: [2005.0, 4.0, 2.0, 0.0, 0.0, 0.0],
            prn: 20,
            pr: 21565852.190,
            time: 0.928139423,
            dt: -0.000075363,
            rs: [-23036169.086, 13172079.739, 766984.165],
            dts: -75357.307,
            var: 5.760,
        },
        // Trace line 11, `3 satposs` line 3.
        TraceCase {
            epoch: [2005.0, 4.0, 2.0, 0.0, 0.0, 0.0],
            prn: 28,
            pr: 21543408.487,
            time: 0.928092058,
            dt: 0.000046866,
            rs: [-2383676.578, 17483698.398, 19982740.575],
            dts: 46887.234,
            var: 5.760,
        },
        // Trace line 538, `3 satposs` line 537.
        TraceCase {
            epoch: [2005.0, 4.0, 2.0, 0.0, 30.0, 0.002],
            prn: 1,
            pr: 25666732.384,
            time: 0.915988346,
            dt: 0.000396650,
            rs: [-19477010.055, -15480401.059, 9519102.838],
            dts: 396638.539,
            var: 5.760,
        },
        // Trace line 541, `3 satposs` line 537.
        TraceCase {
            epoch: [2005.0, 4.0, 2.0, 0.0, 30.0, 0.002],
            prn: 11,
            pr: 21524578.490,
            time: 0.929991592,
            dt: 0.000210143,
            rs: [-15879805.526, 4282077.752, 20821976.203],
            dts: 210133.737,
            var: 5.760,
        },
        // Trace line 1066, `3 satposs` line 1065.
        TraceCase {
            epoch: [2005.0, 4.0, 2.0, 0.0, 59.0, 30.005],
            prn: 1,
            pr: 26071359.422,
            time: 0.917638652,
            dt: 0.000396653,
            rs: [-16899246.412, -14872020.083, 14302698.620],
            dts: 396643.667,
            var: 5.760,
        },
        // Trace line 1067, `3 satposs` line 1065.
        TraceCase {
            epoch: [2005.0, 4.0, 2.0, 0.0, 59.0, 30.005],
            prn: 4,
            pr: 25633015.846,
            time: 0.919190546,
            dt: 0.000306917,
            rs: [5259693.494, 25784541.541, 1739824.853],
            dts: 306915.862,
            var: 5.760,
        },
        // Trace line 1072, `3 satposs` line 1065.
        TraceCase {
            epoch: [2005.0, 4.0, 2.0, 0.0, 59.0, 30.005],
            prn: 23,
            pr: 26444999.610,
            time: 0.916582986,
            dt: 0.000205990,
            rs: [-24051317.710, 1927758.774, -11324401.107],
            dts: 205993.456,
            var: 5.760,
        },
    ];

    fn trace_navigation() -> Navigation {
        let records = RECORDS.iter().map(RinexRecord::to_ephemeris).collect();
        Navigation::new(records, None)
    }

    /// Checks `got` against `want` with the bound, and keeps the largest difference.
    fn check(worst: &mut f64, what: &str, got: f64, want: f64, bound: f64) {
        let diff = (got - want).abs();
        assert!(
            diff <= bound,
            "{what}: got {got}, want {want}, difference {diff} above {bound}"
        );
        *worst = worst.max(diff);
    }

    /// Outcome rule 2. Expected values: the trace lines of `CASES`. The ephemeris
    /// records are the literals of `RECORDS` (lines of `07590920.05n`). The record
    /// for each satellite is chosen by `Navigation::select` from all candidates; for
    /// every case the record list holds a second candidate 7200 s away (or, for G01,
    /// G04 and G23, no earlier one), so a wrong choice gives another position.
    /// The bounds are half a unit of the printed digit plus a slack.
    #[test]
    fn satellite_state_matches_the_c_trace() {
        let nav = trace_navigation();
        // dt, time, x, y, z, dts, var
        let mut worst = [0.0_f64; 7];
        for c in &CASES {
            let epoch = Time::from_calendar(c.epoch).unwrap();
            let sat = gps(c.prn);
            let eph = nav.select(sat, epoch).unwrap();
            let dt = eph.clock_bias(epoch + (-c.pr / CLIGHT));
            let state = nav.satellite_state(sat, epoch, c.pr).unwrap();
            let what = |name: &str| format!("G{:02} {name}", c.prn);
            check(&mut worst[0], &what("dt"), dt, c.dt, 5e-10 + 1e-15);
            check(
                &mut worst[1],
                &what("time"),
                state.transmit_time.frac(),
                c.time,
                5e-10 + 1e-12,
            );
            for (axis, (got, want)) in state.position.iter().zip(c.rs.iter()).enumerate() {
                check(
                    &mut worst[2 + axis],
                    &what("rs"),
                    *got,
                    *want,
                    0.0005 + 1e-6,
                );
            }
            check(
                &mut worst[5],
                &what("dts"),
                state.clock_bias * 1e9,
                c.dts,
                0.0005 + 1e-6,
            );
            check(
                &mut worst[6],
                &what("var"),
                state.variance,
                c.var,
                0.0005 + 1e-9,
            );
            assert_eq!(state.health, 0);
            assert_eq!(state.group_delay, eph.group_delay);
        }
        println!("largest differences dt, time, x, y, z, dts, var: {worst:?}");
    }

    fn week_time(tow: f64) -> Time {
        Time::from_gps_week(1316, tow).unwrap()
    }

    /// A GPS record with plain values, for the tests of rules. `id` is stored in `iode`.
    fn plain(prn: u8, id: i32, toe: Time, ttr: Time) -> Ephemeris {
        Ephemeris {
            satellite: gps(prn),
            iode: id,
            iodc: 0,
            sva: 0,
            svh: 0,
            week: 1316,
            code: 0,
            flag: 0,
            toe,
            toc: toe,
            ttr,
            a: 26_560_000.0,
            e: 0.01,
            i0: 0.9,
            omg0: 0.5,
            omg: 0.6,
            m0: 1.0,
            deln: 0.0,
            omgd: 0.0,
            idot: 0.0,
            crc: 0.0,
            crs: 0.0,
            cuc: 0.0,
            cus: 0.0,
            cic: 0.0,
            cis: 0.0,
            toes: 0.0,
            fit: 0.0,
            f0: 0.0,
            f1: 0.0,
            f2: 0.0,
            group_delay: GroupDelay::Tgd(0.0),
        }
    }

    fn ids(nav: &Navigation) -> Vec<i32> {
        nav.ephemerides().iter().map(|e| e.iode).collect()
    }

    /// Source: C table `ura_eph`, `src/rinex.c:141`, and `uraindex`, `src/rinex.c:209`:
    /// the first index whose value is not below the URA, 15 when none.
    #[test]
    fn ura_index_follows_the_table() {
        let cases = [
            (2.0, 0),
            (2.4, 0),
            (2.5, 1),
            (3.4, 1),
            (6144.0, 14),
            (6145.0, 15),
            (f64::NAN, 15),
            (0.0, 0),
            (-1.0, 0),
            (f64::INFINITY, 15),
        ];
        for (ura, index) in cases {
            assert_eq!(ura_index(ura), index, "{ura}");
        }
    }

    /// Source: `var_uraeph`, `src/ephemeris.c:114`: GPS `ura_value[sva]^2` for 0 to
    /// 14 and `6144^2` otherwise (the C argument is an `int`; a `u8` cannot be negative).
    #[test]
    fn ura_variance_follows_the_table() {
        assert_eq!(ura_variance(0), 2.4 * 2.4);
        assert_eq!(ura_variance(14), 6144.0 * 6144.0);
        assert_eq!(ura_variance(15), 6144.0 * 6144.0);
        assert_eq!(ura_variance(u8::MAX), 6144.0 * 6144.0);
    }

    /// Source: `cmpeph`, `src/rtkcmn.c:2958`: sort by `ttr.time`, `toe.time`, satellite.
    #[test]
    fn new_sorts_by_ttr_toe_and_satellite() {
        let nav = Navigation::new(
            vec![
                plain(5, 1, week_time(100.0), week_time(300.0)),
                plain(5, 2, week_time(900.0), week_time(100.0)),
                plain(7, 3, week_time(500.0), week_time(100.0)),
                plain(2, 4, week_time(500.0), week_time(100.0)),
                plain(3, 5, week_time(500.0), week_time(100.0)),
            ],
            None,
        );
        // same ttr: toe 500 before 900; same ttr and toe: satellite 2, 3, 7.
        assert_eq!(ids(&nav), vec![4, 5, 3, 2, 1]);
    }

    /// Source: `cmpeph`, `src/rtkcmn.c:2961-2962` compares `time` (whole seconds)
    /// only. The fractions of `ttr` are ignored: record 1 has the larger `toe` and
    /// the smaller fraction, and still comes second.
    #[test]
    fn new_sorts_by_whole_seconds_only() {
        let nav = Navigation::new(
            vec![
                plain(5, 1, week_time(200.0), week_time(100.1)),
                plain(5, 2, week_time(100.0), week_time(100.9)),
            ],
            None,
        );
        assert_eq!(ids(&nav), vec![2, 1]);
    }

    /// Known difference D11, source `uniqeph`, `src/rtkcmn.c:2980-2987`: C removes a
    /// record when it equals satellite, `toe.time` and `iode` of the record that it kept
    /// before it. This code removes a record when any held record has the same key,
    /// so the third and fourth record below (the same key as the first) both go; C
    /// keeps the third one, because the kept record before it is the second one.
    #[test]
    fn new_removes_the_later_record_of_a_key() {
        let toe = week_time(1000.0);
        let other_toe = plain(5, 5, week_time(2000.0), week_time(50.0));
        let mut same_second = plain(5, 6, week_time(2000.5), week_time(60.0));
        same_second.iode = 5;
        let nav = Navigation::new(
            vec![
                plain(5, 5, toe, week_time(10.0)), // kept
                plain(5, 6, toe, week_time(20.0)), // other iode: kept
                plain(5, 5, toe, week_time(30.0)), // key of the first: removed (C keeps it)
                plain(5, 5, toe, week_time(40.0)), // key of the first: removed
                other_toe,                         // other toe: kept
                same_second,                       // same toe second and iode: removed
            ],
            None,
        );
        let ttrs: Vec<i64> = nav.ephemerides().iter().map(|e| e.ttr.secs()).collect();
        let base = week_time(0.0).secs();
        assert_eq!(ttrs, vec![base + 10, base + 20, base + 50]);
    }

    /// Source: `seleph`, `src/ephemeris.c:442` and `460`: candidates have
    /// `|toe - time| <= MAXDTOE + 1.0`, which is 7201 s.
    #[test]
    fn select_limit_is_7201_seconds() {
        let time = week_time(100_000.0);
        for (offset, found) in [
            (-7201.0, true),
            (7201.0, true),
            (-7201.5, false),
            (7201.5, false),
        ] {
            let toe = time + offset;
            let nav = Navigation::new(vec![plain(5, 1, toe, toe)], None);
            assert_eq!(nav.select(gps(5), time).is_some(), found, "{offset}");
        }
    }

    /// Source: `seleph`, `src/ephemeris.c:460-462`: the smallest `|toe - time|` wins.
    /// Records of other satellites are ignored (G06 has a record that is nearer).
    #[test]
    fn select_picks_the_nearest_toe() {
        let time = week_time(100_000.0);
        let rec = |prn, id, offset: f64| plain(prn, id, time + offset, time + offset);
        let nav = Navigation::new(
            vec![
                rec(5, 1, -300.0),
                rec(5, 2, 200.0),
                rec(5, 3, -5000.0),
                rec(6, 4, 1.0),
            ],
            None,
        );
        assert_eq!(nav.select(gps(5), time).unwrap().iode, 2);
        assert_eq!(nav.select(gps(6), time).unwrap().iode, 4);
        assert!(nav.select(gps(7), time).is_none());
    }

    /// Source: `seleph`, `src/ephemeris.c:462`: `t<=tmin`, so on a tie the later
    /// record of the sorted list wins. Both orders are tested.
    #[test]
    fn select_on_a_tie_picks_the_later_record() {
        let time = week_time(100_000.0);
        for (ttr_before, ttr_after, expected) in [(10.0, 20.0, 2), (20.0, 10.0, 1)] {
            let nav = Navigation::new(
                vec![
                    plain(5, 1, time + (-100.0), week_time(ttr_before)),
                    plain(5, 2, time + 100.0, week_time(ttr_after)),
                ],
                None,
            );
            // sorted by ttr, so the record with the larger ttr is the later one
            assert_eq!(nav.select(gps(5), time).unwrap().iode, expected);
        }
    }

    /// Selection with real records where the nearest record is not the first record of
    /// the satellite in the file: G03 of `07590920.05n` has `toe` 518400 (file lines
    /// 21 to 28) and 525600 (lines 29 to 36). At tow 523800 the distances are 5400 s
    /// and 1800 s, so the second record wins. The expected value comes from the rule
    /// of `seleph` (`src/ephemeris.c:460-462`, the smallest `|toe - time|`), worked out
    /// by hand; the stored trace ends at 00:59:30 and has no such case.
    #[test]
    fn select_picks_a_later_record_of_the_file() {
        let nav = trace_navigation();
        let eph = nav.select(gps(3), week_time(523_800.0)).unwrap();
        assert_eq!(eph.toe.to_gps_week().1, 525_600.0);
        let eph = nav.select(gps(3), week_time(520_000.0)).unwrap();
        assert_eq!(eph.toe.to_gps_week().1, 518_400.0);
    }

    /// Known difference K9, source `cmpeph`, `src/rtkcmn.c:2961-2962`: C returns
    /// `(int)(q1->ttr.time - q2->ttr.time)`. Record B has `ttr` 4000 weeks after the
    /// `ttr` of record A: the difference is 4000 * 604800 = 2_419_200_000 s. C
    /// `cmpeph(B, A)` casts it to `int` and gets 2_419_200_000 - 2^32 =
    /// -1_875_767_296, so C sorts B before A (and `cmpeph(A, B)` is positive). This
    /// code compares exactly and sorts A before B. Records C and D have the same
    /// `ttr`, `toe` and satellite and another `iode`; C `qsort` may swap them (not
    /// stable), this code keeps the input order (D, then C).
    #[test]
    fn k9_sort_is_stable_and_exact() {
        let toe = week_time(100.0);
        let far = Time::from_gps_week(1316 + 4000, 0.0).unwrap();
        let a = plain(5, 1, toe, week_time(0.0));
        let b = plain(5, 2, toe, far);
        assert!(far - week_time(0.0) > f64::from(i32::MAX));
        let nav = Navigation::new(vec![b, a], None);
        assert_eq!(ids(&nav), vec![1, 2]);

        let c = plain(6, 3, toe, week_time(50.0));
        let d = plain(6, 4, toe, week_time(50.0));
        let nav = Navigation::new(vec![d, c], None);
        assert_eq!(ids(&nav), vec![4, 3]);
    }

    /// Source: C `eph2clk`, `src/ephemeris.c:191-207`, and `eph2pos`,
    /// `src/ephemeris.c:283-284`, worked out by hand. The record has toc = T,
    /// toe = T + 100 s, e = 0, f0 = 0, f1 = 0.5, f2 = 0.
    ///
    /// `clock_bias(T + 10)`: ts = 10 (from `toc`). Round 1: t = 10 - 0.5 * 10 = 5.
    /// Round 2: t = 10 - 0.5 * 5 = 7.5. Result 0.5 * 7.5 = 3.75. One round would give
    /// 0.5 * 5 = 2.5. With `toe` in place of `toc`: ts = -90, t = -45, then -67.5,
    /// result -33.75.
    ///
    /// `position(T + 10)`: tk = 10 from `toc`, clock 0.5 * 10 = 5.0; the relativity
    /// term has the factor e = 0, so it is 0. With `toe` in place of `toc`: -45.
    /// All values are exact in binary floating point.
    #[test]
    fn clock_uses_toc_and_two_iterations() {
        let t = week_time(100_000.0);
        let mut eph = plain(5, 1, t + 100.0, t);
        eph.toc = t;
        eph.e = 0.0;
        eph.f1 = 0.5;
        assert_eq!(eph.clock_bias(t + 10.0), 3.75);
        assert_eq!(eph.position(t + 10.0).unwrap().clock_bias, 5.0);
    }

    /// GLONASS and SBAS have no Kepler orbit: the functions give `None` (`seleph` has
    /// no case for them, `src/ephemeris.c:441-448`, and C keeps their records in other
    /// lists).
    #[test]
    fn systems_without_a_kepler_orbit_give_none() {
        let time = week_time(100_000.0);
        for (system, prn) in [(System::Glonass, 5), (System::Sbas, 120)] {
            let satellite = Satellite::new(system, prn).unwrap();
            let mut eph = plain(5, 1, time, time);
            eph.satellite = satellite;
            let nav = Navigation::new(vec![eph.clone()], None);
            assert!(nav.select(satellite, time).is_none(), "{satellite}");
            assert!(nav.satellite_state(satellite, time, 2.0e7).is_none());
            assert!(eph.position(time).is_none());
        }
    }

    /// Source: `eph2pos`, `src/ephemeris.c:232`: `A<=0.0` stops the function.
    #[test]
    fn position_is_none_for_a_not_above_zero() {
        let time = week_time(100_000.0);
        for a in [0.0, -1.0, -0.0] {
            let mut eph = plain(5, 1, time, time);
            eph.a = a;
            assert!(eph.position(time).is_none(), "{a}");
            let nav = Navigation::new(vec![eph], None);
            assert!(nav.satellite_state(gps(5), time, 2.0e7).is_none(), "{a}");
        }
        assert!(plain(5, 1, time, time).position(time).is_some());
    }

    /// Bad input: no panic, no endless loop. NaN, infinity, a huge `iode`, an index
    /// above the URA table, an empty list and a time far away.
    #[test]
    fn bad_input_does_not_panic() {
        let time = week_time(100_000.0);
        let empty = Navigation::new(Vec::new(), None);
        assert!(empty.ephemerides().is_empty());
        assert!(empty.select(gps(5), time).is_none());
        assert!(empty.satellite_state(gps(5), time, 2.0e7).is_none());

        let mut eph = plain(5, i32::MAX, time, time);
        eph.sva = u8::MAX;
        let nav = Navigation::new(vec![eph.clone(), eph.clone()], None);
        assert_eq!(nav.ephemerides().len(), 1);
        assert_eq!(
            nav.satellite_state(gps(5), time, 2.0e7).unwrap().variance,
            6144.0 * 6144.0
        );

        // NaN pseudorange and NaN time: a state with NaN values, or None.
        let state = nav.satellite_state(gps(5), time, f64::NAN).unwrap();
        assert!(state.position.iter().all(|x| x.is_nan()));
        assert!(nav.select(gps(5), time + f64::NAN).is_none());
        let state = nav.satellite_state(gps(5), time, f64::INFINITY).unwrap();
        assert!(!state.clock_bias.is_finite());

        // NaN and infinite fields.
        for broken in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let mut e = eph.clone();
            e.e = broken;
            e.m0 = broken;
            e.f0 = broken;
            let _ = e.position(time);
            let _ = e.clock_bias(time);
            e.a = broken;
            let _ = e.position(time);
        }
        let mut nan_toe = eph.clone();
        nan_toe.toe = time + f64::NAN;
        let nav = Navigation::new(vec![nan_toe], None);
        assert!(nav.select(gps(5), time).is_none());

        // The Kepler iteration does not converge for e close to 1 and a large M:
        // C stops after 30 steps and goes on; so does the code.
        let mut e = eph.clone();
        e.e = 0.999_999_999_9;
        e.m0 = 1.0e6;
        assert!(e.position(time + 1.0e7).is_some());
        // A time far from `toe`.
        assert!(eph.position(time + 1.0e15).is_some());
    }

    // ---- Tests for Galileo, BeiDou, QZSS and NavIC (task RR-50) ----

    /// Satellite from its id text, for example `E13`.
    fn sat_of(id: &str) -> Satellite {
        id.parse().unwrap()
    }

    fn with_satellite(mut eph: Ephemeris, id: &str) -> Ephemeris {
        eph.satellite = sat_of(id);
        eph
    }

    /// A number of a RINEX 3 navigation line: the text between two columns, blank is 0.0
    /// (C `str2num`, `src/rtkcmn.c`, gives 0.0 for a blank field).
    fn field(line: &str, from: usize, to: usize) -> f64 {
        let end = to.min(line.len());
        if from >= end {
            return 0.0;
        }
        let text = line[from..end].trim();
        if text.is_empty() {
            0.0
        } else {
            text.parse().unwrap()
        }
    }

    /// The satellite, the time of clock (the calendar time of the first line as it
    /// stands in the file) and the values `data[0]` to `data[30]` of the lines of a RINEX 3
    /// record, in the order of the file: three values in the first line after the time,
    /// then four in each following line.
    fn record_values(lines: &[&str]) -> (Satellite, Time, Vec<f64>) {
        let first = lines[0];
        let satellite = sat_of(&first[0..3]);
        let toc_fields: Vec<f64> = first[4..23]
            .split_whitespace()
            .map(|x| x.parse().unwrap())
            .collect();
        let toc_calendar: [f64; 6] = toc_fields.try_into().unwrap();
        let mut data: Vec<f64> = (0..3)
            .map(|k| field(first, 23 + 19 * k, 42 + 19 * k))
            .collect();
        for line in &lines[1..] {
            data.extend((0..4).map(|k| field(line, 4 + 19 * k, 23 + 19 * k)));
        }
        (satellite, Time::from_calendar(toc_calendar).unwrap(), data)
    }

    /// Makes an `Ephemeris` from the 8 lines of a RINEX 3 record: it reads the satellite,
    /// the time of clock and the values `data[0]` to `data[30]` in the order of the file
    /// and calls [`ephemeris_of`].
    fn decode(record: &Record) -> Ephemeris {
        let (satellite, toc, data) = record_values(&record.lines);
        ephemeris_of(satellite, toc, &data)
    }

    fn navigation_of(records: &[&Record]) -> Navigation {
        Navigation::new(records.iter().map(|r| decode(r)).collect(), None)
    }

    /// Bounds of the trace tests of the new systems (the start values of the record
    /// RR-50): one axis (m), the clock bias (ns), the variance (m^2).
    const POSITION_BOUND: f64 = 1e-3;
    const CLOCK_BOUND: f64 = 1e-3;
    const VARIANCE_BOUND: f64 = 1e-3;

    /// Differences of one case of the trace to the state of `nav`: the largest
    /// position difference of one axis, and the differences of `dts` and `var`.
    fn case_differences(case: &Str1Case, nav: &Navigation) -> (f64, f64, f64) {
        let epoch = Time::from_calendar(case.epoch).unwrap();
        let state = nav
            .satellite_state(sat_of(case.satellite), epoch, case.pr)
            .unwrap();
        (
            axis_difference(&state.position, &case.rs),
            (state.clock_bias * 1e9 - case.dts).abs(),
            (state.variance - case.var).abs(),
        )
    }

    /// Outcome rule 1. Expected values: the lines `4 satposs` of
    /// `testdata/reference/spp_multi_str1_trace.txt` named in `str1_data.rs`, made by
    /// the C chain `satposs`, `ephclk`, `satpos`, `ephpos`, `seleph`, `eph2clk` and
    /// `eph2pos`. The records are copied from the navigation file. Cases: Galileo
    /// (E13, E23, E16, E14), BeiDou GEO (C01 twice), BeiDou non-GEO (C07 IGSO, C19
    /// MEO) and QZSS (J02, J04, J09). Each case also holds the next nearest toe, so a
    /// wrong choice of the record gives another result.
    #[test]
    fn satellite_state_matches_the_c_trace_for_the_new_systems() {
        for case in &STR1_CASES {
            let nav = navigation_of(case.records);
            let epoch = Time::from_calendar(case.epoch).unwrap();
            let sat = sat_of(case.satellite);
            let eph = nav.select(sat, epoch).unwrap();
            let dt = eph.clock_bias(epoch + (-case.pr / CLIGHT));
            let state = nav.satellite_state(sat, epoch, case.pr).unwrap();
            let (position, clock, variance) = case_differences(case, &nav);
            println!(
                "{} trace line {}: position {position:e} m, dts {clock:e} ns, var {variance:e}",
                case.satellite, case.trace_line
            );
            let what = |name: &str| format!("{} line {} {name}", case.satellite, case.trace_line);
            assert!(position <= POSITION_BOUND, "{}", what("rs"));
            assert!(clock <= CLOCK_BOUND, "{}", what("dts"));
            assert!(variance <= VARIANCE_BOUND, "{}", what("var"));
            // the printed digits of `dt` and `time` are 9 decimals
            assert!((dt - case.dt).abs() <= 5e-10 + 1e-15, "{}", what("dt"));
            assert!(
                (state.transmit_time.frac() - case.time).abs() <= 5e-10 + 1e-12,
                "{}",
                what("time")
            );
        }
    }

    /// Outcome rule 3. The satellites E13, E23 and E14 have an I/NAV record and an F/NAV
    /// record at the toe that C chose (the trace shows the F/NAV clock: the later `ttr`
    /// wins the tie of `seleph`, `src/ephemeris.c:462`). With both records the state is
    /// the one of the trace; with the I/NAV records alone the clock differs by more than
    /// the bound (the two records have another `af0`).
    #[test]
    fn galileo_inav_and_fnav_records_follow_the_c_choice() {
        for id in ["E13", "E23", "E14"] {
            let case = STR1_CASES.iter().find(|c| c.satellite == id).unwrap();
            let both = navigation_of(case.records);
            let (position, clock, variance) = case_differences(case, &both);
            assert!(position <= POSITION_BOUND && clock <= CLOCK_BOUND, "{id}");
            assert!(variance <= VARIANCE_BOUND, "{id}");
            let inav: Vec<&Record> = case
                .records
                .iter()
                .copied()
                .filter(|r| decode(r).code & GALILEO_FNAV_BITS == 0)
                .collect();
            assert!(inav.len() < case.records.len(), "{id} has F/NAV records");
            let (_, clock, _) = case_differences(case, &navigation_of(&inav));
            println!("{id}: I/NAV alone gives a clock difference of {clock} ns");
            assert!(clock > CLOCK_BOUND, "{id}: {clock}");
        }
    }

    /// Outcome rule 5. C01 is a BeiDou GEO satellite (PRN 5 or less): the trace matches
    /// the GEO branch (`src/ephemeris.c:264-275`). The same record under the satellite
    /// C06 (a satellite that is not GEO) uses the other branch and is far from the trace
    /// (more than 1 m). The record of the IGSO satellite C07 under C05 (GEO) is far from
    /// its trace too, and under C06 it gives the same position (the PRN 6 limit).
    #[test]
    fn beidou_geo_branch_is_used_for_geo_satellites_only() {
        let far = |got: &[f64; 3], want: &[f64; 3]| {
            got.iter()
                .zip(want)
                .map(|(a, b)| (a - b) * (a - b))
                .sum::<f64>()
                .sqrt()
        };
        let case_of = |id: &str| STR1_CASES.iter().find(|c| c.satellite == id).unwrap();
        for (id, as_id, same) in [
            ("C01", "C01", true),
            ("C01", "C06", false),
            ("C07", "C07", true),
            ("C07", "C06", true),
            ("C07", "C05", false),
        ] {
            let case = case_of(id);
            let nav = navigation_of(case.records);
            let epoch = Time::from_calendar(case.epoch).unwrap();
            let state = nav.satellite_state(sat_of(id), epoch, case.pr).unwrap();
            let eph = nav.select(sat_of(id), epoch).unwrap().clone();
            let other = with_satellite(eph, as_id);
            let position = other.position(state.transmit_time).unwrap().position;
            let distance = far(&position, &case.rs);
            println!("{id} record as {as_id}: {distance} m from the trace");
            if same {
                assert!(distance <= 1e-3, "{id} as {as_id}: {distance}");
            } else {
                assert!(distance > 1.0, "{id} as {as_id}: {distance}");
            }
        }
    }

    /// NavIC and QZSS use the GPS constants (the default branch of `eph2pos`,
    /// `src/ephemeris.c:238-242`); Galileo and BeiDou use their own (`MU_GAL`, `MU_CMP`,
    /// `OMGE_CMP`). The same record under the five satellites, 7200 s after `toe`:
    /// GPS, QZSS and NavIC give the same position; Galileo and BeiDou differ by more
    /// than 0.1 m from it.
    #[test]
    fn navic_and_qzss_use_the_gps_constants() {
        let toe = week_time(100_000.0);
        let now = toe + 7200.0;
        let base = plain(5, 1, toe, toe);
        let position = |id: &str| {
            with_satellite(base.clone(), id)
                .position(now)
                .unwrap()
                .position
        };
        let gps_position = position("G05");
        assert_eq!(position("I05"), gps_position);
        assert_eq!(position("J01"), gps_position);
        for id in ["E05", "C06"] {
            let other = position(id);
            let distance = other
                .iter()
                .zip(&gps_position)
                .map(|(a, b)| (a - b) * (a - b))
                .sum::<f64>()
                .sqrt();
            println!("{id} is {distance} m from the GPS position");
            assert!(distance > 0.1, "{id}: {distance}");
        }
    }

    /// Source: `var_uraeph`, `src/ephemeris.c:120-129`: the variance of Galileo uses the
    /// SISA table and the other systems the URA table. The index 49 is 0.49 m for
    /// Galileo and 6144 m (above the URA table) for the other systems.
    #[test]
    fn variance_table_depends_on_the_system() {
        let toe = week_time(100_000.0);
        let mut galileo = with_satellite(plain(5, 1, toe, toe), "E05");
        galileo.sva = 49;
        let mut navic = with_satellite(galileo.clone(), "I05");
        navic.sva = 49;
        assert!((galileo.position(toe).unwrap().variance - 0.49 * 0.49).abs() < 1e-12);
        assert_eq!(navic.position(toe).unwrap().variance, 6144.0 * 6144.0);
        for id in ["C06", "J01", "G05"] {
            let mut eph = with_satellite(galileo.clone(), id);
            eph.sva = 2;
            assert_eq!(eph.position(toe).unwrap().variance, 4.85 * 4.85, "{id}");
        }
    }

    /// Outcome rule 7. Source: the printed lines of `sisa_index`, `src/rinex.c:226-241`.
    /// Every edge of the four ranges: the value of the edge and the next value.
    #[test]
    fn sisa_index_follows_the_c_ranges() {
        let cases = [
            (0.0, 0),
            (0.01, 1),
            (0.49, 49),
            (0.50, 50),
            (0.52, 51),
            (0.98, 74),
            (1.00, 75),
            (1.04, 76),
            (1.96, 99),
            (2.00, 100),
            (2.16, 101),
            (6.00, 125),
            (6.01, 255),
            (-0.01, 255),
            (f64::NAN, 255),
            (f64::INFINITY, 255),
            (f64::NEG_INFINITY, 255),
        ];
        for (value, index) in cases {
            assert_eq!(sisa_index(value), index, "{value}");
        }
    }

    /// Source: `var_uraeph`, `src/ephemeris.c:120-125`: `SQR(ura*0.01)`,
    /// `SQR(0.5+(ura- 50)*0.02)`, `SQR(1.0+(ura- 75)*0.04)`, `SQR(2.0+(ura-100)*0.16)` and
    /// `SQR(STD_GAL_NAPA)` (500 m) above 125. Expected values worked out by hand.
    #[test]
    fn sisa_variance_follows_the_c_ranges() {
        let cases = [
            (0, 0.0),
            (49, 0.49 * 0.49),
            (50, 0.5 * 0.5),
            (74, 0.98 * 0.98),
            (75, 1.0),
            (99, 1.96 * 1.96),
            (100, 4.0),
            (125, 36.0),
            (126, 250_000.0),
            (255, 250_000.0),
        ];
        for (index, variance) in cases {
            let got = sisa_variance(index);
            assert!((got - variance).abs() < 1e-9, "{index}: {got}");
        }
    }

    fn galileo_record(id: i32, toe: Time, ttr: Time, code: i32) -> Ephemeris {
        let mut eph = with_satellite(plain(5, id, toe, ttr), "E05");
        eph.code = code;
        eph
    }

    const INAV: i32 = 517;
    const FNAV: i32 = 258;

    /// Outcome rule 2, source `seleph`, `src/ephemeris.c:454-460`: a Galileo record with
    /// `toe` equal to the time or after it is skipped; a record 1 s before is chosen,
    /// although the record at the time is nearer. A GPS record with `toe` equal to the
    /// time is chosen (the test is for Galileo only).
    #[test]
    fn galileo_record_at_the_time_is_skipped() {
        let time = week_time(100_000.0);
        let at = galileo_record(1, time, week_time(10.0), INAV);
        let before = galileo_record(2, time + (-1.0), week_time(20.0), INAV);
        let after = galileo_record(3, time + 1.0, week_time(30.0), INAV);
        let galileo = sat_of("E05");
        let nav = Navigation::new(vec![at.clone(), before.clone(), after.clone()], None);
        assert_eq!(nav.select(galileo, time).unwrap().iode, 2);
        let nav = Navigation::new(vec![at, after], None);
        assert!(nav.select(galileo, time).is_none());
        let nav = Navigation::new(vec![plain(5, 1, time, time)], None);
        assert!(nav.select(gps(5), time).is_some());
    }

    /// Outcome rule 2, source `seleph`, `src/ephemeris.c:442-446` and `460` with
    /// `src/rtklib.h:262-267`: the largest `|toe - time|` of a candidate is Galileo
    /// 14400 s, BeiDou 21601 s, QZSS and NavIC 7201 s. Each limit is tested at the
    /// limit and 1 s above; the three limits differ, so a wrong table gives another result.
    #[test]
    fn select_limit_of_each_system() {
        let time = week_time(300_000.0);
        let cases = [
            ("E05", 14400.0, "Galileo"),
            ("C06", 21601.0, "BeiDou"),
            ("J01", 7201.0, "QZSS"),
            ("I05", 7201.0, "NavIC"),
        ];
        for (id, limit, name) in cases {
            for sign in [-1.0, 1.0] {
                if id == "E05" && sign > 0.0 {
                    continue; // a Galileo record after the time is never chosen
                }
                for (offset, found) in [(limit, true), (limit + 1.0, false)] {
                    let toe = time + sign * offset;
                    let eph = with_satellite(plain(5, 1, toe, toe), id);
                    let nav = Navigation::new(vec![eph], None);
                    assert_eq!(
                        nav.select(sat_of(id), time).is_some(),
                        found,
                        "{name} {}",
                        sign * offset
                    );
                }
            }
        }
    }

    /// Outcome rule 2, source `seleph`, `src/ephemeris.c:462` (`t<=tmin`): on equal
    /// distances the later record of the sorted list wins. BeiDou: two `toe` at equal
    /// distance on both sides. Galileo: two records with the same `toe`, one I/NAV and
    /// one F/NAV with the same `ttr` and `iode`: the F/NAV record sorts later (`cmpeph`,
    /// `src/rtkcmn.c:2964-2967`) and wins, for both orders of the input.
    #[test]
    fn select_on_a_tie_picks_the_later_record_of_the_other_systems() {
        let time = week_time(300_000.0);
        for (ttr_before, ttr_after, expected) in [(10.0, 20.0, 2), (20.0, 10.0, 1)] {
            let before = with_satellite(plain(5, 1, time + (-100.0), week_time(ttr_before)), "C06");
            let after = with_satellite(plain(5, 2, time + 100.0, week_time(ttr_after)), "C06");
            let nav = Navigation::new(vec![before, after], None);
            assert_eq!(nav.select(sat_of("C06"), time).unwrap().iode, expected);
        }
        let toe = time + (-100.0);
        let inav = galileo_record(7, toe, week_time(10.0), INAV);
        let fnav = galileo_record(7, toe, week_time(10.0), FNAV);
        for records in [vec![inav.clone(), fnav.clone()], vec![fnav, inav]] {
            let nav = Navigation::new(records, None);
            assert_eq!(nav.ephemerides().len(), 2);
            assert_eq!(nav.select(sat_of("E05"), time).unwrap().code, FNAV);
        }
    }

    /// Outcome rule 4, source `cmpeph`, `src/rtkcmn.c:2961-2969` and `uniqeph`,
    /// `src/rtkcmn.c:2988-2992`: two Galileo records with the same `toe` and `iode`, one
    /// I/NAV and one F/NAV, are both kept. They sort by `ttr`, so the earlier `ttr`
    /// comes first (the F/NAV record first when it has the earlier `ttr`); on equal `ttr`
    /// the I/NAV record comes first. The input order does not change the result.
    #[test]
    fn galileo_inav_and_fnav_are_both_kept_in_order() {
        let toe = week_time(5000.0);
        for (inav_ttr, fnav_ttr, first) in
            [(20.0, 10.0, FNAV), (10.0, 20.0, INAV), (10.0, 10.0, INAV)]
        {
            let inav = galileo_record(7, toe, week_time(inav_ttr), INAV);
            let fnav = galileo_record(7, toe, week_time(fnav_ttr), FNAV);
            for records in [vec![inav.clone(), fnav.clone()], vec![fnav, inav]] {
                let nav = Navigation::new(records, None);
                let codes: Vec<i32> = nav.ephemerides().iter().map(|e| e.code).collect();
                let second = if first == INAV { FNAV } else { INAV };
                assert_eq!(codes, vec![first, second], "ttr {inav_ttr} {fnav_ttr}");
            }
        }
    }

    /// Outcome rule 4: two records of one GPS satellite with the same `toe` and `iode`
    /// are duplicates; the one with the earlier `ttr` stays, for both orders of the
    /// input (the code bits of GPS are not part of the key).
    #[test]
    fn gps_duplicate_keeps_the_earlier_ttr() {
        let toe = week_time(5000.0);
        let early = plain(5, 1, toe, week_time(10.0));
        let mut late = plain(5, 1, toe, week_time(20.0));
        late.code = 3;
        for records in [vec![early.clone(), late.clone()], vec![late, early.clone()]] {
            let nav = Navigation::new(records, None);
            assert_eq!(nav.ephemerides(), core::slice::from_ref(&early));
        }
    }

    /// Outcome rule 4, known difference D11. The records A (satellite 5, `ttr` 100),
    /// B (satellite 6, `ttr` 100) and A2 (satellite 5, `ttr` 101) sort as A, B, A2.
    /// C `uniqeph` compares A2 with the last kept record B, so it keeps all three
    /// (`src/rtkcmn.c:2980-2993`); this code removes A2. A record with another `iode`
    /// stays (it is not a duplicate). `insert` of the earlier twin after the later one
    /// leaves the earlier one; `insert` of the later one changes nothing.
    #[test]
    fn d11_removes_a_twin_that_is_not_next_to_its_pair() {
        let toe = week_time(5000.0);
        let a = plain(5, 1, toe, week_time(100.0));
        let b = plain(6, 2, toe, week_time(100.0));
        let a2 = plain(5, 1, toe, week_time(101.0));
        let other_iode = plain(5, 9, toe, week_time(102.0));
        let nav = Navigation::new(
            vec![a2.clone(), other_iode.clone(), b.clone(), a.clone()],
            None,
        );
        assert_eq!(
            nav.ephemerides(),
            &[a.clone(), b.clone(), other_iode.clone()]
        );

        let mut nav = Navigation::new(vec![a2.clone(), b.clone()], None);
        nav.insert(a.clone());
        assert_eq!(nav.ephemerides(), &[a.clone(), b.clone()]);
        nav.insert(a2);
        assert_eq!(nav.ephemerides(), &[a, b]);
    }

    /// Known difference D11 on real records of the navigation file
    /// `testdata/rinex/STR100AUS_R_20263000000_01D_MN.rnx`: E23 has two I/NAV records for
    /// `toe` 00:30:00 (GPS time 1800 s of the day) with IODnav 37, file lines 689 and 713,
    /// 1 s apart in `ttr` (`testdata/reference/commands.txt`, section 9 (b)). C keeps
    /// both, because records of other satellites sort between them; this code keeps the
    /// one of line 689, which has the earlier `ttr`.
    #[test]
    fn d11_on_the_twins_of_the_navigation_file() {
        let case = STR1_CASES.iter().find(|c| c.satellite == "E23").unwrap();
        let all: Vec<Ephemeris> = case.records.iter().map(|r| decode(r)).collect();
        let twins: Vec<&Ephemeris> = all
            .iter()
            .filter(|e| e.iode == 37 && e.code == INAV)
            .collect();
        assert_eq!(twins.len(), 2);
        assert_eq!(twins[1].ttr - twins[0].ttr, 1.0);
        // the twins differ only in `ttr` and the group delay (file data fields 25 to 27)
        let mut same = twins[1].clone();
        same.ttr = twins[0].ttr;
        same.group_delay = twins[0].group_delay;
        assert_eq!(&same, twins[0]);
        assert_ne!(twins[1].group_delay, twins[0].group_delay);
        let nav = Navigation::new(all.clone(), None);
        let kept: Vec<&Ephemeris> = nav
            .ephemerides()
            .iter()
            .filter(|e| e.iode == 37 && e.code == INAV)
            .collect();
        assert_eq!(kept, vec![twins[0]]);
        assert_eq!(nav.ephemerides().len(), all.len() - 1);
    }

    /// Outcome rule 6. For a mix of real records (all records of `STR1_CASES`, with twin
    /// pairs) and made-up duplicates: `Navigation::new` of all records, a chain of
    /// `insert` calls in the input order, in the reverse order and in an interleaved
    /// order, and `merge` of two parts in both directions give the same list.
    #[test]
    fn insert_and_merge_give_the_list_of_new() {
        let mut all: Vec<Ephemeris> = Vec::new();
        for case in &STR1_CASES {
            all.extend(case.records.iter().map(|r| decode(r)));
        }
        // duplicates: a later copy (ttr + 5 s) of three records and an exact copy
        for index in [0, 7, 20] {
            let mut late = all[index].clone();
            late.ttr = late.ttr + 5.0;
            all.push(late);
        }
        all.push(all[3].clone());
        let toe = week_time(5000.0);
        all.push(plain(5, 1, toe, week_time(10.0)));
        all.push(plain(5, 1, toe, week_time(20.0)));
        let expected = Navigation::new(all.clone(), None);
        assert!(expected.ephemerides().len() < all.len());

        let by_insert = |records: &[Ephemeris]| {
            let mut nav = Navigation::new(Vec::new(), None);
            for record in records {
                nav.insert(record.clone());
            }
            nav
        };
        let mut reversed = all.clone();
        reversed.reverse();
        let mut interleaved: Vec<Ephemeris> = all.iter().step_by(2).cloned().collect();
        interleaved.extend(all.iter().skip(1).step_by(2).cloned());
        for order in [&all, &reversed, &interleaved] {
            assert_eq!(by_insert(order).ephemerides(), expected.ephemerides());
        }
        let (first, second) = all.split_at(all.len() / 2);
        let mut a = Navigation::new(first.to_vec(), None);
        a.merge(Navigation::new(second.to_vec(), None));
        assert_eq!(a.ephemerides(), expected.ephemerides());
        let mut b = Navigation::new(second.to_vec(), None);
        b.merge(Navigation::new(first.to_vec(), None));
        assert_eq!(b.ephemerides(), expected.ephemerides());
    }

    /// Two records with equal sort keys and equal duplicate keys but another `f0`: the
    /// one that is given first stays, for `insert`, `merge` and `Navigation::new`. The
    /// rustdoc of `Navigation::new` states this rule. The two records differ in a field
    /// that is not part of a key, so the test sees which one stays.
    #[test]
    fn equal_keys_keep_the_record_that_was_given_first() {
        let toe = week_time(5000.0);
        let first = plain(5, 1, toe, week_time(10.0));
        let mut second = first.clone();
        second.f0 = 1.0e-4;
        assert_ne!(first, second);
        for (a, b) in [(&first, &second), (&second, &first)] {
            let mut nav = Navigation::new(Vec::new(), None);
            nav.insert(a.clone());
            nav.insert(b.clone());
            assert_eq!(nav.ephemerides(), core::slice::from_ref(a));
            let by_new = Navigation::new(vec![a.clone(), b.clone()], None);
            assert_eq!(by_new.ephemerides(), core::slice::from_ref(a));
            let mut merged = Navigation::new(vec![a.clone()], None);
            merged.merge(Navigation::new(vec![b.clone()], None));
            assert_eq!(merged.ephemerides(), core::slice::from_ref(a));
        }
    }

    /// Outcome rule 6, source `readobsnav`, `src/postpos.c:749-770`, and `decode_navh`,
    /// `src/rinex.c:530-553`: the files are read in order and the parameters of a later
    /// header overwrite the earlier ones; a file without parameters leaves them. So
    /// `other` replaces the parameters of `self` when it has some, and `self` keeps its
    /// own when `other` has none.
    #[test]
    fn merge_takes_the_klobuchar_parameters_of_the_last_file_that_has_them() {
        let first = Klobuchar::DEFAULT;
        let second = Klobuchar {
            alpha: [1.0e-8, 2.0e-8, 3.0e-8, 4.0e-8],
            beta: [1.0e5, 2.0e5, 3.0e5, 4.0e5],
        };
        let merged = |own: Option<Klobuchar>, other: Option<Klobuchar>| {
            let mut nav = Navigation::new(Vec::new(), own);
            nav.merge(Navigation::new(Vec::new(), other));
            nav.klobuchar().copied()
        };
        assert_eq!(merged(Some(first), Some(second)), Some(second));
        assert_eq!(merged(Some(first), None), Some(first));
        assert_eq!(merged(None, Some(second)), Some(second));
        assert_eq!(merged(None, None), None);
    }

    /// Outcome rule 8, source `gettgd`, `src/pntpos.c:89-92`: the group delay is the one
    /// of the first record of the satellite in the sorted list, not of the record that
    /// `seleph` chose. G05 has two records (TGD 1e-8 s with the earlier `ttr`, 2e-8 s
    /// with the later one); at the `toe` of the later one it is chosen, and the state has
    /// the group delay of the earlier one. A record of G06 with an even earlier `ttr`
    /// has another delay and must not be taken (the first record of the list is not the
    /// first of the satellite). Records of a Galileo satellite give the same rule for
    /// the Galileo variant. A record that is inserted with an earlier `ttr` becomes the
    /// first one.
    #[test]
    fn group_delay_comes_from_the_first_record_of_the_satellite() {
        let toe_a = week_time(100_000.0);
        let toe_b = week_time(103_600.0);
        let with_delay = |mut eph: Ephemeris, delay: f64| {
            eph.group_delay = GroupDelay::Tgd(delay);
            eph
        };
        let first = with_delay(plain(5, 1, toe_a, week_time(10.0)), 1e-8);
        let second = with_delay(plain(5, 2, toe_b, week_time(20.0)), 2e-8);
        let other_sat = with_delay(plain(6, 3, toe_a, week_time(5.0)), 3e-8);
        let mut nav = Navigation::new(vec![second, other_sat, first], None);
        assert_eq!(nav.ephemerides()[0].satellite, gps(6));
        let state = nav.satellite_state(gps(5), toe_b, 2.0e7).unwrap();
        assert_eq!(nav.select(gps(5), toe_b).unwrap().iode, 2);
        assert_eq!(state.group_delay, GroupDelay::Tgd(1e-8));
        let earlier = with_delay(plain(5, 4, toe_a, week_time(1.0)), 4e-8);
        nav.insert(earlier);
        let state = nav.satellite_state(gps(5), toe_b, 2.0e7).unwrap();
        assert_eq!(state.group_delay, GroupDelay::Tgd(4e-8));

        // Galileo: the first record has other BGD values than the chosen one
        let delay = |a: f64, b: f64| GroupDelay::Galileo {
            e1_e5a: a,
            e1_e5b: b,
        };
        let mut e_first = galileo_record(1, toe_a, week_time(10.0), INAV);
        e_first.group_delay = delay(1e-9, 2e-9);
        let mut e_second = galileo_record(2, toe_b + (-1.0), week_time(20.0), FNAV);
        e_second.group_delay = delay(3e-9, 0.0);
        let nav = Navigation::new(vec![e_second, e_first], None);
        let state = nav.satellite_state(sat_of("E05"), toe_b, 2.0e7).unwrap();
        assert_eq!(nav.select(sat_of("E05"), toe_b).unwrap().iode, 2);
        assert_eq!(state.group_delay, delay(1e-9, 2e-9));
    }

    /// Outcome rule 9. The records are copied from the navigation file; `svh` is the
    /// value of the file (`data[24]`, `decode_eph`, `src/rinex.c:1234`, `1259`, `1282`,
    /// `1294`). E14: line 829 (I/NAV) has 130, line 877 (F/NAV) has 16; J04 has 16, J09
    /// has 55, J02 has 1 (file lines 117, 101, 77); G15 has 63 (line 19493). The health
    /// is the value of the selected record, no rule is applied to it.
    #[test]
    fn health_is_the_value_of_the_file() {
        let state_of = |records: &[&Record], id: &str| {
            let case = STR1_CASES.iter().find(|c| c.satellite == id).unwrap();
            let epoch = Time::from_calendar(case.epoch).unwrap();
            navigation_of(records)
                .satellite_state(sat_of(id), epoch, case.pr)
                .unwrap()
        };
        assert_eq!(state_of(&[&L829], "E14").health, 130);
        assert_eq!(state_of(&[&L877], "E14").health, 16);
        assert_eq!(state_of(&[&L117], "J04").health, 16);
        assert_eq!(state_of(&[&L101], "J09").health, 55);
        assert_eq!(state_of(&[&L77], "J02").health, 1);
        let g15 = decode(&L19493);
        assert_eq!(g15.satellite, gps(15));
        let nav = Navigation::new(vec![g15.clone()], None);
        assert_eq!(
            nav.satellite_state(gps(15), g15.toe, 2.2e7).unwrap().health,
            63
        );
    }

    /// Source: `ephpos`, `src/ephemeris.c:567-568` and `587-589`: the velocity and the
    /// clock drift are the differences of the values at the transmission time and 1 ms
    /// later, divided by 1 ms. A GPS record with a circular orbit in the equator plane
    /// (`e = 0`, `i0 = 0`, no corrections, `omg = m0 = omg0 = toes = 0`) and `toe` at
    /// the transmission time moves on a circle in ECEF with the angular rate
    /// `n - OMGE`, `n = sqrt(MU_GPS / a^3)`, from the x axis in the +y direction. The
    /// velocity is `a * (n - OMGE)` along +y, worked out by hand; the 1 ms difference
    /// adds at most `0.5 * a * (n - OMGE)^2 * 1e-3` = 7e-5 m/s. The clock has `f0` and
    /// `f1` only, so the drift is `f1` (`e = 0`, so the relativity term is 0).
    #[test]
    fn velocity_and_clock_drift_are_one_millisecond_differences() {
        let toe = week_time(100_000.0);
        let mut eph = plain(5, 1, toe, toe);
        eph.e = 0.0;
        eph.i0 = 0.0;
        eph.omg = 0.0;
        eph.m0 = 0.0;
        eph.omg0 = 0.0;
        eph.f0 = 1.0e-4;
        eph.f1 = 5.0e-12;
        let nav = Navigation::new(vec![eph.clone()], None);
        // the transmission time is `toe` when the clock bias is taken into account:
        // t = toe - dt, so use the time that gives `toe` exactly
        let dt = eph.clock_bias(toe);
        let state = nav.satellite_state(gps(5), toe + dt, 0.0).unwrap();
        let n = (3.9860050E14_f64 / (eph.a * eph.a * eph.a)).sqrt();
        let speed = eph.a * (n - OMGE);
        // the position is on the x axis at the transmission time (within the clock step)
        let rate = n - OMGE;
        let angle = rate * (state.transmit_time - toe);
        let want = [-speed * angle.sin(), speed * angle.cos(), 0.0];
        for (got, want) in state.velocity.iter().zip(&want) {
            assert!((got - want).abs() < 1e-3, "{got} {want}");
        }
        assert!(
            (state.clock_drift - eph.f1).abs() < 1e-14,
            "{}",
            state.clock_drift
        );
    }

    /// `satposs` selects the record with `teph` (`src/ephemeris.c:818`, `825`) and takes the
    /// transmission time from the observation time. Two GPS records of one satellite with
    /// `toe` 2 h apart and different mean anomalies: the selection time at the first and
    /// the time at the second gives the state of the first record, which is the state that
    /// a store with the first record only gives for that time; the second record would
    /// give another state.
    #[test]
    fn satellite_state_at_selects_with_the_selection_time() {
        let toe_a = week_time(100_000.0);
        let toe_b = week_time(107_200.0);
        let first = plain(5, 1, toe_a, toe_a);
        let mut second = plain(5, 2, toe_b, toe_b);
        second.m0 = 2.0;
        let both = Navigation::new(vec![first.clone(), second], None);
        let only_first = Navigation::new(vec![first], None);
        let pr = 2.0e7;
        let state = both.satellite_state_at(gps(5), toe_a + 10.0, toe_b, pr);
        // |toe_a - toe_b| is 7200 s, inside the limit of 7201 s (`src/ephemeris.c:442`)
        let want = only_first.satellite_state(gps(5), toe_b, pr).unwrap();
        assert_eq!(state, Some(want));
        let selected_by_time = both.satellite_state(gps(5), toe_b, pr).unwrap();
        assert!(axis_difference(&want.position, &selected_by_time.position) > 1.0);
        // outside the window of the selection time: no record, even if `time` is inside
        assert_eq!(
            both.satellite_state_at(gps(5), toe_a + 20_000.0, toe_b, pr),
            None
        );
    }

    /// The same for GLONASS (`selgeph` limit 1800 s, `src/ephemeris.c:484`): the time that
    /// selects is at the record, the time of the transmission is 2000 s later.
    #[test]
    fn satellite_state_at_selects_a_glonass_record_with_the_selection_time() {
        let toe = week_time(300_000.0);
        let mut nav = Navigation::new(Vec::new(), None);
        nav.insert_glonass(glonass_plain(5, 1, toe, toe));
        let later = toe + 2000.0;
        assert_eq!(nav.satellite_state(glo(5), later, 2.0e7), None);
        let state = nav.satellite_state_at(glo(5), toe, later, 2.0e7).unwrap();
        let same = nav.satellite_state(glo(5), toe, 2.0e7).unwrap();
        // 2000 s later, the transmission time moves by 2000 s
        assert!((state.transmit_time - same.transmit_time - 2000.0).abs() < 1e-6);
    }

    /// With equal times `satellite_state_at` is `satellite_state`, for every input of the
    /// trace tests of GPS, of the other Kepler systems and of GLONASS.
    #[test]
    fn satellite_state_at_with_equal_times_is_satellite_state() {
        let nav = trace_navigation();
        for c in &CASES {
            let epoch = Time::from_calendar(c.epoch).unwrap();
            let sat = gps(c.prn);
            let state = nav.satellite_state(sat, epoch, c.pr);
            assert!(state.is_some());
            assert_eq!(nav.satellite_state_at(sat, epoch, epoch, c.pr), state);
        }
        for case in &STR1_CASES {
            let nav = navigation_of(case.records);
            let epoch = Time::from_calendar(case.epoch).unwrap();
            let sat = sat_of(case.satellite);
            let state = nav.satellite_state(sat, epoch, case.pr);
            assert!(state.is_some());
            assert_eq!(nav.satellite_state_at(sat, epoch, epoch, case.pr), state);
        }
        for case in &GLONASS_CASES {
            let nav = glonass_navigation_of(case.records);
            let epoch = Time::from_calendar(case.epoch).unwrap();
            let sat = sat_of(case.satellite);
            let state = nav.satellite_state(sat, epoch, case.pr);
            assert!(state.is_some());
            assert_eq!(nav.satellite_state_at(sat, epoch, epoch, case.pr), state);
        }
    }

    // ---- Tests for GLONASS (task RR-51) ----

    /// Version of the stored navigation file (RINEX 3.04, header line `RINEX VERSION / TYPE`).
    const STR1_NAV_VERSION: f64 = 3.04;

    /// Makes a `GlonassEphemeris` from the values of a navigation record, as C
    /// `decode_geph` does (`src/rinex.c:1307-1365`). This is the one owner of the map
    /// in the tests. `toc` is the time of clock as the file writes it (UTC, read as a
    /// time of GPS scale: C `str2time`) and `d` holds `data[0]` to `data[14]` (and to
    /// `data[18]` for a version of 3.05 or later). The steps:
    /// - `toc` is rounded to 15 minutes in its GPS week (`src/rinex.c:1326-1327`);
    /// - `tof` is `data[2]` (RINEX 2) or `data[2]` modulo one day (RINEX 3) on the day of
    ///   the unrounded `toc`, moved to the day of the rounded `toc` by `adjday`
    ///   (`src/rinex.c:1328-1333`);
    /// - `toe` and `tof` go from UTC to GPS time (`src/rinex.c:1335-1336`);
    /// - `iode` comes from the time of the week before the rounding (`src/rinex.c:1339`);
    /// - `taun = -data[0]`, `gamn = data[1]`, position, velocity and acceleration in km
    ///   to m, `svh`, channel and age (`src/rinex.c:1341-1350`);
    /// - a version of 3.05 or later sets `flags`, `dtaun`, `sva` and the high health bit
    ///   (`src/rinex.c:1352-1357`); an older version leaves `None`;
    /// - a channel above 128 loses 256 (`src/rinex.c:1359`).
    fn glonass_of(satellite: Satellite, toc: Time, version: f64, d: &[f64]) -> GlonassEphemeris {
        let (week, tow) = toc.to_gps_week();
        let rounded = Time::from_gps_week(week, ((tow + 450.0) / 900.0).floor() * 900.0).unwrap();
        let day_of_week = (tow / 86400.0).floor();
        let time_of_day = if version <= 2.99 {
            d[2]
        } else {
            d[2] % 86400.0
        };
        let tof = Time::from_gps_week(week, time_of_day + day_of_week * 86400.0)
            .unwrap()
            .adjust_day(rounded);
        let mut svh = d[6] as i32;
        let mut channel = d[10] as i32;
        let (flags, dtaun, sva) = if version >= 3.05 {
            svh |= (d[18] as i32) << 1;
            (Some(d[15] as i32), Some(d[16]), Some(d[17] as i32))
        } else {
            (None, None, None)
        };
        if channel > 128 {
            channel -= 256;
        }
        GlonassEphemeris {
            satellite,
            iode: ((tow + 10800.0) % 86400.0 / 900.0 + 0.5) as i32,
            channel,
            svh: svh as u32,
            sva,
            age: d[14] as i32,
            flags,
            toe: rounded.utc_to_gps(),
            tof: tof.utc_to_gps(),
            position: [d[3] * 1e3, d[7] * 1e3, d[11] * 1e3],
            velocity: [d[4] * 1e3, d[8] * 1e3, d[12] * 1e3],
            acceleration: [d[5] * 1e3, d[9] * 1e3, d[13] * 1e3],
            taun: -d[0],
            gamn: d[1],
            dtaun,
        }
    }

    /// Makes a `GlonassEphemeris` from the 4 lines of a record of the stored file.
    fn decode_glonass(record: &GlonassRecord) -> GlonassEphemeris {
        let (satellite, toc, data) = record_values(&record.lines);
        glonass_of(satellite, toc, STR1_NAV_VERSION, &data)
    }

    fn glonass_navigation_of(records: &[&GlonassRecord]) -> Navigation {
        let mut nav = Navigation::new(Vec::new(), None);
        for record in records {
            nav.insert_glonass(decode_glonass(record));
        }
        nav
    }

    fn glo(prn: u8) -> Satellite {
        Satellite::new(System::Glonass, prn).unwrap()
    }

    /// A GLONASS record for the tests of rules. `id` is stored in `iode`. The orbit and the
    /// other values are those of the file record R15 at 00:15 (file lines 133 to 136),
    /// mapped by `decode_glonass`; the satellite, `iode`, `toe`, `tof` and the channel
    /// (1) are set by the arguments, and `taun` and `gamn` are 0, so that a test of
    /// the clock sets the values it needs.
    fn glonass_plain(prn: u8, id: i32, toe: Time, tof: Time) -> GlonassEphemeris {
        GlonassEphemeris {
            satellite: glo(prn),
            iode: id,
            channel: 1,
            toe,
            tof,
            taun: 0.0,
            gamn: 0.0,
            ..decode_glonass(&L133)
        }
    }

    fn glonass_ids(nav: &Navigation) -> Vec<i32> {
        nav.glonass_ephemerides().iter().map(|e| e.iode).collect()
    }

    /// The map of `glonass_of` on the first record of the stored file, worked out by hand
    /// from the C lines. R15, file lines 133 to 136: time of clock 00:15:00, `data[2]` =
    /// 172800 (Tuesday 00:00:00 of the week, so `tof` is the day start), the week
    /// time of `toc` is 173700 s. `toe` is 00:15:00 and `tof` 00:00:00 plus the 18 leap
    /// seconds of 2026; `iode` is (173700 + 10800) mod 86400 / 900 = 13 (11700 / 900);
    /// `taun` is minus the first value; km become m; the channel is `data[10]` = 0 (R15,
    /// line 135); R14 (lines 149 to 152) has -7 and R17 (lines 137 to 140) has 4.
    #[test]
    fn glonass_record_fields_follow_decode_geph() {
        let r15 = decode_glonass(&L133);
        let toc = Time::from_calendar([2026.0, 10.0, 27.0, 0.0, 15.0, 0.0]).unwrap();
        let midnight = Time::from_calendar([2026.0, 10.0, 27.0, 0.0, 0.0, 0.0]).unwrap();
        assert_eq!(r15.satellite, glo(15));
        assert_eq!(r15.toe - toc, 18.0);
        assert_eq!(r15.tof - midnight, 18.0);
        assert_eq!(r15.iode, 13);
        assert_eq!(r15.taun, -5.088094621897E-05);
        assert_eq!(r15.gamn, -0.0);
        assert_eq!(
            r15.position,
            [
                -1.739834082031E+04 * 1e3,
                1.591049316406E+04 * 1e3,
                -9.738991210938E+03 * 1e3
            ]
        );
        assert_eq!(r15.velocity[0], -1.076172828674E+00 * 1e3);
        assert_eq!(r15.acceleration[2], -9.313225746155E-10 * 1e3);
        assert_eq!((r15.svh, r15.channel, r15.age), (0, 0, 0));
        assert_eq!((r15.sva, r15.flags, r15.dtaun), (None, None, None));
        assert_eq!(decode_glonass(&L149).channel, -7);
        assert_eq!(decode_glonass(&L137).channel, 4);
        // the record of the next toc: 00:45:00, `data[2]` = 174600 is 00:30:00 of the day
        // (174600 - 2 * 86400 = 1800)
        let next = decode_glonass(&L569);
        assert_eq!(next.toe - r15.toe, 1800.0);
        assert_eq!(next.iode, 15);
        // the values for a file of version 3.05 or later and the channel above 128
        let mut data = vec![0.0; 19];
        data[10] = 254.0;
        data[15] = 3.0;
        data[16] = 2.0e-9;
        data[17] = 4.0;
        data[18] = 1.0;
        let late = glonass_of(glo(5), toc, 3.05, &data);
        assert_eq!(late.channel, -2);
        assert_eq!(late.svh, 2);
        assert_eq!(
            (late.flags, late.dtaun, late.sva),
            (Some(3), Some(2.0e-9), Some(4))
        );
        assert_eq!(glonass_of(glo(5), toc, 3.04, &data).svh, 0);
    }

    /// The orbit of C `geph2pos` written once more in the test from the printed C lines
    /// (`deq` `src/ephemeris.c:295-311`, `glorbit` 313-323 and `geph2pos` 372-380), with
    /// the step `step` in place of `TSTEP` (60 s in C). It uses `sqrt`, `+`, `-`, `*` and
    /// `/` only.
    fn c_orbit(eph: &GlonassEphemeris, time: Time, step: f64) -> [f64; 3] {
        fn deq(x: &[f64; 6], acc: &[f64; 3]) -> [f64; 6] {
            let r2 = x[0] * x[0] + x[1] * x[1] + x[2] * x[2];
            let r3 = r2 * r2.sqrt();
            let omg2 = 7.292115E-5_f64 * 7.292115E-5_f64;
            if r2 <= 0.0 {
                return [0.0; 6];
            }
            let a = 1.5 * 1.0826257E-3 * 3.9860044E14 * (6378136.0_f64 * 6378136.0) / r2 / r3;
            let b = 5.0 * x[2] * x[2] / r2;
            let c = -3.9860044E14 / r3 - a * (1.0 - b);
            [
                x[3],
                x[4],
                x[5],
                (c + omg2) * x[0] + 2.0 * 7.292115E-5 * x[4] + acc[0],
                (c + omg2) * x[1] - 2.0 * 7.292115E-5 * x[3] + acc[1],
                (c - 2.0 * a) * x[2] + acc[2],
            ]
        }
        fn glorbit(t: f64, x: &mut [f64; 6], acc: &[f64; 3]) {
            let k1 = deq(x, acc);
            let w1: [f64; 6] = core::array::from_fn(|i| x[i] + k1[i] * t / 2.0);
            let k2 = deq(&w1, acc);
            let w2: [f64; 6] = core::array::from_fn(|i| x[i] + k2[i] * t / 2.0);
            let k3 = deq(&w2, acc);
            let w3: [f64; 6] = core::array::from_fn(|i| x[i] + k3[i] * t);
            let k4 = deq(&w3, acc);
            for (i, xi) in x.iter_mut().enumerate() {
                *xi += (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]) * t / 6.0;
            }
        }
        let mut t = time - eph.toe;
        let mut x: [f64; 6] = core::array::from_fn(|i| {
            if i < 3 {
                eph.position[i]
            } else {
                eph.velocity[i - 3]
            }
        });
        let mut tt = if t < 0.0 { -step } else { step };
        while t.abs() > 1E-9 {
            if t.abs() < step {
                tt = t;
            }
            glorbit(tt, &mut x, &eph.acceleration);
            t -= tt;
        }
        [x[0], x[1], x[2]]
    }

    /// Largest difference of one axis (m) of two positions.
    fn axis_difference(a: &[f64; 3], b: &[f64; 3]) -> f64 {
        a.iter()
            .zip(b)
            .map(|(x, y)| (x - y).abs())
            .fold(0.0, f64::max)
    }

    /// Outcome rules 1 and 2. Expected values: the lines `4 satposs` of
    /// `testdata/reference/spp_multi_str1_trace.txt` named in `str1_data.rs`, made by the
    /// C chain `satposs`, `ephclk`, `selgeph`, `geph2clk`, `satpos`, `ephpos` and
    /// `geph2pos`. The records are copied from the navigation file and mapped as C
    /// `decode_geph` does. The cases: R14 before the `toe` of its record (about -918 s,
    /// 15 full steps and a short one), R15 after it (about +162 s), R17 18 s before it
    /// (one short backward step), R15 12 s after it (one short forward step) and R15 at
    /// 00:30:30, where the record of 00:45 is chosen (about -888 s). The transmission
    /// time has a fraction, so no case has a time difference that is a multiple of 60 s.
    /// Each case also holds the other record: it is not chosen, and its position at the
    /// same time is at least 0.1 m away from the trace line (the cases give 0.4 to 2.2 m, the
    /// bound is 1e-3 m), so a wrong choice would show.
    #[test]
    fn glonass_state_matches_the_c_trace() {
        let mut worst = [0.0_f64; 3];
        for case in &GLONASS_CASES {
            let nav = glonass_navigation_of(case.records);
            let epoch = Time::from_calendar(case.epoch).unwrap();
            let sat = sat_of(case.satellite);
            let eph = nav.select_glonass(sat, epoch).unwrap();
            let state = nav.satellite_state(sat, epoch, case.pr).unwrap();
            let t = state.transmit_time - eph.toe;
            let what = |name: &str| format!("{} line {} {name}", case.satellite, case.trace_line);
            println!(
                "{} trace line {}: toe {} s from the transmission time",
                case.satellite, case.trace_line, -t
            );
            assert!((t % 60.0).abs() > 1e-3 && (t % 60.0).abs() < 60.0 - 1e-3);
            let position = axis_difference(&state.position, &case.rs);
            let clock = (state.clock_bias * 1e9 - case.dts).abs();
            let variance = (state.variance - case.var).abs();
            println!("  position {position:e} m, dts {clock:e} ns, var {variance:e}");
            worst[0] = worst[0].max(position);
            worst[1] = worst[1].max(clock);
            worst[2] = worst[2].max(variance);
            assert!(position <= POSITION_BOUND, "{}", what("rs"));
            assert!(clock <= CLOCK_BOUND, "{}", what("dts"));
            assert!(variance <= VARIANCE_BOUND, "{}", what("var"));
            let dt = eph.clock_bias(epoch + (-case.pr / CLIGHT));
            assert!((dt - case.dt).abs() <= 5e-10 + 1e-15, "{}", what("dt"));
            assert!(
                (state.transmit_time.frac() - case.time).abs() <= 5e-10 + 1e-12,
                "{}",
                what("time")
            );
            assert_eq!(state.health, 0);
            assert_eq!(state.group_delay, GroupDelay::Glonass { dtaun: None });

            // the other record gives another position at the same time
            let others: Vec<GlonassEphemeris> = case
                .records
                .iter()
                .map(|r| decode_glonass(r))
                .filter(|e| e.toe != eph.toe)
                .collect();
            assert_eq!(others.len(), 1);
            let wrong = others[0].position(state.transmit_time).position;
            let wrong_by = axis_difference(&wrong, &case.rs);
            println!("  the other record is {wrong_by:e} m away");
            assert!(wrong_by > 100.0 * POSITION_BOUND, "{}", what("other"));
        }
        println!(
            "largest differences: position {:e} m, dts {:e} ns, var {:e}",
            worst[0], worst[1], worst[2]
        );
    }

    /// Outcome rule 2. The steps of C are 60 s and a last short step, forward or back. The
    /// test uses a record of the file (R15, line 133) and the orbit of the test transcription
    /// `c_orbit`: 120 s are two full steps, 90 s and -90 s have a short step of 30 s, 12 s
    /// and -18 s are one short step. The trace has no time difference of exactly 120 s (its
    /// times have a fraction), so this expected value is the transcription of the C lines,
    /// not a trace value. The values are equal to the last bit: the orbit uses `+`, `-`,
    /// `*`, `/` and `sqrt` only. A single step of 120 s or steps of 30 s give another result
    /// (the difference is below the bound of the trace tests, so the test compares the bits).
    #[test]
    fn glonass_orbit_uses_steps_of_60_seconds() {
        let eph = decode_glonass(&L133);
        for offset in [120.0, -120.0, 90.0, -90.0, 12.0, -18.0, 60.0, 600.0, 0.0] {
            let got = eph.position(eph.toe + offset).position;
            let want = c_orbit(&eph, eph.toe + offset, 60.0);
            assert_eq!(got, want, "offset {offset}");
        }
        assert_eq!(eph.position(eph.toe).position, eph.position);
        let two_steps = eph.position(eph.toe + 120.0).position;
        let one_step = c_orbit(&eph, eph.toe + 120.0, 120.0);
        let steps_of_30 = c_orbit(&eph, eph.toe + 120.0, 30.0);
        assert_ne!(two_steps, one_step);
        assert_ne!(two_steps, steps_of_30);
        println!(
            "120 s: one step of 120 s differs by {:e} m, steps of 30 s by {:e} m",
            axis_difference(&two_steps, &one_step),
            axis_difference(&two_steps, &steps_of_30)
        );
    }

    /// Outcome rule 3, source `selgeph`, `src/ephemeris.c:484-486` with
    /// `MAXDTOE_GLO` 1800 (`src/rtklib.h:266`): the candidate has `|toe - time|` of at most
    /// 1800 s, not 1801 s. The limit is the same before and after `toe`. A record of
    /// another satellite that is nearer is ignored, and a satellite of another system
    /// gives `None`.
    #[test]
    fn glonass_select_limit_is_1800_seconds() {
        let time = week_time(300_000.0);
        for (offset, found) in [
            (-1800.0, true),
            (1800.0, true),
            (-1800.5, false),
            (1800.5, false),
            (-1801.0, false),
        ] {
            let toe = time + offset;
            let nav = {
                let mut nav = Navigation::new(Vec::new(), None);
                nav.insert_glonass(glonass_plain(5, 1, toe, toe));
                nav.insert_glonass(glonass_plain(6, 2, time, time));
                nav
            };
            assert_eq!(
                nav.select_glonass(glo(5), time).is_some(),
                found,
                "{offset}"
            );
            assert_eq!(nav.select_glonass(glo(6), time).unwrap().iode, 2);
        }
        let mut nav = Navigation::new(Vec::new(), None);
        nav.insert_glonass(glonass_plain(5, 1, time, time));
        assert!(nav.select_glonass(gps(5), time).is_none());
        assert!(nav.select_glonass(glo(7), time).is_none());
    }

    /// Outcome rule 3, source `selgeph`, `src/ephemeris.c:486` (`t<=tmin`): the nearest
    /// `toe` wins, and on a tie the later record of the sorted list wins. The sort is by
    /// `tof`, so the later record is the one with the larger `tof`, and the test gives the
    /// larger `tof` to each of the two records in turn.
    #[test]
    fn glonass_select_picks_the_nearest_and_on_a_tie_the_later_record() {
        let time = week_time(300_000.0);
        let rec = |id, offset: f64, tof| glonass_plain(5, id, time + offset, week_time(tof));
        let mut nav = Navigation::new(Vec::new(), None);
        nav.insert_glonass(rec(1, -300.0, 10.0));
        nav.insert_glonass(rec(2, 200.0, 20.0));
        nav.insert_glonass(rec(3, -900.0, 30.0));
        assert_eq!(nav.select_glonass(glo(5), time).unwrap().iode, 2);
        for (tof_before, tof_after, expected) in [(10.0, 20.0, 2), (20.0, 10.0, 1)] {
            let mut nav = Navigation::new(Vec::new(), None);
            nav.insert_glonass(rec(1, -100.0, tof_before));
            nav.insert_glonass(rec(2, 100.0, tof_after));
            assert_eq!(nav.select_glonass(glo(5), time).unwrap().iode, expected);
        }
        // NaN time: no candidate
        assert!(nav.select_glonass(glo(5), time + f64::NAN).is_none());
    }

    /// Outcome rule 4, source `ephclk`, `src/ephemeris.c:536`: a record with
    /// `if (fabs(geph->taun) > 1) return 0;` gives no clock, so no state; `|taun|` = 1 gives
    /// a state. Both signs. The record that the `selgeph` rule picks is the one that is tested: a
    /// second record of the same satellite with a good `taun` is farther away.
    #[test]
    fn glonass_clock_check_rejects_taun_above_one() {
        let time = week_time(300_000.0);
        for (taun, found) in [
            (1.0, true),
            (-1.0, true),
            (1.0 + 1e-12, false),
            (-1.0 - 1e-12, false),
            (0.5, true),
        ] {
            let mut near = glonass_plain(5, 1, time, week_time(10.0));
            near.taun = taun;
            let far = glonass_plain(5, 2, time + 1500.0, week_time(20.0));
            let mut nav = Navigation::new(Vec::new(), None);
            nav.insert_glonass(near);
            nav.insert_glonass(far);
            assert_eq!(
                nav.satellite_state(glo(5), time, 2.0e7).is_some(),
                found,
                "{taun}"
            );
        }
    }

    /// Outcome rule 5, source `cmpgeph` and `uniqgeph`, `src/rtkcmn.c:3008-3033`: the sort is
    /// by whole seconds of `tof` first, then `toe`, then the satellite. Record 1 has the
    /// smaller `toe` and the larger `tof` than record 2, so the order by `toe` would be
    /// 1, 2 and the order of C is 2, 1. Among equal `tof` the smaller `toe` comes first,
    /// and among equal `tof` and `toe` the smaller satellite. The fractions are ignored.
    #[test]
    fn glonass_sort_is_by_tof_toe_and_satellite() {
        let mut nav = Navigation::new(Vec::new(), None);
        for record in [
            glonass_plain(5, 1, week_time(1000.0), week_time(300.0)),
            glonass_plain(5, 2, week_time(2000.0), week_time(100.0)),
            glonass_plain(7, 3, week_time(300.0), week_time(200.0)),
            glonass_plain(6, 4, week_time(400.0), week_time(200.0)),
            glonass_plain(2, 5, week_time(400.0), week_time(200.0)),
            glonass_plain(9, 6, week_time(800.0), week_time(400.1)),
            glonass_plain(8, 7, week_time(700.0), week_time(400.9)),
        ] {
            nav.insert_glonass(record);
        }
        assert_eq!(glonass_ids(&nav), vec![2, 3, 5, 4, 1, 7, 6]);
    }

    /// Known difference K9 for GLONASS (rule R13), source `cmpgeph`, `src/rtkcmn.c:3010-3011`:
    /// C returns `(int)(q1->tof.time - q2->tof.time)` and the same for `toe`, which wraps for
    /// a difference of 2^31 s or more, and `uniqgeph` sorts with `qsort`
    /// (`src/rtkcmn.c:3024`), which is not stable. Records A and B have a `tof` that is
    /// 4000 weeks apart (4000 * 604800 = 2_419_200_000 s); C would cast the difference
    /// to -1_875_767_296 and sort B before A. This code sorts A before B, for the input B,
    /// A. The same holds for two records with an equal `tof` and a `toe` 4000 weeks apart.
    /// Records with equal sort keys and another `svh` keep the order of the input.
    #[test]
    fn glonass_k9_sort_is_stable_and_exact() {
        let far = Time::from_gps_week(1316 + 4000, 0.0).unwrap();
        assert!(far - week_time(0.0) > f64::from(i32::MAX));
        let toe = week_time(100.0);
        let a = glonass_plain(5, 1, toe, week_time(0.0));
        let mut b = glonass_plain(5, 2, toe, far);
        b.svh = 4; // another key, so that B is not a duplicate of A
        for order in [[b.clone(), a.clone()], [a.clone(), b.clone()]] {
            let mut nav = Navigation::new(Vec::new(), None);
            for eph in order {
                nav.insert_glonass(eph);
            }
            assert_eq!(glonass_ids(&nav), vec![1, 2]);
        }
        let c = glonass_plain(6, 3, week_time(0.0), week_time(50.0));
        let d = glonass_plain(6, 4, far, week_time(50.0));
        let mut nav = Navigation::new(Vec::new(), None);
        nav.insert_glonass(d);
        nav.insert_glonass(c);
        assert_eq!(glonass_ids(&nav), vec![3, 4]);

        // equal sort keys (the key does not hold `svh`): the order of the input stays
        let mut e = glonass_plain(7, 5, toe, week_time(60.0));
        e.svh = 4;
        let f = glonass_plain(7, 6, toe, week_time(60.0));
        let mut nav = Navigation::new(Vec::new(), None);
        nav.insert_glonass(e);
        nav.insert_glonass(f);
        assert_eq!(glonass_ids(&nav), vec![5, 6]);
    }

    /// A `GlonassEphemeris` that holds a satellite of another system is never used:
    /// `glonass_channel` and `select_glonass` give `None` for it (C tests the system,
    /// `src/rtkcmn.c:772`), and `satellite_state` of that satellite takes the Kepler list
    /// only, with the group delay of the first Kepler record, not of the record in the
    /// GLONASS list. A GLONASS satellite that has no such record gives no state.
    #[test]
    fn glonass_record_with_another_system_is_not_used() {
        let toe = week_time(100_000.0);
        let mut odd = glonass_plain(5, 1, toe, week_time(10.0));
        odd.satellite = gps(5);
        odd.dtaun = Some(9e-9);
        let mut nav = Navigation::new(Vec::new(), None);
        nav.insert_glonass(odd);
        assert_eq!(nav.glonass_ephemerides().len(), 1);
        assert_eq!(nav.glonass_channel(gps(5)), None);
        assert!(nav.select_glonass(gps(5), toe).is_none());
        assert!(nav.satellite_state(gps(5), toe, 2.0e7).is_none());
        assert!(nav.satellite_state(glo(5), toe, 2.0e7).is_none());
        let mut kepler = plain(5, 2, toe, week_time(10.0));
        kepler.group_delay = GroupDelay::Tgd(1e-8);
        nav.insert(kepler);
        let state = nav.satellite_state(gps(5), toe, 2.0e7).unwrap();
        assert_eq!(state.group_delay, GroupDelay::Tgd(1e-8));
        assert_eq!(nav.glonass_channel(gps(5)), None);
    }

    /// Outcome rule 5, the key of `uniqgeph` (`src/rtkcmn.c:3027-3029`) with the rule D11:
    /// the same satellite and `toe` with another `svh` are two records, both kept in the
    /// order of `tof`; with an equal `svh` one is kept, the one with the earlier `tof`,
    /// for both orders of the input. A `toe` that differs by a whole second is another
    /// record; one that differs by a fraction only is the same.
    #[test]
    fn glonass_duplicates_follow_the_key_of_uniqgeph() {
        let toe = week_time(5000.0);
        let record = |id, toe: Time, tof: f64, svh| {
            let mut eph = glonass_plain(5, id, toe, week_time(tof));
            eph.svh = svh;
            eph
        };
        let a = record(1, toe, 10.0, 0);
        let b = record(2, toe, 20.0, 4);
        let c = record(3, toe, 30.0, 0);
        let d = record(4, toe + 1.0, 40.0, 0);
        let e = record(5, toe + 0.5, 50.0, 0);
        for order in [[&a, &b, &c, &d, &e], [&e, &d, &c, &b, &a]] {
            let mut nav = Navigation::new(Vec::new(), None);
            for eph in order {
                nav.insert_glonass(eph.clone());
            }
            // `c` and `e` have the key of `a` (same satellite, whole second of `toe`, `svh`),
            // so this code removes them (rule D11). C keeps all 5 records: it compares each
            // record only with the last kept record (`src/rtkcmn.c:3027-3030`), and `b`
            // or `d` is between them. The expected list is the D11 rule, not the C result.
            assert_eq!(glonass_ids(&nav), vec![1, 2, 4]);
        }
    }

    /// Outcome rule 5, known difference D11, source `uniqgeph`, `src/rtkcmn.c:3026-3031`:
    /// the records A (satellite 5, `tof` 100), B (satellite 6, `tof` 100) and A2
    /// (satellite 5, `tof` 101) sort as A, B, A2. C compares A2 with the last kept
    /// record B and so keeps all three; this code removes A2. `insert_glonass` of the
    /// earlier twin after the later one leaves the earlier one.
    #[test]
    fn glonass_d11_removes_a_twin_that_is_not_next_to_its_pair() {
        let toe = week_time(5000.0);
        let a = glonass_plain(5, 1, toe, week_time(100.0));
        let b = glonass_plain(6, 2, toe, week_time(100.0));
        let a2 = glonass_plain(5, 3, toe, week_time(101.0));
        let mut nav = Navigation::new(Vec::new(), None);
        nav.insert_glonass(a2.clone());
        nav.insert_glonass(b.clone());
        assert_eq!(nav.glonass_ephemerides(), &[b.clone(), a2.clone()]);
        nav.insert_glonass(a.clone());
        assert_eq!(nav.glonass_ephemerides(), &[a.clone(), b.clone()]);
        nav.insert_glonass(a2);
        assert_eq!(nav.glonass_ephemerides(), &[a, b]);
    }

    /// Two GLONASS records with equal sort keys and equal duplicate keys but another
    /// `gamn`: the one that is given first stays, for `insert_glonass` and for `merge`.
    #[test]
    fn glonass_equal_keys_keep_the_record_that_was_given_first() {
        let toe = week_time(5000.0);
        let first = glonass_plain(5, 1, toe, week_time(10.0));
        let mut second = first.clone();
        second.gamn = 1.0e-12;
        assert_ne!(first, second);
        for (a, b) in [(&first, &second), (&second, &first)] {
            let mut nav = Navigation::new(Vec::new(), None);
            nav.insert_glonass(a.clone());
            nav.insert_glonass(b.clone());
            assert_eq!(nav.glonass_ephemerides(), core::slice::from_ref(a));
            let mut one = Navigation::new(Vec::new(), None);
            one.insert_glonass(a.clone());
            let mut two = Navigation::new(Vec::new(), None);
            two.insert_glonass(b.clone());
            one.merge(two);
            assert_eq!(one.glonass_ephemerides(), core::slice::from_ref(a));
        }
    }

    /// Outcome rule 6. For a mix of real records (the records of `GLONASS_CASES` and a
    /// Kepler record for the other list) and made-up duplicates: chains of
    /// `insert_glonass` in the input order, in the reverse order and in an interleaved
    /// order, and `merge` of two parts in both directions give the same list, and this
    /// list is the one that the rules give by hand (the expected ids below). `merge` keeps
    /// the Kepler records of both sides.
    #[test]
    fn glonass_insert_and_merge_give_one_list() {
        let toe = week_time(5000.0);
        let mut all: Vec<GlonassEphemeris> = Vec::new();
        for case in &GLONASS_CASES {
            all.extend(case.records.iter().map(|r| decode_glonass(r)));
        }
        // the records of the cases repeat; the duplicates are removed below
        assert_eq!(all.len(), 10);
        let mut late = all[0].clone();
        late.tof = late.tof + 5.0;
        all.push(late.clone());
        all.push(all[3].clone());
        all.push(glonass_plain(5, 1, toe, week_time(10.0)));
        all.push(glonass_plain(5, 2, toe, week_time(20.0)));
        all.push(glonass_plain(6, 3, toe, week_time(15.0)));
        let by_insert = |records: &[GlonassEphemeris]| {
            let mut nav = Navigation::new(Vec::new(), None);
            for record in records {
                nav.insert_glonass(record.clone());
            }
            nav
        };
        let expected = by_insert(&all);
        // R14, R15 and R17 have two records each, R05 and R06 one: 6 + 2 = 8. The first two
        // are the made-up records (a `tof` in the year 2005): ids 1 and 3, and not id 2.
        assert_eq!(expected.glonass_ephemerides().len(), 8);
        assert_eq!(glonass_ids(&expected)[..2], [1, 3]);
        assert!(
            expected
                .glonass_ephemerides()
                .iter()
                .all(|e| e.tof != late.tof)
        );
        let mut reversed = all.clone();
        reversed.reverse();
        let mut interleaved: Vec<GlonassEphemeris> = all.iter().step_by(2).cloned().collect();
        interleaved.extend(all.iter().skip(1).step_by(2).cloned());
        for order in [&reversed, &interleaved] {
            assert_eq!(
                by_insert(order).glonass_ephemerides(),
                expected.glonass_ephemerides()
            );
        }
        let (first, second) = all.split_at(all.len() / 2);
        let kepler = plain(5, 1, week_time(100.0), week_time(100.0));
        let other_kepler = plain(6, 2, week_time(200.0), week_time(200.0));
        let mut a = by_insert(first);
        a.insert(kepler.clone());
        let mut other = by_insert(second);
        other.insert(other_kepler.clone());
        a.merge(other);
        assert_eq!(a.glonass_ephemerides(), expected.glonass_ephemerides());
        assert_eq!(a.ephemerides(), &[kepler.clone(), other_kepler.clone()]);
        let mut b = by_insert(second);
        b.merge(by_insert(first));
        assert_eq!(b.glonass_ephemerides(), expected.glonass_ephemerides());
    }

    /// Outcome rule 7, source `gettgd`, `src/pntpos.c:82-86`, and `sat2freq`,
    /// `src/rtkcmn.c:772-779`: the group delay and the channel are the ones of the first
    /// GLONASS record of the satellite in the order of the store (the earliest `tof`),
    /// not of the record that `selgeph` chose. R05 has two records: the earlier `tof` with
    /// `dtaun` 1e-9 and channel 1, the later with 2e-9 and channel 2; at the `toe` of the
    /// later one it is chosen, and the state has the values of the earlier one. A record of
    /// R06 with an even earlier `tof` has other values and is not taken. A record that is
    /// added later with an earlier `tof` becomes the first one.
    #[test]
    fn glonass_group_delay_and_channel_come_from_the_first_record() {
        let toe_a = week_time(100_000.0);
        let toe_b = week_time(101_800.0);
        let with = |mut eph: GlonassEphemeris, dtaun: Option<f64>, channel| {
            eph.dtaun = dtaun;
            eph.channel = channel;
            eph
        };
        let mut nav = Navigation::new(Vec::new(), None);
        nav.insert_glonass(with(
            glonass_plain(5, 2, toe_b, week_time(20.0)),
            Some(2e-9),
            2,
        ));
        nav.insert_glonass(with(
            glonass_plain(6, 3, toe_a, week_time(5.0)),
            Some(3e-9),
            3,
        ));
        nav.insert_glonass(with(
            glonass_plain(5, 1, toe_a, week_time(10.0)),
            Some(1e-9),
            1,
        ));
        assert_eq!(nav.glonass_ephemerides()[0].satellite, glo(6));
        assert_eq!(nav.select_glonass(glo(5), toe_b).unwrap().iode, 2);
        let state = nav.satellite_state(glo(5), toe_b, 2.0e7).unwrap();
        assert_eq!(state.group_delay, GroupDelay::Glonass { dtaun: Some(1e-9) });
        assert_eq!(nav.glonass_channel(glo(5)), Some(1));
        assert_eq!(nav.glonass_channel(glo(6)), Some(3));
        assert_eq!(nav.glonass_channel(glo(7)), None);
        assert_eq!(nav.glonass_channel(gps(5)), None);
        // the first record has no `dtaun`: the group delay is `None`, not the later value
        nav.insert_glonass(with(glonass_plain(5, 4, toe_a, week_time(1.0)), None, -4));
        let state = nav.satellite_state(glo(5), toe_b, 2.0e7).unwrap();
        assert_eq!(state.group_delay, GroupDelay::Glonass { dtaun: None });
        assert_eq!(nav.glonass_channel(glo(5)), Some(-4));
    }

    /// The health of a GLONASS state is the `svh` of the selected record, with no rule
    /// applied (the exclusion rule is part of the positioning, not of the container).
    /// The state also has the velocity and clock drift of the 1 ms difference: `taun` and
    /// `gamn` make the clock bias `-taun + gamn * t`, so the drift is `gamn` (`ephpos`,
    /// `src/ephemeris.c:587-589`), and the velocity is the 1 ms difference of the orbit of
    /// the test transcription `c_orbit`.
    #[test]
    fn glonass_state_has_health_clock_and_velocity() {
        let toe = week_time(100_000.0);
        let mut eph = glonass_plain(5, 1, toe, week_time(10.0));
        eph.svh = 4;
        eph.taun = 2e-4;
        eph.gamn = 3e-12;
        let nav = {
            let mut nav = Navigation::new(Vec::new(), None);
            nav.insert_glonass(eph.clone());
            nav
        };
        let time = toe + 10.0;
        let state = nav.satellite_state(glo(5), time, 0.0).unwrap();
        assert_eq!(state.health, 4);
        assert_eq!(state.variance, 25.0);
        // the transmission time is `time` moved by the clock: -taun + gamn * t
        let t = state.transmit_time - toe;
        assert!((state.clock_bias - (-2e-4 + 3e-12 * t)).abs() < 1e-18);
        assert!((state.clock_drift - 3e-12).abs() < 1e-15);
        // the velocity is the 1 ms difference of the orbit (`c_orbit`), to the last bit
        let now = c_orbit(&eph, state.transmit_time, 60.0);
        let next = c_orbit(&eph, state.transmit_time + 1e-3, 60.0);
        for ((got, a), b) in state.velocity.iter().zip(&now).zip(&next) {
            assert_eq!(*got, (b - a) / 1e-3);
        }
        assert_eq!(state.position, now);
    }

    /// Bad input: no panic and no endless loop. A time far from `toe`, a NaN or infinite
    /// time, NaN fields, the position (0, 0, 0) (the divide in `deq`), an empty store,
    /// and a satellite of another system. A far time gives a NaN position: C would
    /// integrate for a very long time.
    #[test]
    fn glonass_bad_input_does_not_panic() {
        let toe = week_time(100_000.0);
        let eph = glonass_plain(5, 1, toe, week_time(10.0));
        let far = eph.position(toe + 1.0e15);
        assert!(far.position.iter().all(|x| x.is_nan()));
        assert_eq!(far.variance, 25.0);
        // the last time that still has steps, in both directions
        assert!(
            eph.position(toe + 6.0e6)
                .position
                .iter()
                .all(|x| x.is_finite())
        );
        assert!(
            eph.position(toe - 6.0e6)
                .position
                .iter()
                .all(|x| x.is_finite())
        );
        assert!(
            eph.position(toe + 6.1e6)
                .position
                .iter()
                .all(|x| x.is_nan())
        );
        for time in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let state = eph.position(toe + time);
            assert!(state.position.iter().all(|x| x.is_nan()), "{time}");
            let _ = eph.clock_bias(toe + time);
        }
        let mut zero = eph.clone();
        zero.position = [0.0; 3];
        assert_eq!(zero.position(toe + 100.0).position, [0.0; 3]);
        let mut broken = eph.clone();
        broken.position = [f64::NAN; 3];
        broken.taun = f64::NAN;
        broken.gamn = f64::INFINITY;
        let _ = broken.position(toe + 100.0);
        let _ = broken.clock_bias(toe + 100.0);
        let mut nav = Navigation::new(Vec::new(), None);
        assert!(nav.satellite_state(glo(5), toe, 2.0e7).is_none());
        assert!(nav.glonass_ephemerides().is_empty());
        // a Kepler record that holds a GLONASS satellite is never used
        nav.insert(with_satellite(plain(5, 1, toe, toe), "R05"));
        assert!(nav.satellite_state(glo(5), toe, 2.0e7).is_none());
        nav.insert_glonass(broken);
        // NaN `taun` does not fail the C test `fabs(geph->taun) > 1`: a state with NaN values
        let state = nav.satellite_state(glo(5), toe, 2.0e7).unwrap();
        assert!(state.position.iter().all(|x| x.is_nan()));
        let state = nav.satellite_state(glo(5), toe, f64::NAN);
        assert!(state.is_none() || state.unwrap().position.iter().all(|x| x.is_nan()));
        assert!(nav.satellite_state(gps(5), toe, 2.0e7).is_none());
        assert!(nav.select(glo(5), toe).is_none());
    }
}
