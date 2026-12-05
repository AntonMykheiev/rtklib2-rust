// Derived from RTKLIB-EX (commit 62d4677), Copyright (c) 2007-2020, T. Takasu. BSD 2-Clause license, see LICENSE.

//! GPS broadcast ephemeris, the navigation data container and satellite states.
//!
//! The container keeps the C rules for sorting, removing duplicates and choosing a
//! record (`uniqeph`, `seleph`). Only GPS is supported; for any other system the
//! functions give `None`.

use crate::atmos::Klobuchar;
use crate::consts::{CLIGHT, OMGE};
use crate::math;
use crate::sat::{Satellite, System};
use crate::time::Time;
use alloc::vec::Vec;
use core::cmp::Ordering;

/// Gravitational constant of GPS (m^3/s^2). C: `MU_GPS`, `src/ephemeris.c:81`.
const MU_GPS: f64 = 3.9860050E14;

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
/// C keeps these values in the array `tgd[]` of `eph_t`, and the meaning of each slot
/// depends on the system (`decode_eph`, `src/rinex.c:1197`). This type names the
/// values by their meaning. A variant is chosen by the system of the record.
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
}

/// A GPS broadcast ephemeris record.
///
/// This is the C type `eph_t` (`src/rtklib.h`), limited to the fields that GPS uses.
/// `a` is the semi-major axis (m, the square of the broadcast square root of `a`).
/// Times are GPS time.
#[derive(Clone, Debug, PartialEq)]
pub struct Ephemeris {
    /// Satellite. Only GPS satellites give results in this version.
    pub satellite: Satellite,
    /// Issue of data, ephemeris (IODE).
    pub iode: i32,
    /// Issue of data, clock (IODC).
    pub iodc: i32,
    /// URA index, 0 to 14 (15: unknown). See [`ura_index`].
    pub sva: u8,
    /// Satellite health of the navigation message; 0 is healthy.
    pub svh: u32,
    /// GPS week number of `toe` and `ttr`.
    pub week: i32,
    /// Codes on the L2 channel.
    pub code: i32,
    /// L2 P data flag.
    pub flag: i32,
    /// Time of ephemeris.
    pub toe: Time,
    /// Time of clock.
    pub toc: Time,
    /// Transmission time of the message.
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
    /// Time of ephemeris in the GPS week (s).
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
    /// Satellite clock bias with the relativity correction, without TGD (s).
    pub clock_bias: f64,
    /// Variance of the position and clock error (m^2).
    pub variance: f64,
}

impl Ephemeris {
    /// Satellite clock bias (s) at `time`, without the relativity correction and
    /// without TGD. `time` is the time by the satellite clock (GPS time).
    ///
    /// C: `eph2clk`, `src/ephemeris.c:191`. The order of the operations is the one of
    /// C. The function uses the GPS formula for a record of any system, as C
    /// `eph2clk` does (it has no test of the system, `src/ephemeris.c:191-207`);
    /// slice S3 adds the other systems to [`Navigation`], which selects GPS only.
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
    /// operations is the one of C, with the GPS constants (`MU_GPS`, `OMGE`).
    /// The clock bias includes the relativity correction and no TGD. The variance
    /// is [`ura_variance`] of `sva`.
    ///
    /// Gives `None` when `a <= 0` (C writes zeros to the outputs, `src/ephemeris.c:232`)
    /// and for a record of a satellite that is not GPS (C uses other constants or
    /// other equations there): slice S3 adds the other systems here. When `a` is NaN,
    /// C goes on and so does this function: the result then holds NaN. When the Kepler
    /// iteration does not converge in `MAX_ITER_KEPLER` (30) steps, the function goes
    /// on with the last value, as C does (`src/ephemeris.c:245-250`). A NaN or
    /// infinite input gives a result with NaN or infinite values; the function never
    /// panics and always ends.
    pub fn position(&self, time: Time) -> Option<SatPosition> {
        if self.satellite.system() != System::Gps || self.a <= 0.0 {
            return None;
        }
        let tk = time - self.toe;
        let mu = MU_GPS;
        let omge = OMGE;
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

        let o = self.omg0 + (self.omgd - omge) * tk - omge * self.toes;
        let sin_o = math::sin(o);
        let cos_o = math::cos(o);
        let position = [
            x * cos_o - y * cosi * sin_o,
            x * sin_o + y * cosi * cos_o,
            y * math::sin(i),
        ];

        let tk = time - self.toc;
        let mut clock_bias = self.f0 + self.f1 * tk + self.f2 * tk * tk;
        // relativity correction
        clock_bias -= 2.0 * math::sqrt(mu * self.a) * self.e * sin_e / (CLIGHT * CLIGHT);

        Some(SatPosition {
            position,
            clock_bias,
            variance: ura_variance(self.sva),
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

/// Variance (m^2) of the GPS URA index `sva`: the square of the table value for 0 to
/// 14 and the square of 6144 for a larger index.
///
/// C: `var_uraeph`, `src/ephemeris.c:114`, for a GPS satellite.
pub fn ura_variance(sva: u8) -> f64 {
    let value = URA_VALUES
        .get(usize::from(sva))
        .copied()
        .unwrap_or(URA_MAX_VALUE);
    value * value
}

/// Navigation data: the broadcast ephemeris records and the ionosphere parameters.
///
/// [`Navigation::new`] sorts the records and removes duplicates as C `uniqeph` does.
/// [`Navigation::select`] chooses the record for a satellite and a time as C
/// `seleph` does, and [`Navigation::satellite_state`] gives the satellite position
/// and clock at the signal transmission time as C `satposs` does.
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
    /// Satellite clock bias with the relativity correction, without TGD (s).
    pub clock_bias: f64,
    /// Variance of the position and clock error (m^2).
    pub variance: f64,
    /// Satellite health of the selected record; 0 is healthy.
    pub health: u32,
    /// Group delay of the selected record (changed below).
    pub group_delay: GroupDelay,
}

/// Order of two records as C `cmpeph` (`src/rtkcmn.c:2958`) for GPS: whole seconds of
/// `ttr`, then of `toe`, then the satellite. The Galileo rule of C (the `code` bits)
/// is not ported.
fn compare_ephemeris(a: &Ephemeris, b: &Ephemeris) -> Ordering {
    a.ttr
        .secs()
        .cmp(&b.ttr.secs())
        .then_with(|| a.toe.secs().cmp(&b.toe.secs()))
        .then_with(|| a.satellite.cmp(&b.satellite))
}

impl Navigation {
    /// Makes the container from the records and the ionosphere parameters.
    ///
    /// C: `uniqeph`, `src/rtkcmn.c:2972`. The records are sorted (stable sort) by the
    /// whole seconds of `ttr`, then of `toe`, then by satellite. Then a record is
    /// removed when its satellite, whole seconds of `toe` and `iode` equal those of
    /// the record that was kept before it. Another `iode` keeps the record.
    ///
    /// An empty list is allowed.
    ///
    /// Known difference K9 from C. C `cmpeph` casts the difference of the seconds to
    /// `int` (`src/rtkcmn.c:2961-2962`), which wraps for a difference of
    /// 2^31 s or more (about 68 years); this code compares the seconds exactly. C `uniqeph`
    /// sorts with `qsort` (`src/rtkcmn.c:2978`), which is not stable; this sort is,
    /// so records with equal `ttr`, `toe` and satellite keep the order of the input.
    ///
    /// The Galileo rule of C (the `code` bits as an extra key in `cmpeph`,
    /// `src/rtkcmn.c:2964-2968`, and in `uniqeph`, `src/rtkcmn.c:2988-2992`) is not
    /// ported: slice S3 adds the other systems here.
    pub fn new(mut ephemerides: Vec<Ephemeris>, klobuchar: Option<Klobuchar>) -> Navigation {
        ephemerides.sort_by(compare_ephemeris);
        let mut kept: Vec<Ephemeris> = Vec::with_capacity(ephemerides.len());
        for eph in ephemerides {
            let duplicate = kept.last().is_some_and(|last| {
                eph.satellite == last.satellite
                    && eph.toe.secs() == last.toe.secs()
                    && eph.iode == last.iode
            });
            if !duplicate {
                kept.push(eph);
            }
        }
        Navigation {
            ephemerides: kept,
            klobuchar,
        }
    }

    /// The records after sorting and removal of duplicates.
    pub fn ephemerides(&self) -> &[Ephemeris] {
        &self.ephemerides
    }

    /// The Klobuchar ionosphere parameters, when known.
    pub fn klobuchar(&self) -> Option<&Klobuchar> {
        self.klobuchar.as_ref()
    }

    /// Selects the ephemeris of `satellite` for `time`.
    ///
    /// C: `seleph` with `iode=-1`, `src/ephemeris.c:432`. A record is a candidate
    /// when `|toe - time|` is at most 7201 s (`MAXDTOE + 1.0`). The candidate with the
    /// smallest difference wins; on a tie the later record of the sorted list wins.
    /// Gives `None` when there is no candidate, when `time` is NaN, and for a system
    /// other than GPS.
    pub fn select(&self, satellite: Satellite, time: Time) -> Option<&Ephemeris> {
        if satellite.system() != System::Gps {
            return None;
        }
        let tmax = MAXDTOE + 1.0;
        let mut tmin = tmax + 1.0;
        let mut selected = None;
        for eph in &self.ephemerides {
            if eph.satellite != satellite {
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

    /// Satellite state at the signal transmission time for one observation.
    ///
    /// C: `satposs`, `src/ephemeris.c:781`, for one satellite and broadcast
    /// ephemeris. `time` is the observation time; it is also the time `teph` that
    /// selects the record. `pseudorange` is a pseudorange (m). The steps are
    /// those of C: the transmission time `t = time - pseudorange / CLIGHT`; the clock
    /// bias `dt` of [`Ephemeris::clock_bias`] at `t`; `t = t - dt`; then
    /// [`Ephemeris::position`] at `t`. One selection serves both steps; C selects
    /// twice with the same arguments and gets the same record.
    ///
    /// Gives `None` when [`Navigation::select`] finds no record, when the record has
    /// `a <= 0` and for a system other than GPS. A pseudorange that is NaN or infinite
    /// gives a state with NaN values; the function does not panic.
    ///
    /// C `satposs` takes the first non-zero pseudorange of the satellite and gives no
    /// state for a satellite that has none (`src/ephemeris.c:797-801`). This function
    /// computes a state for any value: with 0.0 it gives the state at `time`. The
    /// caller chooses the pseudorange (for example with
    /// [`SatObs::first_pseudorange`](crate::obs::SatObs::first_pseudorange), the rule of C)
    /// and skips a satellite that has none.
    ///
    /// Known difference K2 from C: C recomputes the clock with the broadcast clock
    /// when the clock bias from the position step is exactly 0.0, and then writes the
    /// variance `STD_BRDCCLK^2` to the first element `var[0]` instead of the element
    /// of the satellite (`src/ephemeris.c:833-837`). That branch is not ported. For a
    /// record with `a <= 0` C gives a zero position and takes the same branch; this
    /// function gives `None`.
    pub fn satellite_state(
        &self,
        satellite: Satellite,
        time: Time,
        pseudorange: f64,
    ) -> Option<SatState> {
        let eph = self.select(satellite, time)?;
        let t = time + (-pseudorange / CLIGHT);
        let dt = eph.clock_bias(t);
        let transmit_time = t + (-dt);
        let state = eph.position(transmit_time)?;
        Some(SatState {
            transmit_time,
            position: state.position,
            clock_bias: state.clock_bias,
            variance: state.variance,
            health: eph.svh,
            group_delay: eph.group_delay,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn gps(prn: u8) -> Satellite {
        Satellite::new(System::Gps, prn).unwrap()
    }

    /// One navigation record of the RINEX 2 file, as the 29 numbers of the C
    /// `readrnxnavb` in the order of the file (`data[0]` to `data[28]`) and the
    /// time of clock `toc`. The conversion mirrors the GPS part of C `decode_eph`,
    /// `src/rinex.c:1197-1244`. RR-9 owns the real reader.
    struct RinexRecord {
        prn: u8,
        toc: [f64; 6],
        data: [f64; 29],
    }

    impl RinexRecord {
        fn to_ephemeris(&self) -> Ephemeris {
            let d = &self.data;
            let toc = Time::from_calendar(self.toc).unwrap();
            let week = d[21] as i32;
            Ephemeris {
                satellite: gps(self.prn),
                iode: d[3] as i32,
                iodc: d[26] as i32,
                sva: ura_index(d[23]),
                svh: d[24] as u32,
                week,
                code: d[20] as i32,
                flag: d[22] as i32,
                toe: Time::from_gps_week(week, d[11]).unwrap().adjust_week(toc),
                toc,
                ttr: Time::from_gps_week(week, d[27]).unwrap().adjust_week(toc),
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
                fit: d[28],
                f0: d[0],
                f1: d[1],
                f2: d[2],
                group_delay: GroupDelay::Tgd(d[25]),
            }
        }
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

    /// Source: `uniqeph`, `src/rtkcmn.c:2980-2987`: a record is removed when it equals
    /// satellite, `toe.time` and `iode` of the record kept before it (`eph[j]`).
    #[test]
    fn new_removes_duplicates_of_the_kept_record() {
        let toe = week_time(1000.0);
        let other_toe = plain(5, 5, week_time(2000.0), week_time(50.0));
        let mut same_second = plain(5, 6, week_time(2000.5), week_time(60.0));
        same_second.iode = 5;
        let nav = Navigation::new(
            vec![
                plain(5, 5, toe, week_time(10.0)), // kept
                plain(5, 6, toe, week_time(20.0)), // other iode: kept
                plain(5, 5, toe, week_time(30.0)), // the kept record before is iode 6: kept
                plain(5, 5, toe, week_time(40.0)), // equal to the kept record: removed
                other_toe,                         // other toe: kept
                same_second,                       // same toe second and iode: removed
            ],
            None,
        );
        let ttrs: Vec<i64> = nav.ephemerides().iter().map(|e| e.ttr.secs()).collect();
        let base = week_time(0.0).secs();
        assert_eq!(ttrs, vec![base + 10, base + 20, base + 30, base + 50]);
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

    /// Source: decision 3 of RR-7: S2 supports GPS only.
    #[test]
    fn other_systems_give_none() {
        let galileo = Satellite::new(System::Galileo, 1).unwrap();
        let time = week_time(100_000.0);
        let mut eph = plain(5, 1, time, time);
        eph.satellite = galileo;
        let nav = Navigation::new(vec![eph.clone()], None);
        assert!(nav.select(galileo, time).is_none());
        assert!(nav.satellite_state(galileo, time, 2.0e7).is_none());
        assert!(eph.position(time).is_none());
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
}
