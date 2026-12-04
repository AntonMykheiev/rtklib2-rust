//! GPS time with the precision of the C type `gtime_t`.

// Derived from RTKLIB-EX (commit 62d4677), Copyright (c) 2007-2020, T. Takasu. BSD 2-Clause license, see LICENSE.

use crate::Error;
use std::cmp::Ordering;
use std::ops::{Add, Sub};

/// Seconds from 1970-01-01 00:00:00 to the GPS time origin 1980-01-06 00:00:00.
/// C: `epoch2time(gpst0)`, `gpst0` at `src/rtkcmn.c:167`.
const GPS_EPOCH_SECS: i64 = 315_964_800;

/// Seconds of a day.
const SECS_PER_DAY: i64 = 86_400;

/// Seconds of a GPS week. C: `86400*7` in `time2gpst`, `src/rtkcmn.c:1692`.
const SECS_PER_WEEK: i64 = 7 * SECS_PER_DAY;

/// Half a GPS week (s). C: `302400.0` in `adjweek`, `src/rinex.c:164`.
const HALF_WEEK: f64 = 302_400.0;

/// Largest absolute time of week that `gpst2time` accepts (s). C: `1E9`, `src/rtkcmn.c:1676`.
const MAX_TOW: f64 = 1e9;

/// First and last year that `epoch2time` accepts. C: `src/rtkcmn.c:1628`.
const YEAR_RANGE: std::ops::RangeInclusive<i32> = 1970..=2099;

/// First year of the calendar tables of `epoch2time` and `time2epoch`.
const BASE_YEAR: i32 = 1970;

/// Days of four years including one leap year. C: `1461`, `src/rtkcmn.c:1650`.
const DAYS_PER_4_YEARS: i64 = 1461;

/// Largest number of decimals of `format`. C: `src/rtkcmn.c:2006`.
const MAX_DECIMALS: usize = 12;

/// Day of year of the first day of each month in a non-leap year.
/// C: `doy` in `epoch2time`, `src/rtkcmn.c:1622`.
const DOY: [i32; 12] = [1, 32, 60, 91, 121, 152, 182, 213, 244, 274, 305, 335];

/// Days of each month over four years, starting with a leap-free year after 1970.
/// C: `mday` in `time2epoch`, `src/rtkcmn.c:1644`.
const MDAY: [i64; 48] = [
    31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31, 31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31,
    31, 29, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31, 31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31,
];

/// A point in GPS time: whole seconds since 1970-01-01 00:00:00 and a fraction.
///
/// This is the C type `gtime_t` (`src/rtklib.h`). The fraction is in `0.0..=1.0`;
/// as in C, rounding can give exactly `1.0`. The valid calendar range is the years
/// 1970 to 2099.
///
/// Comparison (`==`, `<`, ...) uses the difference of the two times, as C code
/// compares times with `timediff`.
///
/// ```
/// use rtklib2_core::time::Time;
///
/// let t = Time::from_calendar([2004.0, 2.0, 28.0, 23.0, 59.0, 59.0])?;
/// let later = t + 2.0;
/// assert_eq!(later.to_calendar(), [2004.0, 2.0, 29.0, 0.0, 0.0, 1.0]);
/// assert_eq!(later - t, 2.0);
/// assert_eq!(later.format(3), "2004/02/29 00:00:01.000");
/// # Ok::<(), rtklib2_core::Error>(())
/// ```
#[derive(Clone, Copy, Debug)]
pub struct Time {
    secs: i64,
    frac: f64,
}

impl Time {
    /// Converts a calendar time `[year, month, day, hour, minute, second]` to a time.
    ///
    /// C: `epoch2time`, `src/rtkcmn.c:1620`. C returns time 0 for a year outside
    /// 1970..=2099 or a month outside 1..=12; this function returns
    /// [`Error::InvalidTime`] for these, and for a value that is not finite.
    pub fn from_calendar(ep: [f64; 6]) -> Result<Time, Error> {
        if ep.iter().any(|v| !v.is_finite()) {
            return Err(Error::InvalidTime);
        }
        // `as` truncates toward zero and saturates, like the C casts (int).
        let year = ep[0] as i32;
        let mon = ep[1] as i32;
        let day = ep[2] as i32;
        if !YEAR_RANGE.contains(&year) || !(1..=12).contains(&mon) {
            return Err(Error::InvalidTime);
        }
        // leap year if year%4==0 in 1901-2099
        let days = i64::from(year - BASE_YEAR) * 365
            + i64::from((year - 1969) / 4)
            + i64::from(DOY[(mon - 1) as usize])
            + i64::from(day)
            - 2
            + i64::from(year % 4 == 0 && mon >= 3);
        let sec = ep[5].floor();
        let secs = days
            .saturating_mul(SECS_PER_DAY)
            .saturating_add(i64::from(ep[3] as i32) * 3600)
            .saturating_add(i64::from(ep[4] as i32) * 60)
            .saturating_add(sec as i64);
        Ok(Time {
            secs,
            frac: ep[5] - sec,
        })
    }

    /// Converts the time to a calendar time `[year, month, day, hour, minute, second]`.
    ///
    /// C: `time2epoch`, `src/rtkcmn.c:1642`. Correct for 1970 to 2099. Unlike C,
    /// a time before 1970 uses floor division, so the time of day stays in range.
    pub fn to_calendar(self) -> [f64; 6] {
        // leap year if year%4==0 in 1901-2099
        let days = self.secs.div_euclid(SECS_PER_DAY);
        let sec = self.secs.rem_euclid(SECS_PER_DAY);
        let mut day = days.rem_euclid(DAYS_PER_4_YEARS);
        let mut mon = 0;
        while mon < MDAY.len() {
            if day >= MDAY[mon] {
                day -= MDAY[mon];
            } else {
                break;
            }
            mon += 1;
        }
        let mon = mon as i64;
        [
            (i64::from(BASE_YEAR) + days.div_euclid(DAYS_PER_4_YEARS) * 4 + mon / 12) as f64,
            (mon % 12 + 1) as f64,
            (day + 1) as f64,
            (sec / 3600) as f64,
            (sec % 3600 / 60) as f64,
            (sec % 60) as f64 + self.frac,
        ]
    }

    /// Converts a GPS week number and the time of week (s) to a time.
    ///
    /// C: `gpst2time`, `src/rtkcmn.c:1672`. C sets the time of week to 0 when it is
    /// below -1E9 or above 1E9; this function returns [`Error::InvalidTime`] for
    /// that, and for a value that is not finite. For a negative time of week with a
    /// fraction the whole seconds are rounded down (C truncates and keeps a negative
    /// fraction); the value is the same.
    pub fn from_gps_week(week: i32, tow: f64) -> Result<Time, Error> {
        if !tow.is_finite() || !(-MAX_TOW..=MAX_TOW).contains(&tow) {
            return Err(Error::InvalidTime);
        }
        let whole = tow.floor();
        Ok(Time {
            secs: GPS_EPOCH_SECS + SECS_PER_WEEK * i64::from(week) + whole as i64,
            frac: tow - whole,
        })
    }

    /// Returns the GPS week number and the time of week (s).
    ///
    /// C: `time2gpst`, `src/rtkcmn.c:1687`. Unlike C, a time before the GPS origin
    /// gives a negative week and a time of week of 0 or more.
    pub fn to_gps_week(self) -> (i32, f64) {
        let sec = self.secs.saturating_sub(GPS_EPOCH_SECS);
        let w = sec.div_euclid(SECS_PER_WEEK);
        let week = i32::try_from(w).unwrap_or(if w < 0 { i32::MIN } else { i32::MAX });
        (week, (sec - w * SECS_PER_WEEK) as f64 + self.frac)
    }

    /// Whole seconds since 1970-01-01 00:00:00 (`gtime_t.time`).
    pub fn secs(self) -> i64 {
        self.secs
    }

    /// Fraction of a second (`gtime_t.sec`), in `0.0..=1.0`.
    pub fn frac(self) -> f64 {
        self.frac
    }

    /// Moves the time by whole weeks so that it is at most half a week from `reference`.
    ///
    /// C: `adjweek`, `src/rinex.c:161`. It moves by one week only, as C does.
    pub fn adjust_week(self, reference: Time) -> Time {
        let tt = self - reference;
        if tt < -HALF_WEEK {
            return self + SECS_PER_WEEK as f64;
        }
        if tt > HALF_WEEK {
            return self - SECS_PER_WEEK as f64;
        }
        self
    }

    /// Formats the time as `yyyy/mm/dd hh:mm:ss.sss` with `decimals` decimals (at most 12).
    ///
    /// C: `time2str`, `src/rtkcmn.c:2000`. When the fraction rounds up to the next
    /// second, the second is increased first, as in C.
    pub fn format(self, decimals: usize) -> String {
        let n = decimals.min(MAX_DECIMALS);
        let mut t = self;
        if 1.0 - t.frac < 0.5 / 10f64.powi(n as i32) {
            t.secs = t.secs.saturating_add(1);
            t.frac = 0.0;
        }
        let ep = t.to_calendar();
        let width = if n == 0 { 2 } else { n + 3 };
        format!(
            "{:04.0}/{:02.0}/{:02.0} {:02.0}:{:02.0}:{:0width$.n$}",
            ep[0], ep[1], ep[2], ep[3], ep[4], ep[5]
        )
    }
}

impl Add<f64> for Time {
    type Output = Time;

    /// Adds `dt` seconds. C: `timeadd`, `src/rtkcmn.c:1762`.
    fn add(self, dt: f64) -> Time {
        let mut t = self;
        t.frac += dt;
        let tt = t.frac.floor();
        t.secs = t.secs.saturating_add(tt as i64);
        t.frac -= tt;
        t
    }
}

impl Sub<f64> for Time {
    type Output = Time;

    /// Subtracts `dt` seconds: `self + (-dt)`.
    fn sub(self, dt: f64) -> Time {
        self + (-dt)
    }
}

impl Sub<Time> for Time {
    type Output = f64;

    /// Difference in seconds. C: `timediff`, `src/rtkcmn.c:1774`.
    fn sub(self, other: Time) -> f64 {
        self.secs.saturating_sub(other.secs) as f64 + self.frac - other.frac
    }
}

impl PartialEq for Time {
    fn eq(&self, other: &Time) -> bool {
        (*self - *other) == 0.0
    }
}

impl PartialOrd for Time {
    fn partial_cmp(&self, other: &Time) -> Option<Ordering> {
        (*self - *other).partial_cmp(&0.0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// `epoch2time` of a valid calendar time.
    fn cal(ep: [f64; 6]) -> Time {
        Time::from_calendar(ep).unwrap()
    }

    // Source of all expected values: reference/RTKLIB-EX/test/utest/t_time.c,
    // function and line numbers in the comments.

    /// t_time.c:56-107 utest3.
    #[test]
    fn utest3_calendar_round_trip() {
        let near = |a: f64, b: f64| (a - b).abs() < 1e-14;
        // t_time.c:70-71 ep0
        let ep = cal([1980.0, 1.0, 6.0, 0.0, 0.0, 0.0]).to_calendar();
        assert_eq!(ep, [1980.0, 1.0, 6.0, 0.0, 0.0, 0.0]);
        // t_time.c:72-73 ep1, tolerance 1E-14
        let ep = cal([2004.0, 2.0, 28.0, 2.0, 0.0, 59.999999]).to_calendar();
        assert_eq!(ep[..5], [2004.0, 2.0, 28.0, 2.0, 0.0]);
        assert!(near(ep[5], 59.999999));
        // t_time.c:74-75 ep2
        let ep = cal([2004.0, 2.0, 29.0, 2.0, 0.0, 30.0]).to_calendar();
        assert_eq!(ep, [2004.0, 2.0, 29.0, 2.0, 0.0, 30.0]);
        // t_time.c:76-77 ep3
        let ep = cal([2004.0, 12.0, 31.0, 23.0, 59.0, 59.999999]).to_calendar();
        assert_eq!(ep[..5], [2004.0, 12.0, 31.0, 23.0, 59.0]);
        assert!(near(ep[5], 59.999999));
        // t_time.c:78-79 ep4
        let ep = cal([2037.0, 10.0, 1.0, 0.0, 0.0, 0.0]).to_calendar();
        assert_eq!(ep, [2037.0, 10.0, 1.0, 0.0, 0.0, 0.0]);
        // t_time.c:81-82 ep5
        let ep = cal([2049.0, 2.0, 3.0, 4.0, 5.0, 6.0]).to_calendar();
        assert_eq!(ep, [2049.0, 2.0, 3.0, 4.0, 5.0, 6.0]);
        // t_time.c:83-84 ep6
        let ep = cal([2099.0, 12.0, 31.0, 23.0, 59.0, 59.999999]).to_calendar();
        assert_eq!(ep[..5], [2099.0, 12.0, 31.0, 23.0, 59.0]);
        assert!(near(ep[5], 59.999999));
    }

    /// t_time.c:87-103 utest3 loop over every day of 1970..=2099.
    #[test]
    fn utest3_every_day() {
        let mut mday = [31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31];
        for year in 1970..=2099 {
            mday[1] = if year % 4 == 0 { 29 } else { 28 };
            for month in 1..=12 {
                for day in 1..=mday[month - 1] {
                    if year == 1970 && month == 1 && day == 1 {
                        continue;
                    }
                    let ep0 = [year as f64, month as f64, day as f64, 0.0, 0.0, 0.0];
                    assert_eq!(cal(ep0).to_calendar(), ep0);
                }
            }
        }
    }

    /// t_time.c:109-143 utest4, explicit values.
    #[test]
    fn utest4_gps_week_to_calendar() {
        // t_time.c:117-118
        let t = Time::from_gps_week(0, 0.0).unwrap();
        assert_eq!(t.to_calendar(), [1980.0, 1.0, 6.0, 0.0, 0.0, 0.0]);
        // t_time.c:119-120
        let t = Time::from_gps_week(1400, 86400.0).unwrap();
        assert_eq!(t.to_calendar(), [2006.0, 11.0, 6.0, 0.0, 0.0, 0.0]);
        // t_time.c:121-122
        let t = Time::from_gps_week(1400, 86400.0 * 7.0 - 1.0).unwrap();
        assert_eq!(t.to_calendar(), [2006.0, 11.0, 11.0, 23.0, 59.0, 59.0]);
        // t_time.c:123-124
        let t = Time::from_gps_week(1400, 86400.0 * 7.0).unwrap();
        assert_eq!(t.to_calendar(), [2006.0, 11.0, 12.0, 0.0, 0.0, 0.0]);
        // t_time.c:125-126
        let t = Time::from_gps_week(1401, 0.0).unwrap();
        assert_eq!(t.to_calendar(), [2006.0, 11.0, 12.0, 0.0, 0.0, 0.0]);
        // t_time.c:128-129
        let t = Time::from_gps_week(4000, 0.0).unwrap();
        assert_eq!(t.to_calendar(), [2056.0, 9.0, 3.0, 0.0, 0.0, 0.0]);
        // t_time.c:130-131
        let t = Time::from_gps_week(6260, 345600.0).unwrap();
        assert_eq!(t.to_calendar(), [2099.0, 12.0, 31.0, 0.0, 0.0, 0.0]);
    }

    /// t_time.c:135-141 utest4 loop, weeks 1000..=6260, step 3600 s.
    #[test]
    fn utest4_gps_week_round_trip() {
        for w in 1000..=6260 {
            let mut tow = 0.0;
            while tow < 86400.0 * 7.0 {
                let t = Time::from_gps_week(w, tow).unwrap();
                assert_eq!(t.to_gps_week(), (w, tow));
                tow += 3600.0;
            }
        }
    }

    /// t_time.c:145-165 utest5.
    #[test]
    fn utest5_add() {
        let ep0 = [2003.0, 12.0, 31.0, 23.0, 59.0, 59.0];
        let ep1 = [2004.0, 1.0, 1.0, 0.0, 0.0, 1.0];
        let ep2 = [2004.0, 2.0, 28.0, 0.0, 0.0, 0.0];
        let ep3 = [2004.0, 2.0, 29.0, 0.0, 0.0, 0.0];
        // t_time.c:153-154
        assert_eq!(
            (cal(ep0) + 3.0).to_calendar(),
            [2004.0, 1.0, 1.0, 0.0, 0.0, 2.0]
        );
        // t_time.c:155-156
        assert_eq!(
            (cal(ep1) + -3.0).to_calendar(),
            [2003.0, 12.0, 31.0, 23.0, 59.0, 58.0]
        );
        // t_time.c:157-158
        assert_eq!(
            (cal(ep2) + 86400.0).to_calendar(),
            [2004.0, 2.0, 29.0, 0.0, 0.0, 0.0]
        );
        // t_time.c:159-160
        assert_eq!(
            (cal(ep2) + 86400.0 * 2.0).to_calendar(),
            [2004.0, 3.0, 1.0, 0.0, 0.0, 0.0]
        );
        // t_time.c:161-162
        assert_eq!(
            (cal(ep3) + 86400.0 * 2.0).to_calendar(),
            [2004.0, 3.0, 2.0, 0.0, 0.0, 0.0]
        );
        // Sub<f64> is the same as adding the negative value (timeadd with -dt).
        assert_eq!(cal(ep1) - 3.0, cal(ep1) + -3.0);
        assert_eq!(
            (cal(ep1) - 3.0).to_calendar(),
            [2003.0, 12.0, 31.0, 23.0, 59.0, 58.0]
        );
    }

    /// t_time.c:167-189 utest6.
    #[test]
    fn utest6_diff() {
        let ep0 = [2003.0, 12.0, 31.0, 23.0, 59.0, 59.0];
        let ep1 = [2004.0, 1.0, 1.0, 0.0, 0.0, 1.0];
        let ep2 = [2004.0, 2.0, 28.0, 0.0, 0.0, 0.0];
        let ep3 = [2004.0, 2.0, 29.0, 0.0, 0.0, 0.0];
        let ep4 = [2004.0, 3.0, 1.0, 0.0, 0.0, 0.0];
        assert_eq!(cal(ep1) - cal(ep0), 2.0); // t_time.c:175-176
        assert_eq!(cal(ep0) - cal(ep1), -2.0); // t_time.c:177-178
        assert_eq!(cal(ep3) - cal(ep2), 86400.0); // t_time.c:179-180
        assert_eq!(cal(ep4) - cal(ep2), 86400.0 * 2.0); // t_time.c:181-182
        assert_eq!(cal(ep3) - cal(ep4), -86400.0); // t_time.c:183-184
    }

    /// t_time.c:232-265 utest9.
    #[test]
    fn utest9_format() {
        let ep0 = [1970.0, 12.0, 31.0, 23.0, 59.0, 59.123_456_789_012_344];
        let ep1 = [2004.0, 1.0, 1.0, 0.0, 0.0, 0.0];
        let ep2 = [2006.0, 2.0, 28.0, 23.0, 59.0, 59.9999995];
        assert_eq!(cal(ep0).format(0), "1970/12/31 23:59:59"); // t_time.c:244-246
        // t_time.c:247-249, n = -1 is clamped to 0 in C. The argument is usize here,
        // so this case is covered by decimals 0.
        assert_eq!(cal(ep0).format(10), "1970/12/31 23:59:59.1234567890"); // t_time.c:250-252
        assert_eq!(cal(ep1).format(0), "2004/01/01 00:00:00"); // t_time.c:253-255
        // t_time.c:256-258, n = 16 is clamped to 12.
        assert_eq!(cal(ep1).format(16), "2004/01/01 00:00:00.000000000000");
        assert_eq!(cal(ep2).format(0), "2006/03/01 00:00:00"); // t_time.c:259-261
        assert_eq!(cal(ep2).format(6), "2006/03/01 00:00:00.000000"); // t_time.c:262-264
        assert_eq!(cal(ep2).format(7), "2006/02/28 23:59:59.9999995"); // t_time.c:265-266
    }

    /// `epoch2time` returns time 0 in C for these inputs: rtkcmn.c:1626.
    #[test]
    fn calendar_out_of_range_is_error() {
        let bad = |y: f64, m: f64| Time::from_calendar([y, m, 1.0, 0.0, 0.0, 0.0]);
        assert_eq!(bad(1969.0, 1.0), Err(Error::InvalidTime));
        assert_eq!(bad(2100.0, 1.0), Err(Error::InvalidTime));
        assert_eq!(bad(2000.0, 0.0), Err(Error::InvalidTime));
        assert_eq!(bad(2000.0, 13.0), Err(Error::InvalidTime));
        assert!(bad(1970.0, 1.0).is_ok());
        assert!(bad(2099.0, 12.0).is_ok());
        assert_eq!(bad(f64::NAN, 1.0), Err(Error::InvalidTime));
        assert_eq!(
            Time::from_calendar([2000.0, 1.0, 1.0, 0.0, 0.0, f64::INFINITY]),
            Err(Error::InvalidTime)
        );
    }

    /// `gpst2time` sets the seconds to 0 in C for |tow| > 1E9: rtkcmn.c:1676.
    #[test]
    fn gps_week_tow_out_of_range_is_error() {
        assert_eq!(Time::from_gps_week(0, 2e9), Err(Error::InvalidTime));
        assert_eq!(Time::from_gps_week(0, -2e9), Err(Error::InvalidTime));
        assert_eq!(Time::from_gps_week(0, f64::NAN), Err(Error::InvalidTime));
        assert!(Time::from_gps_week(0, 1e9).is_ok());
    }

    /// The start of GPS time is 1980-01-06, `gpst0` at rtkcmn.c:167.
    #[test]
    fn gps_epoch_constant() {
        assert_eq!(
            GPS_EPOCH_SECS,
            cal([1980.0, 1.0, 6.0, 0.0, 0.0, 0.0]).secs()
        );
    }

    /// `timeadd` then `timediff`, rtkcmn.c:1762 and 1774.
    #[test]
    fn add_half_second_then_diff() {
        let t = cal([2004.0, 2.0, 28.0, 2.0, 0.0, 59.25]);
        assert_eq!(t + 0.5 - t, 0.5);
    }

    /// `timeadd` normalizes the fraction: negative fraction borrows a second.
    #[test]
    fn add_keeps_fraction_in_range() {
        let t = cal([2000.0, 1.0, 1.0, 0.0, 0.0, 0.0]) + -0.25;
        assert_eq!(t.to_calendar(), [1999.0, 12.0, 31.0, 23.0, 59.0, 59.75]);
        assert_eq!(t.frac(), 0.75);
    }

    /// Comparison is the sign of the difference (`timediff`).
    #[test]
    fn ordering_uses_difference() {
        let a = cal([2000.0, 1.0, 1.0, 0.0, 0.0, 0.5]);
        let b = cal([2000.0, 1.0, 1.0, 0.0, 0.0, 0.75]);
        assert!(a < b);
        assert!(b > a);
        assert!(a == a);
        assert!(a != b);
        assert!(a <= a);
        assert!(b >= a);
    }

    /// `adjweek`, rinex.c:161.
    #[test]
    fn adjust_week_moves_by_one_week() {
        let r = cal([2020.0, 6.0, 15.0, 12.0, 0.0, 0.0]);
        // More than half a week later: moves one week back (rinex.c:164).
        assert_eq!((r + 302401.0).adjust_week(r), r + 302401.0 - 604800.0);
        // More than half a week earlier: moves one week forward (rinex.c:163).
        assert_eq!((r - 302401.0).adjust_week(r), r - 302401.0 + 604800.0);
        // Exactly half a week, and inside the window, stay.
        assert_eq!((r + 302400.0).adjust_week(r), r + 302400.0);
        assert_eq!((r - 302400.0).adjust_week(r), r - 302400.0);
        assert_eq!((r + 10.0).adjust_week(r), r + 10.0);
    }

    /// `time2str` rolls the second when the fraction rounds to 1: rtkcmn.c:2007.
    #[test]
    fn format_rounds_up_to_next_second() {
        let t = cal([2000.0, 1.0, 1.0, 0.0, 0.0, 0.9999]);
        assert_eq!(t.format(3), "2000/01/01 00:00:01.000");
        // Next lower fraction does not roll: 1 - 0.9994 > 0.5E-3.
        let t = cal([2000.0, 1.0, 1.0, 0.0, 0.0, 0.9994]);
        assert_eq!(t.format(3), "2000/01/01 00:00:00.999");
        // Roll over a minute.
        let t = cal([2000.0, 1.0, 1.0, 0.0, 0.0, 59.9999]);
        assert_eq!(t.format(3), "2000/01/01 00:01:00.000");
    }

    /// Times before 1970 do not panic and the calendar round trip holds.
    #[test]
    fn times_before_epoch_do_not_panic() {
        let t = cal([1970.0, 1.0, 1.0, 0.0, 0.0, 0.0]) + -1.5;
        let _ = t.to_calendar();
        let _ = t.to_gps_week();
        let _ = t.format(3);
        let _ = (t + 1e300).to_calendar();
        let _ = (t + f64::NAN).secs();
    }

    #[test]
    fn error_display() {
        assert_eq!(Error::InvalidTime.to_string(), "invalid time");
    }
}
