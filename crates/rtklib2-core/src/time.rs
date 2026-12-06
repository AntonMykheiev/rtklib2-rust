// Derived from RTKLIB-EX (commit 62d4677), Copyright (c) 2007-2020, T. Takasu. BSD 2-Clause license, see LICENSE.

//! GPS time with the precision of the C type `gtime_t`.

use crate::Error;
use crate::math;
use alloc::format;
use alloc::string::String;
use core::cmp::Ordering;
use core::ops::{Add, RangeInclusive, Sub};

/// Seconds from 1970-01-01 00:00:00 to the GPS time origin 1980-01-06 00:00:00.
/// C: `epoch2time(gpst0)`, `gpst0` at `src/rtkcmn.c:167`.
const GPS_EPOCH_SECS: i64 = 315_964_800;

/// Seconds of a day. C: `86400`, `src/rtkcmn.c:1631`.
pub(crate) const SECS_PER_DAY: i64 = 86_400;

/// Seconds of an hour. C: `3600`, `src/rtkcmn.c:1631`.
const SECS_PER_HOUR: i64 = 3_600;

/// Seconds of a minute. C: `60`, `src/rtkcmn.c:1631`.
const SECS_PER_MIN: i64 = 60;

/// Days of a GPS week. C: `7` in `86400*7`, `src/rtkcmn.c:1691`.
const DAYS_PER_WEEK: i64 = 7;

/// Seconds of a GPS week. C: `86400*7`, `src/rtkcmn.c:1691`.
const SECS_PER_WEEK: i64 = DAYS_PER_WEEK * SECS_PER_DAY;

/// Half a GPS week (s). C: `302400.0` in `adjweek`, `src/rinex.c:164`.
const HALF_WEEK: f64 = (SECS_PER_WEEK / 2) as f64;

/// Largest absolute time of week that `gpst2time` accepts (s). C: `1E9`, `src/rtkcmn.c:1676`.
const MAX_TOW: f64 = 1e9;

/// Largest absolute time of week that `bdt2time` accepts (s). C: `1E9`, `src/rtkcmn.c:1736`.
const MAX_BDT_SOW: f64 = 1e9;

/// Seconds from 1970-01-01 00:00:00 to the BeiDou time origin 2006-01-01 00:00:00.
/// C: `epoch2time(bdt0)`, `bdt0` at `src/rtkcmn.c:169`.
const BDT_EPOCH_SECS: i64 = 1_136_073_600;

/// BeiDou time is behind GPS time by this many seconds (s). C: `14.0` in `gpst2bdt` and
/// `bdt2gpst`, `src/rtkcmn.c:1950` and `1960`.
const GPST_MINUS_BDT: f64 = 14.0;

/// Half a day (s). C: `43200.0` in `adjday`, `src/rinex.c:172-173`.
const HALF_DAY: f64 = (SECS_PER_DAY / 2) as f64;

/// One row of the leap second table: the first day of the row as year, month and day
/// (hour, minute and second are 0), and `UTC - GPST` (s) from that day on.
struct LeapRow {
    date: [f64; 3],
    utc_minus_gpst: f64,
}

/// Leap seconds, newest first. C: `leaps`, `src/rtkcmn.c:171-191`: 18 rows
/// from 2017-01-01 (-18 s) down to 1981-07-01 (-1 s); the C row `{0}` ends the table.
const LEAPS: [LeapRow; 18] = [
    LeapRow {
        date: [2017.0, 1.0, 1.0],
        utc_minus_gpst: -18.0,
    },
    LeapRow {
        date: [2015.0, 7.0, 1.0],
        utc_minus_gpst: -17.0,
    },
    LeapRow {
        date: [2012.0, 7.0, 1.0],
        utc_minus_gpst: -16.0,
    },
    LeapRow {
        date: [2009.0, 1.0, 1.0],
        utc_minus_gpst: -15.0,
    },
    LeapRow {
        date: [2006.0, 1.0, 1.0],
        utc_minus_gpst: -14.0,
    },
    LeapRow {
        date: [1999.0, 1.0, 1.0],
        utc_minus_gpst: -13.0,
    },
    LeapRow {
        date: [1997.0, 7.0, 1.0],
        utc_minus_gpst: -12.0,
    },
    LeapRow {
        date: [1996.0, 1.0, 1.0],
        utc_minus_gpst: -11.0,
    },
    LeapRow {
        date: [1994.0, 7.0, 1.0],
        utc_minus_gpst: -10.0,
    },
    LeapRow {
        date: [1993.0, 7.0, 1.0],
        utc_minus_gpst: -9.0,
    },
    LeapRow {
        date: [1992.0, 7.0, 1.0],
        utc_minus_gpst: -8.0,
    },
    LeapRow {
        date: [1991.0, 1.0, 1.0],
        utc_minus_gpst: -7.0,
    },
    LeapRow {
        date: [1990.0, 1.0, 1.0],
        utc_minus_gpst: -6.0,
    },
    LeapRow {
        date: [1988.0, 1.0, 1.0],
        utc_minus_gpst: -5.0,
    },
    LeapRow {
        date: [1985.0, 7.0, 1.0],
        utc_minus_gpst: -4.0,
    },
    LeapRow {
        date: [1983.0, 7.0, 1.0],
        utc_minus_gpst: -3.0,
    },
    LeapRow {
        date: [1982.0, 7.0, 1.0],
        utc_minus_gpst: -2.0,
    },
    LeapRow {
        date: [1981.0, 7.0, 1.0],
        utc_minus_gpst: -1.0,
    },
];

impl LeapRow {
    /// The first moment of the row as a time. C: `epoch2time(leaps[i])`. `None` only if
    /// the date is not valid, which no row of the table is.
    fn start(&self) -> Option<Time> {
        let [year, month, day] = self.date;
        Time::from_calendar([year, month, day, 0.0, 0.0, 0.0]).ok()
    }
}

/// First year of the calendar tables of `epoch2time` and `time2epoch`.
/// C: `1970`, `src/rtkcmn.c:1626` and `1656`.
const BASE_YEAR: i32 = 1970;

/// Last year that `epoch2time` accepts. C: `2099`, `src/rtkcmn.c:1626`.
const LAST_YEAR: i32 = 2099;

/// Years that `epoch2time` accepts. C: `src/rtkcmn.c:1626`.
const YEAR_RANGE: RangeInclusive<i32> = BASE_YEAR..=LAST_YEAR;

/// Months of a year. C: `12`, `src/rtkcmn.c:1626` and `1656`.
const MONTHS_PER_YEAR: i32 = 12;

/// First month and first day of a month have the number 1. C: `src/rtkcmn.c:1626`
/// and `1656`.
const FIRST_NUMBER: i32 = 1;

/// Days of a common year. C: `365`, `src/rtkcmn.c:1629`.
const DAYS_PER_YEAR: i64 = 365;

/// Years between two leap days. C: `4`, `src/rtkcmn.c:1629` and `1656`.
const YEARS_PER_LEAP_CYCLE: i32 = 4;

/// The year before `BASE_YEAR`, base of the leap days count. C: `1969`, `src/rtkcmn.c:1629`.
const LEAP_COUNT_BASE_YEAR: i32 = BASE_YEAR - 1;

/// First month after the leap day (March). C: `mon>=3`, `src/rtkcmn.c:1629`.
const MARCH: i32 = 3;

/// Correction of the day count: `doy` and the day of the month both start at 1.
/// C: `-2`, `src/rtkcmn.c:1629`.
const DAY_COUNT_CORRECTION: i64 = 2;

/// Days of four years including one leap year. C: `1461`, `src/rtkcmn.c:1653`.
const DAYS_PER_4_YEARS: i64 = DAYS_PER_YEAR * YEARS_PER_LEAP_CYCLE as i64 + 1;

/// Largest number of decimals of `format`. C: `12`, `src/rtkcmn.c:2004`.
const MAX_DECIMALS: usize = 12;

/// Base of the decimals. C: `10.0` in `pow(10.0,n)`, `src/rtkcmn.c:2005`.
const DECIMAL_BASE: f64 = 10.0;

/// Half of the last printed decimal unit. C: `0.5` in `0.5/pow(10.0,n)`, `src/rtkcmn.c:2005`.
const HALF_UNIT: f64 = 0.5;

/// Digits of the whole seconds in the text. C: `%02.0f` and `n<=0?2:n+3`, `src/rtkcmn.c:2007-2008`.
const SEC_INT_DIGITS: usize = 2;

/// Width of the decimal point in the text. C: the `3` of `n+3`, `src/rtkcmn.c:2008`.
const POINT_WIDTH: usize = 1;

/// Day of year of the first day of each month in a common year.
/// C: `doy` in `epoch2time`, `src/rtkcmn.c:1622`.
const DOY: [i32; 12] = [1, 32, 60, 91, 121, 152, 182, 213, 244, 274, 305, 335];

/// Days of each month over four years, starting with a common year after 1970.
/// C: `mday` in `time2epoch`, `src/rtkcmn.c:1644`.
const MDAY: [i64; 48] = [
    31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31, 31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31,
    31, 29, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31, 31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31,
];

/// Converts a whole number of a calendar field to the C type `int`.
/// An error when the value is not finite or does not fit (C casts with `(int)`).
fn int_field(v: f64) -> Result<i32, Error> {
    if v.is_finite() && (i32::MIN as f64..=i32::MAX as f64).contains(&v) {
        Ok(v as i32)
    } else {
        Err(Error::InvalidTime)
    }
}

/// Days from 1970-01-01 to the given day. C: `days` in `epoch2time`,
/// `src/rtkcmn.c:1629`. `year` is in 1970..=2099 and `mon` in 1..=12.
fn days_since_base(year: i32, mon: i32, day: i32) -> Option<i64> {
    i64::from(year - BASE_YEAR)
        .checked_mul(DAYS_PER_YEAR)?
        .checked_add(i64::from(
            (year - LEAP_COUNT_BASE_YEAR) / YEARS_PER_LEAP_CYCLE,
        ))?
        .checked_add(i64::from(*DOY.get((mon - FIRST_NUMBER) as usize)?))?
        .checked_add(i64::from(day))?
        .checked_sub(DAY_COUNT_CORRECTION)?
        .checked_add(i64::from(year % YEARS_PER_LEAP_CYCLE == 0 && mon >= MARCH))
}

/// A point in GPS time: whole seconds since 1970-01-01 00:00:00 and a fraction.
///
/// This is the C type `gtime_t` (`src/rtklib.h`). The fraction is in `0.0..=1.0`;
/// as in C, rounding can give exactly `1.0`. The valid calendar range is the years
/// 1970 to 2099.
///
/// Comparison (`==`, `<`, ...) follows C `timediff`: the sign of the difference of
/// the two times, so it is not a total order. A NaN fraction compares as
/// unordered, and a fraction of `1.0` against a tiny fraction of the next second
/// can compare as equal or in the wrong order, because of the rounding of the sum.
/// For this reason `Time` has no `Eq`, `Ord` or `Hash` on purpose.
///
/// There is no "no time" value: use `Option<Time>`.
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
    /// [`Error::InvalidTime`] for these. It also returns the error for a value that
    /// is not finite, for a field (the whole second counted) that does not fit the C
    /// type `int`, and for a result that does not fit in `i64`; it never clamps.
    pub fn from_calendar(ep: [f64; 6]) -> Result<Time, Error> {
        let year = int_field(math::trunc(ep[0]))?;
        let mon = int_field(math::trunc(ep[1]))?;
        let day = int_field(math::trunc(ep[2]))?;
        let hour = int_field(math::trunc(ep[3]))?;
        let min = int_field(math::trunc(ep[4]))?;
        let sec = math::floor(ep[5]);
        let whole = int_field(sec)?;
        if !YEAR_RANGE.contains(&year) || !(FIRST_NUMBER..=MONTHS_PER_YEAR).contains(&mon) {
            return Err(Error::InvalidTime);
        }
        // leap year if year%4==0 in 1901-2099
        let secs = days_since_base(year, mon, day)
            .and_then(|days| days.checked_mul(SECS_PER_DAY))
            .and_then(|s| s.checked_add(i64::from(hour).checked_mul(SECS_PER_HOUR)?))
            .and_then(|s| s.checked_add(i64::from(min).checked_mul(SECS_PER_MIN)?))
            .and_then(|s| s.checked_add(i64::from(whole)))
            .ok_or(Error::InvalidTime)?;
        Ok(Time {
            secs,
            frac: ep[5] - sec,
        })
    }

    /// Converts the time to a calendar time `[year, month, day, hour, minute, second]`.
    ///
    /// C: `time2epoch`, `src/rtkcmn.c:1642`. Correct for 1970 to 2099.
    ///
    /// Known difference K4: C divides toward zero (`src/rtkcmn.c:1651-1656`), so a
    /// time before 1970 gives a wrong date there. This function uses floor division
    /// and gives the true date of the proleptic Gregorian calendar (the year is
    /// right while the leap rule of 1901-2099 holds).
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
        let months = i64::from(MONTHS_PER_YEAR);
        let first = i64::from(FIRST_NUMBER);
        [
            (i64::from(BASE_YEAR)
                + days.div_euclid(DAYS_PER_4_YEARS) * i64::from(YEARS_PER_LEAP_CYCLE)
                + mon / months) as f64,
            (mon % months + first) as f64,
            (day + first) as f64,
            (sec / SECS_PER_HOUR) as f64,
            (sec % SECS_PER_HOUR / SECS_PER_MIN) as f64,
            (sec % SECS_PER_MIN) as f64 + self.frac,
        ]
    }

    /// Converts a GPS week number and the time of week (s) to a time.
    ///
    /// C: `gpst2time`, `src/rtkcmn.c:1672`. C sets the time of week to 0 when it is
    /// below -1E9 or above 1E9; this function returns [`Error::InvalidTime`] for
    /// that, and for a value that is not finite. For a negative time of week with a
    /// fraction the whole seconds are rounded down (C truncates and keeps a negative
    /// fraction); the result is the same time up to the rounding of the fraction.
    pub fn from_gps_week(week: i32, tow: f64) -> Result<Time, Error> {
        Time::from_week(GPS_EPOCH_SECS, MAX_TOW, week, tow)
    }

    /// The time of a week number and a time of week counted from `origin_secs`.
    /// An error when the time of week is not finite or its size is above `max_tow`.
    fn from_week(origin_secs: i64, max_tow: f64, week: i32, tow: f64) -> Result<Time, Error> {
        if !tow.is_finite() || !(-max_tow..=max_tow).contains(&tow) {
            return Err(Error::InvalidTime);
        }
        let whole = math::floor(tow);
        Ok(Time {
            secs: origin_secs + SECS_PER_WEEK * i64::from(week) + whole as i64,
            frac: tow - whole,
        })
    }

    /// Converts a BeiDou week number and the time of week (s) to a time.
    ///
    /// Time scale: the input is in BeiDou time (BDT), and so is the result. C: `bdt2time`,
    /// `src/rtkcmn.c:1732`. The week count starts at 2006-01-01 00:00:00 BDT (`bdt0`,
    /// `src/rtkcmn.c:169`). C sets the time of week to 0 when it is below -1E9 or above
    /// 1E9 (`src/rtkcmn.c:1736`); this function returns [`Error::InvalidTime`] for that,
    /// and for a value that is not finite, as [`Time::from_gps_week`] does. For a negative
    /// time of week with a fraction the whole seconds are rounded down (C truncates with
    /// `(int)sec` and keeps a negative fraction, `src/rtkcmn.c:1737-1738`); the result is
    /// the same time up to the rounding.
    ///
    /// Use [`Time::bdt_to_gps`] to get GPS time.
    ///
    /// ```
    /// use rtklib2_core::time::Time;
    ///
    /// let t = Time::from_bdt_week(0, 0.0)?;
    /// assert_eq!(t.to_calendar(), [2006.0, 1.0, 1.0, 0.0, 0.0, 0.0]);
    /// # Ok::<(), rtklib2_core::Error>(())
    /// ```
    pub fn from_bdt_week(week: i32, sow: f64) -> Result<Time, Error> {
        Time::from_week(BDT_EPOCH_SECS, MAX_BDT_SOW, week, sow)
    }

    /// Returns the GPS week number and the time of week (s).
    ///
    /// C: `time2gpst`, `src/rtkcmn.c:1687`.
    ///
    /// Known difference K4: C divides toward zero (`src/rtkcmn.c:1690-1694`), so a
    /// time before the GPS origin gives a week 0 and a negative time of week there.
    /// This function uses floor division: the week is negative and the time of week
    /// is in `0..604800` (plus the fraction). The week saturates at the `i32` limits.
    pub fn to_gps_week(self) -> (i32, f64) {
        let sec = self.secs.saturating_sub(GPS_EPOCH_SECS);
        let w = sec.div_euclid(SECS_PER_WEEK);
        let week = i32::try_from(w).unwrap_or(if w < 0 { i32::MIN } else { i32::MAX });
        (week, sec.rem_euclid(SECS_PER_WEEK) as f64 + self.frac)
    }

    /// Whole seconds since 1970-01-01 00:00:00 (`gtime_t.time`).
    pub fn secs(self) -> i64 {
        self.secs
    }

    /// Fraction of a second (`gtime_t.sec`), in `0.0..=1.0`.
    pub fn frac(self) -> f64 {
        self.frac
    }

    /// Moves the time by one week so that it is at most half a week from `reference`.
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

    /// Converts UTC to GPS time, with the leap seconds of 1981-07-01 and later.
    ///
    /// Time scale: the input is in UTC, the result is in GPS time. C: `utc2gpst`,
    /// `src/rtkcmn.c:1931`. The first row of the leap second table (newest first) whose
    /// start is not after the input gives the offset; before 1981-07-01 the time does
    /// not change.
    ///
    /// ```
    /// use rtklib2_core::time::Time;
    ///
    /// let utc = Time::from_calendar([2017.0, 1.0, 1.0, 0.0, 0.0, 0.0])?;
    /// let gps = utc.utc_to_gps();
    /// assert_eq!(gps - utc, 18.0);
    /// # Ok::<(), rtklib2_core::Error>(())
    /// ```
    pub fn utc_to_gps(self) -> Time {
        for row in &LEAPS {
            if row.start().is_some_and(|start| self - start >= 0.0) {
                return self + -row.utc_minus_gpst;
            }
        }
        self
    }

    /// Converts GPS time to UTC, with the leap seconds of 1981-07-01 and later.
    ///
    /// Time scale: the input is in GPS time, the result is in UTC. C: `gpst2utc`,
    /// `src/rtkcmn.c:1914`. The first row of the table (newest first) whose start is not
    /// after the shifted time gives the result; before 1981-07-01 the time does not change.
    /// UTC has no second 60: the GPS time of a leap second and the second before it give
    /// the same UTC, as in C.
    ///
    /// ```
    /// use rtklib2_core::time::Time;
    ///
    /// let gps = Time::from_calendar([2017.0, 1.0, 1.0, 0.0, 0.0, 18.0])?;
    /// assert_eq!(gps.gps_to_utc().to_calendar(), [2017.0, 1.0, 1.0, 0.0, 0.0, 0.0]);
    /// # Ok::<(), rtklib2_core::Error>(())
    /// ```
    pub fn gps_to_utc(self) -> Time {
        for row in &LEAPS {
            let shifted = self + row.utc_minus_gpst;
            if row.start().is_some_and(|start| shifted - start >= 0.0) {
                return shifted;
            }
        }
        self
    }

    /// Converts BeiDou time to GPS time: adds 14 s.
    ///
    /// Time scale: the input is in BDT, the result is in GPS time. C: `bdt2gpst`,
    /// `src/rtkcmn.c:1958`.
    pub fn bdt_to_gps(self) -> Time {
        self + GPST_MINUS_BDT
    }

    /// Converts GPS time to BeiDou time: subtracts 14 s.
    ///
    /// Time scale: the input is in GPS time, the result is in BDT. C: `gpst2bdt`,
    /// `src/rtkcmn.c:1948`.
    pub fn gps_to_bdt(self) -> Time {
        self - GPST_MINUS_BDT
    }

    /// Moves the time by one day so that it is at most half a day from `reference`.
    ///
    /// C: `adjday`, `src/rinex.c:169`. It moves by one day only, as C does: a time more
    /// than half a day before `reference` gets one day more, a time more than half a
    /// day after gets one day less. A GLONASS record has a time of the day; this
    /// function puts it on the right day. Both times must be in the same time scale; the
    /// result is in that scale.
    ///
    /// ```
    /// use rtklib2_core::time::Time;
    ///
    /// let reference = Time::from_calendar([2020.0, 6.0, 15.0, 0.0, 10.0, 0.0])?;
    /// let record = Time::from_calendar([2020.0, 6.0, 14.0, 23.0, 50.0, 0.0])?;
    /// assert_eq!(record.adjust_day(reference), record);
    /// let late = Time::from_calendar([2020.0, 6.0, 15.0, 23.0, 50.0, 0.0])?;
    /// assert_eq!(late.adjust_day(reference), record);
    /// # Ok::<(), rtklib2_core::Error>(())
    /// ```
    pub fn adjust_day(self, reference: Time) -> Time {
        let tt = self - reference;
        if tt < -HALF_DAY {
            return self + SECS_PER_DAY as f64;
        }
        if tt > HALF_DAY {
            return self - SECS_PER_DAY as f64;
        }
        self
    }

    /// Day of the year as a number: 1.0 at the start of 1 January, with the fraction of
    /// the day.
    ///
    /// C: `time2doy`, `src/rtkcmn.c:2016-2023`. The result is the time since the start
    /// of the calendar year divided by one day, plus 1.0. For a time outside the valid
    /// calendar range (1970 to 2099), C `epoch2time` gives time 0 for the start of the
    /// year (`src/rtkcmn.c:1620`); this function does the same.
    ///
    /// ```
    /// use rtklib2_core::time::Time;
    ///
    /// let time = Time::from_calendar([2005.0, 12.0, 31.0, 12.0, 0.0, 0.0])?;
    /// assert_eq!(time.day_of_year(), 365.5);
    /// # Ok::<(), rtklib2_core::Error>(())
    /// ```
    pub fn day_of_year(self) -> f64 {
        let ep = self.to_calendar();
        let start = Time::from_calendar([ep[0], 1.0, 1.0, 0.0, 0.0, 0.0])
            .unwrap_or(Time { secs: 0, frac: 0.0 });
        (self - start) / SECS_PER_DAY as f64 + 1.0
    }

    /// Formats the time as `yyyy/mm/dd hh:mm:ss.sss` with `decimals` decimals (at most 12).
    ///
    /// C: `time2str`, `src/rtkcmn.c:2000`. When the fraction rounds up to the next
    /// second, the second is increased first, as in C (`src/rtkcmn.c:2005`).
    pub fn format(self, decimals: usize) -> String {
        let n = decimals.min(MAX_DECIMALS);
        let mut t = self;
        if 1.0 - t.frac < HALF_UNIT / math::powi(DECIMAL_BASE, n as i32) {
            t.secs = t.secs.saturating_add(1);
            t.frac = 0.0;
        }
        let ep = t.to_calendar();
        let width = if n == 0 {
            SEC_INT_DIGITS
        } else {
            n + SEC_INT_DIGITS + POINT_WIDTH
        };
        format!(
            "{:04.0}/{:02.0}/{:02.0} {:02.0}:{:02.0}:{:0width$.n$}",
            ep[0], ep[1], ep[2], ep[3], ep[4], ep[5]
        )
    }
}

impl Add<f64> for Time {
    type Output = Time;

    /// Adds `dt` seconds. C: `timeadd`, `src/rtkcmn.c:1762`.
    ///
    /// The whole seconds saturate at the `i64` limits. A `dt` that is not finite
    /// gives a time with a NaN fraction.
    fn add(self, dt: f64) -> Time {
        let mut t = self;
        t.frac += dt;
        let tt = math::floor(t.frac);
        t.secs = t.secs.saturating_add(tt as i64);
        t.frac -= tt;
        t
    }
}

impl Sub<f64> for Time {
    type Output = Time;

    /// Subtracts `dt` seconds: `self + (-dt)`. The whole seconds saturate, as in `Add<f64>`.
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
        // t_time.c:71-72 ep0
        let ep = cal([1980.0, 1.0, 6.0, 0.0, 0.0, 0.0]).to_calendar();
        assert_eq!(ep, [1980.0, 1.0, 6.0, 0.0, 0.0, 0.0]);
        // t_time.c:73-74 ep1, tolerance 1E-14
        let ep = cal([2004.0, 2.0, 28.0, 2.0, 0.0, 59.999999]).to_calendar();
        assert_eq!(ep[..5], [2004.0, 2.0, 28.0, 2.0, 0.0]);
        assert!(near(ep[5], 59.999999));
        // t_time.c:75-76 ep2
        let ep = cal([2004.0, 2.0, 29.0, 2.0, 0.0, 30.0]).to_calendar();
        assert_eq!(ep, [2004.0, 2.0, 29.0, 2.0, 0.0, 30.0]);
        // t_time.c:77-78 ep3
        let ep = cal([2004.0, 12.0, 31.0, 23.0, 59.0, 59.999999]).to_calendar();
        assert_eq!(ep[..5], [2004.0, 12.0, 31.0, 23.0, 59.0]);
        assert!(near(ep[5], 59.999999));
        // t_time.c:79-80 ep4
        let ep = cal([2037.0, 10.0, 1.0, 0.0, 0.0, 0.0]).to_calendar();
        assert_eq!(ep, [2037.0, 10.0, 1.0, 0.0, 0.0, 0.0]);
        // t_time.c:82-83 ep5
        let ep = cal([2049.0, 2.0, 3.0, 4.0, 5.0, 6.0]).to_calendar();
        assert_eq!(ep, [2049.0, 2.0, 3.0, 4.0, 5.0, 6.0]);
        // t_time.c:84-85 ep6
        let ep = cal([2099.0, 12.0, 31.0, 23.0, 59.0, 59.999999]).to_calendar();
        assert_eq!(ep[..5], [2099.0, 12.0, 31.0, 23.0, 59.0]);
        assert!(near(ep[5], 59.999999));
    }

    /// t_time.c:89-105 utest3 loop over every day of 1970..=2099.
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

    /// t_time.c:109-142 utest4, explicit values.
    #[test]
    fn utest4_gps_week_to_calendar() {
        // t_time.c:115-116
        let t = Time::from_gps_week(0, 0.0).unwrap();
        assert_eq!(t.to_calendar(), [1980.0, 1.0, 6.0, 0.0, 0.0, 0.0]);
        // t_time.c:117-118
        let t = Time::from_gps_week(1400, 86400.0).unwrap();
        assert_eq!(t.to_calendar(), [2006.0, 11.0, 6.0, 0.0, 0.0, 0.0]);
        // t_time.c:119-120
        let t = Time::from_gps_week(1400, 86400.0 * 7.0 - 1.0).unwrap();
        assert_eq!(t.to_calendar(), [2006.0, 11.0, 11.0, 23.0, 59.0, 59.0]);
        // t_time.c:121-122
        let t = Time::from_gps_week(1400, 86400.0 * 7.0).unwrap();
        assert_eq!(t.to_calendar(), [2006.0, 11.0, 12.0, 0.0, 0.0, 0.0]);
        // t_time.c:123-124
        let t = Time::from_gps_week(1401, 0.0).unwrap();
        assert_eq!(t.to_calendar(), [2006.0, 11.0, 12.0, 0.0, 0.0, 0.0]);
        // t_time.c:126-127
        let t = Time::from_gps_week(4000, 0.0).unwrap();
        assert_eq!(t.to_calendar(), [2056.0, 9.0, 3.0, 0.0, 0.0, 0.0]);
        // t_time.c:128-129
        let t = Time::from_gps_week(6260, 345600.0).unwrap();
        assert_eq!(t.to_calendar(), [2099.0, 12.0, 31.0, 0.0, 0.0, 0.0]);
    }

    /// t_time.c:133-141 utest4 loop, weeks 1000..=6260, step 3600 s.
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

    /// t_time.c:167-187 utest6.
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
        // t_time.c:234 has 59.1234567890123456. This literal is the same f64 with
        // 17 significant digits, because clippy rejects the longer text.
        let ep0 = [1970.0, 12.0, 31.0, 23.0, 59.0, 59.123_456_789_012_344];
        let ep1 = [2004.0, 1.0, 1.0, 0.0, 0.0, 0.0];
        let ep2 = [2006.0, 2.0, 28.0, 23.0, 59.0, 59.9999995];
        assert_eq!(cal(ep0).format(0), "1970/12/31 23:59:59"); // t_time.c:239-241
        // t_time.c:242-244, n = -1 is clamped to 0 in C. The argument is usize here,
        // so this case is covered by decimals 0.
        assert_eq!(cal(ep0).format(10), "1970/12/31 23:59:59.1234567890"); // t_time.c:245-247
        assert_eq!(cal(ep1).format(0), "2004/01/01 00:00:00"); // t_time.c:248-250
        // t_time.c:251-253, n = 16 is clamped to 12.
        assert_eq!(cal(ep1).format(16), "2004/01/01 00:00:00.000000000000");
        assert_eq!(cal(ep2).format(0), "2006/03/01 00:00:00"); // t_time.c:254-256
        assert_eq!(cal(ep2).format(6), "2006/03/01 00:00:00.000000"); // t_time.c:257-259
        assert_eq!(cal(ep2).format(7), "2006/02/28 23:59:59.9999995"); // t_time.c:260-262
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

    /// A field that does not fit the C type `int` gives an error, not a clamped time
    /// (`epoch2time` casts every field to `int`, rtkcmn.c:1624, 1630 and 1631).
    #[test]
    fn calendar_field_beyond_int_is_error() {
        let two31 = 2_147_483_648.0;
        let with = |i: usize, v: f64| {
            let mut ep = [2000.0, 1.0, 1.0, 0.0, 0.0, 0.0];
            ep[i] = v;
            Time::from_calendar(ep)
        };
        for i in 2..6 {
            assert_eq!(with(i, two31), Err(Error::InvalidTime), "field {i}");
            assert_eq!(with(i, -two31 - 1.0), Err(Error::InvalidTime), "field {i}");
            assert_eq!(with(i, 1e18), Err(Error::InvalidTime), "field {i}");
            assert_eq!(with(i, -9.2e18), Err(Error::InvalidTime), "field {i}");
            // The limits of `int` are valid inputs.
            assert!(with(i, two31 - 1.0).is_ok(), "field {i}");
            assert!(with(i, -two31).is_ok(), "field {i}");
        }
        // Seconds near the limits of i64 and the whole part beyond i32.
        assert_eq!(with(5, 9.2e18), Err(Error::InvalidTime));
        assert_eq!(with(5, 9.223372036854775e18), Err(Error::InvalidTime));
        assert_eq!(with(5, 1e300), Err(Error::InvalidTime));
        // A year or a month beyond `int` is outside the valid range as well.
        assert_eq!(with(0, two31), Err(Error::InvalidTime));
        assert_eq!(with(1, -two31 - 1.0), Err(Error::InvalidTime));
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

    /// `timeadd` normalizes the fraction (`floor` of the sum, rtkcmn.c:1766): a negative
    /// fraction borrows a second. Expected values: the rule of that line.
    #[test]
    fn add_keeps_fraction_in_range() {
        let t = cal([2000.0, 1.0, 1.0, 0.0, 0.0, 0.0]) + -0.25;
        assert_eq!(t.to_calendar(), [1999.0, 12.0, 31.0, 23.0, 59.0, 59.75]);
        assert_eq!(t.frac(), 0.75);
    }

    /// Comparison is the sign of the difference: `timediff`, rtkcmn.c:1776, as C code
    /// compares times. Expected values: the rule of that line.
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
        // More than half a week later: moves one week back (rinex.c:165).
        assert_eq!((r + 302401.0).adjust_week(r), r + 302401.0 - 604800.0);
        // More than half a week earlier: moves one week forward (rinex.c:164).
        assert_eq!((r - 302401.0).adjust_week(r), r - 302401.0 + 604800.0);
        // Exactly half a week, and inside the window, stay.
        assert_eq!((r + 302400.0).adjust_week(r), r + 302400.0);
        assert_eq!((r - 302400.0).adjust_week(r), r - 302400.0);
        assert_eq!((r + 10.0).adjust_week(r), r + 10.0);
    }

    /// `time2str` rolls the second when the fraction rounds to 1: rtkcmn.c:2005.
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

    /// Times at the limits of the `i64` range give no panic and no wrap (RR-4-F1).
    #[test]
    fn extreme_times_do_not_panic() {
        let base = cal([1975.0, 1.0, 1.0, 0.0, 0.0, 0.0]);
        for dt in [
            f64::NEG_INFINITY,
            f64::INFINITY,
            f64::NAN,
            -1e19,
            1e19,
            -1e300,
            1e300,
            -9.2e18,
            9.2e18,
        ] {
            for t in [base + dt, base - dt, (base + dt) + dt] {
                let (week, tow) = t.to_gps_week();
                if !t.frac().is_nan() {
                    assert!((0.0..=604_801.0).contains(&tow), "tow {tow} for dt {dt}");
                }
                let _ = week;
                let _ = t.to_calendar();
                let _ = t.format(3);
                let _ = t.format(0);
                let _ = t - base;
                let _ = t.partial_cmp(&base);
            }
        }
        assert_eq!(
            Time::from_calendar([2000.0, 1.0, 1.0, 0.0, 0.0, 1e300]),
            Err(Error::InvalidTime)
        );
        let _ = Time::from_calendar([2000.0, 1.0, 1.0, 1e300, -1e300, 0.0]);
    }

    /// Known difference K4: `to_calendar` and `to_gps_week` use floor division.
    /// C divides toward zero (rtkcmn.c:1651-1656 and 1690-1694), which is wrong
    /// before 1970 and before the GPS origin. The expected values for the times
    /// before 1970 come from the POSIX definition of the time: 86400 s per day,
    /// proleptic Gregorian calendar, second 0 is 1970-01-01 00:00:00.
    #[test]
    fn k4_times_before_1970_and_before_gps_origin() {
        let epoch = cal([1970.0, 1.0, 1.0, 0.0, 0.0, 0.0]);
        // C rule, 1970 or later: the second 951868800 is 2000-03-01 00:00:00
        // (10957 days to 2000-01-01, 31 + 29 days more, times 86400).
        let t = epoch + 951_868_800.0;
        assert_eq!(t.secs(), 951_868_800);
        assert_eq!(t.to_calendar(), [2000.0, 3.0, 1.0, 0.0, 0.0, 0.0]);
        // C rule: week = sec / 604800, tow = sec - week * 604800 (rtkcmn.c:1691-1694).
        // 1980-01-13 00:00:00.5 is one week and 0.5 s after the GPS origin.
        let t = cal([1980.0, 1.0, 13.0, 0.0, 0.0, 0.5]);
        assert_eq!(t.to_gps_week(), (1, 0.5));
        // POSIX: -1 s is 1969-12-31 23:59:59.
        let t = epoch + -1.0;
        assert_eq!(t.secs(), -1);
        assert_eq!(t.to_calendar(), [1969.0, 12.0, 31.0, 23.0, 59.0, 59.0]);
        assert_eq!(t.format(3), "1969/12/31 23:59:59.000");
        // POSIX: -1.25 s is 1969-12-31 23:59:58.75.
        let t = epoch + -1.25;
        assert_eq!(t.to_calendar(), [1969.0, 12.0, 31.0, 23.0, 59.0, 58.75]);
        assert_eq!(t.format(3), "1969/12/31 23:59:58.750");
        // POSIX: 1968 is a leap year, 1968-01-01 is day -731, so 1968-02-29 is day
        // -672. Add 1 h 1 min 1 s.
        let t = epoch + (-672.0 * 86400.0 + 3661.0);
        assert_eq!(t.to_calendar(), [1968.0, 2.0, 29.0, 1.0, 1.0, 1.0]);
        assert_eq!(t.format(0), "1968/02/29 01:01:01");
        // The second before the GPS origin is week -1, tow 604799.
        let origin = Time::from_gps_week(0, 0.0).unwrap();
        let t = origin + -1.0;
        assert_eq!(t.to_gps_week(), (-1, 604_799.0));
        assert_eq!(t.to_calendar(), [1980.0, 1.0, 5.0, 23.0, 59.0, 59.0]);
        // One week and half a second before the origin is week -2, tow 604799.5.
        let t = origin + -(604_800.0 + 0.5);
        assert_eq!(t.to_gps_week(), (-2, 604_799.5));
    }

    /// A fraction of exactly 1.0 rolls the second in `format`: `time2str`, rtkcmn.c:2005
    /// (`1.0-t.sec` is 0, below `0.5/pow(10.0,n)`).
    #[test]
    fn format_fraction_one_rolls_over() {
        let t = cal([2000.0, 1.0, 1.0, 0.0, 0.0, -1e-20]);
        assert_eq!(t.frac(), 1.0);
        assert_eq!(t.secs(), 946_684_799);
        assert_eq!(t.format(3), "2000/01/01 00:00:00.000");
        assert_eq!(t.format(0), "2000/01/01 00:00:00");
        assert_eq!(t.format(12), "2000/01/01 00:00:00.000000000000");
    }

    /// A negative time of week with a fraction (`gpst2time`, rtkcmn.c:1672-1679):
    /// the time minus the time of the same week with tow 0 equals the tow, within
    /// the tolerance of utest3 (t_time.c:74, 78 and 85 use 1E-14).
    #[test]
    fn gps_week_negative_tow_with_fraction() {
        for (week, tow) in [(1000, -0.25), (1000, -1.5), (2000, -86400.75), (0, -0.1)] {
            let t = Time::from_gps_week(week, tow).unwrap();
            let t0 = Time::from_gps_week(week, 0.0).unwrap();
            assert!(((t - t0) - tow).abs() < 1e-14, "week {week} tow {tow}");
            assert!((0.0..=1.0).contains(&t.frac()));
        }
    }

    #[test]
    fn error_display() {
        assert_eq!(Error::InvalidTime.to_string(), "invalid time");
    }

    // Source of the next tests: the leap second table `leaps`, rtkcmn.c:172-189, the
    // functions `utc2gpst` (rtkcmn.c:1931-1939), `gpst2utc` (rtkcmn.c:1914-1924),
    // `bdt2time` (rtkcmn.c:1732-1740), `gpst2bdt` and `bdt2gpst` (rtkcmn.c:1948-1961),
    // `adjday` (rinex.c:169-175) and t_time.c utest7 and utest8.

    /// The rows of `leaps`, rtkcmn.c:172-189: (line, year, month, day, GPST - UTC (s) from
    /// that day on, the same value of the next older row; 0 for the oldest row).
    const LEAP_ROWS: [(u32, f64, f64, f64, f64, f64); 18] = [
        (172, 2017.0, 1.0, 1.0, 18.0, 17.0),
        (173, 2015.0, 7.0, 1.0, 17.0, 16.0),
        (174, 2012.0, 7.0, 1.0, 16.0, 15.0),
        (175, 2009.0, 1.0, 1.0, 15.0, 14.0),
        (176, 2006.0, 1.0, 1.0, 14.0, 13.0),
        (177, 1999.0, 1.0, 1.0, 13.0, 12.0),
        (178, 1997.0, 7.0, 1.0, 12.0, 11.0),
        (179, 1996.0, 1.0, 1.0, 11.0, 10.0),
        (180, 1994.0, 7.0, 1.0, 10.0, 9.0),
        (181, 1993.0, 7.0, 1.0, 9.0, 8.0),
        (182, 1992.0, 7.0, 1.0, 8.0, 7.0),
        (183, 1991.0, 1.0, 1.0, 7.0, 6.0),
        (184, 1990.0, 1.0, 1.0, 6.0, 5.0),
        (185, 1988.0, 1.0, 1.0, 5.0, 4.0),
        (186, 1985.0, 7.0, 1.0, 4.0, 3.0),
        (187, 1983.0, 7.0, 1.0, 3.0, 2.0),
        (188, 1982.0, 7.0, 1.0, 2.0, 1.0),
        (189, 1981.0, 7.0, 1.0, 1.0, 0.0),
    ];

    /// One row of `LEAP_ROWS` per C line: at the start of the row `utc2gpst` adds the
    /// row value, one second before it adds the value of the older row.
    #[test]
    fn utc_to_gps_at_every_leap_row() {
        for (line, y, m, d, leap, older) in LEAP_ROWS {
            let start = cal([y, m, d, 0.0, 0.0, 0.0]);
            assert_eq!((start.utc_to_gps() - start), leap, "at, rtkcmn.c:{line}");
            let before = start - 1.0;
            assert_eq!(
                (before.utc_to_gps() - before),
                older,
                "before, rtkcmn.c:{line}"
            );
        }
        // Before the oldest row (rtkcmn.c:189) the time does not change.
        let early = cal([1980.0, 1.0, 6.0, 0.0, 0.0, 0.0]);
        assert_eq!(early.utc_to_gps(), early);
    }

    /// The same rows for `gpst2utc`: at GPST = start + leap the UTC is the start; two
    /// seconds before that the older offset applies (the second before the start).
    #[test]
    fn gps_to_utc_at_every_leap_row() {
        for (line, y, m, d, leap, _older) in LEAP_ROWS {
            let start = cal([y, m, d, 0.0, 0.0, 0.0]);
            let at = start + leap;
            assert_eq!(at.gps_to_utc(), start, "at, rtkcmn.c:{line}");
            let before = start + (leap - 2.0);
            assert_eq!(before.gps_to_utc(), start - 1.0, "before, rtkcmn.c:{line}");
        }
    }

    /// utest7, t_time.c:189-215: `gpst2utc` on seven times.
    #[test]
    fn utest7_gps_to_utc() {
        let near = |a: f64, b: f64| (a - b).abs() < 1e-14;
        // t_time.c:191 ep0 and :201.
        let t = cal([1980.0, 1.0, 6.0, 0.0, 0.0, 0.0]).gps_to_utc();
        assert_eq!(t.to_calendar(), [1980.0, 1.0, 6.0, 0.0, 0.0, 0.0]);
        // t_time.c:192 ep1 and :203.
        let ep = cal([1992.0, 7.0, 1.0, 0.0, 0.0, 6.999999])
            .gps_to_utc()
            .to_calendar();
        assert!(ep[..5] == [1992.0, 6.0, 30.0, 23.0, 59.0] && near(ep[5], 59.999999));
        // t_time.c:193 ep2 and :205.
        let t = cal([1992.0, 7.0, 1.0, 0.0, 0.0, 7.0]).gps_to_utc();
        assert_eq!(t.to_calendar(), [1992.0, 7.0, 1.0, 0.0, 0.0, 0.0]);
        // t_time.c:194 ep3 and :207.
        let t = cal([1992.0, 7.0, 1.0, 0.0, 0.0, 8.0]).gps_to_utc();
        assert_eq!(t.to_calendar(), [1992.0, 7.0, 1.0, 0.0, 0.0, 0.0]);
        // t_time.c:195 ep4 and :209.
        let ep = cal([2004.0, 12.0, 31.0, 23.0, 59.0, 59.999999])
            .gps_to_utc()
            .to_calendar();
        assert!(ep[..5] == [2004.0, 12.0, 31.0, 23.0, 59.0] && near(ep[5], 46.999999));
        // t_time.c:196 ep5 and :211.
        let t = cal([2006.0, 1.0, 1.0, 0.0, 0.0, 0.0]).gps_to_utc();
        assert_eq!(t.to_calendar(), [2005.0, 12.0, 31.0, 23.0, 59.0, 47.0]);
        // t_time.c:197 ep6 and :213.
        let t = cal([2038.0, 1.0, 1.0, 0.0, 0.0, 0.0]).gps_to_utc();
        assert_eq!(t.to_calendar(), [2037.0, 12.0, 31.0, 23.0, 59.0, 42.0]);
    }

    /// utest8, t_time.c:217-230: `utc2gpst` then `gpst2utc` gives the input, every day from
    /// 1980-01-06 up to 2010-12-31 (the loop of `t_time.c:224-227`).
    #[test]
    fn utest8_round_trip() {
        let mut t0 = cal([1980.0, 1.0, 6.0, 0.0, 0.0, 0.0]);
        let t1 = cal([2010.0, 12.0, 31.0, 23.0, 59.0, 59.999999]);
        let mut days = 0;
        while t0.secs() < t1.secs() {
            let t3 = t0.utc_to_gps().gps_to_utc();
            assert_eq!((t3.secs(), t3.frac()), (t0.secs(), t0.frac()), "day {days}");
            t0 = t0 + SECS_PER_DAY as f64;
            days += 1;
        }
        assert!(days > 11_000);
    }

    /// Two GPS times map to one UTC second around a leap second: the second 60 of UTC has
    /// no value, as in `gpst2utc` (rtkcmn.c:1919-1923).
    #[test]
    fn gps_to_utc_leap_second_has_no_second_60() {
        let a = cal([2017.0, 1.0, 1.0, 0.0, 0.0, 17.0]).gps_to_utc();
        let b = cal([2017.0, 1.0, 1.0, 0.0, 0.0, 18.0]).gps_to_utc();
        assert_eq!(a.to_calendar(), [2017.0, 1.0, 1.0, 0.0, 0.0, 0.0]);
        assert_eq!(b.to_calendar(), [2017.0, 1.0, 1.0, 0.0, 0.0, 0.0]);
        let c = cal([2017.0, 1.0, 1.0, 0.0, 0.0, 16.0]).gps_to_utc();
        assert_eq!(c.to_calendar(), [2016.0, 12.0, 31.0, 23.0, 59.0, 59.0]);
    }

    /// `bdt0` is 2006-01-01 00:00:00, rtkcmn.c:169; `bdt2time`, rtkcmn.c:1732-1740.
    #[test]
    fn bdt_week_zero_is_the_bdt_origin() {
        let t = Time::from_bdt_week(0, 0.0).unwrap();
        assert_eq!(t, cal([2006.0, 1.0, 1.0, 0.0, 0.0, 0.0]));
        assert_eq!(t.secs(), BDT_EPOCH_SECS);
        // One week and 1.5 s later; 604800 = 86400*7 (rtkcmn.c:1737).
        let u = Time::from_bdt_week(1, 1.5).unwrap();
        assert_eq!(u - t, 604801.5);
        // Week 100 differs from week 1 by 99 weeks: a week is not a day.
        let v = Time::from_bdt_week(100, 0.0).unwrap();
        assert_eq!(v - t, 100.0 * 604800.0);
    }

    /// 2006-01-01 00:00 BDT = 2006-01-01 00:00 UTC (rtkcmn.c:1944): `bdt_to_gps` of it is
    /// `utc_to_gps` of the same calendar time, 14 s (rtkcmn.c:176 and 1960).
    #[test]
    fn bdt_to_gps_agrees_with_leap_table() {
        let bdt = Time::from_bdt_week(0, 0.0).unwrap();
        let utc = cal([2006.0, 1.0, 1.0, 0.0, 0.0, 0.0]);
        assert_eq!(bdt.bdt_to_gps(), utc.utc_to_gps());
        assert_eq!(bdt.bdt_to_gps() - bdt, 14.0);
        // The other direction, rtkcmn.c:1950; round trip of both.
        assert_eq!(bdt.gps_to_bdt() - bdt, -14.0);
        assert_eq!(bdt.bdt_to_gps().gps_to_bdt(), bdt);
        assert_eq!(bdt.gps_to_bdt().bdt_to_gps(), bdt);
    }

    /// `bdt2time` sets the seconds to 0 in C for |sow| > 1E9: rtkcmn.c:1736.
    #[test]
    fn bdt_week_sow_out_of_range_is_error() {
        assert_eq!(Time::from_bdt_week(0, 2e9), Err(Error::InvalidTime));
        assert_eq!(Time::from_bdt_week(0, -2e9), Err(Error::InvalidTime));
        assert_eq!(Time::from_bdt_week(0, 1e9 + 1.0), Err(Error::InvalidTime));
        assert_eq!(Time::from_bdt_week(0, f64::NAN), Err(Error::InvalidTime));
        assert_eq!(
            Time::from_bdt_week(0, f64::INFINITY),
            Err(Error::InvalidTime)
        );
        // The limits themselves are accepted (rtkcmn.c:1736 tests `sec<-1E9||1E9<sec`).
        assert!(Time::from_bdt_week(0, 1e9).is_ok());
        assert!(Time::from_bdt_week(0, -1e9).is_ok());
        assert!(Time::from_bdt_week(i32::MAX, 0.0).is_ok());
    }

    /// `adjday`, rinex.c:169-175: the window is exactly half a day; both directions.
    #[test]
    fn adjust_day_window_and_directions() {
        let r = cal([2020.0, 6.0, 15.0, 12.0, 0.0, 0.0]);
        // t - t0 = -43200: not below the limit (rinex.c:172), no change.
        assert_eq!((r - 43200.0).adjust_day(r), r - 43200.0);
        // t - t0 = -43201: one day forward (rinex.c:172).
        assert_eq!((r - 43201.0).adjust_day(r), r - 43201.0 + 86400.0);
        // t - t0 = +43200: no change (rinex.c:173).
        assert_eq!((r + 43200.0).adjust_day(r), r + 43200.0);
        // t - t0 = +43201: one day back (rinex.c:173).
        assert_eq!((r + 43201.0).adjust_day(r), r + 43201.0 - 86400.0);
        assert_eq!(r.adjust_day(r), r);
        // It moves by one day only, as C does (not to the nearest day).
        assert_eq!((r + 200000.0).adjust_day(r), r + 200000.0 - 86400.0);
    }

    /// Negative time of week with a fraction, as `gps_week_negative_tow_with_fraction`.
    /// rtkcmn.c:1737 `t.time+=(time_t)86400*7*week+(int)sec;` and 1738 `t.sec=sec-(int)sec;`
    /// give for week 1 and sec -0.25 the moment BDT origin + 604800 s - 0.25 s.
    #[test]
    fn bdt_week_negative_sow_with_fraction() {
        let origin = Time::from_bdt_week(0, 0.0).unwrap();
        for (week, sow, expected) in [
            (1, -0.25, 604800.0 - 0.25),
            (1, -1.5, 604800.0 - 1.5),
            (2, -86400.75, 2.0 * 604800.0 - 86400.75),
            (0, -0.1, -0.1),
        ] {
            let t = Time::from_bdt_week(week, sow).unwrap();
            assert!(
                ((t - origin) - expected).abs() < 1e-9,
                "week {week} sow {sow}"
            );
            assert!((0.0..=1.0).contains(&t.frac()));
        }
        // The exact case: 0.25 is exact in f64.
        let t = Time::from_bdt_week(1, -0.25).unwrap();
        assert_eq!(t - origin, 604799.75);
    }

    /// The BeiDou origin as a calendar time.
    #[test]
    fn bdt_epoch_constant() {
        assert_eq!(
            BDT_EPOCH_SECS,
            cal([2006.0, 1.0, 1.0, 0.0, 0.0, 0.0]).secs()
        );
    }

    /// t_time.c:281-293 utest11: `time2doy`, tolerance 1E-6.
    #[test]
    fn day_of_year_matches_utest11() {
        let cases = [
            ([2004.0, 1.0, 1.0, 0.0, 0.0, 0.0], 1.0),
            ([2004.0, 12.0, 31.0, 0.0, 0.0, 0.0], 366.0),
            ([2005.0, 12.0, 31.0, 12.0, 0.0, 0.0], 365.5),
        ];
        for (ep, expected) in cases {
            assert!((cal(ep).day_of_year() - expected).abs() < 1e-6, "{ep:?}");
        }
    }
}
