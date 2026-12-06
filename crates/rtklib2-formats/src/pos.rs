// Derived from RTKLIB-EX (commit 62d4677), Copyright (c) 2007-2020, T. Takasu. BSD 2-Clause license, see LICENSE.

//! The `.pos` solution file of RTKLIB.
//!
//! [`PosWriter`] writes the file that the C program `rnx2rtkp` writes with its default
//! options: latitude, longitude and ellipsoidal height in degrees and metres (WGS84),
//! the time as GPS week and time of week with 3 decimals, a single space between the
//! fields, the header on, no option lines and no velocity. The other formats of the C
//! program (XYZ, ENU, UTC, JST, degrees-minutes-seconds, velocity, option lines) are not
//! written yet.
//!
//! The C call chain that gives the bytes is `outheader` (`src/postpos.c:135`), which
//! calls `outsolhead` (`src/solution.c:1826`) and `outsolheads` (`src/solution.c:1633`)
//! for the legend, and `outsols` (`src/solution.c:1725`), which calls `outpos`
//! (`src/solution.c:1234`) for each solution. The number formats follow the C `printf`
//! rule (C11 7.21.6.1): the value is rounded to the printed decimals from its exact
//! value, half to even; Rust float formatting does the same. A negative value that
//! rounds to zero keeps its sign in both (`-0.0000`).
//!
//! # Line ends
//!
//! The header lines of `outheader` end with LF (`\n`). The two legend lines and every
//! solution line end with CR LF (`\r\n`, `src/solution.c:1652`, `:1706` and `:1275`). The
//! writer writes exactly these bytes on every host.
//!
//! # Known difference K10
//!
//! C stores the covariance of a solution as `float` (`src/pntpos.c:451-454`). The
//! writer prints [`Solution::enu_deviations`], which is `f64`, so a standard deviation
//! can differ from the C file in its last digit (one print step, 0.0001 m).
//!
//! # Values that C prints differently
//!
//! - A value that is NaN: the writer prints `NaN`; C `printf` prints `nan` (or `-nan`
//!   on some systems). A standard deviation on the diagonal is never NaN: it is 0.0
//!   for a NaN (`sqrt_or_zero`, C macro `SQRT`, `src/solution.c:63`). The three
//!   signed roots (C `sqvar`, `src/solution.c:132`) and the other values can be NaN.
//! - A value that is infinite: both print `inf` or `-inf`.
//! - A value that is wider than its column: both print all digits and the line gets
//!   longer; nothing is cut and no value is clamped. C writes into a buffer of
//!   `MAXSOLMSG` bytes (`src/rtklib.h:288`) and the writer builds a `String`, so the
//!   writer has no limit of the line length.
//! - A time before the GPS start: the writer prints the week of [`Time::to_gps_week`],
//!   which uses floor division (a negative week and a time of week in `0..604800`,
//!   known difference K4). C `time2gpst` (`src/rtkcmn.c:1687-1695`) divides toward zero:
//!   for a time less than one week before the GPS start it prints week 0 with a
//!   negative time of week (the whole seconds are negative and the fraction `t.sec`,
//!   below 1, is added after them, so the sum stays below 0), for an earlier time a
//!   negative week with a time of week from -604800 (not included) to below 1.
//! - A time whose week does not fit `i32` (known difference K12): [`Time::to_gps_week`]
//!   stops the week at `i32::MIN` or `i32::MAX`, and the time of week still comes from
//!   the whole number of seconds, so the pair is not a valid week and time of week.
//!   The writer prints these two numbers. C casts the week to `int` (`src/rtkcmn.c:1691`),
//!   which is implementation-defined for such a value (C11 6.3.1.3 paragraph 3).
//! - An empty program text (known difference K12): the writer prints it as it is, the
//!   line `% program   : `. C prints `RTKLIB ver.<version> <patch level>` then
//!   (`src/postpos.c:150-152`); `rnx2rtkp` always sets the text
//!   (`app/consapp/rnx2rtkp/rnx2rtkp.c:115`), so this case does not occur in C runs.
//! - The week rollover (see below) at the largest `i32` week prints the week as a
//!   number one above it; C overflows an `int` there, which is undefined.
//!
//! ```
//! use rtklib2_core::spp::{Solution, SolutionStatus};
//! use rtklib2_core::time::Time;
//! use rtklib2_formats::pos::{PosHeader, PosWriter};
//!
//! let first = Time::from_gps_week(1316, 518400.0)?;
//! let last = Time::from_gps_week(1316, 521970.0)?;
//! let header = PosHeader {
//!     program: "my program".to_string(),
//!     inputs: vec!["rover.obs".to_string(), "nav.nav".to_string()],
//!     first_epoch: first,
//!     last_epoch: last,
//! };
//! let mut writer = PosWriter::new(Vec::new(), &header)?;
//! let solution = Solution {
//!     time: first,
//!     position: [-3_960_000.0, 3_350_000.0, 3_700_000.0],
//!     covariance: [[4.0, 0.0, 0.0], [0.0, 4.0, 0.0], [0.0, 0.0, 4.0]],
//!     clock_bias: 0.0,
//!     time_offsets: Vec::new(),
//!     status: SolutionStatus::Single,
//!     satellites: 7,
//!     age: None,
//!     ratio: None,
//!     raim_excluded: None,
//!     velocity: None,
//! };
//! writer.write(&solution)?;
//! let text = String::from_utf8(writer.into_inner()).unwrap();
//! assert!(text.starts_with("% program   : my program\n"));
//! assert!(text.contains("\n1316 518400.000 "));
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```

use crate::Error;
use rtklib2_core::spp::Solution;
use rtklib2_core::time::Time;
use std::io::Write;

/// Comment mark of a header line. C: `COMMENTH`, `src/rtklib.h:520`.
const COMMENT: &str = "%";

/// Line end of the header lines of `outheader`. C: `\n` in the `fprintf` calls,
/// `src/postpos.c:151-177` and `:187`.
const HEADER_LINE_END: &str = "\n";

/// Line end of the legend lines and of the solution lines. C: `\r\n` in `outsolheads`
/// (`src/solution.c:1652` and `:1706`) and in `outpos` (`src/solution.c:1275`).
const SOLUTION_LINE_END: &str = "\r\n";

/// The field separator. C: `opt2sep`, `src/solution.c:112`, for the default separator
/// `" "` of `solopt_default` (`src/rtkcmn.c:232`).
const SEPARATOR: &str = " ";

/// Number of decimals of the times of the lines `obs start` and `obs end`. C:
/// `time2str(ts,s2,1)`, `src/postpos.c:174-175`.
const HEADER_TIME_DECIMALS: usize = 1;

/// Name of the time system in the lines `obs start` and `obs end`. C: `s1[]`,
/// `src/postpos.c:138`, index `TIMES_GPST` of `solopt_default` (`src/rtkcmn.c:228`).
const HEADER_TIME_SYSTEM: &str = "GPST";

/// Width of the week in the header (`%04d`, zero filled). C: `src/postpos.c:176`.
const HEADER_WEEK_WIDTH: usize = 4;

/// Width and decimals of the time of week in the header (`%8.1f`). C:
/// `src/postpos.c:176`.
const HEADER_TOW_WIDTH: usize = 8;
const HEADER_TOW_DECIMALS: usize = 1;

/// The label of the program line. C: `src/postpos.c:154`.
const PROGRAM_LABEL: &str = "program   :";

/// The label of an input file line. C: `src/postpos.c:157`.
const INPUT_LABEL: &str = "inp file  :";

/// The label of the line of the first observation. C: `src/postpos.c:176`.
const OBS_START_LABEL: &str = "obs start :";

/// The label of the line of the last observation. C: `src/postpos.c:177`.
const OBS_END_LABEL: &str = "obs end   :";

/// The first legend line. C: `outsolheads`, `src/solution.c:1647-1652`: the text
/// `% (`, then `lat/lon/height=WGS84/ellipsoidal` (line 1651, `s1[0]` and `s2[0]`, the
/// datum and the height of `solopt_default`, `src/rtkcmn.c:229`), then `,leg1,leg2)` (`leg1` and `leg2` at
/// lines 1637-1638).
const LEGEND_FIRST: &str = "% (lat/lon/height=WGS84/ellipsoidal,Q=1:fix,2:float,3:sbas,4:dgps,5:single,6:ppp,ns=# of satellites)";

/// Number of decimals of the time of week of a solution line. C: `timeu` of
/// `solopt_default` (3, `src/rtkcmn.c:228`), used at `src/solution.c:1748` and
/// `:1757-1761`.
const TOW_DECIMALS: usize = 3;

/// Width of the time of week of a solution line: `6+(timeu<=0?0:timeu+1)`,
/// `src/solution.c:1761`.
const TOW_WIDTH: usize = 6 + TOW_DECIMALS + 1;

/// Width of the week of a solution line (`%4d`). C: `src/solution.c:1761`.
const WEEK_WIDTH: usize = 4;

/// Width of the first column of the legend, the time label (`%-*s` with
/// `(opt->timef?16:8)+timeu+1`, `src/solution.c:1654-1655`; `timef` is 0 in `rnx2rtkp`,
/// `app/consapp/rnx2rtkp/rnx2rtkp.c:114`).
const TIME_COLUMN_WIDTH: usize = 8 + TOW_DECIMALS + 1;

/// The label of the time column of the legend: `s3[0]`, `src/solution.c:1636`.
const TIME_LABEL: &str = "GPST";

/// Seconds of a week. C: `86400*7`, `src/solution.c:1757`.
const SECS_PER_WEEK: f64 = 86400.0 * 7.0;

/// Half of the unit of the last printed decimal of the time of week is the limit of the
/// rollover: `0.5/pow(10.0,timeu)`, `src/solution.c:1757`.
const TOW_HALF_UNIT: f64 = 0.5 / 1000.0;

/// Width and decimals of latitude and longitude (`%14.9f`). C: `src/solution.c:1257`.
const ANGLE_WIDTH: usize = 14;
const ANGLE_DECIMALS: usize = 9;

/// Width and decimals of the height (`%10.4f`). C: `src/solution.c:1259`.
const HEIGHT_WIDTH: usize = 10;
const HEIGHT_DECIMALS: usize = 4;

/// Width of Q and of the number of satellites (`%3d`). C: `src/solution.c:1259`.
const COUNT_WIDTH: usize = 3;

/// Width and decimals of a standard deviation (`%8.4f`). C: `src/solution.c:1259`.
const DEVIATION_WIDTH: usize = 8;
const DEVIATION_DECIMALS: usize = 4;

/// Width and decimals of the age (`%6.2f`). C: `src/solution.c:1260`.
const AGE_WIDTH: usize = 6;
const AGE_DECIMALS: usize = 2;

/// Width and decimals of the ratio (`%6.1f`). C: `src/solution.c:1260`.
const RATIO_WIDTH: usize = 6;
const RATIO_DECIMALS: usize = 1;

/// The names of the columns after the time, with the width of each column. C:
/// `outsolheads`, `src/solution.c:1667-1672`: the format
/// `%14s %14s %10s %3s %3s %8s %8s %8s %8s %8s %8s %6s %6s` and these names.
const LEGEND_COLUMNS: [(&str, usize); 13] = [
    ("latitude(deg)", ANGLE_WIDTH),
    ("longitude(deg)", ANGLE_WIDTH),
    ("height(m)", HEIGHT_WIDTH),
    ("Q", COUNT_WIDTH),
    ("ns", COUNT_WIDTH),
    ("sdn(m)", DEVIATION_WIDTH),
    ("sde(m)", DEVIATION_WIDTH),
    ("sdu(m)", DEVIATION_WIDTH),
    ("sdne(m)", DEVIATION_WIDTH),
    ("sdeu(m)", DEVIATION_WIDTH),
    ("sdun(m)", DEVIATION_WIDTH),
    ("age(s)", AGE_WIDTH),
    ("ratio", RATIO_WIDTH),
];

/// The values of the header of a `.pos` file.
///
/// C: `outheader`, `src/postpos.c:135`. The texts are written as given. The first and
/// the last epoch are the times of the first and the last observation epoch of the
/// rover, also epochs without a solution (C: `obss.data[i].time` and
/// `obss.data[j].time`, `src/postpos.c:159-163`).
#[derive(Clone, Debug, PartialEq)]
pub struct PosHeader {
    /// The program name of the line `% program   :`. C: `sopt->prog`,
    /// `src/postpos.c:154`. An empty text is printed as it is; C prints
    /// `RTKLIB ver.<version> <patch level>` then (`src/postpos.c:150-152`), and
    /// `rnx2rtkp` always sets the text (`app/consapp/rnx2rtkp/rnx2rtkp.c:115`). Known
    /// difference K12.
    pub program: String,
    /// The input files, one line `% inp file  :` each, in this order and as given.
    /// C: `file[i]`, `src/postpos.c:156-158`.
    pub inputs: Vec<String>,
    /// Time of the first observation epoch (line `% obs start :`).
    pub first_epoch: Time,
    /// Time of the last observation epoch (line `% obs end   :`).
    pub last_epoch: Time,
}

/// Writes solutions as lines of a `.pos` file, one line for each call of
/// [`PosWriter::write`].
///
/// See the [module](self) documentation for the format.
#[derive(Debug)]
pub struct PosWriter<W: Write> {
    out: W,
}

impl<W: Write> PosWriter<W> {
    /// Writes the header and the legend of the file to `out` and returns the writer.
    ///
    /// C: `outheader`, `src/postpos.c:135-190`, with `outsolheads`
    /// (`src/solution.c:1633`) for the legend. The header lines end with LF, the two
    /// legend lines with CR LF.
    ///
    /// # Errors
    ///
    /// [`Error::Io`] when `out` cannot be written.
    pub fn new(out: W, header: &PosHeader) -> Result<PosWriter<W>, Error> {
        let mut writer = PosWriter { out };
        writer.out.write_all(header_text(header).as_bytes())?;
        writer.out.write_all(legend_text().as_bytes())?;
        Ok(writer)
    }

    /// Writes one solution line.
    ///
    /// C: `outsols`, `src/solution.c:1725`, and `outpos`, `src/solution.c:1234`. The
    /// time is the GPS week and the time of week; when the time of week rounds to 604800
    /// at 3 decimals (`604800 - tow < 0.0005`) the week goes up by one and the time of
    /// week is 0 (`src/solution.c:1757-1760`). The position is
    /// [`ecef_to_geodetic`](rtklib2_core::coord::ecef_to_geodetic), the six standard
    /// deviations are [`Solution::enu_deviations`] in the order `sdn`, `sde`, `sdu`,
    /// `sdne`, `sdeu`, `sdun`. A missing age or ratio is printed as 0 (C prints the
    /// value 0 of a single point solution).
    ///
    /// # Errors
    ///
    /// [`Error::Io`] when the output cannot be written. A value that is NaN, infinite or
    /// wider than its column is written as the module documentation says; it is never
    /// an error.
    pub fn write(&mut self, solution: &Solution) -> Result<(), Error> {
        self.out.write_all(solution_text(solution).as_bytes())?;
        Ok(())
    }

    /// Returns the output.
    pub fn into_inner(self) -> W {
        self.out
    }
}

/// The header lines of `outheader` (LF line ends), the last one is the line `%`
/// (`src/postpos.c:187`).
fn header_text(header: &PosHeader) -> String {
    let mut text = format!(
        "{COMMENT} {PROGRAM_LABEL} {}{HEADER_LINE_END}",
        header.program
    );
    for input in &header.inputs {
        text.push_str(&format!("{COMMENT} {INPUT_LABEL} {input}{HEADER_LINE_END}"));
    }
    text.push_str(&time_line(OBS_START_LABEL, header.first_epoch));
    text.push_str(&time_line(OBS_END_LABEL, header.last_epoch));
    text.push_str(&format!("{COMMENT}{HEADER_LINE_END}"));
    text
}

/// One line `obs start` or `obs end`. C: `src/postpos.c:176-177`, with `time2gpst`
/// (`src/rtkcmn.c:1687`) for the week and the time of week and `time2str`
/// (`src/rtkcmn.c:2000`) for the date.
fn time_line(label: &str, time: Time) -> String {
    let (week, tow) = time.to_gps_week();
    format!(
        "{COMMENT} {label} {} {HEADER_TIME_SYSTEM} (week{week:0week_width$} {tow:tow_width$.tow_decimals$}s){HEADER_LINE_END}",
        time.format(HEADER_TIME_DECIMALS),
        week_width = HEADER_WEEK_WIDTH,
        tow_width = HEADER_TOW_WIDTH,
        tow_decimals = HEADER_TOW_DECIMALS,
    )
}

/// The two legend lines of `outsolheads` (CR LF line ends). C:
/// `src/solution.c:1647-1652`, `:1654-1655` and `:1667-1672`.
fn legend_text() -> String {
    let mut text = format!("{LEGEND_FIRST}{SOLUTION_LINE_END}");
    text.push_str(&format!(
        "{COMMENT}  {TIME_LABEL:<TIME_COLUMN_WIDTH$}{SEPARATOR}"
    ));
    let names: Vec<String> = LEGEND_COLUMNS
        .iter()
        .map(|(name, width)| format!("{name:>width$}"))
        .collect();
    text.push_str(&names.join(SEPARATOR));
    text.push_str(SOLUTION_LINE_END);
    text
}

/// A number with a width and decimals, as the C conversion `%<width>.<decimals>f`.
fn number(value: f64, width: usize, decimals: usize) -> String {
    format!("{value:width$.decimals$}")
}

/// One solution line. C: `outsols` (`src/solution.c:1748-1762`) for the time and
/// `outpos` (`src/solution.c:1234-1263`) for the other fields.
fn solution_text(solution: &Solution) -> String {
    let (week, mut tow) = solution.time.to_gps_week();
    // The week as `i64` so that the rollover cannot overflow (C: `int`).
    let mut week_number = i64::from(week);
    if SECS_PER_WEEK - tow < TOW_HALF_UNIT {
        week_number += 1;
        tow = 0.0;
    }
    let position = rtklib2_core::coord::ecef_to_geodetic(&solution.position);
    let deviations = solution.enu_deviations();
    let fields = [
        format!("{week_number:WEEK_WIDTH$}"),
        number(tow, TOW_WIDTH, TOW_DECIMALS),
        number(position[0].to_degrees(), ANGLE_WIDTH, ANGLE_DECIMALS),
        number(position[1].to_degrees(), ANGLE_WIDTH, ANGLE_DECIMALS),
        number(position[2], HEIGHT_WIDTH, HEIGHT_DECIMALS),
        format!("{:COUNT_WIDTH$}", solution.status.q()),
        format!("{:COUNT_WIDTH$}", solution.satellites),
        number(deviations.north, DEVIATION_WIDTH, DEVIATION_DECIMALS),
        number(deviations.east, DEVIATION_WIDTH, DEVIATION_DECIMALS),
        number(deviations.up, DEVIATION_WIDTH, DEVIATION_DECIMALS),
        number(deviations.north_east, DEVIATION_WIDTH, DEVIATION_DECIMALS),
        number(deviations.east_up, DEVIATION_WIDTH, DEVIATION_DECIMALS),
        number(deviations.up_north, DEVIATION_WIDTH, DEVIATION_DECIMALS),
        number(solution.age.unwrap_or(0.0), AGE_WIDTH, AGE_DECIMALS),
        number(solution.ratio.unwrap_or(0.0), RATIO_WIDTH, RATIO_DECIMALS),
    ];
    let mut text = fields.join(SEPARATOR);
    text.push_str(SOLUTION_LINE_END);
    text
}

#[cfg(test)]
mod tests {
    use super::*;
    use rtklib2_core::consts::RE_WGS84;
    use rtklib2_core::coord::geodetic_to_ecef;
    use rtklib2_core::spp::SolutionStatus;

    fn header() -> PosHeader {
        PosHeader {
            program: "rtklib2 test".to_string(),
            inputs: vec!["a.obs".to_string(), "b.nav".to_string()],
            first_epoch: Time::from_gps_week(1316, 518400.0).unwrap(),
            last_epoch: Time::from_gps_week(1317, 3600.5).unwrap(),
        }
    }

    /// A point on the equator at longitude 0, 100 m above the ellipsoid. There the local
    /// frame is exact: east is the ECEF y axis, north is z and up is x, so the ECEF
    /// covariance below gives these local values and no rounding noise.
    fn equator_solution(covariance: [[f64; 3]; 3]) -> Solution {
        Solution {
            time: Time::from_gps_week(1316, 518400.0).unwrap(),
            position: [RE_WGS84 + 100.0, 0.0, 0.0],
            covariance,
            clock_bias: 0.0,
            time_offsets: Vec::new(),
            status: SolutionStatus::Single,
            satellites: 7,
            age: None,
            ratio: None,
            raim_excluded: None,
            velocity: None,
        }
    }

    /// ECEF covariance with x = up, y = east, z = north (see `equator_solution`):
    /// variances up 16, east 4, north 9; covariances east-north 0.25 (y-z), east-up
    /// -2.25 (x-y) and up-north 6.25 (x-z).
    const DISTINCT: [[f64; 3]; 3] = [[16.0, -2.25, 6.25], [-2.25, 4.0, 0.25], [6.25, 0.25, 9.0]];

    fn text_of(solution: &Solution) -> String {
        let mut writer = PosWriter::new(Vec::new(), &header()).unwrap();
        writer.write(solution).unwrap();
        String::from_utf8(writer.into_inner()).unwrap()
    }

    /// The last line of the output (the one solution line), with its line end.
    fn last_line(text: &str) -> &str {
        text.split_inclusive('\n').next_back().unwrap()
    }

    /// Source: `outheader` (`src/postpos.c:135-190`), `outsolheads`
    /// (`src/solution.c:1633-1706`), the printf rule (C11 7.21.6.1). The first and the
    /// last epoch differ, so a swap shows. The date of week 1317 second 3600.5 is
    /// 2005/04/03 01:00:00.5 (week 1316 starts 2005/03/27, the stored C file has week
    /// 1316 second 518400 at 2005/04/02).
    #[test]
    fn header_and_legend_bytes() {
        let writer = PosWriter::new(Vec::new(), &header()).unwrap();
        let text = String::from_utf8(writer.into_inner()).unwrap();
        let expected = [
            "% program   : rtklib2 test\n",
            "% inp file  : a.obs\n",
            "% inp file  : b.nav\n",
            "% obs start : 2005/04/02 00:00:00.0 GPST (week1316 518400.0s)\n",
            "% obs end   : 2005/04/03 01:00:00.5 GPST (week1317   3600.5s)\n",
            "%\n",
            "% (lat/lon/height=WGS84/ellipsoidal,Q=1:fix,2:float,3:sbas,4:dgps,5:single,6:ppp,ns=# of satellites)\r\n",
            "%  GPST          latitude(deg) longitude(deg)  height(m)   Q  ns   sdn(m)   sde(m)   sdu(m)  sdne(m)  sdeu(m)  sdun(m) age(s)  ratio\r\n",
        ]
        .concat();
        assert_eq!(text, expected);
    }

    /// Source: `outpos` (`src/solution.c:1259-1263`): the order of the six values is
    /// `SQRT(Q[4])` (north), `SQRT(Q[0])` (east), `SQRT(Q[8])` (up), `sqvar(Q[1])`
    /// (north-east), `sqvar(Q[2])` (east-up) and `sqvar(Q[5])` (up-north), with the
    /// ENU matrix `Q` of `covenu` in the order east, north, up. The input has a different
    /// value for each column: north 3, east 2, up 4, north-east 0.5, east-up -1.5,
    /// up-north 2.5.
    #[test]
    fn the_six_deviations_are_in_the_order_of_c() {
        let text = text_of(&equator_solution(DISTINCT));
        let line = last_line(&text);
        let fields: Vec<&str> = line.split_whitespace().collect();
        assert_eq!(
            &fields[7..13],
            ["3.0000", "2.0000", "4.0000", "0.5000", "-1.5000", "2.5000"]
        );
        // The whole line: latitude and longitude 0, height 100 m, Q 5, ns 7.
        assert_eq!(
            line,
            "1316 518400.000    0.000000000    0.000000000   100.0000   5   7   3.0000   2.0000   4.0000   0.5000  -1.5000   2.5000   0.00    0.0\r\n"
        );
    }

    /// Source: `outpos` (`src/solution.c:1257`): latitude first, then longitude. The
    /// position has latitude 30 and longitude 60 degrees, 100 m height.
    #[test]
    fn latitude_comes_before_longitude() {
        let mut solution = equator_solution(DISTINCT);
        solution.position = geodetic_to_ecef(&[30f64.to_radians(), 60f64.to_radians(), 100.0]);
        let text = text_of(&solution);
        let fields: Vec<&str> = last_line(&text).split_whitespace().collect();
        assert_eq!(&fields[2..5], ["30.000000000", "60.000000000", "100.0000"]);
    }

    /// Source: `outpos` (`src/solution.c:1259-1263`) for the order Q, ns, age, ratio and
    /// the widths `%3d %3d ... %6.2f %6.1f`. Q 2, ns 12, age 1.25, ratio 6.5.
    #[test]
    fn status_satellites_age_and_ratio_are_in_their_columns() {
        let mut solution = equator_solution(DISTINCT);
        solution.status = SolutionStatus::Float;
        solution.satellites = 12;
        solution.age = Some(1.25);
        solution.ratio = Some(6.5);
        let text = text_of(&solution);
        let line = last_line(&text);
        assert!(line.contains("100.0000   2  12 "), "{line:?}");
        assert!(line.ends_with("   2.5000   1.25    6.5\r\n"), "{line:?}");
    }

    /// Source: `outpos` (`src/solution.c:1260`): C prints the value 0 of a single point
    /// solution as `%6.2f` and `%6.1f`.
    #[test]
    fn missing_age_and_ratio_print_as_zero() {
        let text = text_of(&equator_solution(DISTINCT));
        assert!(last_line(&text).ends_with("   2.5000   0.00    0.0\r\n"));
    }

    /// Source: `outsols` (`src/solution.c:1756-1761`): `86400*7-gpst<0.5/pow(10.0,3)`
    /// gives week + 1 and time of week 0, printed as `%4d`, a space and `%10.3f`. The
    /// time of week 604799.9996 is 0.0004 s below the end of the week (below 0.0005); the
    /// time of week 604799.9994 is 0.0006 s below, so it stays: `%10.3f` gives 604799.999.
    #[test]
    fn the_week_rolls_over_when_the_time_rounds_to_the_next_week() {
        let mut solution = equator_solution(DISTINCT);
        solution.time = Time::from_gps_week(1316, 604799.9996).unwrap();
        let text = text_of(&solution);
        assert!(last_line(&text).starts_with("1317      0.000 "));
        solution.time = Time::from_gps_week(1316, 604799.9994).unwrap();
        let text = text_of(&solution);
        assert!(last_line(&text).starts_with("1316 604799.999 "));
    }

    /// The week of the largest `i32` rolls over without overflow (C: `int` overflow,
    /// undefined). Source: the module documentation of this file; not a C result.
    #[test]
    fn the_rollover_at_the_largest_week_does_not_overflow() {
        let mut solution = equator_solution(DISTINCT);
        solution.time = Time::from_gps_week(i32::MAX, 604799.9996).unwrap();
        let text = text_of(&solution);
        assert!(last_line(&text).starts_with("2147483648      0.000 "));
    }

    /// Source: C11 7.21.6.1 (the value -0.00001 is rounded to 4 decimals and keeps its
    /// sign, `-0.0000`, in a field of width 8) and `sqvar` (`src/solution.c:132`): the
    /// east-north covariance -1e-10 gives -1e-5.
    #[test]
    fn a_small_negative_deviation_keeps_its_sign() {
        let mut covariance = DISTINCT;
        covariance[1][2] = -1e-10;
        covariance[2][1] = -1e-10;
        let text = text_of(&equator_solution(covariance));
        let line = last_line(&text);
        assert!(line.contains("   4.0000  -0.0000  -1.5000"), "{line:?}");
    }

    /// Source: C11 7.21.6.1: 0.03125 is exact in binary, the tie goes to the even last
    /// digit, `0.0312`, in a field of width 8. The covariance 0.03125^2 = 0.0009765625
    /// is exact; its root is exact, 0.03125.
    #[test]
    fn a_tie_rounds_to_even() {
        let mut covariance = DISTINCT;
        covariance[1][2] = 0.0009765625;
        covariance[2][1] = 0.0009765625;
        let text = text_of(&equator_solution(covariance));
        let line = last_line(&text);
        assert!(line.contains("   4.0000   0.0312  -1.5000"), "{line:?}");
    }

    /// NaN, infinity and a value wider than its column: no panic, no clamp. Source: the
    /// documentation of the module (Rust `std::fmt` prints `NaN` and `inf`; C prints
    /// `nan` and `inf`); this is not a C result.
    #[test]
    fn unusual_values_are_printed_in_full() {
        let mut solution = equator_solution(DISTINCT);
        solution.age = Some(f64::NAN);
        solution.ratio = Some(f64::INFINITY);
        let text = text_of(&solution);
        assert!(last_line(&text).ends_with("   2.5000    NaN    inf\r\n"));

        let mut wide = equator_solution(DISTINCT);
        wide.age = Some(-1.0e12);
        wide.satellites = 123456;
        let text = text_of(&wide);
        let line = last_line(&text);
        assert!(line.contains(" 123456 "), "{line:?}");
        assert!(line.ends_with("-1000000000000.00    0.0\r\n"), "{line:?}");

        // A position that is not finite and a time before the GPS origin.
        let mut bad = equator_solution(DISTINCT);
        bad.position = [f64::NAN, f64::INFINITY, f64::NEG_INFINITY];
        bad.time = Time::from_gps_week(-1, 100.0).unwrap();
        let text = text_of(&bad);
        assert!(last_line(&text).starts_with("  -1    100.000 "));
        assert!(text.ends_with("\r\n"));
    }

    /// Source: the design rule that bad input never panics: a header time that is NaN.
    #[test]
    fn a_header_with_a_time_that_is_not_finite_does_not_panic() {
        let mut bad = header();
        bad.first_epoch = bad.first_epoch + f64::NAN;
        bad.last_epoch = bad.last_epoch + f64::INFINITY;
        let writer = PosWriter::new(Vec::new(), &bad).unwrap();
        assert!(!writer.into_inner().is_empty());
    }

    struct FailingWriter {
        accept: usize,
    }

    impl Write for FailingWriter {
        fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
            if self.accept == 0 {
                return Err(std::io::Error::other("closed"));
            }
            self.accept -= 1;
            Ok(buf.len())
        }

        fn flush(&mut self) -> std::io::Result<()> {
            Ok(())
        }
    }

    /// A write error gives `Error::Io`, in `new` and in `write`.
    #[test]
    fn a_write_error_is_an_io_error() {
        assert!(matches!(
            PosWriter::new(FailingWriter { accept: 0 }, &header()),
            Err(Error::Io(_))
        ));
        // `new` makes two writes (header, legend); the third one fails.
        let mut writer = PosWriter::new(FailingWriter { accept: 2 }, &header()).unwrap();
        assert!(matches!(
            writer.write(&equator_solution(DISTINCT)),
            Err(Error::Io(_))
        ));
    }
}
