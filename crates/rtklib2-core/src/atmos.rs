// Derived from RTKLIB-EX (commit 62d4677), Copyright (c) 2007-2020, T. Takasu. BSD 2-Clause license, see LICENSE.

//! Broadcast atmosphere models: the Klobuchar ionosphere model and the Saastamoinen
//! troposphere model with a standard atmosphere.
//!
//! No function panics on input that is not finite (NaN or infinity); the rustdoc of
//! each function says what such input gives.

use crate::consts::{CLIGHT, HION, RE_WGS84};
use crate::coord::norm;
use crate::math;
use crate::time::{SECS_PER_DAY, Time};
use core::f64::consts::{FRAC_PI_2, PI, TAU};

/// Height below which `klobuchar_delay` gives 0 (m). C: `-1E3`, `src/rtkcmn.c:3685`.
const KLOB_MIN_HEIGHT: f64 = -1e3;

/// Earth centred angle: numerator (semi-circle). C: `0.0137`, `src/rtkcmn.c:3689`.
const KLOB_PSI_NUM: f64 = 0.0137;

/// Earth centred angle: offset of the elevation (semi-circle). C: `0.11`,
/// `src/rtkcmn.c:3689`.
const KLOB_PSI_ELEV_OFFSET: f64 = 0.11;

/// Earth centred angle: constant term (semi-circle). C: `0.022`, `src/rtkcmn.c:3689`.
const KLOB_PSI_OFFSET: f64 = 0.022;

/// Largest absolute latitude of the subionospheric point (semi-circle). C: `0.416`,
/// `src/rtkcmn.c:3693-3694`.
const KLOB_PHI_LIMIT: f64 = 0.416;

/// Factor of the geomagnetic latitude correction (semi-circle). C: `0.064`,
/// `src/rtkcmn.c:3698`.
const KLOB_GEOMAG_AMP: f64 = 0.064;

/// Longitude of the geomagnetic pole (semi-circle). C: `1.617`, `src/rtkcmn.c:3698`.
const KLOB_GEOMAG_LON: f64 = 1.617;

/// Seconds of local time per semi-circle of longitude (12 h). C: `43200.0`,
/// `src/rtkcmn.c:3701`.
const KLOB_SECS_PER_SEMICIRCLE: f64 = 43200.0;

/// Slant factor: offset of the elevation (semi-circle). C: `0.53`, `src/rtkcmn.c:3705`.
const KLOB_SLANT_ELEV_OFFSET: f64 = 0.53;

/// Slant factor: factor of the cubic term. C: `16.0`, `src/rtkcmn.c:3705`.
const KLOB_SLANT_FACTOR: f64 = 16.0;

/// Slant factor: exponent. C: `3.0`, `src/rtkcmn.c:3705`.
const KLOB_SLANT_EXPONENT: f64 = 3.0;

/// Smallest period of the cosine (s). C: `72000.0`, `src/rtkcmn.c:3711`.
const KLOB_MIN_PERIOD: f64 = 72000.0;

/// Local time of the maximum of the delay (s, 14:00). C: `50400.0`,
/// `src/rtkcmn.c:3712`.
const KLOB_PEAK_TIME: f64 = 50400.0;

/// Phase limit of the cosine (rad), a little below PI/2; beyond it the delay is the
/// night value. Klobuchar model, IS-GPS-200 section 20.3.3.5.2.5. C: `1.57`,
/// `src/rtkcmn.c:3714`.
const KLOB_PHASE_LIMIT: f64 = 1.57;

/// Constant night delay (s, 5 ns). IS-GPS-200 section 20.3.3.5.2.5. C: `5E-9`,
/// `src/rtkcmn.c:3714`.
const KLOB_NIGHT_DELAY: f64 = 5e-9;

/// Coefficient of `x^2` of the cosine series. C: `-0.5`, `src/rtkcmn.c:3714`.
const KLOB_COS_C2: f64 = -0.5;

/// Divisor of the `x^4` term of the cosine series (4 factorial). C: `24.0`,
/// `src/rtkcmn.c:3714`.
const KLOB_COS_C4_DIV: f64 = 24.0;

/// Height below which `saastamoinen_delay` gives 0 (m). C: `-100.0`,
/// `src/rtkcmn.c:3785`.
const TROP_MIN_HEIGHT: f64 = -100.0;

/// Height above which `saastamoinen_delay` gives 0 (m). C: `1E4`, `src/rtkcmn.c:3785`.
const TROP_MAX_HEIGHT: f64 = 1e4;

/// Temperature at sea level (C). C: `temp0`, `src/rtkcmn.c:3782`.
const TROP_TEMP0: f64 = 15.0;

/// Pressure at sea level (hPa). C: `1013.25`, `src/rtkcmn.c:3790`.
const TROP_PRES0: f64 = 1013.25;

/// Standard atmosphere: height factor of the pressure (1/m). C: `2.2557E-5`,
/// `src/rtkcmn.c:3790`.
const TROP_PRES_HEIGHT_FACTOR: f64 = 2.2557e-5;

/// Standard atmosphere: exponent of the pressure. C: `5.2568`, `src/rtkcmn.c:3790`.
const TROP_PRES_EXPONENT: f64 = 5.2568;

/// Standard atmosphere: temperature lapse rate (K/m). C: `6.5E-3`, `src/rtkcmn.c:3791`.
const TROP_LAPSE_RATE: f64 = 6.5e-3;

/// Offset from Celsius to Kelvin used by the C code. C: `273.16`, `src/rtkcmn.c:3791`.
const TROP_CELSIUS_TO_KELVIN: f64 = 273.16;

/// Water vapour pressure at saturation (hPa): factor. C: `6.108`, `src/rtkcmn.c:3792`.
const TROP_VAPOR_FACTOR: f64 = 6.108;

/// Water vapour pressure at saturation: factor of the temperature in the exponent.
/// C: `17.15`, `src/rtkcmn.c:3792`.
const TROP_VAPOR_EXP_A: f64 = 17.15;

/// Water vapour pressure at saturation: offset in the numerator of the exponent.
/// C: `4684.0`, `src/rtkcmn.c:3792`.
const TROP_VAPOR_EXP_B: f64 = 4684.0;

/// Water vapour pressure at saturation: offset of the temperature in the exponent
/// (K). C: `38.45`, `src/rtkcmn.c:3792`.
const TROP_VAPOR_EXP_C: f64 = 38.45;

/// Saastamoinen hydrostatic delay: factor (m/hPa). C: `0.0022768`, `src/rtkcmn.c:3796`.
const TROP_HYDRO_FACTOR: f64 = 0.0022768;

/// Saastamoinen hydrostatic delay: latitude term. C: `0.00266`, `src/rtkcmn.c:3796`.
const TROP_HYDRO_LAT_FACTOR: f64 = 0.00266;

/// Saastamoinen hydrostatic delay: height term (1/km). C: `0.00028`,
/// `src/rtkcmn.c:3796`.
const TROP_HYDRO_HEIGHT_FACTOR: f64 = 0.00028;

/// Metres per kilometre. C: `1E3`, `src/rtkcmn.c:3796`.
const METERS_PER_KM: f64 = 1e3;

/// Saastamoinen wet delay: factor (m). C: `0.002277`, `src/rtkcmn.c:3797`.
const TROP_WET_FACTOR: f64 = 0.002277;

/// Saastamoinen wet delay: coefficient of `1/T` (K). C: `1255.0`, `src/rtkcmn.c:3797`.
const TROP_WET_TEMP_COEF: f64 = 1255.0;

/// Saastamoinen wet delay: constant term. C: `0.05`, `src/rtkcmn.c:3797`.
const TROP_WET_OFFSET: f64 = 0.05;

/// Parameters of the Klobuchar ionosphere model, as broadcast in the GPS navigation
/// message: `alpha` (s, s/semi-circle, ...) is the amplitude polynomial and `beta`
/// (s, ...) is the period polynomial. C: `ion[0..4]` and `ion[4..8]` of `ionmodel`,
/// `src/rtkcmn.c:3675`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Klobuchar {
    /// Amplitude coefficients `a0..a3`.
    pub alpha: [f64; 4],
    /// Period coefficients `b0..b3`.
    pub beta: [f64; 4],
}

impl Klobuchar {
    /// Default parameters of the C code (the broadcast values of 2004/1/1), used when
    /// no parameters are known. C: `ion_default`, `src/rtkcmn.c:3678`.
    pub const DEFAULT: Klobuchar = Klobuchar {
        alpha: [0.1118E-07, -0.7451E-08, -0.5961E-07, 0.1192E-06],
        beta: [0.1167E+06, -0.2294E+06, -0.1311E+06, 0.1049E+07],
    };

    /// The eight values in the order of the C array `ion`.
    fn as_array(&self) -> [f64; 8] {
        let [a0, a1, a2, a3] = self.alpha;
        let [b0, b1, b2, b3] = self.beta;
        [a0, a1, a2, a3, b0, b1, b2, b3]
    }
}

/// Returns the ionosphere delay (m) on L1 by the Klobuchar model.
///
/// `time` is GPS time, `params` the broadcast parameters, `pos` the receiver position
/// `[lat (rad), lon (rad), h (m)]`, `azimuth` and `elevation` the look angles (rad).
/// With `None`, or when all eight values are 0.0, the C default set
/// [`Klobuchar::DEFAULT`] is used.
///
/// C: `ionmodel`, `src/rtkcmn.c:3675`. The result is 0.0 when the height is below
/// -1000 m or the elevation is not above 0 (`elevation <= 0.0`).
///
/// Input that is not finite, argument by argument (the comparisons with NaN are false
/// as in C): a height of `-inf` or an elevation of `-inf` gives 0. The height has no
/// other use, so a height of NaN or `+inf` changes nothing. An elevation of NaN or
/// `+inf` gives a result that is not finite. A NaN or infinite azimuth, a NaN
/// latitude or longitude, or a NaN in `beta` makes the phase `x` NaN, so the daytime
/// test fails and the result is the finite night value `CLIGHT*f*5E-9`. A NaN in
/// `alpha` makes the amplitude NaN: the result is NaN when the phase is inside the
/// daytime branch (`|x| < 1.57`) and the night value otherwise. The function does
/// not panic.
/// The time of week comes from
/// [`Time::to_gps_week`]; for a time before the GPS origin it differs from C by whole
/// weeks, which does not change the local time of day.
pub fn klobuchar_delay(
    time: Time,
    params: Option<&Klobuchar>,
    pos: &[f64; 3],
    azimuth: f64,
    elevation: f64,
) -> f64 {
    if pos[2] < KLOB_MIN_HEIGHT || elevation <= 0.0 {
        return 0.0;
    }
    let mut ion = match params {
        Some(p) => p.as_array(),
        None => Klobuchar::DEFAULT.as_array(),
    };
    if norm(&ion) <= 0.0 {
        ion = Klobuchar::DEFAULT.as_array();
    }

    // earth centered angle (semi-circle)
    let psi = KLOB_PSI_NUM / (elevation / PI + KLOB_PSI_ELEV_OFFSET) - KLOB_PSI_OFFSET;

    // subionospheric latitude/longitude (semi-circle)
    let mut phi = pos[0] / PI + psi * math::cos(azimuth);
    phi = phi.clamp(-KLOB_PHI_LIMIT, KLOB_PHI_LIMIT); // C: `src/rtkcmn.c:3693-3694`
    let lam = pos[1] / PI + psi * math::sin(azimuth) / math::cos(phi * PI);

    // geomagnetic latitude (semi-circle)
    phi += KLOB_GEOMAG_AMP * math::cos((lam - KLOB_GEOMAG_LON) * PI);

    // local time (s), 0 <= tt < 86400
    let secs_per_day = SECS_PER_DAY as f64;
    let mut tt = KLOB_SECS_PER_SEMICIRCLE * lam + time.to_gps_week().1;
    tt -= math::floor(tt / secs_per_day) * secs_per_day;

    // slant factor
    let f = 1.0
        + KLOB_SLANT_FACTOR
            * math::powf(KLOB_SLANT_ELEV_OFFSET - elevation / PI, KLOB_SLANT_EXPONENT);

    // ionospheric delay
    let mut amp = ion[0] + phi * (ion[1] + phi * (ion[2] + phi * ion[3]));
    let mut per = ion[4] + phi * (ion[5] + phi * (ion[6] + phi * ion[7]));
    if amp < 0.0 {
        amp = 0.0;
    }
    if per < KLOB_MIN_PERIOD {
        per = KLOB_MIN_PERIOD;
    }
    let x = TAU * (tt - KLOB_PEAK_TIME) / per;

    CLIGHT
        * f
        * if x.abs() < KLOB_PHASE_LIMIT {
            KLOB_NIGHT_DELAY + amp * (1.0 + x * x * (KLOB_COS_C2 + x * x / KLOB_COS_C4_DIV))
        } else {
            KLOB_NIGHT_DELAY
        }
}

/// Lowest height for the NMF mapping (m). C: `-1000.0`, `src/rtkcmn.c:3881`.
const NMF_MIN_HEIGHT: f64 = -1000.0;

/// Highest height for the NMF mapping (m). C: `20000.0`, `src/rtkcmn.c:3881`.
const NMF_MAX_HEIGHT: f64 = 20000.0;

/// Day of the year that is subtracted before the seasonal angle is made: for a northern
/// latitude the angle is 0 and the cosine of the seasonal term is 1 on this day. A southern
/// latitude adds half a year ([`NMF_SOUTH_SHIFT`]), so on this day the angle is pi and the
/// cosine is -1. C: `28.0`, `src/rtkcmn.c:3841`, `3843`.
const NMF_DOY_OFFSET: f64 = 28.0;

/// Days per year of the NMF seasonal term. C: `365.25`, `src/rtkcmn.c:3841`.
const NMF_DAYS_PER_YEAR: f64 = 365.25;

/// Half a year, added for southern latitudes. C: `0.5`, `src/rtkcmn.c:3841`.
const NMF_SOUTH_SHIFT: f64 = 0.5;

/// Latitude step of the NMF coefficient table (deg). C: `15.0`, `src/rtkcmn.c:3804`.
const NMF_LAT_STEP: f64 = 15.0;

/// Index of the last latitude column of the NMF table. C: `4`, `src/rtkcmn.c:3805`.
const NMF_LAST_COLUMN: i32 = 4;

/// Number of coefficients a, b, c of one mapping function. C: `for (i=0;i<3;i++)`,
/// `src/rtkcmn.c:3846`.
const NMF_TERMS: usize = 3;

/// Offset of the wet rows (a, b, c) in the NMF table. C: `coef[i+6]`,
/// `src/rtkcmn.c:3848`.
const NMF_WET_ROW: usize = 6;

/// Offset of the hydrostatic amplitude rows in the NMF table. C: `coef[i+3]`,
/// `src/rtkcmn.c:3847`.
const NMF_AMP_ROW: usize = 3;

/// C: `R2D`, `src/rtklib.h:88`.
const R2D: f64 = 180.0 / PI;

/// Height correction coefficients of the NMF (a, b, c). C: `aht`, `src/rtkcmn.c:3831`.
const NMF_HEIGHT_COEF: [f64; 3] = [2.53E-5, 5.49E-3, 1.14E-3];

/// Coefficients of the NMF at the latitudes 15, 30, 45, 60 and 75 deg: hydrostatic
/// average a, b, c, hydrostatic amplitude a, b, c and wet a, b, c. Reference: Niell
/// (1996), table 3. C: `coef`, `src/rtkcmn.c:3818-3830`.
const NMF_COEF: [[f64; 5]; 9] = [
    [
        1.2769934E-3,
        1.2683230E-3,
        1.2465397E-3,
        1.2196049E-3,
        1.2045996E-3,
    ],
    [
        2.9153695E-3,
        2.9152299E-3,
        2.9288445E-3,
        2.9022565E-3,
        2.9024912E-3,
    ],
    [
        62.610505E-3,
        62.837393E-3,
        63.721774E-3,
        63.824265E-3,
        64.258455E-3,
    ],
    [
        0.0000000E-0,
        1.2709626E-5,
        2.6523662E-5,
        3.4000452E-5,
        4.1202191E-5,
    ],
    [
        0.0000000E-0,
        2.1414979E-5,
        3.0160779E-5,
        7.2562722E-5,
        11.723375E-5,
    ],
    [
        0.0000000E-0,
        9.0128400E-5,
        4.3497037E-5,
        84.795348E-5,
        170.37206E-5,
    ],
    [
        5.8021897E-4,
        5.6794847E-4,
        5.8118019E-4,
        5.9727542E-4,
        6.1641693E-4,
    ],
    [
        1.4275268E-3,
        1.5138625E-3,
        1.4572752E-3,
        1.5007428E-3,
        1.7599082E-3,
    ],
    [
        4.3472961E-2,
        4.6729510E-2,
        4.3908931E-2,
        4.4626982E-2,
        5.4736038E-2,
    ],
];

/// Returns the total troposphere delay (m) by the Saastamoinen model with a standard
/// atmosphere (temperature 15 C and pressure 1013.25 hPa at sea level).
///
/// `pos` is the receiver position `[lat (rad), lon (rad), h (m)]`, `elevation` the
/// elevation (rad) and `humidity` the relative humidity (0 to 1; the SPP uses 0.7).
///
/// C: `tropmodel`, `src/rtkcmn.c:3778`. The result is 0.0 when the height is below
/// -100 m or above 10000 m, or the elevation is not above 0 (`elevation <= 0.0`).
/// A height between -100 m and 0 m is treated as 0 m in the atmosphere.
///
/// Input that is not finite: a height of `+inf` or `-inf` gives 0 (guard). An
/// elevation of `-inf` gives 0. A height of NaN, an elevation of NaN or `+inf`, a
/// latitude that is not finite and a humidity of NaN give NaN (the comparisons with
/// NaN are false as in C). The function does not panic.
pub fn saastamoinen_delay(pos: &[f64; 3], elevation: f64, humidity: f64) -> f64 {
    if pos[2] < TROP_MIN_HEIGHT || TROP_MAX_HEIGHT < pos[2] || elevation <= 0.0 {
        return 0.0;
    }

    // standard atmosphere
    let hgt = if pos[2] < 0.0 { 0.0 } else { pos[2] };
    let pres = TROP_PRES0 * math::powf(1.0 - TROP_PRES_HEIGHT_FACTOR * hgt, TROP_PRES_EXPONENT);
    let temp = TROP_TEMP0 - TROP_LAPSE_RATE * hgt + TROP_CELSIUS_TO_KELVIN;
    let e = TROP_VAPOR_FACTOR
        * humidity
        * math::exp((TROP_VAPOR_EXP_A * temp - TROP_VAPOR_EXP_B) / (temp - TROP_VAPOR_EXP_C));

    // saastamoinen model
    let z = FRAC_PI_2 - elevation;
    let trph = TROP_HYDRO_FACTOR * pres
        / (1.0
            - TROP_HYDRO_LAT_FACTOR * math::cos(2.0 * pos[0])
            - TROP_HYDRO_HEIGHT_FACTOR * hgt / METERS_PER_KM)
        / math::cos(z);
    let trpw = TROP_WET_FACTOR * (TROP_WET_TEMP_COEF / temp + TROP_WET_OFFSET) * e / math::cos(z);
    trph + trpw
}

/// Interpolates a row of the NMF table in latitude (deg, not negative). C: `interpc`,
/// `src/rtkcmn.c:3802-3807`.
fn interpc(coef: &[f64; 5], lat: f64) -> f64 {
    // C: `(int)(lat/15.0)`; the cast truncates toward zero
    let i = (lat / NMF_LAT_STEP) as i32;
    if i < 1 {
        return coef[0];
    }
    if i > NMF_LAST_COLUMN {
        return coef[NMF_LAST_COLUMN as usize];
    }
    let k = i as usize;
    let fi = f64::from(i);
    coef[k - 1] * (1.0 - lat / NMF_LAT_STEP + fi) + coef[k] * (lat / NMF_LAT_STEP - fi)
}

/// Continued fraction form of the Niell mapping function. C: `mapf`,
/// `src/rtkcmn.c:3808-3812`.
fn mapf(el: f64, a: f64, b: f64, c: f64) -> f64 {
    let sinel = math::sin(el);
    (1.0 + a / (1.0 + b / (1.0 + c))) / (sinel + (a / (sinel + b / (sinel + c))))
}

/// Returns the dry (hydrostatic) and the wet mapping function of the troposphere delay
/// by the Niell mapping function (NMF), as `(dry, wet)`.
///
/// `pos` is the receiver position `[lat (rad), lon (rad), h (m)]` (h is the ellipsoidal
/// height) and `elevation` the elevation (rad).
///
/// C: `tropmapf`, `src/rtkcmn.c:3871-3900`, built without `IERS_MODEL`, so it calls
/// `nmf` (`src/rtkcmn.c:3813-3856`). Both values are 0.0 when the height is below
/// -1000 m or above 20000 m (`src/rtkcmn.c:3881-3884`) and when the elevation is not
/// above 0 (`src/rtkcmn.c:3836-3839`). The time gives the season through
/// [`Time::day_of_year`]. The dry value has the height correction with the ellipsoidal
/// height, as C does (`src/rtkcmn.c:3850-3855`).
///
/// Input that is not finite: a height of `+inf` or `-inf` gives `(0.0, 0.0)` (guard). A
/// NaN height gives a NaN dry value (the height correction) and a finite wet value
/// (`src/rtkcmn.c:3853`); an elevation of NaN or `+inf` gives NaN for both values. The
/// function does not panic.
pub fn niell_mapping(time: Time, pos: &[f64; 3], elevation: f64) -> (f64, f64) {
    if pos[2] < NMF_MIN_HEIGHT || NMF_MAX_HEIGHT < pos[2] {
        return (0.0, 0.0);
    }
    if elevation <= 0.0 {
        return (0.0, 0.0);
    }
    let lat = pos[0] * R2D;
    // year from doy 28, added half a year for southern latitudes
    let y = (time.day_of_year() - NMF_DOY_OFFSET) / NMF_DAYS_PER_YEAR
        + if lat < 0.0 { NMF_SOUTH_SHIFT } else { 0.0 };
    let cosy = math::cos(2.0 * PI * y);
    let lat = lat.abs();

    let mut ah = [0.0; NMF_TERMS];
    let mut aw = [0.0; NMF_TERMS];
    for (i, (h, w)) in ah.iter_mut().zip(aw.iter_mut()).enumerate() {
        *h = interpc(&NMF_COEF[i], lat) - interpc(&NMF_COEF[i + NMF_AMP_ROW], lat) * cosy;
        *w = interpc(&NMF_COEF[i + NMF_WET_ROW], lat);
    }
    // ellipsoidal height is used instead of height above sea level
    let dm = (1.0 / math::sin(elevation)
        - mapf(
            elevation,
            NMF_HEIGHT_COEF[0],
            NMF_HEIGHT_COEF[1],
            NMF_HEIGHT_COEF[2],
        ))
        * pos[2]
        / METERS_PER_KM;
    let wet = mapf(elevation, aw[0], aw[1], aw[2]);
    let dry = mapf(elevation, ah[0], ah[1], ah[2]) + dm;
    (dry, wet)
}

/// Ionosphere mapping function of the single layer model: the factor from the vertical
/// to the slant ionosphere delay. C: `ionmapf`, `src/rtkcmn.c:3722-3726`.
///
/// `pos` is the receiver position `[latitude (rad), longitude (rad), height (m)]` and
/// `elevation` the elevation of the satellite (rad). At the height `HION` or above the
/// factor is 1.0 (3724); else `1.0/cos(asin((RE_WGS84+h)/(RE_WGS84+HION)*sin(PI/2.0-el)))`
/// in this order (3725). A NaN height fails the guard and gives NaN, as in C.
pub fn ionospheric_mapping(pos: &[f64; 3], elevation: f64) -> f64 {
    if pos[2] >= HION {
        return 1.0; // 3724
    }
    // 3725; `FRAC_PI_2` has the bits of `PI/2.0` (a division by 2 is exact)
    1.0 / math::cos(math::asin(
        (RE_WGS84 + pos[2]) / (RE_WGS84 + HION) * math::sin(FRAC_PI_2 - elevation),
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::consts::CLIGHT;
    use core::f64::consts::PI;

    /// C: `D2R`, `src/rtklib.h:87`.
    const D2R: f64 = PI / 180.0;

    // Source of the expected values: reference/RTKLIB-EX/test/utest/t_atmos.c,
    // function and line numbers in the comments.

    /// `epoch2time` of a valid calendar time.
    fn cal(ep: [f64; 6]) -> Time {
        Time::from_calendar(ep).unwrap()
    }

    /// t_atmos.c:9-58 utest1, `ionmodel`: 9 values, tolerance 1e-8.
    #[test]
    fn utest1_klobuchar_delay() {
        let t1 = cal([2007.0, 1.0, 16.0, 1.0, 0.0, 0.0]); // line 11
        let t2 = cal([2007.0, 1.0, 16.0, 13.0, 0.0, 0.0]); // line 12
        let t3 = cal([2007.0, 1.0, 16.0, 22.0, 0.0, 0.0]); // line 13
        // lines 14-19: ion1 and ion2 hold the same eight values
        let ion = Klobuchar {
            alpha: [0.2E-7, -0.8e-8, -0.5e-7, 0.1e-6],
            beta: [0.2E+6, 0.2e+6, -0.1e+6, -0.1e+7],
        };
        let pos1 = [35.0 * D2R, 140.0 * D2R, 100.0]; // line 20
        let pos2 = [-80.0 * D2R, -170.0 * D2R, 1000.0]; // line 21
        let pos3 = [10.0 * D2R, 30.0 * D2R, 0.0]; // line 22
        let azel1 = (60.0 * D2R, 75.0 * D2R); // line 23
        let azel2 = (190.0 * D2R, 3.0 * D2R); // line 24
        let azel3 = (350.0 * D2R, 60.0 * D2R); // line 25
        let azel4 = (0.0 * D2R, 90.0 * D2R); // line 26
        let cases = [
            (t1, pos1, azel1, 6.73590532099438), // line 30
            (t1, pos2, azel1, 3.56895382197387), // line 33
            (t1, pos3, azel1, 3.80716435655161), // line 36
            (t2, pos1, azel1, 5.21796954585452), // line 39
            (t3, pos1, azel1, 5.90190539264777), // line 42
            (t1, pos1, azel2, 21.6345415123632), // line 45
            (t1, pos1, azel3, 7.33844278822561), // line 48
            (t1, pos1, azel4, 6.58339711400694), // line 51
            (t1, pos1, azel1, 6.73590532099438), // line 54, ion2
        ];
        for (i, (t, pos, azel, want)) in cases.into_iter().enumerate() {
            let d = klobuchar_delay(t, Some(&ion), &pos, azel.0, azel.1);
            assert!((d - want).abs() < 1e-8, "case {i}: {d} vs {want}");
        }
    }

    /// t_atmos.c:65-96 utest3, `tropmodel`: 6 values, tolerance 1e-8.
    #[test]
    fn utest3_saastamoinen_delay() {
        let pos1 = [35.0 * D2R, 140.0 * D2R, 100.0]; // line 68
        let pos2 = [-80.0 * D2R, -170.0 * D2R, 1000.0]; // line 69
        let pos3 = [-80.0 * D2R, -170.0 * D2R, 100000.0]; // line 70
        let pos4 = [-80.0 * D2R, -170.0 * D2R, -200.0]; // line 71
        let el1 = 75.0 * D2R; // line 72
        let el2 = 3.0 * D2R; // line 73
        let el3 = -10.0 * D2R; // line 74
        let cases = [
            (pos1, el1, 0.5, 2.44799870144088), // line 77
            (pos1, el2, 0.5, 45.1808916506163), // line 80
            (pos2, el1, 0.5, 2.17295817298152), // line 83
            (pos1, el3, 0.0, 0.0),              // line 86
            (pos3, el1, 0.0, 0.0),              // line 89
            (pos4, el1, 0.0, 0.0),              // line 92
        ];
        for (i, (pos, el, humi, want)) in cases.into_iter().enumerate() {
            let d = saastamoinen_delay(&pos, el, humi);
            assert!((d - want).abs() < 1e-8, "case {i}: {d} vs {want}");
        }
    }

    fn sample_ion() -> Klobuchar {
        Klobuchar {
            alpha: [0.2E-7, -0.8e-8, -0.5e-7, 0.1e-6],
            beta: [0.2E+6, 0.2e+6, -0.1e+6, -0.1e+7],
        }
    }

    /// Outcome rule 3 (C: `src/rtkcmn.c:3685`): elevation 0 or height -2000 m gives 0;
    /// the limits are `height < -1000` and `elevation <= 0`.
    #[test]
    fn klobuchar_guards() {
        let t = cal([2007.0, 1.0, 16.0, 1.0, 0.0, 0.0]);
        let ion = sample_ion();
        let pos = [35.0 * D2R, 140.0 * D2R, 100.0];
        assert!(klobuchar_delay(t, Some(&ion), &pos, 1.0, 75.0 * D2R) > 1.0);
        assert_eq!(klobuchar_delay(t, Some(&ion), &pos, 1.0, 0.0), 0.0);
        assert_eq!(klobuchar_delay(t, Some(&ion), &pos, 1.0, -0.1), 0.0);
        assert_eq!(
            klobuchar_delay(t, Some(&ion), &[pos[0], pos[1], -2000.0], 1.0, 1.0),
            0.0
        );
        // -1000 m is still valid (the C test is `< -1E3`)
        assert!(klobuchar_delay(t, Some(&ion), &[pos[0], pos[1], -1000.0], 1.0, 1.0) > 1.0);
        assert!(klobuchar_delay(t, Some(&ion), &pos, 1.0, 1e-9) > 1.0);
    }

    /// Outcome rule 3 (C: `src/rtkcmn.c:3678-3686`): `None` and all-zero parameters
    /// both select the default set, and the default set is the one of the C code.
    #[test]
    fn klobuchar_default_parameters() {
        let t = cal([2007.0, 1.0, 16.0, 1.0, 0.0, 0.0]);
        let pos = [35.0 * D2R, 140.0 * D2R, 100.0];
        let zero = Klobuchar {
            alpha: [0.0; 4],
            beta: [0.0; 4],
        };
        let (az, el) = (60.0 * D2R, 75.0 * D2R);
        let none = klobuchar_delay(t, None, &pos, az, el);
        let dflt = klobuchar_delay(t, Some(&Klobuchar::DEFAULT), &pos, az, el);
        let zeros = klobuchar_delay(t, Some(&zero), &pos, az, el);
        assert!(none > 1.0);
        assert_eq!(none, dflt);
        assert_eq!(none, zeros);
        // the default differs from the sample set
        assert_ne!(none, klobuchar_delay(t, Some(&sample_ion()), &pos, az, el));
        // C: `src/rtkcmn.c:3678-3681`
        assert_eq!(
            Klobuchar::DEFAULT.alpha,
            [0.1118E-07, -0.7451E-08, -0.5961E-07, 0.1192E-06]
        );
        assert_eq!(
            Klobuchar::DEFAULT.beta,
            [0.1167E+06, -0.2294E+06, -0.1311E+06, 0.1049E+07]
        );
    }

    /// Derived: with negative alpha the amplitude is clamped to 0 (C: `3710`), so the
    /// delay is the night value `CLIGHT * 5E-9` times the slant factor
    /// `1 + 16 * (0.53 - el/PI)^3` (C: `3705`). At 90 degrees the factor is
    /// `1 + 16 * 0.03^3`.
    #[test]
    fn klobuchar_negative_amplitude_is_clamped() {
        let t = cal([2007.0, 1.0, 16.0, 1.0, 0.0, 0.0]);
        let ion = Klobuchar {
            alpha: [-1.0e-6; 4],
            beta: [0.2E+6; 4],
        };
        let pos = [35.0 * D2R, 140.0 * D2R, 100.0];
        let d = klobuchar_delay(t, Some(&ion), &pos, 0.0, 90.0 * D2R);
        let want = CLIGHT * 5e-9 * (1.0 + 16.0 * 0.03_f64.powi(3));
        assert!((d - want).abs() < 1e-12, "{d} vs {want}");
    }

    /// Bad input must not panic.
    #[test]
    fn not_finite_input_does_not_panic() {
        let t = cal([2007.0, 1.0, 16.0, 1.0, 0.0, 0.0]);
        let ion = sample_ion();
        for a in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let _ = klobuchar_delay(t, Some(&ion), &[a, a, a], a, a);
            let _ = klobuchar_delay(t, None, &[0.5, 0.5, 0.0], a, 1.0);
            let _ = klobuchar_delay(
                t,
                Some(&Klobuchar {
                    alpha: [a; 4],
                    beta: [a; 4],
                }),
                &[0.5, 0.5, 0.0],
                1.0,
                1.0,
            );
            let _ = saastamoinen_delay(&[a, a, a], a, a);
            let _ = saastamoinen_delay(&[0.5, 0.5, 0.0], 1.0, a);
        }
        let (nan, inf) = (f64::NAN, f64::INFINITY);
        let pos = [0.5, 0.5, 0.0];
        let k = |p: Option<&Klobuchar>, pos: &[f64; 3], az: f64, el: f64| {
            klobuchar_delay(t, p, pos, az, el)
        };
        // night value `CLIGHT * f * 5E-9` for el = 1 rad (C: `src/rtkcmn.c:3705`, `3714`)
        let night = CLIGHT * (1.0 + 16.0 * (0.53 - 1.0 / PI).powi(3)) * 5e-9;
        let normal = k(Some(&ion), &pos, 1.0, 1.0);
        assert!(normal != night && normal.is_finite());
        for az in [nan, inf, f64::NEG_INFINITY] {
            assert!((k(Some(&ion), &pos, az, 1.0) - night).abs() < 1e-12);
        }
        assert!((k(Some(&ion), &[nan, 0.5, 0.0], 1.0, 1.0) - night).abs() < 1e-12);
        assert!((k(Some(&ion), &[0.5, nan, 0.0], 1.0, 1.0) - night).abs() < 1e-12);
        let nan_alpha = Klobuchar {
            alpha: [nan; 4],
            beta: ion.beta,
        };
        let nan_beta = Klobuchar {
            alpha: ion.alpha,
            beta: [nan; 4],
        };
        // a NaN amplitude is used by the daytime branch (`|x| < 1.57`): the result is NaN
        assert!(k(Some(&nan_alpha), &pos, 1.0, 1.0).is_nan());
        assert!((k(Some(&nan_beta), &pos, 1.0, 1.0) - night).abs() < 1e-12);
        // height: only the guard uses it
        assert_eq!(k(Some(&ion), &[0.5, 0.5, f64::NEG_INFINITY], 1.0, 1.0), 0.0);
        assert_eq!(k(Some(&ion), &[0.5, 0.5, nan], 1.0, 1.0), normal);
        assert_eq!(k(Some(&ion), &[0.5, 0.5, inf], 1.0, 1.0), normal);
        // elevation
        assert_eq!(k(Some(&ion), &pos, 1.0, f64::NEG_INFINITY), 0.0);
        assert!(!k(Some(&ion), &pos, 1.0, nan).is_finite());
        assert!(!k(Some(&ion), &pos, 1.0, inf).is_finite());
        // Saastamoinen
        let s = |pos: &[f64; 3], el: f64, h: f64| saastamoinen_delay(pos, el, h);
        assert_eq!(s(&[0.5, 0.5, inf], 1.0, 0.7), 0.0);
        assert_eq!(s(&[0.5, 0.5, f64::NEG_INFINITY], 1.0, 0.7), 0.0);
        assert_eq!(s(&pos, f64::NEG_INFINITY, 0.7), 0.0);
        assert!(s(&[0.5, 0.5, nan], 1.0, 0.7).is_nan());
        assert!(s(&pos, nan, 0.7).is_nan());
        assert!(s(&pos, inf, 0.7).is_nan());
        assert!(s(&[inf, 0.5, 0.0], 1.0, 0.7).is_nan());
        assert!(s(&pos, 1.0, nan).is_nan());
    }

    /// The period floor (C: `src/rtkcmn.c:3711`): a period below 72000 s is raised to
    /// 72000 s. The alpha values are not zero, so the default set is not used (the
    /// default is chosen only when all eight values are 0, C: `3686`).
    #[test]
    fn klobuchar_period_floor() {
        let t = cal([2007.0, 1.0, 16.0, 1.0, 0.0, 0.0]);
        let pos = [35.0 * D2R, 140.0 * D2R, 100.0];
        let alpha = sample_ion().alpha;
        let delay = |beta: [f64; 4]| {
            klobuchar_delay(
                t,
                Some(&Klobuchar { alpha, beta }),
                &pos,
                60.0 * D2R,
                75.0 * D2R,
            )
        };
        let at_floor = delay([72000.0, 0.0, 0.0, 0.0]);
        assert_eq!(delay([0.0; 4]), at_floor);
        assert_eq!(delay([50000.0, 0.0, 0.0, 0.0]), at_floor);
        // a period above the floor is used as it is
        assert_ne!(delay([100000.0, 0.0, 0.0, 0.0]), at_floor);
        // the default set would give another value
        assert_ne!(
            klobuchar_delay(t, None, &pos, 60.0 * D2R, 75.0 * D2R),
            at_floor
        );
    }

    /// Outcome rule 3 (C: `src/rtkcmn.c:3785`): 0 for height -101 m, 10001 m and
    /// elevation 0. The limits are `height < -100`, `height > 1E4`, `elevation <= 0`.
    #[test]
    fn saastamoinen_guards() {
        let lat_lon = [35.0 * D2R, 140.0 * D2R];
        let at = |h: f64, el: f64| saastamoinen_delay(&[lat_lon[0], lat_lon[1], h], el, 0.7);
        let el = 45.0 * D2R;
        assert_eq!(at(-101.0, el), 0.0);
        assert_eq!(at(10001.0, el), 0.0);
        assert_eq!(at(0.0, 0.0), 0.0);
        assert_eq!(at(0.0, -0.1), 0.0);
        assert!(at(-100.0, el) > 1.0);
        assert!(at(10000.0, el) > 0.1);
    }

    /// Derived selection rule (C: `src/rtkcmn.c:3788`): a height between -100 and 0 m
    /// is treated as 0 m in the atmosphere, so the delay equals the one at 0 m.
    #[test]
    fn saastamoinen_negative_height_uses_sea_level() {
        let el = 30.0 * D2R;
        let at = |h: f64| saastamoinen_delay(&[0.5, 1.0, h], el, 0.7);
        assert_eq!(at(-50.0), at(0.0));
        assert_ne!(at(50.0), at(0.0));
    }

    /// t_atmos.c:97-141 utest4, `tropmapf`: seven cases with both values, tolerance
    /// 1e-8 (lines 110-136; the NULL case of lines 138-139 gives the same dry value).
    #[test]
    fn utest4_niell_mapping() {
        let t1 = cal([2007.0, 1.0, 16.0, 6.0, 0.0, 0.0]); // lines 100, 108
        let t2 = cal([2030.0, 12.0, 31.0, 23.0, 59.0, 59.0]); // lines 100, 108
        let pos1 = [35.0 * D2R, 140.0 * D2R, 100.0]; // line 101
        let pos2 = [-80.0 * D2R, -170.0 * D2R, 1000.0]; // line 102
        let pos3 = [10.0 * D2R, 30.0 * D2R, 0.0]; // line 103
        let el1 = 75.0 * D2R; // line 104
        let el2 = 3.0 * D2R; // line 105
        let el3 = 60.0 * D2R; // line 106
        let el4 = 90.0 * D2R; // line 107
        let cases = [
            (t1, pos1, el1, 1.035184526466435, 1.035233787448654), // lines 110-112
            (t1, pos1, el2, 14.6432717117482, 16.455045694559484), // lines 114-116
            (t1, pos1, el3, 1.154226397147367, 1.15448112613961),  // lines 118-120
            (t1, pos1, el4, 1.000000000000000, 1.000000000000000), // lines 122-124
            (t2, pos1, el1, 1.035184415128022, 1.035233787448654), // lines 126-128
            (t1, pos2, el1, 1.035186155749051, 1.035230548304367), // lines 130-132
            (t1, pos3, el1, 1.035181919429758, 1.03523320031821),  // lines 134-136
        ];
        for (i, (t, pos, el, dry, wet)) in cases.into_iter().enumerate() {
            let (d, w) = niell_mapping(t, &pos, el);
            assert!((d - dry).abs() < 1e-8, "case {i}: dry {d}");
            assert!((w - wet).abs() < 1e-8, "case {i}: wet {w}");
        }
    }

    /// `tropmapf`: height above 20000 m (`src/rtkcmn.c:3881-3884`) and elevation 0
    /// (`src/rtkcmn.c:3836-3839`) give 0 for both. The height 20000 m and a small
    /// positive elevation still give values.
    #[test]
    fn niell_mapping_zero_cases() {
        let t = cal([2007.0, 1.0, 16.0, 6.0, 0.0, 0.0]);
        let high = [35.0 * D2R, 140.0 * D2R, 20001.0];
        assert_eq!(niell_mapping(t, &high, 75.0 * D2R), (0.0, 0.0));
        let low = [35.0 * D2R, 140.0 * D2R, -1000.5];
        assert_eq!(niell_mapping(t, &low, 75.0 * D2R), (0.0, 0.0));
        let pos = [35.0 * D2R, 140.0 * D2R, 100.0];
        assert_eq!(niell_mapping(t, &pos, 0.0), (0.0, 0.0));
        assert_eq!(niell_mapping(t, &pos, -0.1), (0.0, 0.0));
        let edge = [35.0 * D2R, 140.0 * D2R, 20000.0];
        let (dry, wet) = niell_mapping(t, &edge, 75.0 * D2R);
        assert!(dry > 1.0 && wet > 1.0);
        // NaN input, as the rustdoc says
        let nan_height = [35.0 * D2R, 140.0 * D2R, f64::NAN];
        let (dry, wet) = niell_mapping(t, &nan_height, 75.0 * D2R);
        assert!(dry.is_nan() && wet.is_finite());
        let (dry, wet) = niell_mapping(t, &pos, f64::NAN);
        assert!(dry.is_nan() && wet.is_nan());
        assert_eq!(
            niell_mapping(t, &[0.0, 0.0, f64::INFINITY], 1.0),
            (0.0, 0.0)
        );
    }

    /// R2, C 3724: at the height `HION` and above the factor is exactly 1.0, for any
    /// elevation.
    #[test]
    fn ionospheric_mapping_is_one_at_and_above_the_ionosphere_height() {
        for height in [HION, HION + 1000.0] {
            for elevation in [0.0, 0.5] {
                let pos = [35.0 * D2R, 135.0 * D2R, height];
                assert_eq!(ionospheric_mapping(&pos, elevation), 1.0);
            }
        }
    }

    /// R2, C 3725: at the zenith `sin(0.0)` is 0.0, `asin(0.0)` is 0.0 and `cos(0.0)` is 1.0.
    #[test]
    fn ionospheric_mapping_is_one_at_the_zenith() {
        for height in [0.0, 100.0] {
            let pos = [35.0 * D2R, 135.0 * D2R, height];
            assert_eq!(ionospheric_mapping(&pos, FRAC_PI_2), 1.0);
        }
    }

    /// R2, C 3725 in a second form: `sin(PI/2-el) = cos(el)` and `cos(asin(s)) = sqrt(1-s^2)`
    /// give `1.0 / sqrt(1.0 - (r * cos(el))^2)` with `r = (RE_WGS84 + h) / (RE_WGS84 + HION)`.
    /// This proves the formula, not the bits.
    #[test]
    fn ionospheric_mapping_follows_the_single_layer_formula() {
        for (height, elevation) in [
            (0.0, 0.0),
            (100.0, 30.0 * D2R),
            (-50.0, 0.25),
            (1000.0, 1.2),
        ] {
            let pos = [35.0 * D2R, 135.0 * D2R, height];
            let r = (RE_WGS84 + height) / (RE_WGS84 + HION);
            let s = r * math::cos(elevation);
            let want = 1.0 / math::sqrt(1.0 - s * s);
            let got = ionospheric_mapping(&pos, elevation);
            assert!(
                (got - want).abs() <= 1e-12 * want.abs(),
                "h {height} el {elevation}: {got} vs {want}"
            );
        }
    }
}
