// Derived from RTKLIB-EX (commit 62d4677), Copyright (c) 2007-2020, T. Takasu. BSD 2-Clause license, see LICENSE.

//! The estimated troposphere and ionosphere of the RTK engine: the time update of their
//! states, the delay of a satellite with the coefficients of the states, and the terms of the
//! double differences. C: `udtrop` (`src/rtkpos.c:601-628`), `prectrop` (`1158-1181`), the
//! troposphere terms of `ddres` (`1245-1248` and `1304-1312`), `udion` (`571-599`), the
//! mapping function `ionmapf` and the ionosphere terms of `ddres` (`1241-1244` and
//! `1294-1303`).
//!
//! The ionosphere has one state for each satellite, the vertical delay at the frequency L1
//! (`StateKey::Ionosphere`); the mapping function gives the slant delay and the factor
//! `(FREQL1/freq)^2` the delay of another frequency. A state that is not held has the value 0.0.
//!
//! The states of a receiver are the zenith wet delay (key index 0) and, with
//! [`RtkTroposphere::EstimateGradient`], the north and east gradients (1 and 2). With
//! [`RtkTroposphere::Estimate`] there are no gradient states, as C has `NT` 2 then
//! (`src/rtkpos.c:82`); the value of a gradient that is not held is 0.0, as in C.

use super::residuals::{BASELINE_UNIT, DoubleDifferenceInput};
use super::state::{StateKey, States, Tracks};
use super::{Receiver, RtkIonosphere, RtkOptions, RtkTroposphere};
use crate::atmos::{ionospheric_mapping, niell_mapping};
use crate::consts::FREQL1;
use crate::coord::ecef_to_geodetic;
use crate::math;
use crate::sat::Satellite;
use crate::time::Time;
use alloc::vec::Vec;

/// Initial zenith wet delay (m). C: `INIT_ZWD`, `src/rtkpos.c:71`.
const INIT_ZWD: f64 = 0.15;
/// Initial variance of a gradient (no unit: the gradients have none, `src/rtkpos.c:1170-1174`;
/// the C comment says m^2). C: `VAR_GRA`, `SQR(0.001)`, `src/rtkpos.c:70`.
const VAR_GRA: f64 = 0.001 * 0.001;
/// Initial value of a gradient. C: `initx(rtk,1E-6,VAR_GRA,++j)`, `src/rtkpos.c:615`.
const INITIAL_GRADIENT: f64 = 1E-6;
/// Factor of the process noise of a gradient to that of the zenith wet delay. C: `0.3` in
/// `SQR(rtk->opt.prn[2]*0.3)`, `src/rtkpos.c:623`.
const GRADIENT_NOISE_FACTOR: f64 = 0.3;
/// An ionosphere state is reset when both outage counters are above this value. C:
/// `GAP_RESION`, `src/rtkpos.c:73`.
const GAP_RESION: u32 = 120;
/// Initial value of an ionosphere state (m). C: `initx(rtk,1E-6,...)`, `src/rtkpos.c:590`.
const INITIAL_IONOSPHERE: f64 = 1E-6;
/// The number of receivers whose mapping factors are averaged. C: the `/2.0` of
/// `src/rtkpos.c:1243`.
const MAPPING_MEAN_COUNT: f64 = 2.0;
/// The key indices of the two gradients (north, east) of a receiver.
const GRADIENT_INDICES: [usize; 2] = [1, 2];
/// The receivers in the C order: rover, base (`i=0,1`, `src/rtkpos.c:608`).
const RECEIVERS: [Receiver; 2] = [Receiver::Rover, Receiver::Base];

/// The time update of the ionosphere states. C: `udion`, `src/rtkpos.c:571-599` (called from
/// `udstate`, 943-945). `tt` is the time since the last epoch (s), `baseline` the baseline
/// length (m) and `satellites` the common satellites.
///
/// First, a held state whose satellite has both outage counters above 120 gets the value
/// 0.0 and keeps its variance (579-584). With 1 frequency the second counter stays 0, so
/// no state is reset then, as in C. Then for each common satellite: a state with the value
/// 0.0 is started with 1E-6 and the variance `(std*bl/1E4)^2` (588-590), else the process
/// noise `(prn*bl/1E4*cos(el))^2*|tt|` is added to its variance (592-596). `el` is the
/// elevation of the single point position of the satellite, 0.0 when it has none (594).
pub(super) fn update_ionosphere(
    states: &mut States,
    tracks: &Tracks,
    satellites: &[Satellite],
    tt: f64,
    baseline: f64,
    options: &RtkOptions,
) {
    let held: Vec<Satellite> = states
        .keys()
        .iter()
        .filter_map(|key| match key {
            StateKey::Ionosphere(satellite) => Some(*satellite),
            _ => None,
        })
        .collect();
    for satellite in held {
        let key = StateKey::Ionosphere(satellite);
        let long_outage = tracks
            .get(satellite)
            .is_some_and(|t| t.outage[0] > GAP_RESION && t.outage[1] > GAP_RESION);
        if states.value(key) != 0.0 && long_outage {
            states.set_zero(key); // 583
        }
    }
    for &satellite in satellites {
        let key = StateKey::Ionosphere(satellite);
        if states.value(key) == 0.0 {
            // 590: SQR(std[1]*bl/1E4)
            let std = options.ionosphere_std * baseline / BASELINE_UNIT;
            states.init(key, INITIAL_IONOSPHERE, std * std);
        } else {
            let el = tracks
                .get(satellite)
                .and_then(|t| t.azel)
                .map_or(0.0, |azel| azel[1]); // 594
            // 596: SQR(prn[1]*bl/1E4*fact)*fabs(tt), `fact=cos(el)`
            let noise = options.ionosphere_noise * baseline / BASELINE_UNIT * math::cos(el);
            states.add_variance(key, (noise * noise) * tt.abs());
        }
    }
}

/// The delay of one satellite at one receiver and the coefficients of the states. C: the
/// return value and `dtdx` of `prectrop`.
type Delay = (f64, [f64; 3]);

/// The time update of the troposphere states of both receivers. C: `udtrop`,
/// `src/rtkpos.c:601-628` (called from `udstate`, 947-949). `tt` is the time since the last
/// epoch (s).
///
/// A zenith wet delay with the value 0.0 (not held, or set to 0.0) is started (611-612), with
/// the two gradients when they are estimated (614-616). Otherwise the process noise is added
/// to its variance (619) and, with [`RtkTroposphere::EstimateGradient`], to the variance of
/// each gradient (621-625), even when the gradient is not held.
pub(super) fn update_troposphere(states: &mut States, tt: f64, options: &RtkOptions) {
    let gradients = options.troposphere == RtkTroposphere::EstimateGradient;
    let prn = options.troposphere_noise;
    for receiver in RECEIVERS {
        let zenith = StateKey::Troposphere(receiver, 0);
        if states.value(zenith) == 0.0 {
            // 611-612: SQR(std[2])
            states.init(
                zenith,
                INIT_ZWD,
                options.troposphere_std * options.troposphere_std,
            );
            if gradients {
                for k in GRADIENT_INDICES {
                    states.init(
                        StateKey::Troposphere(receiver, k),
                        INITIAL_GRADIENT,
                        VAR_GRA,
                    ); // 615
                }
            }
        } else {
            // 619: SQR(prn[2])*fabs(tt)
            states.add_variance(zenith, (prn * prn) * tt.abs());
            if gradients {
                for k in GRADIENT_INDICES {
                    // 623: SQR(prn[2]*0.3)*fabs(tt)
                    let noise = prn * GRADIENT_NOISE_FACTOR;
                    states.add_variance(
                        StateKey::Troposphere(receiver, k),
                        (noise * noise) * tt.abs(),
                    );
                }
            }
        }
    }
}

/// The wet troposphere delay of a satellite at a receiver and the coefficients of the
/// states of the receiver. C: `prectrop`, `src/rtkpos.c:1158-1181`.
///
/// `geodetic` is the receiver position (lat, lon, height), `azel` the azimuth and elevation
/// of the satellite (rad). The delay is the wet mapping function times the zenith wet delay
/// (1180); with [`RtkTroposphere::EstimateGradient`] and an elevation above 0 the mapping
/// gets the gradient terms (1168-1176). The coefficients are `[d/d zenith, d/d north, d/d
/// east]` (1175-1179). A state that is not held has the value 0.0.
pub(super) fn troposphere_delay(
    time: Time,
    geodetic: &[f64; 3],
    receiver: Receiver,
    azel: [f64; 2],
    options: &RtkOptions,
    states: &States,
) -> Delay {
    // 1166: the wet mapping function
    let (_, mut m_w) = niell_mapping(time, geodetic, azel[1]);
    let value = |k: usize| states.value(StateKey::Troposphere(receiver, k));
    let mut dtdx = [0.0; 3];
    if options.troposphere == RtkTroposphere::EstimateGradient && azel[1] > 0.0 {
        // 1171-1176, C order of the operations
        let cotz = 1.0 / math::tan(azel[1]);
        let grad_n = m_w * cotz * math::cos(azel[0]);
        let grad_e = m_w * cotz * math::sin(azel[0]);
        m_w += grad_n * value(1) + grad_e * value(2);
        dtdx[1] = grad_n * value(0);
        dtdx[2] = grad_e * value(0);
    } // else 1178: the gradient coefficients are 0.0
    dtdx[0] = m_w; // 1179
    (m_w * value(0), dtdx) // 1180
}

/// The delays of one common satellite at the rover and at the base (C `tropu[i]`,
/// `dtdxu+i*3`, `tropr[i]`, `dtdxr+i*3`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct TroposphereFactors {
    rover: Delay,
    base: Delay,
}

/// The factors of every common satellite (pair) of a call of `double_differences`. C:
/// `ddres`, `src/rtkpos.c:1229` and `1245-1248`. The rover position is the one of the states
/// of the pass, the time is the solution time (`rtk->sol.time`). A record without look
/// angles has the azimuth and elevation 0.0 (the C array `azel` starts with zeros).
///
/// The list is empty with [`RtkTroposphere::Model`]: C makes the factors only with an
/// estimated troposphere (1245).
pub(super) fn troposphere_factors(input: &DoubleDifferenceInput) -> Vec<TroposphereFactors> {
    if input.options.troposphere == RtkTroposphere::Model {
        return Vec::new();
    }
    let rover_geodetic = ecef_to_geodetic(&super::update::position(input.states)); // 1229
    let base_geodetic = ecef_to_geodetic(input.base_position); // 1229
    let angles = |look: Option<super::residuals::Look>| {
        look.map_or([0.0, 0.0], |look| [look.azimuth, look.elevation])
    };
    input
        .pairs
        .iter()
        .map(|&(iu, ir)| TroposphereFactors {
            // 1246
            rover: troposphere_delay(
                input.time,
                &rover_geodetic,
                Receiver::Rover,
                angles(input.rover.get(iu).and_then(|zd| zd.look)),
                input.options,
                input.states,
            ),
            // 1247
            base: troposphere_delay(
                input.time,
                &base_geodetic,
                Receiver::Base,
                angles(input.base.get(ir).and_then(|zd| zd.look)),
                input.options,
                input.states,
            ),
        })
        .collect()
}

/// The ionosphere mapping factor `im` of every common satellite (pair) of a call of
/// `double_differences`: the mean of the factors at the rover and at the base. C: `ddres`,
/// `src/rtkpos.c:1229` and `1241-1244`. The rover position is the one of the states of the
/// pass. A record without look angles has the elevation 0.0 (the C array `azel` starts with
/// zeros).
///
/// The list is empty unless the ionosphere is estimated: C makes the factors only then
/// (1242).
pub(super) fn ionosphere_factors(input: &DoubleDifferenceInput) -> Vec<f64> {
    if input.options.ionosphere != RtkIonosphere::Estimate {
        return Vec::new();
    }
    let rover_geodetic = ecef_to_geodetic(&super::update::position(input.states)); // 1229
    let base_geodetic = ecef_to_geodetic(input.base_position); // 1229
    let elevation = |look: Option<super::residuals::Look>| look.map_or(0.0, |l| l.elevation);
    input
        .pairs
        .iter()
        .map(|&(iu, ir)| {
            let rover = ionospheric_mapping(
                &rover_geodetic,
                elevation(input.rover.get(iu).and_then(|zd| zd.look)),
            );
            let base = ionospheric_mapping(
                &base_geodetic,
                elevation(input.base.get(ir).and_then(|zd| zd.look)),
            );
            (rover + base) / MAPPING_MEAN_COUNT // 1243
        })
        .collect()
}

/// The ionosphere terms of one double difference of the satellites `i` and `j`. C: `ddres`,
/// `src/rtkpos.c:1294-1303`. `im` are the mapping factors and `freq` the frequencies of the
/// rover slot of the row. The sign is -1.0 for a code row and 1.0 for a phase row (1296,
/// 1297). The residual `v` is reduced by the double difference of the delays (1298); the row
/// `h` gets the coefficients of the two ionosphere states (1300, 1301).
pub(super) fn add_ionosphere_terms(
    (v, h): (&mut f64, &mut Vec<(StateKey, f64)>),
    states: &States,
    (sat_i, sat_j): (Satellite, Satellite),
    (im_i, im_j): (f64, f64),
    (freq_i, freq_j): (f64, f64),
    code: bool,
) {
    let sign = if code { -1.0 } else { 1.0 };
    let didx_i = sign * im_i * ((FREQL1 / freq_i) * (FREQL1 / freq_i)); // 1296
    let didx_j = sign * im_j * ((FREQL1 / freq_j) * (FREQL1 / freq_j)); // 1297
    *v -= didx_i * states.value(StateKey::Ionosphere(sat_i))
        - didx_j * states.value(StateKey::Ionosphere(sat_j)); // 1298
    h.push((StateKey::Ionosphere(sat_i), didx_i)); // 1300
    h.push((StateKey::Ionosphere(sat_j), -didx_j)); // 1301
}

/// The troposphere terms of one double difference of the satellites `i` and `j`. C: `ddres`,
/// `src/rtkpos.c:1304-1312`. The residual `v` is reduced by the double difference of the
/// delays (1306); the row `h` gets the coefficients of the zenith wet delay and, with
/// gradients, of the two gradients, rover then base (1307-1311).
pub(super) fn add_troposphere_terms(
    (v, h): (&mut f64, &mut Vec<(StateKey, f64)>),
    options: &RtkOptions,
    (i, j): (&TroposphereFactors, &TroposphereFactors),
) {
    // 1306
    *v -= (i.rover.0 - j.rover.0) - (i.base.0 - j.base.0);
    // 1307: k < (tropopt<ESTG?1:3)
    let count = if options.troposphere == RtkTroposphere::EstimateGradient {
        GRADIENT_INDICES.len() + 1
    } else {
        1
    };
    let rover = i.rover.1.iter().zip(&j.rover.1).take(count).enumerate();
    for (k, (di, dj)) in rover {
        h.push((StateKey::Troposphere(Receiver::Rover, k), di - dj)); // 1309
    }
    let base = i.base.1.iter().zip(&j.base.1).take(count).enumerate();
    for (k, (di, dj)) in base {
        h.push((StateKey::Troposphere(Receiver::Base, k), -(di - dj))); // 1310
    }
}

#[cfg(test)]
pub(super) mod tests {
    use super::*;
    use crate::sat::System;
    use core::f64::consts::PI;

    // Expected values are worked out from the C lines of `src/rtkpos.c` at the reference
    // commit (named at each test), in the C order of the operations, with exact binary
    // numbers for the inputs. The wet mapping function is `atmos::niell_mapping` (checked
    // against `test/utest/t_atmos.c` by task S4-2).

    fn options(troposphere: RtkTroposphere) -> RtkOptions {
        RtkOptions {
            troposphere,
            ..RtkOptions::default()
        }
    }

    fn time() -> Time {
        Time::from_gps_week(2000, 0.0).unwrap()
    }

    fn geodetic(height: f64) -> [f64; 3] {
        [35.0 * PI / 180.0, 135.0 * PI / 180.0, height]
    }

    fn key(receiver: Receiver, k: usize) -> StateKey {
        StateKey::Troposphere(receiver, k)
    }

    /// R2, C 608-612: the first call with `Estimate` starts the zenith wet delay of both
    /// receivers with 0.15 and `SQR(std[2])` (0.3 is the default `std[2]`), and no gradient.
    #[test]
    fn udtrop_starts_the_zenith_wet_delay_of_both_receivers() {
        let mut states = States::new();
        update_troposphere(&mut states, 30.0, &options(RtkTroposphere::Estimate));
        for receiver in RECEIVERS {
            assert!(states.contains(key(receiver, 0)));
            assert_eq!(states.value(key(receiver, 0)), 0.15);
            assert_eq!(states.variance(key(receiver, 0)), 0.3 * 0.3);
            for k in [1, 2] {
                assert!(!states.contains(key(receiver, k)));
            }
        }
        assert_eq!(states.keys().len(), 2);
    }

    /// R2, C 614-616: only `EstimateGradient` starts the two gradients, with 1E-6 and
    /// `SQR(0.001)`; `initx` clears the covariance, so it is 0.0.
    #[test]
    fn udtrop_starts_the_gradients_only_with_estimate_gradient() {
        let mut states = States::new();
        update_troposphere(
            &mut states,
            30.0,
            &options(RtkTroposphere::EstimateGradient),
        );
        for receiver in RECEIVERS {
            assert_eq!(states.value(key(receiver, 0)), 0.15);
            for k in [1, 2] {
                assert_eq!(states.value(key(receiver, k)), 1e-6);
                assert_eq!(states.variance(key(receiver, k)), 0.001 * 0.001);
                assert_eq!(states.covariance(key(receiver, 0), key(receiver, k)), 0.0);
                assert_eq!(states.covariance(key(receiver, k), key(receiver, 0)), 0.0);
            }
            assert_eq!(states.covariance(key(receiver, 1), key(receiver, 2)), 0.0);
        }
        assert_eq!(states.keys().len(), 6);
    }

    /// R2, C 619-625: the second call adds the noise with `fabs(tt)`: `SQR(prn[2])*fabs(tt)`
    /// to the zenith wet delay and `SQR(prn[2]*0.3)*fabs(tt)` to each gradient (`prn[2]` is
    /// 1e-4 by default); the values stay. With `Estimate` no gradient gets a variance.
    #[test]
    fn udtrop_adds_the_noise_with_the_absolute_time_difference() {
        let mut states = States::new();
        let gradient = options(RtkTroposphere::EstimateGradient);
        update_troposphere(&mut states, 30.0, &gradient);
        update_troposphere(&mut states, -30.0, &gradient);
        for receiver in RECEIVERS {
            assert_eq!(states.value(key(receiver, 0)), 0.15);
            assert_eq!(
                states.variance(key(receiver, 0)),
                0.3 * 0.3 + (1e-4 * 1e-4) * 30.0
            );
            for k in [1, 2] {
                assert_eq!(states.value(key(receiver, k)), 1e-6);
                assert_eq!(
                    states.variance(key(receiver, k)),
                    0.001 * 0.001 + ((1e-4 * 0.3) * (1e-4 * 0.3)) * 30.0
                );
            }
        }
        let mut states = States::new();
        let zenith = options(RtkTroposphere::Estimate);
        update_troposphere(&mut states, 30.0, &zenith);
        update_troposphere(&mut states, -30.0, &zenith);
        for receiver in RECEIVERS {
            assert_eq!(
                states.variance(key(receiver, 0)),
                0.3 * 0.3 + (1e-4 * 1e-4) * 30.0
            );
            assert_eq!(states.variance(key(receiver, 1)), 0.0);
            assert_eq!(states.variance(key(receiver, 2)), 0.0);
        }
    }

    /// R2, C 621-625: C adds the gradient noise to the diagonal of a gradient that is not
    /// held; the store keeps that variance.
    #[test]
    fn udtrop_adds_the_gradient_noise_also_when_a_gradient_is_not_held() {
        let mut states = States::new();
        for receiver in RECEIVERS {
            states.init(key(receiver, 0), 0.25, 1.0);
        }
        update_troposphere(
            &mut states,
            10.0,
            &options(RtkTroposphere::EstimateGradient),
        );
        for receiver in RECEIVERS {
            assert_eq!(
                states.variance(key(receiver, 0)),
                1.0 + (1e-4 * 1e-4) * 10.0
            );
            for k in [1, 2] {
                assert!(!states.contains(key(receiver, k)));
                assert_eq!(
                    states.variance(key(receiver, k)),
                    ((1e-4 * 0.3) * (1e-4 * 0.3)) * 10.0
                );
            }
        }
    }

    /// R2, C 611-612: a zenith wet delay with the value 0.0 (here made with `init` and then
    /// `set_zero`, which keeps the variance) is started again.
    #[test]
    fn udtrop_starts_a_zenith_wet_delay_with_the_value_zero_again() {
        let mut states = States::new();
        for receiver in RECEIVERS {
            states.init(key(receiver, 0), 0.5, 4.0);
            states.set_zero(key(receiver, 0));
            assert!(!states.contains(key(receiver, 0)));
            assert_eq!(states.variance(key(receiver, 0)), 4.0);
        }
        update_troposphere(&mut states, 30.0, &options(RtkTroposphere::Estimate));
        for receiver in RECEIVERS {
            assert!(states.contains(key(receiver, 0)));
            assert_eq!(states.value(key(receiver, 0)), 0.15);
            assert_eq!(states.variance(key(receiver, 0)), 0.3 * 0.3);
        }
    }

    /// The C lines 1166-1180 (`prectrop`) worked out in C order, from the wet mapping of
    /// `niell_mapping`: the delay and `dtdx` with or without the gradient terms. It is the one
    /// owner of this rule in the test code and does not call `troposphere_delay`.
    pub(crate) fn c_prectrop(
        time: Time,
        geodetic: &[f64; 3],
        (az, el): (f64, f64),
        x: [f64; 3],
        gradients: bool,
    ) -> Delay {
        let (_, mut m_w) = niell_mapping(time, geodetic, el); // 1166
        let mut dtdx = [0.0; 3];
        if gradients && el > 0.0 {
            // 1168
            let cotz = 1.0 / math::tan(el); // 1171
            let grad_n = m_w * cotz * math::cos(az); // 1172
            let grad_e = m_w * cotz * math::sin(az); // 1173
            m_w += grad_n * x[1] + grad_e * x[2]; // 1174
            dtdx[1] = grad_n * x[0]; // 1175
            dtdx[2] = grad_e * x[0]; // 1176
        } // else 1178: dtdx[1] and dtdx[2] stay 0.0
        dtdx[0] = m_w; // 1179
        (m_w * x[0], dtdx) // 1180
    }

    fn with_zenith(x0: f64, gradients: Option<(f64, f64)>) -> States {
        let mut states = States::new();
        states.init(key(Receiver::Rover, 0), x0, 1.0);
        if let Some((x1, x2)) = gradients {
            states.init(key(Receiver::Rover, 1), x1, 1.0);
            states.init(key(Receiver::Rover, 2), x2, 1.0);
        }
        states
    }

    /// R3, C 1166 and 1178-1180: without gradients the delay is `m_w*x[i]`, the coefficients
    /// are `m_w, 0, 0`. A gradient state in the store is not read.
    #[test]
    fn prectrop_without_gradients_has_no_gradient_coefficients() {
        let (_, m_w) = niell_mapping(time(), &geodetic(50.0), 0.75);
        let states = with_zenith(0.125, Some((0.0625, -0.03125)));
        let (delay, dtdx) = troposphere_delay(
            time(),
            &geodetic(50.0),
            Receiver::Rover,
            [1.25, 0.75],
            &options(RtkTroposphere::Estimate),
            &states,
        );
        assert_eq!(delay, m_w * 0.125);
        assert_eq!(dtdx, [m_w, 0.0, 0.0]);
    }

    /// R3, C 1166-1180 in C order (the helper `c_prectrop`): `cotz=1.0/tan(el)`,
    /// `grad_n=m_w*cotz*cos(az)`, `grad_e=m_w*cotz*sin(az)`, `m_w+=grad_n*x[i+1]+grad_e*x[i+2]`,
    /// `dtdx[1]=grad_n*x[i]`, `dtdx[2]=grad_e*x[i]`, `dtdx[0]=m_w`, result `m_w*x[i]`.
    #[test]
    fn prectrop_with_gradients_adds_the_gradient_terms() {
        let (az, el) = (1.25, 0.75);
        let (_, m_w) = niell_mapping(time(), &geodetic(50.0), el);
        let states = with_zenith(0.125, Some((0.0625, -0.03125)));
        let x = [0.125, 0.0625, -0.03125];
        let (expected_delay, expected_dtdx) =
            c_prectrop(time(), &geodetic(50.0), (az, el), x, true);
        let (delay, dtdx) = troposphere_delay(
            time(),
            &geodetic(50.0),
            Receiver::Rover,
            [az, el],
            &options(RtkTroposphere::EstimateGradient),
            &states,
        );
        assert_eq!(delay, expected_delay);
        assert_eq!(dtdx, expected_dtdx);
        // the gradient terms change the result: a gradient of 0.0 would give m_w
        assert_ne!(expected_dtdx[0], m_w);
        assert!(dtdx[1] != 0.0 && dtdx[2] != 0.0);
    }

    /// R3, C 1168 and `nmf` (`src/rtkcmn.c:3836-3839`): at and below the horizon the wet
    /// mapping is 0.0, and the gradient terms are not made (the elevation is not above 0).
    #[test]
    fn prectrop_is_zero_at_and_below_the_horizon() {
        let states = with_zenith(0.125, Some((0.0625, -0.03125)));
        for elevation in [0.0, -0.125] {
            let (delay, dtdx) = troposphere_delay(
                time(),
                &geodetic(50.0),
                Receiver::Rover,
                [1.25, elevation],
                &options(RtkTroposphere::EstimateGradient),
                &states,
            );
            assert_eq!(delay, 0.0);
            assert_eq!(dtdx, [0.0; 3]);
        }
    }

    /// R3, `tropmapf` (`src/rtkcmn.c:3881-3884`): above 20000 m the wet mapping is 0.0.
    #[test]
    fn prectrop_is_zero_above_the_height_limit() {
        let states = with_zenith(0.125, Some((0.0625, -0.03125)));
        for troposphere in [RtkTroposphere::Estimate, RtkTroposphere::EstimateGradient] {
            let (delay, dtdx) = troposphere_delay(
                time(),
                &geodetic(20001.0),
                Receiver::Rover,
                [1.25, 0.75],
                &options(troposphere),
                &states,
            );
            assert_eq!(delay, 0.0);
            assert_eq!(dtdx, [0.0; 3]);
        }
    }

    // ---- the ionosphere (RR-80) ----

    /// The baseline of the tests (m): 0.03 * 2.5e4 / 1E4 is the start standard deviation.
    const BASELINE: f64 = 2.5e4;

    fn g(prn: u8) -> Satellite {
        Satellite::new(System::Gps, prn).unwrap()
    }

    fn ion(satellite: Satellite) -> StateKey {
        StateKey::Ionosphere(satellite)
    }

    /// R3, C 585-590: two common satellites without a state start with 1E-6 and
    /// `SQR(std[1]*bl/1E4)` (`std[1]` is 0.03 by default); a held satellite that is not
    /// in the list keeps its value and variance (no noise).
    #[test]
    fn udion_starts_the_state_of_each_common_satellite() {
        let mut states = States::new();
        states.init(ion(g(9)), 0.5, 0.25);
        update_ionosphere(
            &mut states,
            &Tracks::new(),
            &[g(1), g(2)],
            30.0,
            BASELINE,
            &RtkOptions::default(),
        );
        for satellite in [g(1), g(2)] {
            assert_eq!(states.value(ion(satellite)), 1E-6);
            assert_eq!(
                states.variance(ion(satellite)),
                (0.03 * 2.5e4 / 1E4) * (0.03 * 2.5e4 / 1E4)
            );
        }
        assert_eq!(states.value(ion(g(9))), 0.5);
        assert_eq!(states.variance(ion(g(9))), 0.25);
    }

    /// R3, C 592-596: a held state gets `SQR(prn[1]*bl/1E4*cos(el))*fabs(tt)` (`prn[1]` is
    /// 1e-3 by default) with `el` of the single point position of the satellite, 0.0 without
    /// one; the values stay.
    #[test]
    fn udion_adds_the_noise_with_the_elevation_factor() {
        let mut states = States::new();
        let mut tracks = Tracks::new();
        for satellite in [g(1), g(2)] {
            states.init(ion(satellite), 0.5, 0.25);
            tracks.track_mut(satellite, 2, 20, 0);
        }
        tracks.track_mut(g(1), 2, 20, 0).azel = Some([0.3, 0.5]);
        update_ionosphere(
            &mut states,
            &tracks,
            &[g(1), g(2)],
            -30.0,
            BASELINE,
            &RtkOptions::default(),
        );
        let n1 = 1e-3 * 2.5e4 / 1E4 * math::cos(0.5);
        let n2 = 1e-3 * 2.5e4 / 1E4 * math::cos(0.0);
        assert_eq!(states.value(ion(g(1))), 0.5);
        assert_eq!(states.value(ion(g(2))), 0.5);
        assert_eq!(states.variance(ion(g(1))), 0.25 + (n1 * n1) * 30.0);
        assert_eq!(states.variance(ion(g(2))), 0.25 + (n2 * n2) * 30.0);
    }

    /// R3, C 579-584 and 590: a held state is set to 0.0 (the variance stays) only when both
    /// outage counters are above 120; with the satellite common it starts again in the same
    /// call.
    #[test]
    fn udion_resets_a_state_only_after_both_outages() {
        let reset = |outage: [u32; 4], common: &[Satellite]| {
            let mut states = States::new();
            let mut tracks = Tracks::new();
            states.init(ion(g(1)), 0.5, 0.25);
            tracks.track_mut(g(1), 2, 20, 0).outage = outage;
            update_ionosphere(
                &mut states,
                &tracks,
                common,
                30.0,
                BASELINE,
                &RtkOptions::default(),
            );
            states
        };
        let states = reset([121, 121, 0, 0], &[]);
        assert_eq!(states.value(ion(g(1))), 0.0);
        assert_eq!(states.variance(ion(g(1))), 0.25);
        // 120 is not above 120; one counter alone and 1 frequency (second counter 0) do not
        // reset
        for outage in [[121, 120, 0, 0], [120, 121, 0, 0], [500, 0, 0, 0]] {
            let states = reset(outage, &[]);
            assert_eq!(states.value(ion(g(1))), 0.5, "{outage:?}");
            assert_eq!(states.variance(ion(g(1))), 0.25, "{outage:?}");
        }
        let states = reset([121, 121, 0, 0], &[g(1)]);
        let start = 0.03 * 2.5e4 / 1E4;
        assert_eq!(states.value(ion(g(1))), 1E-6);
        assert_eq!(states.variance(ion(g(1))), start * start);
    }
}
