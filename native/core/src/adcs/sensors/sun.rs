//! Sun-sensor model (M5, owned by m5-vector-sensors).
//!
//! FROZEN conventions: unit vectors, angles in rad; sun direction and
//! eclipse state come exclusively from the supplied `AocsEnvironment`;
//! noise drawn ONLY from the per-sensor `SeededRng` substream supplied to
//! `sample`.
//!
//! Draw contract (FROZEN): all dropout checks run FIRST and consume zero
//! draws; a produced sample consumes EXACTLY 3 Gaussian draws (one per
//! body axis, renormalized).

use super::{AocsEnvironment, AttitudeSensor, Measurement, MeasurementKind, SensorKind};
use crate::{
    adcs::estimation::AttitudeTruth,
    math::{
        numerics::{
            math::{add3, dot3, is_finite_vec3, normalize3},
            quaternion::quat_rotate_inv,
        },
        rng::SeededRng,
    },
    mission::attitude::SunSensorSpec,
    runtime::errors::LeibnizResult,
};

/// FROZEN eclipse-blinding threshold: penumbra beyond half occultation
/// (shadow factor below 0.5) blinds the coarse sun sensor.
const SHADOW_BLIND_THRESHOLD: f64 = 0.5;

/// Sun sensor emitting `MeasurementKind::SunVector` (measured unit body
/// sun direction plus reference inertial sun direction).
pub struct SunSensor {
    name: String,
    sample_rate_hz: f64,
    /// Sensor boresight, unit vector in the body frame.
    boresight_b: [f64; 3],
    fov_half_angle_rad: f64,
    sigma_rad: f64,
}

impl SunSensor {
    /// Build a sun sensor from its hardware spec
    /// (`crate::mission::attitude::SunSensorSpec`).
    pub fn new(spec: &SunSensorSpec) -> LeibnizResult<Self> {
        spec.validate()?;
        Ok(Self {
            name: spec.name().to_string(),
            sample_rate_hz: spec.sample_rate_hz(),
            boresight_b: spec.boresight_b(),
            fov_half_angle_rad: spec.fov_half_angle_rad(),
            sigma_rad: spec.sigma_rad(),
        })
    }
}

impl AttitudeSensor for SunSensor {
    fn name(&self) -> &str {
        &self.name
    }

    fn kind(&self) -> SensorKind {
        SensorKind::SunSensor
    }

    fn sample_rate_hz(&self) -> f64 {
        self.sample_rate_hz
    }

    fn sample(
        &mut self,
        truth: &AttitudeTruth,
        env: &dyn AocsEnvironment,
        rng: &mut SeededRng,
    ) -> LeibnizResult<Option<Measurement>> {
        // Dropout checks, FROZEN order, zero draws each.
        //
        // (a) No sun model configured.
        let Some(s_i) = env.sun_direction_i(truth.t_s) else {
            return Ok(None);
        };

        // (b) Eclipse-aware via the shared shadow function: penumbra beyond
        // half occultation blinds the coarse sensor (FROZEN threshold 0.5).
        if env.shadow_factor(truth.t_s, truth.position_i_km)? < SHADOW_BLIND_THRESHOLD {
            return Ok(None);
        }

        // (c) Field of view: true body sun direction versus the boresight.
        let s_true_b = quat_rotate_inv(truth.q_bi, s_i);
        let angle = dot3(s_true_b, self.boresight_b).clamp(-1.0, 1.0).acos();
        if angle > self.fov_half_angle_rad {
            return Ok(None);
        }

        // (d) Non-finite truth quaternion or position.
        if truth.q_bi.iter().any(|c| !c.is_finite()) || !is_finite_vec3(truth.position_i_km) {
            return Ok(None);
        }

        // EXACTLY 3 Gaussian draws, one per body axis; renormalize
        // (degenerate direction cannot happen for sigma well below 1, but
        // `normalize3` returning `None` maps to a fail-soft dropout).
        let noise = [
            rng.gaussian_scaled(self.sigma_rad),
            rng.gaussian_scaled(self.sigma_rad),
            rng.gaussian_scaled(self.sigma_rad),
        ];
        let Some(s_meas_b) = normalize3(add3(s_true_b, noise)) else {
            return Ok(None);
        };

        Ok(Some(Measurement {
            t_s: truth.t_s,
            sensor: self.name.clone(),
            kind: MeasurementKind::SunVector {
                s_b: s_meas_b,
                s_ref_i: s_i,
                sigma_rad: self.sigma_rad,
            },
        }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::numerics::quaternion::QUAT_IDENTITY;

    struct SunEnv {
        sun_direction_i: Option<[f64; 3]>,
        shadow: f64,
    }

    impl AocsEnvironment for SunEnv {
        fn sun_direction_i(&self, _t_s: f64) -> Option<[f64; 3]> {
            self.sun_direction_i
        }

        fn shadow_factor(&self, _t_s: f64, _r_i_km: [f64; 3]) -> LeibnizResult<f64> {
            Ok(self.shadow)
        }

        fn b_field_i_t(&self, _t_s: f64, _r_i_km: [f64; 3]) -> LeibnizResult<Option<[f64; 3]>> {
            Ok(None)
        }
    }

    fn truth() -> AttitudeTruth {
        AttitudeTruth {
            t_s: 5.0,
            q_bi: QUAT_IDENTITY,
            omega_b_rad_s: [0.0; 3],
            wheel_momenta_nms: Vec::new(),
            gimbal_angles_rad: Vec::new(),
            position_i_km: [7000.0, 0.0, 0.0],
            velocity_i_km_s: [0.0, 7.5, 0.0],
        }
    }

    fn spec() -> SunSensorSpec {
        SunSensorSpec::new("css", 2.0, [1.0, 0.0, 0.0], 1.0, 1.0e-3).expect("spec")
    }

    #[test]
    fn produced_sample_replays_exact_draw_order() {
        let mut sensor = SunSensor::new(&spec()).expect("sensor");
        let env = SunEnv {
            sun_direction_i: Some([1.0, 0.0, 0.0]),
            shadow: 1.0,
        };
        let truth = truth();
        let mut rng = SeededRng::substream(17, "adcs.sensors.css");
        let mut replay = rng.clone();
        let measurement = sensor
            .sample(&truth, &env, &mut rng)
            .expect("sampling should succeed")
            .expect("sample");

        let s_i: [f64; 3] = [1.0, 0.0, 0.0];
        let s_true_b = quat_rotate_inv(truth.q_bi, s_i);
        let noise = [
            replay.gaussian_scaled(1.0e-3),
            replay.gaussian_scaled(1.0e-3),
            replay.gaussian_scaled(1.0e-3),
        ];
        let expected = normalize3(add3(s_true_b, noise)).expect("unit");
        match measurement.kind {
            MeasurementKind::SunVector {
                s_b,
                s_ref_i,
                sigma_rad,
            } => {
                for i in 0..3 {
                    assert_eq!(s_b[i].to_bits(), expected[i].to_bits(), "axis {i}");
                    assert_eq!(s_ref_i[i].to_bits(), s_i[i].to_bits());
                }
                assert_eq!(sigma_rad.to_bits(), 1.0e-3f64.to_bits());
            }
            other => panic!("expected SunVector, got {other:?}"),
        }

        // Exactly 3 gaussians consumed.
        assert_eq!(rng.gaussian().to_bits(), replay.gaussian().to_bits());
        assert_eq!(rng.next_u64(), replay.next_u64());
    }

    #[test]
    fn missing_sun_model_drops_out_with_zero_draws() {
        let mut sensor = SunSensor::new(&spec()).expect("sensor");
        let env = SunEnv {
            sun_direction_i: None,
            shadow: 1.0,
        };
        let mut rng = SeededRng::substream(23, "adcs.sensors.css");
        assert!(
            sensor
                .sample(&truth(), &env, &mut rng)
                .expect("sampling should succeed")
                .is_none()
        );

        let mut fresh = SeededRng::substream(23, "adcs.sensors.css");
        assert_eq!(rng.uniform().to_bits(), fresh.uniform().to_bits());
    }

    #[test]
    fn non_finite_truth_drops_out_with_zero_draws() {
        let mut sensor = SunSensor::new(&spec()).expect("sensor");
        let env = SunEnv {
            sun_direction_i: Some([1.0, 0.0, 0.0]),
            shadow: 1.0,
        };
        let mut truth = truth();
        truth.q_bi = [f64::NAN, 0.0, 0.0, 0.0];
        let mut rng = SeededRng::substream(29, "adcs.sensors.css");
        assert!(
            sensor
                .sample(&truth, &env, &mut rng)
                .expect("sampling should succeed")
                .is_none()
        );

        let mut fresh = SeededRng::substream(29, "adcs.sensors.css");
        assert_eq!(rng.uniform().to_bits(), fresh.uniform().to_bits());
    }
}
