//! Orbit-knowledge sensor model (M5, owned by m5-vector-sensors).
//!
//! FROZEN conventions: translational km, km/s (the ONLY translational
//! sensor, per `OrbitKnowledgeSpec`; no unit conversion anywhere); noise
//! drawn ONLY from the per-sensor `SeededRng` substream supplied to
//! `sample`.
//!
//! Draw contract (FROZEN): `Truth` consumes zero draws; `GpsNoise`
//! consumes EXACTLY 6 draws in frozen order — 3 position then 3 velocity.
//!
//! The M5 MEKF ignores `MeasurementKind::OrbitState` (documented no-op);
//! the sensor exists for telemetry and the M6+ consumers.

use super::{AocsEnvironment, AttitudeSensor, Measurement, MeasurementKind, SensorKind};
use crate::{
    adcs::estimation::AttitudeTruth,
    math::rng::SeededRng,
    mission::attitude::OrbitKnowledgeSpec,
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Fixed sensor instance name (participates in suite-wide name
/// uniqueness: per-sensor RNG substreams derive from names).
pub(crate) const ORBIT_KNOWLEDGE_SENSOR_NAME: &str = "orbit_knowledge";

/// Onboard orbit-knowledge channel emitting `MeasurementKind::OrbitState`
/// (truth or GPS-like noisy position/velocity, km and km/s).
pub struct OrbitKnowledgeSensor {
    spec: OrbitKnowledgeSpec,
    sample_rate_hz: f64,
}

impl OrbitKnowledgeSensor {
    /// Build an orbit-knowledge sensor from its spec
    /// (`crate::mission::attitude::OrbitKnowledgeSpec`) and a sample rate
    /// (the spec itself carries none; the suite builder passes
    /// `1.0 / control_dt_s` so it samples every control tick).
    pub fn new(spec: &OrbitKnowledgeSpec, sample_rate_hz: f64) -> LeibnizResult<Self> {
        spec.validate()?;
        if !sample_rate_hz.is_finite() || sample_rate_hz <= 0.0 {
            return Err(LeibnizError::validation(
                "orbit knowledge sample_rate_hz must be a finite positive number",
            ));
        }
        Ok(Self {
            spec: spec.clone(),
            sample_rate_hz,
        })
    }
}

impl AttitudeSensor for OrbitKnowledgeSensor {
    fn name(&self) -> &str {
        ORBIT_KNOWLEDGE_SENSOR_NAME
    }

    fn kind(&self) -> SensorKind {
        SensorKind::Orbit
    }

    fn sample_rate_hz(&self) -> f64 {
        self.sample_rate_hz
    }

    fn sample(
        &mut self,
        truth: &AttitudeTruth,
        _env: &dyn AocsEnvironment,
        rng: &mut SeededRng,
    ) -> LeibnizResult<Option<Measurement>> {
        let (r_i_km, v_i_km_s) = match &self.spec {
            // Truth passthrough: zero draws.
            OrbitKnowledgeSpec::Truth => (truth.position_i_km, truth.velocity_i_km_s),
            // GPS-like noise: EXACTLY 6 draws, frozen order — 3 position
            // then 3 velocity.
            OrbitKnowledgeSpec::GpsNoise {
                position_sigma_km,
                velocity_sigma_km_s,
            } => {
                let mut r = truth.position_i_km;
                for component in &mut r {
                    *component += rng.gaussian_scaled(*position_sigma_km);
                }
                let mut v = truth.velocity_i_km_s;
                for component in &mut v {
                    *component += rng.gaussian_scaled(*velocity_sigma_km_s);
                }
                (r, v)
            }
        };

        Ok(Some(Measurement {
            t_s: truth.t_s,
            sensor: ORBIT_KNOWLEDGE_SENSOR_NAME.to_string(),
            kind: MeasurementKind::OrbitState { r_i_km, v_i_km_s },
        }))
    }
}

#[cfg(test)]
mod tests {
    use super::{super::NullAocsEnvironment, *};
    use crate::math::numerics::quaternion::QUAT_IDENTITY;

    fn truth() -> AttitudeTruth {
        AttitudeTruth {
            t_s: 42.0,
            q_bi: QUAT_IDENTITY,
            omega_b_rad_s: [0.0; 3],
            wheel_momenta_nms: Vec::new(),
            gimbal_angles_rad: Vec::new(),
            position_i_km: [6800.0, -120.0, 45.0],
            velocity_i_km_s: [0.1, 7.4, -0.2],
        }
    }

    #[test]
    fn truth_variant_passes_through_exactly_with_zero_draws() {
        let mut sensor = OrbitKnowledgeSensor::new(&OrbitKnowledgeSpec::Truth, 1.0).expect("ok");
        assert_eq!(sensor.name(), "orbit_knowledge");

        let truth = truth();
        let mut rng = SeededRng::substream(3, "adcs.sensors.orbit_knowledge");
        let measurement = sensor
            .sample(&truth, &NullAocsEnvironment, &mut rng)
            .expect("sampling should succeed")
            .expect("sample");
        match measurement.kind {
            MeasurementKind::OrbitState { r_i_km, v_i_km_s } => {
                for i in 0..3 {
                    assert_eq!(r_i_km[i].to_bits(), truth.position_i_km[i].to_bits());
                    assert_eq!(v_i_km_s[i].to_bits(), truth.velocity_i_km_s[i].to_bits());
                }
            }
            other => panic!("expected OrbitState, got {other:?}"),
        }

        let mut fresh = SeededRng::substream(3, "adcs.sensors.orbit_knowledge");
        assert_eq!(rng.uniform().to_bits(), fresh.uniform().to_bits());
    }

    #[test]
    fn gps_noise_draw_order_is_position_then_velocity() {
        let spec = OrbitKnowledgeSpec::GpsNoise {
            position_sigma_km: 0.01,
            velocity_sigma_km_s: 1.0e-5,
        };
        let mut sensor = OrbitKnowledgeSensor::new(&spec, 2.0).expect("ok");
        let truth = truth();

        let mut rng = SeededRng::substream(11, "adcs.sensors.orbit_knowledge");
        let mut replay = rng.clone();
        let measurement = sensor
            .sample(&truth, &NullAocsEnvironment, &mut rng)
            .expect("sampling should succeed")
            .expect("sample");

        let mut expected_r = truth.position_i_km;
        for component in &mut expected_r {
            *component += replay.gaussian_scaled(0.01);
        }
        let mut expected_v = truth.velocity_i_km_s;
        for component in &mut expected_v {
            *component += replay.gaussian_scaled(1.0e-5);
        }
        match measurement.kind {
            MeasurementKind::OrbitState { r_i_km, v_i_km_s } => {
                for i in 0..3 {
                    assert_eq!(r_i_km[i].to_bits(), expected_r[i].to_bits(), "r {i}");
                    assert_eq!(v_i_km_s[i].to_bits(), expected_v[i].to_bits(), "v {i}");
                }
            }
            other => panic!("expected OrbitState, got {other:?}"),
        }

        // Exactly 6 gaussians consumed.
        assert_eq!(rng.gaussian().to_bits(), replay.gaussian().to_bits());
        assert_eq!(rng.next_u64(), replay.next_u64());
    }

    #[test]
    fn rejects_non_positive_sample_rate() {
        assert!(OrbitKnowledgeSensor::new(&OrbitKnowledgeSpec::Truth, 0.0).is_err());
        assert!(OrbitKnowledgeSensor::new(&OrbitKnowledgeSpec::Truth, f64::NAN).is_err());
    }
}
