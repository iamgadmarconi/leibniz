//! Magnetometer sensor model (M5, owned by m5-vector-sensors).
//!
//! FROZEN conventions: magnetic field in tesla; body field measured
//! against the environment's inertial reference field
//! (`AocsEnvironment::b_field_i_t`); noise drawn ONLY from the per-sensor
//! `SeededRng` substream supplied to `sample`.
//!
//! Draw contract (FROZEN): all dropout checks run FIRST and consume zero
//! draws; a produced sample consumes EXACTLY 3 Gaussian draws (one per
//! body axis).
//!
//! Reference-field seam (M5): the FSW reference field `b_ref_i_t` is the
//! SAME environment field vector that generates the truth measurement —
//! truth and FSW share the M5 dipole. A separate (imperfect) FSW field
//! model is a later-milestone seam.

use super::{AocsEnvironment, AttitudeSensor, Measurement, MeasurementKind, SensorKind};
use crate::{
    adcs::estimation::AttitudeTruth,
    math::{
        numerics::{
            math::{add3, is_finite_vec3, mul_mat3_vec3},
            quaternion::quat_rotate_inv,
        },
        rng::SeededRng,
    },
    mission::attitude::MagnetometerSpec,
    runtime::errors::LeibnizResult,
};

const IDENTITY3: [[f64; 3]; 3] = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

/// Magnetometer emitting `MeasurementKind::MagnetometerField` (measured
/// body field plus FSW reference inertial field, both tesla).
pub struct MagnetometerSensor {
    name: String,
    sample_rate_hz: f64,
    sigma_t: f64,
    bias_b_t: [f64; 3],
    /// Combined scale/misalignment mount matrix (identity when the spec
    /// declares none).
    mount: [[f64; 3]; 3],
}

impl MagnetometerSensor {
    /// Build a magnetometer sensor from its hardware spec
    /// (`crate::mission::attitude::MagnetometerSpec`).
    pub fn new(spec: &MagnetometerSpec) -> LeibnizResult<Self> {
        spec.validate()?;
        Ok(Self {
            name: spec.name().to_string(),
            sample_rate_hz: spec.sample_rate_hz(),
            sigma_t: spec.sigma_t(),
            bias_b_t: spec.bias_b_t(),
            mount: spec.misalignment().unwrap_or(IDENTITY3),
        })
    }
}

impl AttitudeSensor for MagnetometerSensor {
    fn name(&self) -> &str {
        &self.name
    }

    fn kind(&self) -> SensorKind {
        SensorKind::Magnetometer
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
        // No field model configured is a physical dropout (request validation
        // should have prevented this pairing). A configured field evaluation
        // failure remains an error.
        let Some(b_i) = env.b_field_i_t(truth.t_s, truth.position_i_km)? else {
            return Ok(None);
        };

        // Non-finite truth quaternion or position.
        if truth.q_bi.iter().any(|c| !c.is_finite()) || !is_finite_vec3(truth.position_i_km) {
            return Ok(None);
        }

        // EXACTLY 3 Gaussian draws, one per body axis.
        let noise = [
            rng.gaussian_scaled(self.sigma_t),
            rng.gaussian_scaled(self.sigma_t),
            rng.gaussian_scaled(self.sigma_t),
        ];

        // Measured body field: mount * C_BI^T(q) b_I + bias + noise.
        let b_b = add3(
            add3(
                mul_mat3_vec3(self.mount, quat_rotate_inv(truth.q_bi, b_i)),
                self.bias_b_t,
            ),
            noise,
        );

        Ok(Some(Measurement {
            t_s: truth.t_s,
            sensor: self.name.clone(),
            kind: MeasurementKind::MagnetometerField {
                b_b_t: b_b,
                // Truth and FSW share the M5 dipole field (documented seam).
                b_ref_i_t: b_i,
                sigma_t: self.sigma_t,
            },
        }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct FieldEnv {
        b_field_i_t: Option<[f64; 3]>,
    }

    impl AocsEnvironment for FieldEnv {
        fn sun_direction_i(&self, _t_s: f64) -> Option<[f64; 3]> {
            None
        }

        fn shadow_factor(&self, _t_s: f64, _r_i_km: [f64; 3]) -> LeibnizResult<f64> {
            Ok(1.0)
        }

        fn b_field_i_t(&self, _t_s: f64, _r_i_km: [f64; 3]) -> LeibnizResult<Option<[f64; 3]>> {
            Ok(self.b_field_i_t)
        }
    }

    fn truth() -> AttitudeTruth {
        AttitudeTruth {
            t_s: 3.0,
            q_bi: crate::math::numerics::quaternion::quat_from_axis_angle([0.0, 0.0, 1.0], 0.4)
                .expect("q"),
            omega_b_rad_s: [0.0; 3],
            wheel_momenta_nms: Vec::new(),
            gimbal_angles_rad: Vec::new(),
            position_i_km: [7000.0, 0.0, 0.0],
            velocity_i_km_s: [0.0, 7.5, 0.0],
        }
    }

    #[test]
    fn produced_sample_consumes_exactly_three_gaussians() {
        let field: [f64; 3] = [2.0e-5, -1.0e-5, 4.0e-5];
        let bias: [f64; 3] = [1.0e-7, 0.0, -2.0e-7];
        let spec = MagnetometerSpec::new("mag", 2.0, 5.0e-8, bias, None).expect("spec");
        let mut sensor = MagnetometerSensor::new(&spec).expect("sensor");
        let env = FieldEnv {
            b_field_i_t: Some(field),
        };

        let truth = truth();
        let mut rng = SeededRng::substream(31, "adcs.sensors.mag");
        let mut replay = rng.clone();
        let measurement = sensor
            .sample(&truth, &env, &mut rng)
            .expect("sampling should succeed")
            .expect("sample");

        let noise = [
            replay.gaussian_scaled(5.0e-8),
            replay.gaussian_scaled(5.0e-8),
            replay.gaussian_scaled(5.0e-8),
        ];
        let expected = add3(
            add3(
                mul_mat3_vec3(IDENTITY3, quat_rotate_inv(truth.q_bi, field)),
                bias,
            ),
            noise,
        );
        match measurement.kind {
            MeasurementKind::MagnetometerField {
                b_b_t,
                b_ref_i_t,
                sigma_t,
            } => {
                for i in 0..3 {
                    assert_eq!(b_b_t[i].to_bits(), expected[i].to_bits(), "axis {i}");
                    assert_eq!(b_ref_i_t[i].to_bits(), field[i].to_bits());
                }
                assert_eq!(sigma_t.to_bits(), 5.0e-8f64.to_bits());
            }
            other => panic!("expected MagnetometerField, got {other:?}"),
        }

        // Stream fully replayed: exactly 3 gaussians consumed.
        assert_eq!(rng.gaussian().to_bits(), replay.gaussian().to_bits());
        assert_eq!(rng.next_u64(), replay.next_u64());
    }

    #[test]
    fn non_finite_truth_drops_out_with_zero_draws() {
        let spec = MagnetometerSpec::new("mag", 2.0, 5.0e-8, [0.0; 3], None).expect("spec");
        let mut sensor = MagnetometerSensor::new(&spec).expect("sensor");
        let env = FieldEnv {
            b_field_i_t: Some([2.0e-5, -1.0e-5, 4.0e-5]),
        };

        let mut truth = truth();
        truth.q_bi = [f64::NAN, 0.0, 0.0, 0.0];
        let mut rng = SeededRng::substream(8, "adcs.sensors.mag");
        assert!(
            sensor
                .sample(&truth, &env, &mut rng)
                .expect("sampling should succeed")
                .is_none()
        );

        let mut fresh = SeededRng::substream(8, "adcs.sensors.mag");
        assert_eq!(rng.uniform().to_bits(), fresh.uniform().to_bits());
    }

    #[test]
    fn configured_field_failure_propagates_instead_of_becoming_a_dropout() {
        let spec = MagnetometerSpec::new("mag", 2.0, 5.0e-8, [0.0; 3], None).expect("spec");
        let mut sensor = MagnetometerSensor::new(&spec).expect("sensor");
        let environment = crate::adcs::sensors::build_aocs_environment(
            &crate::adcs::sensors::AocsEnvironmentSpec {
                magnetic_field: Some(crate::environment::magnetics::MagneticFieldConfig::Dipole {
                    epoch_decimal_year: 2025.0,
                    gmst0_rad: 0.0,
                }),
                ..Default::default()
            },
        )
        .expect("environment builds");
        let mut invalid_truth = truth();
        invalid_truth.position_i_km = [f64::NAN, 0.0, 0.0];
        let mut rng = SeededRng::substream(9, "adcs.sensors.mag");

        let error = sensor
            .sample(&invalid_truth, environment.as_ref(), &mut rng)
            .expect_err("invalid field geometry must remain an error");
        assert!(error.to_string().contains("magnetic-field"), "{error}");
    }
}
