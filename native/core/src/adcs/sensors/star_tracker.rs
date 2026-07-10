//! Star-tracker sensor model (M5, owned by m5-vector-sensors).
//!
//! FROZEN conventions: scalar-first Hamilton quaternion `[qw, qx, qy, qz]`,
//! body-to-inertial (`v_I = C_BI(q) v_B`), single home
//! `math/numerics/quaternion.rs`; noise drawn ONLY from the per-sensor
//! `SeededRng` substream supplied to `sample`.
//!
//! Draw contract (FROZEN): all dropout checks run FIRST and consume zero
//! draws; a produced sample consumes EXACTLY 3 Gaussian draws (cross,
//! cross, roll — a rotation vector in sensor axes, z = boresight).

use super::{AocsEnvironment, AttitudeSensor, Measurement, MeasurementKind, SensorKind};
use crate::{
    adcs::estimation::AttitudeTruth,
    math::{
        numerics::{
            math::{dot3, is_finite_vec3, norm3, normalize3, scale3},
            quaternion::{
                QUAT_IDENTITY, Quat, quat_conj, quat_from_axis_angle, quat_mul, quat_rotate,
                quat_to_dcm,
            },
        },
        rng::SeededRng,
    },
    mission::attitude::StarTrackerSpec,
    runtime::errors::LeibnizResult,
};

/// Rotation vectors shorter than this are treated as the identity error
/// quaternion (avoids normalizing a degenerate axis).
const MIN_ROTATION_VECTOR_RAD: f64 = 1.0e-15;

/// Sensor-frame boresight axis: the sensor +z axis (roll axis).
const BORESIGHT_S: [f64; 3] = [0.0, 0.0, 1.0];

/// Star tracker emitting `MeasurementKind::StarTrackerQuaternion` with the
/// body-frame attitude-error covariance riding on the measurement (the
/// frozen M5 seam: the MEKF needs no per-sensor covariance registry).
pub struct StarTrackerSensor {
    name: String,
    sample_rate_hz: f64,
    /// Sensor-to-body mounting quaternion (rotates sensor-frame vectors
    /// into the body frame), scalar-first Hamilton.
    q_bs: Quat,
    sigma_cross_rad: f64,
    sigma_roll_rad: f64,
    sun_exclusion_rad: f64,
    earth_exclusion_rad: f64,
    max_rate_rad_s: f64,
    /// Precomputed body-frame measurement covariance
    /// `C_bs * diag(sigma_cross^2, sigma_cross^2, sigma_roll^2) * C_bs^T`
    /// (row-major, rad^2).
    r_att_rad2: [[f64; 3]; 3],
}

impl StarTrackerSensor {
    /// Build a star-tracker sensor from its hardware spec
    /// (`crate::mission::attitude::StarTrackerSpec`).
    pub fn new(spec: &StarTrackerSpec) -> LeibnizResult<Self> {
        spec.validate()?;
        let q_bs = spec.q_bs();
        let sigma_cross_rad = spec.sigma_cross_rad();
        let sigma_roll_rad = spec.sigma_roll_rad();
        let c_bs = quat_to_dcm(q_bs);
        let diag = [
            sigma_cross_rad * sigma_cross_rad,
            sigma_cross_rad * sigma_cross_rad,
            sigma_roll_rad * sigma_roll_rad,
        ];
        // R = C_bs * diag * C_bs^T, expanded so no transpose copy is needed:
        // R[i][j] = sum_k C_bs[i][k] * diag[k] * C_bs[j][k].
        let mut r_att_rad2 = [[0.0; 3]; 3];
        for i in 0..3 {
            for j in 0..3 {
                let mut sum = 0.0;
                for (k, d) in diag.iter().enumerate() {
                    sum += c_bs[i][k] * d * c_bs[j][k];
                }
                r_att_rad2[i][j] = sum;
            }
        }
        Ok(Self {
            name: spec.name().to_string(),
            sample_rate_hz: spec.sample_rate_hz(),
            q_bs,
            sigma_cross_rad,
            sigma_roll_rad,
            sun_exclusion_rad: spec.sun_exclusion_rad(),
            earth_exclusion_rad: spec.earth_exclusion_rad(),
            max_rate_rad_s: spec.max_rate_rad_s(),
            r_att_rad2,
        })
    }
}

/// Angle between two unit vectors, radians, clamped for `acos` safety.
fn unit_angle_rad(a: [f64; 3], b: [f64; 3]) -> f64 {
    dot3(a, b).clamp(-1.0, 1.0).acos()
}

impl AttitudeSensor for StarTrackerSensor {
    fn name(&self) -> &str {
        &self.name
    }

    fn kind(&self) -> SensorKind {
        SensorKind::StarTracker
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
        // (a) Rate limit: tracking loses lock above the max slew rate.
        if norm3(truth.omega_b_rad_s) > self.max_rate_rad_s {
            return Ok(None);
        }

        // True sensor-to-inertial attitude and inertial boresight (sensor
        // +z axis), shared by the sun and earth exclusion checks.
        let q_true_si = quat_mul(truth.q_bi, self.q_bs);
        let boresight_i = quat_rotate(q_true_si, BORESIGHT_S);

        // (b) Sun exclusion (only with a configured sun model).
        if self.sun_exclusion_rad > 0.0
            && let Some(sun_i) = env.sun_direction_i(truth.t_s)
            && unit_angle_rad(boresight_i, sun_i) < self.sun_exclusion_rad
        {
            return Ok(None);
        }

        // (c) Earth exclusion: central body at the inertial origin
        // (attitude-only convention), so the earth direction is -r/|r|.
        if self.earth_exclusion_rad > 0.0
            && let Some(earth_i) = normalize3(scale3(truth.position_i_km, -1.0))
            && unit_angle_rad(boresight_i, earth_i) < self.earth_exclusion_rad
        {
            return Ok(None);
        }

        // (d) Non-finite truth quaternion or position.
        if truth.q_bi.iter().any(|c| !c.is_finite()) || !is_finite_vec3(truth.position_i_km) {
            return Ok(None);
        }

        // EXACTLY 3 Gaussian draws: rotation vector in SENSOR axes
        // (z = boresight = roll axis), frozen order cross, cross, roll.
        let v = [
            rng.gaussian_scaled(self.sigma_cross_rad),
            rng.gaussian_scaled(self.sigma_cross_rad),
            rng.gaussian_scaled(self.sigma_roll_rad),
        ];
        let angle = norm3(v);
        let dq = if angle < MIN_ROTATION_VECTOR_RAD {
            QUAT_IDENTITY
        } else {
            let Some(axis) = normalize3(v) else {
                return Ok(None);
            };
            let Ok(delta) = quat_from_axis_angle(axis, angle) else {
                return Ok(None);
            };
            delta
        };

        // Apply the noise in the sensor frame, then map back to the body
        // frame. Truth q_bi is used as-is (the service normalizes on
        // decode).
        let q_meas_si = quat_mul(q_true_si, dq);
        let q_meas_bi = quat_mul(q_meas_si, quat_conj(self.q_bs));

        Ok(Some(Measurement {
            t_s: truth.t_s,
            sensor: self.name.clone(),
            kind: MeasurementKind::StarTrackerQuaternion {
                q_bi: q_meas_bi,
                r_att_rad2: self.r_att_rad2,
            },
        }))
    }
}

#[cfg(test)]
mod tests {
    use super::{super::NullAocsEnvironment, *};

    fn truth_at(q_bi: Quat, omega_b_rad_s: [f64; 3]) -> AttitudeTruth {
        AttitudeTruth {
            t_s: 12.5,
            q_bi,
            omega_b_rad_s,
            wheel_momenta_nms: Vec::new(),
            gimbal_angles_rad: Vec::new(),
            position_i_km: [7000.0, 0.0, 0.0],
            velocity_i_km_s: [0.0, 7.5, 0.0],
        }
    }

    fn spec_with_sigmas(sigma_cross_rad: f64, sigma_roll_rad: f64) -> StarTrackerSpec {
        StarTrackerSpec::new(
            "st",
            5.0,
            QUAT_IDENTITY,
            sigma_cross_rad,
            sigma_roll_rad,
            0.0,
            0.0,
            1.0,
        )
        .expect("spec")
    }

    #[test]
    fn produced_sample_consumes_exactly_three_gaussians_in_frozen_order() {
        let sigma_cross = 2.0e-4;
        let sigma_roll = 8.0e-4;
        let mut sensor =
            StarTrackerSensor::new(&spec_with_sigmas(sigma_cross, sigma_roll)).expect("sensor");
        let q_true = quat_from_axis_angle([0.0, 1.0, 0.0], 0.2).expect("q");
        let truth = truth_at(q_true, [0.0; 3]);

        let mut rng = SeededRng::substream(99, "adcs.sensors.st");
        let mut replay = rng.clone();
        let measurement = sensor
            .sample(&truth, &NullAocsEnvironment, &mut rng)
            .expect("sampling should succeed")
            .expect("sample");

        // Replay the frozen draw order: cross, cross, roll.
        let v = [
            replay.gaussian_scaled(sigma_cross),
            replay.gaussian_scaled(sigma_cross),
            replay.gaussian_scaled(sigma_roll),
        ];
        let dq = quat_from_axis_angle(normalize3(v).expect("axis"), norm3(v)).expect("dq");
        // Replicate the documented frozen formula exactly (identity
        // mounting): q_meas_bi = (q_true * q_bs * dq) * conj(q_bs).
        let expected = quat_mul(
            quat_mul(quat_mul(q_true, QUAT_IDENTITY), dq),
            quat_conj(QUAT_IDENTITY),
        );
        match measurement.kind {
            MeasurementKind::StarTrackerQuaternion { q_bi, .. } => {
                for i in 0..4 {
                    assert_eq!(q_bi[i].to_bits(), expected[i].to_bits(), "component {i}");
                }
            }
            other => panic!("expected StarTrackerQuaternion, got {other:?}"),
        }

        // Exactly 3 gaussians consumed: subsequent draws match the replay
        // stream bit-for-bit (including the cached Box-Muller half).
        assert_eq!(rng.gaussian().to_bits(), replay.gaussian().to_bits());
        assert_eq!(rng.next_u64(), replay.next_u64());
    }

    #[test]
    fn non_finite_truth_drops_out_with_zero_draws() {
        let mut sensor = StarTrackerSensor::new(&spec_with_sigmas(1.0e-4, 4.0e-4)).expect("sensor");
        let mut truth = truth_at([f64::NAN, 0.0, 0.0, 0.0], [0.0; 3]);
        let mut rng = SeededRng::substream(7, "adcs.sensors.st");
        assert!(
            sensor
                .sample(&truth, &NullAocsEnvironment, &mut rng)
                .expect("sampling should succeed")
                .is_none()
        );

        truth = truth_at(QUAT_IDENTITY, [0.0; 3]);
        truth.position_i_km = [f64::INFINITY, 0.0, 0.0];
        assert!(
            sensor
                .sample(&truth, &NullAocsEnvironment, &mut rng)
                .expect("sampling should succeed")
                .is_none()
        );

        let mut fresh = SeededRng::substream(7, "adcs.sensors.st");
        assert_eq!(rng.uniform().to_bits(), fresh.uniform().to_bits());
    }

    #[test]
    fn covariance_is_diagonal_for_identity_mounting() {
        let sensor = StarTrackerSensor::new(&spec_with_sigmas(1.0e-4, 4.0e-4)).expect("sensor");
        let expected = [1.0e-8, 1.0e-8, 1.6e-7];
        for (i, (row, &diag)) in sensor.r_att_rad2.iter().zip(expected.iter()).enumerate() {
            for (j, &value) in row.iter().enumerate() {
                let want = if i == j { diag } else { 0.0 };
                assert!((value - want).abs() < 1.0e-20, "r[{i}][{j}] = {value}");
            }
        }
    }
}
