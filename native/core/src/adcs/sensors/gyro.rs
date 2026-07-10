//! Rate-gyro sensor model (M5, owned by m5-gyro).
//!
//! The gyro is the only sensor that drives MEKF propagation
//! (`MeasurementKind::GyroRate`, `drives_propagation` true) and the only
//! one sampled at interior sub-tick times by the pipeline.
//!
//! FROZEN conventions: rotational SI units (rad/s); noise drawn ONLY from
//! the per-sensor `SeededRng` substream supplied to `sample`.
//!
//! # Discrete noise model (standard Farrenkopf discretization)
//!
//! With nominal sample interval `dt` (seconds):
//!
//! ```text
//! omega_meas(t_n) = M * omega_true(t_n) + b_n + (sigma_v / sqrt(dt)) N(0,1)
//! b_n             = b_{n-1} + (sigma_u * sqrt(dt)) N(0,1)
//! b_0             = sigma_b0 N(0,1)          (drawn on the first sample)
//! ```
//!
//! where `sigma_v` is the angle-random-walk density (rad/sqrt(s)),
//! `sigma_u` is the rate-random-walk density ((rad/s)/sqrt(s)), and
//! `sigma_b0` is the initial-bias sigma (rad/s). The integrated angle
//! variance grows as `sigma_v^2 * t` (ARW) and the bias variance grows as
//! `sigma_u^2 * t` (RRW).
//!
//! Noise scaling uses the NOMINAL interval `dt_nom = 1 / sample_rate_hz`,
//! never measured time deltas (frozen: the request validation guarantees
//! the cadence grid, and nominal-dt scaling keeps replay independent of
//! float-grid jitter).
//!
//! `M` is read from `GyroSpec::misalignment()` and is interpreted as the
//! FULL combined scale-plus-misalignment matrix applied to the true body
//! rate (identity when `None`) — this is the frozen reading of the M0 spec
//! field; scale factors live on the diagonal, misalignment off-diagonal.

use super::{AocsEnvironment, AttitudeSensor, Measurement, MeasurementKind, SensorKind};
use crate::{
    adcs::estimation::AttitudeTruth,
    math::{
        numerics::math::{add3, is_finite_vec3, mul_mat3_vec3},
        rng::SeededRng,
    },
    mission::attitude::GyroSpec,
    runtime::errors::LeibnizResult,
};

const IDENTITY3: [[f64; 3]; 3] = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

/// Rate gyro with ARW/RRW noise, random-walk bias, and optional
/// scale/misalignment, implementing the frozen `AttitudeSensor` seam.
///
/// FROZEN DRAW ORDER per `sample` call (bit-frozen determinism contract;
/// all draws are `SeededRng::gaussian_scaled` from the supplied stream):
///
/// 1. FIRST sample only: 3 draws — initial bias `b[i] = N(0, sigma_b0)`,
///    `i = 0, 1, 2`; NO rate-random-walk increment on this sample.
/// 2. Every SUBSEQUENT sample: 3 draws — bias walk
///    `b[i] += N(0, sigma_u * sqrt(dt_nom))`, `i = 0, 1, 2`.
/// 3. Every sample (including the first): 3 draws — ARW rate noise
///    `eta[i] = N(0, sigma_v / sqrt(dt_nom))`, `i = 0, 1, 2`.
///
/// Exactly 6 gaussian draws per sample, always — the draws are performed
/// even when the sigma is zero and even when the sample drops out, so the
/// stream position never depends on parameter or truth values.
pub struct GyroSensor {
    /// Sensor instance name (measurement attribution).
    name: String,
    /// Nominal sample rate, Hz.
    sample_rate_hz: f64,
    /// Angle-random-walk density `sigma_v`, rad/sqrt(s).
    sigma_v_rad_per_sqrt_s: f64,
    /// Rate-random-walk density `sigma_u`, (rad/s)/sqrt(s).
    sigma_u_rad_s_per_sqrt_s: f64,
    /// Initial bias sigma `sigma_b0`, rad/s.
    sigma_b0_rad_s: f64,
    /// Combined scale-plus-misalignment matrix `M` applied to the true
    /// body rate; identity when the spec carries `None`.
    mount_matrix: [[f64; 3]; 3],
    /// Nominal sample interval `1 / sample_rate_hz`, seconds (the ONLY
    /// interval used for noise scaling — frozen).
    dt_nom_s: f64,
    /// Current true (simulated) bias state `b`, rad/s.
    bias_rad_s: [f64; 3],
    /// True once the initial bias has been drawn (first `sample` call).
    first_sample_done: bool,
}

impl GyroSensor {
    /// Build a gyro sensor from its hardware spec
    /// (`crate::mission::attitude::GyroSpec`).
    pub fn new(spec: &GyroSpec) -> LeibnizResult<Self> {
        spec.validate()?;
        Ok(Self {
            name: spec.name().to_string(),
            sample_rate_hz: spec.sample_rate_hz(),
            sigma_v_rad_per_sqrt_s: spec.arw_rad_per_sqrt_s(),
            sigma_u_rad_s_per_sqrt_s: spec.rrw_rad_per_s_per_sqrt_s(),
            sigma_b0_rad_s: spec.initial_bias_sigma_rad_s(),
            mount_matrix: spec.misalignment().unwrap_or(IDENTITY3),
            dt_nom_s: 1.0 / spec.sample_rate_hz(),
            bias_rad_s: [0.0; 3],
            first_sample_done: false,
        })
    }
}

impl AttitudeSensor for GyroSensor {
    fn name(&self) -> &str {
        &self.name
    }

    fn kind(&self) -> SensorKind {
        SensorKind::Gyro
    }

    fn sample_rate_hz(&self) -> f64 {
        self.sample_rate_hz
    }

    /// Sample the gyro. The gyro NEVER drops out on its own and ignores
    /// `env`; the only dropout path is non-finite truth (below).
    ///
    /// FROZEN DRAW ORDER — see the type-level docs: (a) first sample only,
    /// 3 initial-bias draws (no RRW increment); (b) subsequent samples,
    /// 3 RRW bias-walk draws; (c) every sample, 3 ARW draws.
    ///
    /// Degenerate guard: if `truth.omega_b_rad_s` is non-finite the draws
    /// are STILL performed in the frozen order (the stream position must
    /// not depend on truth values), then the sample drops out (`None`).
    fn sample(
        &mut self,
        truth: &AttitudeTruth,
        _env: &dyn AocsEnvironment,
        rng: &mut SeededRng,
    ) -> LeibnizResult<Option<Measurement>> {
        // (a)/(b) Bias draws: initial bias on the first sample (no RRW
        // increment), bias random walk on every subsequent sample.
        if self.first_sample_done {
            let sigma_walk = self.sigma_u_rad_s_per_sqrt_s * self.dt_nom_s.sqrt();
            for axis in &mut self.bias_rad_s {
                *axis += rng.gaussian_scaled(sigma_walk);
            }
        } else {
            for axis in &mut self.bias_rad_s {
                *axis = rng.gaussian_scaled(self.sigma_b0_rad_s);
            }
            self.first_sample_done = true;
        }

        // (c) ARW rate noise, every sample including the first.
        let sigma_rate = self.sigma_v_rad_per_sqrt_s / self.dt_nom_s.sqrt();
        let mut eta_rad_s = [0.0; 3];
        for component in &mut eta_rad_s {
            *component = rng.gaussian_scaled(sigma_rate);
        }

        // Degenerate truth drops out AFTER the draws so replay stream
        // position is independent of truth values.
        if !is_finite_vec3(truth.omega_b_rad_s) {
            return Ok(None);
        }

        let omega_meas_rad_s = add3(
            add3(
                mul_mat3_vec3(self.mount_matrix, truth.omega_b_rad_s),
                self.bias_rad_s,
            ),
            eta_rad_s,
        );

        Ok(Some(Measurement {
            t_s: truth.t_s,
            sensor: self.name.clone(),
            kind: MeasurementKind::GyroRate {
                omega_b_rad_s: omega_meas_rad_s,
            },
        }))
    }

    /// Diagnostic TRUTH channel for NEES telemetry: the current simulated
    /// bias `b` (rad/s). The service uses it for 6-dof NEES truth (bias
    /// error = true bias minus estimated bias). Telemetry only — never
    /// consumed by FSW logic.
    fn true_gyro_bias_rad_s(&self) -> Option<[f64; 3]> {
        Some(self.bias_rad_s)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::adcs::sensors::NullAocsEnvironment;

    fn truth_at(t_s: f64, omega_b_rad_s: [f64; 3]) -> AttitudeTruth {
        AttitudeTruth {
            t_s,
            q_bi: [1.0, 0.0, 0.0, 0.0],
            omega_b_rad_s,
            wheel_momenta_nms: Vec::new(),
            gimbal_angles_rad: Vec::new(),
            position_i_km: [7000.0, 0.0, 0.0],
            velocity_i_km_s: [0.0, 7.5, 0.0],
        }
    }

    fn gyro_rate(measurement: &Measurement) -> [f64; 3] {
        let MeasurementKind::GyroRate { omega_b_rad_s } = measurement.kind else {
            panic!("gyro must emit MeasurementKind::GyroRate");
        };
        omega_b_rad_s
    }

    /// Advance a clone of `reference` by `gaussians` gaussian draws and
    /// assert `rng` sits at exactly that stream position (sentinel uniform
    /// compared bitwise). NOTE: consumes one uniform from `rng`.
    fn assert_stream_advanced_by(rng: &mut SeededRng, reference: &SeededRng, gaussians: usize) {
        let mut expected = reference.clone();
        for _ in 0..gaussians {
            expected.gaussian();
        }
        assert_eq!(
            rng.uniform().to_bits(),
            expected.uniform().to_bits(),
            "stream position must correspond to exactly {gaussians} gaussian draws"
        );
    }

    #[test]
    fn misalignment_and_bias_free_gyro_is_exact_plus_noise() {
        let spec = GyroSpec::new("gyro-a", 10.0, 0.0, 0.0, 0.0, None).unwrap();
        let mut sensor = GyroSensor::new(&spec).unwrap();
        let mut rng = SeededRng::substream(31, "gyro-a");
        let omega = [0.011, -0.022, 0.033];

        // First sample: bit-exact truth passthrough, exactly 6 gaussian
        // draws (3 initial bias + 3 ARW).
        let before_first = rng.clone();
        let first = sensor
            .sample(&truth_at(0.0, omega), &NullAocsEnvironment, &mut rng)
            .unwrap()
            .unwrap();
        assert_eq!(first.t_s.to_bits(), 0.0f64.to_bits());
        assert_eq!(first.sensor, "gyro-a");
        let measured_first = gyro_rate(&first);
        for axis in 0..3 {
            assert_eq!(
                measured_first[axis].to_bits(),
                omega[axis].to_bits(),
                "noise-free first sample must equal truth bit-for-bit (axis {axis})"
            );
        }
        assert_stream_advanced_by(&mut rng, &before_first, 6);

        // Second sample: exactly 6 more draws (3 RRW + 3 ARW), still exact.
        let before_second = rng.clone();
        let second = sensor
            .sample(&truth_at(0.1, omega), &NullAocsEnvironment, &mut rng)
            .unwrap()
            .unwrap();
        let measured_second = gyro_rate(&second);
        for axis in 0..3 {
            assert_eq!(
                measured_second[axis].to_bits(),
                omega[axis].to_bits(),
                "noise-free second sample must equal truth bit-for-bit (axis {axis})"
            );
        }
        assert_stream_advanced_by(&mut rng, &before_second, 6);
    }

    #[test]
    fn misalignment_matrix_applied_exactly() {
        let mount = [[1.001, 1e-4, 0.0], [0.0, 0.999, -2e-4], [5e-5, 0.0, 1.0]];
        let spec = GyroSpec::new("gyro-m", 10.0, 0.0, 0.0, 0.0, Some(mount)).unwrap();
        let mut sensor = GyroSensor::new(&spec).unwrap();
        let mut rng = SeededRng::substream(32, "gyro-m");
        let omega = [0.01, -0.02, 0.03];

        let measurement = sensor
            .sample(&truth_at(0.0, omega), &NullAocsEnvironment, &mut rng)
            .unwrap()
            .unwrap();
        let measured = gyro_rate(&measurement);

        // Hand-computed M * omega, same left-to-right accumulation as
        // mul_mat3_vec3.
        for axis in 0..3 {
            let expected =
                mount[axis][0] * omega[0] + mount[axis][1] * omega[1] + mount[axis][2] * omega[2];
            assert_eq!(
                measured[axis].to_bits(),
                expected.to_bits(),
                "zero-noise measurement must equal M*omega bit-for-bit (axis {axis})"
            );
        }
    }

    #[test]
    fn first_sample_draws_initial_bias_then_holds() {
        let sigma_b0 = 1e-3;
        let spec = GyroSpec::new("gyro-b", 10.0, 0.0, 0.0, sigma_b0, None).unwrap();
        let mut sensor = GyroSensor::new(&spec).unwrap();
        let mut rng = SeededRng::substream(33, "gyro-b");
        let replay_source = rng.clone();

        let first = sensor
            .sample(&truth_at(0.0, [0.0; 3]), &NullAocsEnvironment, &mut rng)
            .unwrap()
            .unwrap();
        let second = sensor
            .sample(&truth_at(0.1, [0.0; 3]), &NullAocsEnvironment, &mut rng)
            .unwrap()
            .unwrap();
        let measured_first = gyro_rate(&first);
        let measured_second = gyro_rate(&second);

        // Replay the 3 initial-bias draws from a clone of the substream.
        let mut replay = replay_source;
        let mut expected_bias = [0.0; 3];
        for axis in &mut expected_bias {
            *axis = replay.gaussian_scaled(sigma_b0);
        }

        for axis in 0..3 {
            assert_eq!(
                measured_first[axis].to_bits(),
                expected_bias[axis].to_bits(),
                "first measurement must equal the 3 initial bias draws (axis {axis})"
            );
            assert_eq!(
                measured_second[axis].to_bits(),
                measured_first[axis].to_bits(),
                "bias must hold constant with zero ARW/RRW (axis {axis})"
            );
        }

        let true_bias = sensor.true_gyro_bias_rad_s().unwrap();
        for axis in 0..3 {
            assert_eq!(
                true_bias[axis].to_bits(),
                expected_bias[axis].to_bits(),
                "true_gyro_bias_rad_s must report the walked bias (axis {axis})"
            );
        }
    }

    #[test]
    fn nonfinite_truth_drops_out_but_consumes_draws() {
        let spec = GyroSpec::new("gyro-n", 10.0, 1e-4, 1e-5, 1e-3, None).unwrap();
        let mut sensor = GyroSensor::new(&spec).unwrap();
        let mut rng = SeededRng::substream(34, "gyro-n");

        // First sample with NaN truth: dropout, but the same 6 draws as a
        // valid first sample are consumed.
        let before_first = rng.clone();
        let dropout = sensor.sample(
            &truth_at(0.0, [f64::NAN, 0.0, 0.0]),
            &NullAocsEnvironment,
            &mut rng,
        );
        assert!(
            dropout.expect("sampling should succeed").is_none(),
            "non-finite truth must drop out"
        );
        assert_stream_advanced_by(&mut rng, &before_first, 6);

        // Subsequent valid sample succeeds and consumes 6 more draws (the
        // dropout still counted as the first sample for the draw schedule).
        let before_second = rng.clone();
        let valid = sensor.sample(
            &truth_at(0.1, [0.01, 0.02, 0.03]),
            &NullAocsEnvironment,
            &mut rng,
        );
        assert!(
            valid.expect("sampling should succeed").is_some(),
            "finite truth must produce a measurement"
        );
        assert_stream_advanced_by(&mut rng, &before_second, 6);
    }
}
