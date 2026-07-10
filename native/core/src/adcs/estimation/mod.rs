//! Attitude estimation layer (M5): truth snapshots, navigation states, and
//! the `AttitudeEstimator` seam consumed by the FSW pipeline, plus the M5
//! MEKF (`mekf`) and TRIAD initializer (`triad`).
//!
//! FROZEN conventions: scalar-first Hamilton quaternion `[qw, qx, qy, qz]`,
//! body-to-inertial (`v_I = C_BI(q) v_B`); rotational SI units (rad, rad/s,
//! N*m*s); translational km, km/s.

pub mod mekf;
pub mod triad;

pub use mekf::{InitialAttitude, Mekf, MekfConfig};
pub use triad::triad_attitude;

use super::sensors::Measurement;
use crate::{
    math::numerics::quaternion::{Quat, quat_normalize},
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Ground-truth attitude sample handed from the truth propagation to the
/// FSW pipeline once per control tick (the frozen truth side of the seam).
///
/// The simulation service decodes this snapshot from the flat rigid-body
/// state plus the reference orbit; FSW components never read raw state
/// offsets (frozen truth/FSW seam).
#[derive(Debug, Clone, PartialEq)]
pub struct AttitudeTruth {
    /// Sample time, seconds.
    pub t_s: f64,
    /// True body-to-inertial quaternion, scalar-first Hamilton.
    pub q_bi: Quat,
    /// True body angular rate, rad/s.
    pub omega_b_rad_s: [f64; 3],
    /// True stored wheel momenta, N*m*s, one per wheel.
    pub wheel_momenta_nms: Vec<f64>,
    /// True CMG gimbal angles, rad, one per gimbal in suite declaration
    /// order (M6; empty without CMGs). Decoded from the flat rigid-body
    /// gimbal block by the simulation service and consumed by the CMG
    /// steering allocator through `AllocationFeedback::gimbal_angles_rad` —
    /// estimators never read it.
    pub gimbal_angles_rad: Vec<f64>,
    /// True inertial position, km.
    pub position_i_km: [f64; 3],
    /// True inertial velocity, km/s.
    pub velocity_i_km_s: [f64; 3],
}

/// Estimated attitude state produced by an [`AttitudeEstimator`].
#[derive(Debug, Clone, PartialEq)]
pub struct NavigationState {
    /// Estimate epoch, seconds.
    pub t_s: f64,
    /// Estimated body-to-inertial quaternion, scalar-first Hamilton.
    pub q_bi: Quat,
    /// Estimated body angular rate, rad/s.
    pub omega_b_rad_s: [f64; 3],
    /// Estimated gyro bias, rad/s; `None` when the estimator carries no
    /// bias state (e.g. `PerfectNav`).
    pub gyro_bias_rad_s: Option<[f64; 3]>,
    /// Row-major 6x6 error-state covariance, ordered attitude error xyz
    /// then gyro-bias error xyz (blocks in rad^2, rad^2/s, rad^2/s^2);
    /// `None` when the estimator carries no covariance (e.g. `PerfectNav`).
    pub covariance: Option<[[f64; 6]; 6]>,
}

/// One estimator measurement-update diagnostic record, drained by the
/// pipeline once per tick via
/// [`AttitudeEstimator::drain_update_records`].
#[derive(Debug, Clone, PartialEq)]
pub struct EstimatorUpdateRecord {
    /// Measurement time, seconds.
    pub t_s: f64,
    /// Name of the sensor whose measurement was fused.
    pub sensor: String,
    /// Innovation (measurement residual) vector, measurement units.
    pub innovation: Vec<f64>,
    /// Innovation-covariance diagonal, measurement units squared.
    pub s_diag: Vec<f64>,
    /// Normalized innovation squared (chi-square statistic).
    pub nis: f64,
    /// Gate outcome: true iff the update was accepted (fused).
    pub accepted: bool,
}

/// Attitude estimator seam (sense -> ESTIMATE -> guide -> control ->
/// allocate). Implementations are owned by the adcs-estimation package.
pub trait AttitudeEstimator: Send {
    /// Stable estimator identifier.
    fn name(&self) -> &'static str;

    /// Reset the estimator to its initial state at `t_s`.
    ///
    /// Rejects non-finite `t_s` with a validation error.
    fn initialize(&mut self, t_s: f64) -> LeibnizResult<()>;

    /// Explicit perfect-navigation debug channel: the [`FswPipeline`]
    /// (`crate::adcs::pipeline`) calls this every tick with the truth
    /// snapshot. Honest estimators (e.g. the M5 MEKF) keep this default
    /// no-op so they never see truth.
    fn ingest_truth(&mut self, _truth: &AttitudeTruth) {}

    /// Propagate the internal state to `t_s`, optionally driven by a gyro
    /// measurement.
    fn propagate_to(&mut self, t_s: f64, gyro: Option<&Measurement>) -> LeibnizResult<()>;

    /// Fuse a measurement into the internal state.
    fn update(&mut self, measurement: &Measurement) -> LeibnizResult<()>;

    /// Current navigation state estimate.
    ///
    /// Returns a validation error if the estimator has never been fed.
    fn navigation_state(&self) -> LeibnizResult<NavigationState>;

    /// Drain the per-update diagnostic records accumulated since the last
    /// drain; called once per control tick by the pipeline. The honest
    /// default is empty — estimators that produce no innovation
    /// diagnostics (e.g. `PerfectNav`) keep it.
    fn drain_update_records(&mut self) -> Vec<EstimatorUpdateRecord> {
        Vec::new()
    }
}

/// Latest truth snapshot stored by [`PerfectNav`]; the quaternion is kept
/// RAW (possibly non-unit) and normalized only on read.
#[derive(Debug, Clone)]
struct PerfectNavSample {
    t_s: f64,
    q_bi: Quat,
    omega_b_rad_s: [f64; 3],
}

/// Perfect-navigation estimator: echoes the ingested truth sample back as
/// the navigation estimate.
///
/// This is an EXPLICIT DEBUG estimator, never a default (plan decision):
/// selecting it must be a deliberate configuration choice, so closed-loop
/// results are never silently produced with perfect knowledge. It consumes
/// the [`AttitudeEstimator::ingest_truth`] channel that honest estimators
/// (e.g. the M5 MEKF) leave as a no-op, and it ignores all measurements.
pub struct PerfectNav {
    /// `None` until `ingest_truth` runs; reset by `initialize`.
    sample: Option<PerfectNavSample>,
}

impl PerfectNav {
    /// New perfect-navigation estimator with no ingested truth.
    #[allow(
        clippy::new_without_default,
        reason = "Construction is intentionally explicit and follows the infallible AttitudeSubsystem constructor contract."
    )]
    pub fn new() -> Self {
        Self { sample: None }
    }
}

impl AttitudeEstimator for PerfectNav {
    fn name(&self) -> &'static str {
        "perfect_nav"
    }

    fn initialize(&mut self, t_s: f64) -> LeibnizResult<()> {
        if !t_s.is_finite() {
            return Err(LeibnizError::validation(format!(
                "perfect_nav initialize: t_s must be finite, got {t_s}"
            )));
        }
        self.sample = None;
        Ok(())
    }

    fn ingest_truth(&mut self, truth: &AttitudeTruth) {
        self.sample = Some(PerfectNavSample {
            t_s: truth.t_s,
            q_bi: truth.q_bi,
            omega_b_rad_s: truth.omega_b_rad_s,
        });
    }

    fn propagate_to(&mut self, t_s: f64, _gyro: Option<&Measurement>) -> LeibnizResult<()> {
        if !t_s.is_finite() {
            return Err(LeibnizError::validation(format!(
                "perfect_nav propagate_to: t_s must be finite, got {t_s}"
            )));
        }
        // Truth is already at the tick time; only the epoch advances.
        if let Some(sample) = &mut self.sample {
            sample.t_s = t_s;
        }
        Ok(())
    }

    fn update(&mut self, _measurement: &Measurement) -> LeibnizResult<()> {
        // Documented no-op: perfect navigation ignores measurements, the
        // estimate is the ingested truth.
        Ok(())
    }

    fn navigation_state(&self) -> LeibnizResult<NavigationState> {
        let sample = self.sample.as_ref().ok_or_else(|| {
            LeibnizError::validation(
                "perfect_nav navigation_state: no truth ingested (call ingest_truth first)",
            )
        })?;
        let q_bi = quat_normalize(sample.q_bi).ok_or_else(|| {
            LeibnizError::validation(format!(
                "perfect_nav navigation_state: degenerate truth quaternion {:?} \
                 (norm at most 1e-15 or non-finite)",
                sample.q_bi
            ))
        })?;
        Ok(NavigationState {
            t_s: sample.t_s,
            q_bi,
            omega_b_rad_s: sample.omega_b_rad_s,
            gyro_bias_rad_s: None,
            covariance: None,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::adcs::sensors::MeasurementKind;

    fn truth_sample(t_s: f64, q_bi: Quat, omega_b_rad_s: [f64; 3]) -> AttitudeTruth {
        AttitudeTruth {
            t_s,
            q_bi,
            omega_b_rad_s,
            wheel_momenta_nms: vec![0.05, -0.02],
            gimbal_angles_rad: Vec::new(),
            position_i_km: [7000.0, 0.0, 0.0],
            velocity_i_km_s: [0.0, 7.5, 0.0],
        }
    }

    fn assert_quat_bits_equal(actual: Quat, expected: Quat) {
        for i in 0..4 {
            assert_eq!(
                actual[i].to_bits(),
                expected[i].to_bits(),
                "quaternion component {i} differs: {} vs {}",
                actual[i],
                expected[i]
            );
        }
    }

    #[test]
    fn perfect_nav_passthrough_is_bit_identical() {
        let mut nav = PerfectNav::new();
        let q_raw: Quat = [2.0, 0.0, 0.0, 0.0];
        let omega = [0.01, -0.02, 0.003];
        nav.ingest_truth(&truth_sample(12.5, q_raw, omega));

        let state = nav.navigation_state().expect("fed estimator must report");
        let expected_q = quat_normalize(q_raw).expect("non-degenerate quaternion");
        assert_quat_bits_equal(state.q_bi, expected_q);
        for (i, expected) in omega.iter().enumerate() {
            assert_eq!(
                state.omega_b_rad_s[i].to_bits(),
                expected.to_bits(),
                "omega component {i} not bit-identical"
            );
        }
        assert_eq!(state.t_s.to_bits(), 12.5f64.to_bits());
    }

    #[test]
    fn perfect_nav_errors_before_ingest() {
        let fresh = PerfectNav::new();
        assert!(matches!(
            fresh.navigation_state(),
            Err(LeibnizError::Validation(_))
        ));

        let mut initialized = PerfectNav::new();
        initialized
            .initialize(0.0)
            .expect("finite t_s must succeed");
        assert!(matches!(
            initialized.navigation_state(),
            Err(LeibnizError::Validation(_))
        ));
    }

    #[test]
    fn perfect_nav_initialize_resets() {
        let mut nav = PerfectNav::new();
        nav.ingest_truth(&truth_sample(1.0, [1.0, 0.0, 0.0, 0.0], [0.0; 3]));
        assert!(nav.navigation_state().is_ok());

        nav.initialize(0.0).expect("finite t_s must succeed");
        assert!(matches!(
            nav.navigation_state(),
            Err(LeibnizError::Validation(_))
        ));
    }

    #[test]
    fn perfect_nav_update_is_ignored() {
        let mut nav = PerfectNav::new();
        let q_raw: Quat = [2.0, 0.0, 0.0, 0.0];
        let omega = [0.01, -0.02, 0.003];
        nav.ingest_truth(&truth_sample(12.5, q_raw, omega));

        let measurement = Measurement {
            t_s: 13.0,
            sensor: "star".to_string(),
            kind: MeasurementKind::StarTrackerQuaternion {
                q_bi: [0.0, 1.0, 0.0, 0.0],
                r_att_rad2: [[0.0; 3]; 3],
            },
        };
        nav.update(&measurement).expect("update is a no-op");

        let state = nav.navigation_state().expect("fed estimator must report");
        let expected_q = quat_normalize(q_raw).expect("non-degenerate quaternion");
        assert_quat_bits_equal(state.q_bi, expected_q);
        for (i, expected) in omega.iter().enumerate() {
            assert_eq!(state.omega_b_rad_s[i].to_bits(), expected.to_bits());
        }
        assert_eq!(state.t_s.to_bits(), 12.5f64.to_bits());
    }

    #[test]
    fn perfect_nav_rejects_degenerate_quaternion() {
        let mut nav = PerfectNav::new();
        nav.ingest_truth(&truth_sample(3.0, [0.0, 0.0, 0.0, 0.0], [0.0; 3]));
        assert!(matches!(
            nav.navigation_state(),
            Err(LeibnizError::Validation(_))
        ));
        assert!(matches!(
            nav.propagate_to(f64::NAN, None),
            Err(LeibnizError::Validation(_))
        ));
    }

    fn require_send<T: Send>(value: T) -> T {
        value
    }

    #[test]
    fn estimator_trait_is_object_safe_and_send() {
        let boxed: Box<dyn AttitudeEstimator> = Box::new(PerfectNav::new());
        let mut boxed = require_send(boxed);

        assert_eq!(boxed.name(), "perfect_nav");
        boxed.initialize(0.0).expect("initialize with finite t_s");
        boxed.ingest_truth(&truth_sample(2.0, [1.0, 0.0, 0.0, 0.0], [0.1, 0.0, 0.0]));

        let gyro = Measurement {
            t_s: 2.5,
            sensor: "gyro".to_string(),
            kind: MeasurementKind::GyroRate {
                omega_b_rad_s: [0.1, 0.0, 0.0],
            },
        };
        boxed
            .propagate_to(2.5, None)
            .expect("propagate without gyro");
        boxed
            .propagate_to(2.5, Some(&gyro))
            .expect("propagate with gyro");
        boxed.update(&gyro).expect("update is a no-op");

        let state = boxed.navigation_state().expect("fed estimator must report");
        assert_eq!(state.t_s.to_bits(), 2.5f64.to_bits());
        assert_quat_bits_equal(state.q_bi, [1.0, 0.0, 0.0, 0.0]);
    }
}
