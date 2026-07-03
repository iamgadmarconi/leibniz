//! Multiplicative extended Kalman filter (M5, owned by m5-mekf).
//!
//! Lefferts/Markley/Crassidis 6-error-state filter: body-frame attitude
//! error `a` (3) plus gyro-bias error (3), multiplicative quaternion error
//! `q_true = q_ref ⊗ dq` with `dq = [1, a/2]` to first order. Discrete MEKF
//! equations follow Markley & Crassidis, *Fundamentals of Spacecraft
//! Attitude Determination and Control* (error dynamics
//! `da/dt = -ω x a - db - n_v`, `db/dt = n_u`).
//!
//! FROZEN conventions: scalar-first Hamilton quaternion `[qw, qx, qy, qz]`,
//! body-to-inertial (`v_I = C_BI(q) v_B`), single home
//! `math/numerics/quaternion.rs`; rotational SI units (rad, rad/s).
//! `ingest_truth` stays the default no-op — the MEKF must never see truth.
//!
//! `nalgebra` is used for the 6x6 error-state covariance algebra and stays
//! INSIDE this file; the shared [`NavigationState`] carries a plain
//! `[[f64; 6]; 6]`. All other hot math is on plain arrays.

use nalgebra::{Cholesky, SMatrix, SVector};

use super::{AttitudeEstimator, EstimatorUpdateRecord, NavigationState, triad::triad_attitude};
use crate::{
    adcs::sensors::{Measurement, MeasurementKind},
    math::numerics::{
        math::{add3, norm3, normalize3, sub3},
        quaternion::{
            QUAT_IDENTITY, Quat, quat_error, quat_from_axis_angle, quat_mul, quat_norm,
            quat_normalize, quat_rotate_inv, quat_rotation_vector,
        },
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

type Mat3 = SMatrix<f64, 3, 3>;
type Mat6 = SMatrix<f64, 6, 6>;
type Mat3x6 = SMatrix<f64, 3, 6>;
type Vec3N = SVector<f64, 3>;
type Vec6N = SVector<f64, 6>;

/// Rotation-vector norm below which the reference-quaternion propagation
/// increment is the identity.
const MIN_PROPAGATION_ANGLE_RAD: f64 = 1.0e-12;

/// `|omega| * dt` threshold separating the closed-form error-state
/// transition from its small-angle limit.
const MIN_TRANSITION_ANGLE_RAD: f64 = 1.0e-9;

/// Rotation-vector norm below which the multiplicative reset increment is
/// the identity.
const MIN_RESET_ANGLE_RAD: f64 = 1.0e-15;

/// Time slack (s) within which a buffered TRIAD vector observation counts
/// as simultaneous with the current filter epoch.
const TRIAD_EPOCH_TOL_S: f64 = 1.0e-9;

/// Unit-norm tolerance for a configured initial quaternion.
const INITIAL_QUAT_NORM_TOL: f64 = 1.0e-9;

/// Relative singular-value floor used when the innovation covariance is
/// rank-deficient (a vector update with zero measurement noise). Singular
/// values below this fraction of `trace(S)` are the unobservable
/// rotation-about-the-vector direction and are pseudo-inverted to zero.
const SINGULAR_INNOVATION_REL_EPS: f64 = 1.0e-9;

/// MEKF configuration (frozen shape).
///
/// `sigma_v` is the gyro angle-random-walk density (rad/sqrt(s)); `sigma_u`
/// is the gyro rate-random-walk density ((rad/s)/sqrt(s)); `sigma_att0` /
/// `sigma_bias0` seed the initial covariance diagonal; `gate_chi2` is the
/// optional innovation chi-square gate threshold (`None` = no gating).
///
/// The filter noise densities are FSW TUNING knobs, deliberately
/// independent of the truth-side `GyroSpec` (`mission/attitude.rs`): a
/// knowledge-error study runs the filter with sigmas that differ from the
/// simulated hardware on purpose, so no coupling between the two is ever
/// implied.
#[derive(Debug, Clone)]
pub struct MekfConfig {
    /// Gyro angle random walk density, rad/sqrt(s).
    pub sigma_v_rad_per_sqrt_s: f64,
    /// Gyro rate random walk (bias instability) density, (rad/s)/sqrt(s).
    pub sigma_u_rad_per_s_per_sqrt_s: f64,
    /// Initial attitude source.
    pub initial_attitude: InitialAttitude,
    /// Initial per-axis attitude uncertainty, rad (1-sigma).
    pub sigma_att0_rad: f64,
    /// Initial per-axis gyro-bias uncertainty, rad/s (1-sigma).
    pub sigma_bias0_rad_s: f64,
    /// Optional innovation chi-square gate threshold; `None` = no gating.
    pub gate_chi2: Option<f64>,
}

impl MekfConfig {
    /// Structural validation of the MEKF configuration.
    pub fn validate(&self) -> LeibnizResult<()> {
        let sv = self.sigma_v_rad_per_sqrt_s;
        if !sv.is_finite() || sv < 0.0 {
            return Err(LeibnizError::validation(format!(
                "mekf config: sigma_v_rad_per_sqrt_s must be finite and non-negative, got {sv}"
            )));
        }
        let su = self.sigma_u_rad_per_s_per_sqrt_s;
        if !su.is_finite() || su < 0.0 {
            return Err(LeibnizError::validation(format!(
                "mekf config: sigma_u_rad_per_s_per_sqrt_s must be finite and non-negative, \
                 got {su}"
            )));
        }
        let sa = self.sigma_att0_rad;
        if !sa.is_finite() || sa <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "mekf config: sigma_att0_rad must be finite and positive, got {sa}"
            )));
        }
        let sb = self.sigma_bias0_rad_s;
        if !sb.is_finite() || sb < 0.0 {
            return Err(LeibnizError::validation(format!(
                "mekf config: sigma_bias0_rad_s must be finite and non-negative, got {sb}"
            )));
        }
        if let Some(gate) = self.gate_chi2
            && (!gate.is_finite() || gate <= 0.0)
        {
            return Err(LeibnizError::validation(format!(
                "mekf config: gate_chi2 must be finite and positive when set, got {gate}"
            )));
        }
        if let InitialAttitude::Quaternion(q) = &self.initial_attitude {
            let norm = quat_norm(*q);
            if !norm.is_finite() || (norm - 1.0).abs() > INITIAL_QUAT_NORM_TOL {
                return Err(LeibnizError::validation(format!(
                    "mekf config: initial quaternion {q:?} must be unit within \
                     {INITIAL_QUAT_NORM_TOL:e} (norm = {norm})"
                )));
            }
        }
        Ok(())
    }
}

/// Initial attitude source for the MEKF.
#[derive(Debug, Clone)]
pub enum InitialAttitude {
    /// Explicit initial body-to-inertial quaternion, scalar-first Hamilton
    /// `[qw, qx, qy, qz]`.
    Quaternion([f64; 4]),
    /// Initialize from the first pair of simultaneous vector measurements
    /// via TRIAD (`super::triad_attitude`).
    Triad,
}

/// One buffered vector observation awaiting its TRIAD partner (body-frame
/// measured direction plus the matching inertial reference).
#[derive(Debug, Clone, Copy)]
struct TriadObservation {
    t_s: f64,
    v_b: [f64; 3],
    v_i: [f64; 3],
}

/// Multiplicative EKF attitude estimator (Lefferts/Markley 6-error-state).
pub struct Mekf {
    config: MekfConfig,
    /// Reference body-to-inertial quaternion (the filter attitude).
    q_ref: Quat,
    /// Gyro bias estimate, rad/s.
    b_est: [f64; 3],
    /// 6x6 error-state covariance, ordered attitude error xyz then gyro
    /// bias error xyz.
    p: Mat6,
    /// Current filter epoch, s.
    t_s: f64,
    /// Last bias-corrected body rate used for propagation, rad/s.
    omega_hat: [f64; 3],
    /// True once the attitude has been seeded (config quaternion, TRIAD
    /// pair, or a direct star-tracker initialization).
    initialized: bool,
    /// Latest sun-vector observation buffered for TRIAD initialization.
    triad_sun: Option<TriadObservation>,
    /// Latest magnetometer observation buffered for TRIAD initialization.
    triad_mag: Option<TriadObservation>,
    /// Per-update diagnostic records since the last drain.
    records: Vec<EstimatorUpdateRecord>,
}

impl Mekf {
    /// Build an MEKF from a validated configuration.
    pub fn new(config: MekfConfig) -> LeibnizResult<Self> {
        config.validate()?;
        let mut filter = Self {
            config,
            q_ref: QUAT_IDENTITY,
            b_est: [0.0; 3],
            p: Mat6::zeros(),
            t_s: 0.0,
            omega_hat: [0.0; 3],
            initialized: false,
            triad_sun: None,
            triad_mag: None,
            records: Vec::new(),
        };
        filter.reset_at(0.0);
        Ok(filter)
    }

    /// Initial covariance `diag(sigma_att0^2 x3, sigma_bias0^2 x3)`.
    fn initial_covariance(&self) -> Mat6 {
        let sa2 = self.config.sigma_att0_rad * self.config.sigma_att0_rad;
        let sb2 = self.config.sigma_bias0_rad_s * self.config.sigma_bias0_rad_s;
        Mat6::from_diagonal(&Vec6N::from([sa2, sa2, sa2, sb2, sb2, sb2]))
    }

    /// Reset the full filter state to the configured initial condition at
    /// epoch `t_s` (shared by `new` and `initialize`).
    fn reset_at(&mut self, t_s: f64) {
        self.t_s = t_s;
        self.b_est = [0.0; 3];
        self.omega_hat = [0.0; 3];
        self.p = self.initial_covariance();
        self.records.clear();
        self.triad_sun = None;
        self.triad_mag = None;
        match self.config.initial_attitude {
            InitialAttitude::Quaternion(q) => {
                self.q_ref = q;
                self.initialized = true;
            }
            InitialAttitude::Triad => {
                self.q_ref = QUAT_IDENTITY;
                self.initialized = false;
            }
        }
    }

    /// Attempt TRIAD initialization from the buffered sun + magnetometer
    /// pair; a no-op until both observations are simultaneous with the
    /// current epoch (within [`TRIAD_EPOCH_TOL_S`]).
    fn try_triad_init(&mut self) -> LeibnizResult<()> {
        let (Some(sun), Some(mag)) = (self.triad_sun, self.triad_mag) else {
            return Ok(());
        };
        if (sun.t_s - self.t_s).abs() > TRIAD_EPOCH_TOL_S
            || (mag.t_s - self.t_s).abs() > TRIAD_EPOCH_TOL_S
        {
            return Ok(());
        }
        // Sun anchor (v1), magnetometer second (v2); triad_attitude
        // normalizes all four observations itself.
        self.q_ref = triad_attitude(sun.v_b, mag.v_b, sun.v_i, mag.v_i)?;
        self.initialized = true;
        self.triad_sun = None;
        self.triad_mag = None;
        // Fresh attitude knowledge: restart from the configured prior.
        self.p = self.initial_covariance();
        Ok(())
    }

    /// Common 3-vector Kalman measurement update: residual `y`, observation
    /// matrix `H = [h_left, 0]`, measurement covariance `r`.
    ///
    /// Computes the innovation covariance and NIS, records the update,
    /// applies the optional chi-square gate, and on acceptance performs the
    /// Joseph-form covariance update plus the multiplicative attitude reset
    /// and additive bias correction.
    fn kalman_update(
        &mut self,
        measurement: &Measurement,
        y: [f64; 3],
        h_left: Mat3,
        r: Mat3,
    ) -> LeibnizResult<()> {
        let mut h = Mat3x6::zeros();
        h.fixed_view_mut::<3, 3>(0, 0).copy_from(&h_left);

        let s = h * self.p * h.transpose() + r;
        let yv = Vec3N::from(y);
        // The innovation covariance S is SPD whenever the measurement noise R
        // is positive definite (a star tracker, or any vector sensor with
        // sigma > 0). A vector update with zero measurement noise makes the
        // observation matrix H = [skew(v_pred), 0] rank-2 and R = 0, so S is
        // exactly singular: a single direction observation never constrains
        // rotation about itself. Cholesky then fails; fall back to the
        // Moore-Penrose pseudo-inverse of S, which applies the correction in
        // the observable 2-D subspace and leaves the unobservable direction
        // at its prior. The SPD fast path stays bit-for-bit unchanged.
        let (nis, s_inv) = match Cholesky::new(s) {
            Some(chol) => (yv.dot(&chol.solve(&yv)), chol.inverse()),
            None => {
                let scale = s[(0, 0)] + s[(1, 1)] + s[(2, 2)];
                let s_inv = s
                    .pseudo_inverse(SINGULAR_INNOVATION_REL_EPS * scale)
                    .map_err(|reason| {
                        LeibnizError::validation(format!(
                            "mekf update: innovation covariance pseudo-inverse failed \
                             for sensor '{}': {reason}",
                            measurement.sensor
                        ))
                    })?;
                (yv.dot(&(s_inv * yv)), s_inv)
            }
        };
        let accepted = match self.config.gate_chi2 {
            Some(gate) => nis <= gate,
            None => true,
        };
        self.records.push(EstimatorUpdateRecord {
            t_s: measurement.t_s,
            sensor: measurement.sensor.clone(),
            innovation: y.to_vec(),
            s_diag: vec![s[(0, 0)], s[(1, 1)], s[(2, 2)]],
            nis,
            accepted,
        });
        if !accepted {
            // Chi-square gated: q_ref, b_est, and P stay untouched.
            return Ok(());
        }

        let k = self.p * h.transpose() * s_inv; // 6x3 gain
        // Joseph form keeps P symmetric positive definite for any gain.
        let i_kh = Mat6::identity() - k * h;
        self.p = i_kh * self.p * i_kh.transpose() + k * r * k.transpose();
        symmetrize(&mut self.p);

        let dx = k * yv;
        // Multiplicative reset: fold the attitude correction into q_ref.
        let da = [dx[0], dx[1], dx[2]];
        let angle = norm3(da);
        if angle >= MIN_RESET_ANGLE_RAD {
            let dqr = quat_from_axis_angle(da, angle)?;
            self.q_ref = quat_normalize(quat_mul(self.q_ref, dqr)).ok_or_else(|| {
                LeibnizError::validation(
                    "mekf update: reset produced a degenerate reference quaternion",
                )
            })?;
        }
        self.b_est = add3(self.b_est, [dx[3], dx[4], dx[5]]);
        Ok(())
    }
}

/// Symmetrize in place: `P = (P + P^T) / 2`.
fn symmetrize(p: &mut Mat6) {
    let pt = p.transpose();
    *p = (*p + pt) * 0.5;
}

/// Cross-product (skew-symmetric) matrix `[v x]`.
fn skew3(v: [f64; 3]) -> Mat3 {
    Mat3::new(0.0, -v[2], v[1], v[2], 0.0, -v[0], -v[1], v[0], 0.0)
}

/// 3x3 nalgebra matrix from a row-major plain array.
fn mat3_from_rows(m: &[[f64; 3]; 3]) -> Mat3 {
    Mat3::new(
        m[0][0], m[0][1], m[0][2], m[1][0], m[1][1], m[1][2], m[2][0], m[2][1], m[2][2],
    )
}

impl AttitudeEstimator for Mekf {
    fn name(&self) -> &'static str {
        "mekf"
    }

    // `ingest_truth` deliberately NOT overridden: the default no-op is the
    // honesty contract — the MEKF must never see truth.

    fn initialize(&mut self, t_s: f64) -> LeibnizResult<()> {
        if !t_s.is_finite() {
            return Err(LeibnizError::validation(format!(
                "mekf initialize: t_s must be finite, got {t_s}"
            )));
        }
        self.reset_at(t_s);
        Ok(())
    }

    fn propagate_to(&mut self, t_s: f64, gyro: Option<&Measurement>) -> LeibnizResult<()> {
        if !t_s.is_finite() {
            return Err(LeibnizError::validation(format!(
                "mekf propagate_to: t_s must be finite, got {t_s}"
            )));
        }
        if t_s < self.t_s {
            return Err(LeibnizError::validation(format!(
                "mekf propagate_to: t_s {t_s} precedes the current epoch {}",
                self.t_s
            )));
        }
        // A gyro measurement refreshes the bias-corrected rate; otherwise
        // the last rate is reused (initially zero).
        if let Some(measurement) = gyro
            && let MeasurementKind::GyroRate { omega_b_rad_s } = &measurement.kind
        {
            self.omega_hat = sub3(*omega_b_rad_s, self.b_est);
        }
        let dt = t_s - self.t_s;
        if dt == 0.0 {
            self.t_s = t_s;
            return Ok(());
        }

        // Reference quaternion: exact axis-angle increment of the constant
        // bias-corrected rate over dt.
        let w = self.omega_hat;
        let n = norm3(w);
        let angle = n * dt;
        if angle >= MIN_PROPAGATION_ANGLE_RAD {
            // The angle guard makes the axis normalization infallible.
            let dq = quat_from_axis_angle(w, angle)?;
            self.q_ref = quat_normalize(quat_mul(self.q_ref, dq)).ok_or_else(|| {
                LeibnizError::validation(
                    "mekf propagate_to: propagation produced a degenerate reference quaternion",
                )
            })?;
        }

        // Discrete error-state transition for da/dt = -w x a - db - n_v,
        // db/dt = n_u (Markley & Crassidis closed form).
        let eye = Mat3::identity();
        let wx = skew3(w);
        let (phi11, phi12) = if angle >= MIN_TRANSITION_ANGLE_RAD {
            let (sin_a, cos_a) = angle.sin_cos();
            let n2 = n * n;
            let n3 = n2 * n;
            let wx2 = wx * wx;
            let phi11 = eye - wx * (sin_a / n) + wx2 * ((1.0 - cos_a) / n2);
            let phi12 = -eye * dt + wx * ((1.0 - cos_a) / n2) - wx2 * ((angle - sin_a) / n3);
            (phi11, phi12)
        } else {
            (eye - wx * dt, -eye * dt)
        };
        let mut phi = Mat6::identity();
        phi.fixed_view_mut::<3, 3>(0, 0).copy_from(&phi11);
        phi.fixed_view_mut::<3, 3>(0, 3).copy_from(&phi12);

        // Discrete process noise (Farrenkopf): sv drives the attitude
        // random walk, su the bias random walk plus its integrated effect
        // on attitude and the negative attitude/bias cross-covariance.
        let sv2 = self.config.sigma_v_rad_per_sqrt_s * self.config.sigma_v_rad_per_sqrt_s;
        let su2 =
            self.config.sigma_u_rad_per_s_per_sqrt_s * self.config.sigma_u_rad_per_s_per_sqrt_s;
        let q11 = sv2 * dt + su2 * dt * dt * dt / 3.0;
        let q12 = -(su2 * dt * dt / 2.0);
        let q22 = su2 * dt;
        let mut q = Mat6::zeros();
        for i in 0..3 {
            q[(i, i)] = q11;
            q[(i, i + 3)] = q12;
            q[(i + 3, i)] = q12;
            q[(i + 3, i + 3)] = q22;
        }

        self.p = phi * self.p * phi.transpose() + q;
        symmetrize(&mut self.p);
        self.t_s = t_s;
        Ok(())
    }

    fn update(&mut self, measurement: &Measurement) -> LeibnizResult<()> {
        // Exhaustive dispatch, NO wildcard arm: a new measurement kind must
        // decide its routing here at compile time.
        match &measurement.kind {
            // Documented no-op: the gyro drives propagate_to, never the
            // measurement-update path.
            MeasurementKind::GyroRate { .. } => Ok(()),
            // Documented no-op: the attitude filter carries no orbit state.
            MeasurementKind::OrbitState { .. } => Ok(()),
            MeasurementKind::StarTrackerQuaternion { q_bi, r_att_rad2 } => {
                if !self.initialized {
                    // Direct initialization from the measured quaternion.
                    self.q_ref = quat_normalize(*q_bi).ok_or_else(|| {
                        LeibnizError::validation(format!(
                            "mekf update: degenerate star-tracker quaternion from sensor '{}'",
                            measurement.sensor
                        ))
                    })?;
                    self.initialized = true;
                    self.triad_sun = None;
                    self.triad_mag = None;
                    // Fresh attitude knowledge: restart from the configured
                    // prior so any covariance inflated by gyro-only pre-init
                    // propagation is discarded (mirrors try_triad_init; a
                    // star fix invalidates the coasting prior just as a TRIAD
                    // fix does).
                    self.p = self.initial_covariance();
                    self.records.push(EstimatorUpdateRecord {
                        t_s: measurement.t_s,
                        sensor: measurement.sensor.clone(),
                        innovation: vec![0.0; 3],
                        s_diag: vec![r_att_rad2[0][0], r_att_rad2[1][1], r_att_rad2[2][2]],
                        nis: 0.0,
                        accepted: true,
                    });
                    return Ok(());
                }
                // Residual: rotation vector of the reference-to-measured
                // error quaternion, y ~ a + v with H = [I3, 0].
                let y = quat_rotation_vector(quat_error(self.q_ref, *q_bi));
                self.kalman_update(measurement, y, Mat3::identity(), mat3_from_rows(r_att_rad2))
            }
            MeasurementKind::MagnetometerField {
                b_b_t,
                b_ref_i_t,
                sigma_t,
            } => {
                if !self.initialized {
                    if (measurement.t_s - self.t_s).abs() <= TRIAD_EPOCH_TOL_S {
                        self.triad_mag = Some(TriadObservation {
                            t_s: measurement.t_s,
                            v_b: *b_b_t,
                            v_i: *b_ref_i_t,
                        });
                    }
                    return self.try_triad_init();
                }
                // Linearization z = b_pred + b_pred x a: H = [[b_pred x], 0].
                let b_pred = quat_rotate_inv(self.q_ref, *b_ref_i_t);
                let y = sub3(*b_b_t, b_pred);
                let r = Mat3::identity() * (sigma_t * sigma_t);
                self.kalman_update(measurement, y, skew3(b_pred), r)
            }
            MeasurementKind::SunVector {
                s_b,
                s_ref_i,
                sigma_rad,
            } => {
                if !self.initialized {
                    if (measurement.t_s - self.t_s).abs() <= TRIAD_EPOCH_TOL_S {
                        self.triad_sun = Some(TriadObservation {
                            t_s: measurement.t_s,
                            v_b: *s_b,
                            v_i: *s_ref_i,
                        });
                    }
                    return self.try_triad_init();
                }
                let s_ref = normalize3(*s_ref_i).ok_or_else(|| {
                    LeibnizError::validation(format!(
                        "mekf update: degenerate sun reference direction from sensor '{}'",
                        measurement.sensor
                    ))
                })?;
                // Linearization z = s_pred + s_pred x a: H = [[s_pred x], 0].
                let s_pred = quat_rotate_inv(self.q_ref, s_ref);
                let y = sub3(*s_b, s_pred);
                let r = Mat3::identity() * (sigma_rad * sigma_rad);
                self.kalman_update(measurement, y, skew3(s_pred), r)
            }
        }
    }

    fn navigation_state(&self) -> LeibnizResult<NavigationState> {
        if !self.initialized {
            return Err(LeibnizError::validation(
                "mekf navigation_state: attitude not initialized — TRIAD is awaiting a \
                 simultaneous sun + magnetometer vector pair (or a star-tracker quaternion)",
            ));
        }
        let mut covariance = [[0.0_f64; 6]; 6];
        for (r, row) in covariance.iter_mut().enumerate() {
            for (c, entry) in row.iter_mut().enumerate() {
                *entry = self.p[(r, c)];
            }
        }
        Ok(NavigationState {
            t_s: self.t_s,
            q_bi: self.q_ref,
            omega_b_rad_s: self.omega_hat,
            gyro_bias_rad_s: Some(self.b_est),
            covariance: Some(covariance),
        })
    }

    fn drain_update_records(&mut self) -> Vec<EstimatorUpdateRecord> {
        std::mem::take(&mut self.records)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::{
        numerics::quaternion::{quat_angle, quat_rotate},
        rng::SeededRng,
    };

    // -----------------------------------------------------------------------
    // Test helpers
    // -----------------------------------------------------------------------

    fn base_config(initial_attitude: InitialAttitude, gate_chi2: Option<f64>) -> MekfConfig {
        MekfConfig {
            sigma_v_rad_per_sqrt_s: 1.0e-4,
            sigma_u_rad_per_s_per_sqrt_s: 1.0e-6,
            initial_attitude,
            sigma_att0_rad: 1.0e-2,
            sigma_bias0_rad_s: 1.0e-4,
            gate_chi2,
        }
    }

    fn gyro_measurement(t_s: f64, omega_b_rad_s: [f64; 3]) -> Measurement {
        Measurement {
            t_s,
            sensor: "gyro".to_string(),
            kind: MeasurementKind::GyroRate { omega_b_rad_s },
        }
    }

    fn star_measurement(t_s: f64, q_bi: Quat) -> Measurement {
        let mut r_att_rad2 = [[0.0; 3]; 3];
        for (i, row) in r_att_rad2.iter_mut().enumerate() {
            row[i] = 1.0e-8;
        }
        Measurement {
            t_s,
            sensor: "star".to_string(),
            kind: MeasurementKind::StarTrackerQuaternion { q_bi, r_att_rad2 },
        }
    }

    /// Quaternion of a rotation vector (identity for tiny norms).
    fn rotvec_quat(v: [f64; 3]) -> Quat {
        let angle = norm3(v);
        if angle < 1.0e-15 {
            QUAT_IDENTITY
        } else {
            quat_from_axis_angle(v, angle).expect("non-zero rotation vector")
        }
    }

    fn covariance_of(mekf: &Mekf) -> [[f64; 6]; 6] {
        mekf.navigation_state()
            .expect("initialized filter reports")
            .covariance
            .expect("mekf carries covariance")
    }

    /// Bit-exact snapshot of the full filter state (q_ref, b_est, P).
    fn state_bits(mekf: &Mekf) -> Vec<u64> {
        let mut bits = Vec::new();
        bits.extend(mekf.q_ref.iter().map(|v| v.to_bits()));
        bits.extend(mekf.b_est.iter().map(|v| v.to_bits()));
        for r in 0..6 {
            for c in 0..6 {
                bits.push(mekf.p[(r, c)].to_bits());
            }
        }
        bits
    }

    // -----------------------------------------------------------------------
    // Config validation
    // -----------------------------------------------------------------------

    #[test]
    fn config_validation_rejects_bad_inputs() {
        let ok = base_config(InitialAttitude::Quaternion(QUAT_IDENTITY), Some(16.266));
        assert!(ok.validate().is_ok());

        let mut bad = ok.clone();
        bad.sigma_v_rad_per_sqrt_s = -1.0;
        assert!(matches!(bad.validate(), Err(LeibnizError::Validation(_))));

        let mut bad = ok.clone();
        bad.sigma_u_rad_per_s_per_sqrt_s = f64::NAN;
        assert!(matches!(bad.validate(), Err(LeibnizError::Validation(_))));

        let mut bad = ok.clone();
        bad.sigma_att0_rad = 0.0;
        assert!(matches!(bad.validate(), Err(LeibnizError::Validation(_))));

        let mut bad = ok.clone();
        bad.sigma_bias0_rad_s = -1.0e-9;
        assert!(matches!(bad.validate(), Err(LeibnizError::Validation(_))));

        let mut bad = ok.clone();
        bad.gate_chi2 = Some(0.0);
        assert!(matches!(bad.validate(), Err(LeibnizError::Validation(_))));

        let mut bad = ok.clone();
        bad.initial_attitude = InitialAttitude::Quaternion([1.0, 1.0e-4, 0.0, 0.0]);
        assert!(matches!(bad.validate(), Err(LeibnizError::Validation(_))));

        assert!(matches!(
            Mekf::new(MekfConfig {
                sigma_att0_rad: f64::INFINITY,
                ..ok.clone()
            }),
            Err(LeibnizError::Validation(_))
        ));

        let mut mekf = Mekf::new(ok).expect("valid config builds");
        assert!(matches!(
            mekf.initialize(f64::NAN),
            Err(LeibnizError::Validation(_))
        ));
        mekf.initialize(0.0).expect("finite t_s initializes");
        assert!(matches!(
            mekf.propagate_to(f64::INFINITY, None),
            Err(LeibnizError::Validation(_))
        ));
        assert!(matches!(
            mekf.propagate_to(-1.0, None),
            Err(LeibnizError::Validation(_))
        ));
    }

    // -----------------------------------------------------------------------
    // 1) Static covariance recursion vs independent scalar replay
    // -----------------------------------------------------------------------

    #[test]
    fn static_covariance_recursion_matches_scalar_replay() {
        let mut mekf = Mekf::new(base_config(
            InitialAttitude::Quaternion(QUAT_IDENTITY),
            None,
        ))
        .expect("valid config");
        mekf.initialize(0.0).expect("initialize");

        let sv = 1.0e-4_f64;
        let su = 1.0e-6_f64;
        // Independent per-axis scalar 2x2 replay of the same discrete
        // recursion: at zero rate the axes decouple exactly and
        // Phi = [[1, -dt], [0, 1]] per (attitude, bias) axis pair.
        let mut paa = 1.0e-4_f64; // sigma_att0^2
        let mut pab = 0.0_f64;
        let mut pbb = 1.0e-8_f64; // sigma_bias0^2

        let mut t_prev = 0.0_f64;
        for step in 1..=1000 {
            let t = step as f64 * 0.01;
            mekf.propagate_to(t, Some(&gyro_measurement(t, [0.0; 3])))
                .expect("propagate");
            // Replay with the exact same floating dt the filter saw.
            let dt = t - t_prev;
            t_prev = t;
            let paa_next =
                paa - 2.0 * dt * pab + dt * dt * pbb + sv * sv * dt + su * su * dt * dt * dt / 3.0;
            let pab_next = pab - dt * pbb - su * su * dt * dt / 2.0;
            let pbb_next = pbb + su * su * dt;
            paa = paa_next;
            pab = pab_next;
            pbb = pbb_next;
        }

        let cov = covariance_of(&mekf);
        for axis in 0..3 {
            let att = cov[axis][axis];
            let bias = cov[axis + 3][axis + 3];
            let cross = cov[axis][axis + 3];
            assert!(
                ((att - paa) / paa).abs() < 1.0e-12,
                "axis {axis}: attitude variance {att:e} vs scalar replay {paa:e}"
            );
            assert!(
                ((bias - pbb) / pbb).abs() < 1.0e-12,
                "axis {axis}: bias variance {bias:e} vs scalar replay {pbb:e}"
            );
            assert!(
                ((cross - pab) / pab.abs()).abs() < 1.0e-12,
                "axis {axis}: cross covariance {cross:e} vs scalar replay {pab:e}"
            );
        }
    }

    // -----------------------------------------------------------------------
    // 2) Joseph-form update keeps P symmetric positive definite
    // -----------------------------------------------------------------------

    #[test]
    fn joseph_update_keeps_spd() {
        let mut mekf = Mekf::new(base_config(
            InitialAttitude::Quaternion(QUAT_IDENTITY),
            None,
        ))
        .expect("valid config");
        mekf.initialize(0.0).expect("initialize");

        let mut rng = SeededRng::substream(77, "m5.mekf.joseph");
        let omega = [0.01, -0.02, 0.015];
        for step in 1..=1000 {
            let t = step as f64 * 0.1;
            mekf.propagate_to(t, Some(&gyro_measurement(t, omega)))
                .expect("propagate");
            // Star-tracker measurement = current estimate perturbed by a
            // random small residual.
            let residual = [
                rng.gaussian_scaled(1.0e-3),
                rng.gaussian_scaled(1.0e-3),
                rng.gaussian_scaled(1.0e-3),
            ];
            let q_meas = quat_mul(mekf.q_ref, rotvec_quat(residual));
            mekf.update(&star_measurement(t, q_meas)).expect("update");

            let max_diag = (0..6).map(|i| mekf.p[(i, i)]).fold(0.0_f64, f64::max);
            let mut max_asym = 0.0_f64;
            for r in 0..6 {
                for c in 0..6 {
                    max_asym = max_asym.max((mekf.p[(r, c)] - mekf.p[(c, r)]).abs());
                }
            }
            assert!(
                max_asym < 1.0e-15 * max_diag,
                "step {step}: asymmetry {max_asym:e} vs max diagonal {max_diag:e}"
            );
            assert!(
                Cholesky::new(mekf.p).is_some(),
                "step {step}: P lost positive definiteness"
            );
        }
    }

    // -----------------------------------------------------------------------
    // 3) Star updates converge from a ~5 degree initial error
    // -----------------------------------------------------------------------

    #[test]
    fn star_update_converges_from_5_degrees() {
        let q_true = quat_from_axis_angle([0.3, -0.5, 0.8], 0.7).expect("valid axis-angle");
        let init_error = [0.06, -0.05, 0.03];
        let q_init = quat_normalize(quat_mul(q_true, rotvec_quat(init_error)))
            .expect("perturbed quaternion normalizes");

        let mut mekf =
            Mekf::new(base_config(InitialAttitude::Quaternion(q_init), None)).expect("config");
        mekf.initialize(0.0).expect("initialize");

        for step in 1..=20 {
            let t = step as f64;
            mekf.propagate_to(t, Some(&gyro_measurement(t, [0.0; 3])))
                .expect("propagate");
            mekf.update(&star_measurement(t, q_true)).expect("update");
        }

        let nav = mekf.navigation_state().expect("initialized");
        let err_rad = quat_angle(quat_error(nav.q_bi, q_true));
        assert!(
            err_rad < 1.0e-3,
            "attitude error {err_rad:e} rad >= 1e-3 after 20 star updates"
        );
    }

    // -----------------------------------------------------------------------
    // 4) Chi-square gating rejects an outlier without touching the state
    // -----------------------------------------------------------------------

    #[test]
    fn gating_rejects_outlier_bitwise() {
        let q_true = quat_from_axis_angle([1.0, 2.0, -1.0], 0.4).expect("valid axis-angle");
        let mut mekf = Mekf::new(base_config(
            InitialAttitude::Quaternion(q_true),
            Some(16.266),
        ))
        .expect("config");
        mekf.initialize(0.0).expect("initialize");

        // Converge on noise-free measurements (NIS stays ~0, all accepted).
        for step in 1..=10 {
            let t = step as f64;
            mekf.propagate_to(t, Some(&gyro_measurement(t, [0.0; 3])))
                .expect("propagate");
            mekf.update(&star_measurement(t, q_true)).expect("update");
        }
        let converged_records = mekf.drain_update_records();
        assert!(converged_records.iter().all(|r| r.accepted));

        let before = state_bits(&mekf);
        let q_outlier = quat_mul(q_true, rotvec_quat([0.0, 0.0, 0.5]));
        mekf.update(&star_measurement(10.0, q_outlier))
            .expect("gated update still returns Ok");

        let records = mekf.drain_update_records();
        assert_eq!(records.len(), 1, "exactly one outlier record");
        assert!(!records[0].accepted, "outlier must be rejected");
        assert!(
            records[0].nis > 16.266,
            "outlier NIS {} must exceed the gate",
            records[0].nis
        );
        assert_eq!(
            state_bits(&mekf),
            before,
            "q_ref, b_est, and P must be bit-identical across a gated update"
        );
    }

    // -----------------------------------------------------------------------
    // 5) KEY TEST: star-tracker dropout degrades the covariance, resumed
    //    updates recover it
    // -----------------------------------------------------------------------

    #[test]
    fn dropout_degrades_covariance() {
        let q_true = quat_from_axis_angle([0.1, 0.7, -0.3], 1.2).expect("valid axis-angle");
        let mut mekf =
            Mekf::new(base_config(InitialAttitude::Quaternion(q_true), None)).expect("config");
        mekf.initialize(0.0).expect("initialize");

        let att_trace = |mekf: &Mekf| {
            let cov = covariance_of(mekf);
            cov[0][0] + cov[1][1] + cov[2][2]
        };

        // Phase 1: 100 s of 10 Hz gyro propagation with 1 Hz star updates.
        for step in 1..=1000 {
            let t = step as f64 * 0.1;
            mekf.propagate_to(t, Some(&gyro_measurement(t, [0.0; 3])))
                .expect("propagate");
            if step % 10 == 0 {
                mekf.update(&star_measurement(t, q_true)).expect("update");
            }
        }
        let trace_updates = att_trace(&mekf);

        // Phase 2: 100 s gyro-only outage.
        for step in 1001..=2000 {
            let t = step as f64 * 0.1;
            mekf.propagate_to(t, Some(&gyro_measurement(t, [0.0; 3])))
                .expect("propagate");
        }
        let trace_outage = att_trace(&mekf);
        assert!(
            trace_outage >= 3.0 * trace_updates,
            "outage attitude trace {trace_outage:e} must be at least 3x the \
             update-phase trace {trace_updates:e}"
        );

        // Phase 3: resume 1 Hz star updates for 20 s.
        for step in 2001..=2200 {
            let t = step as f64 * 0.1;
            mekf.propagate_to(t, Some(&gyro_measurement(t, [0.0; 3])))
                .expect("propagate");
            if step % 10 == 0 {
                mekf.update(&star_measurement(t, q_true)).expect("update");
            }
        }
        let trace_resumed = att_trace(&mekf);
        assert!(
            trace_resumed < 1.5 * trace_updates,
            "resumed attitude trace {trace_resumed:e} must drop below 1.5x the \
             update-phase trace {trace_updates:e}"
        );
    }

    // -----------------------------------------------------------------------
    // 6) TRIAD initialization path
    // -----------------------------------------------------------------------

    fn sun_measurement(t_s: f64, q_true: Quat, s_ref_i: [f64; 3]) -> Measurement {
        Measurement {
            t_s,
            sensor: "sun".to_string(),
            kind: MeasurementKind::SunVector {
                s_b: quat_rotate_inv(q_true, s_ref_i),
                s_ref_i,
                sigma_rad: 1.0e-3,
            },
        }
    }

    fn mag_measurement(t_s: f64, q_true: Quat, b_ref_i_t: [f64; 3]) -> Measurement {
        Measurement {
            t_s,
            sensor: "mag".to_string(),
            kind: MeasurementKind::MagnetometerField {
                b_b_t: quat_rotate_inv(q_true, b_ref_i_t),
                b_ref_i_t,
                sigma_t: 1.0e-7,
            },
        }
    }

    #[test]
    fn triad_init_path() {
        let q_true = quat_from_axis_angle([0.2, 0.5, -1.0], 1.1).expect("valid axis-angle");
        let s_i = normalize3([1.0, 0.2, -0.3]).expect("normalizes");
        let b_i = [1.2e-5, 2.4e-5, -0.8e-5]; // tesla, non-parallel to s_i

        let mut mekf = Mekf::new(base_config(InitialAttitude::Triad, None)).expect("config");
        mekf.initialize(0.0).expect("initialize");

        // No vector pair yet: navigation_state must name TRIAD.
        match mekf.navigation_state() {
            Err(LeibnizError::Validation(message)) => {
                assert!(
                    message.contains("TRIAD"),
                    "error must name TRIAD: {message}"
                );
            }
            other => panic!("expected validation error before init, got {other:?}"),
        }

        // A stale sun observation (epoch 0) must not pair with a
        // magnetometer at a later epoch.
        mekf.update(&sun_measurement(0.0, q_true, s_i))
            .expect("buffer sun");
        assert!(mekf.navigation_state().is_err(), "one vector is not enough");
        mekf.propagate_to(1.0, Some(&gyro_measurement(1.0, [0.0; 3])))
            .expect("propagate");
        mekf.update(&mag_measurement(1.0, q_true, b_i))
            .expect("buffer mag");
        assert!(
            mekf.navigation_state().is_err(),
            "stale sun + fresh mag must not initialize"
        );

        // Same-epoch pair initializes via TRIAD.
        mekf.update(&sun_measurement(1.0, q_true, s_i))
            .expect("fresh sun");
        let nav = mekf.navigation_state().expect("TRIAD initialized");
        let err_rad = quat_angle(quat_error(nav.q_bi, q_true));
        assert!(
            err_rad < 1.0e-6,
            "TRIAD attitude error {err_rad:e} rad >= 1e-6 for noise-free vectors"
        );
        // Covariance was reset to the configured prior (same product
        // expression as the implementation, bit-exact).
        let cov = nav.covariance.expect("mekf carries covariance");
        let expected_att = 1.0e-2_f64 * 1.0e-2_f64;
        let expected_bias = 1.0e-4_f64 * 1.0e-4_f64;
        for axis in 0..3 {
            assert_eq!(cov[axis][axis].to_bits(), expected_att.to_bits());
            assert_eq!(cov[axis + 3][axis + 3].to_bits(), expected_bias.to_bits());
        }

        // A solitary star-tracker measurement also initializes.
        let mut mekf_st = Mekf::new(base_config(InitialAttitude::Triad, None)).expect("config");
        mekf_st.initialize(0.0).expect("initialize");
        mekf_st
            .update(&star_measurement(0.0, q_true))
            .expect("star init");
        let nav = mekf_st.navigation_state().expect("star initialized");
        let err_rad = quat_angle(quat_error(nav.q_bi, q_true));
        assert!(err_rad < 1.0e-12, "star init error {err_rad:e}");
        let records = mekf_st.drain_update_records();
        assert_eq!(records.len(), 1);
        assert!(records[0].accepted);
        assert_eq!(records[0].nis.to_bits(), 0.0_f64.to_bits());
    }

    // -----------------------------------------------------------------------
    // A direct star-tracker initialization arriving after gyro-only pre-init
    // propagation (e.g. the star tracker is eclipsed / exclusion-blinded at
    // run start) must reset the covariance to the configured prior, exactly
    // like the TRIAD init path. Otherwise the fresh attitude fix keeps the
    // coasting-inflated P.
    // -----------------------------------------------------------------------

    #[test]
    fn star_init_after_pre_init_propagation_resets_covariance() {
        let q_true = quat_from_axis_angle([0.2, -0.4, 0.9], 0.8).expect("valid axis-angle");
        let mut mekf = Mekf::new(base_config(InitialAttitude::Triad, None)).expect("config");
        mekf.initialize(0.0).expect("initialize");

        // 10 s of gyro-only propagation before any attitude fix inflates P
        // (attitude variance grows via the bias cross-coupling plus process
        // noise; a nonzero attitude/bias cross-covariance also appears).
        for step in 1..=100 {
            let t = step as f64 * 0.1;
            mekf.propagate_to(t, Some(&gyro_measurement(t, [0.0; 3])))
                .expect("propagate");
        }
        let expected_att = 1.0e-2_f64 * 1.0e-2_f64;
        let expected_bias = 1.0e-4_f64 * 1.0e-4_f64;
        assert!(
            mekf.p[(0, 0)] > expected_att,
            "pre-init propagation must inflate the attitude variance: {:e} vs prior {:e}",
            mekf.p[(0, 0)],
            expected_att
        );
        assert!(
            mekf.p[(0, 3)].abs() > 0.0,
            "pre-init propagation must build an attitude/bias cross-covariance"
        );

        // The star fix seeds attitude AND must restore the configured prior.
        mekf.update(&star_measurement(10.0, q_true))
            .expect("star init");
        let cov = covariance_of(&mekf);
        for axis in 0..3 {
            assert_eq!(
                cov[axis][axis].to_bits(),
                expected_att.to_bits(),
                "axis {axis}: attitude prior not restored on star init"
            );
            assert_eq!(
                cov[axis + 3][axis + 3].to_bits(),
                expected_bias.to_bits(),
                "axis {axis}: bias prior not restored on star init"
            );
            assert_eq!(
                cov[axis][axis + 3].to_bits(),
                0.0_f64.to_bits(),
                "axis {axis}: attitude/bias cross-covariance not cleared on star init"
            );
        }
    }

    // -----------------------------------------------------------------------
    // 7) GyroRate / OrbitState updates are documented no-ops
    // -----------------------------------------------------------------------

    #[test]
    fn update_dispatch_no_ops() {
        let q0 = quat_from_axis_angle([0.0, 1.0, 0.0], 0.3).expect("valid axis-angle");
        let mut mekf =
            Mekf::new(base_config(InitialAttitude::Quaternion(q0), None)).expect("config");
        mekf.initialize(0.0).expect("initialize");
        mekf.propagate_to(1.0, Some(&gyro_measurement(1.0, [0.01, 0.0, -0.02])))
            .expect("propagate");
        let _ = mekf.drain_update_records();

        let before = state_bits(&mekf);
        mekf.update(&gyro_measurement(1.0, [0.5, 0.5, 0.5]))
            .expect("gyro update is a no-op");
        mekf.update(&Measurement {
            t_s: 1.0,
            sensor: "gps".to_string(),
            kind: MeasurementKind::OrbitState {
                r_i_km: [7000.0, 0.0, 0.0],
                v_i_km_s: [0.0, 7.5, 0.0],
            },
        })
        .expect("orbit update is a no-op");

        assert_eq!(
            state_bits(&mekf),
            before,
            "no-op updates must leave the state bit-identical"
        );
        assert!(
            mekf.drain_update_records().is_empty(),
            "no-op updates must produce no records"
        );
    }

    // -----------------------------------------------------------------------
    // Vector-update residual convention (sun / magnetometer)
    // -----------------------------------------------------------------------

    #[test]
    fn vector_updates_reduce_attitude_error() {
        let q_true = quat_from_axis_angle([0.4, -0.2, 0.9], 0.6).expect("valid axis-angle");
        let q_init = quat_normalize(quat_mul(q_true, rotvec_quat([0.008, -0.006, 0.004])))
            .expect("normalizes");
        let mut mekf =
            Mekf::new(base_config(InitialAttitude::Quaternion(q_init), None)).expect("config");
        mekf.initialize(0.0).expect("initialize");

        let s_i = normalize3([0.9, 0.1, 0.4]).expect("normalizes");
        let b_i = [-0.5e-5, 2.0e-5, 1.5e-5];
        let err_before = quat_angle(quat_error(mekf.q_ref, q_true));
        for step in 1..=10 {
            let t = step as f64;
            mekf.propagate_to(t, Some(&gyro_measurement(t, [0.0; 3])))
                .expect("propagate");
            mekf.update(&sun_measurement(t, q_true, s_i)).expect("sun");
            mekf.update(&mag_measurement(t, q_true, b_i)).expect("mag");
        }
        let err_after = quat_angle(quat_error(mekf.q_ref, q_true));
        assert!(
            err_after < err_before / 50.0,
            "vector updates must shrink the attitude error \
             (before {err_before:e}, after {err_after:e})"
        );
        // Rotating the estimated body frame must reproduce the references.
        let nav = mekf.navigation_state().expect("initialized");
        let s_i_hat = quat_rotate(nav.q_bi, quat_rotate_inv(q_true, s_i));
        for axis in 0..3 {
            assert!(
                (s_i_hat[axis] - s_i[axis]).abs() < 1.0e-4,
                "axis {axis}: reconstructed sun direction differs"
            );
        }
    }

    // -----------------------------------------------------------------------
    // Zero-noise vector sensors: a spec-valid magnetometer (sigma_t == 0) or
    // sun sensor (sigma_rad == 0) makes the rank-2 vector update's innovation
    // covariance singular. The update must fall back to the pseudo-inverse and
    // still converge, not abort the whole simulation.
    // -----------------------------------------------------------------------

    fn zero_noise_sun(t_s: f64, q_true: Quat, s_ref_i: [f64; 3]) -> Measurement {
        Measurement {
            t_s,
            sensor: "sun".to_string(),
            kind: MeasurementKind::SunVector {
                s_b: quat_rotate_inv(q_true, s_ref_i),
                s_ref_i,
                sigma_rad: 0.0,
            },
        }
    }

    fn zero_noise_mag(t_s: f64, q_true: Quat, b_ref_i_t: [f64; 3]) -> Measurement {
        Measurement {
            t_s,
            sensor: "mag".to_string(),
            kind: MeasurementKind::MagnetometerField {
                b_b_t: quat_rotate_inv(q_true, b_ref_i_t),
                b_ref_i_t,
                sigma_t: 0.0,
            },
        }
    }

    /// Smallest eigenvalue of the symmetric 6x6 covariance; a healthy filter
    /// keeps P positive semi-definite (a zero-noise update drives an observed
    /// direction's variance to zero, so PSD — not strictly PD — is expected).
    fn min_covariance_eigenvalue(mekf: &Mekf) -> f64 {
        mekf.p.symmetric_eigen().eigenvalues.min()
    }

    #[test]
    fn zero_noise_vector_updates_converge_without_aborting() {
        let q_true = quat_from_axis_angle([0.4, -0.2, 0.9], 0.6).expect("valid axis-angle");
        let q_init = quat_normalize(quat_mul(q_true, rotvec_quat([0.008, -0.006, 0.004])))
            .expect("normalizes");
        let mut mekf =
            Mekf::new(base_config(InitialAttitude::Quaternion(q_init), None)).expect("config");
        mekf.initialize(0.0).expect("initialize");

        let s_i = normalize3([0.9, 0.1, 0.4]).expect("normalizes");
        let b_i = [-0.5e-5, 2.0e-5, 1.5e-5];
        let err_before = quat_angle(quat_error(mekf.q_ref, q_true));
        for step in 1..=10 {
            let t = step as f64;
            mekf.propagate_to(t, Some(&gyro_measurement(t, [0.0; 3])))
                .expect("propagate");
            // Each of these singular-S updates must return Ok (pre-fix they
            // abort with "innovation covariance is not positive definite").
            mekf.update(&zero_noise_sun(t, q_true, s_i))
                .expect("zero-noise sun update must not abort");
            mekf.update(&zero_noise_mag(t, q_true, b_i))
                .expect("zero-noise mag update must not abort");
            let max_diag = (0..6).map(|i| mekf.p[(i, i)]).fold(0.0_f64, f64::max);
            assert!(
                mekf.p.iter().all(|v| v.is_finite()),
                "step {step}: covariance must stay finite"
            );
            assert!(
                min_covariance_eigenvalue(&mekf) >= -1.0e-9 * max_diag,
                "step {step}: pseudo-inverse update must keep P positive semi-definite"
            );
        }
        // Sun + magnetometer together observe all three axes, so with zero
        // measurement noise the attitude error must collapse.
        let err_after = quat_angle(quat_error(mekf.q_ref, q_true));
        assert!(
            err_after < err_before / 50.0,
            "zero-noise vector updates must shrink the attitude error \
             (before {err_before:e}, after {err_after:e})"
        );

        // A lone zero-noise sun sensor (only 2 observable DOF) must also not
        // abort, and must leave a finite, positive-semi-definite covariance.
        let mut sun_only =
            Mekf::new(base_config(InitialAttitude::Quaternion(q_init), None)).expect("config");
        sun_only.initialize(0.0).expect("initialize");
        sun_only
            .propagate_to(1.0, Some(&gyro_measurement(1.0, [0.0; 3])))
            .expect("propagate");
        sun_only
            .update(&zero_noise_sun(1.0, q_true, s_i))
            .expect("lone zero-noise sun update must not abort");
        let max_diag = (0..6).map(|i| sun_only.p[(i, i)]).fold(0.0_f64, f64::max);
        assert!(
            sun_only.p.iter().all(|v| v.is_finite())
                && min_covariance_eigenvalue(&sun_only) >= -1.0e-9 * max_diag,
            "single zero-noise vector update must keep P finite and positive semi-definite"
        );
    }
}
