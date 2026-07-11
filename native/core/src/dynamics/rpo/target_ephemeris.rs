//! Target ephemeris abstraction for RPO — M8.
//!
//! Provides target translational state (km, km/s), attitude (scalar-first
//! Hamilton `[qw, qx, qy, qz]`, body-to-inertial) and body angular rate
//! (rad/s) as functions of time, plus an optional docking port.

use std::{fmt, sync::Arc};

use crate::{
    dynamics::{
        dynamics::context::{StateLayout, UnitSystem},
        trajectory::Trajectory,
    },
    environment::frames::{FrameAxes, InertialAxes, LocalOrbitalBasis},
    math::numerics::{
        math::{
            cross3, dot3, is_finite_vec3, mul_mat3, mul_mat3_vec3, norm3, normalize3, scale3, sub3,
            transpose3,
        },
        quaternion::{
            Quat, quat_error, quat_from_axis_angle, quat_from_dcm, quat_mul, quat_rotation_vector,
            quat_slerp,
        },
    },
    mission::spacecraft::DockingPort,
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        validation::{require_unit_quat, require_unit_vec3},
    },
};

/// Sun position provider: maps time (s) to an inertial sun position (km).
pub type SunPositionFn = Arc<dyn Fn(f64) -> LeibnizResult<[f64; 3]> + Send + Sync>;

/// Maximum |cos| between the sun-point boresight and roll reference (and
/// between the TRIAD primary and the chosen inertial roll reference).
const TRIAD_PARALLEL_COS_MAX: f64 = 0.99;

/// Candidate inertial roll references for the sun-point TRIAD, in preference
/// order (inertial Z, then inertial X). ONE candidate is chosen at
/// construction and held fixed for the whole ephemeris span: switching
/// per-query would flip the TRIAD attitude by a pi roll wherever the sun
/// line crosses the parallel threshold (the two projected references are
/// anti-parallel when the sun line lies in the inertial x-z plane).
const SUN_ROLL_REF_CANDIDATES: [[f64; 3]; 2] = [[0.0, 0.0, 1.0], [1.0, 0.0, 0.0]];

/// Half-step (s) for the sun-point finite-difference angular rate.
const SUN_POINT_RATE_HALF_STEP_S: f64 = 0.5;

/// Time-parameterized target state source for RPO relative computations.
///
/// Translational state is inertial J2000 km and km/s; attitude is
/// scalar-first Hamilton body-to-inertial; angular rate is rad/s in the
/// target body frame. `t_s` is trajectory-relative propagation time (the
/// same axis as [`Trajectory::times`]); epoch bookkeeping stays in the
/// trajectory metadata.
///
/// The trajectory-backed implementation is
/// [`TrajectoryTargetEphemeris`]; a co-propagating implementation behind
/// this same trait is the documented v2 extension point.
pub trait TargetEphemeris: Send + Sync {
    /// Target inertial position (km) and velocity (km/s) at `t_s`.
    fn state_at(&self, t_s: f64) -> LeibnizResult<([f64; 3], [f64; 3])>;

    /// Target body-to-inertial attitude quaternion (unit norm) at `t_s`.
    fn attitude_at(&self, t_s: f64) -> LeibnizResult<Quat>;

    /// Target body angular rate (rad/s, body frame) at `t_s`.
    fn angular_rate_at(&self, t_s: f64) -> LeibnizResult<[f64; 3]>;

    /// Target docking port, if any.
    fn docking_port(&self) -> Option<&DockingPort>;

    /// Inclusive time span `(t_min_s, t_max_s)` over which the ephemeris is
    /// valid.
    fn time_bounds(&self) -> (f64, f64);
}

/// Scripted target attitude profiles.
///
/// Quaternions are scalar-first Hamilton `[qw, qx, qy, qz]`, body-to-inertial.
#[derive(Clone)]
pub enum ScriptedAttitudeMode {
    /// Hold the target LVLH frame: body axes coincide with the target
    /// RSW/LVLH axes (x radial, y along-track, z cross-track).
    LvlhHold,
    /// Hold a fixed inertial attitude.
    InertialHold {
        /// Held body-to-inertial quaternion.
        q_bi: Quat,
    },
    /// Constant-rate spin about a fixed body axis.
    Spin {
        /// Attitude at `t0_s` (body-to-inertial).
        q0_bi: Quat,
        /// Spin axis in the body frame (unit).
        axis_b: [f64; 3],
        /// Spin rate (rad/s).
        rate_rad_s: f64,
        /// Reference time for `q0_bi` (s).
        t0_s: f64,
    },
    /// Point a body boresight at the sun.
    SunPoint {
        /// Boresight direction in the body frame (unit).
        boresight_b: [f64; 3],
        /// Secondary reference direction in the body frame (unit, not
        /// parallel to the boresight).
        reference_b: [f64; 3],
        /// Sun position provider (inertial km, same origin as the
        /// trajectory).
        sun_position_km: SunPositionFn,
    },
}

impl ScriptedAttitudeMode {
    /// Stable provenance label for this scripted override mode.
    pub fn provenance_name(&self) -> &'static str {
        match self {
            Self::LvlhHold => "lvlh_hold",
            Self::InertialHold { .. } => "inertial_hold",
            Self::Spin { .. } => "spin",
            Self::SunPoint { .. } => "sun_point",
        }
    }

    /// Construction-time validation of the mode parameters.
    fn validate(&self) -> LeibnizResult<()> {
        match self {
            Self::LvlhHold => Ok(()),
            Self::InertialHold { q_bi } => require_unit_quat(*q_bi, "InertialHold q_bi"),
            Self::Spin {
                q0_bi,
                axis_b,
                rate_rad_s,
                t0_s,
            } => {
                require_unit_quat(*q0_bi, "Spin q0_bi")?;
                require_unit_vec3(*axis_b, "Spin axis_b")?;
                if !rate_rad_s.is_finite() || !t0_s.is_finite() {
                    return Err(LeibnizError::validation(format!(
                        "Spin requires finite rate_rad_s and t0_s \
                         (got rate_rad_s = {rate_rad_s}, t0_s = {t0_s})",
                    )));
                }
                Ok(())
            }
            Self::SunPoint {
                boresight_b,
                reference_b,
                ..
            } => {
                require_unit_vec3(*boresight_b, "SunPoint boresight_b")?;
                require_unit_vec3(*reference_b, "SunPoint reference_b")?;
                let cos = dot3(*boresight_b, *reference_b).abs();
                if cos > TRIAD_PARALLEL_COS_MAX {
                    return Err(LeibnizError::validation(format!(
                        "SunPoint boresight_b and reference_b are nearly parallel \
                         (|cos| = {cos} > {TRIAD_PARALLEL_COS_MAX}); the TRIAD roll \
                         reference would be degenerate",
                    )));
                }
                Ok(())
            }
        }
    }
}

// Manual Debug: the SunPoint closure blocks `derive(Debug)`; print only
// variant names.
impl fmt::Debug for ScriptedAttitudeMode {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let name = match self {
            Self::LvlhHold => "LvlhHold",
            Self::InertialHold { .. } => "InertialHold",
            Self::Spin { .. } => "Spin",
            Self::SunPoint { .. } => "SunPoint",
        };
        f.write_str(name)
    }
}

/// Source of the target attitude.
#[derive(Clone)]
pub enum TargetAttitudeSource {
    /// Read attitude and angular rate from the target lane's authoritative
    /// rigid-body trajectory interval.
    AuthoritativeState,
    /// Explicit scripted attitude override.
    Scripted(ScriptedAttitudeMode),
    /// Recorded attitude history.
    Recorded(RecordedAttitudeSource),
}

// Manual Debug delegating to the inner value (ScriptedAttitudeMode has a
// manual Debug, so the enum cannot be derived uniformly).
impl fmt::Debug for TargetAttitudeSource {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::AuthoritativeState => f.write_str("AuthoritativeState"),
            Self::Scripted(mode) => f.debug_tuple("Scripted").field(mode).finish(),
            Self::Recorded(source) => f.debug_tuple("Recorded").field(source).finish(),
        }
    }
}

/// Recorded target attitude history sampled at discrete times.
///
/// Quaternions are scalar-first Hamilton body-to-inertial; angular rates are
/// rad/s in the target body frame. Attitude between knots is shortest-arc
/// slerp ([`quat_slerp`]); angular rate is componentwise linear
/// interpolation. Construction pre-canonicalizes the quaternion sign chain
/// (each successive quaternion is negated when its 4-dot with the previous
/// stored one is negative) so the interpolation never crosses the antipode.
#[derive(Debug, Clone)]
pub struct RecordedAttitudeSource {
    times_s: Vec<f64>,
    q_bi: Vec<Quat>,
    omega_b_rad_s: Vec<[f64; 3]>,
}

impl RecordedAttitudeSource {
    /// Build a recorded attitude source from parallel sample arrays.
    ///
    /// Requires equal lengths, at least one knot, strictly increasing finite
    /// times, unit quaternions (within `1e-9`), and finite rates.
    pub fn new(
        times_s: Vec<f64>,
        mut q_bi: Vec<Quat>,
        omega_b_rad_s: Vec<[f64; 3]>,
    ) -> LeibnizResult<Self> {
        if times_s.len() != q_bi.len() || times_s.len() != omega_b_rad_s.len() {
            return Err(LeibnizError::validation(format!(
                "recorded attitude source requires equal-length sample arrays \
                 (times: {}, quaternions: {}, rates: {})",
                times_s.len(),
                q_bi.len(),
                omega_b_rad_s.len(),
            )));
        }
        if times_s.is_empty() {
            return Err(LeibnizError::validation(
                "recorded attitude source requires at least one knot",
            ));
        }
        for (i, &t) in times_s.iter().enumerate() {
            if !t.is_finite() {
                return Err(LeibnizError::validation(format!(
                    "recorded attitude source time {i} is not finite ({t})",
                )));
            }
            if i > 0 && t <= times_s[i - 1] {
                return Err(LeibnizError::validation(format!(
                    "recorded attitude source times must be strictly increasing \
                     (times[{}] = {} >= times[{i}] = {t})",
                    i - 1,
                    times_s[i - 1],
                )));
            }
        }
        for (i, q) in q_bi.iter().enumerate() {
            require_unit_quat(*q, &format!("recorded attitude quaternion {i}"))?;
        }
        for (i, w) in omega_b_rad_s.iter().enumerate() {
            if !is_finite_vec3(*w) {
                return Err(LeibnizError::validation(format!(
                    "recorded attitude angular rate {i} is not finite ({w:?})",
                )));
            }
        }
        // Pre-canonicalize the sign chain: negate each successive quaternion
        // whose 4-dot with the previous STORED quaternion is negative, so
        // per-segment slerp never crosses the antipode.
        for i in 1..q_bi.len() {
            let prev = q_bi[i - 1];
            let cur = q_bi[i];
            let d = prev[0] * cur[0] + prev[1] * cur[1] + prev[2] * cur[2] + prev[3] * cur[3];
            if d < 0.0 {
                q_bi[i] = [-cur[0], -cur[1], -cur[2], -cur[3]];
            }
        }
        Ok(Self {
            times_s,
            q_bi,
            omega_b_rad_s,
        })
    }

    /// Inclusive recorded time span `(first, last)` (s).
    pub fn time_span(&self) -> (f64, f64) {
        (self.times_s[0], self.times_s[self.times_s.len() - 1])
    }

    /// Bracketing knot index `i` such that `times[i] <= t <= times[i + 1]`
    /// (or `i` is the last knot when `t` hits it exactly). Rejects
    /// out-of-span or non-finite `t`.
    fn bracket(&self, t_s: f64) -> LeibnizResult<usize> {
        let (first, last) = self.time_span();
        if !t_s.is_finite() || t_s < first || t_s > last {
            return Err(LeibnizError::validation(format!(
                "time {t_s} s is outside the recorded attitude span \
                 [{first}, {last}] s",
            )));
        }
        // partition_point returns the count of knots <= t, which is >= 1
        // because t >= first.
        Ok(self.times_s.partition_point(|&knot| knot <= t_s) - 1)
    }

    /// Recorded attitude at `t_s`: stored (sign-fixed) quaternion at exact
    /// knot times, shortest-arc slerp between knots. Out-of-span times are
    /// rejected.
    pub fn attitude_at(&self, t_s: f64) -> LeibnizResult<Quat> {
        let i = self.bracket(t_s)?;
        if self.times_s[i] == t_s {
            return Ok(self.q_bi[i]);
        }
        let u = (t_s - self.times_s[i]) / (self.times_s[i + 1] - self.times_s[i]);
        quat_slerp(self.q_bi[i], self.q_bi[i + 1], u)
    }

    /// Recorded body angular rate at `t_s`: componentwise linear
    /// interpolation. Out-of-span times are rejected.
    pub fn angular_rate_at(&self, t_s: f64) -> LeibnizResult<[f64; 3]> {
        let i = self.bracket(t_s)?;
        if self.times_s[i] == t_s {
            return Ok(self.omega_b_rad_s[i]);
        }
        let u = (t_s - self.times_s[i]) / (self.times_s[i + 1] - self.times_s[i]);
        let w0 = self.omega_b_rad_s[i];
        let w1 = self.omega_b_rad_s[i + 1];
        Ok([
            (1.0 - u) * w0[0] + u * w1[0],
            (1.0 - u) * w0[1] + u * w1[1],
            (1.0 - u) * w0[2] + u * w1[2],
        ])
    }
}

/// [`TargetEphemeris`] backed by a propagated [`Trajectory`] plus an attitude
/// source and optional docking port.
#[derive(Debug, Clone)]
pub struct TrajectoryTargetEphemeris {
    trajectory: Arc<Trajectory>,
    attitude: TargetAttitudeSource,
    docking_port: Option<DockingPort>,
    /// Fixed inertial roll reference for the sun-point TRIAD, chosen once at
    /// construction (see [`SUN_ROLL_REF_CANDIDATES`]). `Some` iff the
    /// attitude source is `Scripted(SunPoint)`. A fixed reference keeps the
    /// scripted attitude continuous in time; a per-query fallback would
    /// introduce silent pi-roll discontinuities.
    sun_roll_ref_i: Option<[f64; 3]>,
}

impl TrajectoryTargetEphemeris {
    /// Build a trajectory-backed target ephemeris.
    ///
    /// The trajectory must carry a translational block: `Translational6`,
    /// `TranslationalMass7`, or a COUPLED `RigidBody` layout (a rigid-body
    /// target lane's truth trajectory), in dimensional km/km/s, expressed in
    /// J2000-equivalent inertial axes (mirrors the `ReferenceOrbit::Sampled`
    /// requirements). Translational components are always read through
    /// `Trajectory::state_at` + `SpacecraftState::translational_components`,
    /// which decode via the layout's block offsets (never hardcoded
    /// positions). Interpolation fidelity follows the trajectory's derivative
    /// rows: full-layout derivative rows (when present) Hermite-interpolate
    /// the translational block exactly as a `Translational6` trajectory
    /// would; derivative-free trajectories (the staged rigid-body lane
    /// intervals, whose quaternion renormalization invalidates carried
    /// derivatives — see `Trajectory::sample_at_carrying_derivatives`) fall
    /// back to linear interpolation between knots. The attitude source and
    /// docking port are validated; a `Recorded` attitude span must cover the
    /// trajectory span.
    pub fn new(
        trajectory: Arc<Trajectory>,
        attitude: TargetAttitudeSource,
        docking_port: Option<DockingPort>,
    ) -> LeibnizResult<Self> {
        match trajectory.metadata().state_layout {
            StateLayout::Translational6 | StateLayout::TranslationalMass7 => {}
            StateLayout::RigidBody(layout) if layout.coupled() => {}
            StateLayout::RigidBody(_) => {
                return Err(LeibnizError::validation(
                    "target ephemeris trajectories require a translational block; \
                     an attitude-only RigidBody trajectory layout carries no \
                     position/velocity",
                ));
            }
            other => {
                return Err(LeibnizError::validation(format!(
                    "target ephemeris trajectories require a Translational6, \
                     TranslationalMass7, or coupled RigidBody trajectory state \
                     layout (got {other:?})",
                )));
            }
        }
        // Relative-motion consumers work in km/km/s: nondimensional
        // trajectories (e.g. CR3BP LU/TU) would silently corrupt every
        // downstream range/rate computation.
        if trajectory.units() != UnitSystem::DimensionalKm {
            return Err(LeibnizError::validation(format!(
                "target ephemeris trajectories require dimensional km/km/s \
                 trajectories (got {:?} units); rotating/nondimensional \
                 bases such as CR3BP are not supported",
                trajectory.units(),
            )));
        }
        // The attitude quaternion is body-to-J2000, so r,v must be expressed
        // in J2000-equivalent inertial axes for relative geometry to be
        // meaningful.
        match trajectory.frame().axes {
            FrameAxes::Inertial(InertialAxes::J2000 | InertialAxes::Icrf) => {}
            ref axes => {
                return Err(LeibnizError::validation(format!(
                    "target ephemeris trajectories require J2000-equivalent inertial \
                     frame axes to match the body-to-J2000 attitude quaternion \
                     (got {axes}); rotating/nondimensional bases such as CR3BP \
                     are not supported",
                )));
            }
        }

        match &attitude {
            TargetAttitudeSource::AuthoritativeState => {
                if !matches!(
                    trajectory.metadata().state_layout,
                    StateLayout::RigidBody(layout) if layout.coupled()
                ) {
                    return Err(LeibnizError::validation(format!(
                        "authoritative target attitude requires a coupled RigidBody target trajectory, got {:?}",
                        trajectory.metadata().state_layout,
                    )));
                }
                let initial = trajectory.initial_state()?;
                initial.attitude().ok_or_else(|| {
                    LeibnizError::validation(
                        "authoritative target attitude requires target trajectory attitude",
                    )
                })?;
                initial.angular_rate().ok_or_else(|| {
                    LeibnizError::validation(
                        "authoritative target attitude requires target trajectory angular rate",
                    )
                })?;
            }
            TargetAttitudeSource::Scripted(mode) => mode.validate()?,
            TargetAttitudeSource::Recorded(recorded) => {
                // The recorded span must COVER the trajectory span so every
                // in-span trajectory query has attitude data.
                let (rec_first, rec_last) = recorded.time_span();
                let times = trajectory.times();
                let (traj_first, traj_last) = (times[0], times[times.len() - 1]);
                if rec_first > traj_first || rec_last < traj_last {
                    return Err(LeibnizError::validation(format!(
                        "recorded attitude span [{rec_first}, {rec_last}] s does not \
                         cover the trajectory span [{traj_first}, {traj_last}] s",
                    )));
                }
            }
        }

        if let Some(port) = &docking_port {
            port.validate()?;
        }

        // Sun-point roll reference: pick ONE inertial candidate that stays
        // clear of the sun line over the whole span, so the TRIAD attitude
        // is continuous (a per-query fallback flips the roll by pi at the
        // threshold crossing).
        let sun_roll_ref_i = match &attitude {
            TargetAttitudeSource::Scripted(ScriptedAttitudeMode::SunPoint {
                sun_position_km,
                ..
            }) => Some(select_sun_roll_reference(&trajectory, sun_position_km)?),
            _ => None,
        };

        Ok(Self {
            trajectory,
            attitude,
            docking_port,
            sun_roll_ref_i,
        })
    }

    /// LVLH-hold attitude/rate ingredients at `t_s`: `(r, v)` plus the
    /// validated inertial-to-LVLH DCM `C_LI` (rows R, S, W).
    ///
    /// RPO-specific |r| and |r x v| checks provide explicit diagnostics
    /// before the fallible shared basis constructor is invoked.
    fn lvlh_basis_at(&self, t_s: f64) -> LeibnizResult<([f64; 3], [f64; 3], [[f64; 3]; 3])> {
        let (r, v) = self.state_at(t_s)?;
        if norm3(r) <= 1.0e-6 {
            return Err(LeibnizError::validation(format!(
                "LVLH hold is degenerate at t = {t_s} s: |r| = {} km <= 1e-6 km",
                norm3(r),
            )));
        }
        let h = cross3(r, v);
        if norm3(h) <= 1.0e-12 {
            return Err(LeibnizError::validation(format!(
                "LVLH hold is degenerate at t = {t_s} s: |r x v| = {} <= 1e-12 \
                 (rectilinear motion has no along-track direction)",
                norm3(h),
            )));
        }
        Ok((r, v, LocalOrbitalBasis::rsw(r, v)?.rows()))
    }

    /// Sun-point TRIAD attitude at `t_s` (body-to-inertial).
    fn sun_point_attitude_at(
        &self,
        boresight_b: [f64; 3],
        reference_b: [f64; 3],
        sun_position_km: &SunPositionFn,
        t_s: f64,
    ) -> LeibnizResult<Quat> {
        let (r, _v) = self.state_at(t_s)?;
        let sun = sun_position_km(t_s)?;
        let t1 = normalize3(sub3(sun, r)).ok_or_else(|| {
            LeibnizError::validation(format!(
                "sun-point attitude is degenerate at t = {t_s} s: the sun \
                 direction sun_position - r is zero or non-finite",
            ))
        })?;
        // Secondary inertial reference: the component of the FIXED
        // construction-time roll reference perpendicular to the sun line.
        // The reference never switches at query time (that would flip the
        // TRIAD attitude by a pi roll at the switch); if the sun line drifts
        // too close to it between the validated trajectory knots, error
        // explicitly instead.
        let ref_i = self.sun_roll_ref_i.ok_or_else(|| {
            LeibnizError::validation(
                "internal: sun-point roll reference was not selected at construction",
            )
        })?;
        let cos_ref = dot3(t1, ref_i).abs();
        if cos_ref > TRIAD_PARALLEL_COS_MAX {
            return Err(LeibnizError::validation(format!(
                "sun-point roll reference is degenerate at t = {t_s} s: the sun \
                 line is nearly parallel to the fixed inertial roll reference \
                 {ref_i:?} (|cos| = {cos_ref} > {TRIAD_PARALLEL_COS_MAX})",
            )));
        }
        let t2 = normalize3(sub3(ref_i, scale3(t1, dot3(ref_i, t1)))).ok_or_else(|| {
            LeibnizError::validation(format!(
                "sun-point attitude is degenerate at t = {t_s} s: the inertial \
                 roll reference is parallel to the sun line",
            ))
        })?;
        // Body triad from the validated (unit, non-parallel) boresight and
        // roll reference.
        let b1 = normalize3(boresight_b).ok_or_else(|| {
            LeibnizError::validation("sun-point boresight_b is zero or non-finite")
        })?;
        let b2 =
            normalize3(sub3(reference_b, scale3(b1, dot3(reference_b, b1)))).ok_or_else(|| {
                LeibnizError::validation(
                    "sun-point reference_b is parallel to boresight_b (degenerate roll \
                     reference)",
                )
            })?;
        // TRIAD: A_I columns (t1, t2, t1 x t2); A_B columns (b1, b2, b1 x b2);
        // C_BI = A_I * A_B^T maps b1 -> t1 (boresight onto the sun line) and
        // b2 -> t2 (roll reference).
        let a_i = columns_matrix(t1, t2, cross3(t1, t2));
        let a_b = columns_matrix(b1, b2, cross3(b1, b2));
        quat_from_dcm(mul_mat3(a_i, transpose3(a_b)))
    }

    /// Attitude for a scripted mode at `t_s`.
    fn scripted_attitude_at(&self, mode: &ScriptedAttitudeMode, t_s: f64) -> LeibnizResult<Quat> {
        match mode {
            ScriptedAttitudeMode::LvlhHold => {
                // Body axes coincide with LVLH: C_BI = C_LI^T (columns R, S,
                // W expressed in inertial axes).
                let (_r, _v, c_li) = self.lvlh_basis_at(t_s)?;
                quat_from_dcm(transpose3(c_li))
            }
            ScriptedAttitudeMode::InertialHold { q_bi } => Ok(*q_bi),
            ScriptedAttitudeMode::Spin {
                q0_bi,
                axis_b,
                rate_rad_s,
                t0_s,
            } => {
                // The spin axis is BODY-fixed, so the incremental rotation
                // right-multiplies q0.
                let spin = quat_from_axis_angle(*axis_b, rate_rad_s * (t_s - t0_s))?;
                Ok(quat_mul(*q0_bi, spin))
            }
            ScriptedAttitudeMode::SunPoint {
                boresight_b,
                reference_b,
                sun_position_km,
            } => self.sun_point_attitude_at(*boresight_b, *reference_b, sun_position_km, t_s),
        }
    }

    /// Angular rate for a scripted mode at `t_s`.
    fn scripted_angular_rate_at(
        &self,
        mode: &ScriptedAttitudeMode,
        t_s: f64,
    ) -> LeibnizResult<[f64; 3]> {
        match mode {
            ScriptedAttitudeMode::LvlhHold => {
                // omega_I = (r x v) / |r|^2 is the EXACT RSW frame rate for
                // two-body motion; under perturbed trajectories it remains a
                // very good approximation (it neglects only the rate of
                // change of the orbit plane, which is a slow secular effect).
                // For planar Keplerian motion the body rate is
                // [0, 0, |h| / r^2].
                let (r, v, c_li) = self.lvlh_basis_at(t_s)?;
                let omega_i = scale3(cross3(r, v), 1.0 / dot3(r, r));
                Ok(mul_mat3_vec3(c_li, omega_i))
            }
            ScriptedAttitudeMode::InertialHold { .. } => Ok([0.0, 0.0, 0.0]),
            ScriptedAttitudeMode::Spin {
                axis_b, rate_rad_s, ..
            } => Ok(scale3(*axis_b, *rate_rad_s)),
            ScriptedAttitudeMode::SunPoint { .. } => {
                // Central finite difference of the TRIAD attitude with
                // h = 0.5 s, clamped one-sided at the trajectory time bounds.
                // This is an APPROXIMATION adequate for slowly-varying sun
                // geometry (the sun line moves at orbital/heliocentric rates,
                // far below the 1/h Nyquist scale of the difference).
                let (t_min, t_max) = self.time_bounds();
                let t_lo = (t_s - SUN_POINT_RATE_HALF_STEP_S).max(t_min);
                let t_hi = (t_s + SUN_POINT_RATE_HALF_STEP_S).min(t_max);
                if t_hi <= t_lo {
                    return Err(LeibnizError::validation(format!(
                        "sun-point angular rate needs a non-degenerate time bracket; \
                         the trajectory span [{t_min}, {t_max}] s is too short around \
                         t = {t_s} s",
                    )));
                }
                let q_lo = self.scripted_attitude_at(mode, t_lo)?;
                let q_hi = self.scripted_attitude_at(mode, t_hi)?;
                let dq = quat_error(q_lo, q_hi);
                Ok(scale3(quat_rotation_vector(dq), 1.0 / (t_hi - t_lo)))
            }
        }
    }

    /// Shared validity gate for attitude/rate queries: `t_s` must be finite
    /// and inside [`TargetEphemeris::time_bounds`]. Trajectory-independent
    /// modes (InertialHold, Spin) and recorded sources with spans wider than
    /// the trajectory would otherwise silently answer outside the span the
    /// ephemeris is documented to be valid over.
    fn require_in_time_bounds(&self, t_s: f64) -> LeibnizResult<()> {
        let (t_min, t_max) = self.time_bounds();
        if !t_s.is_finite() || t_s < t_min || t_s > t_max {
            return Err(LeibnizError::validation(format!(
                "time {t_s} s is outside the target ephemeris span \
                 [{t_min}, {t_max}] s",
            )));
        }
        Ok(())
    }
}

/// Choose the fixed inertial roll reference for a sun-point ephemeris:
/// the first of [`SUN_ROLL_REF_CANDIDATES`] whose |cos| with the sun line
/// stays at or below [`TRIAD_PARALLEL_COS_MAX`] at every trajectory knot.
///
/// Sampling at the knots bounds the continuous span well because the sun
/// line direction varies slowly (heliocentric/orbital rates); residual
/// between-knot excursions past the threshold are caught per-query in
/// `sun_point_attitude_at` as explicit errors, never as a reference switch.
fn select_sun_roll_reference(
    trajectory: &Trajectory,
    sun_position_km: &SunPositionFn,
) -> LeibnizResult<[f64; 3]> {
    let mut max_cos = [0.0_f64; 2];
    for &t in trajectory.times() {
        let (r, _v) = trajectory.state_at(t)?.translational_components()?;
        let sun = sun_position_km(t)?;
        let t1 = normalize3(sub3(sun, r)).ok_or_else(|| {
            LeibnizError::validation(format!(
                "sun-point attitude is degenerate at t = {t} s: the sun \
                 direction sun_position - r is zero or non-finite",
            ))
        })?;
        for (k, cand) in SUN_ROLL_REF_CANDIDATES.iter().enumerate() {
            max_cos[k] = max_cos[k].max(dot3(t1, *cand).abs());
        }
    }
    for (k, cand) in SUN_ROLL_REF_CANDIDATES.iter().enumerate() {
        if max_cos[k] <= TRIAD_PARALLEL_COS_MAX {
            return Ok(*cand);
        }
    }
    Err(LeibnizError::validation(format!(
        "sun-point roll reference cannot be chosen: the sun line passes \
         within |cos| > {TRIAD_PARALLEL_COS_MAX} of both inertial Z \
         (max |cos| = {}) and inertial X (max |cos| = {}) over the \
         trajectory span, so no fixed reference keeps the TRIAD roll \
         well-conditioned",
        max_cos[0], max_cos[1],
    )))
}

impl TargetEphemeris for TrajectoryTargetEphemeris {
    fn state_at(&self, t_s: f64) -> LeibnizResult<([f64; 3], [f64; 3])> {
        // Trajectory::state_at uses Hermite interpolation when derivative
        // rows are present and rejects out-of-span times itself.
        self.trajectory.state_at(t_s)?.translational_components()
    }

    fn attitude_at(&self, t_s: f64) -> LeibnizResult<Quat> {
        self.require_in_time_bounds(t_s)?;
        match &self.attitude {
            TargetAttitudeSource::AuthoritativeState => {
                self.trajectory.state_at(t_s)?.attitude().ok_or_else(|| {
                    LeibnizError::runtime(format!(
                        "authoritative target trajectory has no attitude at t={t_s} s",
                    ))
                })
            }
            TargetAttitudeSource::Scripted(mode) => self.scripted_attitude_at(mode, t_s),
            TargetAttitudeSource::Recorded(recorded) => recorded.attitude_at(t_s),
        }
    }

    fn angular_rate_at(&self, t_s: f64) -> LeibnizResult<[f64; 3]> {
        self.require_in_time_bounds(t_s)?;
        match &self.attitude {
            TargetAttitudeSource::AuthoritativeState => self
                .trajectory
                .state_at(t_s)?
                .angular_rate()
                .ok_or_else(|| {
                    LeibnizError::runtime(format!(
                        "authoritative target trajectory has no angular rate at t={t_s} s",
                    ))
                }),
            TargetAttitudeSource::Scripted(mode) => self.scripted_angular_rate_at(mode, t_s),
            TargetAttitudeSource::Recorded(recorded) => recorded.angular_rate_at(t_s),
        }
    }

    fn docking_port(&self) -> Option<&DockingPort> {
        self.docking_port.as_ref()
    }

    fn time_bounds(&self) -> (f64, f64) {
        let times = self.trajectory.times();
        (times[0], times[times.len() - 1])
    }
}

/// 3x3 matrix with the given column vectors (row-major storage).
fn columns_matrix(c0: [f64; 3], c1: [f64; 3], c2: [f64; 3]) -> [[f64; 3]; 3] {
    [
        [c0[0], c1[0], c2[0]],
        [c0[1], c1[1], c2[1]],
        [c0[2], c1[2], c2[2]],
    ]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        dynamics::trajectory::TrajectoryMetadata, environment::frames::Frame,
        math::numerics::quaternion::QUAT_IDENTITY,
    };

    const MU_EARTH_KM3_S2: f64 = 398600.4418;
    const R_KM: f64 = 7000.0;

    /// Analytic circular orbit in the inertial x-y plane.
    fn circular_state(t: f64) -> ([f64; 3], [f64; 3], [f64; 3]) {
        let n = (MU_EARTH_KM3_S2 / (R_KM * R_KM * R_KM)).sqrt();
        let v_c = (MU_EARTH_KM3_S2 / R_KM).sqrt();
        let (s, c) = (n * t).sin_cos();
        let r = [R_KM * c, R_KM * s, 0.0];
        let v = [-v_c * s, v_c * c, 0.0];
        let a = scale3(r, -MU_EARTH_KM3_S2 / (R_KM * R_KM * R_KM));
        (r, v, a)
    }

    fn circular_trajectory(step_s: f64, duration_s: f64) -> Arc<Trajectory> {
        let n_points = (duration_s / step_s).round() as usize + 1;
        let times: Vec<f64> = (0..n_points).map(|i| i as f64 * step_s).collect();
        let mut states = Vec::with_capacity(6 * n_points);
        let mut derivs = Vec::with_capacity(6 * n_points);
        for &t in &times {
            let (r, v, a) = circular_state(t);
            states.extend_from_slice(&r);
            states.extend_from_slice(&v);
            derivs.extend_from_slice(&v);
            derivs.extend_from_slice(&a);
        }
        Arc::new(
            Trajectory::new(
                times,
                states,
                6,
                Frame::body_j2000("earth"),
                UnitSystem::DimensionalKm,
                TrajectoryMetadata {
                    epoch_et: None,
                    state_layout: StateLayout::Translational6,
                    accepted_steps: 0,
                    rejected_steps: 0,
                },
                Some(derivs),
            )
            .expect("circular test trajectory builds"),
        )
    }

    fn lvlh_ephemeris() -> TrajectoryTargetEphemeris {
        TrajectoryTargetEphemeris::new(
            circular_trajectory(60.0, 3600.0),
            TargetAttitudeSource::Scripted(ScriptedAttitudeMode::LvlhHold),
            None,
        )
        .expect("LVLH ephemeris builds")
    }

    /// Coupled rigid-body trajectory (layout `[r, v, q, omega]`, dim 13)
    /// carrying the SAME circular translational data (and derivative rows) as
    /// [`circular_trajectory`], with identity attitude and zero rates.
    fn circular_rigid_body_trajectory(step_s: f64, duration_s: f64) -> Arc<Trajectory> {
        let layout = crate::runtime::rigid_body_layout::RigidBodyLayout::new(true, false, 0, 0)
            .expect("coupled layout builds");
        let dim = layout.dim();
        let n_points = (duration_s / step_s).round() as usize + 1;
        let times: Vec<f64> = (0..n_points).map(|i| i as f64 * step_s).collect();
        let mut states = Vec::with_capacity(dim * n_points);
        let mut derivs = Vec::with_capacity(dim * n_points);
        for &t in &times {
            let (r, v, a) = circular_state(t);
            states.extend_from_slice(&r);
            states.extend_from_slice(&v);
            states.extend_from_slice(&QUAT_IDENTITY);
            states.extend_from_slice(&[0.0; 3]);
            derivs.extend_from_slice(&v);
            derivs.extend_from_slice(&a);
            derivs.extend_from_slice(&[0.0; 7]);
        }
        Arc::new(
            Trajectory::new(
                times,
                states,
                dim,
                Frame::body_j2000("earth"),
                UnitSystem::DimensionalKm,
                TrajectoryMetadata {
                    epoch_et: None,
                    state_layout: StateLayout::RigidBody(layout),
                    accepted_steps: 0,
                    rejected_steps: 0,
                },
                Some(derivs),
            )
            .expect("coupled rigid-body test trajectory builds"),
        )
    }

    #[test]
    fn coupled_rigid_body_layout_matches_translational6_interpolation() {
        // A rigid-body target lane's truth trajectory must back an ephemeris
        // directly; the translational block is read through the layout's
        // offsets, so interpolated states must match the SAME data expressed
        // as a Translational6 trajectory bit-for-bit at every query time.
        let rigid = TrajectoryTargetEphemeris::new(
            circular_rigid_body_trajectory(60.0, 600.0),
            TargetAttitudeSource::Scripted(ScriptedAttitudeMode::LvlhHold),
            None,
        )
        .expect("coupled rigid-body target ephemeris builds");
        let translational = TrajectoryTargetEphemeris::new(
            circular_trajectory(60.0, 600.0),
            TargetAttitudeSource::Scripted(ScriptedAttitudeMode::LvlhHold),
            None,
        )
        .expect("translational target ephemeris builds");

        // On-knot, off-knot, and endpoint queries; both trajectories carry
        // derivative rows so both sides are cubic Hermite.
        for t in [0.0, 60.0, 75.5, 123.4, 599.0, 600.0] {
            let (r_rigid, v_rigid) = rigid.state_at(t).expect("rigid-body state evaluates");
            let (r_t6, v_t6) = translational.state_at(t).expect("t6 state evaluates");
            assert_eq!(
                r_rigid, r_t6,
                "position at t = {t} s must match the Translational6 read"
            );
            assert_eq!(
                v_rigid, v_t6,
                "velocity at t = {t} s must match the Translational6 read"
            );
        }
        // Sanity: the off-knot Hermite read tracks the analytic orbit.
        let (r_true, v_true, _) = circular_state(123.4);
        let (r, v) = rigid.state_at(123.4).unwrap();
        for k in 0..3 {
            assert!(
                (r[k] - r_true[k]).abs() < 1.0e-3,
                "position component {k} drifts from the analytic orbit"
            );
            assert!(
                (v[k] - v_true[k]).abs() < 1.0e-6,
                "velocity component {k} drifts from the analytic orbit"
            );
        }
        // The LVLH attitude source consumes the same translational reads.
        let q_rigid = rigid.attitude_at(123.4).expect("rigid attitude evaluates");
        let q_t6 = translational.attitude_at(123.4).expect("t6 attitude");
        assert_eq!(q_rigid, q_t6);
    }

    #[test]
    fn attitude_only_rigid_body_layout_is_rejected_at_construction() {
        let layout = crate::runtime::rigid_body_layout::RigidBodyLayout::new(false, false, 0, 0)
            .expect("attitude-only layout builds");
        let dim = layout.dim();
        let times = vec![0.0, 60.0];
        let mut states = Vec::with_capacity(dim * times.len());
        for _ in &times {
            states.extend_from_slice(&QUAT_IDENTITY);
            states.extend_from_slice(&[0.0; 3]);
        }
        let trajectory = Arc::new(
            Trajectory::new(
                times,
                states,
                dim,
                Frame::body_j2000("earth"),
                UnitSystem::DimensionalKm,
                TrajectoryMetadata {
                    epoch_et: None,
                    state_layout: StateLayout::RigidBody(layout),
                    accepted_steps: 0,
                    rejected_steps: 0,
                },
                None,
            )
            .expect("attitude-only trajectory builds"),
        );
        let err = TrajectoryTargetEphemeris::new(
            trajectory,
            TargetAttitudeSource::Scripted(ScriptedAttitudeMode::InertialHold {
                q_bi: QUAT_IDENTITY,
            }),
            None,
        )
        .expect_err("attitude-only layouts carry no translational block");
        assert!(
            err.to_string().contains("attitude-only"),
            "error must name the attitude-only constraint: {err}"
        );
    }

    #[test]
    fn inertial_hold_rejects_non_unit_quaternion_and_holds_attitude() {
        let bad = TrajectoryTargetEphemeris::new(
            circular_trajectory(60.0, 600.0),
            TargetAttitudeSource::Scripted(ScriptedAttitudeMode::InertialHold {
                q_bi: [1.0, 0.5, 0.0, 0.0],
            }),
            None,
        );
        assert!(matches!(bad, Err(LeibnizError::Validation(_))));

        let q_held = quat_from_axis_angle([0.0, 1.0, 0.0], 0.3).unwrap();
        let eph = TrajectoryTargetEphemeris::new(
            circular_trajectory(60.0, 600.0),
            TargetAttitudeSource::Scripted(ScriptedAttitudeMode::InertialHold { q_bi: q_held }),
            None,
        )
        .expect("unit InertialHold builds");
        for t in [0.0, 123.4, 600.0] {
            assert_eq!(eph.attitude_at(t).unwrap(), q_held);
            assert_eq!(eph.angular_rate_at(t).unwrap(), [0.0, 0.0, 0.0]);
        }
    }

    #[test]
    fn spin_mode_rejects_bad_axis_rate_and_reference_quat() {
        let trajectory = circular_trajectory(60.0, 600.0);
        let cases: Vec<ScriptedAttitudeMode> = vec![
            ScriptedAttitudeMode::Spin {
                q0_bi: QUAT_IDENTITY,
                axis_b: [0.0, 0.0, 2.0], // not unit
                rate_rad_s: 0.1,
                t0_s: 0.0,
            },
            ScriptedAttitudeMode::Spin {
                q0_bi: QUAT_IDENTITY,
                axis_b: [0.0, 0.0, 1.0],
                rate_rad_s: f64::NAN,
                t0_s: 0.0,
            },
            ScriptedAttitudeMode::Spin {
                q0_bi: QUAT_IDENTITY,
                axis_b: [0.0, 0.0, 1.0],
                rate_rad_s: 0.1,
                t0_s: f64::INFINITY,
            },
            ScriptedAttitudeMode::Spin {
                q0_bi: [0.9, 0.0, 0.0, 0.0], // not unit
                axis_b: [0.0, 0.0, 1.0],
                rate_rad_s: 0.1,
                t0_s: 0.0,
            },
        ];
        for (i, mode) in cases.into_iter().enumerate() {
            let result = TrajectoryTargetEphemeris::new(
                Arc::clone(&trajectory),
                TargetAttitudeSource::Scripted(mode),
                None,
            );
            assert!(
                matches!(result, Err(LeibnizError::Validation(_))),
                "spin validation case {i} must be rejected",
            );
        }
    }

    #[test]
    fn recorded_source_rejects_malformed_inputs() {
        let q = QUAT_IDENTITY;
        let w = [0.0, 0.0, 0.0];
        // Mismatched lengths.
        assert!(matches!(
            RecordedAttitudeSource::new(vec![0.0, 1.0], vec![q], vec![w, w]),
            Err(LeibnizError::Validation(_)),
        ));
        // Empty.
        assert!(matches!(
            RecordedAttitudeSource::new(vec![], vec![], vec![]),
            Err(LeibnizError::Validation(_)),
        ));
        // Non-increasing times.
        assert!(matches!(
            RecordedAttitudeSource::new(vec![0.0, 0.0], vec![q, q], vec![w, w]),
            Err(LeibnizError::Validation(_)),
        ));
        // Non-finite time.
        assert!(matches!(
            RecordedAttitudeSource::new(vec![0.0, f64::NAN], vec![q, q], vec![w, w]),
            Err(LeibnizError::Validation(_)),
        ));
        // Non-unit quaternion.
        assert!(matches!(
            RecordedAttitudeSource::new(vec![0.0], vec![[0.5, 0.0, 0.0, 0.0]], vec![w]),
            Err(LeibnizError::Validation(_)),
        ));
        // Non-finite rate.
        assert!(matches!(
            RecordedAttitudeSource::new(vec![0.0], vec![q], vec![[f64::NAN, 0.0, 0.0]]),
            Err(LeibnizError::Validation(_)),
        ));
    }

    #[test]
    fn recorded_source_pre_canonicalizes_the_sign_chain() {
        let q0 = QUAT_IDENTITY;
        let q1 = quat_from_axis_angle([1.0, 0.0, 0.0], 0.4).unwrap();
        let q1_flipped = [-q1[0], -q1[1], -q1[2], -q1[3]];
        let source = RecordedAttitudeSource::new(
            vec![0.0, 10.0],
            vec![q0, q1_flipped],
            vec![[0.0; 3], [0.0; 3]],
        )
        .expect("sign-flipped chain builds");
        // The stored knot must have been sign-fixed onto the q0 hemisphere.
        assert_eq!(source.attitude_at(10.0).unwrap(), q1);
    }

    #[test]
    fn lvlh_hold_rejects_degenerate_orbit_geometry() {
        // Rectilinear "orbit": velocity parallel to position -> |r x v| = 0.
        let times = vec![0.0, 60.0];
        let mut states = Vec::new();
        for &t in &times {
            let r = [7000.0 + t, 0.0, 0.0];
            let v = [1.0, 0.0, 0.0];
            states.extend_from_slice(&r);
            states.extend_from_slice(&v);
        }
        let trajectory = Arc::new(
            Trajectory::new(
                times,
                states,
                6,
                Frame::body_j2000("earth"),
                UnitSystem::DimensionalKm,
                TrajectoryMetadata {
                    epoch_et: None,
                    state_layout: StateLayout::Translational6,
                    accepted_steps: 0,
                    rejected_steps: 0,
                },
                None,
            )
            .unwrap(),
        );
        let eph = TrajectoryTargetEphemeris::new(
            trajectory,
            TargetAttitudeSource::Scripted(ScriptedAttitudeMode::LvlhHold),
            None,
        )
        .expect("construction succeeds; degeneracy is a per-time property");
        assert!(matches!(
            eph.attitude_at(30.0),
            Err(LeibnizError::Validation(_)),
        ));
        assert!(matches!(
            eph.angular_rate_at(30.0),
            Err(LeibnizError::Validation(_)),
        ));
    }

    #[test]
    fn sun_point_rejects_parallel_boresight_and_reference() {
        let sun: SunPositionFn = Arc::new(|_t| Ok([1.5e8, 0.0, 0.0]));
        let result = TrajectoryTargetEphemeris::new(
            circular_trajectory(60.0, 600.0),
            TargetAttitudeSource::Scripted(ScriptedAttitudeMode::SunPoint {
                boresight_b: [1.0, 0.0, 0.0],
                reference_b: [-1.0, 0.0, 0.0],
                sun_position_km: sun,
            }),
            None,
        );
        assert!(matches!(result, Err(LeibnizError::Validation(_))));
    }

    #[test]
    fn debug_impls_print_variant_names_only() {
        let sun: SunPositionFn = Arc::new(|_t| Ok([1.5e8, 0.0, 0.0]));
        let mode = ScriptedAttitudeMode::SunPoint {
            boresight_b: [1.0, 0.0, 0.0],
            reference_b: [0.0, 0.0, 1.0],
            sun_position_km: sun,
        };
        assert_eq!(format!("{mode:?}"), "SunPoint");
        assert_eq!(format!("{:?}", ScriptedAttitudeMode::LvlhHold), "LvlhHold");
        let source = TargetAttitudeSource::Scripted(ScriptedAttitudeMode::LvlhHold);
        assert_eq!(format!("{source:?}"), "Scripted(LvlhHold)");
    }

    #[test]
    fn docking_port_round_trips_through_the_ephemeris() {
        let port = DockingPort::new(
            "v-bar-port",
            [0.0, 1.2, 0.0],
            [0.0, 1.0, 0.0],
            [1.0, 0.0, 0.0],
        )
        .unwrap();
        let eph = TrajectoryTargetEphemeris::new(
            circular_trajectory(60.0, 600.0),
            TargetAttitudeSource::Scripted(ScriptedAttitudeMode::LvlhHold),
            Some(port.clone()),
        )
        .unwrap();
        assert_eq!(eph.docking_port(), Some(&port));
        assert_eq!(lvlh_ephemeris().docking_port(), None);
    }
}
