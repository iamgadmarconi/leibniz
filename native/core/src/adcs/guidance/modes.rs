//! Guidance mode implementations and the mode registry (M4; C9 adds the
//! antenna-align and closed-loop tracking modes).
//!
//! FROZEN quaternion convention: scalar-first Hamilton `[qw, qx, qy, qz]`,
//! body-to-inertial, home `math/numerics/quaternion.rs`.
//!
//! C9 closed-loop coupling: [`GroundStationTrack`] and [`TargetTrack`]
//! point a body antenna boresight at a MOVING inertial target supplied by
//! the [`super::GuidanceTargetQuery`] facet on [`GuidanceContext`] (the C9 env
//! extension); [`AntennaAlign`] is the fixed-inertial-direction sibling.
//! The ADCS `AocsEnvironment` (M5/M6) subsumes the facet when it lands —
//! coordinate rather than fork a second target query.

use super::{AttitudeGuidance, AttitudeReference, GuidanceContext};
use crate::{
    environment::frames::rsw_basis_from_rv,
    math::numerics::{
        math::{
            cross3, dot3, is_finite_vec3, mul_mat3_vec3, norm3, normalize3, scale3, sub3,
            transpose3,
        },
        quaternion::{
            QUAT_IDENTITY, Quat, quat_canonicalize, quat_from_axis_angle, quat_from_dcm, quat_norm,
            quat_normalize, quat_rotate_inv,
        },
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Maximum allowed deviation of a configured quaternion norm from unity.
const UNIT_QUAT_TOL: f64 = 1e-9;

/// Maximum allowed deviation of a configured direction-vector norm from
/// unity.
const UNIT_VEC_TOL: f64 = 1e-9;

/// Below this cross-product norm a boresight/target pair is treated as
/// exactly (anti)parallel by the shortest-rotation construction.
const PARALLEL_SIN_TOL: f64 = 1e-12;

/// Below this spacecraft-to-target separation (km) no tracking line of
/// sight can be derived and the C9 tracking modes fail loudly (guidance
/// never silently holds identity attitude).
const TRACK_RANGE_DEGENERATE_KM: f64 = 1e-6;

/// FROZEN deterministic shortest rotation taking the unit vector `from`
/// onto the unit vector `to`, canonicalized by the caller. With
/// `c = dot3(from, to)`, `axis = cross3(from, to)`:
///
/// - `norm3(axis) > PARALLEL_SIN_TOL`: rotate about the unit axis by
///   `atan2(norm3(axis), c)`;
/// - parallel (`c > 0`): identity;
/// - antiparallel: rotate by pi about the deterministic perpendicular
///   `unit(cross3(from, e))`, `e` the standard basis vector along the
///   smallest `|from|` component (ties broken by lowest index).
///
/// Single home for the construction: [`AntennaAlign`] (fixed target) and
/// the C9 tracking modes (moving target) share it, so the pointing
/// solution is identical across modes for identical directions. Both
/// inputs must be exactly unit (the constructors normalize); then this
/// never errors in practice.
fn shortest_rotation_quat(from: [f64; 3], to: [f64; 3]) -> LeibnizResult<Quat> {
    let c = dot3(from, to);
    let axis = cross3(from, to);
    let sin_angle = norm3(axis);

    if sin_angle > PARALLEL_SIN_TOL {
        // `quat_from_axis_angle` normalizes the axis internally, so this
        // is exactly the unit-axis rotation of the frozen form.
        quat_from_axis_angle(axis, sin_angle.atan2(c))
    } else if c > 0.0 {
        Ok(QUAT_IDENTITY)
    } else {
        // Antiparallel: pi about the deterministic perpendicular axis.
        // `from` is exactly unit, so its smallest |component| is at most
        // 1/sqrt(3) and the cross product below is never degenerate.
        let mut min_index = 0;
        for i in 1..3 {
            if from[i].abs() < from[min_index].abs() {
                min_index = i;
            }
        }
        let mut e = [0.0; 3];
        e[min_index] = 1.0;
        quat_from_axis_angle(cross3(from, e), std::f64::consts::PI)
    }
}

/// Reject a configured quaternion that is non-finite or deviates from unit
/// norm by more than [`UNIT_QUAT_TOL`].
fn require_unit_quat(q: [f64; 4], label: &str) -> LeibnizResult<()> {
    if !q.iter().all(|component| component.is_finite()) {
        return Err(LeibnizError::validation(format!(
            "{label} quaternion components must be finite"
        )));
    }
    if (quat_norm(q) - 1.0).abs() > UNIT_QUAT_TOL {
        return Err(LeibnizError::validation(format!(
            "{label} quaternion must have unit norm within {UNIT_QUAT_TOL:e}"
        )));
    }
    Ok(())
}

/// Reject a configured direction vector that is non-finite or deviates from
/// unit norm by more than [`UNIT_VEC_TOL`]; returns the exactly normalized
/// vector (quat-home style: normalize AFTER the tolerance check so
/// downstream math is exactly unit).
fn require_unit_vec3(v: [f64; 3], label: &str) -> LeibnizResult<[f64; 3]> {
    if !is_finite_vec3(v) {
        return Err(LeibnizError::validation(format!(
            "{label} components must be finite, got {v:?}"
        )));
    }
    let norm = norm3(v);
    if (norm - 1.0).abs() > UNIT_VEC_TOL {
        return Err(LeibnizError::validation(format!(
            "{label} must be a unit vector within {UNIT_VEC_TOL:e}, got norm {norm}"
        )));
    }
    normalize3(v)
        .ok_or_else(|| LeibnizError::validation(format!("{label} norm {norm} is degenerate")))
}

/// Inertial-hold guidance: a fixed reference-to-inertial quaternion.
/// Internal representation is owned by the adcs-guidance package.
pub struct InertialHold {
    /// Canonicalized, normalized reference-to-inertial quaternion.
    q_ri: Quat,
}

impl InertialHold {
    /// New inertial hold at the given reference-to-inertial quaternion
    /// (scalar-first Hamilton `[qw, qx, qy, qz]`).
    ///
    /// Rejects non-finite components and norms deviating from 1 by more
    /// than 1e-9; stores `quat_canonicalize(quat_normalize(q))`.
    pub fn new(q_ri: [f64; 4]) -> LeibnizResult<Self> {
        require_unit_quat(q_ri, "inertial hold")?;
        let normalized = quat_normalize(q_ri).ok_or_else(|| {
            LeibnizError::validation("inertial hold quaternion norm is degenerate")
        })?;
        Ok(Self {
            q_ri: quat_canonicalize(normalized),
        })
    }
}

impl AttitudeGuidance for InertialHold {
    fn mode_id(&self) -> &'static str {
        "inertial_hold"
    }

    fn reference(&self, _ctx: &GuidanceContext<'_>) -> LeibnizResult<AttitudeReference> {
        Ok(AttitudeReference {
            q_ri: self.q_ri,
            omega_ref_b_rad_s: [0.0; 3],
            alpha_ref_b_rad_s2: [0.0; 3],
        })
    }
}

/// LVLH-hold guidance: track the local-vertical/local-horizontal frame of
/// the reference orbit. Internal representation is owned by the
/// adcs-guidance package.
///
/// FROZEN M4 LVLH attitude convention: desired body axes coincide with the
/// RSW triad — body x along R_hat (radial out), body y along S_hat
/// (along-track), body z along W_hat (orbit normal).
pub struct LvlhHold;

impl LvlhHold {
    /// New LVLH hold.
    #[allow(clippy::new_without_default)] // Package-owned internals; construction stays explicit.
    pub fn new() -> Self {
        Self
    }
}

impl AttitudeGuidance for LvlhHold {
    fn mode_id(&self) -> &'static str {
        "lvlh_hold"
    }

    fn reference(&self, ctx: &GuidanceContext<'_>) -> LeibnizResult<AttitudeReference> {
        let r = ctx.orbit_r_i_km;
        let v = ctx.orbit_v_i_km_s;

        // Guard degenerate geometry FIRST: `rsw_basis_from_rv` silently
        // returns identity rows on degenerate input, and guidance must not
        // silently hold identity attitude (mirrors the ReferenceOrbit
        // rejection philosophy).
        if !is_finite_vec3(r) || !is_finite_vec3(v) {
            return Err(LeibnizError::validation(
                "LVLH guidance requires finite orbit position and velocity",
            ));
        }
        if norm3(r) <= 1e-6 {
            return Err(LeibnizError::validation(
                "LVLH guidance rejects a degenerate orbit radius (|r| <= 1e-6 km)",
            ));
        }
        let h_i = cross3(r, v);
        if norm3(h_i) <= 1e-12 {
            return Err(LeibnizError::validation(
                "LVLH guidance rejects rectilinear geometry (|r x v| <= 1e-12 km^2/s)",
            ));
        }

        // Rows of `basis` are [R_hat, S_hat, W_hat] in inertial axes; the
        // columns of C_BI are the desired body axes in inertial axes.
        let basis = rsw_basis_from_rv(r, v);
        let c_bi = transpose3(basis);
        let q_ri = quat_canonicalize(quat_from_dcm(c_bi)?);

        // Named no-conversion point: omega_I = (r x v) / (r . r) with r in
        // km and v in km/s has units km^2/s over km^2, which is rad/s
        // exactly. Expressed in reference axes; for exact Kepler motion
        // this is [0, 0, h / r^2].
        let omega_i_rad_s = scale3(h_i, 1.0 / dot3(r, r));
        let omega_ref_b_rad_s = mul_mat3_vec3(basis, omega_i_rad_s);

        Ok(AttitudeReference {
            q_ri,
            omega_ref_b_rad_s,
            // Circular-orbit assumption: the elliptic LVLH rate change is
            // absorbed by feedback until M6 slew shaping.
            alpha_ref_b_rad_s2: [0.0; 3],
        })
    }
}

/// Antenna-align guidance (C9): hold an attitude that points a body-frame
/// antenna boresight along a fixed inertial direction. Internal
/// representation is owned by the c9-antenna-align package.
///
/// The reference is the FROZEN deterministic shortest rotation taking the
/// boresight onto the target direction; the roll about the boresight is
/// pinned by that shortest-rotation choice (deterministic, not physically
/// constrained).
pub struct AntennaAlign {
    /// Antenna boresight direction in the body frame, exactly unit.
    boresight_b: [f64; 3],
    /// Target direction in inertial axes, exactly unit.
    target_dir_i: [f64; 3],
}

impl AntennaAlign {
    /// New antenna-align mode pointing `boresight_b` (body frame) along
    /// `target_dir_i` (inertial axes).
    ///
    /// Both vectors must be finite and unit within [`UNIT_VEC_TOL`]; both
    /// are stored normalized (quat-home style: normalize after the
    /// tolerance check so downstream math is exactly unit). Degenerate
    /// input is rejected explicitly here — guidance never silently holds
    /// identity attitude.
    pub fn new(boresight_b: [f64; 3], target_dir_i: [f64; 3]) -> LeibnizResult<Self> {
        Ok(Self {
            boresight_b: require_unit_vec3(boresight_b, "antenna align boresight_b")?,
            target_dir_i: require_unit_vec3(target_dir_i, "antenna align target_dir_i")?,
        })
    }
}

impl AttitudeGuidance for AntennaAlign {
    fn mode_id(&self) -> &'static str {
        "antenna_align"
    }

    /// FROZEN deterministic shortest rotation taking `boresight_b` onto
    /// `target_dir_i` (single home [`shortest_rotation_quat`]),
    /// canonicalized.
    ///
    /// The target is inertially fixed, so the orbit state is ignored and
    /// the reference rates are zero. The result is constant across ticks
    /// and calls — bit-stable (a test asserts `to_bits` equality). The
    /// roll about the boresight is pinned by the shortest-rotation choice
    /// (deterministic, not physically constrained). Construction rejects
    /// every degenerate input, so this never errors in practice.
    fn reference(&self, _ctx: &GuidanceContext<'_>) -> LeibnizResult<AttitudeReference> {
        let q_raw = shortest_rotation_quat(self.boresight_b, self.target_dir_i)?;
        Ok(AttitudeReference {
            q_ri: quat_canonicalize(q_raw),
            omega_ref_b_rad_s: [0.0; 3],
            alpha_ref_b_rad_s2: [0.0; 3],
        })
    }
}

/// Shared C9 tracking-mode core: point a body-frame antenna boresight at
/// a MOVING inertial target supplied by the [`super::GuidanceTargetQuery`] facet
/// of the [`GuidanceContext`] (the C9 env extension).
///
/// [`GroundStationTrack`] and [`TargetTrack`] are thin wrappers: the
/// pointing construction is identical, only the mode identity and the
/// semantic of the tracked id differ (a rotating-Earth ground station vs
/// a generic moving target).
struct TrackTargetCore {
    /// Id of the tracked target, resolved through the context facet.
    target_id: String,
    /// Antenna boresight direction in the body frame, exactly unit.
    boresight_b: [f64; 3],
    /// Human-readable mode label for validation messages.
    label: &'static str,
}

impl TrackTargetCore {
    /// New tracking core; `boresight_b` must be finite and unit within
    /// [`UNIT_VEC_TOL`] (stored exactly normalized, quat-home style) and
    /// `target_id` must be non-empty.
    fn new(target_id: &str, boresight_b: [f64; 3], label: &'static str) -> LeibnizResult<Self> {
        if target_id.is_empty() {
            return Err(LeibnizError::validation(format!(
                "{label} target id must be non-empty"
            )));
        }
        Ok(Self {
            target_id: target_id.to_string(),
            boresight_b: require_unit_vec3(boresight_b, &format!("{label} boresight_b"))?,
            label,
        })
    }

    /// Tracking reference at the context time.
    ///
    /// FROZEN construction: with `d = target_r_i - orbit_r_i` (km) the
    /// line-of-sight direction is `u = d / |d|`; `q_ri` is the FROZEN
    /// deterministic shortest rotation taking `boresight_b` onto `u`
    /// (single home [`shortest_rotation_quat`], the same construction as
    /// [`AntennaAlign`]), canonicalized. The reference rate is the exact
    /// line-of-sight angular velocity: with `d_dot = target_v_i -
    /// orbit_v_i` (km/s), `u_dot = (d_dot - u (u . d_dot)) / |d|` and
    /// `omega_los_i = u x u_dot` — a named no-conversion point: km/s over
    /// km is 1/s, which is rad/s exactly. Expressed in reference axes via
    /// `quat_rotate_inv(q_ri, omega_los_i)` (the LVLH convention).
    ///
    /// Approximations mirroring the M4 LVLH note: the roll rate about the
    /// boresight pinned by the shortest-rotation parametrization and the
    /// line-of-sight angular acceleration are absorbed by feedback until
    /// M6 slew shaping (`alpha_ref_b_rad_s2` stays zero; `omega_los_i` is
    /// perpendicular to the boresight by construction).
    ///
    /// Failure semantics (guidance never silently holds identity): a
    /// context without the target facet, a facet error, non-finite target
    /// kinematics, non-finite orbit state, or a separation at or below
    /// [`TRACK_RANGE_DEGENERATE_KM`] all fail loudly with validation
    /// errors naming the mode.
    fn reference(&self, ctx: &GuidanceContext<'_>) -> LeibnizResult<AttitudeReference> {
        let label = self.label;
        let Some(targets) = ctx.targets else {
            return Err(LeibnizError::validation(format!(
                "{label} guidance requires the GuidanceContext targets facet (the C9 \
                 GuidanceTargetQuery env extension); none was supplied"
            )));
        };
        let (target_r_i_km, target_v_i_km_s) = targets.target_state_i(&self.target_id, ctx.t_s)?;
        if !is_finite_vec3(target_r_i_km) || !is_finite_vec3(target_v_i_km_s) {
            return Err(LeibnizError::validation(format!(
                "{label} guidance: target '{}' state at t = {} s is non-finite \
                 (r = {target_r_i_km:?} km, v = {target_v_i_km_s:?} km/s)",
                self.target_id, ctx.t_s,
            )));
        }
        if !is_finite_vec3(ctx.orbit_r_i_km) || !is_finite_vec3(ctx.orbit_v_i_km_s) {
            return Err(LeibnizError::validation(format!(
                "{label} guidance requires finite orbit position and velocity"
            )));
        }

        let d_km = sub3(target_r_i_km, ctx.orbit_r_i_km);
        let range_km = norm3(d_km);
        if range_km <= TRACK_RANGE_DEGENERATE_KM {
            return Err(LeibnizError::validation(format!(
                "{label} guidance: spacecraft-to-target separation {range_km} km at t = {} s \
                 is degenerate (<= {TRACK_RANGE_DEGENERATE_KM} km): no line of sight exists",
                ctx.t_s,
            )));
        }
        let u = scale3(d_km, 1.0 / range_km);
        let q_ri = quat_canonicalize(shortest_rotation_quat(self.boresight_b, u)?);

        // Named no-conversion point: (km/s) / km = 1/s = rad/s exactly.
        let d_dot_km_s = sub3(target_v_i_km_s, ctx.orbit_v_i_km_s);
        let u_dot = scale3(
            sub3(d_dot_km_s, scale3(u, dot3(u, d_dot_km_s))),
            1.0 / range_km,
        );
        let omega_los_i_rad_s = cross3(u, u_dot);
        let omega_ref_b_rad_s = quat_rotate_inv(q_ri, omega_los_i_rad_s);

        Ok(AttitudeReference {
            q_ri,
            omega_ref_b_rad_s,
            // Line-of-sight angular acceleration and the shortest-rotation
            // roll rate are absorbed by feedback until M6 slew shaping.
            alpha_ref_b_rad_s2: [0.0; 3],
        })
    }
}

/// Ground-station-track guidance (C9 closed-loop): point a body-frame
/// antenna boresight at a rotating-Earth ground station whose inertial
/// kinematics come from the [`super::GuidanceTargetQuery`] facet of the context
/// (the C9 `GuidanceContext` env extension). Internal representation is
/// owned by the c9-guidance-track package.
pub struct GroundStationTrack {
    core: TrackTargetCore,
}

impl GroundStationTrack {
    /// New ground-station-track mode pointing `boresight_b` (body frame)
    /// at the station identified by `station_id` in the context facet.
    ///
    /// `boresight_b` must be finite and unit within [`UNIT_VEC_TOL`]
    /// (stored exactly normalized); `station_id` must be non-empty.
    pub fn new(station_id: &str, boresight_b: [f64; 3]) -> LeibnizResult<Self> {
        Ok(Self {
            core: TrackTargetCore::new(station_id, boresight_b, "ground station track")?,
        })
    }
}

impl AttitudeGuidance for GroundStationTrack {
    fn mode_id(&self) -> &'static str {
        "ground_station_track"
    }

    /// The shared C9 tracking reference (see [`TrackTargetCore`]).
    fn reference(&self, ctx: &GuidanceContext<'_>) -> LeibnizResult<AttitudeReference> {
        self.core.reference(ctx)
    }
}

/// Target-track guidance (C9 closed-loop): point a body-frame antenna
/// boresight at a generic moving inertial target (e.g. another
/// spacecraft) whose kinematics come from the [`super::GuidanceTargetQuery`]
/// facet of the context. Internal representation is owned by the
/// c9-guidance-track package.
pub struct TargetTrack {
    core: TrackTargetCore,
}

impl TargetTrack {
    /// New target-track mode pointing `boresight_b` (body frame) at the
    /// target identified by `target_id` in the context facet.
    ///
    /// `boresight_b` must be finite and unit within [`UNIT_VEC_TOL`]
    /// (stored exactly normalized); `target_id` must be non-empty.
    pub fn new(target_id: &str, boresight_b: [f64; 3]) -> LeibnizResult<Self> {
        Ok(Self {
            core: TrackTargetCore::new(target_id, boresight_b, "target track")?,
        })
    }
}

impl AttitudeGuidance for TargetTrack {
    fn mode_id(&self) -> &'static str {
        "target_track"
    }

    /// The shared C9 tracking reference (see [`TrackTargetCore`]).
    fn reference(&self, ctx: &GuidanceContext<'_>) -> LeibnizResult<AttitudeReference> {
        self.core.reference(ctx)
    }
}

/// Declarative guidance mode configuration (frozen inter-package contract).
#[derive(Debug, Clone)]
pub enum GuidanceModeConfig {
    /// Hold a fixed reference-to-inertial quaternion, scalar-first Hamilton.
    InertialHold { q_ri: [f64; 4] },
    /// Track the LVLH frame of the reference orbit.
    LvlhHold,
    /// Align a body-frame antenna boresight with a fixed inertial
    /// direction (C9).
    AntennaAlign {
        /// Antenna boresight direction in the body frame.
        boresight_b: [f64; 3],
        /// Target direction in inertial axes.
        target_dir_i: [f64; 3],
    },
    /// Track a rotating-Earth ground station (C9 closed-loop): point a
    /// body-frame antenna boresight at the station's inertial position
    /// from the `GuidanceContext` targets facet.
    GroundStationTrack {
        /// Station id resolved through the context targets facet.
        station_id: String,
        /// Antenna boresight direction in the body frame.
        boresight_b: [f64; 3],
    },
    /// Track a generic moving inertial target (C9 closed-loop): point a
    /// body-frame antenna boresight at the target's inertial position
    /// from the `GuidanceContext` targets facet.
    TargetTrack {
        /// Target id resolved through the context targets facet.
        target_id: String,
        /// Antenna boresight direction in the body frame.
        boresight_b: [f64; 3],
    },
}

impl GuidanceModeConfig {
    /// Structural validation of the mode configuration.
    pub fn validate(&self) -> LeibnizResult<()> {
        match self {
            GuidanceModeConfig::InertialHold { q_ri } => {
                require_unit_quat(*q_ri, "inertial hold config")
            }
            GuidanceModeConfig::LvlhHold => Ok(()),
            GuidanceModeConfig::AntennaAlign {
                boresight_b,
                target_dir_i,
            } => {
                // Single validation source: construct-and-discard, matching
                // how `GuidanceModeRegistry::build` re-validates.
                AntennaAlign::new(*boresight_b, *target_dir_i)?;
                Ok(())
            }
            GuidanceModeConfig::GroundStationTrack {
                station_id,
                boresight_b,
            } => {
                GroundStationTrack::new(station_id, *boresight_b)?;
                Ok(())
            }
            GuidanceModeConfig::TargetTrack {
                target_id,
                boresight_b,
            } => {
                TargetTrack::new(target_id, *boresight_b)?;
                Ok(())
            }
        }
    }

    /// `true` iff this mode queries the `GuidanceContext` targets facet
    /// (the C9 env extension): the closed-loop tracking modes. Used by the
    /// simulation request boundary to reject a tracking timeline without a
    /// facet BEFORE the first tick fails. Compile-checked match with no
    /// wildcard arm: a new variant must decide its facet dependency at
    /// compile time.
    pub fn requires_target_facet(&self) -> bool {
        match self {
            GuidanceModeConfig::InertialHold { .. }
            | GuidanceModeConfig::LvlhHold
            | GuidanceModeConfig::AntennaAlign { .. } => false,
            GuidanceModeConfig::GroundStationTrack { .. }
            | GuidanceModeConfig::TargetTrack { .. } => true,
        }
    }
}

/// Closed-set guidance mode registry: config in, boxed mode out.
pub struct GuidanceModeRegistry;

impl GuidanceModeRegistry {
    /// Build the guidance mode for a validated configuration.
    ///
    /// Compile-checked match with no wildcard arm: a new
    /// [`GuidanceModeConfig`] variant must not compile until it gets an arm
    /// (mirrors `build_torque_models`).
    pub fn build(config: &GuidanceModeConfig) -> LeibnizResult<Box<dyn AttitudeGuidance>> {
        match config {
            GuidanceModeConfig::InertialHold { q_ri } => Ok(Box::new(InertialHold::new(*q_ri)?)),
            GuidanceModeConfig::LvlhHold => Ok(Box::new(LvlhHold::new())),
            GuidanceModeConfig::AntennaAlign {
                boresight_b,
                target_dir_i,
            } => Ok(Box::new(AntennaAlign::new(*boresight_b, *target_dir_i)?)),
            GuidanceModeConfig::GroundStationTrack {
                station_id,
                boresight_b,
            } => Ok(Box::new(GroundStationTrack::new(station_id, *boresight_b)?)),
            GuidanceModeConfig::TargetTrack {
                target_id,
                boresight_b,
            } => Ok(Box::new(TargetTrack::new(target_id, *boresight_b)?)),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        adcs::estimation::NavigationState,
        math::numerics::quaternion::{quat_rotate, quat_to_dcm},
    };

    const MU_EARTH_KM3_S2: f64 = 398600.4418;

    fn nav_stub() -> NavigationState {
        NavigationState {
            t_s: 0.0,
            q_bi: QUAT_IDENTITY,
            omega_b_rad_s: [0.0; 3],
        }
    }

    fn guidance_ctx<'a>(
        nav: &'a NavigationState,
        t_s: f64,
        r_km: [f64; 3],
        v_km_s: [f64; 3],
    ) -> GuidanceContext<'a> {
        GuidanceContext {
            t_s,
            nav,
            orbit_r_i_km: r_km,
            orbit_v_i_km_s: v_km_s,
            targets: None,
        }
    }

    fn circular_orbit_rv() -> ([f64; 3], [f64; 3]) {
        let radius_km = 7000.0;
        (
            [radius_km, 0.0, 0.0],
            [0.0, (MU_EARTH_KM3_S2 / radius_km).sqrt(), 0.0],
        )
    }

    fn assert_validation_names_lvlh(result: LeibnizResult<AttitudeReference>, case: &str) {
        match result {
            Err(LeibnizError::Validation(message)) => {
                assert!(
                    message.contains("LVLH"),
                    "{case}: validation message must name LVLH, got: {message}"
                );
            }
            Err(other) => panic!("{case}: expected a validation error, got {other:?}"),
            Ok(_) => panic!("{case}: expected an error, got a reference"),
        }
    }

    #[test]
    fn lvlh_circular_orbit_matches_closed_form() {
        let (r_km, v_km_s) = circular_orbit_rv();
        let nav = nav_stub();
        let ctx = guidance_ctx(&nav, 0.0, r_km, v_km_s);

        let reference = LvlhHold::new().reference(&ctx).expect("circular LVLH");

        for (i, (actual, expected)) in reference.q_ri.iter().zip(QUAT_IDENTITY.iter()).enumerate() {
            assert!(
                (actual - expected).abs() <= 1e-12,
                "q_ri[{i}] = {actual} must match identity within 1e-12"
            );
        }

        let n_rad_s = (MU_EARTH_KM3_S2 / 7000.0_f64.powi(3)).sqrt();
        let expected_omega = [0.0, 0.0, n_rad_s];
        for (i, (&actual, &expected)) in reference
            .omega_ref_b_rad_s
            .iter()
            .zip(expected_omega.iter())
            .enumerate()
        {
            let tol = 1e-12 * expected.abs().max(1e-3);
            assert!(
                (actual - expected).abs() <= tol,
                "omega_ref_b[{i}] = {actual} must match {expected} within relative 1e-12"
            );
        }
        // Sanity: mean motion is about 1.0780e-3 rad/s for a 7000 km orbit.
        assert!((n_rad_s - 1.0780e-3).abs() < 1e-6);

        assert_eq!(reference.alpha_ref_b_rad_s2, [0.0; 3]);
    }

    #[test]
    fn lvlh_generic_state_matches_rsw_oracle() {
        let r_km = [6500.0, 2500.0, -1200.0];
        let v_km_s = [-2.1, 6.8, 1.3];
        let nav = nav_stub();
        let ctx = guidance_ctx(&nav, 0.0, r_km, v_km_s);

        let reference = LvlhHold::new().reference(&ctx).expect("generic LVLH");

        assert!(
            (quat_norm(reference.q_ri) - 1.0).abs() <= 1e-12,
            "q_ri must be unit within 1e-12"
        );

        let basis = rsw_basis_from_rv(r_km, v_km_s);
        let expected_c_bi = transpose3(basis);
        let actual_c_bi = quat_to_dcm(reference.q_ri);
        for row in 0..3 {
            for col in 0..3 {
                assert!(
                    (actual_c_bi[row][col] - expected_c_bi[row][col]).abs() <= 1e-12,
                    "C_BI[{row}][{col}] mismatch beyond 1e-12"
                );
            }
        }

        let expected_omega =
            mul_mat3_vec3(basis, scale3(cross3(r_km, v_km_s), 1.0 / dot3(r_km, r_km)));
        for (i, (&actual, &expected)) in reference
            .omega_ref_b_rad_s
            .iter()
            .zip(expected_omega.iter())
            .enumerate()
        {
            assert!(
                (actual - expected).abs() <= 1e-15,
                "omega_ref_b[{i}] mismatch beyond 1e-15"
            );
        }
    }

    #[test]
    fn lvlh_rejects_degenerate_geometry() {
        let nav = nav_stub();
        let mode = LvlhHold::new();

        let zero_r = guidance_ctx(&nav, 0.0, [0.0; 3], [1.0, 0.0, 0.0]);
        assert_validation_names_lvlh(mode.reference(&zero_r), "zero radius");

        let r_km = [7000.0, 0.0, 0.0];
        let parallel = guidance_ctx(&nav, 0.0, r_km, scale3(r_km, 1e-3));
        assert_validation_names_lvlh(mode.reference(&parallel), "r parallel to v");

        let non_finite = guidance_ctx(&nav, 0.0, [f64::NAN, 0.0, 7000.0], [0.0, 7.5, 0.0]);
        assert_validation_names_lvlh(mode.reference(&non_finite), "non-finite radius");
    }

    #[test]
    fn inertial_hold_is_exact_and_validates() {
        let q = [0.5, 0.5, 0.5, 0.5];
        let mode = InertialHold::new(q).expect("unit quaternion");
        let nav = nav_stub();
        let (r_km, v_km_s) = circular_orbit_rv();
        let ctx = guidance_ctx(&nav, 12.5, r_km, v_km_s);

        assert_eq!(mode.mode_id(), "inertial_hold");
        let reference = mode.reference(&ctx).expect("inertial hold reference");
        for (&actual, &expected) in reference.q_ri.iter().zip(q.iter()) {
            assert_eq!(
                actual.to_bits(),
                expected.to_bits(),
                "stored quaternion must be returned bit-identically"
            );
        }
        assert_eq!(reference.omega_ref_b_rad_s, [0.0; 3]);
        assert_eq!(reference.alpha_ref_b_rad_s2, [0.0; 3]);

        assert!(matches!(
            InertialHold::new([1.01, 0.0, 0.0, 0.0]),
            Err(LeibnizError::Validation(_))
        ));
        assert!(matches!(
            InertialHold::new([f64::NAN, 0.0, 0.0, 0.0]),
            Err(LeibnizError::Validation(_))
        ));
    }

    /// Reference of an AntennaAlign mode under a context whose orbit state
    /// is irrelevant to the inertially fixed target.
    fn antenna_reference(mode: &AntennaAlign) -> AttitudeReference {
        let nav = nav_stub();
        let (r_km, v_km_s) = circular_orbit_rv();
        let ctx = guidance_ctx(&nav, 0.0, r_km, v_km_s);
        mode.reference(&ctx).expect("antenna align reference")
    }

    fn unit3(v: [f64; 3]) -> [f64; 3] {
        normalize3(v).expect("non-degenerate test vector")
    }

    #[test]
    fn antenna_align_boresight_hits_target_closed_form() {
        // 10 degrees, matching the C9 closed-loop fixture pair.
        let theta0_rad = 0.17453292519943295_f64;
        let pairs: [([f64; 3], [f64; 3]); 4] = [
            // Fixture pair: boresight +z, target 10 degrees off in the x-z
            // plane.
            ([0.0, 0.0, 1.0], [theta0_rad.sin(), 0.0, theta0_rad.cos()]),
            // Orthogonal pair.
            ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0]),
            // Generic non-orthogonal, non-axis pair.
            (unit3([0.3, -0.5, 0.8]), unit3([-0.6, 0.2, 0.4])),
            // Nearly parallel (still above the 1e-12 cross-norm branch).
            (unit3([0.0, 1e-6, 1.0]), [0.0, 0.0, 1.0]),
        ];

        for (case, &(boresight_b, target_dir_i)) in pairs.iter().enumerate() {
            let mode = AntennaAlign::new(boresight_b, target_dir_i).expect("mode builds");
            assert_eq!(mode.mode_id(), "antenna_align");
            let reference = antenna_reference(&mode);

            assert!(
                (quat_norm(reference.q_ri) - 1.0).abs() <= 1e-12,
                "case {case}: q_ri must be unit within 1e-12"
            );
            let pointed = quat_rotate(reference.q_ri, boresight_b);
            for (i, (&actual, &expected)) in pointed.iter().zip(target_dir_i.iter()).enumerate() {
                assert!(
                    (actual - expected).abs() <= 1e-12,
                    "case {case}: rotated boresight[{i}] = {actual} must match \
                     target {expected} within 1e-12"
                );
            }
            assert_eq!(reference.omega_ref_b_rad_s, [0.0; 3]);
            assert_eq!(reference.alpha_ref_b_rad_s2, [0.0; 3]);

            // Bit-stability: repeated calls return the quaternion
            // bit-identically (the reference is constant across ticks).
            let repeat = antenna_reference(&mode);
            for (i, (&first, &second)) in reference.q_ri.iter().zip(repeat.q_ri.iter()).enumerate()
            {
                assert_eq!(
                    first.to_bits(),
                    second.to_bits(),
                    "case {case}: q_ri[{i}] must be bit-identical across calls"
                );
            }
        }
    }

    #[test]
    fn antenna_align_antiparallel_deterministic() {
        let boresight_b = [0.0, 0.0, 1.0];
        let target_dir_i = [0.0, 0.0, -1.0];

        // Two separately constructed modes must produce EXACTLY the same
        // quaternion (pins the deterministic perpendicular-axis pick).
        let first = antenna_reference(
            &AntennaAlign::new(boresight_b, target_dir_i).expect("first mode builds"),
        );
        let second = antenna_reference(
            &AntennaAlign::new(boresight_b, target_dir_i).expect("second mode builds"),
        );
        for (i, (&a, &b)) in first.q_ri.iter().zip(second.q_ri.iter()).enumerate() {
            assert_eq!(
                a.to_bits(),
                b.to_bits(),
                "q_ri[{i}] must be exactly reproducible across constructions"
            );
        }

        let pointed = quat_rotate(first.q_ri, boresight_b);
        for (i, (&actual, &expected)) in pointed.iter().zip(target_dir_i.iter()).enumerate() {
            assert!(
                (actual - expected).abs() <= 1e-12,
                "antiparallel rotated boresight[{i}] = {actual} must match \
                 target {expected} within 1e-12"
            );
        }

        // Parallel case: identity, canonicalized.
        let parallel = antenna_reference(
            &AntennaAlign::new(boresight_b, boresight_b).expect("parallel mode builds"),
        );
        assert_eq!(
            parallel.q_ri, QUAT_IDENTITY,
            "parallel boresight/target must return the canonical identity"
        );
    }

    #[test]
    fn antenna_align_rejections() {
        let unit_z = [0.0, 0.0, 1.0];
        let bad_vectors: [(&str, [f64; 3]); 3] = [
            ("non-unit", [1.01, 0.0, 0.0]),
            ("zero", [0.0; 3]),
            ("NaN", [f64::NAN, 0.0, 0.0]),
        ];

        for &(case, bad) in &bad_vectors {
            // Bad boresight, valid target: message names the boresight.
            match AntennaAlign::new(bad, unit_z).map(|_| ()) {
                Err(LeibnizError::Validation(message)) => assert!(
                    message.contains("boresight"),
                    "{case} boresight: message must name boresight, got: {message}"
                ),
                other => panic!("{case} boresight: expected validation error, got {other:?}"),
            }
            // Valid boresight, bad target: message names the target.
            match AntennaAlign::new(unit_z, bad).map(|_| ()) {
                Err(LeibnizError::Validation(message)) => assert!(
                    message.contains("target"),
                    "{case} target: message must name target, got: {message}"
                ),
                other => panic!("{case} target: expected validation error, got {other:?}"),
            }
            // GuidanceModeConfig::validate rejects the same inputs.
            assert!(
                matches!(
                    GuidanceModeConfig::AntennaAlign {
                        boresight_b: bad,
                        target_dir_i: unit_z,
                    }
                    .validate(),
                    Err(LeibnizError::Validation(_))
                ),
                "{case} boresight: config validation must reject"
            );
            assert!(
                matches!(
                    GuidanceModeConfig::AntennaAlign {
                        boresight_b: unit_z,
                        target_dir_i: bad,
                    }
                    .validate(),
                    Err(LeibnizError::Validation(_))
                ),
                "{case} target: config validation must reject"
            );
        }

        // Valid pair passes config validation.
        GuidanceModeConfig::AntennaAlign {
            boresight_b: unit_z,
            target_dir_i: [1.0, 0.0, 0.0],
        }
        .validate()
        .expect("valid antenna align config validates");
    }

    #[test]
    fn registry_builds_antenna_align() {
        let mode = GuidanceModeRegistry::build(&GuidanceModeConfig::AntennaAlign {
            boresight_b: [0.0, 0.0, 1.0],
            target_dir_i: [1.0, 0.0, 0.0],
        })
        .expect("antenna align builds");
        assert_eq!(mode.mode_id(), "antenna_align");

        assert!(matches!(
            GuidanceModeRegistry::build(&GuidanceModeConfig::AntennaAlign {
                boresight_b: [1.01, 0.0, 0.0],
                target_dir_i: [1.0, 0.0, 0.0],
            }),
            Err(LeibnizError::Validation(_))
        ));
    }

    #[test]
    fn registry_builds_every_variant() {
        let inertial = GuidanceModeRegistry::build(&GuidanceModeConfig::InertialHold {
            q_ri: QUAT_IDENTITY,
        })
        .expect("inertial hold builds");
        assert_eq!(inertial.mode_id(), "inertial_hold");

        let lvlh =
            GuidanceModeRegistry::build(&GuidanceModeConfig::LvlhHold).expect("lvlh hold builds");
        assert_eq!(lvlh.mode_id(), "lvlh_hold");

        let station = GuidanceModeRegistry::build(&GuidanceModeConfig::GroundStationTrack {
            station_id: "dss-14".to_string(),
            boresight_b: [0.0, 0.0, 1.0],
        })
        .expect("ground station track builds");
        assert_eq!(station.mode_id(), "ground_station_track");

        let target = GuidanceModeRegistry::build(&GuidanceModeConfig::TargetTrack {
            target_id: "chaser".to_string(),
            boresight_b: [0.0, 0.0, 1.0],
        })
        .expect("target track builds");
        assert_eq!(target.mode_id(), "target_track");

        assert!(matches!(
            GuidanceModeRegistry::build(&GuidanceModeConfig::InertialHold {
                q_ri: [1.01, 0.0, 0.0, 0.0],
            }),
            Err(LeibnizError::Validation(_))
        ));
    }

    // -----------------------------------------------------------------
    // C9 closed-loop tracking modes (GroundStationTrack / TargetTrack)
    // -----------------------------------------------------------------

    /// Linear-motion target facet: `r(t) = r0 + v * t`, rejecting unknown
    /// ids loudly (the facet contract).
    #[derive(Debug)]
    struct LinearTarget {
        id: &'static str,
        r0_km: [f64; 3],
        v_km_s: [f64; 3],
    }

    impl super::super::GuidanceTargetQuery for LinearTarget {
        fn target_state_i(
            &self,
            target_id: &str,
            t_s: f64,
        ) -> LeibnizResult<([f64; 3], [f64; 3])> {
            if target_id != self.id {
                return Err(LeibnizError::validation(format!(
                    "linear target facet: unknown target '{target_id}'"
                )));
            }
            Ok((
                crate::math::numerics::math::add3(self.r0_km, scale3(self.v_km_s, t_s)),
                self.v_km_s,
            ))
        }
    }

    /// Context with the targets facet attached (the C9 env extension).
    fn tracking_ctx<'a>(
        nav: &'a NavigationState,
        t_s: f64,
        r_km: [f64; 3],
        v_km_s: [f64; 3],
        targets: &'a dyn super::super::GuidanceTargetQuery,
    ) -> GuidanceContext<'a> {
        GuidanceContext {
            t_s,
            nav,
            orbit_r_i_km: r_km,
            orbit_v_i_km_s: v_km_s,
            targets: Some(targets),
        }
    }

    /// The tracking reference points the boresight along the line of
    /// sight and carries the EXACT line-of-sight angular velocity: for a
    /// static geometry the rate is exactly zero; for hand-picked linear
    /// motion the rate matches the closed form `u x u_dot` with
    /// `u_dot = (d_dot - u (u . d_dot)) / |d|`, is perpendicular to the
    /// boresight in reference axes, and rotates back onto its inertial
    /// image through `q_ri`.
    #[test]
    fn tracking_reference_points_and_rates_match_closed_form() {
        let nav = nav_stub();
        let boresight_b = [0.0, 0.0, 1.0];
        let mode = GroundStationTrack::new("gs", boresight_b).expect("mode builds");
        assert_eq!(mode.mode_id(), "ground_station_track");

        // Static geometry: fixed target, spacecraft at rest.
        let static_facet = LinearTarget {
            id: "gs",
            r0_km: [8000.0, 0.0, 0.0],
            v_km_s: [0.0; 3],
        };
        let ctx = tracking_ctx(&nav, 0.0, [7000.0, 0.0, 0.0], [0.0; 3], &static_facet);
        let reference = mode.reference(&ctx).expect("static reference");
        let pointed = quat_rotate(reference.q_ri, boresight_b);
        for (i, (&actual, &expected)) in pointed.iter().zip([1.0, 0.0, 0.0].iter()).enumerate() {
            assert!(
                (actual - expected).abs() <= 1e-12,
                "static pointed[{i}] = {actual} vs {expected}"
            );
        }
        assert_eq!(reference.omega_ref_b_rad_s, [0.0; 3], "static rate is 0");
        assert_eq!(reference.alpha_ref_b_rad_s2, [0.0; 3]);

        // Moving geometry: d = [1000, 0, 0] km, d_dot = [0, 1, -2] km/s
        // (target v [0, 1, 0] minus spacecraft v [0, 0, 2]) gives
        // u = [1, 0, 0], u . d_dot = 0, u_dot = [0, 1e-3, -2e-3] 1/s and
        // omega_los_i = u x u_dot = [0, 2e-3, 1e-3] rad/s exactly.
        let moving_facet = LinearTarget {
            id: "gs",
            r0_km: [8000.0, 0.0, 0.0],
            v_km_s: [0.0, 1.0, 0.0],
        };
        let ctx = tracking_ctx(
            &nav,
            0.0,
            [7000.0, 0.0, 0.0],
            [0.0, 0.0, 2.0],
            &moving_facet,
        );
        let reference = mode.reference(&ctx).expect("moving reference");
        let pointed = quat_rotate(reference.q_ri, boresight_b);
        for (i, (&actual, &expected)) in pointed.iter().zip([1.0, 0.0, 0.0].iter()).enumerate() {
            assert!(
                (actual - expected).abs() <= 1e-12,
                "moving pointed[{i}] = {actual} vs {expected}"
            );
        }
        let expected_omega_i = [0.0, 2.0e-3, 1.0e-3];
        let omega_i = quat_rotate(reference.q_ri, reference.omega_ref_b_rad_s);
        for (i, (&actual, &expected)) in omega_i.iter().zip(expected_omega_i.iter()).enumerate() {
            assert!(
                (actual - expected).abs() <= 1e-15,
                "omega_los_i[{i}] = {actual} vs closed form {expected}"
            );
        }
        // The rate is perpendicular to the boresight in reference axes
        // (the los angular velocity carries no roll about the boresight).
        assert!(
            dot3(reference.omega_ref_b_rad_s, boresight_b).abs() <= 1e-15,
            "omega_ref_b must be perpendicular to the boresight"
        );

        // The facet is sampled AT the context time: at t = 100 s the
        // target has moved to [8000, 100, 0] and the pointing follows.
        let ctx = tracking_ctx(
            &nav,
            100.0,
            [7000.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            &moving_facet,
        );
        let reference = mode.reference(&ctx).expect("t = 100 reference");
        let pointed = quat_rotate(reference.q_ri, boresight_b);
        let expected_u = normalize3([1000.0, 100.0, 0.0]).expect("unit los");
        for (i, (&actual, &expected)) in pointed.iter().zip(expected_u.iter()).enumerate() {
            assert!(
                (actual - expected).abs() <= 1e-12,
                "t = 100 pointed[{i}] = {actual} vs {expected}"
            );
        }

        // Bit-stable determinism: repeated evaluation of the identical
        // context returns the identical reference bit-for-bit.
        let repeat = mode.reference(&ctx).expect("repeat reference");
        for k in 0..4 {
            assert_eq!(reference.q_ri[k].to_bits(), repeat.q_ri[k].to_bits());
        }
        for k in 0..3 {
            assert_eq!(
                reference.omega_ref_b_rad_s[k].to_bits(),
                repeat.omega_ref_b_rad_s[k].to_bits()
            );
        }

        // TargetTrack shares the identical construction: same facet, same
        // geometry, same reference bit-for-bit (only the mode id and the
        // tracked-id semantic differ).
        let chaser_facet = LinearTarget {
            id: "chaser",
            r0_km: [8000.0, 0.0, 0.0],
            v_km_s: [0.0, 1.0, 0.0],
        };
        let target_mode = TargetTrack::new("chaser", boresight_b).expect("mode builds");
        assert_eq!(target_mode.mode_id(), "target_track");
        let ctx = tracking_ctx(
            &nav,
            100.0,
            [7000.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            &chaser_facet,
        );
        let via_target_track = target_mode.reference(&ctx).expect("target track reference");
        for k in 0..4 {
            assert_eq!(
                via_target_track.q_ri[k].to_bits(),
                reference.q_ri[k].to_bits(),
                "TargetTrack must share the GroundStationTrack construction"
            );
        }
    }

    /// Tracking failure semantics: every degenerate input fails loudly
    /// with a validation error naming the mode — guidance never silently
    /// holds identity attitude.
    #[test]
    fn tracking_rejections() {
        let nav = nav_stub();
        let boresight_b = [0.0, 0.0, 1.0];
        let facet = LinearTarget {
            id: "gs",
            r0_km: [8000.0, 0.0, 0.0],
            v_km_s: [0.0; 3],
        };
        let mode = GroundStationTrack::new("gs", boresight_b).expect("mode builds");

        // No facet on the context: names the facet and the mode.
        let (r_km, v_km_s) = circular_orbit_rv();
        let no_facet = guidance_ctx(&nav, 0.0, r_km, v_km_s);
        match mode.reference(&no_facet) {
            Err(LeibnizError::Validation(msg)) => {
                for needle in ["ground station track", "targets facet"] {
                    assert!(msg.contains(needle), "message '{msg}' must contain '{needle}'");
                }
            }
            other => panic!("missing facet must be a validation error, got {other:?}"),
        }

        // Unknown id: the facet's own error propagates.
        let unknown =
            GroundStationTrack::new("nope", boresight_b).expect("mode builds");
        let ctx = tracking_ctx(&nav, 0.0, r_km, v_km_s, &facet);
        match unknown.reference(&ctx) {
            Err(LeibnizError::Validation(msg)) => {
                assert!(msg.contains("nope"), "message '{msg}' must name the id");
            }
            other => panic!("unknown id must be a validation error, got {other:?}"),
        }

        // Coincident spacecraft/target: degenerate line of sight.
        let ctx = tracking_ctx(&nav, 0.0, [8000.0, 0.0, 0.0], [0.0; 3], &facet);
        match mode.reference(&ctx) {
            Err(LeibnizError::Validation(msg)) => {
                assert!(
                    msg.contains("degenerate"),
                    "message '{msg}' must name the degenerate separation"
                );
            }
            other => panic!("coincident geometry must be a validation error, got {other:?}"),
        }

        // Non-finite facet output.
        let nan_facet = LinearTarget {
            id: "gs",
            r0_km: [f64::NAN, 0.0, 0.0],
            v_km_s: [0.0; 3],
        };
        let ctx = tracking_ctx(&nav, 0.0, r_km, v_km_s, &nan_facet);
        match mode.reference(&ctx) {
            Err(LeibnizError::Validation(msg)) => {
                assert!(
                    msg.contains("non-finite"),
                    "message '{msg}' must name the non-finite state"
                );
            }
            other => panic!("non-finite target state must be a validation error, got {other:?}"),
        }

        // Non-finite orbit state.
        let ctx = tracking_ctx(&nav, 0.0, [f64::NAN, 0.0, 0.0], v_km_s, &facet);
        assert!(matches!(
            mode.reference(&ctx),
            Err(LeibnizError::Validation(_))
        ));

        // Construction rejections: empty id and non-unit boresight, for
        // both modes and through the config validate arms (single
        // validation source, construct-and-discard).
        assert!(matches!(
            GroundStationTrack::new("", boresight_b),
            Err(LeibnizError::Validation(_))
        ));
        assert!(matches!(
            TargetTrack::new("", boresight_b),
            Err(LeibnizError::Validation(_))
        ));
        assert!(matches!(
            GroundStationTrack::new("gs", [1.01, 0.0, 0.0]),
            Err(LeibnizError::Validation(_))
        ));
        assert!(matches!(
            GuidanceModeConfig::GroundStationTrack {
                station_id: String::new(),
                boresight_b,
            }
            .validate(),
            Err(LeibnizError::Validation(_))
        ));
        assert!(matches!(
            GuidanceModeConfig::TargetTrack {
                target_id: "chaser".to_string(),
                boresight_b: [f64::NAN, 0.0, 0.0],
            }
            .validate(),
            Err(LeibnizError::Validation(_))
        ));

        // Valid configs pass, and only the tracking modes require the
        // context facet.
        let station_config = GuidanceModeConfig::GroundStationTrack {
            station_id: "gs".to_string(),
            boresight_b,
        };
        station_config.validate().expect("valid config validates");
        assert!(station_config.requires_target_facet());
        assert!(
            GuidanceModeConfig::TargetTrack {
                target_id: "chaser".to_string(),
                boresight_b,
            }
            .requires_target_facet()
        );
        assert!(!GuidanceModeConfig::LvlhHold.requires_target_facet());
        assert!(
            !GuidanceModeConfig::InertialHold {
                q_ri: QUAT_IDENTITY,
            }
            .requires_target_facet()
        );
        assert!(
            !GuidanceModeConfig::AntennaAlign {
                boresight_b,
                target_dir_i: [1.0, 0.0, 0.0],
            }
            .requires_target_facet()
        );
    }
}
