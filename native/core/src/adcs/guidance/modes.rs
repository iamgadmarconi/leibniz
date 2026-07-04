//! Guidance mode implementations and the mode registry (M4; C9 adds the
//! antenna-align mode).
//!
//! FROZEN quaternion convention: scalar-first Hamilton `[qw, qx, qy, qz]`,
//! body-to-inertial, home `math/numerics/quaternion.rs`.

use super::{
    AttitudeGuidance, AttitudeReference, GuidanceContext,
    pointing::{GroundTargetTrack, SunPointing, VelocityAligned},
    profile::{Detumble, QuaternionProfile},
};
use crate::{
    environment::frames::rsw_basis_from_rv,
    math::numerics::{
        math::{
            cross3, dot3, is_finite_vec3, mul_mat3_vec3, norm3, normalize3, scale3, transpose3,
        },
        quaternion::{
            QUAT_IDENTITY, Quat, quat_canonicalize, quat_from_axis_angle, quat_from_dcm, quat_norm,
            quat_normalize,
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
/// Single home for the [`AntennaAlign`] pointing construction. Both inputs
/// must be exactly unit (the constructor normalizes); then this never
/// errors in practice.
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
/// constrained). Use [`GroundTargetTrack`] instead to point at a rotating
/// ground station; `AntennaAlign` is the fixed-inertial-direction sibling.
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

/// Declarative guidance mode configuration (frozen inter-package contract).
#[derive(Debug, Clone)]
pub enum GuidanceModeConfig {
    /// Hold a fixed reference-to-inertial quaternion, scalar-first Hamilton.
    InertialHold { q_ri: [f64; 4] },
    /// Track the LVLH frame of the reference orbit.
    LvlhHold,
    /// Align a body-frame antenna boresight along a fixed inertial
    /// direction (C9). The roll about the boresight is pinned by the
    /// frozen shortest-rotation construction (deterministic).
    AntennaAlign {
        boresight_b: [f64; 3],
        target_dir_i: [f64; 3],
    },
    /// Point `boresight_b` at the sun, `secondary_b` resolving the roll
    /// degree of freedom.
    SunPointing {
        boresight_b: [f64; 3],
        secondary_b: [f64; 3],
    },
    /// Track a fixed ground target on a rotating spherical central body.
    GroundTargetTrack {
        boresight_b: [f64; 3],
        secondary_b: [f64; 3],
        target_lat_rad: f64,
        target_lon_rad: f64,
        body_radius_km: f64,
        rotation_rate_rad_s: f64,
        gmst0_rad: f64,
    },
    /// Align `boresight_b` with the inertial velocity direction.
    VelocityAligned {
        boresight_b: [f64; 3],
        secondary_b: [f64; 3],
    },
    /// Interpolate a time-tagged reference quaternion track.
    QuaternionProfile {
        times_s: Vec<f64>,
        q_ri: Vec<[f64; 4]>,
    },
    /// Rate-damping detumble reference for the B-dot controller (the
    /// reference echoes the attitude estimate; the controller ignores it).
    Detumble,
    /// RPO mode (M9): point `boresight_b` at the target's center of mass,
    /// `secondary_b` resolving roll. Requires the [`GuidanceContext`]
    /// target slot; `simulate-adcs` never populates it, so resolving this
    /// mode there fails at guidance resolve.
    TargetPointing {
        boresight_b: [f64; 3],
        secondary_b: [f64; 3],
    },
    /// RPO mode (M9): align the chaser docking axis with the target
    /// docking port. Requires the [`GuidanceContext`] target slot;
    /// `simulate-adcs` never populates it, so resolving this mode there
    /// fails at guidance resolve.
    PortAlignment {
        chaser_boresight_b: [f64; 3],
        chaser_reference_b: [f64; 3],
    },
}

impl GuidanceModeConfig {
    /// Structural validation of the mode configuration; the M6 variants
    /// delegate to their constructors' validation.
    pub fn validate(&self) -> LeibnizResult<()> {
        match self {
            GuidanceModeConfig::InertialHold { q_ri } => {
                require_unit_quat(*q_ri, "inertial hold config")
            }
            GuidanceModeConfig::LvlhHold => Ok(()),
            GuidanceModeConfig::AntennaAlign {
                boresight_b,
                target_dir_i,
            } => AntennaAlign::new(*boresight_b, *target_dir_i).map(|_| ()),
            GuidanceModeConfig::SunPointing {
                boresight_b,
                secondary_b,
            } => SunPointing::new(*boresight_b, *secondary_b).map(|_| ()),
            GuidanceModeConfig::GroundTargetTrack {
                boresight_b,
                secondary_b,
                target_lat_rad,
                target_lon_rad,
                body_radius_km,
                rotation_rate_rad_s,
                gmst0_rad,
            } => GroundTargetTrack::new(
                *boresight_b,
                *secondary_b,
                *target_lat_rad,
                *target_lon_rad,
                *body_radius_km,
                *rotation_rate_rad_s,
                *gmst0_rad,
            )
            .map(|_| ()),
            GuidanceModeConfig::VelocityAligned {
                boresight_b,
                secondary_b,
            } => VelocityAligned::new(*boresight_b, *secondary_b).map(|_| ()),
            GuidanceModeConfig::QuaternionProfile { times_s, q_ri } => {
                QuaternionProfile::new(times_s.clone(), q_ri.clone()).map(|_| ())
            }
            GuidanceModeConfig::Detumble => Ok(()),
            GuidanceModeConfig::TargetPointing {
                boresight_b,
                secondary_b,
            } => super::rpo_modes::TargetPointing::new(*boresight_b, *secondary_b).map(drop),
            GuidanceModeConfig::PortAlignment {
                chaser_boresight_b,
                chaser_reference_b,
            } => super::rpo_modes::PortAlignment::new(*chaser_boresight_b, *chaser_reference_b)
                .map(drop),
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
            GuidanceModeConfig::SunPointing {
                boresight_b,
                secondary_b,
            } => Ok(Box::new(SunPointing::new(*boresight_b, *secondary_b)?)),
            GuidanceModeConfig::GroundTargetTrack {
                boresight_b,
                secondary_b,
                target_lat_rad,
                target_lon_rad,
                body_radius_km,
                rotation_rate_rad_s,
                gmst0_rad,
            } => Ok(Box::new(GroundTargetTrack::new(
                *boresight_b,
                *secondary_b,
                *target_lat_rad,
                *target_lon_rad,
                *body_radius_km,
                *rotation_rate_rad_s,
                *gmst0_rad,
            )?)),
            GuidanceModeConfig::VelocityAligned {
                boresight_b,
                secondary_b,
            } => Ok(Box::new(VelocityAligned::new(*boresight_b, *secondary_b)?)),
            GuidanceModeConfig::QuaternionProfile { times_s, q_ri } => Ok(Box::new(
                QuaternionProfile::new(times_s.clone(), q_ri.clone())?,
            )),
            GuidanceModeConfig::Detumble => Ok(Box::new(Detumble::new())),
            GuidanceModeConfig::TargetPointing {
                boresight_b,
                secondary_b,
            } => Ok(Box::new(super::rpo_modes::TargetPointing::new(
                *boresight_b,
                *secondary_b,
            )?)),
            GuidanceModeConfig::PortAlignment {
                chaser_boresight_b,
                chaser_reference_b,
            } => Ok(Box::new(super::rpo_modes::PortAlignment::new(
                *chaser_boresight_b,
                *chaser_reference_b,
            )?)),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        adcs::estimation::NavigationState,
        math::numerics::quaternion::{QUAT_IDENTITY, quat_to_dcm},
    };

    const MU_EARTH_KM3_S2: f64 = 398600.4418;

    fn nav_stub() -> NavigationState {
        NavigationState {
            t_s: 0.0,
            q_bi: QUAT_IDENTITY,
            omega_b_rad_s: [0.0; 3],
            gyro_bias_rad_s: None,
            covariance: None,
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
            sun_direction_i: None,
            target: None,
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

        let sun = GuidanceModeRegistry::build(&GuidanceModeConfig::SunPointing {
            boresight_b: [1.0, 0.0, 0.0],
            secondary_b: [0.0, 1.0, 0.0],
        })
        .expect("sun pointing builds");
        assert_eq!(sun.mode_id(), "sun_pointing");

        let ground = GuidanceModeRegistry::build(&GuidanceModeConfig::GroundTargetTrack {
            boresight_b: [1.0, 0.0, 0.0],
            secondary_b: [0.0, 1.0, 0.0],
            target_lat_rad: 0.3,
            target_lon_rad: -1.2,
            body_radius_km: 6378.137,
            rotation_rate_rad_s: 7.2921159e-5,
            gmst0_rad: 0.5,
        })
        .expect("ground target track builds");
        assert_eq!(ground.mode_id(), "ground_target_track");

        let velocity = GuidanceModeRegistry::build(&GuidanceModeConfig::VelocityAligned {
            boresight_b: [0.0, 0.0, 1.0],
            secondary_b: [1.0, 0.0, 0.0],
        })
        .expect("velocity aligned builds");
        assert_eq!(velocity.mode_id(), "velocity_aligned");

        let profile = GuidanceModeRegistry::build(&GuidanceModeConfig::QuaternionProfile {
            times_s: vec![0.0, 10.0],
            q_ri: vec![QUAT_IDENTITY, [0.0, 0.0, 1.0, 0.0]],
        })
        .expect("quaternion profile builds");
        assert_eq!(profile.mode_id(), "quaternion_profile");

        let detumble =
            GuidanceModeRegistry::build(&GuidanceModeConfig::Detumble).expect("detumble builds");
        assert_eq!(detumble.mode_id(), "detumble");

        let antenna = GuidanceModeRegistry::build(&GuidanceModeConfig::AntennaAlign {
            boresight_b: [1.0, 0.0, 0.0],
            target_dir_i: [0.0, 0.0, 1.0],
        })
        .expect("antenna align builds");
        assert_eq!(antenna.mode_id(), "antenna_align");

        assert!(matches!(
            GuidanceModeRegistry::build(&GuidanceModeConfig::InertialHold {
                q_ri: [1.01, 0.0, 0.0, 0.0],
            }),
            Err(LeibnizError::Validation(_))
        ));
    }

    #[test]
    fn config_validate_delegates_to_mode_constructors() {
        GuidanceModeConfig::SunPointing {
            boresight_b: [1.0, 0.0, 0.0],
            secondary_b: [0.0, 1.0, 0.0],
        }
        .validate()
        .expect("valid sun pointing config");
        assert!(matches!(
            GuidanceModeConfig::SunPointing {
                boresight_b: [1.0, 0.0, 0.0],
                secondary_b: [0.7, 0.7, 0.0],
            }
            .validate(),
            Err(LeibnizError::Validation(_))
        ));

        assert!(matches!(
            GuidanceModeConfig::GroundTargetTrack {
                boresight_b: [1.0, 0.0, 0.0],
                secondary_b: [0.0, 1.0, 0.0],
                target_lat_rad: 2.0,
                target_lon_rad: 0.0,
                body_radius_km: 6378.137,
                rotation_rate_rad_s: 7.2921159e-5,
                gmst0_rad: 0.0,
            }
            .validate(),
            Err(LeibnizError::Validation(_))
        ));

        assert!(matches!(
            GuidanceModeConfig::VelocityAligned {
                boresight_b: [1.1, 0.0, 0.0],
                secondary_b: [0.0, 1.0, 0.0],
            }
            .validate(),
            Err(LeibnizError::Validation(_))
        ));

        assert!(matches!(
            GuidanceModeConfig::QuaternionProfile {
                times_s: vec![0.0],
                q_ri: vec![QUAT_IDENTITY],
            }
            .validate(),
            Err(LeibnizError::Validation(_))
        ));

        GuidanceModeConfig::Detumble
            .validate()
            .expect("detumble config is structural-free");
    }

    // -------------------------------------------------------------------
    // AntennaAlign (C9): fixed-inertial-direction antenna pointing.
    // -------------------------------------------------------------------

    fn unit(v: [f64; 3]) -> [f64; 3] {
        crate::math::numerics::math::normalize3(v).expect("non-degenerate vector")
    }

    /// Boresight body axis expressed in inertial axes: C_BI(q_ri) * boresight_b.
    fn antenna_boresight_i(q_ri: Quat, boresight_b: [f64; 3]) -> [f64; 3] {
        crate::math::numerics::quaternion::quat_rotate(q_ri, boresight_b)
    }

    #[test]
    fn antenna_align_maps_boresight_onto_target_dir() {
        let (r_km, v_km_s) = circular_orbit_rv();
        let nav = nav_stub();
        let ctx = guidance_ctx(&nav, 0.0, r_km, v_km_s);

        let boresight_b = unit([0.0, 0.0, 1.0]);
        let target_dir_i = unit([1.0, 2.0, 3.0]);
        let mode = AntennaAlign::new(boresight_b, target_dir_i).expect("valid axes");
        assert_eq!(mode.mode_id(), "antenna_align");

        let reference = mode.reference(&ctx).expect("antenna reference");
        let bore_i = antenna_boresight_i(reference.q_ri, boresight_b);
        for i in 0..3 {
            assert!(
                (bore_i[i] - target_dir_i[i]).abs() <= 1e-12,
                "boresight_i[{i}] = {} must equal target_dir_i[{i}] = {} within 1e-12",
                bore_i[i],
                target_dir_i[i]
            );
        }
        // Fixed inertial target: reference rates are exactly zero.
        assert_eq!(reference.omega_ref_b_rad_s, [0.0; 3]);
        assert_eq!(reference.alpha_ref_b_rad_s2, [0.0; 3]);
    }

    #[test]
    fn antenna_align_is_bit_stable_and_orbit_independent() {
        let nav = nav_stub();
        let boresight_b = [1.0, 0.0, 0.0];
        let target_dir_i = unit([0.2, -0.9, 0.4]);
        let mode = AntennaAlign::new(boresight_b, target_dir_i).expect("valid axes");

        // Two very different orbit states must produce a bit-identical
        // reference (the mode ignores the orbit state entirely).
        let a = mode
            .reference(&guidance_ctx(
                &nav,
                0.0,
                [7000.0, 0.0, 0.0],
                [0.0, 7.5, 0.0],
            ))
            .expect("reference a");
        let b = mode
            .reference(&guidance_ctx(
                &nav,
                1234.5,
                [-6500.0, 2500.0, -1200.0],
                [-2.1, 6.8, 1.3],
            ))
            .expect("reference b");
        for i in 0..4 {
            assert_eq!(
                a.q_ri[i].to_bits(),
                b.q_ri[i].to_bits(),
                "antenna align q_ri[{i}] must be bit-identical across ticks/orbits"
            );
        }
    }

    #[test]
    fn antenna_align_handles_antiparallel_target() {
        let nav = nav_stub();
        let boresight_b = [0.0, 0.0, 1.0];
        let target_dir_i = [0.0, 0.0, -1.0]; // exactly antiparallel
        let mode = AntennaAlign::new(boresight_b, target_dir_i).expect("valid axes");
        let reference = mode
            .reference(&guidance_ctx(
                &nav,
                0.0,
                [7000.0, 0.0, 0.0],
                [0.0, 7.5, 0.0],
            ))
            .expect("antiparallel reference");
        let bore_i = antenna_boresight_i(reference.q_ri, boresight_b);
        for i in 0..3 {
            assert!(
                (bore_i[i] - target_dir_i[i]).abs() <= 1e-12,
                "antiparallel boresight_i[{i}] = {} must equal target[{i}] = {}",
                bore_i[i],
                target_dir_i[i]
            );
        }
    }

    #[test]
    fn antenna_align_rejects_non_unit_and_non_finite_axes() {
        assert!(matches!(
            AntennaAlign::new([1.1, 0.0, 0.0], [0.0, 0.0, 1.0]),
            Err(LeibnizError::Validation(_))
        ));
        assert!(matches!(
            AntennaAlign::new([1.0, 0.0, 0.0], [f64::NAN, 0.0, 0.0]),
            Err(LeibnizError::Validation(_))
        ));
        // Config-level validation delegates to the constructor.
        assert!(matches!(
            GuidanceModeConfig::AntennaAlign {
                boresight_b: [1.0, 0.0, 0.0],
                target_dir_i: [0.0, 0.0, 2.0],
            }
            .validate(),
            Err(LeibnizError::Validation(_))
        ));
    }
}
