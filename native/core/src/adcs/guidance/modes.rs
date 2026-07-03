//! Guidance mode implementations and the mode registry (M4).
//!
//! FROZEN quaternion convention: scalar-first Hamilton `[qw, qx, qy, qz]`,
//! body-to-inertial, home `math/numerics/quaternion.rs`.

use super::{AttitudeGuidance, AttitudeReference, GuidanceContext};
use crate::{
    environment::frames::rsw_basis_from_rv,
    math::numerics::{
        math::{cross3, dot3, is_finite_vec3, mul_mat3_vec3, norm3, scale3, transpose3},
        quaternion::{Quat, quat_canonicalize, quat_from_dcm, quat_norm, quat_normalize},
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Maximum allowed deviation of a configured quaternion norm from unity.
const UNIT_QUAT_TOL: f64 = 1e-9;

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

/// Declarative guidance mode configuration (frozen inter-package contract).
#[derive(Debug, Clone)]
pub enum GuidanceModeConfig {
    /// Hold a fixed reference-to-inertial quaternion, scalar-first Hamilton.
    InertialHold { q_ri: [f64; 4] },
    /// Track the LVLH frame of the reference orbit.
    LvlhHold,
}

impl GuidanceModeConfig {
    /// Structural validation of the mode configuration.
    pub fn validate(&self) -> LeibnizResult<()> {
        match self {
            GuidanceModeConfig::InertialHold { q_ri } => {
                require_unit_quat(*q_ri, "inertial hold config")
            }
            GuidanceModeConfig::LvlhHold => Ok(()),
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

        assert!(matches!(
            GuidanceModeRegistry::build(&GuidanceModeConfig::InertialHold {
                q_ri: [1.01, 0.0, 0.0, 0.0],
            }),
            Err(LeibnizError::Validation(_))
        ));
    }
}
