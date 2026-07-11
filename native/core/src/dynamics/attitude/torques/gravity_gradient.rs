//! Gravity-gradient torque model.
//!
//! Formula (Schaub & Junkins / Wie): with `r_I` the inertial spacecraft
//! position, `r = |r_I|`, and `u_B = C_BI(q)ᵀ (r_I / r)` the unit
//! nadir/zenith direction expressed in body axes (sign-irrelevant because the
//! formula is quadratic in `u`):
//!
//! `tau_b_nm = 3 * (mu / r^3) * (u_B x (J u_B))`
//!
//! It is evaluated in the algebraically identical UNNORMALIZED form
//! `3 * (mu / r^5) * (r_B x (J r_B))` with `r_B = C_BI(q)ᵀ r_I`, which
//! preserves the exact floating-point cancellation of the cross product for
//! principal-axis-aligned positions and spherical inertia (dividing by `r`
//! first introduces rounding that breaks the bit-exact cancellation).
//!
//! # UNITS NOTE — named no-conversion point
//!
//! `mu / r^3` with `mu` in km^3/s^2 and `r` in km is exactly s^-2 (in the
//! unnormalized form, `mu / r^5 * km^2` likewise), so multiplying by the
//! inertia tensor `J` in kg*m^2 yields N*m directly; there is deliberately NO
//! km/m conversion here.

use super::{BodyAttitudeSnapshot, TorqueEvaluation, TorqueModel};
use crate::{
    dynamics::dynamics::perturbations::PerturbationStepContext,
    math::numerics::{
        math::{cross3, mul_mat3_vec3, norm3, scale3},
        quaternion::quat_rotate_inv,
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// tau = 3 mu/|r|^3 * (u_B x (J u_B)), u_B = C_BI(q)^T r_hat. mu km^3/s^2 with
/// r in km gives mu/r^3 in s^-2, so J (kg*m^2) yields N*m with NO unit
/// conversion (named no-conversion point).
pub(crate) struct GravityGradientTorque {
    mu_km3_s2: f64,
    inertia_b_kg_m2: [[f64; 3]; 3],
}

impl GravityGradientTorque {
    pub(crate) fn new(mu_km3_s2: f64, inertia_b_kg_m2: [[f64; 3]; 3]) -> LeibnizResult<Self> {
        if !mu_km3_s2.is_finite() || mu_km3_s2 <= 0.0 {
            return Err(LeibnizError::validation(
                "gravity-gradient torque mu_km3_s2 must be finite and positive",
            ));
        }
        for row in &inertia_b_kg_m2 {
            for &entry in row {
                if !entry.is_finite() {
                    return Err(LeibnizError::validation(
                        "gravity-gradient torque inertia_b_kg_m2 entries must be finite",
                    ));
                }
            }
        }
        Ok(Self {
            mu_km3_s2,
            inertia_b_kg_m2,
        })
    }
}

impl TorqueModel for GravityGradientTorque {
    fn term_id(&self) -> &'static str {
        "gravity_gradient"
    }

    fn torque_b_nm(
        &self,
        _t: f64,
        snapshot: &BodyAttitudeSnapshot,
        _step: &mut PerturbationStepContext,
    ) -> LeibnizResult<TorqueEvaluation> {
        let r_i = snapshot.position_i_km;
        let r = norm3(r_i);
        // Fail-soft contract: degenerate radius -> zero torque, never panic.
        if !r.is_finite() || r <= 1.0e-6 {
            return Ok(TorqueEvaluation::zero());
        }
        // Unnormalized form: 3 mu/r^5 * (r_B x (J r_B)) == 3 mu/r^3 * (u x Ju).
        let r_b = quat_rotate_inv(snapshot.q_bi, r_i);
        let k = 3.0 * self.mu_km3_s2 / (r * r * r * r * r);
        let tau = scale3(cross3(r_b, mul_mat3_vec3(self.inertia_b_kg_m2, r_b)), k);
        if tau.iter().all(|c| c.is_finite()) {
            Ok(TorqueEvaluation::new(tau))
        } else {
            Ok(TorqueEvaluation::zero())
        }
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use super::*;
    use crate::math::numerics::quaternion::{QUAT_IDENTITY, Quat, quat_from_axis_angle};

    const MU_EARTH_KM3_S2: f64 = 398600.4418;
    const R_KM: f64 = 7000.0;

    fn diag(a: f64, b: f64, c: f64) -> [[f64; 3]; 3] {
        [[a, 0.0, 0.0], [0.0, b, 0.0], [0.0, 0.0, c]]
    }

    fn snapshot(position_i_km: [f64; 3], q_bi: Quat) -> BodyAttitudeSnapshot {
        BodyAttitudeSnapshot {
            position_i_km,
            velocity_i_km_s: [0.0; 3],
            q_bi,
            omega_b_rad_s: [0.0; 3],
        }
    }

    fn torque(model: &GravityGradientTorque, snap: &BodyAttitudeSnapshot) -> [f64; 3] {
        let mut step = PerturbationStepContext::default();
        model
            .torque_b_nm(0.0, snap, &mut step)
            .expect("gravity-gradient torque should evaluate")
            .torque_b_nm
    }

    fn assert_rel_close(actual: f64, expected: f64, rel_tol: f64, label: &str) {
        let err = (actual - expected).abs();
        assert!(
            err <= rel_tol * expected.abs(),
            "{label}: actual {actual:e}, expected {expected:e}, |err| = {err:e} \
             > rel {rel_tol:e}",
        );
    }

    #[test]
    fn gg_torque_vanishes_for_principal_axis_alignment() {
        let model = GravityGradientTorque::new(MU_EARTH_KM3_S2, diag(100.0, 80.0, 60.0)).unwrap();
        let directions = [[R_KM, 0.0, 0.0], [0.0, R_KM, 0.0], [0.0, 0.0, R_KM]];
        for (i, r_i) in directions.into_iter().enumerate() {
            let tau = torque(&model, &snapshot(r_i, QUAT_IDENTITY));
            for (k, &component) in tau.iter().enumerate() {
                assert!(
                    component == 0.0,
                    "axis {i}: tau[{k}] = {component:e}, expected exact 0.0",
                );
            }
        }
    }

    #[test]
    fn gg_torque_vanishes_for_spherical_inertia() {
        let model = GravityGradientTorque::new(MU_EARTH_KM3_S2, diag(75.0, 75.0, 75.0)).unwrap();
        let tau = torque(&model, &snapshot([4000.0, -3000.0, 5000.0], QUAT_IDENTITY));
        for (k, &component) in tau.iter().enumerate() {
            assert!(
                component == 0.0,
                "tau[{k}] = {component:e}, expected exact 0.0 for spherical inertia",
            );
        }
    }

    #[test]
    fn gg_torque_matches_closed_form_at_45_degrees() {
        let (i1, i3) = (100.0, 60.0);
        let model = GravityGradientTorque::new(MU_EARTH_KM3_S2, diag(i1, 80.0, i3)).unwrap();
        let a = R_KM / 2.0_f64.sqrt();
        let tau = torque(&model, &snapshot([a, 0.0, a], QUAT_IDENTITY));

        let k = 3.0 * MU_EARTH_KM3_S2 / (R_KM * R_KM * R_KM);
        let expected_y = k * 0.5 * (i1 - i3); // = k * 20 N*m
        assert!(tau[0].abs() <= 1.0e-25, "tau_x = {:e} > 1e-25 abs", tau[0]);
        assert!(tau[2].abs() <= 1.0e-25, "tau_z = {:e} > 1e-25 abs", tau[2]);
        assert_rel_close(tau[1], expected_y, 1.0e-12, "tau_y at 45 degrees");
    }

    #[test]
    fn gg_torque_scales_with_inverse_cube() {
        let model = GravityGradientTorque::new(MU_EARTH_KM3_S2, diag(100.0, 80.0, 60.0)).unwrap();
        let a = R_KM / 2.0_f64.sqrt();
        let tau_r = torque(&model, &snapshot([a, 0.0, a], QUAT_IDENTITY));
        let tau_2r = torque(&model, &snapshot([2.0 * a, 0.0, 2.0 * a], QUAT_IDENTITY));
        for k in 0..3 {
            let expected = tau_r[k] / 8.0;
            if expected == 0.0 {
                assert_eq!(tau_2r[k], 0.0, "tau(2r)[{k}] expected exact 0.0");
            } else {
                assert_rel_close(tau_2r[k], expected, 1.0e-12, &format!("tau(2r)[{k}]"));
            }
        }
    }

    #[test]
    fn gg_torque_rotates_position_into_body_frame() {
        // Non-diagonal (symmetric) inertia so the torque at u_B = [0, -1, 0]
        // is nonzero and differs from the un-rotated u = [1, 0, 0] case;
        // guards the frozen body-to-inertial convention (quat_rotate_inv, not
        // an unrotated or wrongly-framed nadir vector).
        let inertia = [[100.0, 5.0, 2.0], [5.0, 80.0, 3.0], [2.0, 3.0, 60.0]];
        let model = GravityGradientTorque::new(MU_EARTH_KM3_S2, inertia).unwrap();
        let q = quat_from_axis_angle([0.0, 0.0, 1.0], PI / 2.0).unwrap();
        let tau = torque(&model, &snapshot([R_KM, 0.0, 0.0], q));

        // Hand-computed: +90 deg about +z maps inertial +x to body [0, -1, 0].
        let u_b = [0.0, -1.0, 0.0];
        let k = 3.0 * MU_EARTH_KM3_S2 / (R_KM * R_KM * R_KM);
        let expected = scale3(cross3(u_b, mul_mat3_vec3(inertia, u_b)), k);
        for (i, (&actual, &exp)) in tau.iter().zip(expected.iter()).enumerate() {
            if exp == 0.0 {
                // Residual is bounded by the ~1e-16-level off-axis DCM
                // entries of the 90-degree quaternion, scaled by k*J.
                assert!(
                    actual.abs() <= 1.0e-19,
                    "tau[{i}] = {actual:e} > 1e-19 abs (expected 0)",
                );
            } else {
                assert_rel_close(actual, exp, 1.0e-12, &format!("tau[{i}]"));
            }
        }
    }

    #[test]
    fn gg_torque_returns_zero_on_degenerate_radius() {
        let model = GravityGradientTorque::new(MU_EARTH_KM3_S2, diag(100.0, 80.0, 60.0)).unwrap();
        let zero = torque(&model, &snapshot([0.0, 0.0, 0.0], QUAT_IDENTITY));
        assert_eq!(zero, [0.0; 3]);
        let nan = torque(&model, &snapshot([f64::NAN, 0.0, R_KM], QUAT_IDENTITY));
        assert_eq!(nan, [0.0; 3]);
    }

    #[test]
    fn gg_constructor_rejects_degenerate_inputs() {
        let inertia = diag(100.0, 80.0, 60.0);
        assert!(GravityGradientTorque::new(0.0, inertia).is_err());
        assert!(GravityGradientTorque::new(-1.0, inertia).is_err());
        assert!(GravityGradientTorque::new(f64::NAN, inertia).is_err());
        assert!(GravityGradientTorque::new(f64::INFINITY, inertia).is_err());
        let mut bad_inertia = inertia;
        bad_inertia[1][2] = f64::NAN;
        assert!(GravityGradientTorque::new(MU_EARTH_KM3_S2, bad_inertia).is_err());
    }
}
