//! Magnetic residual-dipole torque model.
//!
//! `tau_b_nm = m_res_B x B_B` with the residual dipole `m_res_B` in A*m^2
//! (body axes) and the field `B_B` in tesla rotated into body axes with the
//! frozen scalar-first Hamilton body->inertial quaternion
//! (`v_B = C_BI(q)^T v_I`, i.e. `quat_rotate_inv`).
//!
//! # UNITS NOTE — named no-conversion point
//!
//! A*m^2 (dipole) cross tesla (field) is exactly N*m; there is deliberately
//! NO unit conversion here.
//!
//! # Frame note
//!
//! `snapshot.position_i_km` is relative to the propagation origin; the
//! magnetic-field model interprets it as an Earth-centered J2000 position, so
//! this torque is only physical for Earth-centered propagation bases.
//! `build_torque_models` enforces this: when the resolved environment names a
//! central body other than Earth, the Magnetic config is rejected with a
//! validation error instead of silently applying fictitious torques.

use super::{BodyAttitudeSnapshot, TorqueEvaluation, TorqueModel};
use crate::{
    dynamics::dynamics::perturbations::PerturbationStepContext,
    environment::magnetics::MagneticFieldModel,
    math::numerics::{
        math::{cross3, is_finite_vec3},
        quaternion::quat_rotate_inv,
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

pub(crate) struct MagneticTorque {
    residual_dipole_b_a_m2: [f64; 3],
    field: Box<dyn MagneticFieldModel>,
}

impl MagneticTorque {
    pub(crate) fn new(
        residual_dipole_b_a_m2: [f64; 3],
        field: Box<dyn MagneticFieldModel>,
    ) -> LeibnizResult<Self> {
        // Defensive re-check; TorqueModelConfig::validate already enforces it.
        if !is_finite_vec3(residual_dipole_b_a_m2) {
            return Err(LeibnizError::validation(format!(
                "magnetic torque residual_dipole_b_a_m2 must be finite \
                 (got {residual_dipole_b_a_m2:?})",
            )));
        }
        Ok(Self {
            residual_dipole_b_a_m2,
            field,
        })
    }
}

impl TorqueModel for MagneticTorque {
    fn term_id(&self) -> &'static str {
        "magnetic"
    }

    fn torque_b_nm(
        &self,
        t: f64,
        snapshot: &BodyAttitudeSnapshot,
        // No providers are sampled; the field model is self-contained.
        _step: &mut PerturbationStepContext,
    ) -> LeibnizResult<TorqueEvaluation> {
        let b_i_t = self.field.b_field_i_t(t, snapshot.position_i_km)?;
        // Body-to-inertial quaternion, so the inverse rotation maps the
        // inertial field into body axes.
        let b_b_t = quat_rotate_inv(snapshot.q_bi, b_i_t);
        let tau = cross3(self.residual_dipole_b_a_m2, b_b_t);
        // A non-finite attitude quaternion remains an invalid attitude-state
        // concern, separate from the now-fallible magnetic environment.
        if is_finite_vec3(tau) {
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
    use crate::{
        environment::magnetics::DipoleFieldModel,
        math::numerics::{
            math::{dot3, norm3, scale3},
            quaternion::{QUAT_IDENTITY, Quat, quat_from_axis_angle},
        },
    };

    const EPOCH: f64 = 2025.0;
    const GMST0_RAD: f64 = 0.3;

    fn field() -> DipoleFieldModel {
        DipoleFieldModel::new(EPOCH, GMST0_RAD).unwrap()
    }

    fn snapshot(position_i_km: [f64; 3], q_bi: Quat) -> BodyAttitudeSnapshot {
        BodyAttitudeSnapshot {
            position_i_km,
            velocity_i_km_s: [0.0; 3],
            q_bi,
            omega_b_rad_s: [0.0; 3],
        }
    }

    fn torque(model: &MagneticTorque, t: f64, snap: &BodyAttitudeSnapshot) -> [f64; 3] {
        let mut step = PerturbationStepContext::default();
        model
            .torque_b_nm(t, snap, &mut step)
            .expect("magnetic torque should evaluate")
            .torque_b_nm
    }

    #[test]
    fn magnetic_torque_matches_hand_cross_product_bit_exactly() {
        let m_res = [1.5, -0.4, 0.8];
        let q = quat_from_axis_angle([0.3, -0.5, 0.8], 1.1).unwrap();
        let r_i_km = [5000.0, -3000.0, 4000.0];
        let t = 1234.5;

        let model = MagneticTorque::new(m_res, Box::new(field())).unwrap();
        let tau = torque(&model, t, &snapshot(r_i_km, q));

        // Hand-computed oracle on an identically constructed field model;
        // tolerance 0 (bit-exact f64 equality).
        let expected = cross3(
            m_res,
            quat_rotate_inv(
                q,
                field()
                    .b_field_i_t(t, r_i_km)
                    .expect("valid magnetic-field evaluation"),
            ),
        );
        assert_eq!(tau, expected);
    }

    #[test]
    fn magnetic_torque_is_perpendicular_to_field() {
        // Plan key test: tau perpendicular to B (and to m_res) with the
        // floating-point exact-cancellation bound 1e-15 * |tau| * |B|.
        // Case tuple: (m_res, axis, r_i_km, angle, t).
        type PerpendicularityCase = ([f64; 3], [f64; 3], [f64; 3], f64, f64);
        let cases: [PerpendicularityCase; 3] = [
            (
                [1.5, -0.4, 0.8],
                [0.3, -0.5, 0.8],
                [5000.0, -3000.0, 4000.0],
                1.1,
                0.0,
            ),
            (
                [-0.2, 2.0, 0.5],
                [0.0, 0.0, 1.0],
                [7000.0, 0.0, 0.0],
                PI / 3.0,
                3600.0,
            ),
            (
                [0.9, 0.9, -1.3],
                [1.0, 1.0, 0.0],
                [-2000.0, 6500.0, -1500.0],
                2.4,
                86400.0,
            ),
        ];
        for (i, (m_res, axis, r_i_km, angle, t)) in cases.into_iter().enumerate() {
            let q = quat_from_axis_angle(axis, angle).unwrap();
            let model = MagneticTorque::new(m_res, Box::new(field())).unwrap();
            let tau = torque(&model, t, &snapshot(r_i_km, q));
            let b_b_t = quat_rotate_inv(
                q,
                field()
                    .b_field_i_t(t, r_i_km)
                    .expect("valid magnetic-field evaluation"),
            );

            assert!(norm3(tau) > 0.0, "case {i}: torque unexpectedly zero");
            let bound_b = 1.0e-15 * norm3(tau) * norm3(b_b_t);
            assert!(
                dot3(tau, b_b_t).abs() <= bound_b,
                "case {i}: |tau . B_b| = {:e} > {bound_b:e}",
                dot3(tau, b_b_t).abs(),
            );
            let bound_m = 1.0e-15 * norm3(tau) * norm3(m_res);
            assert!(
                dot3(tau, m_res).abs() <= bound_m,
                "case {i}: |tau . m_res| = {:e} > {bound_m:e}",
                dot3(tau, m_res).abs(),
            );
        }
    }

    #[test]
    fn magnetic_torque_vanishes_for_aligned_dipole() {
        let r_i_km = [6800.0, 500.0, -1200.0];
        let t = 42.0;
        // With q identity, B_b equals B_i; choose m_res parallel to it.
        let b_b_t = quat_rotate_inv(
            QUAT_IDENTITY,
            field()
                .b_field_i_t(t, r_i_km)
                .expect("valid magnetic-field evaluation"),
        );
        let m_res = scale3(b_b_t, 2.0e4);

        let model = MagneticTorque::new(m_res, Box::new(field())).unwrap();
        let tau = torque(&model, t, &snapshot(r_i_km, QUAT_IDENTITY));
        for (i, &component) in tau.iter().enumerate() {
            assert!(
                component.abs() <= 1.0e-18,
                "tau[{i}] = {component:e} > 1e-18 N*m for aligned dipole",
            );
        }
    }

    #[test]
    fn magnetic_torque_propagates_invalid_field_geometry() {
        let model = MagneticTorque::new([1.5, -0.4, 0.8], Box::new(field())).unwrap();
        for bad in [
            [f64::NAN, 0.0, 7000.0],
            [f64::INFINITY, 0.0, 0.0],
            [0.0, f64::NEG_INFINITY, 0.0],
        ] {
            let mut step = PerturbationStepContext::default();
            assert!(
                model
                    .torque_b_nm(0.0, &snapshot(bad, QUAT_IDENTITY), &mut step)
                    .is_err()
            );
        }
        // Non-finite attitude quaternion at a healthy position: the trait
        // contract demands zeros, never NaN.
        for bad_q in [
            [f64::NAN, 0.0, 0.0, 0.0],
            [f64::NAN; 4],
            [1.0, f64::INFINITY, 0.0, 0.0],
        ] {
            let tau = torque(&model, 0.0, &snapshot([5000.0, -3000.0, 4000.0], bad_q));
            assert_eq!(
                tau, [0.0; 3],
                "non-finite quaternion {bad_q:?} must return zeros",
            );
        }
        // Defensive constructor check on the residual dipole.
        assert!(matches!(
            MagneticTorque::new([f64::NAN, 0.0, 0.0], Box::new(field())),
            Err(LeibnizError::Validation(_)),
        ));
    }
}
