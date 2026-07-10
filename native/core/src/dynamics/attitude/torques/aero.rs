//! Aerodynamic torque model (M2).
//!
//! Cannonball drag force applied at a center-of-pressure lever arm:
//! `tau_b_nm = cp_offset_b_m x F_aero_B` with the lever arm in m (body axes)
//! and the force in N, so the torque is N*m directly. Positions/velocities
//! from the snapshot are inertial J2000 km, km/s (frozen unit convention);
//! the km->m conversion inside the force evaluation is a named, documented
//! conversion point (see `torque_b_nm`).
//!
//! # Reference point — lever arm about the center of mass
//!
//! The Euler equations in `attitude/rigid_body.rs` are written about the
//! spacecraft center of mass, so `cp_offset_b_m` handed to this model MUST
//! be the CP position relative to the COM. Mission specs define CP offsets
//! from the body-frame origin (`mission/attitude.rs`); `build_torque_models`
//! performs the named conversion `cp_offset_b_m - com_offset_b_m` before
//! construction. Direct constructors receive the COM-relative lever arm.
//!
//! Force and torque consume the same `AtmosphericRelativeFlow` abstraction;
//! the cannonball force has one implementation and is converted to
//! acceleration only by the translational drag path.
//!
//! # Frames note — providers shared with the drag force path
//!
//! The model carries the SAME optional central-body ephemeris and rotation
//! providers as the drag perturbation for its body (threaded by
//! `build_torque_models` via `PerturbationProviders::from_providers`):
//! positions are re-centered on the body ephemeris when present, and the
//! latitude/longitude handed to the atmosphere are computed from the
//! body-fixed rotation when present. Without providers the same fallbacks
//! as drag apply — raw propagation-origin coordinates and the
//! inertial-coordinate approximations `lat = atan2(r_z, |r_xy|)`,
//! `lon = atan2(r_y, r_x)` — so force and torque always sample the SAME
//! atmosphere (M2 force/torque consistency invariant).

use super::{BodyAttitudeSnapshot, TorqueEvaluation, TorqueModel};
use crate::{
    dynamics::dynamics::perturbations::{
        PerturbationProviders, PerturbationStepContext,
        atmospheric_flow::AtmosphericRelativeFlowEvaluator,
    },
    environment::atmosphere::AtmosphereModel,
    math::numerics::{
        math::{cross3, is_finite_vec3},
        quaternion::quat_rotate_inv,
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// tau = cp_offset_b_m x C_BI(q)^T F_i_n with the cannonball drag force
/// `F_i_n = -0.5 rho cd A |v_rel| v_rel` in N on inertial axes (v_rel in
/// m/s), so meters cross newtons yields N*m in body axes directly.
/// `cp_offset_b_m` is the lever arm about the center of mass (see the
/// module-level reference-point note).
pub(crate) struct AeroTorque {
    cd: f64,
    area_m2: f64,
    cp_offset_b_m: [f64; 3],
    flow: AtmosphericRelativeFlowEvaluator,
}

impl AeroTorque {
    pub(crate) fn new(
        cd: f64,
        area_m2: f64,
        cp_offset_b_m: [f64; 3],
        body_radius_km: f64,
        omega_rad_s: [f64; 3],
        atmosphere: Box<dyn AtmosphereModel>,
        providers: &PerturbationProviders,
    ) -> LeibnizResult<Self> {
        // Defensive checks mirroring TorqueModelConfig::Aero::validate for
        // direct (non-config) construction paths.
        if !cd.is_finite() || cd <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "aero torque: cd must be finite and positive (got {cd})",
            )));
        }
        if !area_m2.is_finite() || area_m2 <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "aero torque: area_m2 must be finite and positive (got {area_m2})",
            )));
        }
        if !is_finite_vec3(cp_offset_b_m) {
            return Err(LeibnizError::validation(format!(
                "aero torque: cp_offset_b_m must be finite (got {cp_offset_b_m:?})",
            )));
        }
        if !body_radius_km.is_finite() || body_radius_km < 0.0 {
            return Err(LeibnizError::validation(format!(
                "aero torque: body_radius_km must be finite and non-negative \
                 (got {body_radius_km})",
            )));
        }
        if !is_finite_vec3(omega_rad_s) {
            return Err(LeibnizError::validation(format!(
                "aero torque: omega_rad_s must be finite (got {omega_rad_s:?})",
            )));
        }
        Ok(Self {
            cd,
            area_m2,
            cp_offset_b_m,
            flow: AtmosphericRelativeFlowEvaluator::from_providers(
                body_radius_km,
                omega_rad_s,
                providers,
                atmosphere,
            )?,
        })
    }
}

impl TorqueModel for AeroTorque {
    fn term_id(&self) -> &'static str {
        "aero"
    }

    fn torque_b_nm(
        &self,
        t: f64,
        snapshot: &BodyAttitudeSnapshot,
        step: &mut PerturbationStepContext,
    ) -> LeibnizResult<TorqueEvaluation> {
        let r = snapshot.position_i_km;
        let v = snapshot.velocity_i_km_s;
        let flow = self.flow.sample(t, r, v, step)?;
        let f_i_n = flow.drag_force_i_n(self.cd, self.area_m2)?;
        // Body-to-inertial quaternion: the inverse maps inertial -> body.
        let f_b_n = quat_rotate_inv(snapshot.q_bi, f_i_n);
        // meters x newtons = N*m.
        let tau = cross3(self.cp_offset_b_m, f_b_n);
        if !is_finite_vec3(tau) {
            return Err(LeibnizError::runtime(
                "aerodynamic torque evaluation produced non-finite components",
            ));
        }
        Ok(TorqueEvaluation::new(tau).with_density_provenance(flow.density().provenance().clone()))
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use super::*;
    use crate::{
        dynamics::dynamics::{
            DynamicsState, TranslationalMassState7, TranslationalState6,
            perturbations::{
                Perturbation,
                drag::{DragConfig, DragWithAtmosphereModel},
                ephemeris::EphemerisProvider,
                rotation::RotationProvider,
            },
        },
        environment::atmosphere::{AtmosphereError, DensitySample, DensitySource},
        math::numerics::{
            math::{norm3, scale3, sub3},
            quaternion::{QUAT_IDENTITY, Quat, quat_from_axis_angle},
        },
        runtime::units::{AreaM2, BodyRadiusKm},
    };

    const EARTH_RADIUS_KM: f64 = 6378.0;
    const EARTH_OMEGA_RAD_S: [f64; 3] = [0.0, 0.0, 7.292_115_0e-5];
    const RHO_400KM_KG_M3: f64 = 2.36e-12;

    struct FixedAtmosphere(f64);

    struct FailingAtmosphere;

    impl AtmosphereModel for FixedAtmosphere {
        fn source(&self) -> DensitySource {
            DensitySource::Other("fixed-test")
        }

        fn density_sample(
            &self,
            _t: f64,
            _altitude_km: f64,
            _lat_rad: f64,
            _lon_rad: f64,
        ) -> Result<DensitySample, AtmosphereError> {
            DensitySample::primary(self.0, self.source())
        }
    }

    impl AtmosphereModel for FailingAtmosphere {
        fn source(&self) -> DensitySource {
            DensitySource::Other("failing-aero-test")
        }

        fn density_sample(
            &self,
            _t: f64,
            _altitude_km: f64,
            _lat_rad: f64,
            _lon_rad: f64,
        ) -> Result<DensitySample, AtmosphereError> {
            Err(AtmosphereError::model_failure(
                self.source(),
                "aero density provider failed",
            ))
        }
    }

    /// Latitude/longitude-dependent atmosphere: sensitive to the exact
    /// body-fixed point sampled, so any frame divergence between the drag
    /// force and the aero torque shows up as a density mismatch.
    struct LatLonAtmosphere;

    impl AtmosphereModel for LatLonAtmosphere {
        fn source(&self) -> DensitySource {
            DensitySource::Other("lat-lon-test")
        }

        fn density_sample(
            &self,
            _t: f64,
            _altitude_km: f64,
            lat_rad: f64,
            lon_rad: f64,
        ) -> Result<DensitySample, AtmosphereError> {
            DensitySample::primary(
                1.0e-12 * (1.5 + lon_rad.sin()) * (1.2 + 0.5 * lat_rad.sin()),
                self.source(),
            )
        }
    }

    fn snapshot(
        position_i_km: [f64; 3],
        velocity_i_km_s: [f64; 3],
        q_bi: Quat,
    ) -> BodyAttitudeSnapshot {
        BodyAttitudeSnapshot {
            position_i_km,
            velocity_i_km_s,
            q_bi,
            omega_b_rad_s: [0.0; 3],
        }
    }

    fn torque(model: &AeroTorque, snap: &BodyAttitudeSnapshot) -> [f64; 3] {
        torque_at(model, 0.0, snap)
    }

    fn torque_at(model: &AeroTorque, t: f64, snap: &BodyAttitudeSnapshot) -> [f64; 3] {
        let mut step = PerturbationStepContext::default();
        model
            .torque_b_nm(t, snap, &mut step)
            .expect("aerodynamic torque should evaluate")
            .torque_b_nm
    }

    fn aero(cp_offset_b_m: [f64; 3], omega_rad_s: [f64; 3], rho: f64) -> AeroTorque {
        AeroTorque::new(
            2.2,
            10.0,
            cp_offset_b_m,
            EARTH_RADIUS_KM,
            omega_rad_s,
            Box::new(FixedAtmosphere(rho)),
            &PerturbationProviders::default(),
        )
        .unwrap()
    }

    fn assert_rel_close(actual: f64, expected: f64, rel_tol: f64, label: &str) {
        let err = (actual - expected).abs();
        assert!(
            err <= rel_tol * expected.abs(),
            "{label}: actual {actual:e}, expected {expected:e}, |err| = {err:e} \
             > rel {rel_tol:e}",
        );
    }

    /// Plan key force/torque consistency test: the torque must equal the
    /// drag-perturbation force (reconstructed in N) applied at the CP offset.
    #[test]
    fn aero_torque_matches_drag_force_times_cp_offset() {
        let cp = [0.4, -0.1, 0.25];
        let drag = DragWithAtmosphereModel::new(
            DragConfig {
                cd: 2.2,
                area_m2: AreaM2::new(10.0),
                body_radius_km: BodyRadiusKm::new(EARTH_RADIUS_KM),
                omega: EARTH_OMEGA_RAD_S,
            },
            &PerturbationProviders::default(),
            Box::new(FixedAtmosphere(RHO_400KM_KG_M3)),
        )
        .expect("drag model should build");
        let model = aero(cp, EARTH_OMEGA_RAD_S, RHO_400KM_KG_M3);

        let mass_kg = 500.0;
        let cases: [([f64; 3], [f64; 3], Quat); 2] = [
            (
                [6778.0, 0.0, 0.0],
                [0.0, 7.67, 0.0],
                quat_from_axis_angle([0.2, -1.0, 0.4], 0.9).unwrap(),
            ),
            // Second state with nonzero z components (r_mag = 7000 km).
            (
                [6000.0, 2000.0, 3000.0],
                [0.5, 7.0, 1.5],
                quat_from_axis_angle([1.0, 0.7, -0.3], -1.3).unwrap(),
            ),
        ];

        for (case_index, (position, velocity, q_bi)) in cases.into_iter().enumerate() {
            let state = TranslationalMassState7 {
                translational: TranslationalState6 { position, velocity },
                mass_kg,
            };
            let mut accel_km_s2 = [0.0; 3];
            drag.acceleration_for_state(0.0, &state.encode(), &mut accel_km_s2)
                .expect("drag should evaluate");
            // Drag yields km/s^2; times mass (kg) times 1000 (m per km)
            // reconstructs the inertial force in newtons.
            let f_i_n = scale3(accel_km_s2, mass_kg * 1000.0);
            let expected = cross3(cp, quat_rotate_inv(q_bi, f_i_n));

            let tau = torque(&model, &snapshot(position, velocity, q_bi));
            for (axis, (&actual, &exp)) in tau.iter().zip(expected.iter()).enumerate() {
                assert!(
                    exp != 0.0,
                    "case {case_index}: expected torque component {axis} must be \
                     nonzero for this geometry",
                );
                assert_rel_close(
                    actual,
                    exp,
                    1.0e-12,
                    &format!("case {case_index}: tau[{axis}]"),
                );
            }
        }
    }

    /// Force/torque consistency with the SAME rotation + ephemeris providers
    /// the drag force path uses and a lat/lon-dependent atmosphere: the
    /// torque must equal the drag force (reconstructed in N) applied at the
    /// CP offset. Fails if the torque re-derives lat/lon from raw inertial
    /// coordinates or skips the ephemeris re-centering.
    #[test]
    fn drag_force_and_aero_torque_consume_identical_relative_flow() {
        use std::sync::Arc;

        // Nontrivial constant inertial->fixed rotation (R3(0.7)) and a moving
        // central-body ephemeris relative to the propagation origin.
        let (sin_t, cos_t) = 0.7_f64.sin_cos();
        let rotation = Arc::new(
            RotationProvider::new_constant([
                [cos_t, sin_t, 0.0],
                [-sin_t, cos_t, 0.0],
                [0.0, 0.0, 1.0],
            ])
            .expect("test rotation should be proper SO(3)"),
        );
        let cb = Arc::new(
            EphemerisProvider::new_with_state_samples(
                Arc::<[f64]>::from(vec![
                    200.0, -300.0, 150.0, // t = 0
                    210.0, -280.0, 140.0, // t = 10; velocity = [1, 2, -1]
                ]),
                Arc::<[f64]>::from(vec![
                    1.0, 2.0, -1.0, // t = 0
                    1.0, 2.0, -1.0, // t = 10
                ]),
                Arc::<[f64]>::from(vec![0.0, 10.0]),
            )
            .expect("central-body provider should build"),
        );
        let providers = PerturbationProviders {
            ephemeris: Some(cb),
            rotation: Some(rotation),
            ..PerturbationProviders::default()
        };

        let cp = [0.4, -0.1, 0.25];
        let drag = DragWithAtmosphereModel::new(
            DragConfig {
                cd: 2.2,
                area_m2: AreaM2::new(10.0),
                body_radius_km: BodyRadiusKm::new(EARTH_RADIUS_KM),
                omega: EARTH_OMEGA_RAD_S,
            },
            &providers,
            Box::new(LatLonAtmosphere),
        )
        .expect("drag model should build");
        let model = AeroTorque::new(
            2.2,
            10.0,
            cp,
            EARTH_RADIUS_KM,
            EARTH_OMEGA_RAD_S,
            Box::new(LatLonAtmosphere),
            &providers,
        )
        .expect("aero torque with providers should build");

        let mass_kg = 500.0;
        let t = 5.0;
        let position = [6800.0, 1700.0, 900.0];
        let velocity = [0.3, 7.4, 0.8];
        let q_bi = quat_from_axis_angle([0.2, -1.0, 0.4], 0.9).unwrap();

        let state = TranslationalMassState7 {
            translational: TranslationalState6 { position, velocity },
            mass_kg,
        };
        let mut accel_km_s2 = [0.0; 3];
        drag.acceleration_for_state(t, &state.encode(), &mut accel_km_s2)
            .expect("drag should evaluate");
        // km/s^2 * kg * (m per km) reconstructs the inertial force in N.
        let f_i_n = scale3(accel_km_s2, mass_kg * 1000.0);
        let expected = cross3(cp, quat_rotate_inv(q_bi, f_i_n));

        let tau = torque_at(&model, t, &snapshot(position, velocity, q_bi));
        for (axis, (&actual, &exp)) in tau.iter().zip(expected.iter()).enumerate() {
            assert!(
                exp != 0.0,
                "expected torque component {axis} must be nonzero for this geometry",
            );
            assert_rel_close(actual, exp, 1.0e-12, &format!("provider tau[{axis}]"));
        }

        // The providers must actually matter: a provider-free model over the
        // same lat/lon-dependent atmosphere gives a DIFFERENT torque.
        let bare = AeroTorque::new(
            2.2,
            10.0,
            cp,
            EARTH_RADIUS_KM,
            EARTH_OMEGA_RAD_S,
            Box::new(LatLonAtmosphere),
            &PerturbationProviders::default(),
        )
        .expect("provider-free aero torque should build");
        let tau_bare = torque_at(&bare, t, &snapshot(position, velocity, q_bi));
        assert!(
            tau.iter()
                .zip(tau_bare.iter())
                .any(|(&a, &b)| (a - b).abs() > 1.0e-9 * a.abs().max(b.abs())),
            "provider-backed torque must differ from the provider-free \
             fallback in this geometry: {tau:?} vs {tau_bare:?}",
        );
    }

    /// Same reference numbers as drag_magnitude_matches_si_formula_at_400km:
    /// |tau| = |cp x F| = |F| for cp = [1,0,0] orthogonal to F.
    #[test]
    fn aero_torque_magnitude_matches_si_closed_form_at_400km() {
        let model = aero([1.0, 0.0, 0.0], [0.0; 3], RHO_400KM_KG_M3);
        let tau = torque(
            &model,
            &snapshot([6778.0, 0.0, 0.0], [0.0, 7.67, 0.0], QUAT_IDENTITY),
        );
        let tau_mag = norm3(tau);
        // 0.5 * rho * cd * A * v^2 with v = 7670 m/s.
        let expected_nm = 0.5 * RHO_400KM_KG_M3 * 2.2 * 10.0 * 7670.0_f64 * 7670.0;
        assert_rel_close(tau_mag, expected_nm, 1.0e-3, "|tau| at 400 km");
    }

    #[test]
    fn aero_torque_propagates_atmosphere_failure() {
        let model = AeroTorque::new(
            2.2,
            10.0,
            [1.0, 0.0, 0.0],
            EARTH_RADIUS_KM,
            [0.0; 3],
            Box::new(FailingAtmosphere),
            &PerturbationProviders::default(),
        )
        .expect("aero model should build");
        let mut step = PerturbationStepContext::default();

        let error = model
            .torque_b_nm(
                0.0,
                &snapshot([6778.0, 0.0, 0.0], [0.0, 7.67, 0.0], QUAT_IDENTITY),
                &mut step,
            )
            .expect_err("atmosphere failure must escape the aerodynamic torque path");

        assert!(error.to_string().contains("aero density provider failed"));
    }

    #[test]
    fn aero_torque_propagates_rotation_coverage_failure() {
        let rotation = Arc::new(
            RotationProvider::new_sampled(
                Arc::from(vec![
                    1.0, 0.0, 0.0, // t = 0 row 1
                    0.0, 1.0, 0.0, // t = 0 row 2
                    0.0, 0.0, 1.0, // t = 0 row 3
                    1.0, 0.0, 0.0, // t = 1 row 1
                    0.0, 1.0, 0.0, // t = 1 row 2
                    0.0, 0.0, 1.0, // t = 1 row 3
                ]),
                Arc::from(vec![0.0, 1.0]),
            )
            .expect("sampled identity rotation should build"),
        );
        let providers = PerturbationProviders {
            rotation: Some(rotation),
            ..PerturbationProviders::default()
        };
        let model = AeroTorque::new(
            2.2,
            10.0,
            [1.0, 0.0, 0.0],
            EARTH_RADIUS_KM,
            [0.0; 3],
            Box::new(FixedAtmosphere(RHO_400KM_KG_M3)),
            &providers,
        )
        .expect("aero model should build");
        let mut step = PerturbationStepContext::default();

        let error = model
            .torque_b_nm(
                2.0,
                &snapshot([6_778.0, 0.0, 0.0], [0.0, 7.67, 0.0], QUAT_IDENTITY),
                &mut step,
            )
            .expect_err("aero torque must reject a rotation query beyond prepared coverage");

        assert!(
            error
                .to_string()
                .contains("outside closed sampled interval")
        );
    }

    /// The internal force direction (recovered from torques at two CP
    /// offsets, identity attitude so body == inertial) must oppose the
    /// corotating relative wind v - omega x r.
    #[test]
    fn aero_force_opposes_relative_wind_with_corotation() {
        let position = [6778.0, 0.0, 0.0];
        let velocity = [0.3, 7.67, 0.5];
        let model_x = aero([1.0, 0.0, 0.0], EARTH_OMEGA_RAD_S, RHO_400KM_KG_M3);
        let model_y = aero([0.0, 1.0, 0.0], EARTH_OMEGA_RAD_S, RHO_400KM_KG_M3);

        let tau_x = torque(&model_x, &snapshot(position, velocity, QUAT_IDENTITY));
        let tau_y = torque(&model_y, &snapshot(position, velocity, QUAT_IDENTITY));
        // cp = e1: tau = [0, -Fz, Fy]; cp = e2: tau = [Fz, 0, -Fx].
        let force = [-tau_y[2], tau_x[2], -tau_x[1]];
        let v_rel = sub3(velocity, cross3(EARTH_OMEGA_RAD_S, position));

        let force_mag = norm3(force);
        let v_rel_mag = norm3(v_rel);
        assert!(force_mag > 0.0 && v_rel_mag > 0.0);
        let normalized_dot =
            crate::math::numerics::math::dot3(force, v_rel) / (force_mag * v_rel_mag);
        assert!(
            (normalized_dot + 1.0).abs() <= 1.0e-15,
            "normalized dot {normalized_dot} must equal -1 within 1e-15",
        );
    }

    #[test]
    fn aero_torque_rejects_invalid_geometry_but_vacuum_is_zero() {
        // Altitude below the surface (r_mag < body radius) is invalid
        // geometry, not a physical vacuum result.
        let model = aero([1.0, 0.0, 0.0], [0.0; 3], RHO_400KM_KG_M3);
        model
            .torque_b_nm(
                0.0,
                &snapshot([6000.0, 0.0, 0.0], [0.0, 7.67, 0.0], QUAT_IDENTITY),
                &mut PerturbationStepContext::default(),
            )
            .expect_err("inside-body aerodynamic geometry must fail explicitly");

        // Vacuum (zero density).
        let vacuum = aero([1.0, 0.0, 0.0], [0.0; 3], 0.0);
        let tau = torque(
            &vacuum,
            &snapshot([6778.0, 0.0, 0.0], [0.0, 7.67, 0.0], QUAT_IDENTITY),
        );
        assert_eq!(tau, [0.0; 3]);

        // Degenerate radius r_mag < 1 km (body radius 0 so the h guard does
        // not fire first).
        let point_body = AeroTorque::new(
            2.2,
            10.0,
            [1.0, 0.0, 0.0],
            0.0,
            [0.0; 3],
            Box::new(FixedAtmosphere(RHO_400KM_KG_M3)),
            &PerturbationProviders::default(),
        )
        .unwrap();
        point_body
            .torque_b_nm(
                0.0,
                &snapshot([0.5, 0.2, 0.1], [0.0, 7.67, 0.0], QUAT_IDENTITY),
                &mut PerturbationStepContext::default(),
            )
            .expect_err("singular aerodynamic radius must fail explicitly");
    }

    #[test]
    fn aero_torque_zero_for_zero_cp_offset() {
        let model = aero([0.0; 3], EARTH_OMEGA_RAD_S, RHO_400KM_KG_M3);
        let tau = torque(
            &model,
            &snapshot([6778.0, 0.0, 0.0], [0.0, 7.67, 0.0], QUAT_IDENTITY),
        );
        assert_eq!(tau, [0.0; 3]);
    }

    #[test]
    fn aero_torque_rejects_non_finite_state() {
        let model = aero([1.0, 0.0, 0.0], EARTH_OMEGA_RAD_S, RHO_400KM_KG_M3);
        for invalid_snapshot in [
            snapshot([f64::NAN, 0.0, 0.0], [0.0, 7.67, 0.0], QUAT_IDENTITY),
            snapshot([6778.0, 0.0, 0.0], [0.0, f64::NAN, 0.0], QUAT_IDENTITY),
        ] {
            let mut step = PerturbationStepContext::default();
            assert!(
                model
                    .torque_b_nm(0.0, &invalid_snapshot, &mut step)
                    .is_err(),
                "non-finite truth state must be an error, not fabricated zero torque",
            );
        }
    }

    #[test]
    fn aero_constructor_rejects_degenerate_inputs() {
        fn build(
            cd: f64,
            area_m2: f64,
            cp: [f64; 3],
            radius_km: f64,
            omega: [f64; 3],
        ) -> LeibnizResult<AeroTorque> {
            AeroTorque::new(
                cd,
                area_m2,
                cp,
                radius_km,
                omega,
                Box::new(FixedAtmosphere(RHO_400KM_KG_M3)),
                &PerturbationProviders::default(),
            )
        }
        let cp = [0.4, -0.1, 0.25];
        for bad in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            assert!(build(bad, 10.0, cp, EARTH_RADIUS_KM, [0.0; 3]).is_err());
            assert!(build(2.2, bad, cp, EARTH_RADIUS_KM, [0.0; 3]).is_err());
        }
        assert!(build(2.2, 10.0, [f64::NAN, 0.0, 0.0], EARTH_RADIUS_KM, [0.0; 3]).is_err());
        assert!(build(2.2, 10.0, cp, -1.0, [0.0; 3]).is_err());
        assert!(build(2.2, 10.0, cp, f64::NAN, [0.0; 3]).is_err());
        assert!(build(2.2, 10.0, cp, EARTH_RADIUS_KM, [f64::NAN, 0.0, 0.0]).is_err());
        // Zero body radius (airless / point body) is legitimately allowed.
        assert!(build(2.2, 10.0, cp, 0.0, [0.0; 3]).is_ok());
    }
}
