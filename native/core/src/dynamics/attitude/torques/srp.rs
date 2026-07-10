//! Solar-radiation-pressure torque model.
//!
//! Cannonball SRP force applied at a center-of-pressure lever arm:
//! `tau_b_nm = cp_offset_b_m x F_srp_B` with the lever arm in m (body axes)
//! and the force in N, so the torque is N*m directly. Shadowing MUST use the
//! shared `crate::environment::eclipse` shadow functions (plan M2 mandate:
//! force and torque paths use the SAME shadow geometry). Sun/occulting-body
//! positions are read from prepare-time `EphemerisProvider`s (inertial J2000
//! km), never live SPICE calls.
//!
//! # Reference point — lever arm about the center of mass
//!
//! The Euler equations in `attitude/rigid_body.rs` are written about the
//! spacecraft center of mass, so `cp_offset_b_m` handed to this model MUST
//! be the CP position relative to the COM. Mission specs define CP offsets
//! from the body-frame origin (`mission/attitude.rs`); `build_torque_models`
//! performs the named conversion `cp_offset_b_m - com_offset_b_m` before
//! construction. Direct constructors receive the COM-relative lever arm.

use std::sync::Arc;

use super::{BodyAttitudeSnapshot, TorqueEvaluation, TorqueModel};
use crate::{
    dynamics::dynamics::perturbations::{
        PerturbationProviders, PerturbationStepContext, ephemeris::EphemerisProvider, srp::AU_KM,
    },
    environment::eclipse::EclipseModel,
    math::numerics::{
        math::{cross3, norm3, scale3, sub3},
        quaternion::quat_rotate_inv,
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Solar radiation pressure at 1 AU in SI units: 4.56e-6 N/m^2.
///
/// # UNITS NOTE — named conversion point
///
/// This is the SAME physical constant as the force path's `P_SR_KM`
/// (4.56e-9 kg/(km*s^2) in `dynamics/dynamics/perturbations/srp.rs`), here
/// expressed in N/m^2 because the torque path works in SI force units:
/// pressure (N/m^2) x area (m^2) gives newtons, and the CP offset in m then
/// yields N*m directly.
const P_SR_N_M2: f64 = 4.56e-6;

pub(crate) struct SrpTorque {
    cr: f64,
    area_m2: f64,
    cp_offset_b_m: [f64; 3],
    occulting_body_radius_km: f64,
    sun_radius_km: f64,
    eclipse_model: EclipseModel,
    sun_provider: std::sync::Arc<EphemerisProvider>,
    shadow_body_provider: Option<std::sync::Arc<EphemerisProvider>>,
}

impl SrpTorque {
    pub(crate) fn new(
        cr: f64,
        area_m2: f64,
        cp_offset_b_m: [f64; 3],
        occulting_body_radius_km: f64,
        sun_radius_km: f64,
        eclipse_model: EclipseModel,
        providers: &PerturbationProviders,
    ) -> LeibnizResult<Self> {
        if !sun_radius_km.is_finite() || sun_radius_km <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "SRP torque Sun radius must be positive finite, got {sun_radius_km}",
            )));
        }
        if !occulting_body_radius_km.is_finite() || occulting_body_radius_km <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "SRP torque occulting-body radius must be positive finite, got \
                 {occulting_body_radius_km}",
            )));
        }
        let sun_provider: Arc<EphemerisProvider> = providers
            .sun
            .as_ref()
            .ok_or_else(|| {
                LeibnizError::ValueError(
                    "SRP torque requires sun ephemeris (sun_positions_flat)".into(),
                )
            })?
            .clone();
        Ok(Self {
            cr,
            area_m2,
            cp_offset_b_m,
            occulting_body_radius_km,
            sun_radius_km,
            eclipse_model,
            sun_provider,
            shadow_body_provider: providers.ephemeris.clone(),
        })
    }
}

impl TorqueModel for SrpTorque {
    fn term_id(&self) -> &'static str {
        "srp"
    }

    fn torque_b_nm(
        &self,
        t: f64,
        snapshot: &BodyAttitudeSnapshot,
        step: &mut PerturbationStepContext,
    ) -> LeibnizResult<TorqueEvaluation> {
        // Mirrors the force path (perturbations/srp.rs
        // acceleration_for_state_impl) but in SI force units. Invalid
        // environment geometry propagates as an error rather than a physical
        // zero torque.
        let sun = self.sun_provider.try_position_at_in_step(t, step)?;
        let r = snapshot.position_i_km;
        // Points from the Sun to the spacecraft, so a positive `factor`
        // pushes anti-sunward, matching the force path.
        let to_sun = sub3(r, sun);
        let r_sun = norm3(to_sun);
        if !r_sun.is_finite() || r_sun < 1.0 {
            return Err(LeibnizError::runtime(format!(
                "SRP torque Sun-spacecraft geometry is singular at distance {r_sun} km",
            )));
        }

        let body_pos = if let Some(ref prov) = self.shadow_body_provider {
            prov.try_position_at_in_step(t, step)?
        } else {
            // Central-body origin, exactly like the force path.
            [0.0, 0.0, 0.0]
        };
        let nu = crate::environment::eclipse::shadow_fraction(
            self.eclipse_model,
            r,
            sun,
            body_pos,
            self.sun_radius_km,
            self.occulting_body_radius_km,
        )?;
        if nu < 1.0e-10 {
            return Ok(TorqueEvaluation::zero());
        }

        // Newtons on inertial axes: to_sun / r_sun is the unit anti-sunward
        // direction, (AU/r_sun)^2 is the inverse-square falloff from 1 AU.
        let factor =
            nu * P_SR_N_M2 * self.cr * self.area_m2 * (AU_KM * AU_KM) / (r_sun * r_sun) / r_sun;
        if !factor.is_finite() {
            return Err(LeibnizError::runtime(
                "SRP torque evaluation produced a non-finite force scale",
            ));
        }
        let f_i_n = scale3(to_sun, factor);
        // Body-frame force (frozen convention: v_B = C_BI(q)^T v_I), then
        // meters cross newtons equals N*m directly.
        let f_b_n = quat_rotate_inv(snapshot.q_bi, f_i_n);
        let tau = cross3(self.cp_offset_b_m, f_b_n);
        if tau.iter().all(|c| c.is_finite()) {
            Ok(TorqueEvaluation::new(tau))
        } else {
            Err(LeibnizError::runtime(
                "SRP torque evaluation produced a non-finite torque",
            ))
        }
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use super::{AU_KM, EclipseModel, P_SR_N_M2, SrpTorque};
    use crate::{
        dynamics::{
            attitude::torques::{BodyAttitudeSnapshot, TorqueModel},
            dynamics::{
                DynamicsState, TranslationalMassState7, TranslationalState6,
                perturbations::{
                    Perturbation, PerturbationProviders, PerturbationStepContext,
                    config::SrpConfig, ephemeris::EphemerisProvider, srp::SolarRadiationPressure,
                },
            },
        },
        math::numerics::{
            math::{cross3, scale3},
            quaternion::{QUAT_IDENTITY, Quat, quat_from_axis_angle, quat_rotate_inv},
        },
    };

    const CR: f64 = 1.2;
    const AREA_M2: f64 = 2.0;
    const SUN_RADIUS_KM: f64 = 696_340.0;
    const EARTH_RADIUS_KM: f64 = 6378.0;

    fn fixed_sun_provider() -> Arc<EphemerisProvider> {
        Arc::new(
            EphemerisProvider::new(
                Arc::<[f64]>::from(vec![AU_KM, 0.0, 0.0]),
                Arc::<[f64]>::from(vec![0.0]),
            )
            .expect("sun provider should build"),
        )
    }

    fn origin_body_provider() -> Arc<EphemerisProvider> {
        Arc::new(
            EphemerisProvider::new(
                Arc::<[f64]>::from(vec![0.0, 0.0, 0.0]),
                Arc::<[f64]>::from(vec![0.0]),
            )
            .expect("occulting-body provider should build"),
        )
    }

    fn distant_body_provider() -> Arc<EphemerisProvider> {
        Arc::new(
            EphemerisProvider::new(
                Arc::<[f64]>::from(vec![0.0, AU_KM, 0.0]),
                Arc::<[f64]>::from(vec![0.0]),
            )
            .expect("distant occulting-body provider should build"),
        )
    }

    fn unshadowed_providers() -> PerturbationProviders {
        PerturbationProviders {
            sun: Some(fixed_sun_provider()),
            ephemeris: Some(distant_body_provider()),
            ..PerturbationProviders::default()
        }
    }

    fn shadowing_providers() -> PerturbationProviders {
        PerturbationProviders {
            sun: Some(fixed_sun_provider()),
            ephemeris: Some(origin_body_provider()),
            ..PerturbationProviders::default()
        }
    }

    fn snapshot(position_i_km: [f64; 3], q_bi: Quat) -> BodyAttitudeSnapshot {
        BodyAttitudeSnapshot {
            position_i_km,
            velocity_i_km_s: [0.0; 3],
            q_bi,
            omega_b_rad_s: [0.0; 3],
        }
    }

    fn torque(model: &SrpTorque, snap: &BodyAttitudeSnapshot) -> [f64; 3] {
        let mut step = PerturbationStepContext::default();
        model
            .torque_b_nm(0.0, snap, &mut step)
            .expect("SRP torque should evaluate")
            .torque_b_nm
    }

    fn unshadowed_torque(cp_offset_b_m: [f64; 3]) -> SrpTorque {
        SrpTorque::new(
            CR,
            AREA_M2,
            cp_offset_b_m,
            EARTH_RADIUS_KM,
            SUN_RADIUS_KM,
            EclipseModel::Cylindrical,
            &unshadowed_providers(),
        )
        .expect("sun provider should satisfy SRP torque construction")
    }

    #[test]
    fn srp_torque_matches_force_path_times_cp_offset() {
        // Plan M2 key force/torque consistency test: identical parameters in
        // both paths must give tau = cp x C_BI(q)^T (m * a), with the force
        // reconstructed in N from the km/s^2 acceleration.
        let cp_offset_b_m = [0.3, -0.2, 0.5];
        let mass_kg = 250.0;
        let q = quat_from_axis_angle([1.0, -2.0, 0.5], 0.9).expect("axis-angle quat");

        let force_path = SolarRadiationPressure::new(
            SrpConfig {
                occulting_body: crate::mission::scenario::BodyRegistryKey::new("earth")
                    .expect("body id should build"),
                cr: CR,
                area_m2: crate::runtime::units::AreaM2::new(AREA_M2),
                occulting_body_radius_km: crate::runtime::units::BodyRadiusKm::new(EARTH_RADIUS_KM),
                sun_radius_km: crate::runtime::units::BodyRadiusKm::new(SUN_RADIUS_KM),
                eclipse_model: EclipseModel::Cylindrical,
            },
            &unshadowed_providers(),
        )
        .expect("sun provider should satisfy SRP construction");
        let torque_path = unshadowed_torque(cp_offset_b_m);

        for position_km in [[7000.0, 100.0, -200.0], [-500.0, 8000.0, 3000.0]] {
            let state = TranslationalMassState7 {
                translational: TranslationalState6 {
                    position: position_km,
                    velocity: [0.0, 7.5, 0.0],
                },
                mass_kg,
            };
            let mut accel_km_s2 = [0.0; 3];
            force_path
                .acceleration_for_state(0.0, &state.encode(), &mut accel_km_s2)
                .expect("SRP force should evaluate");
            assert!(
                accel_km_s2.iter().any(|&c| c != 0.0),
                "test geometry must produce a nonzero SRP acceleration",
            );

            // Force reconstruction: a [km/s^2] * m [kg] is kg*km/s^2; the
            // 1000.0 converts km to m so f_i_n is in newtons.
            let f_i_n = scale3(accel_km_s2, mass_kg * 1000.0);
            let expected = cross3(cp_offset_b_m, quat_rotate_inv(q, f_i_n));

            let tau = torque(&torque_path, &snapshot(position_km, q));
            for i in 0..3 {
                assert!(
                    expected[i] != 0.0,
                    "component {i}: consistency check needs a nonzero expectation",
                );
                let rel = ((tau[i] - expected[i]) / expected[i]).abs();
                assert!(
                    rel <= 1.0e-12,
                    "component {i} at {position_km:?}: tau {:e} vs expected {:e} \
                     (rel {rel:e} > 1e-12)",
                    tau[i],
                    expected[i],
                );
            }
        }
    }

    #[test]
    fn srp_torque_zero_for_zero_cp_offset() {
        let model = unshadowed_torque([0.0, 0.0, 0.0]);
        let q = quat_from_axis_angle([0.4, 1.0, -0.3], 1.3).expect("axis-angle quat");
        let tau = torque(&model, &snapshot([7000.0, 100.0, -200.0], q));
        assert_eq!(tau, [0.0; 3], "zero CP offset must give exact zero torque");
    }

    #[test]
    fn srp_torque_zero_in_umbra() {
        // Cylindrical umbra: sun at 1 AU on +x, occulting body at the origin
        // with radius 6378 km, spacecraft on the anti-sun axis.
        let model = SrpTorque::new(
            CR,
            AREA_M2,
            [0.3, -0.2, 0.5],
            EARTH_RADIUS_KM,
            SUN_RADIUS_KM,
            EclipseModel::Cylindrical,
            &shadowing_providers(),
        )
        .expect("providers should satisfy SRP torque construction");
        let tau = torque(&model, &snapshot([-7000.0, 0.0, 0.0], QUAT_IDENTITY));
        assert_eq!(tau, [0.0; 3], "umbra torque must be exactly zero");
    }

    #[test]
    fn srp_torque_sign_is_anti_sunward_lever() {
        // Identity attitude, sun on +x at exactly 1 AU, CP offset +z: the
        // anti-sunward force is [-F, 0, 0] in body axes, so the torque is
        // cross([0,0,1], [-F,0,0]) = [0, -F, 0].
        let model = unshadowed_torque([0.0, 0.0, 1.0]);
        let tau = torque(&model, &snapshot([0.0, 0.0, 0.0], QUAT_IDENTITY));

        let f_n = P_SR_N_M2 * CR * AREA_M2; // force magnitude at 1 AU, N
        let expected = cross3([0.0, 0.0, 1.0], [-f_n, 0.0, 0.0]);
        assert_eq!(expected, [0.0, -f_n, 0.0], "hand cross-product pattern");

        assert_eq!(tau[0], 0.0, "tau_x must be exactly zero");
        assert_eq!(tau[2], 0.0, "tau_z must be exactly zero");
        let rel = ((tau[1] - expected[1]) / expected[1]).abs();
        assert!(
            rel <= 1.0e-15,
            "tau_y {:e} vs hand cross product {:e} (rel {rel:e} > 1e-15)",
            tau[1],
            expected[1],
        );
        assert!(
            tau[1] < 0.0,
            "lever about +z of an anti-sunward force is -y"
        );
    }

    #[test]
    fn srp_torque_rejects_invalid_environment_and_attitude_geometry() {
        let model = unshadowed_torque([0.3, -0.2, 0.5]);

        // Spacecraft closer than 1 km to the Sun is invalid geometry.
        let mut step = PerturbationStepContext::default();
        assert!(
            model
                .torque_b_nm(0.0, &snapshot([AU_KM, 0.0, 0.0], QUAT_IDENTITY), &mut step,)
                .is_err()
        );

        // Non-finite position propagates as an error.
        assert!(
            model
                .torque_b_nm(
                    0.0,
                    &snapshot([f64::NAN, 0.0, 0.0], QUAT_IDENTITY),
                    &mut step,
                )
                .is_err()
        );

        // Non-finite attitude cannot be published as zero torque either.
        assert!(
            model
                .torque_b_nm(
                    0.0,
                    &snapshot([7000.0, 100.0, -200.0], [f64::NAN; 4]),
                    &mut step,
                )
                .is_err()
        );
    }

    #[test]
    fn srp_torque_propagates_degenerate_eclipse_geometry() {
        let providers = PerturbationProviders {
            sun: Some(origin_body_provider()),
            ephemeris: Some(origin_body_provider()),
            ..PerturbationProviders::default()
        };
        let model = SrpTorque::new(
            CR,
            AREA_M2,
            [0.3, -0.2, 0.5],
            EARTH_RADIUS_KM,
            SUN_RADIUS_KM,
            EclipseModel::Conical,
            &providers,
        )
        .expect("SRP torque model builds");
        let mut step = PerturbationStepContext::default();

        let error = model
            .torque_b_nm(0.0, &snapshot([7000.0, 0.0, 0.0], QUAT_IDENTITY), &mut step)
            .expect_err("coincident Sun/body geometry must remain an error");
        assert!(error.to_string().contains("body-to-Sun"), "{error}");
    }
}
