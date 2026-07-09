use std::sync::Arc;

use super::{
    Perturbation, PerturbationProviders, PerturbationStepContext,
    config::{PerturbationKind, SrpConfig},
    ephemeris::EphemerisProvider,
    registry::PerturbationDescriptor,
};
// Re-exported from the shared eclipse-geometry home (M2) so every existing
// `crate::dynamics::dynamics::perturbations::srp::EclipseModel` path keeps
// compiling.
pub use crate::environment::eclipse::EclipseModel;
use crate::{
    dynamics::dynamics::DynamicsState,
    math::numerics::math::{norm3, sub3},
    runtime::errors::{LeibnizError, LeibnizResult},
};

pub struct SolarRadiationPressure {
    cr: f64,
    area_m2: f64,
    au_km: f64,
    p_sr: f64,
    sun_provider: Arc<EphemerisProvider>,
    eclipse_model: EclipseModel,
    sun_radius_km: f64,
    occulting_body_radius_km: f64,
    shadow_body_provider: Option<Arc<EphemerisProvider>>,
}

/// Solar radiation pressure at 1 AU: 4.56e-6 N/m^2 = 4.56e-6 kg/(m*s^2).
/// In km units: 4.56e-6 * 1e-3 = 4.56e-9 kg/(km*s^2).
const P_SR_KM: f64 = 4.56e-9;

// Astronomical unit in km; shared with the SRP torque model
// (`dynamics/attitude/torques/srp.rs`) and the power sun-flux math
// (`power/energy.rs`). Re-exported from the neutral single home
// `environment::AU_KM` (re-homed in power P0 so `power/` never imports
// `dynamics/`); every pre-existing
// `dynamics::dynamics::perturbations::srp::AU_KM` path keeps compiling.
pub(crate) use crate::environment::AU_KM;

pub(crate) const fn descriptor() -> PerturbationDescriptor {
    PerturbationDescriptor {
        kind: PerturbationKind::Srp,
        id: "srp",
    }
}

pub(crate) fn build_srp(
    config: SrpConfig,
    providers: &PerturbationProviders,
) -> LeibnizResult<Box<dyn Perturbation>> {
    Ok(Box::new(SolarRadiationPressure::new(config, providers)?))
}

impl SolarRadiationPressure {
    pub(crate) fn new(config: SrpConfig, providers: &PerturbationProviders) -> LeibnizResult<Self> {
        let sun_provider = providers.sun.as_ref().ok_or_else(|| {
            LeibnizError::ValueError("SRP requires sun ephemeris (sun_positions_flat)".into())
        })?;
        Ok(Self {
            cr: config.cr,
            area_m2: config.area_m2.raw(),
            au_km: AU_KM,
            p_sr: P_SR_KM,
            sun_provider: sun_provider.clone(),
            eclipse_model: config.eclipse_model,
            sun_radius_km: config.sun_radius_km.raw(),
            occulting_body_radius_km: config.occulting_body_radius_km.raw(),
            shadow_body_provider: providers.ephemeris.clone(),
        })
    }

    fn dynamic_mass_kg(&self, state: &[f64]) -> Option<f64> {
        match crate::dynamics::dynamics::TranslationalMassState7::decode(state) {
            Ok(state) if state.mass_kg.is_finite() && state.mass_kg > 0.0 => Some(state.mass_kg),
            _ => None,
        }
    }

    fn area_over_mass_m2_per_kg(&self, current_mass_kg: f64) -> f64 {
        self.area_m2 / current_mass_kg
    }

    fn acceleration_for_state_impl(
        &self,
        t: f64,
        state: &[f64],
        mut step: Option<&mut PerturbationStepContext>,
        a_out: &mut [f64; 3],
    ) {
        let Some(current_mass_kg) = self.dynamic_mass_kg(state) else {
            return;
        };
        let Some(position) = state.get(0..3) else {
            return;
        };

        let sun = match step.as_mut() {
            Some(s) => self.sun_provider.position_at_in_step(t, s),
            None => self.sun_provider.position_at(t),
        };
        let r = [position[0], position[1], position[2]];
        let to_sun = sub3(r, sun);
        let r_sun = norm3(to_sun);
        let r_sun2 = r_sun * r_sun;
        // Fail-soft (mirrors the SRP torque path): a non-finite sun distance
        // (NaN state/ephemeris) must not accumulate NaN into a_out.
        if !r_sun.is_finite() || r_sun < 1.0 {
            return;
        }

        let body_pos = if let Some(ref prov) = self.shadow_body_provider {
            match step.as_mut() {
                Some(s) => prov.position_at_in_step(t, s),
                None => prov.position_at(t),
            }
        } else {
            [0.0, 0.0, 0.0]
        };
        let nu = self.shadow_function(&r, &sun, &body_pos);
        // Defensive NaN guard alongside the small-nu cutoff (the shared
        // eclipse home already fail-softs non-finite geometry to 1.0).
        if !nu.is_finite() || nu < 1.0e-10 {
            return;
        }

        let au2_r2 = (self.au_km * self.au_km) / r_sun2;
        let factor =
            nu * self.p_sr * self.cr * self.area_over_mass_m2_per_kg(current_mass_kg) * au2_r2
                / r_sun;

        a_out[0] += factor * to_sun[0];
        a_out[1] += factor * to_sun[1];
        a_out[2] += factor * to_sun[2];
    }

    /// Visible-Sun fraction `nu` in [0, 1]; delegates to the shared eclipse
    /// geometry home so force and torque paths use ONE implementation.
    fn shadow_function(&self, sc: &[f64; 3], sun: &[f64; 3], body: &[f64; 3]) -> f64 {
        crate::environment::eclipse::shadow_fraction(
            self.eclipse_model,
            *sc,
            *sun,
            *body,
            self.sun_radius_km,
            self.occulting_body_radius_km,
        )
    }
}

impl Perturbation for SolarRadiationPressure {
    fn term_id(&self) -> &'static str {
        "srp"
    }

    fn acceleration(&self, _t: f64, _r: &[f64; 3], _v: &[f64; 3], _a_out: &mut [f64; 3]) {
        // SRP requires runtime mass from a TranslationalMass7 state.
    }

    fn acceleration_for_state(&self, t: f64, state: &[f64], a_out: &mut [f64; 3]) {
        self.acceleration_for_state_impl(t, state, None, a_out);
    }

    fn acceleration_with_context(
        &self,
        _t: f64,
        _r: &[f64; 3],
        _v: &[f64; 3],
        _step: &mut PerturbationStepContext,
        _a_out: &mut [f64; 3],
    ) {
        // SRP requires runtime mass from a TranslationalMass7 state.
    }

    fn acceleration_for_state_with_context(
        &self,
        t: f64,
        state: &[f64],
        step: &mut PerturbationStepContext,
        a_out: &mut [f64; 3],
    ) {
        self.acceleration_for_state_impl(t, state, Some(step), a_out);
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use super::{AU_KM, EclipseModel, SolarRadiationPressure};
    use crate::dynamics::dynamics::{
        DynamicsState, TranslationalMassState7, TranslationalState6,
        perturbations::{Perturbation, config::SrpConfig, ephemeris::EphemerisProvider},
    };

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

    fn srp_config() -> SrpConfig {
        SrpConfig {
            occulting_body: crate::mission::scenario::BodyId::new("earth")
                .expect("body id should build"),
            cr: 1.2,
            area_m2: crate::runtime::units::AreaM2::new(2.0),
            occulting_body_radius_km: crate::runtime::units::BodyRadiusKm::new(6378.0),
            sun_radius_km: crate::runtime::units::BodyRadiusKm::new(696_340.0),
            eclipse_model: EclipseModel::Cylindrical,
        }
    }

    #[test]
    fn srp_acceleration_for_state_uses_live_mass_from_mass_extended_state() {
        let srp = SolarRadiationPressure::new(
            SrpConfig {
                occulting_body_radius_km: crate::runtime::units::BodyRadiusKm::new(0.0),
                sun_radius_km: crate::runtime::units::BodyRadiusKm::new(0.0),
                ..srp_config()
            },
            &super::PerturbationProviders {
                sun: Some(fixed_sun_provider()),
                ..super::PerturbationProviders::default()
            },
        )
        .expect("sun provider should satisfy SRP construction");

        let state_mass_4 = TranslationalMassState7 {
            translational: TranslationalState6 {
                position: [0.0, 0.0, 0.0],
                velocity: [0.0, 7.5, 0.0],
            },
            mass_kg: 4.0,
        };
        let state_mass_2 = TranslationalMassState7 {
            translational: TranslationalState6 {
                position: [0.0, 0.0, 0.0],
                velocity: [0.0, 7.5, 0.0],
            },
            mass_kg: 2.0,
        };

        let mut accel_mass_4 = [0.0; 3];
        srp.acceleration_for_state(0.0, &state_mass_4.encode(), &mut accel_mass_4);

        let mut accel_mass_2 = [0.0; 3];
        srp.acceleration_for_state(0.0, &state_mass_2.encode(), &mut accel_mass_2);

        assert!((accel_mass_2[0] - 2.0 * accel_mass_4[0]).abs() < 1.0e-24);
    }

    #[test]
    fn srp_acceleration_matches_cannonball_pressure_at_one_au() {
        let srp = SolarRadiationPressure::new(
            SrpConfig {
                occulting_body_radius_km: crate::runtime::units::BodyRadiusKm::new(0.0),
                sun_radius_km: crate::runtime::units::BodyRadiusKm::new(0.0),
                ..srp_config()
            },
            &super::PerturbationProviders {
                sun: Some(fixed_sun_provider()),
                ..super::PerturbationProviders::default()
            },
        )
        .expect("sun provider should satisfy SRP construction");

        let state = TranslationalMassState7 {
            translational: TranslationalState6 {
                position: [0.0, 0.0, 0.0],
                velocity: [0.0, 7.5, 0.0],
            },
            mass_kg: 4.0,
        };

        let mut accel = [0.0; 3];
        srp.acceleration_for_state(0.0, &state.encode(), &mut accel);

        let expected = -4.56e-9 * 1.2 * 2.0 / 4.0;
        assert!((accel[0] - expected).abs() < 1.0e-20);
        assert!(accel[1].abs() < 1.0e-20);
        assert!(accel[2].abs() < 1.0e-20);
    }

    #[test]
    fn srp_state_path_ignores_non_mass_extended_state() {
        let srp = SolarRadiationPressure::new(
            SrpConfig {
                occulting_body_radius_km: crate::runtime::units::BodyRadiusKm::new(0.0),
                sun_radius_km: crate::runtime::units::BodyRadiusKm::new(0.0),
                ..srp_config()
            },
            &super::PerturbationProviders {
                sun: Some(fixed_sun_provider()),
                ..super::PerturbationProviders::default()
            },
        )
        .expect("sun provider should satisfy SRP construction");

        let translational = TranslationalState6 {
            position: [0.0, 0.0, 0.0],
            velocity: [0.0, 7.5, 0.0],
        };
        let mut accel = [0.0; 3];
        srp.acceleration_for_state(0.0, &translational.encode(), &mut accel);

        assert_eq!(accel, [0.0; 3]);
    }

    #[test]
    fn srp_acceleration_is_zero_in_cylindrical_umbra() {
        // Sun at 1 AU on +x, occulting body at the origin with radius
        // 6378 km, spacecraft on the anti-sun axis: full cylindrical umbra.
        let srp = SolarRadiationPressure::new(
            srp_config(), // cylindrical model, occulting radius 6378 km
            &super::PerturbationProviders {
                sun: Some(fixed_sun_provider()),
                ephemeris: Some(origin_body_provider()),
                ..super::PerturbationProviders::default()
            },
        )
        .expect("sun provider should satisfy SRP construction");

        let state = TranslationalMassState7 {
            translational: TranslationalState6 {
                position: [-7000.0, 0.0, 0.0],
                velocity: [0.0, 7.5, 0.0],
            },
            mass_kg: 250.0,
        };
        let mut accel = [0.0; 3];
        srp.acceleration_for_state(0.0, &state.encode(), &mut accel);
        assert_eq!(accel, [0.0; 3], "umbra acceleration must be exactly zero");
    }

    #[test]
    fn srp_conical_penumbra_scales_acceleration_by_nu() {
        // Fixed penumbra geometry: 7000 km behind the body at the geometric
        // cylinder edge, where the solar disk is partially covered.
        let sc_pos = [-7000.0, 6378.0, 0.0];
        let sun_pos = [AU_KM, 0.0, 0.0];
        let body_pos = [0.0, 0.0, 0.0];

        let shadowed = SolarRadiationPressure::new(
            SrpConfig {
                eclipse_model: EclipseModel::Conical,
                ..srp_config()
            },
            &super::PerturbationProviders {
                sun: Some(fixed_sun_provider()),
                ephemeris: Some(origin_body_provider()),
                ..super::PerturbationProviders::default()
            },
        )
        .expect("sun provider should satisfy SRP construction");
        let unshadowed = SolarRadiationPressure::new(
            SrpConfig {
                occulting_body_radius_km: crate::runtime::units::BodyRadiusKm::new(0.0),
                sun_radius_km: crate::runtime::units::BodyRadiusKm::new(0.0),
                eclipse_model: EclipseModel::Conical,
                ..srp_config()
            },
            &super::PerturbationProviders {
                sun: Some(fixed_sun_provider()),
                ephemeris: Some(origin_body_provider()),
                ..super::PerturbationProviders::default()
            },
        )
        .expect("sun provider should satisfy SRP construction");

        let nu = crate::environment::eclipse::conical_shadow_fraction(
            sc_pos, sun_pos, body_pos, 696_340.0, 6378.0,
        );
        assert!(
            nu > 0.0 && nu < 1.0,
            "geometry must be strictly penumbral, nu = {nu:e}",
        );

        let state = TranslationalMassState7 {
            translational: TranslationalState6 {
                position: sc_pos,
                velocity: [0.0, 7.5, 0.0],
            },
            mass_kg: 250.0,
        };
        let mut accel_shadowed = [0.0; 3];
        shadowed.acceleration_for_state(0.0, &state.encode(), &mut accel_shadowed);
        let mut accel_unshadowed = [0.0; 3];
        unshadowed.acceleration_for_state(0.0, &state.encode(), &mut accel_unshadowed);

        for i in 0..3 {
            let expected = nu * accel_unshadowed[i];
            if expected == 0.0 {
                assert_eq!(accel_shadowed[i], 0.0, "component {i}: expected exact zero",);
            } else {
                let rel = ((accel_shadowed[i] - expected) / expected).abs();
                assert!(
                    rel <= 1.0e-12,
                    "component {i}: shadowed {:e} vs nu * unshadowed {expected:e} \
                     (rel {rel:e} > 1e-12)",
                    accel_shadowed[i],
                );
            }
        }
    }

    #[test]
    fn srp_acceleration_fails_soft_on_non_finite_position() {
        // NaN position -> NaN sun distance; the accumulator must stay at
        // exact zeros instead of ingesting NaN (mirrors the torque path).
        let srp = SolarRadiationPressure::new(
            srp_config(),
            &super::PerturbationProviders {
                sun: Some(fixed_sun_provider()),
                ephemeris: Some(origin_body_provider()),
                ..super::PerturbationProviders::default()
            },
        )
        .expect("sun provider should satisfy SRP construction");

        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let state = TranslationalMassState7 {
                translational: TranslationalState6 {
                    position: [bad, 0.0, 0.0],
                    velocity: [0.0, 7.5, 0.0],
                },
                mass_kg: 250.0,
            };
            let mut accel = [0.0; 3];
            srp.acceleration_for_state(0.0, &state.encode(), &mut accel);
            assert_eq!(
                accel, [0.0; 3],
                "non-finite position component {bad} must leave a_out at zeros",
            );
        }
    }

    #[test]
    fn solar_radiation_pressure_constructor_accepts_typed_config() {
        let srp = SolarRadiationPressure::new(
            srp_config(),
            &super::PerturbationProviders {
                sun: Some(fixed_sun_provider()),
                ..super::PerturbationProviders::default()
            },
        )
        .expect("typed srp config should build the perturbation");

        assert_eq!(srp.term_id(), "srp");
    }
}
