use std::sync::Arc;

use super::{
    Perturbation, PerturbationProviders, PerturbationStepContext,
    config::{DragPerturbationConfig, PerturbationKind},
    ephemeris::EphemerisProvider,
    registry::PerturbationDescriptor,
    rotation::RotationProvider,
};
use crate::{
    dynamics::dynamics::DynamicsState,
    environment::atmosphere::{AtmosphereModel, build_atmosphere},
    math::numerics::math::{cross3, norm3, scale3, sub3},
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        units::{AreaM2, BodyRadiusKm},
    },
};

/// Atmospheric drag perturbation backed by a pluggable atmosphere model.
///
/// Works in km / km/s.  Density is converted from kg/m^3 to kg/km^3 and
/// reference area from m^2 to km^2 so the resulting acceleration comes
/// out in km/s^2.
#[derive(Debug, Clone, Copy)]
pub struct DragParameters {
    pub cd: f64,
    pub area_m2: AreaM2,
    pub body_radius_km: BodyRadiusKm,
    pub omega: [f64; 3],
}

/// Compute the angular velocity vector from pole orientation and rotation rate.
///
/// Returns `rate * [cos(dec)*cos(ra), cos(dec)*sin(ra), sin(dec)]`
/// where `ra` and `dec` are converted from degrees to radians internally.
pub fn omega_from_pole(pole_ra_deg: f64, pole_dec_deg: f64, rate: f64) -> [f64; 3] {
    let ra = pole_ra_deg.to_radians();
    let dec = pole_dec_deg.to_radians();
    [
        rate * dec.cos() * ra.cos(),
        rate * dec.cos() * ra.sin(),
        rate * dec.sin(),
    ]
}

pub struct DragWithAtmosphereModel {
    cd: f64,
    area_m2: f64,
    body_radius_km: f64,
    omega: [f64; 3],
    cb_provider: Option<Arc<EphemerisProvider>>,
    rotation_provider: Option<Arc<RotationProvider>>,
    atmosphere: Box<dyn AtmosphereModel>,
}

const KG_PER_M3_TO_KG_PER_KM3: f64 = 1.0e9;

pub(crate) const fn descriptor() -> PerturbationDescriptor {
    PerturbationDescriptor {
        kind: PerturbationKind::Drag,
        id: "drag",
    }
}

pub(crate) fn build_drag(
    config: DragPerturbationConfig,
    providers: &PerturbationProviders,
) -> LeibnizResult<Box<dyn Perturbation>> {
    Ok(Box::new(DragWithAtmosphereModel::new(
        config.drag,
        providers,
        build_atmosphere(config.atmosphere).map_err(LeibnizError::provider_config)?,
    )))
}

impl DragWithAtmosphereModel {
    pub(crate) fn new(
        params: DragParameters,
        providers: &PerturbationProviders,
        atmosphere: Box<dyn AtmosphereModel>,
    ) -> Self {
        Self {
            cd: params.cd,
            area_m2: params.area_m2.raw(),
            body_radius_km: params.body_radius_km.raw(),
            omega: params.omega,
            cb_provider: providers.ephemeris.clone(),
            rotation_provider: providers.rotation.clone(),
            atmosphere,
        }
    }

    fn dynamic_mass_kg(&self, state: &[f64]) -> Option<f64> {
        match crate::dynamics::dynamics::TranslationalMassState7::decode(state) {
            Ok(state) if state.mass_kg.is_finite() && state.mass_kg > 0.0 => Some(state.mass_kg),
            _ => None,
        }
    }

    fn area_over_mass_km2_per_kg(&self, current_mass_kg: f64) -> f64 {
        (self.area_m2 * 1.0e-6) / current_mass_kg
    }

    fn acceleration_impl(
        &self,
        t: f64,
        r: &[f64; 3],
        v: &[f64; 3],
        current_mass_kg: Option<f64>,
        mut step: Option<&mut PerturbationStepContext>,
        a_out: &mut [f64; 3],
    ) {
        let Some(current_mass_kg) = current_mass_kg else {
            return;
        };
        if !current_mass_kg.is_finite() || current_mass_kg <= 0.0 {
            return;
        }

        let r_rel = if let Some(ref prov) = self.cb_provider {
            let body_pos = match step.as_mut() {
                Some(s) => prov.position_at_in_step(t, s),
                None => prov.position_at(t),
            };
            sub3(*r, body_pos)
        } else {
            *r
        };

        let r_mag = norm3(r_rel);
        if r_mag < 1.0 {
            return;
        }
        let h = r_mag - self.body_radius_km;
        if h < 0.0 {
            return;
        }

        let (lat, lon) = if let Some(rot) = &self.rotation_provider {
            let fixed = match step.as_mut() {
                Some(s) => rot.inertial_to_fixed_in_step(t, &r_rel, s),
                None => rot.inertial_to_fixed(t, &r_rel),
            };
            (
                fixed[2].atan2(norm3([fixed[0], fixed[1], 0.0])),
                fixed[1].atan2(fixed[0]),
            )
        } else {
            (
                r_rel[2].atan2(norm3([r_rel[0], r_rel[1], 0.0])),
                r_rel[1].atan2(r_rel[0]),
            )
        };
        let rho = self.atmosphere.density_kg_m3(t, h, lat, lon);
        if !rho.is_finite() || rho < 1.0e-30 {
            return;
        }

        let vrel = sub3(*v, cross3(self.omega, r_rel));
        let vrel_mag = norm3(vrel);
        let factor = 0.5
            * self.cd
            * self.area_over_mass_km2_per_kg(current_mass_kg)
            * rho
            * KG_PER_M3_TO_KG_PER_KM3
            * vrel_mag;
        let a_drag = scale3(vrel, -factor);
        a_out[0] += a_drag[0];
        a_out[1] += a_drag[1];
        a_out[2] += a_drag[2];
    }

    fn acceleration_for_state_impl(
        &self,
        t: f64,
        state: &[f64],
        step: Option<&mut PerturbationStepContext>,
        a_out: &mut [f64; 3],
    ) {
        let Some(position) = state.get(0..3) else {
            return;
        };
        let Some(velocity) = state.get(3..6) else {
            return;
        };
        self.acceleration_impl(
            t,
            &[position[0], position[1], position[2]],
            &[velocity[0], velocity[1], velocity[2]],
            self.dynamic_mass_kg(state),
            step,
            a_out,
        );
    }
}

impl Perturbation for DragWithAtmosphereModel {
    fn term_id(&self) -> &'static str {
        "drag"
    }

    fn acceleration(&self, t: f64, r: &[f64; 3], v: &[f64; 3], a_out: &mut [f64; 3]) {
        self.acceleration_impl(t, r, v, None, None, a_out);
    }

    fn acceleration_for_state(&self, t: f64, state: &[f64], a_out: &mut [f64; 3]) {
        self.acceleration_for_state_impl(t, state, None, a_out);
    }

    fn acceleration_with_context(
        &self,
        t: f64,
        r: &[f64; 3],
        v: &[f64; 3],
        step: &mut PerturbationStepContext,
        a_out: &mut [f64; 3],
    ) {
        self.acceleration_impl(t, r, v, None, Some(step), a_out);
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
    use super::{DragParameters, DragWithAtmosphereModel};
    use crate::{
        dynamics::dynamics::{
            DynamicsState, TranslationalMassState7, TranslationalState6,
            perturbations::{Perturbation, config::DragPerturbationConfig},
        },
        environment::atmosphere::{AtmosphereConfig, AtmosphereModel, ExponentialAtmosphereConfig},
        runtime::units::{AreaM2, BodyRadiusKm},
    };

    struct FixedAtmosphere(f64);

    impl AtmosphereModel for FixedAtmosphere {
        fn density_kg_m3(&self, _t: f64, _altitude_km: f64, _lat_rad: f64, _lon_rad: f64) -> f64 {
            self.0
        }
    }

    #[test]
    fn omega_from_pole_north_pole() {
        let omega = super::omega_from_pole(0.0, 90.0, 7.292e-5);
        assert!(omega[0].abs() < 1e-20);
        assert!(omega[1].abs() < 1e-20);
        assert!((omega[2] - 7.292e-5).abs() < 1e-20);
    }

    #[test]
    fn omega_from_pole_equator_prime_meridian() {
        let omega = super::omega_from_pole(0.0, 0.0, 1.0);
        assert!((omega[0] - 1.0).abs() < 1e-15);
        assert!(omega[1].abs() < 1e-15);
        assert!(omega[2].abs() < 1e-15);
    }

    #[test]
    fn omega_from_pole_equator_90_deg() {
        let omega = super::omega_from_pole(90.0, 0.0, 1.0);
        assert!(omega[0].abs() < 1e-15);
        assert!((omega[1] - 1.0).abs() < 1e-15);
        assert!(omega[2].abs() < 1e-15);
    }

    #[test]
    fn drag_uses_injected_atmosphere_model() {
        let drag = DragWithAtmosphereModel::new(
            DragParameters {
                cd: 2.2,
                area_m2: AreaM2::new(2.0),
                body_radius_km: BodyRadiusKm::new(6378.0),
                omega: [0.0, 0.0, 0.0],
            },
            &super::PerturbationProviders::default(),
            Box::new(FixedAtmosphere(1.0e-12)),
        );

        let state = TranslationalMassState7 {
            translational: TranslationalState6 {
                position: [6878.0, 0.0, 0.0],
                velocity: [0.0, 7.5, 0.0],
            },
            mass_kg: 4.0,
        };
        let mut accel = [0.0; 3];
        drag.acceleration_for_state(0.0, &state.encode(), &mut accel);

        assert!(accel[1] < 0.0);
    }

    #[test]
    fn drag_acceleration_for_state_uses_live_mass_from_mass_extended_state() {
        let drag = DragWithAtmosphereModel::new(
            DragParameters {
                cd: 2.2,
                area_m2: AreaM2::new(2.0),
                body_radius_km: BodyRadiusKm::new(6378.0),
                omega: [0.0, 0.0, 0.0],
            },
            &super::PerturbationProviders::default(),
            Box::new(FixedAtmosphere(1.0e-12)),
        );

        let state_mass_4 = TranslationalMassState7 {
            translational: TranslationalState6 {
                position: [6878.0, 0.0, 0.0],
                velocity: [0.0, 7.5, 0.0],
            },
            mass_kg: 4.0,
        };
        let state_mass_2 = TranslationalMassState7 {
            translational: TranslationalState6 {
                position: [6878.0, 0.0, 0.0],
                velocity: [0.0, 7.5, 0.0],
            },
            mass_kg: 2.0,
        };

        let mut accel_mass_4 = [0.0; 3];
        drag.acceleration_for_state(0.0, &state_mass_4.encode(), &mut accel_mass_4);

        let mut accel_mass_2 = [0.0; 3];
        drag.acceleration_for_state(0.0, &state_mass_2.encode(), &mut accel_mass_2);

        assert!((accel_mass_2[1] - 2.0 * accel_mass_4[1]).abs() < 1.0e-18);
    }

    #[test]
    fn drag_acceleration_for_state_with_context_uses_live_mass_from_mass_extended_state() {
        let drag = DragWithAtmosphereModel::new(
            DragParameters {
                cd: 2.2,
                area_m2: AreaM2::new(2.0),
                body_radius_km: BodyRadiusKm::new(6378.0),
                omega: [0.0, 0.0, 0.0],
            },
            &super::PerturbationProviders::default(),
            Box::new(FixedAtmosphere(1.0e-12)),
        );

        let state_mass_4 = TranslationalMassState7 {
            translational: TranslationalState6 {
                position: [6878.0, 0.0, 0.0],
                velocity: [0.0, 7.5, 0.0],
            },
            mass_kg: 4.0,
        };
        let state_mass_2 = TranslationalMassState7 {
            translational: TranslationalState6 {
                position: [6878.0, 0.0, 0.0],
                velocity: [0.0, 7.5, 0.0],
            },
            mass_kg: 2.0,
        };

        let mut accel_mass_4 = [0.0; 3];
        let mut accel_mass_2 = [0.0; 3];
        let mut step = super::PerturbationStepContext::default();

        drag.acceleration_for_state_with_context(
            0.0,
            &state_mass_4.encode(),
            &mut step,
            &mut accel_mass_4,
        );
        drag.acceleration_for_state_with_context(
            0.0,
            &state_mass_2.encode(),
            &mut step,
            &mut accel_mass_2,
        );

        assert!((accel_mass_2[1] - 2.0 * accel_mass_4[1]).abs() < 1.0e-18);
    }

    #[test]
    fn drag_acceleration_trait_path_preserves_no_op_without_runtime_mass() {
        let drag = DragWithAtmosphereModel::new(
            DragParameters {
                cd: 2.2,
                area_m2: AreaM2::new(2.0),
                body_radius_km: BodyRadiusKm::new(6378.0),
                omega: [0.0, 0.0, 0.0],
            },
            &super::PerturbationProviders::default(),
            Box::new(FixedAtmosphere(1.0e-12)),
        );

        let translational = TranslationalState6 {
            position: [6878.0, 0.0, 0.0],
            velocity: [0.0, 7.5, 0.0],
        };
        let mut accel = [0.0; 3];
        drag.acceleration(
            0.0,
            &translational.position,
            &translational.velocity,
            &mut accel,
        );

        assert_eq!(accel, [0.0; 3]);
    }

    #[test]
    fn drag_acceleration_with_context_trait_path_preserves_no_op_without_runtime_mass() {
        let drag = DragWithAtmosphereModel::new(
            DragParameters {
                cd: 2.2,
                area_m2: AreaM2::new(2.0),
                body_radius_km: BodyRadiusKm::new(6378.0),
                omega: [0.0, 0.0, 0.0],
            },
            &super::PerturbationProviders::default(),
            Box::new(FixedAtmosphere(1.0e-12)),
        );

        let translational = TranslationalState6 {
            position: [6878.0, 0.0, 0.0],
            velocity: [0.0, 7.5, 0.0],
        };
        let mut accel = [0.0; 3];
        let mut step = super::PerturbationStepContext::default();
        drag.acceleration_with_context(
            0.0,
            &translational.position,
            &translational.velocity,
            &mut step,
            &mut accel,
        );

        assert_eq!(accel, [0.0; 3]);
    }

    #[test]
    fn drag_state_path_ignores_non_mass_extended_state() {
        let drag = DragWithAtmosphereModel::new(
            DragParameters {
                cd: 2.2,
                area_m2: AreaM2::new(2.0),
                body_radius_km: BodyRadiusKm::new(6378.0),
                omega: [0.0, 0.0, 0.0],
            },
            &super::PerturbationProviders::default(),
            Box::new(FixedAtmosphere(1.0e-12)),
        );

        let translational = TranslationalState6 {
            position: [6878.0, 0.0, 0.0],
            velocity: [0.0, 7.5, 0.0],
        };
        let mut accel = [0.0; 3];
        drag.acceleration_for_state(0.0, &translational.encode(), &mut accel);

        assert_eq!(accel, [0.0; 3]);
    }

    #[test]
    fn drag_magnitude_matches_si_formula_at_400km() {
        let drag = DragWithAtmosphereModel::new(
            DragParameters {
                cd: 2.2,
                area_m2: AreaM2::new(10.0),
                body_radius_km: BodyRadiusKm::new(6378.0),
                omega: [0.0, 0.0, 0.0],
            },
            &super::PerturbationProviders::default(),
            Box::new(FixedAtmosphere(2.36e-12)),
        );

        let state = TranslationalMassState7 {
            translational: TranslationalState6 {
                position: [6778.0, 0.0, 0.0],
                velocity: [0.0, 7.67, 0.0],
            },
            mass_kg: 1000.0,
        };
        let mut accel = [0.0; 3];
        drag.acceleration_for_state(0.0, &state.encode(), &mut accel);

        // Reference SI calculation:
        //   a_si = 0.5 * Cd * (A/m) * rho * v^2
        //        = 0.5 * 2.2 * (10/1000) * 2.36e-12 * 7670^2 m/s^2
        //        = 1.527e-6 m/s^2 = 1.527e-9 km/s^2
        let a_mag = (accel[0] * accel[0] + accel[1] * accel[1] + accel[2] * accel[2]).sqrt();
        let expected_km_s2 = 1.527e-9;
        let rel_err = (a_mag - expected_km_s2).abs() / expected_km_s2;
        assert!(
            rel_err < 1.0e-3,
            "drag magnitude {a_mag} km/s^2 should match SI formula {expected_km_s2} km/s^2"
        );
    }

    #[test]
    fn build_drag_accepts_typed_drag_config() {
        let perturbation = super::build_drag(
            DragPerturbationConfig {
                drag: DragParameters {
                    cd: 2.2,
                    area_m2: AreaM2::new(2.0),
                    body_radius_km: BodyRadiusKm::new(6378.0),
                    omega: [0.0, 0.0, 0.0],
                },
                atmosphere: AtmosphereConfig::Exponential(ExponentialAtmosphereConfig {
                    rho0: 1.225,
                    h0: 0.0,
                    scale_height: 8.5,
                }),
            },
            &super::PerturbationProviders::default(),
        )
        .expect("typed drag config should build a perturbation");

        assert_eq!(perturbation.term_id(), "drag");
    }
}
