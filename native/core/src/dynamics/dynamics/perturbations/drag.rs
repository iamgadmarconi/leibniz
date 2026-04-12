use std::sync::Arc;

use super::{
    Perturbation, PerturbationStepContext,
    config::{PerturbationConfig, PerturbationKind},
    ephemeris::EphemerisProvider,
    registry::PerturbationDescriptor,
    rotation::RotationProvider,
};
use crate::{
    environment::atmosphere::{AtmosphereConfig, AtmosphereModel, build_atmosphere},
    dynamics::dynamics::{DynamicsState, providers::ResolvedEnvironment},
    runtime::errors::{LeibnizError, LeibnizResult},
    math::numerics::math::{cross3, norm3, scale3, sub3},
    runtime::units::{AreaM2, BodyRadiusKm},
};

/// Atmospheric drag perturbation backed by a pluggable atmosphere model.
///
/// Works in km / km/s.  Density is converted from kg/m^3 to kg/km^3
/// internally so the resulting acceleration comes out in km/s^2.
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
        build,
    }
}

pub(crate) fn build(
    config: PerturbationConfig,
    env: &ResolvedEnvironment,
) -> LeibnizResult<Box<dyn Perturbation>> {
    let PerturbationConfig::Drag {
        body,
        drag,
        atmosphere,
    } = config
    else {
        unreachable!("drag descriptor received non-drag config")
    };
    build_drag(body, drag, atmosphere, env)
}

fn build_drag(
    body: crate::mission::scenario::BodyId,
    drag: DragParameters,
    atmosphere: AtmosphereConfig,
    env: &ResolvedEnvironment,
) -> LeibnizResult<Box<dyn Perturbation>> {
    Ok(Box::new(DragWithAtmosphereModel::new(
        drag,
        env.body_provider(&body).cloned(),
        env.rotation_provider(&body).cloned(),
        build_atmosphere(atmosphere).map_err(LeibnizError::provider_config)?,
    )))
}

impl DragWithAtmosphereModel {
    pub fn new(
        params: DragParameters,
        cb_provider: Option<Arc<EphemerisProvider>>,
        rotation_provider: Option<Arc<RotationProvider>>,
        atmosphere: Box<dyn AtmosphereModel>,
    ) -> Self {
        Self {
            cd: params.cd,
            area_m2: params.area_m2.raw(),
            body_radius_km: params.body_radius_km.raw(),
            omega: params.omega,
            cb_provider,
            rotation_provider,
            atmosphere,
        }
    }

    fn dynamic_mass_kg(&self, state: &[f64]) -> Option<f64> {
        match crate::dynamics::dynamics::TranslationalMassState7::decode(state) {
            Ok(state) if state.mass_kg.is_finite() && state.mass_kg > 0.0 => Some(state.mass_kg),
            _ => None,
        }
    }

    fn area_over_mass(&self, current_mass_kg: f64) -> f64 {
        self.area_m2 / current_mass_kg
    }

    fn add_acceleration(
        &self,
        t: f64,
        r: &[f64; 3],
        v: &[f64; 3],
        current_mass_kg: f64,
        a_out: &mut [f64; 3],
    ) {
        if !current_mass_kg.is_finite() || current_mass_kg <= 0.0 {
            return;
        }

        let r_rel = if let Some(ref prov) = self.cb_provider {
            sub3(*r, prov.position_at(t))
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
            let fixed = rot.inertial_to_fixed(t, &r_rel);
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
            * self.area_over_mass(current_mass_kg)
            * rho
            * KG_PER_M3_TO_KG_PER_KM3
            * vrel_mag;
        let a_drag = scale3(vrel, -factor);
        a_out[0] += a_drag[0];
        a_out[1] += a_drag[1];
        a_out[2] += a_drag[2];
    }

    fn add_acceleration_in_step(
        &self,
        t: f64,
        r: &[f64; 3],
        v: &[f64; 3],
        current_mass_kg: f64,
        step: &mut PerturbationStepContext,
        a_out: &mut [f64; 3],
    ) {
        if !current_mass_kg.is_finite() || current_mass_kg <= 0.0 {
            return;
        }

        let r_rel = if let Some(ref prov) = self.cb_provider {
            sub3(*r, prov.position_at_in_step(t, step))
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
            let fixed = rot.inertial_to_fixed_in_step(t, &r_rel, step);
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
            * self.area_over_mass(current_mass_kg)
            * rho
            * KG_PER_M3_TO_KG_PER_KM3
            * vrel_mag;
        let a_drag = scale3(vrel, -factor);
        a_out[0] += a_drag[0];
        a_out[1] += a_drag[1];
        a_out[2] += a_drag[2];
    }
}

impl Perturbation for DragWithAtmosphereModel {
    fn term_id(&self) -> &'static str {
        "drag"
    }

    fn acceleration(&self, _t: f64, _r: &[f64; 3], _v: &[f64; 3], _a_out: &mut [f64; 3]) {
        // Drag requires runtime mass from a TranslationalMass7 state.
    }

    fn acceleration_for_state(&self, t: f64, state: &[f64], a_out: &mut [f64; 3]) {
        let Some(current_mass_kg) = self.dynamic_mass_kg(state) else {
            return;
        };
        let Some(position) = state.get(0..3) else {
            return;
        };
        let Some(velocity) = state.get(3..6) else {
            return;
        };
        self.add_acceleration(
            t,
            &[position[0], position[1], position[2]],
            &[velocity[0], velocity[1], velocity[2]],
            current_mass_kg,
            a_out,
        );
    }

    fn acceleration_with_context(
        &self,
        _t: f64,
        _r: &[f64; 3],
        _v: &[f64; 3],
        _step: &mut PerturbationStepContext,
        _a_out: &mut [f64; 3],
    ) {
        // Drag requires runtime mass from a TranslationalMass7 state.
    }

    fn acceleration_for_state_with_context(
        &self,
        t: f64,
        state: &[f64],
        step: &mut PerturbationStepContext,
        a_out: &mut [f64; 3],
    ) {
        let Some(current_mass_kg) = self.dynamic_mass_kg(state) else {
            return;
        };
        let Some(position) = state.get(0..3) else {
            return;
        };
        let Some(velocity) = state.get(3..6) else {
            return;
        };
        self.add_acceleration_in_step(
            t,
            &[position[0], position[1], position[2]],
            &[velocity[0], velocity[1], velocity[2]],
            current_mass_kg,
            step,
            a_out,
        );
    }
}

#[cfg(test)]
mod tests {
    use super::{DragParameters, DragWithAtmosphereModel};
    use crate::{
        environment::atmosphere::AtmosphereModel,
        dynamics::dynamics::{
            DynamicsState, TranslationalMassState7, TranslationalState6,
            perturbations::Perturbation,
        },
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
            None,
            None,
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
            None,
            None,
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
    fn drag_state_path_ignores_non_mass_extended_state() {
        let drag = DragWithAtmosphereModel::new(
            DragParameters {
                cd: 2.2,
                area_m2: AreaM2::new(2.0),
                body_radius_km: BodyRadiusKm::new(6378.0),
                omega: [0.0, 0.0, 0.0],
            },
            None,
            None,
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
}
