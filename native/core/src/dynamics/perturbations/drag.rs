use std::sync::Arc;

use super::{
    Perturbation, PerturbationStepContext,
    config::{PerturbationConfig, PerturbationKind},
    ephemeris::EphemerisProvider,
    registry::PerturbationDescriptor,
    rotation::RotationProvider,
};
use crate::{
    atmosphere::{AtmosphereConfig, AtmosphereModel, build_atmosphere},
    dynamics::providers::ResolvedEnvironment,
    errors::{LeibnizError, LeibnizResult},
    numerics::math::{cross3, norm3, scale3, sub3},
    units::{AreaM2, BodyRadiusKm, MassKg},
};

/// Atmospheric drag perturbation backed by a pluggable atmosphere model.
///
/// Works in km / km/s.  Density is converted from kg/m^3 to kg/km^3
/// internally so the resulting acceleration comes out in km/s^2.
#[derive(Debug, Clone, Copy)]
pub struct DragParameters {
    pub cd: f64,
    pub area_m2: AreaM2,
    pub mass_kg: MassKg,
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
    area_over_mass: f64,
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
    body: crate::scenario::BodyId,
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
            area_over_mass: params.area_m2.raw() / params.mass_kg.raw(),
            body_radius_km: params.body_radius_km.raw(),
            omega: params.omega,
            cb_provider,
            rotation_provider,
            atmosphere,
        }
    }
}

impl Perturbation for DragWithAtmosphereModel {
    fn term_id(&self) -> &'static str {
        "drag"
    }

    fn acceleration(&self, t: f64, r: &[f64; 3], v: &[f64; 3], a_out: &mut [f64; 3]) {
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

        // v_rel = v - omega x r_rel  (all in km/s)
        let vrel = sub3(*v, cross3(self.omega, r_rel));
        let vrel_mag = norm3(vrel);

        // a_drag = -0.5 * Cd * (A/m) * rho * |v_rel| * v_rel
        let factor = 0.5 * self.cd * self.area_over_mass * rho * KG_PER_M3_TO_KG_PER_KM3 * vrel_mag;
        let a_drag = scale3(vrel, -factor);
        a_out[0] += a_drag[0];
        a_out[1] += a_drag[1];
        a_out[2] += a_drag[2];
    }

    fn acceleration_with_context(
        &self,
        t: f64,
        r: &[f64; 3],
        v: &[f64; 3],
        step: &mut PerturbationStepContext,
        a_out: &mut [f64; 3],
    ) {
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
        let factor = 0.5 * self.cd * self.area_over_mass * rho * KG_PER_M3_TO_KG_PER_KM3 * vrel_mag;
        let a_drag = scale3(vrel, -factor);
        a_out[0] += a_drag[0];
        a_out[1] += a_drag[1];
        a_out[2] += a_drag[2];
    }
}

#[cfg(test)]
mod tests {
    use super::{DragParameters, DragWithAtmosphereModel};
    use crate::{
        atmosphere::AtmosphereModel,
        dynamics::perturbations::Perturbation,
        units::{AreaM2, BodyRadiusKm, MassKg},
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
                mass_kg: MassKg::new(4.0),
                body_radius_km: BodyRadiusKm::new(6378.0),
                omega: [0.0, 0.0, 0.0],
            },
            None,
            None,
            Box::new(FixedAtmosphere(1.0e-12)),
        );

        let mut accel = [0.0; 3];
        drag.acceleration(0.0, &[6878.0, 0.0, 0.0], &[0.0, 7.5, 0.0], &mut accel);

        assert!(accel[1] < 0.0);
    }
}
