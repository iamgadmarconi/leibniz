use std::sync::Arc;

use crate::atmosphere::AtmosphereModel;
use crate::atmosphere::{AtmosphereConfig, AtmosphereService};
use crate::dynamics::providers::{ProviderKey, ProviderRuntimeSet};
use crate::errors::{LeibnizError, LeibnizResult};

use super::config::{PerturbationConfig, PerturbationKind};
use super::ephemeris::EphemerisProvider;
use super::registry::PerturbationDescriptor;
use super::rotation::RotationProvider;
use super::{Perturbation, PerturbationStepContext};

/// Atmospheric drag perturbation backed by a pluggable atmosphere model.
///
/// Works in km / km/s.  Density is converted from kg/m^3 to kg/km^3
/// internally so the resulting acceleration comes out in km/s^2.
#[derive(Debug, Clone, Copy)]
pub struct DragParameters {
    pub cd: f64,
    pub area_m2: f64,
    pub mass_kg: f64,
    pub body_radius_km: f64,
    pub omega: [f64; 3],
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
        required_providers: &[],
        build,
    }
}

pub(crate) fn build(
    config: PerturbationConfig,
    providers: &ProviderRuntimeSet,
) -> LeibnizResult<Box<dyn Perturbation>> {
    let PerturbationConfig::Drag { drag, atmosphere } = config else {
        unreachable!("drag descriptor received non-drag config")
    };
    build_drag(drag, atmosphere, providers)
}

fn build_drag(
    drag: DragParameters,
    atmosphere: AtmosphereConfig,
    providers: &ProviderRuntimeSet,
) -> LeibnizResult<Box<dyn Perturbation>> {
    Ok(Box::new(DragWithAtmosphereModel::new(
        drag,
        providers.vector(ProviderKey::CentralBody),
        providers.rotation(),
        AtmosphereService::build(atmosphere).map_err(LeibnizError::provider_config)?,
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
            area_over_mass: params.area_m2 / params.mass_kg,
            body_radius_km: params.body_radius_km,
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
        let (rx, ry, rz, vx, vy, vz) = if let Some(ref prov) = self.cb_provider {
            let cb = prov.position_at(t);
            (r[0] - cb[0], r[1] - cb[1], r[2] - cb[2], v[0], v[1], v[2])
        } else {
            (r[0], r[1], r[2], v[0], v[1], v[2])
        };

        let r_mag = (rx * rx + ry * ry + rz * rz).sqrt();
        if r_mag < 1.0 {
            return;
        }
        let h = r_mag - self.body_radius_km;
        if h < 0.0 {
            return;
        }

        let (lat, lon) = if let Some(rot) = &self.rotation_provider {
            let fixed = rot.inertial_to_fixed(t, &[rx, ry, rz]);
            (
                fixed[2].atan2((fixed[0] * fixed[0] + fixed[1] * fixed[1]).sqrt()),
                fixed[1].atan2(fixed[0]),
            )
        } else {
            (rz.atan2((rx * rx + ry * ry).sqrt()), ry.atan2(rx))
        };
        let rho = self.atmosphere.density_kg_m3(t, h, lat, lon);
        if !rho.is_finite() || rho < 1.0e-30 {
            return;
        }

        // v_rel = v - omega x r_rel  (all in km/s)
        let vrel_x = vx - (self.omega[1] * rz - self.omega[2] * ry);
        let vrel_y = vy - (self.omega[2] * rx - self.omega[0] * rz);
        let vrel_z = vz - (self.omega[0] * ry - self.omega[1] * rx);
        let vrel_mag = (vrel_x * vrel_x + vrel_y * vrel_y + vrel_z * vrel_z).sqrt();

        // a_drag = -0.5 * Cd * (A/m) * rho * |v_rel| * v_rel
        // rho is kg/m^3; area is m^2; mass is kg -> a is m/s^2.
        // Positions/velocities are km,km/s.
        // |v_rel| is km/s = 1e3 m/s,  v_rel components are km/s.
        // rho_km = rho * 1e9 (kg/km^3), then a = -0.5*Cd*(A/m)*rho_km*|v|*v  in km/s^2
        // Equivalent: factor = 0.5 * Cd * (A/m) * rho * 1e9 * vrel_mag (gives 1/s)
        //             a_i = -factor * vrel_i  (km/s^2)
        let factor = 0.5 * self.cd * self.area_over_mass * rho * KG_PER_M3_TO_KG_PER_KM3 * vrel_mag;

        a_out[0] -= factor * vrel_x;
        a_out[1] -= factor * vrel_y;
        a_out[2] -= factor * vrel_z;
    }

    fn acceleration_with_context(
        &self,
        t: f64,
        r: &[f64; 3],
        v: &[f64; 3],
        step: &mut PerturbationStepContext,
        a_out: &mut [f64; 3],
    ) {
        let (rx, ry, rz, vx, vy, vz) = if let Some(ref prov) = self.cb_provider {
            let cb = prov.position_at_in_step(t, step);
            (r[0] - cb[0], r[1] - cb[1], r[2] - cb[2], v[0], v[1], v[2])
        } else {
            (r[0], r[1], r[2], v[0], v[1], v[2])
        };

        let r_mag = (rx * rx + ry * ry + rz * rz).sqrt();
        if r_mag < 1.0 {
            return;
        }
        let h = r_mag - self.body_radius_km;
        if h < 0.0 {
            return;
        }

        let (lat, lon) = if let Some(rot) = &self.rotation_provider {
            let fixed = rot.inertial_to_fixed_in_step(t, &[rx, ry, rz], step);
            (
                fixed[2].atan2((fixed[0] * fixed[0] + fixed[1] * fixed[1]).sqrt()),
                fixed[1].atan2(fixed[0]),
            )
        } else {
            (rz.atan2((rx * rx + ry * ry).sqrt()), ry.atan2(rx))
        };
        let rho = self.atmosphere.density_kg_m3(t, h, lat, lon);
        if !rho.is_finite() || rho < 1.0e-30 {
            return;
        }

        let vrel_x = vx - (self.omega[1] * rz - self.omega[2] * ry);
        let vrel_y = vy - (self.omega[2] * rx - self.omega[0] * rz);
        let vrel_z = vz - (self.omega[0] * ry - self.omega[1] * rx);
        let vrel_mag = (vrel_x * vrel_x + vrel_y * vrel_y + vrel_z * vrel_z).sqrt();
        let factor = 0.5 * self.cd * self.area_over_mass * rho * KG_PER_M3_TO_KG_PER_KM3 * vrel_mag;

        a_out[0] -= factor * vrel_x;
        a_out[1] -= factor * vrel_y;
        a_out[2] -= factor * vrel_z;
    }
}

#[cfg(test)]
mod tests {
    use super::{DragParameters, DragWithAtmosphereModel};
    use crate::atmosphere::AtmosphereModel;
    use crate::dynamics::perturbations::Perturbation;

    struct FixedAtmosphere(f64);

    impl AtmosphereModel for FixedAtmosphere {
        fn density_kg_m3(&self, _t: f64, _altitude_km: f64, _lat_rad: f64, _lon_rad: f64) -> f64 {
            self.0
        }
    }

    #[test]
    fn drag_uses_injected_atmosphere_model() {
        let drag = DragWithAtmosphereModel::new(
            DragParameters {
                cd: 2.2,
                area_m2: 2.0,
                mass_kg: 4.0,
                body_radius_km: 6378.0,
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
