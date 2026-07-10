use std::sync::Arc;

use super::{
    PerturbationProviders, PerturbationStepContext, ephemeris::EphemerisProvider,
    rotation::RotationProvider,
};
use crate::{
    environment::atmosphere::{AtmosphereModel, DensitySample},
    math::numerics::math::{cross3, is_finite_vec3, norm3, scale3, sub3},
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// One coherent sample of the atmosphere body's state, orientation, local
/// density, and spacecraft flow relative to that atmosphere.
///
/// The authoritative inertial flow is
/// `(v_sc - v_body) - omega x (r_sc - r_body)`.
#[derive(Debug, Clone)]
pub struct AtmosphericRelativeFlow {
    body_position_i_km: [f64; 3],
    body_velocity_i_km_s: [f64; 3],
    relative_position_i_km: [f64; 3],
    relative_velocity_i_km_s: [f64; 3],
    flow_velocity_i_km_s: [f64; 3],
    position_fixed_km: [f64; 3],
    altitude_km: f64,
    latitude_rad: f64,
    longitude_rad: f64,
    density: DensitySample,
}

impl AtmosphericRelativeFlow {
    pub const fn body_position_i_km(&self) -> [f64; 3] {
        self.body_position_i_km
    }

    pub const fn body_velocity_i_km_s(&self) -> [f64; 3] {
        self.body_velocity_i_km_s
    }

    pub const fn relative_position_i_km(&self) -> [f64; 3] {
        self.relative_position_i_km
    }

    pub const fn relative_velocity_i_km_s(&self) -> [f64; 3] {
        self.relative_velocity_i_km_s
    }

    pub const fn flow_velocity_i_km_s(&self) -> [f64; 3] {
        self.flow_velocity_i_km_s
    }

    pub const fn position_fixed_km(&self) -> [f64; 3] {
        self.position_fixed_km
    }

    pub const fn altitude_km(&self) -> f64 {
        self.altitude_km
    }

    pub const fn latitude_rad(&self) -> f64 {
        self.latitude_rad
    }

    pub const fn longitude_rad(&self) -> f64 {
        self.longitude_rad
    }

    pub const fn density(&self) -> &DensitySample {
        &self.density
    }

    /// Cannonball drag force in inertial axes and SI newtons.
    pub fn drag_force_i_n(&self, cd: f64, area_m2: f64) -> LeibnizResult<[f64; 3]> {
        if !cd.is_finite() || cd <= 0.0 {
            return Err(LeibnizError::validation(
                "aerodynamic coefficient must be finite and positive",
            ));
        }
        if !area_m2.is_finite() || area_m2 <= 0.0 {
            return Err(LeibnizError::validation(
                "aerodynamic area must be finite and positive",
            ));
        }

        let velocity_m_s = scale3(self.flow_velocity_i_km_s, 1.0e3);
        let speed_m_s = norm3(velocity_m_s);
        if speed_m_s == 0.0 || self.density.density_kg_m3() == 0.0 {
            return Ok([0.0; 3]);
        }
        let force = scale3(
            velocity_m_s,
            -0.5 * self.density.density_kg_m3() * cd * area_m2 * speed_m_s,
        );
        if !is_finite_vec3(force) {
            return Err(LeibnizError::runtime(
                "aerodynamic force evaluation produced non-finite components",
            ));
        }
        Ok(force)
    }
}

/// Shared service used by both translational drag and aerodynamic torque.
pub struct AtmosphericRelativeFlowEvaluator {
    body_radius_km: f64,
    /// Provider-free fallback for direct, locally constructed models. A
    /// resolved rotation provider supersedes this value for both orientation
    /// and angular velocity so production scenarios have one authority.
    fallback_omega_rad_s: [f64; 3],
    body_provider: Option<Arc<EphemerisProvider>>,
    rotation_provider: Option<Arc<RotationProvider>>,
    atmosphere: Box<dyn AtmosphereModel>,
}

impl AtmosphericRelativeFlowEvaluator {
    pub fn new(
        body_radius_km: f64,
        omega_rad_s: [f64; 3],
        body_provider: Option<Arc<EphemerisProvider>>,
        rotation_provider: Option<Arc<RotationProvider>>,
        atmosphere: Box<dyn AtmosphereModel>,
    ) -> LeibnizResult<Self> {
        if !body_radius_km.is_finite() || body_radius_km < 0.0 {
            return Err(LeibnizError::validation(
                "atmospheric flow body radius must be finite and non-negative",
            ));
        }
        if !is_finite_vec3(omega_rad_s) {
            return Err(LeibnizError::validation(
                "atmospheric flow angular velocity must be finite",
            ));
        }
        Ok(Self {
            body_radius_km,
            fallback_omega_rad_s: omega_rad_s,
            body_provider,
            rotation_provider,
            atmosphere,
        })
    }

    pub(crate) fn from_providers(
        body_radius_km: f64,
        omega_rad_s: [f64; 3],
        providers: &PerturbationProviders,
        atmosphere: Box<dyn AtmosphereModel>,
    ) -> LeibnizResult<Self> {
        Self::new(
            body_radius_km,
            omega_rad_s,
            providers.ephemeris.clone(),
            providers.rotation.clone(),
            atmosphere,
        )
    }

    pub fn sample(
        &self,
        t: f64,
        spacecraft_position_i_km: [f64; 3],
        spacecraft_velocity_i_km_s: [f64; 3],
        step: &mut PerturbationStepContext,
    ) -> LeibnizResult<AtmosphericRelativeFlow> {
        if !t.is_finite() {
            return Err(LeibnizError::runtime(
                "atmospheric flow sample time must be finite",
            ));
        }
        if !is_finite_vec3(spacecraft_position_i_km) || !is_finite_vec3(spacecraft_velocity_i_km_s)
        {
            return Err(LeibnizError::runtime(
                "atmospheric flow spacecraft state contains non-finite components",
            ));
        }

        let body_state = match self.body_provider.as_ref() {
            Some(provider) => provider.try_state_at_in_step(t, step)?,
            None => [0.0; 6],
        };
        let body_position_i_km = [body_state[0], body_state[1], body_state[2]];
        let body_velocity_i_km_s = [body_state[3], body_state[4], body_state[5]];
        if !is_finite_vec3(body_position_i_km) || !is_finite_vec3(body_velocity_i_km_s) {
            return Err(LeibnizError::runtime(
                "atmosphere-body ephemeris provider returned a non-finite state",
            ));
        }

        let relative_position_i_km = sub3(spacecraft_position_i_km, body_position_i_km);
        let relative_velocity_i_km_s = sub3(spacecraft_velocity_i_km_s, body_velocity_i_km_s);
        let omega_rad_s = match self.rotation_provider.as_ref() {
            Some(provider) => provider.angular_velocity_inertial_in_step(t, step)?,
            None => self.fallback_omega_rad_s,
        };
        let flow_velocity_i_km_s = sub3(
            relative_velocity_i_km_s,
            cross3(omega_rad_s, relative_position_i_km),
        );
        let radius_km = norm3(relative_position_i_km);
        if !radius_km.is_finite() || radius_km < 1.0 {
            return Err(LeibnizError::runtime(format!(
                "atmospheric flow geometry is singular at radius {radius_km} km"
            )));
        }
        let altitude_km = radius_km - self.body_radius_km;
        if altitude_km < 0.0 {
            return Err(LeibnizError::runtime(format!(
                "atmospheric flow spacecraft is inside the configured body: altitude {altitude_km} km"
            )));
        }

        let position_fixed_km = match self.rotation_provider.as_ref() {
            Some(provider) => {
                provider.inertial_to_fixed_in_step(t, &relative_position_i_km, step)?
            }
            None => relative_position_i_km,
        };
        if !is_finite_vec3(position_fixed_km) {
            return Err(LeibnizError::runtime(
                "atmosphere rotation provider returned a non-finite position",
            ));
        }
        let latitude_rad =
            position_fixed_km[2].atan2(norm3([position_fixed_km[0], position_fixed_km[1], 0.0]));
        let longitude_rad = position_fixed_km[1].atan2(position_fixed_km[0]);
        let density = self
            .atmosphere
            .density_sample(t, altitude_km, latitude_rad, longitude_rad)
            .map_err(|error| {
                LeibnizError::runtime(format!("atmosphere density evaluation failed: {error}"))
            })?;

        Ok(AtmosphericRelativeFlow {
            body_position_i_km,
            body_velocity_i_km_s,
            relative_position_i_km,
            relative_velocity_i_km_s,
            flow_velocity_i_km_s,
            position_fixed_km,
            altitude_km,
            latitude_rad,
            longitude_rad,
            density,
        })
    }
}
