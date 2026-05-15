use std::sync::Arc;

use super::{
    Perturbation, PerturbationProviders, PerturbationStepContext,
    config::{PerturbationKind, SrpConfig},
    ephemeris::EphemerisProvider,
    registry::PerturbationDescriptor,
};
use crate::{
    dynamics::dynamics::DynamicsState,
    math::numerics::math::{dot3, norm3, scale3, sub3},
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Solar radiation pressure with selectable eclipse models.
///
/// Uses the cannonball model: the spacecraft is a sphere with reflectivity
/// coefficient `cr`. Eclipse attenuation can be either:
/// - cylindrical: binary lit/eclipsed (legacy)
/// - conical: smooth umbra/penumbra using finite Sun/body angular radii
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EclipseModel {
    Cylindrical,
    Conical,
}

impl EclipseModel {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Cylindrical => "cylindrical",
            Self::Conical => "conical",
        }
    }

    pub fn parse(value: &str) -> Option<Self> {
        match value.trim().to_ascii_lowercase().as_str() {
            "cylindrical" => Some(Self::Cylindrical),
            "conical" => Some(Self::Conical),
            _ => None,
        }
    }

    pub fn supported_ids() -> [&'static str; 2] {
        [Self::Conical.as_str(), Self::Cylindrical.as_str()]
    }
}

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

const AU_KM: f64 = 1.495978707e8;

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
        if r_sun < 1.0 {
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
        if nu < 1.0e-10 {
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

    /// Cylindrical shadow test.  Returns 1.0 (sunlit) or 0.0 (eclipsed).
    fn cylindrical_shadow_function(&self, sc: &[f64; 3], sun: &[f64; 3], body: &[f64; 3]) -> f64 {
        if self.occulting_body_radius_km <= 0.0 {
            return 1.0;
        }

        // Vector from body to Sun
        let bs = sub3(*sun, *body);
        let bs_mag = norm3(bs);
        if bs_mag < 1.0 {
            return 1.0;
        }
        let bs_hat = scale3(bs, 1.0 / bs_mag);

        // Vector from body to spacecraft
        let bp = sub3(*sc, *body);

        // Projection of bp onto the body->Sun direction
        let proj = dot3(bp, bs_hat);

        // Spacecraft is on the Sun side of the body -> lit
        if proj >= 0.0 {
            return 1.0;
        }

        // Perpendicular distance from the shadow axis
        let perp = sub3(bp, scale3(bs_hat, proj));
        let perp_dist = norm3(perp);

        if perp_dist < self.occulting_body_radius_km {
            0.0
        } else {
            1.0
        }
    }

    fn overlap_area(r1: f64, r2: f64, d: f64) -> f64 {
        use std::f64::consts::PI;

        if r1 <= 0.0 || r2 <= 0.0 {
            return 0.0;
        }
        if d >= r1 + r2 {
            return 0.0;
        }
        if d <= (r1 - r2).abs() {
            let r = r1.min(r2);
            return PI * r * r;
        }
        if d <= 0.0 {
            let r = r1.min(r2);
            return PI * r * r;
        }

        let c1 = ((d * d + r1 * r1 - r2 * r2) / (2.0 * d * r1)).clamp(-1.0, 1.0);
        let c2 = ((d * d + r2 * r2 - r1 * r1) / (2.0 * d * r2)).clamp(-1.0, 1.0);
        let term = ((-d + r1 + r2) * (d + r1 - r2) * (d - r1 + r2) * (d + r1 + r2)).max(0.0);

        r1 * r1 * c1.acos() + r2 * r2 * c2.acos() - 0.5 * term.sqrt()
    }

    /// Conical eclipse using finite Sun/body apparent radii.
    ///
    /// Returns visible Sun fraction `nu` in [0, 1]:
    ///   - 1.0 full sun, 0.0 full umbra, (0,1) penumbra.
    fn conical_shadow_function(&self, sc: &[f64; 3], sun: &[f64; 3], body: &[f64; 3]) -> f64 {
        use std::f64::consts::PI;

        if self.sun_radius_km <= 0.0 || self.occulting_body_radius_km <= 0.0 {
            return 1.0;
        }

        let to_sun = sub3(*sun, *sc);
        let to_body = sub3(*body, *sc);
        let d_sun = norm3(to_sun);
        let d_body = norm3(to_body);

        if d_sun <= 1.0 {
            return 1.0;
        }
        if d_body <= self.occulting_body_radius_km {
            return 0.0;
        }

        let alpha_sun = (self.sun_radius_km / d_sun).clamp(0.0, 1.0).asin();
        let alpha_body = (self.occulting_body_radius_km / d_body)
            .clamp(0.0, 1.0)
            .asin();

        if alpha_sun <= 0.0 {
            return 1.0;
        }

        let cos_sep = (dot3(to_sun, to_body) / (d_sun * d_body)).clamp(-1.0, 1.0);
        let sep = cos_sep.acos();

        // No apparent overlap.
        if sep >= alpha_sun + alpha_body {
            return 1.0;
        }

        // Full occultation of the solar disk (umbra).
        if alpha_body >= alpha_sun && sep <= alpha_body - alpha_sun {
            return 0.0;
        }

        let sun_disk_area = PI * alpha_sun * alpha_sun;
        if sun_disk_area <= 0.0 {
            return 1.0;
        }

        // Annular case: occulting body fully inside the solar disk.
        if alpha_sun > alpha_body && sep <= alpha_sun - alpha_body {
            let blocked = PI * alpha_body * alpha_body;
            return (1.0 - blocked / sun_disk_area).clamp(0.0, 1.0);
        }

        // Penumbra: partial overlap.
        let blocked = Self::overlap_area(alpha_sun, alpha_body, sep);
        (1.0 - blocked / sun_disk_area).clamp(0.0, 1.0)
    }

    fn shadow_function(&self, sc: &[f64; 3], sun: &[f64; 3], body: &[f64; 3]) -> f64 {
        match self.eclipse_model {
            EclipseModel::Cylindrical => self.cylindrical_shadow_function(sc, sun, body),
            EclipseModel::Conical => self.conical_shadow_function(sc, sun, body),
        }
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
