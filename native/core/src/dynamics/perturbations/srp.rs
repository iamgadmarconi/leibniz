use std::sync::Arc;

use crate::dynamics::providers::{ProviderKey, ProviderRuntimeSet};
use crate::errors::{LeibnizError, LeibnizResult};

use super::config::{PerturbationConfig, PerturbationKind};
use super::ephemeris::EphemerisProvider;
use super::registry::PerturbationDescriptor;
use super::{Perturbation, PerturbationStepContext};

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
    area_over_mass_km2_per_kg: f64,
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
        required_providers: &[ProviderKey::Sun],
        build,
    }
}

pub(crate) fn build(
    config: PerturbationConfig,
    providers: &ProviderRuntimeSet,
) -> LeibnizResult<Box<dyn Perturbation>> {
    let PerturbationConfig::Srp {
        cr,
        area_m2,
        mass_kg,
        occulting_body_radius_km,
        sun_radius_km,
        eclipse_model,
    } = config
    else {
        unreachable!("srp descriptor received non-srp config")
    };

    let sun_provider = providers.vector(ProviderKey::Sun).ok_or_else(|| {
        LeibnizError::ValueError("SRP requires sun ephemeris (sun_positions_flat)".into())
    })?;
    Ok(Box::new(SolarRadiationPressure::new(
        cr,
        area_m2,
        mass_kg,
        sun_provider,
        eclipse_model,
        sun_radius_km,
        occulting_body_radius_km,
        providers.vector(ProviderKey::CentralBody),
    )))
}

impl SolarRadiationPressure {
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        cr: f64,
        area_m2: f64,
        mass_kg: f64,
        sun_provider: Arc<EphemerisProvider>,
        eclipse_model: EclipseModel,
        sun_radius_km: f64,
        occulting_body_radius_km: f64,
        shadow_body_provider: Option<Arc<EphemerisProvider>>,
    ) -> Self {
        // A in m^2 / m in kg = m^2/kg.  Convert to km^2/kg for consistent units:
        // 1 m^2 = 1e-6 km^2
        let area_over_mass_km2_per_kg = (area_m2 * 1.0e-6) / mass_kg;
        Self {
            cr,
            area_over_mass_km2_per_kg,
            au_km: AU_KM,
            p_sr: P_SR_KM,
            sun_provider,
            eclipse_model,
            sun_radius_km,
            occulting_body_radius_km,
            shadow_body_provider,
        }
    }

    #[inline]
    fn vec_norm(v: &[f64; 3]) -> f64 {
        (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()
    }

    #[inline]
    fn vec_dot(a: &[f64; 3], b: &[f64; 3]) -> f64 {
        a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
    }

    /// Cylindrical shadow test.  Returns 1.0 (sunlit) or 0.0 (eclipsed).
    fn cylindrical_shadow_function(&self, sc: &[f64; 3], sun: &[f64; 3], body: &[f64; 3]) -> f64 {
        if self.occulting_body_radius_km <= 0.0 {
            return 1.0;
        }

        // Vector from body to Sun
        let bs = [sun[0] - body[0], sun[1] - body[1], sun[2] - body[2]];
        let bs_mag = Self::vec_norm(&bs);
        if bs_mag < 1.0 {
            return 1.0;
        }
        let bs_hat = [bs[0] / bs_mag, bs[1] / bs_mag, bs[2] / bs_mag];

        // Vector from body to spacecraft
        let bp = [sc[0] - body[0], sc[1] - body[1], sc[2] - body[2]];

        // Projection of bp onto the body->Sun direction
        let proj = bp[0] * bs_hat[0] + bp[1] * bs_hat[1] + bp[2] * bs_hat[2];

        // Spacecraft is on the Sun side of the body -> lit
        if proj >= 0.0 {
            return 1.0;
        }

        // Perpendicular distance from the shadow axis
        let perp_x = bp[0] - proj * bs_hat[0];
        let perp_y = bp[1] - proj * bs_hat[1];
        let perp_z = bp[2] - proj * bs_hat[2];
        let perp_dist = (perp_x * perp_x + perp_y * perp_y + perp_z * perp_z).sqrt();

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

        let to_sun = [sun[0] - sc[0], sun[1] - sc[1], sun[2] - sc[2]];
        let to_body = [body[0] - sc[0], body[1] - sc[1], body[2] - sc[2]];
        let d_sun = Self::vec_norm(&to_sun);
        let d_body = Self::vec_norm(&to_body);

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

        let cos_sep = (Self::vec_dot(&to_sun, &to_body) / (d_sun * d_body)).clamp(-1.0, 1.0);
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

    fn acceleration(&self, t: f64, r: &[f64; 3], _v: &[f64; 3], a_out: &mut [f64; 3]) {
        let sun = self.sun_provider.position_at(t);

        let dx = r[0] - sun[0];
        let dy = r[1] - sun[1];
        let dz = r[2] - sun[2];
        let r_sun2 = dx * dx + dy * dy + dz * dz;
        let r_sun = r_sun2.sqrt();
        if r_sun < 1.0 {
            return;
        }

        // Shadow check
        let body_pos = if let Some(ref prov) = self.shadow_body_provider {
            prov.position_at(t)
        } else {
            [0.0, 0.0, 0.0]
        };
        let nu = self.shadow_function(r, &sun, &body_pos);
        if nu < 1.0e-10 {
            return;
        }

        // a = -nu * P_sr * Cr * (A/m) * (AU/r_sun)^2 * d_hat
        let au2_r2 = (self.au_km * self.au_km) / r_sun2;
        let factor = -nu * self.p_sr * self.cr * self.area_over_mass_km2_per_kg * au2_r2 / r_sun;

        a_out[0] += factor * dx;
        a_out[1] += factor * dy;
        a_out[2] += factor * dz;
    }

    fn acceleration_with_context(
        &self,
        t: f64,
        r: &[f64; 3],
        _v: &[f64; 3],
        step: &mut PerturbationStepContext,
        a_out: &mut [f64; 3],
    ) {
        let sun = self.sun_provider.position_at_in_step(t, step);

        let dx = r[0] - sun[0];
        let dy = r[1] - sun[1];
        let dz = r[2] - sun[2];
        let r_sun2 = dx * dx + dy * dy + dz * dz;
        let r_sun = r_sun2.sqrt();
        if r_sun < 1.0 {
            return;
        }

        let body_pos = if let Some(ref prov) = self.shadow_body_provider {
            prov.position_at_in_step(t, step)
        } else {
            [0.0, 0.0, 0.0]
        };
        let nu = self.shadow_function(r, &sun, &body_pos);
        if nu < 1.0e-10 {
            return;
        }

        let au2_r2 = (self.au_km * self.au_km) / r_sun2;
        let factor = -nu * self.p_sr * self.cr * self.area_over_mass_km2_per_kg * au2_r2 / r_sun;

        a_out[0] += factor * dx;
        a_out[1] += factor * dy;
        a_out[2] += factor * dz;
    }
}
