pub use super::drag::DragParameters as DragConfig;
use super::srp::EclipseModel;
pub use crate::environment::atmosphere::{
    AtmosphereConfig, normalize_atmosphere_name, validate_weather_series,
};
use crate::{
    mission::scenario::BodyId,
    runtime::units::{AngleDeg, AreaM2, BodyRadiusKm, GravParam},
};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum PerturbationKind {
    ZonalHarmonics,
    Egm2008,
    Drag,
    Srp,
}

impl PerturbationKind {
    pub fn as_str(self) -> &'static str {
        super::registry::descriptor(self).id
    }

    pub fn parse(value: &str) -> Option<Self> {
        super::registry::parse_kind(value)
    }

    pub fn supported_ids() -> Vec<&'static str> {
        super::registry::supported_ids()
    }
}

#[derive(Debug, Clone)]
pub struct GravityConfig {
    pub body: BodyId,
    pub body_mu: GravParam,
    pub body_radius: BodyRadiusKm,
    pub j_coeffs: Vec<f64>,
    pub pole_ra: AngleDeg,
    pub pole_dec: AngleDeg,
}

#[derive(Debug, Clone)]
pub struct Egm2008Config {
    pub body: BodyId,
    pub body_mu: GravParam,
    pub body_radius: BodyRadiusKm,
    pub coeff_path: String,
    pub degree: usize,
    pub order: usize,
}

#[derive(Debug, Clone)]
pub struct SrpConfig {
    pub occulting_body: BodyId,
    pub cr: f64,
    pub area_m2: AreaM2,
    pub occulting_body_radius_km: BodyRadiusKm,
    pub sun_radius_km: BodyRadiusKm,
    pub eclipse_model: EclipseModel,
}

/// Pure-data description of a perturbation, free of any Python/FFI types.
#[derive(Debug, Clone)]
pub enum PerturbationConfig {
    ZonalHarmonics {
        body: BodyId,
        body_mu: GravParam,
        body_radius: BodyRadiusKm,
        j_coeffs: Vec<f64>,
        pole_ra: AngleDeg,
        pole_dec: AngleDeg,
    },
    Egm2008 {
        body: BodyId,
        body_mu: GravParam,
        body_radius: BodyRadiusKm,
        coeff_path: String,
        degree: usize,
        order: usize,
    },
    Drag {
        body: BodyId,
        drag: DragConfig,
        atmosphere: AtmosphereConfig,
    },
    Srp {
        occulting_body: BodyId,
        cr: f64,
        area_m2: AreaM2,
        occulting_body_radius_km: BodyRadiusKm,
        sun_radius_km: BodyRadiusKm,
        eclipse_model: EclipseModel,
    },
}

impl PerturbationConfig {
    pub fn kind(&self) -> PerturbationKind {
        match self {
            Self::ZonalHarmonics { .. } => PerturbationKind::ZonalHarmonics,
            Self::Egm2008 { .. } => PerturbationKind::Egm2008,
            Self::Drag { .. } => PerturbationKind::Drag,
            Self::Srp { .. } => PerturbationKind::Srp,
        }
    }

    pub fn resolved_egm2008(
        body: BodyId,
        body_mu: GravParam,
        body_radius: BodyRadiusKm,
        coefficients_file: String,
        degree: usize,
        order: usize,
    ) -> Self {
        Self::Egm2008 {
            body,
            body_mu,
            body_radius,
            coeff_path: coefficients_file,
            degree,
            order,
        }
    }

    pub fn as_gravity_config(&self) -> Option<GravityConfig> {
        match self {
            Self::ZonalHarmonics {
                body,
                body_mu,
                body_radius,
                j_coeffs,
                pole_ra,
                pole_dec,
            } => Some(GravityConfig {
                body: body.clone(),
                body_mu: *body_mu,
                body_radius: *body_radius,
                j_coeffs: j_coeffs.clone(),
                pole_ra: *pole_ra,
                pole_dec: *pole_dec,
            }),
            _ => None,
        }
    }

    pub fn as_egm2008_config(&self) -> Option<Egm2008Config> {
        match self {
            Self::Egm2008 {
                body,
                body_mu,
                body_radius,
                coeff_path,
                degree,
                order,
            } => Some(Egm2008Config {
                body: body.clone(),
                body_mu: *body_mu,
                body_radius: *body_radius,
                coeff_path: coeff_path.clone(),
                degree: *degree,
                order: *order,
            }),
            _ => None,
        }
    }

    pub fn as_srp_config(&self) -> Option<SrpConfig> {
        match self {
            Self::Srp {
                occulting_body,
                cr,
                area_m2,
                occulting_body_radius_km,
                sun_radius_km,
                eclipse_model,
            } => Some(SrpConfig {
                occulting_body: occulting_body.clone(),
                cr: *cr,
                area_m2: *area_m2,
                occulting_body_radius_km: *occulting_body_radius_km,
                sun_radius_km: *sun_radius_km,
                eclipse_model: *eclipse_model,
            }),
            _ => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{PerturbationKind, normalize_atmosphere_name, validate_weather_series};
    use crate::environment::atmosphere::WEATHER_AP_STRIDE;

    #[test]
    fn perturbation_config_surface_does_not_store_runtime_mass() {
        let source = include_str!("config.rs");
        let production_surface = source
            .split("#[cfg(test)]")
            .next()
            .expect("config source should contain production code before tests");

        assert!(
            !production_surface.contains("reference_mass_kg"),
            "drag/srp perturbation configs should not carry runtime mass"
        );
    }

    #[test]
    fn supported_ids_cover_all_registry_kinds() {
        let ids = PerturbationKind::supported_ids();
        assert_eq!(ids, vec!["zonal_harmonics", "egm2008", "drag", "srp"]);
    }

    #[test]
    fn normalizes_canonical_nrlmsis_name() {
        assert_eq!(normalize_atmosphere_name("NRLMSIS21"), "nrlmsis21");
    }

    #[test]
    fn weather_series_validation_rejects_stride_mismatch() {
        let err = validate_weather_series(
            &[0.0, 1.0],
            &[1.0, 1.0],
            &[1.0, 1.0],
            &[0.0; WEATHER_AP_STRIDE],
        )
        .expect_err("ap stride mismatch should fail");
        assert!(err.to_string().contains("ap_series_flat length"));
    }
}
