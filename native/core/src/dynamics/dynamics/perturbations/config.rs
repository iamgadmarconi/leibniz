pub use super::drag::DragConfig;
use super::srp::EclipseModel;
pub use crate::environment::atmosphere::{
    AtmosphereConfig, normalize_atmosphere_name, validate_weather_series,
};
use crate::{
    environment::gravity::SphericalHarmonicTruncation,
    mission::scenario::BodyRegistryKey,
    runtime::units::{AreaM2, BodyRadiusKm, GravitationalParameterKm3S2},
};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum PerturbationKind {
    ZonalHarmonics,
    SphericalHarmonics,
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
    pub body: BodyRegistryKey,
    pub body_mu: GravitationalParameterKm3S2,
    pub body_radius: BodyRadiusKm,
    pub j_coeffs: Vec<f64>,
    /// Body north-pole unit vector expressed in the propagated inertial axes.
    /// Explicit provider-free fallback pole. Resolved scenarios set this to
    /// `None` and require their prepared rotation provider.
    pub pole_unit_inertial: Option<[f64; 3]>,
}

#[derive(Debug, Clone)]
pub struct SphericalHarmonicsConfig {
    pub body: BodyRegistryKey,
    pub body_mu: GravitationalParameterKm3S2,
    pub body_radius: BodyRadiusKm,
    pub coeff_path: String,
    pub truncation: SphericalHarmonicTruncation,
}

#[derive(Debug, Clone)]
pub struct SrpConfig {
    pub occulting_body: BodyRegistryKey,
    pub cr: f64,
    pub area_m2: AreaM2,
    pub occulting_body_radius_km: BodyRadiusKm,
    pub sun_radius_km: BodyRadiusKm,
    pub eclipse_model: EclipseModel,
}

#[derive(Debug, Clone)]
pub(crate) struct DragPerturbationConfig {
    pub drag: DragConfig,
    pub atmosphere: AtmosphereConfig,
}

/// Pure-data description of a perturbation, free of any Python/FFI types.
#[derive(Debug, Clone)]
pub enum PerturbationConfig {
    ZonalHarmonics {
        body: BodyRegistryKey,
        body_mu: GravitationalParameterKm3S2,
        body_radius: BodyRadiusKm,
        j_coeffs: Vec<f64>,
        /// Explicit provider-free fallback pole. Resolved scenarios use
        /// `None`, so losing the prepared rotation provider fails closed.
        pole_unit_inertial: Option<[f64; 3]>,
    },
    SphericalHarmonics {
        body: BodyRegistryKey,
        body_mu: GravitationalParameterKm3S2,
        body_radius: BodyRadiusKm,
        coeff_path: String,
        truncation: SphericalHarmonicTruncation,
    },
    Drag {
        body: BodyRegistryKey,
        drag: DragConfig,
        atmosphere: AtmosphereConfig,
    },
    Srp {
        occulting_body: BodyRegistryKey,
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
            Self::SphericalHarmonics { .. } => PerturbationKind::SphericalHarmonics,
            Self::Drag { .. } => PerturbationKind::Drag,
            Self::Srp { .. } => PerturbationKind::Srp,
        }
    }

    pub fn resolved_spherical_harmonics(
        body: BodyRegistryKey,
        body_mu: GravitationalParameterKm3S2,
        body_radius: BodyRadiusKm,
        coefficients_file: String,
        truncation: SphericalHarmonicTruncation,
    ) -> Self {
        Self::SphericalHarmonics {
            body,
            body_mu,
            body_radius,
            coeff_path: coefficients_file,
            truncation,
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
        assert_eq!(
            ids,
            vec!["zonal_harmonics", "spherical_harmonics", "drag", "srp"]
        );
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

    #[test]
    fn perturbation_config_surface_avoids_clone_based_builder_accessors() {
        let source = include_str!("config.rs").replace('\r', "");
        let production_surface = source
            .split("#[cfg(test)]")
            .next()
            .expect("config source should contain production code before tests");

        assert!(
            !production_surface.contains("pub fn as_gravity_config"),
            "builder-facing gravity accessors should consume config once instead of cloning it"
        );
        assert!(
            !production_surface.contains("pub fn as_spherical_harmonics_config"),
            "builder-facing spherical harmonics accessors should consume config once instead of cloning it"
        );
        assert!(
            !production_surface.contains("pub fn as_srp_config"),
            "builder-facing srp accessors should consume config once instead of cloning it"
        );
    }
}
