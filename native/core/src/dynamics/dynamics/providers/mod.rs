pub(crate) mod egm;
mod resolution;
mod runtime;
mod spec;
mod validation;

use std::sync::Arc;

pub(crate) use resolution::{
    EnvironmentResolutionRequirements, ResolvedDynamicsData, ResolvedEnvironment,
    resolve_environment, resolve_environment_with_requirements,
};
pub use runtime::ProviderCacheStats;
pub(crate) use spec::MAX_PROVIDER_SAMPLE_POINTS;

use crate::{
    dynamics::dynamics::{
        NBodyEphemerisData,
        perturbations::{
            PerturbationConfig, ephemeris::EphemerisProvider, rotation::RotationProvider,
        },
    },
    environment::bodies::CelestialBody,
    mission::{scenario::BodyId, spacecraft::Spacecraft},
};

// ---------------------------------------------------------------------------
// Facet traits — ISP-compliant decomposition of ResolvedEnvironment
// ---------------------------------------------------------------------------
// Architecture decision: These facet traits allow consumers to depend on the
// narrowest slice of environment data they need, following Interface Segregation.
// All traits are object-safe for Arc<dyn EnvironmentQuery> storage.
/// Resolved dynamics model data.
pub(crate) trait DynamicsQuery {
    fn dynamics(&self) -> &ResolvedDynamicsData;
    fn nbody_ephemeris(&self) -> Option<&NBodyEphemerisData>;
}

/// Resolved body metadata and SOI data.
pub(crate) trait BodyQuery {
    fn central_body(&self) -> Option<&CelestialBody>;
    fn central_body_id(&self) -> Option<&BodyId>;
    fn body_order(&self) -> &[BodyId];
    fn resolved_body(&self, id: &BodyId) -> Option<&CelestialBody>;
    fn resolved_body_by_name(&self, name: &str) -> Option<&CelestialBody>;
    fn body_id_by_name(&self, name: &str) -> Option<&BodyId>;
    fn soi_radius_km(&self, id: &BodyId) -> Option<f64>;
    fn soi_radius_km_by_name(&self, name: &str) -> Option<f64>;
}

/// Resolved ephemeris and rotation providers.
///
/// `EphemerisProvider` and `RotationProvider` are concrete structs
/// (defined in `perturbations/ephemeris.rs` and `perturbations/rotation.rs`),
/// not traits. They are caching interpolation proxies with a single
/// implementation each -- no Strategy indirection is needed. All `Arc`
/// references are to the concrete type, not `dyn`.
///
/// **Cache contract:** `PerturbationStepContext` caches sampled values keyed
/// by provider pointer identity. This hot-path optimization depends on
/// provider identity being stable within a single integration step. The
/// facet migration does not change provider construction or lifetime -- only
/// how consumers obtain the `&Arc<EphemerisProvider>` reference.
pub(crate) trait ProviderQuery {
    fn body_provider(&self, id: &BodyId) -> Option<&Arc<EphemerisProvider>>;
    fn body_provider_by_name(&self, name: &str) -> Option<&Arc<EphemerisProvider>>;
    fn rotation_provider(&self, id: &BodyId) -> Option<&Arc<RotationProvider>>;
    fn rotation_provider_by_name(&self, name: &str) -> Option<&Arc<RotationProvider>>;
    fn sun_provider(&self) -> Option<&Arc<EphemerisProvider>>;
    fn central_body_provider(&self) -> Option<&Arc<EphemerisProvider>>;
    fn central_body_rotation(&self) -> Option<&Arc<RotationProvider>>;
}

/// Resolved perturbation configuration.
pub(crate) trait PerturbationQuery {
    fn perturbation_configs(&self, spacecraft: &Spacecraft) -> Vec<PerturbationConfig>;
}

/// Full environment surface. Use the narrowest facet possible.
///
/// **Object safety:** All 5 traits in this hierarchy must be object-safe
/// because planning stores `Arc<dyn EnvironmentQuery>`. All method
/// signatures use only `&self`, concrete return types, and sized parameters
/// -- no generics, no `Self: Sized` bounds, no associated types. The
/// `Vec<PerturbationConfig>` return in `PerturbationQuery` is owned and
/// object-safe. The `&impl FacetTrait` bounds in consumer functions are
/// for static dispatch only and do not affect object safety.
pub(crate) trait EnvironmentQuery:
    DynamicsQuery + BodyQuery + ProviderQuery + PerturbationQuery + Send + Sync
{
    fn cache_stats(&self) -> ProviderCacheStats;
}

impl std::fmt::Debug for dyn EnvironmentQuery + '_ {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("EnvironmentQuery(..)")
    }
}

/// Validate that all perturbation configs have their required providers resolved.
pub(crate) fn validate_perturbations<Q>(
    env: &Q,
    configs: &[PerturbationConfig],
) -> crate::runtime::errors::LeibnizResult<()>
where
    Q: ProviderQuery + ?Sized,
{
    use crate::runtime::errors::LeibnizError;
    for config in configs {
        match config {
            PerturbationConfig::Srp { .. } if env.sun_provider().is_none() => {
                return Err(LeibnizError::validation(
                    "perturbations require a resolved sun provider",
                ));
            }
            PerturbationConfig::ZonalHarmonics { body, .. }
            | PerturbationConfig::Drag { body, .. }
            | PerturbationConfig::Egm2008 { body, .. }
                if env.body_provider(body).is_none() =>
            {
                return Err(LeibnizError::validation(format!(
                    "perturbations require a resolved provider for body '{}'",
                    body.as_str()
                )));
            }
            PerturbationConfig::Drag { body, .. } | PerturbationConfig::Egm2008 { body, .. }
                if env.rotation_provider(body).is_none() =>
            {
                return Err(LeibnizError::validation(
                    "perturbations require a resolved body rotation provider",
                ));
            }
            PerturbationConfig::Srp { occulting_body, .. }
                if env.body_provider(occulting_body).is_none() =>
            {
                return Err(LeibnizError::validation(format!(
                    "perturbations require a resolved provider for occulting body '{}'",
                    occulting_body.as_str()
                )));
            }
            _ => {}
        }
    }
    Ok(())
}
