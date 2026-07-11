mod resolution;
mod spec;
mod validation;
mod world;

use std::sync::Arc;

pub(crate) use resolution::{
    EnvironmentResolutionRequirements, ResolvedDynamicsData, ResolvedEnvironment,
    resolve_environment, resolve_environment_with_requirements, resolve_provider_world,
    validate_environment_body_sample_work,
};
pub(crate) use spec::MAX_PROVIDER_SAMPLE_POINTS;
pub(crate) use validation::{validate_provider_world_work, validate_requested_perturbations};
pub(crate) use world::{ProviderRequirements, ProviderWorldSpec};

use crate::{
    dynamics::dynamics::{
        NBodyEphemerisData,
        perturbations::{
            PerturbationConfig, ephemeris::EphemerisProvider, rotation::RotationProvider,
        },
    },
    environment::bodies::CelestialBody,
    mission::{scenario::BodyRegistryKey, spacecraft::Spacecraft},
    runtime::errors::LeibnizResult,
};

// ---------------------------------------------------------------------------
// Facet traits — ISP-compliant decomposition of ResolvedEnvironment
// ---------------------------------------------------------------------------
// Architecture decision: These facet traits allow consumers to depend on the
// narrowest slice of environment data they need, following Interface Segregation.
// All traits are object-safe for trait-object storage.
/// Resolved dynamics model data.
pub(crate) trait DynamicsQuery {
    fn dynamics(&self) -> &ResolvedDynamicsData;
    fn nbody_ephemeris(&self) -> Option<&NBodyEphemerisData>;
}

/// Resolved body metadata and SOI data.
pub(crate) trait BodyQuery {
    fn central_body(&self) -> Option<&CelestialBody>;
    fn central_body_id(&self) -> Option<&BodyRegistryKey>;
    fn body_order(&self) -> &[BodyRegistryKey];
    fn resolved_body(&self, id: &BodyRegistryKey) -> Option<&CelestialBody>;
    fn soi_radius_km(&self, id: &BodyRegistryKey) -> Option<f64>;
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
    fn body_provider(&self, id: &BodyRegistryKey) -> Option<&Arc<EphemerisProvider>>;
    fn rotation_provider(&self, id: &BodyRegistryKey) -> Option<&Arc<RotationProvider>>;
    fn sun_provider(&self) -> Option<&Arc<EphemerisProvider>>;
    fn central_body_provider(&self) -> Option<&Arc<EphemerisProvider>>;
}

/// Resolved perturbation configuration.
pub(crate) trait PerturbationQuery {
    fn perturbation_configs(&self, spacecraft: &Spacecraft) -> Vec<PerturbationConfig>;
}

/// Body metadata and runtime providers, without any force-model authority.
///
/// Provider-only propagation paths store this contract so they cannot inspect
/// dynamics or perturbation configuration that does not belong to their
/// execution world.
pub(crate) trait ProviderWorldQuery: BodyQuery + ProviderQuery + Send + Sync {}

impl<T> ProviderWorldQuery for T where T: BodyQuery + ProviderQuery + Send + Sync + ?Sized {}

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
    DynamicsQuery + PerturbationQuery + ProviderWorldQuery + Send + Sync
{
    /// Rebuild the resolved environment around one of its prepared bodies.
    /// N-body environments also preserve inertial axes and ephemeris time
    /// origin while reconstructing their third-body model.
    fn centered_on(&self, center: &BodyRegistryKey) -> LeibnizResult<Arc<dyn EnvironmentQuery>>;
}

impl std::fmt::Debug for dyn EnvironmentQuery + '_ {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("EnvironmentQuery(..)")
    }
}

impl std::fmt::Debug for dyn ProviderWorldQuery + '_ {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("ProviderWorldQuery(..)")
    }
}

#[cfg(test)]
mod interface_segregation_tests {
    use std::sync::Arc;

    use super::{EnvironmentQuery, ProviderWorldQuery};

    #[test]
    fn full_environment_trait_objects_upcast_without_an_adapter() {
        fn upcast(world: Arc<dyn EnvironmentQuery>) -> Arc<dyn ProviderWorldQuery> {
            world
        }

        let _: fn(Arc<dyn EnvironmentQuery>) -> Arc<dyn ProviderWorldQuery> = upcast;
    }

    #[test]
    fn provider_only_storage_has_no_full_environment_or_unresolved_dynamics_seam() {
        let request = include_str!("../request.rs");
        let propagation = include_str!("../../propagation/service.rs");
        let simulation = include_str!("../../../simulation/kernel/environment.rs");
        let resolution = include_str!("resolution.rs");

        assert!(request.contains("provider_world: Option<Arc<dyn ProviderWorldQuery>>"));
        assert!(propagation.contains("provider_world: Option<Arc<dyn ProviderWorldQuery>>"));
        assert!(simulation.contains("providers: Option<Arc<dyn ProviderWorldQuery>>"));
        assert!(!request.contains("provider_world: Option<Arc<dyn EnvironmentQuery>>"));
        assert!(!propagation.contains("provider_world: Option<Arc<dyn EnvironmentQuery>>"));
        assert!(!simulation.contains("providers: Option<Arc<dyn EnvironmentQuery>>"));
        assert!(!resolution.contains("ResolvedDynamicsData::None"));
    }
}
