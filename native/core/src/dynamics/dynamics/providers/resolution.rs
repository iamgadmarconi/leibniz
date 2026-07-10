use std::{
    collections::{BTreeSet, HashMap},
    f64::consts::FRAC_PI_2,
    sync::Arc,
};

use super::{
    spec::MAX_PROVIDER_SAMPLE_POINTS,
    world::{ProviderRequirements, ProviderWorldSpec},
};
use crate::{
    dynamics::dynamics::{
        Cr3bpScaling, ModelSpec, NBodyEphemerisData, build_n_body_model_spec,
        build_nbody_ephemeris_from_registry,
        cache::{CachePolicy, CacheScope},
        nbody_builder::nbody_sample_count,
        perturbations::{
            DragConfig, PerturbationConfig, ephemeris::EphemerisProvider,
            rotation::RotationProvider,
        },
    },
    environment::{
        atmosphere::AtmosphereConfig,
        bodies::CelestialBody,
        frames::frame::{FrameAxes, InertialAxes},
        gravity::{
            EnvVarGravityCoeffPathResolver, GravityCoeffPathResolver, SphericalHarmonicTruncation,
        },
        spice::SpiceCapability,
    },
    math::numerics::{
        cmp::{eq_f64, eq_f64_slice},
        math::norm3,
    },
    mission::{
        scenario::{
            AtmosphereModelId, BodyRegistryKey, DynamicsSpec, PerturbationSpec, ScenarioSpec,
            ScenarioWorkBudget,
        },
        spacecraft::Spacecraft,
    },
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
        units::{AreaM2, BodyRadiusKm, Cr3bpMassRatio, GravitationalParameterKm3S2},
    },
};

pub(super) const SPICE_PROVIDER_SAMPLES: usize = 200;
/// Maximum spacing after each coarse rotation interval has been split at its
/// midpoint. The midpoint stencil catches an interior rate/orientation
/// excursion that an endpoint-only grid can alias away.
const ROTATION_MAX_SAMPLE_INTERVAL_S: f64 = 7_200.0;
const ROTATION_MAX_PHASE_STEP_RAD: f64 = FRAC_PI_2;
const N_BODY_MIN_SAMPLES: usize = 256;
const N_BODY_MAX_SAMPLES: usize = 8192;
const N_BODY_SAMPLES_PER_DAY: f64 = 1.0;
const SUN_CACHE_ID: &str = "cache.providers.sun";
const CENTRAL_BODY_CACHE_ID: &str = "cache.providers.central_body";
const ROTATION_CACHE_ID: &str = "cache.providers.rotation";
const BODY_VECTOR_CACHE_ID: &str = "cache.providers.body_vector";
const BODY_ROTATION_CACHE_ID: &str = "cache.providers.body_rotation";

#[derive(Debug, Clone)]
pub(crate) enum ResolvedDynamicsData {
    TwoBody {
        mu: GravitationalParameterKm3S2,
    },
    NBody(NBodyEphemerisData),
    Cr3bp {
        mass_ratio: Cr3bpMassRatio,
        scaling: Option<Cr3bpScaling>,
    },
    Hamiltonian {
        jac_h: Vec<Vec<Vec<f64>>>,
        clmo: Vec<Vec<u32>>,
    },
}

fn eq_exponential_atmosphere(
    lhs: &crate::environment::atmosphere::ExponentialAtmosphereConfig,
    rhs: &crate::environment::atmosphere::ExponentialAtmosphereConfig,
) -> bool {
    eq_f64(lhs.rho0, rhs.rho0)
        && eq_f64(lhs.h0, rhs.h0)
        && eq_f64(lhs.scale_height, rhs.scale_height)
}

fn eq_atmosphere(lhs: &AtmosphereConfig, rhs: &AtmosphereConfig) -> bool {
    match (lhs, rhs) {
        (AtmosphereConfig::Exponential(lhs), AtmosphereConfig::Exponential(rhs)) => {
            eq_exponential_atmosphere(lhs, rhs)
        }
        (AtmosphereConfig::Nrlmsis21(lhs), AtmosphereConfig::Nrlmsis21(rhs)) => {
            lhs.structurally_eq(rhs)
        }
        _ => false,
    }
}

#[derive(Debug, Clone)]
pub(crate) enum GravityModel {
    Zonal {
        j_coeffs: Vec<f64>,
    },
    SphericalHarmonics {
        coefficients_file: String,
        truncation: SphericalHarmonicTruncation,
    },
}

impl PartialEq for GravityModel {
    fn eq(&self, other: &Self) -> bool {
        match (self, other) {
            (
                Self::Zonal {
                    j_coeffs: lhs_j_coeffs,
                },
                Self::Zonal {
                    j_coeffs: rhs_j_coeffs,
                },
            ) => eq_f64_slice(lhs_j_coeffs, rhs_j_coeffs),
            (
                Self::SphericalHarmonics {
                    coefficients_file: lhs_coefficients_file,
                    truncation: lhs_truncation,
                },
                Self::SphericalHarmonics {
                    coefficients_file: rhs_coefficients_file,
                    truncation: rhs_truncation,
                },
            ) => lhs_coefficients_file == rhs_coefficients_file && lhs_truncation == rhs_truncation,
            _ => false,
        }
    }
}

impl Eq for GravityModel {}

#[derive(Debug, Clone)]
pub(crate) struct GravityPerturbationSpec {
    body: BodyRegistryKey,
    body_mu: GravitationalParameterKm3S2,
    body_radius: BodyRadiusKm,
    model: GravityModel,
}

impl PartialEq for GravityPerturbationSpec {
    fn eq(&self, other: &Self) -> bool {
        self.body == other.body
            && eq_f64(self.body_mu.raw(), other.body_mu.raw())
            && eq_f64(self.body_radius.raw(), other.body_radius.raw())
            && self.model == other.model
    }
}

impl Eq for GravityPerturbationSpec {}

impl GravityPerturbationSpec {
    pub(crate) fn body_id(&self) -> &BodyRegistryKey {
        &self.body
    }
}

#[derive(Debug, Clone)]
pub(crate) struct DragPerturbationSpec {
    body: BodyRegistryKey,
    body_radius_km: BodyRadiusKm,
    atmosphere: AtmosphereConfig,
}

impl PartialEq for DragPerturbationSpec {
    fn eq(&self, other: &Self) -> bool {
        self.body == other.body
            && eq_f64(self.body_radius_km.raw(), other.body_radius_km.raw())
            && eq_atmosphere(&self.atmosphere, &other.atmosphere)
    }
}

impl Eq for DragPerturbationSpec {}

impl DragPerturbationSpec {
    pub(crate) fn body_id(&self) -> &BodyRegistryKey {
        &self.body
    }
}

#[derive(Debug, Clone)]
pub(crate) struct SrpPerturbationSpec {
    body: BodyRegistryKey,
    occulting_body_radius_km: BodyRadiusKm,
    sun_radius_km: BodyRadiusKm,
    eclipse_model: crate::dynamics::dynamics::perturbations::srp::EclipseModel,
}

impl PartialEq for SrpPerturbationSpec {
    fn eq(&self, other: &Self) -> bool {
        self.body == other.body
            && eq_f64(
                self.occulting_body_radius_km.raw(),
                other.occulting_body_radius_km.raw(),
            )
            && eq_f64(self.sun_radius_km.raw(), other.sun_radius_km.raw())
            && self.eclipse_model == other.eclipse_model
    }
}

impl Eq for SrpPerturbationSpec {}

impl SrpPerturbationSpec {
    pub(crate) fn body_id(&self) -> &BodyRegistryKey {
        &self.body
    }
}

#[derive(Debug, Clone)]
pub(crate) enum ResolvedPerturbationSpec {
    Gravity(GravityPerturbationSpec),
    Drag(DragPerturbationSpec),
    Srp(SrpPerturbationSpec),
}

impl PartialEq for ResolvedPerturbationSpec {
    fn eq(&self, other: &Self) -> bool {
        match (self, other) {
            (Self::Gravity(lhs), Self::Gravity(rhs)) => lhs == rhs,
            (Self::Drag(lhs), Self::Drag(rhs)) => lhs == rhs,
            (Self::Srp(lhs), Self::Srp(rhs)) => lhs == rhs,
            _ => false,
        }
    }
}

impl Eq for ResolvedPerturbationSpec {}

impl ResolvedPerturbationSpec {
    fn to_config(&self, spacecraft: &Spacecraft) -> PerturbationConfig {
        match self {
            Self::Gravity(spec) => match &spec.model {
                GravityModel::Zonal { j_coeffs } => PerturbationConfig::ZonalHarmonics {
                    body: spec.body.clone(),
                    body_mu: spec.body_mu,
                    body_radius: spec.body_radius,
                    j_coeffs: j_coeffs.clone(),
                    pole_unit_inertial: None,
                },
                GravityModel::SphericalHarmonics {
                    coefficients_file,
                    truncation,
                } => PerturbationConfig::resolved_spherical_harmonics(
                    spec.body.clone(),
                    spec.body_mu,
                    spec.body_radius,
                    coefficients_file.clone(),
                    *truncation,
                ),
            },
            Self::Drag(spec) => PerturbationConfig::Drag {
                body: spec.body.clone(),
                drag: DragConfig {
                    cd: spacecraft.physical().cd(),
                    area_m2: AreaM2::new(spacecraft.physical().area_m2()),
                    body_radius_km: spec.body_radius_km,
                    // Resolved scenarios always carry a rotation-kinematics
                    // provider, which is the authoritative source. Zero is
                    // only the provider-free direct-construction fallback.
                    omega: [0.0; 3],
                },
                atmosphere: spec.atmosphere.clone(),
            },
            Self::Srp(spec) => PerturbationConfig::Srp {
                occulting_body: spec.body.clone(),
                cr: spacecraft.physical().cr(),
                area_m2: AreaM2::new(spacecraft.physical().area_m2()),
                occulting_body_radius_km: spec.occulting_body_radius_km,
                sun_radius_km: spec.sun_radius_km,
                eclipse_model: spec.eclipse_model,
            },
        }
    }
}

#[derive(Debug, Clone)]
struct ResolvedBodyInfo {
    body: CelestialBody,
    soi_radius_km: Option<f64>,
}

struct ResolvedEnvironmentData {
    dynamics: ResolvedDynamicsData,
    central_body_id: Option<BodyRegistryKey>,
    central_body: Option<CelestialBody>,
    perturbations: Vec<ResolvedPerturbationSpec>,
    body_order: Vec<BodyRegistryKey>,
    resolved_bodies: HashMap<BodyRegistryKey, ResolvedBodyInfo>,
    body_providers: HashMap<BodyRegistryKey, Arc<EphemerisProvider>>,
    rotation_providers: HashMap<BodyRegistryKey, Arc<RotationProvider>>,
}

struct ResolvedProviderWorldData {
    central_body_id: Option<BodyRegistryKey>,
    central_body: Option<CelestialBody>,
    body_order: Vec<BodyRegistryKey>,
    resolved_bodies: HashMap<BodyRegistryKey, ResolvedBodyInfo>,
    body_providers: HashMap<BodyRegistryKey, Arc<EphemerisProvider>>,
    rotation_providers: HashMap<BodyRegistryKey, Arc<RotationProvider>>,
}

/// A resolved provider-only world. It deliberately has no dynamics or
/// perturbation facet, so detached consumers cannot observe invented force
/// metadata.
#[derive(Clone)]
pub(crate) struct ResolvedProviderWorld {
    inner: Arc<ResolvedProviderWorldData>,
}

impl std::fmt::Debug for ResolvedProviderWorld {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("ResolvedProviderWorld")
            .field("central_body_id", &self.inner.central_body_id)
            .field("body_order", &self.inner.body_order)
            .finish()
    }
}

#[derive(Clone)]
pub(crate) struct ResolvedEnvironment {
    inner: Arc<ResolvedEnvironmentData>,
}

impl std::fmt::Debug for ResolvedEnvironment {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("ResolvedEnvironment")
            .field("central_body_id", &self.inner.central_body_id)
            .field("body_order", &self.inner.body_order)
            .field("perturbation_count", &self.inner.perturbations.len())
            .finish()
    }
}

#[derive(Debug, Clone, Default)]
struct PerturbationRequirements {
    metadata_bodies: BTreeSet<BodyRegistryKey>,
    vector_bodies: BTreeSet<BodyRegistryKey>,
    rotation_bodies: BTreeSet<BodyRegistryKey>,
}

#[derive(Clone, Default)]
pub(crate) struct EnvironmentResolutionRequirements {
    providers: ProviderRequirements,
    gravity_coeff_resolver: Option<Arc<dyn GravityCoeffPathResolver>>,
}

impl std::fmt::Debug for EnvironmentResolutionRequirements {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("EnvironmentResolutionRequirements")
            .field("providers", &self.providers)
            .field(
                "gravity_coeff_resolver",
                &self.gravity_coeff_resolver.as_ref().map(|_| ".."),
            )
            .finish()
    }
}

impl EnvironmentResolutionRequirements {
    pub(crate) fn from_provider_requirements(providers: ProviderRequirements) -> Self {
        Self {
            providers,
            gravity_coeff_resolver: None,
        }
    }

    pub(crate) fn with_vector_body(mut self, body_id: &BodyRegistryKey) -> Self {
        self.providers = self.providers.with_vector_body(body_id);
        self
    }

    pub(crate) fn with_rotation_body(mut self, body_id: &BodyRegistryKey) -> Self {
        self.providers = self
            .providers
            .with_vector_body(body_id)
            .with_rotation_body(body_id);
        self
    }

    pub(crate) fn vector_bodies(&self) -> &BTreeSet<BodyRegistryKey> {
        self.providers.vector_bodies()
    }

    pub(crate) fn metadata_bodies(&self) -> &BTreeSet<BodyRegistryKey> {
        self.providers.metadata_bodies()
    }

    pub(crate) fn rotation_bodies(&self) -> &BTreeSet<BodyRegistryKey> {
        self.providers.rotation_bodies()
    }

    #[cfg(test)]
    pub(crate) fn with_gravity_coeff_resolver(
        mut self,
        resolver: Arc<dyn GravityCoeffPathResolver>,
    ) -> Self {
        self.gravity_coeff_resolver = Some(resolver);
        self
    }

    pub(crate) fn gravity_coeff_resolver(&self) -> Option<&Arc<dyn GravityCoeffPathResolver>> {
        self.gravity_coeff_resolver.as_ref()
    }
}

impl ResolvedEnvironment {
    #[cfg(test)]
    pub(crate) fn new(
        dynamics: ResolvedDynamicsData,
        central_body: Option<CelestialBody>,
        perturbations: Vec<ResolvedPerturbationSpec>,
        sun_provider: Option<Arc<EphemerisProvider>>,
        central_body_provider: Option<Arc<EphemerisProvider>>,
        central_body_rotation: Option<Arc<RotationProvider>>,
    ) -> Self {
        let central_body_id = central_body_id_from_body(central_body.as_ref());
        let mut body_providers = HashMap::new();
        let mut rotation_providers = HashMap::new();
        let mut body_order = Vec::new();
        let mut resolved_bodies = HashMap::new();

        if let Some(provider) = sun_provider {
            body_providers.insert(
                BodyRegistryKey::new("sun").expect("static body ids should always be valid"),
                provider,
            );
        }
        if let (Some(body_id), Some(provider)) = (&central_body_id, central_body_provider) {
            body_providers.insert(body_id.clone(), provider);
        }
        if let (Some(body_id), Some(rotation)) = (&central_body_id, central_body_rotation) {
            rotation_providers.insert(body_id.clone(), rotation);
        }
        if let (Some(body_id), Some(body)) = (&central_body_id, &central_body) {
            body_order.push(body_id.clone());
            resolved_bodies.insert(
                body_id.clone(),
                ResolvedBodyInfo {
                    body: body.clone(),
                    soi_radius_km: None,
                },
            );
        }

        Self::new_with_handles(
            dynamics,
            central_body_id,
            central_body,
            perturbations,
            body_order,
            resolved_bodies,
            body_providers,
            rotation_providers,
        )
    }

    #[cfg(test)]
    pub(crate) fn from_nbody_ephemeris_for_test(
        ephemeris: NBodyEphemerisData,
    ) -> LeibnizResult<Self> {
        ephemeris.validate_reference_frame()?;
        let central_body_id = ephemeris.central_body_id()?.clone();
        let registry = crate::environment::bodies::BodyRegistry::default_solar_system();
        let positions = Arc::<[f64]>::from(ephemeris.all_positions_flat.clone());
        let velocities = Arc::<[f64]>::from(ephemeris.all_velocities_flat.clone());
        let times = ephemeris.sample_times_rel.clone();
        let n_samples = times.len();
        let mut resolved_bodies = HashMap::with_capacity(ephemeris.body_ids.len());
        let mut body_providers = HashMap::with_capacity(ephemeris.body_ids.len());
        for (body_index, body_id) in ephemeris.body_ids.iter().enumerate() {
            let body = registry.get(body_id.as_str()).cloned().ok_or_else(|| {
                LeibnizError::validation(format!(
                    "test n-body ephemeris references unknown catalog body '{body_id}'"
                ))
            })?;
            resolved_bodies.insert(
                body_id.clone(),
                ResolvedBodyInfo {
                    body,
                    soi_radius_km: registry.soi_km(body_id.clone())?,
                },
            );
            body_providers.insert(
                body_id.clone(),
                Arc::new(EphemerisProvider::new_with_state_sample_offsets_and_policy(
                    positions.clone(),
                    velocities.clone(),
                    times.clone(),
                    body_index * n_samples * 3,
                    body_index * n_samples * 3,
                    CachePolicy::exact_time(BODY_VECTOR_CACHE_ID, CacheScope::Propagation),
                )?),
            );
        }
        let central_body = resolved_bodies
            .get(&central_body_id)
            .map(|info| info.body.clone())
            .ok_or_else(|| {
                LeibnizError::runtime("validated test n-body ephemeris lost central-body metadata")
            })?;

        Ok(Self::new_with_handles(
            ResolvedDynamicsData::NBody(ephemeris.clone()),
            Some(central_body_id),
            Some(central_body),
            Vec::new(),
            ephemeris.body_ids.clone(),
            resolved_bodies,
            body_providers,
            HashMap::new(),
        ))
    }

    #[cfg(test)]
    pub(crate) fn from_two_body_ephemerides_for_test(
        central_body_id: BodyRegistryKey,
        providers: Vec<(BodyRegistryKey, Arc<EphemerisProvider>)>,
    ) -> LeibnizResult<Self> {
        let registry = crate::environment::bodies::BodyRegistry::default_solar_system();
        let mut body_order = Vec::with_capacity(providers.len());
        let mut resolved_bodies = HashMap::with_capacity(providers.len());
        let mut body_providers = HashMap::with_capacity(providers.len());
        for (body_id, provider) in providers {
            let body = registry.get(body_id.as_str()).cloned().ok_or_else(|| {
                LeibnizError::validation(format!(
                    "test two-body ephemeris references unknown catalog body '{body_id}'"
                ))
            })?;
            if body_providers.insert(body_id.clone(), provider).is_some() {
                return Err(LeibnizError::validation(format!(
                    "test two-body ephemeris contains duplicate body '{body_id}'"
                )));
            }
            body_order.push(body_id.clone());
            resolved_bodies.insert(
                body_id.clone(),
                ResolvedBodyInfo {
                    body,
                    soi_radius_km: registry.soi_km(body_id)?,
                },
            );
        }
        let central_body = resolved_bodies
            .get(&central_body_id)
            .map(|info| info.body.clone())
            .ok_or_else(|| {
                LeibnizError::validation(format!(
                    "test two-body ephemeris is missing central body '{central_body_id}'"
                ))
            })?;

        Ok(Self::new_with_handles(
            ResolvedDynamicsData::TwoBody {
                mu: GravitationalParameterKm3S2::new(central_body.mu_km3_s2)?,
            },
            Some(central_body_id),
            Some(central_body),
            Vec::new(),
            body_order,
            resolved_bodies,
            body_providers,
            HashMap::new(),
        ))
    }

    fn new_with_handles(
        dynamics: ResolvedDynamicsData,
        central_body_id: Option<BodyRegistryKey>,
        central_body: Option<CelestialBody>,
        perturbations: Vec<ResolvedPerturbationSpec>,
        body_order: Vec<BodyRegistryKey>,
        resolved_bodies: HashMap<BodyRegistryKey, ResolvedBodyInfo>,
        body_providers: HashMap<BodyRegistryKey, Arc<EphemerisProvider>>,
        rotation_providers: HashMap<BodyRegistryKey, Arc<RotationProvider>>,
    ) -> Self {
        Self {
            inner: Arc::new(ResolvedEnvironmentData {
                dynamics,
                central_body_id,
                central_body,
                perturbations,
                body_order,
                resolved_bodies,
                body_providers,
                rotation_providers,
            }),
        }
    }

    // The following inherent accessors are thin delegations to the facet-trait
    // implementations (`DynamicsQuery`, `BodyQuery`, `ProviderQuery`,
    // `PerturbationQuery`, `EnvironmentQuery`) defined below. The trait `impl`s
    // hold the single source of truth for each accessor body; the inherent
    // methods exist only so call sites that do not import the facet traits can
    // still use the ergonomic `env.method()` syntax. Delegation is via UFCS to
    // avoid recursing into the inherent method of the same name.

    pub(crate) fn dynamics(&self) -> &ResolvedDynamicsData {
        <Self as super::DynamicsQuery>::dynamics(self)
    }

    pub(crate) fn nbody_ephemeris(&self) -> Option<&NBodyEphemerisData> {
        <Self as super::DynamicsQuery>::nbody_ephemeris(self)
    }

    pub(crate) fn body_order(&self) -> &[BodyRegistryKey] {
        <Self as super::BodyQuery>::body_order(self)
    }

    pub(crate) fn resolved_body(&self, body_id: &BodyRegistryKey) -> Option<&CelestialBody> {
        <Self as super::BodyQuery>::resolved_body(self, body_id)
    }

    pub(crate) fn resolved_perturbation_specs(&self) -> &[ResolvedPerturbationSpec] {
        &self.inner.perturbations
    }

    pub(crate) fn body_provider(&self, body: &BodyRegistryKey) -> Option<&Arc<EphemerisProvider>> {
        <Self as super::ProviderQuery>::body_provider(self, body)
    }

    pub(crate) fn rotation_provider(
        &self,
        body: &BodyRegistryKey,
    ) -> Option<&Arc<RotationProvider>> {
        <Self as super::ProviderQuery>::rotation_provider(self, body)
    }

    fn rebuild_centered_nbody(&self, center: &BodyRegistryKey) -> LeibnizResult<Self> {
        let source = self.nbody_ephemeris().ok_or_else(|| {
            LeibnizError::validation(
                "only a prepared n-body environment can be recentered for planning",
            )
        })?;
        let centered = source.centered_on(center)?;
        let central_body = self
            .inner
            .resolved_bodies
            .get(center)
            .map(|info| info.body.clone())
            .ok_or_else(|| {
                LeibnizError::validation(format!(
                    "n-body environment cannot center on unresolved body '{center}'"
                ))
            })?;

        let positions = Arc::<[f64]>::from(centered.all_positions_flat.clone());
        let velocities = Arc::<[f64]>::from(centered.all_velocities_flat.clone());
        let times = centered.sample_times_rel.clone();
        let n_samples = times.len();
        let mut body_providers = HashMap::with_capacity(centered.body_ids.len());
        for (body_index, body_id) in centered.body_ids.iter().enumerate() {
            body_providers.insert(
                body_id.clone(),
                Arc::new(EphemerisProvider::new_with_state_sample_offsets_and_policy(
                    positions.clone(),
                    velocities.clone(),
                    times.clone(),
                    body_index * n_samples * 3,
                    body_index * n_samples * 3,
                    CachePolicy::exact_time(
                        vector_cache_id(body_id, Some(center)),
                        CacheScope::Propagation,
                    ),
                )?),
            );
        }

        Ok(Self::new_with_handles(
            ResolvedDynamicsData::NBody(centered.clone()),
            Some(center.clone()),
            Some(central_body),
            self.inner.perturbations.clone(),
            centered.body_ids.clone(),
            self.inner.resolved_bodies.clone(),
            body_providers,
            self.inner.rotation_providers.clone(),
        ))
    }

    fn rebuild_centered_two_body(&self, center: &BodyRegistryKey) -> LeibnizResult<Self> {
        if !matches!(&self.inner.dynamics, ResolvedDynamicsData::TwoBody { .. }) {
            return Err(LeibnizError::validation(
                "only a prepared two-body environment can use two-body recentering",
            ));
        }
        let central_body = self
            .inner
            .resolved_bodies
            .get(center)
            .map(|info| info.body.clone())
            .ok_or_else(|| {
                LeibnizError::validation(format!(
                    "two-body environment cannot center on unresolved body '{center}'"
                ))
            })?;
        let center_provider = self.inner.body_providers.get(center).ok_or_else(|| {
            LeibnizError::validation(format!(
                "two-body environment cannot center on body '{center}' without a prepared ephemeris provider"
            ))
        })?;
        let center_times = center_provider.sample_times();
        let center_start = center_times[0];
        let center_end = center_times[center_times.len() - 1];

        let mut body_providers = HashMap::with_capacity(self.inner.body_providers.len());
        for (body_id, provider) in &self.inner.body_providers {
            let times = provider.sample_times();
            if times[0] < center_start || times[times.len() - 1] > center_end {
                return Err(LeibnizError::validation(format!(
                    "two-body environment cannot center provider '{body_id}' outside target '{center}' ephemeris coverage"
                )));
            }
            let mut positions = Vec::with_capacity(times.len() * 3);
            let mut velocities = Vec::with_capacity(times.len() * 3);
            for time in times {
                let state = provider.try_state_at(*time)?;
                let center_state = center_provider.try_state_at(*time)?;
                for axis in 0..3 {
                    positions.push(state[axis] - center_state[axis]);
                    velocities.push(state[axis + 3] - center_state[axis + 3]);
                }
            }
            body_providers.insert(
                body_id.clone(),
                Arc::new(EphemerisProvider::new_with_state_samples_and_policy(
                    Arc::from(positions),
                    Arc::from(velocities),
                    Arc::from(times),
                    CachePolicy::exact_time(
                        vector_cache_id(body_id, Some(center)),
                        CacheScope::Propagation,
                    ),
                )?),
            );
        }

        Ok(Self::new_with_handles(
            ResolvedDynamicsData::TwoBody {
                mu: GravitationalParameterKm3S2::new(central_body.mu_km3_s2)?,
            },
            Some(center.clone()),
            Some(central_body),
            self.inner.perturbations.clone(),
            self.inner.body_order.clone(),
            self.inner.resolved_bodies.clone(),
            body_providers,
            self.inner.rotation_providers.clone(),
        ))
    }
}

// ---------------------------------------------------------------------------
// Facet trait implementations for ResolvedEnvironment
// ---------------------------------------------------------------------------

impl super::DynamicsQuery for ResolvedEnvironment {
    fn dynamics(&self) -> &ResolvedDynamicsData {
        &self.inner.dynamics
    }

    fn nbody_ephemeris(&self) -> Option<&NBodyEphemerisData> {
        match &self.inner.dynamics {
            ResolvedDynamicsData::NBody(data) => Some(data),
            _ => None,
        }
    }
}

impl super::BodyQuery for ResolvedEnvironment {
    fn central_body(&self) -> Option<&CelestialBody> {
        self.inner.central_body.as_ref()
    }

    fn central_body_id(&self) -> Option<&BodyRegistryKey> {
        self.inner.central_body_id.as_ref()
    }

    fn body_order(&self) -> &[BodyRegistryKey] {
        &self.inner.body_order
    }

    fn resolved_body(&self, id: &BodyRegistryKey) -> Option<&CelestialBody> {
        self.inner.resolved_bodies.get(id).map(|info| &info.body)
    }

    fn soi_radius_km(&self, id: &BodyRegistryKey) -> Option<f64> {
        self.inner
            .resolved_bodies
            .get(id)
            .and_then(|info| info.soi_radius_km)
    }
}

impl super::ProviderQuery for ResolvedEnvironment {
    fn body_provider(&self, id: &BodyRegistryKey) -> Option<&Arc<EphemerisProvider>> {
        self.inner.body_providers.get(id)
    }

    fn rotation_provider(&self, id: &BodyRegistryKey) -> Option<&Arc<RotationProvider>> {
        self.inner.rotation_providers.get(id)
    }

    fn sun_provider(&self) -> Option<&Arc<EphemerisProvider>> {
        self.inner
            .body_providers
            .get(&BodyRegistryKey::from_static("sun"))
    }

    fn central_body_provider(&self) -> Option<&Arc<EphemerisProvider>> {
        self.inner
            .central_body_id
            .as_ref()
            .and_then(|body_id| self.inner.body_providers.get(body_id))
    }
}

impl super::BodyQuery for ResolvedProviderWorld {
    fn central_body(&self) -> Option<&CelestialBody> {
        self.inner.central_body.as_ref()
    }

    fn central_body_id(&self) -> Option<&BodyRegistryKey> {
        self.inner.central_body_id.as_ref()
    }

    fn body_order(&self) -> &[BodyRegistryKey] {
        &self.inner.body_order
    }

    fn resolved_body(&self, id: &BodyRegistryKey) -> Option<&CelestialBody> {
        self.inner.resolved_bodies.get(id).map(|info| &info.body)
    }

    fn soi_radius_km(&self, id: &BodyRegistryKey) -> Option<f64> {
        self.inner
            .resolved_bodies
            .get(id)
            .and_then(|info| info.soi_radius_km)
    }
}

impl super::ProviderQuery for ResolvedProviderWorld {
    fn body_provider(&self, id: &BodyRegistryKey) -> Option<&Arc<EphemerisProvider>> {
        self.inner.body_providers.get(id)
    }

    fn rotation_provider(&self, id: &BodyRegistryKey) -> Option<&Arc<RotationProvider>> {
        self.inner.rotation_providers.get(id)
    }

    fn sun_provider(&self) -> Option<&Arc<EphemerisProvider>> {
        self.inner
            .body_providers
            .get(&BodyRegistryKey::from_static("sun"))
    }

    fn central_body_provider(&self) -> Option<&Arc<EphemerisProvider>> {
        self.inner
            .central_body_id
            .as_ref()
            .and_then(|body_id| self.inner.body_providers.get(body_id))
    }
}

impl super::PerturbationQuery for ResolvedEnvironment {
    fn perturbation_configs(
        &self,
        spacecraft: &crate::mission::spacecraft::Spacecraft,
    ) -> Vec<PerturbationConfig> {
        self.inner
            .perturbations
            .iter()
            .map(|perturbation| perturbation.to_config(spacecraft))
            .collect()
    }
}

impl super::EnvironmentQuery for ResolvedEnvironment {
    fn centered_on(
        &self,
        center: &BodyRegistryKey,
    ) -> LeibnizResult<Arc<dyn super::EnvironmentQuery>> {
        let centered = match &self.inner.dynamics {
            ResolvedDynamicsData::TwoBody { .. } => self.rebuild_centered_two_body(center)?,
            ResolvedDynamicsData::NBody(_) => self.rebuild_centered_nbody(center)?,
            ResolvedDynamicsData::Cr3bp { .. } | ResolvedDynamicsData::Hamiltonian { .. } => {
                return Err(LeibnizError::validation(
                    "prepared dynamics family cannot be recentered on a target body",
                ));
            }
        };
        Ok(Arc::new(centered))
    }
}

impl ResolvedDynamicsData {
    pub(crate) fn to_model_spec(&self) -> LeibnizResult<ModelSpec> {
        match self {
            Self::TwoBody { mu } => Ok(ModelSpec::TwoBody { mu: *mu }),
            Self::Cr3bp {
                mass_ratio,
                scaling,
            } => Ok(ModelSpec::Cr3bp {
                mu: *mass_ratio,
                scaling: *scaling,
            }),
            Self::NBody(data) => build_n_body_model_spec(
                data.central_mu,
                data.third_body_mus.clone(),
                data.third_body_positions_flat.clone(),
                data.third_body_velocities_flat.clone(),
                data.sample_times_rel.clone(),
            ),
            Self::Hamiltonian { jac_h, clmo } => {
                crate::dynamics::dynamics::request::build_hamiltonian_model_spec(jac_h, clmo)
            }
        }
    }
}

/// Resolve a provider-only world without constructing scenario dynamics,
/// perturbations, or a force model.
pub(crate) fn resolve_provider_world(
    spec: &ProviderWorldSpec,
    ctx: &Context<'_>,
) -> LeibnizResult<ResolvedProviderWorld> {
    super::validation::validate_provider_world_work(spec)?;

    let central_body = spec
        .central_body_id()
        .map(|body_id| resolve_body(body_id, ctx))
        .transpose()?;
    let resolved_bodies = resolve_provider_world_bodies(spec, ctx)?;
    let body_providers = resolve_spice_body_handles(
        &resolved_bodies,
        spec.requirements().vector_bodies(),
        central_body.as_ref(),
        spec.epoch_et(),
        spec.sample_grid(),
        spec.central_body_id(),
        spec.inertial_axes(),
        ctx,
    )?;
    let rotation_providers = resolve_rotation_handles(
        &resolved_bodies,
        spec.requirements().rotation_bodies(),
        spec.epoch_et(),
        spec.sample_grid(),
        spec.central_body_id(),
        spec.inertial_axes(),
        ctx,
    )?;
    let body_order = spec
        .ordered_body_catalog()
        .iter()
        .filter(|body_id| body_providers.contains_key(*body_id))
        .cloned()
        .collect();

    let environment = ResolvedProviderWorld {
        inner: Arc::new(ResolvedProviderWorldData {
            central_body_id: spec.central_body_id().cloned(),
            central_body,
            body_order,
            resolved_bodies,
            body_providers,
            rotation_providers,
        }),
    };
    super::validation::validate_complete_provider_world(spec, &environment)?;
    Ok(environment)
}

pub(crate) fn resolve_environment(
    scenario: &ScenarioSpec,
    t_eval: &[f64],
    ctx: &Context<'_>,
) -> LeibnizResult<ResolvedEnvironment> {
    resolve_environment_with_requirements(
        scenario,
        t_eval,
        ctx,
        &EnvironmentResolutionRequirements::default(),
    )
}

pub(crate) fn resolve_environment_with_requirements(
    scenario: &ScenarioSpec,
    t_eval: &[f64],
    ctx: &Context<'_>,
    requirements: &EnvironmentResolutionRequirements,
) -> LeibnizResult<ResolvedEnvironment> {
    let perturbation_requirements = PerturbationRequirements::from_scenario(scenario, requirements);
    validate_environment_body_sample_work_for_requirements(
        scenario,
        t_eval,
        &perturbation_requirements,
    )?;
    let central_body = resolve_central_body(scenario, ctx)?;
    let central_body_id = scenario.central_body().cloned();
    validate_resolution_epoch(scenario, &perturbation_requirements)?;
    let resolved_bodies = resolve_required_bodies(scenario, &perturbation_requirements, ctx)?;
    let dynamics = resolve_dynamics_data(scenario, t_eval, ctx)?;
    let scenario_axes = (perturbation_requirements.needs_vectors()
        || perturbation_requirements.needs_rotations())
    .then(|| scenario_inertial_axes(scenario))
    .transpose()?;
    let required_scenario_axes = || {
        scenario_axes.ok_or_else(|| {
            LeibnizError::runtime(
                "internal environment resolution lost required scenario inertial axes",
            )
        })
    };
    let perturbations = resolve_perturbations(
        scenario.perturbations(),
        ctx,
        requirements.gravity_coeff_resolver(),
    )?;

    let body_providers = match (&dynamics, perturbation_requirements.needs_vectors()) {
        (ResolvedDynamicsData::NBody(data), true) => {
            let mut providers = resolve_nbody_body_handles(
                data,
                &perturbation_requirements,
                central_body_id.as_ref(),
                t_eval,
            )?;
            let external_bodies = resolved_bodies
                .iter()
                .filter(|(body_id, _)| {
                    perturbation_requirements.vector_bodies.contains(*body_id)
                        && !data.body_ids.contains(*body_id)
                })
                .map(|(body_id, body)| (body_id.clone(), body.clone()))
                .collect::<HashMap<_, _>>();
            let external_body_ids = perturbation_requirements
                .vector_bodies
                .iter()
                .filter(|body_id| !data.body_ids.contains(*body_id))
                .cloned()
                .collect::<BTreeSet<_>>();
            providers.extend(resolve_spice_body_handles(
                &external_bodies,
                &external_body_ids,
                central_body.as_ref(),
                scenario.epoch_et(),
                t_eval,
                central_body_id.as_ref(),
                required_scenario_axes()?,
                ctx,
            )?);
            providers
        }
        (_, true) => resolve_spice_body_handles(
            &resolved_bodies,
            &perturbation_requirements.vector_bodies,
            central_body.as_ref(),
            scenario.epoch_et(),
            t_eval,
            central_body_id.as_ref(),
            required_scenario_axes()?,
            ctx,
        )?,
        _ => HashMap::new(),
    };
    let body_order = scenario
        .body_ids()
        .iter()
        .filter(|body_id| body_providers.contains_key(*body_id))
        .cloned()
        .collect::<Vec<_>>();

    let rotation_providers = if perturbation_requirements.needs_rotations() {
        resolve_rotation_handles(
            &resolved_bodies,
            &perturbation_requirements.rotation_bodies,
            scenario.epoch_et(),
            t_eval,
            central_body_id.as_ref(),
            required_scenario_axes()?,
            ctx,
        )?
    } else {
        HashMap::new()
    };

    let environment = ResolvedEnvironment::new_with_handles(
        dynamics,
        central_body_id,
        central_body,
        perturbations,
        body_order,
        resolved_bodies,
        body_providers,
        rotation_providers,
    );
    super::validation::validate_complete_for_scenario(scenario, &environment, requirements)?;
    Ok(environment)
}

/// Validate and return the body-provider sampling work implied by a scenario.
///
/// This path is allocation-free apart from the bounded identity sets needed to
/// deduplicate provider requirements, and performs no registry or SPICE calls.
pub(crate) fn validate_environment_body_sample_work(
    scenario: &ScenarioSpec,
    t_eval: &[f64],
    requirements: &EnvironmentResolutionRequirements,
) -> LeibnizResult<usize> {
    let requirements = PerturbationRequirements::from_scenario(scenario, requirements);
    validate_environment_body_sample_work_for_requirements(scenario, t_eval, &requirements)
}

fn validate_environment_body_sample_work_for_requirements(
    scenario: &ScenarioSpec,
    t_eval: &[f64],
    requirements: &PerturbationRequirements,
) -> LeibnizResult<usize> {
    let t0 = t_eval.first().copied().unwrap_or(0.0);
    let tf = t_eval.last().copied().unwrap_or(t0);
    let nbody_samples = if matches!(scenario.dynamics(), DynamicsSpec::NBody) {
        nbody_sample_count(
            t0,
            tf,
            N_BODY_MIN_SAMPLES,
            N_BODY_MAX_SAMPLES,
            N_BODY_SAMPLES_PER_DAY,
        )
    } else {
        0
    };
    let spice_vector_bodies = if matches!(scenario.dynamics(), DynamicsSpec::NBody) {
        requirements
            .vector_bodies
            .iter()
            .filter(|body_id| !scenario.body_ids().contains(body_id))
            .count()
    } else {
        requirements.vector_bodies.len()
    };
    let rotation_samples = if requirements.rotation_bodies.is_empty() {
        0
    } else {
        rotation_sample_count(t0, tf)?
    };

    ScenarioWorkBudget.validate_body_sample_work([
        (scenario.body_ids().len(), nbody_samples, 1),
        (spice_vector_bodies, SPICE_PROVIDER_SAMPLES, 1),
        (requirements.rotation_bodies.len(), rotation_samples, 1),
    ])
}

fn validate_resolution_epoch(
    scenario: &ScenarioSpec,
    requirements: &PerturbationRequirements,
) -> LeibnizResult<()> {
    let needs_epoch = match scenario.dynamics() {
        DynamicsSpec::TwoBody => requirements.needs_vectors() || requirements.needs_rotations(),
        DynamicsSpec::NBody => {
            requirements.needs_rotations()
                || requirements
                    .vector_bodies
                    .iter()
                    .any(|body_id| !scenario.body_ids().contains(body_id))
        }
        DynamicsSpec::Cr3bp { .. } => requirements.needs_rotations(),
        DynamicsSpec::Hamiltonian { .. } => requirements.needs_rotations(),
    };

    if needs_epoch && scenario.epoch_et().is_none() {
        return Err(LeibnizError::validation(
            "scenario epoch_et is required to resolve prepared environment handles",
        ));
    }

    Ok(())
}

fn resolve_dynamics_data(
    scenario: &ScenarioSpec,
    t_eval: &[f64],
    ctx: &Context<'_>,
) -> LeibnizResult<ResolvedDynamicsData> {
    match scenario.dynamics() {
        DynamicsSpec::TwoBody => {
            let central_body = scenario
                .central_body()
                .ok_or_else(|| LeibnizError::validation("scenario central_body is required"))?;
            let body = resolve_body(central_body, ctx)?;
            Ok(ResolvedDynamicsData::TwoBody {
                mu: GravitationalParameterKm3S2::new(body.mu_km3_s2)?,
            })
        }
        DynamicsSpec::Cr3bp { system } => Ok(ResolvedDynamicsData::Cr3bp {
            mass_ratio: system.mu,
            scaling: Some(Cr3bpScaling {
                l_star: system.distance_scale_km,
                t_star: system.time_scale_s(),
            }),
        }),
        DynamicsSpec::Hamiltonian { jac_h, clmo } => Ok(ResolvedDynamicsData::Hamiltonian {
            jac_h: jac_h.clone(),
            clmo: clmo.clone(),
        }),
        DynamicsSpec::NBody => {
            let body_names = scenario.body_ids();
            let central_body = scenario.central_body().ok_or_else(|| {
                LeibnizError::validation("n-body scenario requires a central_body")
            })?;
            let epoch_et = scenario
                .epoch_et()
                .ok_or_else(|| LeibnizError::validation("n-body scenario requires an epoch_et"))?;
            let t0 = t_eval.first().copied().unwrap_or(0.0);
            let tf = t_eval.last().copied().unwrap_or(t0);
            let ephemeris = build_nbody_ephemeris_from_registry(
                &body_names,
                central_body,
                epoch_et,
                t0,
                tf,
                N_BODY_MIN_SAMPLES,
                N_BODY_MAX_SAMPLES,
                N_BODY_SAMPLES_PER_DAY,
                scenario_inertial_axes(scenario)?,
                ctx,
            )?;
            Ok(ResolvedDynamicsData::NBody(ephemeris))
        }
    }
}

fn resolve_central_body(
    scenario: &ScenarioSpec,
    ctx: &Context<'_>,
) -> LeibnizResult<Option<CelestialBody>> {
    let Some(body_id) = scenario.central_body() else {
        return Ok(None);
    };
    let body = ctx.bodies().get(body_id.as_str()).ok_or_else(|| {
        LeibnizError::validation(format!("unknown central body '{}'", body_id.as_str()))
    })?;
    Ok(Some(body.clone()))
}

#[cfg(test)]
fn central_body_id_from_body(body: Option<&CelestialBody>) -> Option<BodyRegistryKey> {
    body.map(|body| {
        BodyRegistryKey::new(body.key.clone()).expect("registry body ids should be valid")
    })
}

fn resolve_required_bodies(
    scenario: &ScenarioSpec,
    requirements: &PerturbationRequirements,
    ctx: &Context<'_>,
) -> LeibnizResult<HashMap<BodyRegistryKey, ResolvedBodyInfo>> {
    let mut bodies = HashMap::new();

    for body_id in scenario.body_ids() {
        if bodies.contains_key(body_id) {
            continue;
        }
        bodies.insert(
            body_id.clone(),
            ResolvedBodyInfo {
                body: resolve_body(body_id, ctx)?,
                soi_radius_km: ctx.bodies().soi_km(body_id)?,
            },
        );
    }

    for body_id in requirements
        .metadata_bodies
        .iter()
        .chain(requirements.vector_bodies.iter())
        .chain(requirements.rotation_bodies.iter())
    {
        if bodies.contains_key(body_id) {
            continue;
        }
        bodies.insert(
            body_id.clone(),
            ResolvedBodyInfo {
                body: resolve_body(body_id, ctx)?,
                soi_radius_km: ctx.bodies().soi_km(body_id)?,
            },
        );
    }

    Ok(bodies)
}

fn resolve_provider_world_bodies(
    spec: &ProviderWorldSpec,
    ctx: &Context<'_>,
) -> LeibnizResult<HashMap<BodyRegistryKey, ResolvedBodyInfo>> {
    let mut body_ids = spec.requirements().metadata_bodies().clone();
    if let Some(central_body_id) = spec.central_body_id() {
        body_ids.insert(central_body_id.clone());
    }

    body_ids
        .into_iter()
        .map(|body_id| {
            let body = resolve_body(&body_id, ctx)?;
            let soi_radius_km = ctx.bodies().soi_km(&body_id)?;
            Ok((
                body_id,
                ResolvedBodyInfo {
                    body,
                    soi_radius_km,
                },
            ))
        })
        .collect()
}

fn resolve_perturbations(
    specs: &[PerturbationSpec],
    ctx: &Context<'_>,
    gravity_coeff_resolver: Option<&Arc<dyn GravityCoeffPathResolver>>,
) -> LeibnizResult<Vec<ResolvedPerturbationSpec>> {
    specs
        .iter()
        .map(|spec| resolve_perturbation(spec, ctx, gravity_coeff_resolver))
        .collect()
}

fn resolve_perturbation(
    spec: &PerturbationSpec,
    ctx: &Context<'_>,
    gravity_coeff_resolver: Option<&Arc<dyn GravityCoeffPathResolver>>,
) -> LeibnizResult<ResolvedPerturbationSpec> {
    match spec {
        PerturbationSpec::ZonalGravity(decl) => {
            let body = resolve_body(&decl.body, ctx)?;
            let j_coeffs = zonal_coefficients(&body, decl.degree)?;
            Ok(ResolvedPerturbationSpec::Gravity(GravityPerturbationSpec {
                body: decl.body.clone(),
                body_mu: GravitationalParameterKm3S2::new(body.mu_km3_s2)?,
                body_radius: crate::runtime::units::BodyRadiusKm::new(body.radius_km),
                model: GravityModel::Zonal { j_coeffs },
            }))
        }
        PerturbationSpec::SphericalHarmonics(decl) => {
            let body = resolve_body(&decl.body, ctx)?;
            let body_mu = GravitationalParameterKm3S2::new(body.mu_km3_s2)?;
            let body_radius = crate::runtime::units::BodyRadiusKm::new(body.radius_km);
            let coeff_path =
                resolve_default_gravity_coeff_path(decl.body.as_str(), gravity_coeff_resolver)?;

            Ok(ResolvedPerturbationSpec::Gravity(GravityPerturbationSpec {
                body: decl.body.clone(),
                body_mu,
                body_radius,
                model: GravityModel::SphericalHarmonics {
                    coefficients_file: coeff_path,
                    truncation: decl.truncation(),
                },
            }))
        }
        PerturbationSpec::Drag(decl) => {
            let body = resolve_body(&decl.body, ctx)?;
            let body_radius_km = crate::runtime::units::BodyRadiusKm::new(body.radius_km);
            Ok(ResolvedPerturbationSpec::Drag(DragPerturbationSpec {
                body: decl.body.clone(),
                body_radius_km,
                atmosphere: resolve_drag_atmosphere_config(&body, decl.atmosphere_model)?,
            }))
        }
        PerturbationSpec::Srp(decl) => {
            let body = resolve_body(&decl.body, ctx)?;
            let sun = resolve_body(&BodyRegistryKey::from_static("sun"), ctx)?;
            let occulting_body_radius_km = crate::runtime::units::BodyRadiusKm::new(body.radius_km);
            let sun_radius_km = crate::runtime::units::BodyRadiusKm::new(sun.radius_km);
            Ok(ResolvedPerturbationSpec::Srp(SrpPerturbationSpec {
                body: decl.body.clone(),
                occulting_body_radius_km,
                sun_radius_km,
                eclipse_model: decl.eclipse_model,
            }))
        }
    }
}

fn resolve_drag_atmosphere_config(
    body: &CelestialBody,
    atmosphere_model: AtmosphereModelId,
) -> LeibnizResult<AtmosphereConfig> {
    let registry_atmosphere = body.physical.atmosphere.ok_or_else(|| {
        LeibnizError::validation(format!(
            "drag perturbation body '{}' does not expose registered atmosphere metadata",
            body.key
        ))
    })?;
    let fallback = crate::environment::atmosphere::ExponentialAtmosphereConfig {
        rho0: registry_atmosphere.rho0,
        h0: registry_atmosphere.h0_km,
        scale_height: registry_atmosphere.scale_h_km,
    };

    match atmosphere_model {
        AtmosphereModelId::Exponential => Ok(AtmosphereConfig::Exponential(fallback)),
        AtmosphereModelId::Nrlmsis21 => AtmosphereConfig::nrlmsis21_from_inputs(
            150.0,
            150.0,
            4.0,
            None,
            1.0,
            0.0,
            None,
            None,
            None,
            None,
            crate::environment::atmosphere::AtmosphereFallbackPolicy::Forbidden,
        ),
    }
}

/// SPICE name of the inertial frame that body-vector and body-rotation
/// providers must be sampled in: the scenario frame itself.
///
/// Propagated states ride in the scenario frame (`J2000` for mission
/// scenarios per the kernel state contract; `ECLIPJ2000` for heliocentric
/// transfer scenarios), so third-body ephemerides, SRP sun vectors, and
/// inertial-to-body-fixed rotations must be expressed in that same frame or
/// every perturbation is tilted by the inter-frame rotation (23.44 deg
/// between J2000 and ECLIPJ2000).
fn scenario_inertial_axes(scenario: &ScenarioSpec) -> LeibnizResult<InertialAxes> {
    match FrameAxes::from_spice_name(scenario.frame()) {
        Ok(FrameAxes::Inertial(axes)) => Ok(axes),
        _ => Err(LeibnizError::validation(format!(
            "scenario frame '{}' is not a recognised inertial frame; body ephemeris and \
             rotation providers require an inertial scenario frame (e.g. J2000)",
            scenario.frame()
        ))),
    }
}

fn resolve_body(body_id: &BodyRegistryKey, ctx: &Context<'_>) -> LeibnizResult<CelestialBody> {
    ctx.bodies()
        .get_by_key(body_id)
        .cloned()
        .ok_or_else(|| LeibnizError::validation(format!("unknown body '{body_id}'")))
}

fn zonal_coefficients(body: &CelestialBody, degree: usize) -> LeibnizResult<Vec<f64>> {
    if !(2..=4).contains(&degree) {
        return Err(LeibnizError::validation(format!(
            "degree {degree} exceeds available registry data (max 4 for J2/J3/J4)"
        )));
    }
    let all_j = [body.physical.j2, body.physical.j3, body.physical.j4];
    Ok(all_j[..degree - 1].to_vec())
}

fn resolve_default_gravity_coeff_path(
    body_name: &str,
    resolver: Option<&Arc<dyn GravityCoeffPathResolver>>,
) -> LeibnizResult<String> {
    match resolver {
        Some(custom) => custom.resolve(body_name),
        None => EnvVarGravityCoeffPathResolver.resolve(body_name),
    }
}

fn resolve_spice_body_handles(
    required_bodies: &HashMap<BodyRegistryKey, ResolvedBodyInfo>,
    required_body_ids: &BTreeSet<BodyRegistryKey>,
    central_body: Option<&CelestialBody>,
    epoch_et: Option<f64>,
    t_eval: &[f64],
    central_body_id: Option<&BodyRegistryKey>,
    scenario_axes: InertialAxes,
    ctx: &Context<'_>,
) -> LeibnizResult<HashMap<BodyRegistryKey, Arc<EphemerisProvider>>> {
    let mut providers = HashMap::new();
    if required_body_ids.is_empty() || t_eval.is_empty() {
        return Ok(providers);
    }
    let Some(central_body) = central_body else {
        return Ok(providers);
    };
    let sample_times_rel = sample_times(t_eval[0], *t_eval.last().expect("t_eval is not empty"));
    let times = Arc::<[f64]>::from(sample_times_rel);

    for body_id in required_body_ids {
        let body = required_bodies.get(body_id).ok_or_else(|| {
            LeibnizError::validation(format!(
                "provider requirement body '{}' is missing resolved metadata",
                body_id.as_str()
            ))
        })?;
        let (positions, velocities) = if body.body.key == central_body.key {
            let zeros = Arc::<[f64]>::from(vec![0.0; times.len() * 3]);
            (zeros.clone(), zeros)
        } else {
            let epoch_et = epoch_et.ok_or_else(|| {
                LeibnizError::validation(format!(
                    "provider world epoch_et is required for non-central vector body '{}'",
                    body_id.as_str()
                ))
            })?;
            let sample_times_abs: Vec<f64> = times.iter().map(|&time| epoch_et + time).collect();
            // Sample in the scenario frame so provider vectors are
            // frame-consistent with the propagated state.
            let states = body.body.states_at(
                &sample_times_abs,
                central_body,
                scenario_axes.spice_name(),
                ctx,
            )?;
            let mut positions = Vec::with_capacity(states.len() * 3);
            let mut velocities = Vec::with_capacity(states.len() * 3);
            for state in &states {
                positions.extend_from_slice(&state[..3]);
                velocities.extend_from_slice(&state[3..]);
            }
            (
                Arc::<[f64]>::from(positions),
                Arc::<[f64]>::from(velocities),
            )
        };

        providers.insert(
            body_id.clone(),
            Arc::new(EphemerisProvider::new_with_state_samples_and_policy(
                positions,
                velocities,
                times.clone(),
                CachePolicy::exact_time(
                    vector_cache_id(body_id, central_body_id),
                    CacheScope::Propagation,
                ),
            )?),
        );
    }

    Ok(providers)
}

fn resolve_nbody_body_handles(
    data: &NBodyEphemerisData,
    requirements: &PerturbationRequirements,
    central_body_id: Option<&BodyRegistryKey>,
    t_eval: &[f64],
) -> LeibnizResult<HashMap<BodyRegistryKey, Arc<EphemerisProvider>>> {
    let mut providers = HashMap::new();
    if !requirements.needs_vectors() || t_eval.is_empty() {
        return Ok(providers);
    }

    let positions = Arc::<[f64]>::from(data.all_positions_flat.clone());
    let velocities = Arc::<[f64]>::from(data.all_velocities_flat.clone());
    let times = data.sample_times_rel.clone();
    let n_samples = data.sample_times_rel.len();

    for body_id in &requirements.vector_bodies {
        let Some(body_index) = data
            .body_ids
            .iter()
            .position(|candidate| candidate == body_id)
        else {
            // Named provider requirements outside the N-body force-model
            // catalog are sampled from SPICE by the caller and deliberately
            // remain absent from the N-body acceleration model.
            continue;
        };

        providers.insert(
            body_id.clone(),
            Arc::new(EphemerisProvider::new_with_state_sample_offsets_and_policy(
                positions.clone(),
                velocities.clone(),
                times.clone(),
                body_index * n_samples * 3,
                body_index * n_samples * 3,
                CachePolicy::exact_time(
                    vector_cache_id(body_id, central_body_id),
                    CacheScope::Propagation,
                ),
            )?),
        );
    }

    Ok(providers)
}

fn resolve_rotation_handles(
    required_bodies: &HashMap<BodyRegistryKey, ResolvedBodyInfo>,
    required_body_ids: &BTreeSet<BodyRegistryKey>,
    epoch_et: Option<f64>,
    t_eval: &[f64],
    central_body_id: Option<&BodyRegistryKey>,
    scenario_axes: InertialAxes,
    ctx: &Context<'_>,
) -> LeibnizResult<HashMap<BodyRegistryKey, Arc<RotationProvider>>> {
    let mut providers = HashMap::new();
    if required_body_ids.is_empty() || t_eval.is_empty() {
        return Ok(providers);
    }
    if !ctx
        .capabilities()
        .contains(SpiceCapability::FrameTransforms)
    {
        return Err(LeibnizError::validation(
            "resolved body rotation requires SPICE frame-transform capability",
        ));
    }
    let epoch_et = epoch_et.ok_or_else(|| {
        LeibnizError::validation("resolved body rotation requires scenario epoch_et")
    })?;

    let sample_times_rel =
        rotation_sample_times(t_eval[0], *t_eval.last().expect("t_eval is not empty"))?;
    let sample_times_abs: Vec<f64> = sample_times_rel.iter().map(|&t| epoch_et + t).collect();
    let times = Arc::<[f64]>::from(sample_times_rel);

    for body_id in required_body_ids {
        let body = required_bodies.get(body_id).ok_or_else(|| {
            LeibnizError::validation(format!(
                "rotation requirement body '{}' is missing resolved metadata",
                body_id.as_str()
            ))
        })?;
        let fixed_frame = ctx
            .spice()
            .validate_body_fixed_frame(body.body.key.as_str())
            .map_err(|error| {
                LeibnizError::validation(format!(
                    "body '{}' has no available body-fixed frame: {error}",
                    body.body.key
                ))
            })?;
        // State transforms map the scenario's inertial frame to the
        // body-fixed frame. Their rotation and rate blocks are one SPICE
        // kinematic authority for gravity orientation, body-fixed atmosphere
        // coordinates, and atmospheric co-rotation.
        let transforms = ctx
            .spice()
            .sxform_batch(scenario_axes.spice_name(), &fixed_frame, &sample_times_abs)
            .map_err(|error| {
                LeibnizError::validation(format!(
                    "scenario-to-body-fixed state transform from '{}' to '{}' for body '{}' \
                     is unavailable: {error}",
                    scenario_axes.spice_name(),
                    fixed_frame,
                    body.body.key
                ))
            })?;
        let (flat_rotations, flat_angular_velocities) =
            rotation_kinematics_from_state_transforms(&transforms, &times, body_id)?;

        providers.insert(
            body_id.clone(),
            Arc::new(
                RotationProvider::new_sampled_kinematics_with_policy(
                    Arc::<[f64]>::from(flat_rotations),
                    Arc::<[f64]>::from(flat_angular_velocities),
                    times.clone(),
                    CachePolicy::exact_time(
                        rotation_cache_id(body_id, central_body_id),
                        CacheScope::Propagation,
                    ),
                )
                .map_err(|error| {
                    LeibnizError::validation(format!(
                        "scenario-to-body-fixed transform from '{}' to '{}' for body '{}' \
                         is incompatible with a proper SO(3) rotation series: {error}",
                        scenario_axes.spice_name(),
                        fixed_frame,
                        body.body.key
                    ))
                })?,
            ),
        );
    }

    Ok(providers)
}

fn rotation_kinematics_from_state_transforms(
    transforms: &[[[f64; 6]; 6]],
    times: &[f64],
    body_id: &BodyRegistryKey,
) -> LeibnizResult<(Vec<f64>, Vec<f64>)> {
    if transforms.len() != times.len() {
        return Err(LeibnizError::validation(format!(
            "SPICE state-transform count {} for body '{}' does not match rotation sample count {}",
            transforms.len(),
            body_id.as_str(),
            times.len(),
        )));
    }

    let mut rotations = Vec::with_capacity(transforms.len() * 9);
    let mut angular_velocities = Vec::with_capacity(transforms.len() * 3);
    for (sample_index, transform) in transforms.iter().enumerate() {
        if transform
            .iter()
            .flat_map(|row| row.iter())
            .any(|value| !value.is_finite())
        {
            return Err(LeibnizError::validation(format!(
                "SPICE state transform for body '{}' contains a non-finite value at sample {sample_index}",
                body_id.as_str(),
            )));
        }

        let rotation: [[f64; 3]; 3] =
            std::array::from_fn(|row| std::array::from_fn(|column| transform[row][column]));
        let rotation_rate: [[f64; 3]; 3] =
            std::array::from_fn(|row| std::array::from_fn(|column| transform[row + 3][column]));
        for row in 0..3 {
            for column in 0..3 {
                if transform[row][column + 3].abs() > 1.0e-12
                    || (transform[row + 3][column + 3] - rotation[row][column]).abs() > 1.0e-10
                {
                    return Err(LeibnizError::validation(format!(
                        "SPICE state transform for body '{}' has an incompatible rotation/rate block layout at sample {sample_index}",
                        body_id.as_str(),
                    )));
                }
            }
        }

        // For r_fixed = R r_inertial, a body-fixed point obeys
        // v_inertial = omega_inertial x r_inertial with
        // [omega x] = -R^T Rdot.
        let omega_cross: [[f64; 3]; 3] = std::array::from_fn(|row| {
            std::array::from_fn(|column| {
                -(0..3)
                    .map(|index| rotation[index][row] * rotation_rate[index][column])
                    .sum::<f64>()
            })
        });
        let skew_error = (0..3)
            .flat_map(|row| {
                (0..3)
                    .map(move |column| (omega_cross[row][column] + omega_cross[column][row]).abs())
            })
            .fold(0.0_f64, f64::max);
        let rate_scale = rotation_rate
            .iter()
            .flat_map(|row| row.iter())
            .map(|value| value.abs())
            .fold(0.0_f64, f64::max)
            .max(1.0e-12);
        if skew_error > 1.0e-12 + 1.0e-8 * rate_scale {
            return Err(LeibnizError::validation(format!(
                "SPICE state transform for body '{}' does not encode a rigid rotation rate at sample {sample_index}",
                body_id.as_str(),
            )));
        }
        let omega = [
            0.5 * (omega_cross[2][1] - omega_cross[1][2]),
            0.5 * (omega_cross[0][2] - omega_cross[2][0]),
            0.5 * (omega_cross[1][0] - omega_cross[0][1]),
        ];
        if !omega.iter().all(|value| value.is_finite()) {
            return Err(LeibnizError::validation(format!(
                "SPICE state transform for body '{}' produced non-finite angular velocity at sample {sample_index}",
                body_id.as_str(),
            )));
        }

        rotations.extend(rotation.into_iter().flatten());
        angular_velocities.extend_from_slice(&omega);
    }

    for (interval_index, time_window) in times.windows(2).enumerate() {
        let dt = time_window[1] - time_window[0];
        if !dt.is_finite() || dt <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "rotation sample times must be finite and strictly increasing; interval {interval_index} has width {dt}",
            )));
        }
        let lower_offset = interval_index * 3;
        let upper_offset = lower_offset + 3;
        let lower_rate = norm3([
            angular_velocities[lower_offset],
            angular_velocities[lower_offset + 1],
            angular_velocities[lower_offset + 2],
        ]);
        let upper_rate = norm3([
            angular_velocities[upper_offset],
            angular_velocities[upper_offset + 1],
            angular_velocities[upper_offset + 2],
        ]);
        let phase_bound = lower_rate.max(upper_rate) * dt;
        if !phase_bound.is_finite() || phase_bound > ROTATION_MAX_PHASE_STEP_RAD {
            return Err(LeibnizError::validation(format!(
                "rotation sampling for body '{}' permits {phase_bound} rad over interval {interval_index}, exceeding the {ROTATION_MAX_PHASE_STEP_RAD} rad anti-alias bound",
                body_id.as_str(),
            )));
        }

        // The rate bound alone is insufficient: a smooth interior excursion
        // can have zero angular velocity at both sampled extrema. Bound the
        // actual SO(3) separation as well, using
        // trace(R_upper * R_lower^T) = 1 + 2 cos(theta).
        let lower_rotation_offset = interval_index * 9;
        let upper_rotation_offset = lower_rotation_offset + 9;
        let relative_trace = rotations[lower_rotation_offset..lower_rotation_offset + 9]
            .iter()
            .zip(&rotations[upper_rotation_offset..upper_rotation_offset + 9])
            .map(|(lower, upper)| lower * upper)
            .sum::<f64>();
        let orientation_step = ((relative_trace - 1.0) * 0.5).clamp(-1.0, 1.0).acos();
        if !orientation_step.is_finite() || orientation_step > ROTATION_MAX_PHASE_STEP_RAD {
            return Err(LeibnizError::validation(format!(
                "rotation sampling for body '{}' spans {orientation_step} rad of orientation over interval {interval_index}, exceeding the {ROTATION_MAX_PHASE_STEP_RAD} rad anti-alias bound",
                body_id.as_str(),
            )));
        }
    }

    Ok((rotations, angular_velocities))
}

fn vector_cache_id(
    body_id: &BodyRegistryKey,
    central_body_id: Option<&BodyRegistryKey>,
) -> &'static str {
    if body_id.as_str() == "sun" {
        SUN_CACHE_ID
    } else if central_body_id.is_some_and(|central| central == body_id) {
        CENTRAL_BODY_CACHE_ID
    } else {
        BODY_VECTOR_CACHE_ID
    }
}

fn rotation_cache_id(
    body_id: &BodyRegistryKey,
    central_body_id: Option<&BodyRegistryKey>,
) -> &'static str {
    if central_body_id.is_some_and(|central| central == body_id) {
        ROTATION_CACHE_ID
    } else {
        BODY_ROTATION_CACHE_ID
    }
}

fn sample_times(t0: f64, tf: f64) -> Vec<f64> {
    sample_times_with_count(t0, tf, SPICE_PROVIDER_SAMPLES)
}

pub(super) fn rotation_sample_count(t0: f64, tf: f64) -> LeibnizResult<usize> {
    if !t0.is_finite() || !tf.is_finite() {
        return Err(LeibnizError::validation(
            "rotation sampling interval endpoints must be finite",
        ));
    }
    let span = (tf - t0).abs();
    if !span.is_finite() {
        return Err(LeibnizError::validation(
            "rotation sampling interval width must be finite",
        ));
    }
    if span == 0.0 {
        return Ok(1);
    }

    // Build a coarse grid and always retain each interval midpoint. Besides
    // making the anti-alias stencil explicit, this keeps the final spacing at
    // or below ROTATION_MAX_SAMPLE_INTERVAL_S without doubling the previous
    // long-span work: the coarse intervals are allowed twice that width.
    let minimum_coarse_intervals = (SPICE_PROVIDER_SAMPLES - 1).div_ceil(2);
    let coarse_interval_count = (span / (2.0 * ROTATION_MAX_SAMPLE_INTERVAL_S))
        .ceil()
        .max(minimum_coarse_intervals as f64);
    if coarse_interval_count > usize::MAX as f64 {
        return Err(LeibnizError::validation(
            "rotation sampling interval count overflows usize",
        ));
    }
    let interval_count = (coarse_interval_count as usize)
        .checked_mul(2)
        .ok_or_else(|| LeibnizError::validation("rotation sampling interval count overflows"))?;
    let sample_count = interval_count
        .checked_add(1)
        .ok_or_else(|| LeibnizError::validation("rotation sampling point count overflows"))?;
    if sample_count > MAX_PROVIDER_SAMPLE_POINTS {
        return Err(LeibnizError::validation(format!(
            "rotation sampling requires {sample_count} points, exceeding ceiling {MAX_PROVIDER_SAMPLE_POINTS}",
        )));
    }
    Ok(sample_count)
}

fn rotation_sample_times(t0: f64, tf: f64) -> LeibnizResult<Vec<f64>> {
    Ok(sample_times_with_count(
        t0,
        tf,
        rotation_sample_count(t0, tf)?,
    ))
}

fn sample_times_with_count(t0: f64, tf: f64, sample_count: usize) -> Vec<f64> {
    if sample_count <= 1 || t0 == tf {
        return vec![t0];
    }
    (0..sample_count)
        .map(|i| {
            if i == 0 {
                t0
            } else if i + 1 == sample_count {
                tf
            } else {
                t0 + (tf - t0) * (i as f64) / ((sample_count - 1) as f64)
            }
        })
        .collect()
}

impl PerturbationRequirements {
    fn from_scenario(
        scenario: &ScenarioSpec,
        extra_requirements: &EnvironmentResolutionRequirements,
    ) -> Self {
        let mut requirements = Self::default();
        let sun = BodyRegistryKey::new("sun").expect("static body ids should always be valid");

        if matches!(
            scenario.dynamics(),
            DynamicsSpec::TwoBody | DynamicsSpec::NBody
        ) {
            for body_id in scenario.body_ids() {
                requirements.vector_bodies.insert(body_id.clone());
            }
        }

        for body_id in extra_requirements.vector_bodies() {
            requirements.vector_bodies.insert(body_id.clone());
        }

        for body_id in extra_requirements.metadata_bodies() {
            requirements.metadata_bodies.insert(body_id.clone());
        }

        for body_id in extra_requirements.rotation_bodies() {
            requirements.rotation_bodies.insert(body_id.clone());
        }

        for spec in scenario.perturbations() {
            match spec {
                PerturbationSpec::Srp(spec) => {
                    requirements.vector_bodies.insert(spec.body.clone());
                    requirements.vector_bodies.insert(sun.clone());
                }
                PerturbationSpec::Drag(spec) => {
                    requirements.vector_bodies.insert(spec.body.clone());
                    requirements.rotation_bodies.insert(spec.body.clone());
                }
                PerturbationSpec::ZonalGravity(spec) => {
                    requirements.vector_bodies.insert(spec.body.clone());
                    requirements.rotation_bodies.insert(spec.body.clone());
                }
                PerturbationSpec::SphericalHarmonics(spec) => {
                    requirements.vector_bodies.insert(spec.body.clone());
                    requirements.rotation_bodies.insert(spec.body.clone());
                }
            }
        }

        requirements
    }

    fn needs_vectors(&self) -> bool {
        !self.vector_bodies.is_empty()
    }

    fn needs_rotations(&self) -> bool {
        !self.rotation_bodies.is_empty()
    }
}

#[cfg(test)]
mod tests {
    use std::{
        env,
        sync::{Arc, Mutex},
    };

    use super::{
        EnvironmentResolutionRequirements, GravityModel, PerturbationRequirements,
        ResolvedDynamicsData, ResolvedPerturbationSpec, resolve_environment,
        resolve_environment_with_requirements, resolve_nbody_body_handles, resolve_provider_world,
        rotation_kinematics_from_state_transforms, rotation_sample_times, sample_times,
    };
    use crate::{
        dynamics::{
            cr3bp::named_system,
            dynamics::{
                ModelSpec, NBodyEphemerisData,
                perturbations::{ephemeris::EphemerisProvider, rotation::RotationProvider},
                providers::{BodyQuery, ProviderQuery, ProviderRequirements, ProviderWorldSpec},
            },
            transfers::kepler::MeanOrbitalElements,
        },
        environment::{
            atmosphere::AtmosphereConfig,
            bodies::{BodyRegistry, RegistrationPolicy},
            gravity::GravityCoeffPathResolver,
            spice::SpiceBackend,
        },
        mission::scenario::{
            AtmosphereModelId, BodyRegistryKey, DragPerturbationDecl, DynamicsSpec,
            GravityPerturbationDecl, PerturbationSpec, ScenarioSpec,
            SphericalHarmonicsPerturbationDecl, SrpPerturbationDecl,
        },
        runtime::{
            context::Context,
            errors::{LeibnizError, LeibnizResult},
            units::{Cr3bpMassRatio, GravitationalParameterKm3S2},
            validation::Validated,
        },
    };

    #[test]
    fn provider_sample_grid_preserves_exact_requested_endpoints() {
        let start = 0.0;
        let end = 6_480_000.000_020_46;
        let times = sample_times(start, end);

        assert_eq!(times.first().copied(), Some(start));
        assert_eq!(times.last().copied(), Some(end));
    }

    fn inertial_to_fixed_state_transform(angle: f64, omega: f64) -> [[f64; 6]; 6] {
        let (sin_angle, cos_angle) = angle.sin_cos();
        [
            [cos_angle, sin_angle, 0.0, 0.0, 0.0, 0.0],
            [-sin_angle, cos_angle, 0.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
            [
                -omega * sin_angle,
                omega * cos_angle,
                0.0,
                cos_angle,
                sin_angle,
                0.0,
            ],
            [
                -omega * cos_angle,
                -omega * sin_angle,
                0.0,
                -sin_angle,
                cos_angle,
                0.0,
            ],
            [0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
        ]
    }

    fn uniform_inertial_to_fixed_state_transform(et: f64, omega: f64) -> [[f64; 6]; 6] {
        inertial_to_fixed_state_transform(omega * et, omega)
    }

    #[test]
    fn rotation_grid_retains_every_coarse_interval_midpoint() {
        let times = rotation_sample_times(0.0, 10.0 * super::ROTATION_MAX_SAMPLE_INTERVAL_S)
            .expect("rotation grid should build");

        assert_eq!(times.len() % 2, 1);
        for coarse_interval in 0..(times.len() - 1) / 2 {
            let lower = times[2 * coarse_interval];
            let midpoint = times[2 * coarse_interval + 1];
            let upper = times[2 * coarse_interval + 2];
            assert!((midpoint - 0.5 * (lower + upper)).abs() < 1.0e-12);
            assert!(midpoint - lower <= super::ROTATION_MAX_SAMPLE_INTERVAL_S);
            assert!(upper - midpoint <= super::ROTATION_MAX_SAMPLE_INTERVAL_S);
        }
    }

    #[test]
    fn midpoint_orientation_spike_fails_anti_alias_validation() {
        // A smooth angle bump can be stationary at both endpoints and at its
        // peak. Endpoint rates alone are therefore all zero even though the
        // frame turns by pi and back. Retaining the midpoint and bounding the
        // sampled SO(3) separation must reject this aliased trajectory.
        let transforms = vec![
            inertial_to_fixed_state_transform(0.0, 0.0),
            inertial_to_fixed_state_transform(std::f64::consts::PI, 0.0),
            inertial_to_fixed_state_transform(0.0, 0.0),
        ];
        let body = BodyRegistryKey::from_static("synthetic_spike");
        let error = rotation_kinematics_from_state_transforms(&transforms, &[0.0, 1.0, 2.0], &body)
            .expect_err("a midpoint half-turn must not be shortest-arc interpolated away");

        assert!(error.to_string().contains("orientation"));
        assert!(error.to_string().contains("anti-alias"));
    }

    #[test]
    fn long_span_rotation_grid_preserves_winding_and_spice_angular_velocity() {
        const EARTH_OMEGA_RAD_S: f64 = 7.292_115_9e-5;
        let end = 120.0 * 86_400.0;
        let times = rotation_sample_times(0.0, end).expect("rotation grid should build");
        assert!(
            times.len() > super::SPICE_PROVIDER_SAMPLES,
            "long-span rotation preparation must refine beyond the fixed legacy grid",
        );
        let transforms = times
            .iter()
            .map(|time| uniform_inertial_to_fixed_state_transform(*time, EARTH_OMEGA_RAD_S))
            .collect::<Vec<_>>();
        let earth = BodyRegistryKey::from_static("earth");
        let (matrices, angular_velocities) =
            rotation_kinematics_from_state_transforms(&transforms, &times, &earth)
                .expect("uniform state transforms should yield valid kinematics");
        let provider = RotationProvider::new_sampled_kinematics(
            Arc::from(matrices),
            Arc::from(angular_velocities),
            Arc::from(times),
        )
        .expect("rotation provider should build");

        let query_time = 100.25 * 86_400.0;
        let actual = provider
            .inertial_to_fixed(query_time, &[1.0, 0.0, 0.0])
            .expect("long-span interior query should evaluate");
        let (expected_sin, expected_cos) = (EARTH_OMEGA_RAD_S * query_time).sin_cos();
        let expected = [expected_cos, -expected_sin, 0.0];
        for component in 0..3 {
            assert!(
                (actual[component] - expected[component]).abs() < 1.0e-10,
                "component {component} lost rotation winding: actual {}, expected {}",
                actual[component],
                expected[component],
            );
        }
        let omega = provider
            .angular_velocity_inertial(query_time)
            .expect("SPICE-derived angular velocity should evaluate");
        assert!(omega[0].abs() < 1.0e-15);
        assert!(omega[1].abs() < 1.0e-15);
        assert!((omega[2] - EARTH_OMEGA_RAD_S).abs() < 1.0e-15);
    }

    fn grav(value: f64) -> GravitationalParameterKm3S2 {
        GravitationalParameterKm3S2::new(value)
            .expect("test gravitational parameter should be valid")
    }

    fn ratio(value: f64) -> Cr3bpMassRatio {
        Cr3bpMassRatio::new(value).expect("test CR3BP mass ratio should be valid")
    }

    #[derive(Clone, Copy)]
    struct MockSpice;

    impl MockSpice {
        fn absolute_state(target: &str, et: f64) -> LeibnizResult<[f64; 6]> {
            let naif_id = target.parse::<i32>().map_err(|_| {
                LeibnizError::validation(format!(
                    "mock spice requires numeric NAIF ids, got '{target}'"
                ))
            })? as f64;
            Ok([
                naif_id * 10.0 + 1.0e-3 * et,
                naif_id * -5.0 + 2.0e-3 * et,
                naif_id * 2.5 - 5.0e-4 * et,
                1.0e-3,
                2.0e-3,
                -5.0e-4,
            ])
        }
    }

    impl SpiceBackend for MockSpice {
        fn capabilities(&self) -> crate::environment::spice::SpiceCapabilities {
            crate::environment::spice::SpiceCapabilities::only(
                crate::environment::spice::SpiceCapability::EphemerisStates,
            )
            .with(crate::environment::spice::SpiceCapability::FrameTransforms)
        }
        fn load_kernels(&self) -> LeibnizResult<()> {
            Ok(())
        }

        fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
            Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
        }

        fn pxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 3]; 3]> {
            Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        }

        fn sxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 6]; 6]> {
            Ok([
                [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
            ])
        }

        fn spkezr(
            &self,
            target: &str,
            et: f64,
            _frame: &str,
            _abcorr: &str,
            observer: &str,
        ) -> LeibnizResult<[f64; 6]> {
            let target_state = Self::absolute_state(target, et)?;
            let observer_state = Self::absolute_state(observer, et)?;
            Ok([
                target_state[0] - observer_state[0],
                target_state[1] - observer_state[1],
                target_state[2] - observer_state[2],
                target_state[3] - observer_state[3],
                target_state[4] - observer_state[4],
                target_state[5] - observer_state[5],
            ])
        }
    }

    struct MockGravityCoeffResolver {
        path: String,
    }

    impl GravityCoeffPathResolver for MockGravityCoeffResolver {
        fn resolve(&self, _body_name: &str) -> LeibnizResult<String> {
            Ok(self.path.clone())
        }
    }

    static LEIBNIZ_DATA_LOCK: Mutex<()> = Mutex::new(());

    struct LeibnizDataGuard {
        original: Option<String>,
    }

    impl LeibnizDataGuard {
        fn unset() -> Self {
            let original = env::var("LEIBNIZ_DATA").ok();
            unsafe {
                env::remove_var("LEIBNIZ_DATA");
            }
            Self { original }
        }
    }

    impl Drop for LeibnizDataGuard {
        fn drop(&mut self) {
            match &self.original {
                Some(value) => unsafe {
                    env::set_var("LEIBNIZ_DATA", value);
                },
                None => unsafe {
                    env::remove_var("LEIBNIZ_DATA");
                },
            }
        }
    }

    fn srp_two_body_scenario() -> Validated<ScenarioSpec> {
        ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(0.0),
            Some(BodyRegistryKey::new("earth").expect("body id should build")),
            vec![BodyRegistryKey::new("earth").expect("body id should build")],
            vec![PerturbationSpec::Srp(SrpPerturbationDecl {
                body: BodyRegistryKey::new("earth").expect("body id should build"),
                eclipse_model: crate::dynamics::dynamics::perturbations::srp::EclipseModel::Conical,
            })],
        )
        .expect("scenario should build")
    }

    fn srp_nbody_scenario() -> Validated<ScenarioSpec> {
        ScenarioSpec::new(
            DynamicsSpec::NBody,
            "J2000",
            Some(0.0),
            Some(BodyRegistryKey::new("earth").expect("body id should build")),
            vec![
                BodyRegistryKey::new("earth").expect("body id should build"),
                BodyRegistryKey::new("moon").expect("body id should build"),
                BodyRegistryKey::new("sun").expect("body id should build"),
            ],
            vec![PerturbationSpec::Srp(SrpPerturbationDecl {
                body: BodyRegistryKey::new("earth").expect("body id should build"),
                eclipse_model: crate::dynamics::dynamics::perturbations::srp::EclipseModel::Conical,
            })],
        )
        .expect("scenario should build")
    }

    fn earth_moon_nbody_scenario() -> Validated<ScenarioSpec> {
        ScenarioSpec::new(
            DynamicsSpec::NBody,
            "J2000",
            Some(0.0),
            Some(BodyRegistryKey::from_static("earth")),
            vec![
                BodyRegistryKey::from_static("earth"),
                BodyRegistryKey::from_static("moon"),
            ],
            Vec::new(),
        )
        .expect("scenario should build")
    }

    fn drag_non_central_two_body_scenario() -> Validated<ScenarioSpec> {
        ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(0.0),
            Some(BodyRegistryKey::new("earth").expect("body id should build")),
            vec![
                BodyRegistryKey::new("earth").expect("body id should build"),
                BodyRegistryKey::new("mars").expect("body id should build"),
            ],
            vec![PerturbationSpec::Drag(DragPerturbationDecl {
                body: BodyRegistryKey::new("mars").expect("body id should build"),
                atmosphere_model: AtmosphereModelId::Exponential,
            })],
        )
        .expect("scenario should build")
    }

    fn spherical_harmonics_two_body_scenario() -> Validated<ScenarioSpec> {
        ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(0.0),
            Some(BodyRegistryKey::new("earth").expect("body id should build")),
            vec![BodyRegistryKey::new("earth").expect("body id should build")],
            vec![PerturbationSpec::SphericalHarmonics(
                SphericalHarmonicsPerturbationDecl::new(
                    BodyRegistryKey::new("earth").expect("body id should build"),
                    8,
                    Some(6),
                )
                .expect("spherical harmonic declaration should validate"),
            )],
        )
        .expect("scenario should build")
    }

    #[test]
    fn resolve_environment_builds_twobody_perturbation_handles_without_nbody_data() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);

        let env = resolve_environment(&srp_two_body_scenario(), &[0.0, 600.0], &ctx)
            .expect("two-body environment should resolve");

        assert!(env.nbody_ephemeris().is_none());
        assert!(env.sun_provider().is_some());
        assert!(env.central_body_provider().is_some());
        assert!(
            env.rotation_provider(&BodyRegistryKey::from_static("earth"))
                .is_none()
        );
    }

    #[test]
    fn resolve_environment_derives_two_body_mu_from_symbolic_central_body() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let scenario = ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(0.0),
            Some(BodyRegistryKey::new("moon").expect("body id should build")),
            vec![BodyRegistryKey::new("moon").expect("body id should build")],
            Vec::new(),
        )
        .expect("scenario should build");

        let env = resolve_environment(&scenario, &[0.0, 600.0], &ctx)
            .expect("two-body environment should resolve");
        let moon = bodies
            .get("moon")
            .expect("moon should exist in the default registry");

        match env.dynamics() {
            ResolvedDynamicsData::TwoBody { mu } => {
                assert!(
                    (mu.raw() - moon.mu_km3_s2).abs() < 1.0e-12,
                    "two-body runtime mu should come from the symbolic central body during preparation"
                );
            }
            other => panic!("expected resolved two-body dynamics, got {other:?}"),
        }
    }

    #[test]
    fn resolve_environment_accepts_massless_keplerian_body_with_zero_soi() {
        let spice = MockSpice;
        let mut bodies = BodyRegistry::default_solar_system();
        let elements = MeanOrbitalElements::new(2.2e8, 0.1, 0.05, 0.2, 0.3, 0.4)
            .expect("YF4 elements should validate");
        let yf4 = bodies
            .register_keplerian(
                "2024 YF4",
                None,
                0.0,
                0.05,
                elements,
                0.0,
                "sun",
                RegistrationPolicy::RejectExisting,
            )
            .expect("massless YF4 body should register");
        let scenario = ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(0.0),
            Some(BodyRegistryKey::from_static("sun")),
            vec![BodyRegistryKey::from_static("sun"), yf4.clone()],
            Vec::new(),
        )
        .expect("YF4 scenario should build");
        let ctx = Context::new(&spice, &bodies);

        let environment = resolve_environment(&scenario, &[0.0, 600.0], &ctx)
            .expect("massless custom body should resolve on the production path");

        assert_eq!(environment.soi_radius_km(&yf4), Some(0.0));
    }

    #[test]
    fn resolve_environment_reuses_nbody_ephemeris_for_perturbation_handles() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);

        let env = resolve_environment(&srp_nbody_scenario(), &[0.0, 600.0], &ctx)
            .expect("n-body environment should resolve");

        let nbody = env
            .nbody_ephemeris()
            .expect("n-body scenario should include resolved ephemeris");
        assert_eq!(nbody.n_third_bodies, 2);
        assert!(env.sun_provider().is_some());
        assert!(env.central_body_provider().is_some());
    }

    #[test]
    fn nbody_world_augments_external_provider_requirements_without_changing_force_bodies() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let requirements = EnvironmentResolutionRequirements::default()
            .with_vector_body(&BodyRegistryKey::from_static("sun"));

        let env = resolve_environment_with_requirements(
            &earth_moon_nbody_scenario(),
            &[0.0, 600.0],
            &ctx,
            &requirements,
        )
        .expect("external provider should augment the run world");

        assert!(env.sun_provider().is_some());
        let nbody = env
            .nbody_ephemeris()
            .expect("force model should remain N-body");
        assert_eq!(nbody.body_ids.len(), 2);
        assert_eq!(nbody.n_third_bodies, 1);
    }

    #[test]
    fn provider_world_resolves_central_metadata_without_epoch_or_provider_work() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let scenario = ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            None,
            Some(BodyRegistryKey::from_static("earth")),
            vec![BodyRegistryKey::from_static("earth")],
            Vec::new(),
        )
        .expect("scenario should build");
        let requirements = ProviderRequirements::default()
            .with_metadata_body(&BodyRegistryKey::from_static("earth"));
        let world =
            ProviderWorldSpec::from_scenario(&scenario, Arc::from([0.0, 60.0]), requirements)
                .expect("provider world should build");

        let env = resolve_provider_world(&world, &ctx)
            .expect("metadata-only world should not require an epoch");

        assert!(
            env.resolved_body(&BodyRegistryKey::from_static("earth"))
                .is_some()
        );
        assert!(env.central_body_provider().is_none());
    }

    #[test]
    fn provider_world_projects_provider_order_from_original_catalog() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let scenario = ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(0.0),
            Some(BodyRegistryKey::from_static("earth")),
            vec![
                BodyRegistryKey::from_static("earth"),
                BodyRegistryKey::from_static("sun"),
                BodyRegistryKey::from_static("moon"),
            ],
            Vec::new(),
        )
        .expect("scenario should build");
        let requirements = ProviderRequirements::default()
            .with_vector_body(&BodyRegistryKey::from_static("moon"))
            .with_vector_body(&BodyRegistryKey::from_static("earth"));
        let world =
            ProviderWorldSpec::from_scenario(&scenario, Arc::from([0.0, 60.0]), requirements)
                .expect("provider world should build");

        let env = resolve_provider_world(&world, &ctx).expect("provider world should resolve");

        assert_eq!(
            env.body_order(),
            [
                BodyRegistryKey::from_static("earth"),
                BodyRegistryKey::from_static("moon")
            ]
        );
    }

    #[test]
    fn provider_world_resolves_external_nbody_handle_without_force_model() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let scenario = earth_moon_nbody_scenario();
        let requirements =
            ProviderRequirements::default().with_vector_body(&BodyRegistryKey::from_static("sun"));
        let world =
            ProviderWorldSpec::from_scenario(&scenario, Arc::from([0.0, 600.0]), requirements)
                .expect("provider world should build");

        let env = resolve_provider_world(&world, &ctx)
            .expect("external provider should resolve independently of N-body dynamics");

        assert!(env.sun_provider().is_some());
    }

    #[test]
    fn provider_world_rejects_unknown_named_body_before_provider_resolution() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let scenario = srp_two_body_scenario();
        let unknown = BodyRegistryKey::from_static("not_in_registry");
        let requirements = ProviderRequirements::default().with_vector_body(&unknown);
        let world =
            ProviderWorldSpec::from_scenario(&scenario, Arc::from([0.0, 600.0]), requirements)
                .expect("provider world should build symbolically");

        let error = resolve_provider_world(&world, &ctx)
            .expect_err("unknown named requirement must fail before provider queries");

        assert!(error.to_string().contains("unknown body 'not_in_registry'"));
    }

    #[test]
    fn nbody_resolution_preserves_authoritative_sample_velocities() {
        let earth = BodyRegistryKey::new("earth").expect("earth id should build");
        let moon = BodyRegistryKey::new("moon").expect("moon id should build");
        let data = NBodyEphemerisData {
            reference_frame: crate::environment::frames::Frame::body_j2000("earth"),
            central_mu: 398600.4418,
            third_body_mus: vec![4902.800066],
            third_body_positions_flat: Arc::from([0.0, 0.0, 0.0, 100.0, 200.0, -50.0]),
            third_body_velocities_flat: Arc::from([0.0, 0.0, 0.0, 20.0, 40.0, -10.0]),
            sample_times_rel: Arc::from([0.0, 10.0]),
            n_third_bodies: 1,
            all_positions_flat: vec![
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0, // central body
                0.0, 0.0, 0.0, 100.0, 200.0, -50.0, // moon
            ],
            all_velocities_flat: vec![
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0, // central body
                0.0, 0.0, 0.0, 20.0, 40.0, -10.0, // moon
            ],
            all_n_bodies: 2,
            body_ids: vec![earth.clone(), moon.clone()],
            body_radii: vec![6378.137, 1737.4],
            soi_radii: vec![Some(924645.0), Some(66100.0)],
            sun_body_index: None,
            central_body_index: Some(0),
        };
        let mut requirements = PerturbationRequirements::default();
        requirements.vector_bodies.insert(moon.clone());

        let providers =
            resolve_nbody_body_handles(&data, &requirements, Some(&earth), &[0.0, 10.0])
                .expect("n-body vector providers should resolve");
        let provider = providers
            .get(&moon)
            .expect("moon vector provider should exist");

        assert_eq!(provider.try_position_at(5.0).unwrap(), [25.0, 50.0, -12.5]);
        assert_eq!(provider.try_velocity_at(5.0).unwrap(), [10.0, 20.0, -5.0]);
        assert_ne!(provider.try_position_at(5.0).unwrap(), [50.0, 100.0, -25.0]);
    }

    #[test]
    fn resolve_environment_materializes_handles_for_non_central_perturbation_bodies() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let env = resolve_environment(&drag_non_central_two_body_scenario(), &[0.0, 600.0], &ctx)
            .expect("two-body environment should resolve");
        let mars = BodyRegistryKey::new("mars").expect("body id should build");

        assert!(env.body_provider(&mars).is_some());
        assert!(env.rotation_provider(&mars).is_some());
        assert!(env.sun_provider().is_none());
    }

    #[test]
    fn resolve_environment_uses_injected_gravity_coeff_resolver() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let _env_lock = LEIBNIZ_DATA_LOCK
            .lock()
            .expect("LEIBNIZ_DATA test lock should not be poisoned");
        let _guard = LeibnizDataGuard::unset();
        let requirements = super::EnvironmentResolutionRequirements::default()
            .with_gravity_coeff_resolver(Arc::new(MockGravityCoeffResolver {
                path: "mock://earth.coefficients".into(),
            }));

        let env = resolve_environment_with_requirements(
            &spherical_harmonics_two_body_scenario(),
            &[0.0, 600.0],
            &ctx,
            &requirements,
        )
        .expect("mock gravity coeff resolver should bypass default env-var resolution");

        match env
            .resolved_perturbation_specs()
            .first()
            .expect("resolved spherical harmonics perturbation should exist")
        {
            ResolvedPerturbationSpec::Gravity(spec) => match &spec.model {
                GravityModel::SphericalHarmonics {
                    coefficients_file,
                    truncation,
                } => {
                    assert_eq!(coefficients_file, "mock://earth.coefficients");
                    assert_eq!(truncation.degree(), 8);
                    assert_eq!(truncation.order(), 6);
                }
                other => panic!("expected spherical harmonics gravity model, got {other:?}"),
            },
            other => panic!("expected resolved gravity perturbation, got {other:?}"),
        }
    }

    #[test]
    fn resolve_environment_does_not_materialize_rotation_handles_for_plain_scenario_bodies() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let scenario = ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(0.0),
            Some(BodyRegistryKey::new("earth").expect("body id should build")),
            vec![
                BodyRegistryKey::new("earth").expect("body id should build"),
                BodyRegistryKey::new("moon").expect("body id should build"),
            ],
            Vec::new(),
        )
        .expect("scenario should build");

        let env = resolve_environment(&scenario, &[0.0, 600.0], &ctx)
            .expect("two-body environment should resolve");
        let earth = BodyRegistryKey::new("earth").expect("body id should build");
        let moon = BodyRegistryKey::new("moon").expect("body id should build");

        assert!(env.rotation_provider(&earth).is_none());
        assert!(env.rotation_provider(&moon).is_none());
    }

    #[test]
    fn non_rotation_long_span_does_not_consume_rotation_sampling_budget() {
        let earth = BodyRegistryKey::from_static("earth");
        let scenario = ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(0.0),
            Some(earth.clone()),
            vec![earth],
            Vec::new(),
        )
        .expect("plain two-body scenario should build");
        let span =
            4.0 * super::ROTATION_MAX_SAMPLE_INTERVAL_S * super::MAX_PROVIDER_SAMPLE_POINTS as f64;

        let work = super::validate_environment_body_sample_work(
            &scenario,
            &[0.0, span],
            &EnvironmentResolutionRequirements::default(),
        )
        .expect("a scenario without rotation demand must ignore the rotation grid ceiling");

        assert_eq!(work, super::SPICE_PROVIDER_SAMPLES);
    }

    #[test]
    fn resolve_environment_keeps_cr3bp_scenario_bodies_as_resolved_metadata() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let scenario = ScenarioSpec::new(
            DynamicsSpec::Cr3bp {
                system: crate::dynamics::cr3bp::Cr3bpDynamicSystem::named("earth_moon")
                    .expect("earth_moon should resolve"),
            },
            "EM_ROT",
            None,
            None,
            vec![
                BodyRegistryKey::new("earth").expect("body id should build"),
                BodyRegistryKey::new("moon").expect("body id should build"),
            ],
            Vec::new(),
        )
        .expect("scenario should build");

        let env = resolve_environment(&scenario, &[0.0, 600.0], &ctx)
            .expect("cr3bp environment should resolve");
        let earth = BodyRegistryKey::new("earth").expect("body id should build");
        let moon = BodyRegistryKey::new("moon").expect("body id should build");

        assert!(env.resolved_body(&earth).is_some());
        assert!(env.resolved_body(&moon).is_some());
        assert!(env.body_provider(&earth).is_none());
        assert!(env.body_provider(&moon).is_none());
    }

    #[test]
    fn resolve_environment_derives_exponential_drag_runtime_from_body_registry_metadata() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let scenario = ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(0.0),
            Some(BodyRegistryKey::new("earth").expect("body id should build")),
            vec![BodyRegistryKey::new("earth").expect("body id should build")],
            vec![PerturbationSpec::Drag(DragPerturbationDecl {
                body: BodyRegistryKey::new("earth").expect("body id should build"),
                atmosphere_model: crate::mission::scenario::AtmosphereModelId::Exponential,
            })],
        )
        .expect("scenario should build");

        let env = resolve_environment(&scenario, &[0.0, 600.0], &ctx)
            .expect("drag scenario should resolve");
        let perturbation = env
            .resolved_perturbation_specs()
            .first()
            .expect("resolved perturbation should exist");
        let earth = bodies
            .get("earth")
            .expect("earth should exist in the default registry");
        let atmosphere = earth
            .physical
            .atmosphere
            .expect("earth should expose exponential atmosphere metadata");

        match perturbation {
            ResolvedPerturbationSpec::Drag(spec) => match &spec.atmosphere {
                AtmosphereConfig::Exponential(config) => {
                    assert_eq!(spec.body.as_str(), "earth");
                    assert!((config.rho0 - atmosphere.rho0).abs() < 1.0e-12);
                    assert!((config.h0 - atmosphere.h0_km).abs() < 1.0e-12);
                    assert!((config.scale_height - atmosphere.scale_h_km).abs() < 1.0e-12);
                }
                other => panic!("expected exponential runtime atmosphere, got {other:?}"),
            },
            other => panic!("expected resolved drag perturbation, got {other:?}"),
        }
    }

    #[test]
    fn resolve_environment_uses_spice_state_transform_spin_for_drag() {
        struct SpinSpice;

        impl SpiceBackend for SpinSpice {
            fn capabilities(&self) -> crate::environment::spice::SpiceCapabilities {
                crate::environment::spice::SpiceCapabilities::only(
                    crate::environment::spice::SpiceCapability::EphemerisStates,
                )
                .with(crate::environment::spice::SpiceCapability::FrameTransforms)
            }

            fn load_kernels(&self) -> LeibnizResult<()> {
                Ok(())
            }

            fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
                Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
            }

            fn pxform(
                &self,
                _from_frame: &str,
                _to_frame: &str,
                _et: f64,
            ) -> LeibnizResult<[[f64; 3]; 3]> {
                Err(LeibnizError::runtime(
                    "rotation-only transform must not supply drag spin",
                ))
            }

            fn sxform(
                &self,
                _from_frame: &str,
                _to_frame: &str,
                et: f64,
            ) -> LeibnizResult<[[f64; 6]; 6]> {
                Ok(uniform_inertial_to_fixed_state_transform(
                    et,
                    7.292_115_9e-5,
                ))
            }

            fn spkezr(
                &self,
                target: &str,
                et: f64,
                frame: &str,
                abcorr: &str,
                observer: &str,
            ) -> LeibnizResult<[f64; 6]> {
                MockSpice.spkezr(target, et, frame, abcorr, observer)
            }
        }

        let spice = SpinSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let earth = BodyRegistryKey::from_static("earth");
        let scenario = ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(0.0),
            Some(earth.clone()),
            vec![earth.clone()],
            vec![PerturbationSpec::Drag(DragPerturbationDecl {
                body: earth.clone(),
                atmosphere_model: AtmosphereModelId::Exponential,
            })],
        )
        .expect("scenario should build");
        let environment = resolve_environment(&scenario, &[0.0, 600.0], &ctx)
            .expect("drag scenario should resolve from state transforms");
        let provider = environment
            .rotation_provider(&earth)
            .expect("drag must prepare rotation kinematics");
        let omega = provider
            .angular_velocity_inertial(300.0)
            .expect("prepared SPICE angular velocity should evaluate");

        assert!(omega[0].abs() < 1.0e-15);
        assert!(omega[1].abs() < 1.0e-15);
        assert!((omega[2] - 7.292_115_9e-5).abs() < 1.0e-15);
    }

    #[test]
    fn resolve_environment_derives_nrlmsis21_drag_runtime_from_declarative_selection() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let scenario = ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(0.0),
            Some(BodyRegistryKey::new("earth").expect("body id should build")),
            vec![BodyRegistryKey::new("earth").expect("body id should build")],
            vec![PerturbationSpec::Drag(DragPerturbationDecl {
                body: BodyRegistryKey::new("earth").expect("body id should build"),
                atmosphere_model: crate::mission::scenario::AtmosphereModelId::Nrlmsis21,
            })],
        )
        .expect("scenario should build");

        let env = resolve_environment(&scenario, &[0.0, 600.0], &ctx)
            .expect("drag scenario should resolve");
        let perturbation = env
            .resolved_perturbation_specs()
            .first()
            .expect("resolved perturbation should exist");

        match perturbation {
            ResolvedPerturbationSpec::Drag(spec) => match &spec.atmosphere {
                AtmosphereConfig::Nrlmsis21(config) => {
                    assert_eq!(spec.body.as_str(), "earth");
                    assert_eq!(
                        config.fallback_policy(),
                        &crate::environment::atmosphere::AtmosphereFallbackPolicy::Forbidden
                    );
                }
                other => panic!("expected nrlmsis21 runtime atmosphere, got {other:?}"),
            },
            other => panic!("expected resolved drag perturbation, got {other:?}"),
        }
    }

    #[test]
    fn resolve_environment_rejects_incomplete_noncentral_perturbation_resolution() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let scenario = ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            None,
            Some(BodyRegistryKey::new("earth").expect("body id should build")),
            vec![
                BodyRegistryKey::new("earth").expect("body id should build"),
                BodyRegistryKey::new("mars").expect("body id should build"),
            ],
            vec![PerturbationSpec::Drag(DragPerturbationDecl {
                body: BodyRegistryKey::new("mars").expect("body id should build"),
                atmosphere_model: AtmosphereModelId::Exponential,
            })],
        )
        .expect("scenario should build");

        let err = match resolve_environment(&scenario, &[0.0, 600.0], &ctx) {
            Ok(_) => panic!("missing epoch must fail before returning an incomplete environment"),
            Err(err) => err,
        };

        assert!(
            err.to_string().contains("epoch_et"),
            "unexpected error: {err}"
        );
    }

    #[test]
    fn resolve_environment_rejects_twobody_resolution_without_epoch() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let scenario = ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            None,
            Some(BodyRegistryKey::new("earth").expect("body id should build")),
            vec![
                BodyRegistryKey::new("earth").expect("body id should build"),
                BodyRegistryKey::new("moon").expect("body id should build"),
            ],
            Vec::new(),
        )
        .expect("scenario should build");

        let err = match resolve_environment(&scenario, &[0.0, 600.0], &ctx) {
            Ok(_) => panic!("missing epoch must fail before returning a partial runtime world"),
            Err(err) => err,
        };

        assert!(
            err.to_string().contains("epoch_et"),
            "unexpected error: {err}"
        );
    }

    #[test]
    fn resolved_environment_accessors_borrow_runtime_handles() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let env = resolve_environment(&srp_two_body_scenario(), &[0.0, 600.0], &ctx)
            .expect("two-body environment should resolve");

        let sun_provider: Option<&Arc<EphemerisProvider>> = env.sun_provider();
        let central_body_provider: Option<&Arc<EphemerisProvider>> = env.central_body_provider();
        let central_body_rotation: Option<&Arc<RotationProvider>> =
            env.rotation_provider(&BodyRegistryKey::from_static("earth"));

        assert!(sun_provider.is_some());
        assert!(central_body_provider.is_some());
        assert!(central_body_rotation.is_none());
    }

    #[test]
    fn resolved_environment_clone_shares_nbody_ephemeris_state() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let env = resolve_environment(&srp_nbody_scenario(), &[0.0, 600.0], &ctx)
            .expect("n-body environment should resolve");
        let cloned = env.clone();

        let original = env
            .nbody_ephemeris()
            .map(|data| data as *const _)
            .expect("original environment should expose n-body data");
        let duplicate = cloned
            .nbody_ephemeris()
            .map(|data| data as *const _)
            .expect("cloned environment should expose n-body data");

        assert_eq!(original, duplicate);
    }

    #[test]
    fn resolved_dynamics_to_model_spec_converts_scalar_variants() {
        let two_body = ResolvedDynamicsData::TwoBody {
            mu: grav(398600.4418),
        };
        let two_body_spec = two_body
            .to_model_spec()
            .expect("two-body dynamics should convert");
        match two_body_spec {
            ModelSpec::TwoBody { mu } => assert!((mu.raw() - 398600.4418).abs() < 1.0e-12),
            _ => panic!("expected two-body model spec"),
        }

        let earth_moon = named_system("earth_moon").expect("earth_moon should resolve");
        let cr3bp = ResolvedDynamicsData::Cr3bp {
            mass_ratio: ratio(earth_moon.mu),
            scaling: Some(crate::dynamics::dynamics::Cr3bpScaling {
                l_star: earth_moon.distance_scale_km,
                t_star: earth_moon.time_scale_s(),
            }),
        };
        let cr3bp_spec = cr3bp
            .to_model_spec()
            .expect("cr3bp dynamics should convert");
        match cr3bp_spec {
            ModelSpec::Cr3bp { mu, scaling } => {
                assert!((mu.raw() - earth_moon.mu).abs() < 1.0e-12);
                let scaling = scaling.expect("named-system cr3bp should preserve scaling");
                assert!((scaling.l_star - earth_moon.distance_scale_km).abs() < 1.0e-12);
                assert!((scaling.t_star - earth_moon.time_scale_s()).abs() < 1.0e-12);
            }
            _ => panic!("expected cr3bp model spec"),
        }
    }

    #[test]
    fn resolved_dynamics_to_model_spec_converts_nbody_variant() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let env = resolve_environment(&srp_nbody_scenario(), &[0.0, 600.0], &ctx)
            .expect("n-body environment should resolve");
        let nbody = env
            .nbody_ephemeris()
            .expect("n-body scenario should include resolved ephemeris");

        let model_spec = env
            .dynamics()
            .to_model_spec()
            .expect("n-body dynamics should convert");
        match model_spec {
            ModelSpec::NBody {
                central_mu,
                mus,
                positions,
                velocities,
                sample_times,
            } => {
                assert!((central_mu - nbody.central_mu).abs() < 1.0e-12);
                assert_eq!(mus, nbody.third_body_mus);
                assert_eq!(positions.as_ref(), nbody.third_body_positions_flat.as_ref());
                assert_eq!(
                    velocities.as_ref(),
                    nbody.third_body_velocities_flat.as_ref()
                );
                assert_eq!(sample_times.as_ref(), nbody.sample_times_rel.as_ref());
            }
            _ => panic!("expected n-body model spec"),
        }
    }

    #[test]
    fn resolve_environment_materializes_registry_backed_zonal_gravity_specs() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let scenario = ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(0.0),
            Some(BodyRegistryKey::new("earth").expect("body id should build")),
            vec![BodyRegistryKey::new("earth").expect("body id should build")],
            vec![PerturbationSpec::ZonalGravity(GravityPerturbationDecl {
                body: BodyRegistryKey::new("earth").expect("body id should build"),
                degree: 4,
            })],
        )
        .expect("scenario should build");

        let env = resolve_environment(&scenario, &[0.0, 600.0], &ctx)
            .expect("zonal gravity environment should resolve");
        let perturbation = env
            .resolved_perturbation_specs()
            .first()
            .expect("resolved perturbation should exist");
        assert!(env.central_body_provider().is_some());
        assert!(
            env.rotation_provider(&BodyRegistryKey::from_static("earth"))
                .is_some()
        );
        assert!(env.sun_provider().is_none());
        match perturbation {
            ResolvedPerturbationSpec::Gravity(spec) => {
                assert_eq!(spec.body.as_str(), "earth");
                assert!((spec.body_mu.raw() - 398600.435507).abs() < 1.0e-9);
                assert!((spec.body_radius.raw() - 6378.137).abs() < 1.0e-9);
                match &spec.model {
                    GravityModel::Zonal { j_coeffs } => assert_eq!(j_coeffs.len(), 3),
                    other => panic!("expected zonal model, got {other:?}"),
                }
            }
            other => panic!("expected resolved gravity perturbation, got {other:?}"),
        }
    }

    #[test]
    fn zonal_resolution_fails_closed_without_frame_transform_capability() {
        struct EphemerisOnlySpice;

        impl SpiceBackend for EphemerisOnlySpice {
            fn capabilities(&self) -> crate::environment::spice::SpiceCapabilities {
                crate::environment::spice::SpiceCapabilities::only(
                    crate::environment::spice::SpiceCapability::EphemerisStates,
                )
            }

            fn load_kernels(&self) -> LeibnizResult<()> {
                Ok(())
            }

            fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
                Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
            }

            fn pxform(
                &self,
                _from_frame: &str,
                _to_frame: &str,
                _et: f64,
            ) -> LeibnizResult<[[f64; 3]; 3]> {
                unreachable!("capability gate must reject this call")
            }

            fn sxform(
                &self,
                _from_frame: &str,
                _to_frame: &str,
                _et: f64,
            ) -> LeibnizResult<[[f64; 6]; 6]> {
                unreachable!("capability gate must reject this call")
            }

            fn spkezr(
                &self,
                target: &str,
                et: f64,
                frame: &str,
                abcorr: &str,
                observer: &str,
            ) -> LeibnizResult<[f64; 6]> {
                MockSpice.spkezr(target, et, frame, abcorr, observer)
            }
        }

        let spice = EphemerisOnlySpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let earth = BodyRegistryKey::from_static("earth");
        let scenario = ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(0.0),
            Some(earth.clone()),
            vec![earth.clone()],
            vec![PerturbationSpec::ZonalGravity(GravityPerturbationDecl {
                body: earth,
                degree: 2,
            })],
        )
        .expect("zonal scenario should build");

        let error = resolve_environment(&scenario, &[0.0, 600.0], &ctx)
            .expect_err("zonal gravity must not fall back to catalog pole metadata");

        assert!(error.to_string().contains("frame-transform capability"));
    }

    #[test]
    fn resolve_environment_preserves_unavailable_catalog_soi_as_none() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let sun = BodyRegistryKey::from_static("sun");
        let ceres = BodyRegistryKey::from_static("ceres");
        let scenario = ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(0.0),
            Some(sun.clone()),
            vec![sun, ceres.clone()],
            Vec::new(),
        )
        .expect("Ceres scenario should build");

        let env = resolve_environment(&scenario, &[0.0, 600.0], &ctx)
            .expect("optional Ceres SOI metadata must not block environment resolution");

        assert_eq!(env.soi_radius_km(&ceres), None);
    }
}
