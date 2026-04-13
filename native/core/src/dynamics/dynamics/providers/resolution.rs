use std::{
    collections::{HashMap, HashSet},
    sync::Arc,
};

use super::runtime::ProviderCacheStats;
use crate::{
    dynamics::dynamics::{
        Cr3bpScaling, ModelSpec, NBodyEphemerisData, build_n_body_model_spec,
        build_nbody_ephemeris_from_registry,
        cache::{CachePolicy, CacheScope},
        perturbations::{
            DragConfig, PerturbationConfig, drag::omega_from_pole, ephemeris::EphemerisProvider,
            rotation::RotationProvider,
        },
    },
    environment::{atmosphere::AtmosphereConfig, bodies::CelestialBody},
    math::numerics::cmp::{
        eq_f64, eq_f64_array, eq_f64_array7, eq_f64_slice, eq_optional_arc_slice,
    },
    mission::{
        scenario::{AtmosphereModelId, BodyId, DynamicsSpec, PerturbationSpec, ScenarioSpec},
        spacecraft::Spacecraft,
    },
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
        units::{AngleDeg, AreaM2, BodyRadiusKm, GravParam},
    },
};

const SPICE_PROVIDER_SAMPLES: usize = 200;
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
    None,
    TwoBody {
        mu: f64,
    },
    NBody(NBodyEphemerisData),
    Cr3bp {
        mass_ratio: f64,
        scaling: Option<Cr3bpScaling>,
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
            eq_f64(lhs.f107, rhs.f107)
                && eq_f64(lhs.f107a, rhs.f107a)
                && eq_f64(lhs.ap, rhs.ap)
                && match (&lhs.ap_history, &rhs.ap_history) {
                    (Some(lhs), Some(rhs)) => eq_f64_array7(lhs, rhs),
                    (None, None) => true,
                    _ => false,
                }
                && eq_f64(lhs.epoch_day, rhs.epoch_day)
                && eq_f64(lhs.epoch_utsec, rhs.epoch_utsec)
                && eq_optional_arc_slice(
                    lhs.weather_sample_times.as_deref(),
                    rhs.weather_sample_times.as_deref(),
                )
                && eq_optional_arc_slice(lhs.f107_series.as_deref(), rhs.f107_series.as_deref())
                && eq_optional_arc_slice(lhs.f107a_series.as_deref(), rhs.f107a_series.as_deref())
                && eq_optional_arc_slice(
                    lhs.ap_series_flat.as_deref(),
                    rhs.ap_series_flat.as_deref(),
                )
                && lhs.allow_fallback == rhs.allow_fallback
                && eq_exponential_atmosphere(&lhs.fallback, &rhs.fallback)
        }
        _ => false,
    }
}

#[derive(Debug, Clone)]
pub(crate) enum GravityModel {
    Zonal {
        j_coeffs: Vec<f64>,
        pole_ra: AngleDeg,
        pole_dec: AngleDeg,
    },
    Egm2008 {
        coefficients_file: String,
        degree: usize,
        order: usize,
    },
}

impl PartialEq for GravityModel {
    fn eq(&self, other: &Self) -> bool {
        match (self, other) {
            (
                Self::Zonal {
                    j_coeffs: lhs_j_coeffs,
                    pole_ra: lhs_pole_ra,
                    pole_dec: lhs_pole_dec,
                },
                Self::Zonal {
                    j_coeffs: rhs_j_coeffs,
                    pole_ra: rhs_pole_ra,
                    pole_dec: rhs_pole_dec,
                },
            ) => {
                eq_f64_slice(lhs_j_coeffs, rhs_j_coeffs)
                    && eq_f64(lhs_pole_ra.raw(), rhs_pole_ra.raw())
                    && eq_f64(lhs_pole_dec.raw(), rhs_pole_dec.raw())
            }
            (
                Self::Egm2008 {
                    coefficients_file: lhs_coefficients_file,
                    degree: lhs_degree,
                    order: lhs_order,
                },
                Self::Egm2008 {
                    coefficients_file: rhs_coefficients_file,
                    degree: rhs_degree,
                    order: rhs_order,
                },
            ) => {
                lhs_coefficients_file == rhs_coefficients_file
                    && lhs_degree == rhs_degree
                    && lhs_order == rhs_order
            }
            _ => false,
        }
    }
}

impl Eq for GravityModel {}

#[derive(Debug, Clone)]
pub(crate) struct GravityPerturbationSpec {
    body: BodyId,
    body_mu: GravParam,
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
    pub(crate) fn body_id(&self) -> &BodyId {
        &self.body
    }
}

#[derive(Debug, Clone)]
pub(crate) struct DragPerturbationSpec {
    body: BodyId,
    body_radius_km: BodyRadiusKm,
    omega: [f64; 3],
    atmosphere: AtmosphereConfig,
}

impl PartialEq for DragPerturbationSpec {
    fn eq(&self, other: &Self) -> bool {
        self.body == other.body
            && eq_f64(self.body_radius_km.raw(), other.body_radius_km.raw())
            && eq_f64_array(&self.omega, &other.omega)
            && eq_atmosphere(&self.atmosphere, &other.atmosphere)
    }
}

impl Eq for DragPerturbationSpec {}

impl DragPerturbationSpec {
    pub(crate) fn body_id(&self) -> &BodyId {
        &self.body
    }
}

#[derive(Debug, Clone)]
pub(crate) struct SrpPerturbationSpec {
    body: BodyId,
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
    pub(crate) fn body_id(&self) -> &BodyId {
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
    fn body_id(&self) -> &BodyId {
        match self {
            Self::Gravity(spec) => &spec.body,
            Self::Drag(spec) => &spec.body,
            Self::Srp(spec) => &spec.body,
        }
    }

    fn to_config(&self, spacecraft: &Spacecraft) -> PerturbationConfig {
        match self {
            Self::Gravity(spec) => match &spec.model {
                GravityModel::Zonal {
                    j_coeffs,
                    pole_ra,
                    pole_dec,
                } => PerturbationConfig::ZonalHarmonics {
                    body: spec.body.clone(),
                    body_mu: spec.body_mu,
                    body_radius: spec.body_radius,
                    j_coeffs: j_coeffs.clone(),
                    pole_ra: *pole_ra,
                    pole_dec: *pole_dec,
                },
                GravityModel::Egm2008 {
                    coefficients_file,
                    degree,
                    order,
                } => PerturbationConfig::resolved_egm2008(
                    spec.body.clone(),
                    spec.body_mu,
                    spec.body_radius,
                    coefficients_file.clone(),
                    *degree,
                    *order,
                ),
            },
            Self::Drag(spec) => PerturbationConfig::Drag {
                body: spec.body.clone(),
                drag: DragConfig {
                    cd: spacecraft.physical().cd(),
                    area_m2: AreaM2::new(spacecraft.physical().area_m2()),
                    body_radius_km: spec.body_radius_km,
                    omega: spec.omega,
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
    soi_radius_km: f64,
}

struct ResolvedEnvironmentData {
    dynamics: ResolvedDynamicsData,
    central_body_id: Option<BodyId>,
    central_body: Option<CelestialBody>,
    perturbations: Vec<ResolvedPerturbationSpec>,
    body_order: Vec<BodyId>,
    resolved_bodies: HashMap<BodyId, ResolvedBodyInfo>,
    body_providers: HashMap<BodyId, Arc<EphemerisProvider>>,
    rotation_providers: HashMap<BodyId, Arc<RotationProvider>>,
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
    vector_bodies: HashSet<BodyId>,
    rotation_bodies: HashSet<BodyId>,
}

#[derive(Clone, Default)]
pub(crate) struct EnvironmentResolutionRequirements {
    vector_bodies: HashSet<BodyId>,
    rotation_bodies: HashSet<BodyId>,
    egm_path_resolver: Option<Arc<dyn super::egm::EgmPathResolver>>,
}

impl std::fmt::Debug for EnvironmentResolutionRequirements {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("EnvironmentResolutionRequirements")
            .field("vector_bodies", &self.vector_bodies)
            .field("rotation_bodies", &self.rotation_bodies)
            .field(
                "egm_path_resolver",
                &self.egm_path_resolver.as_ref().map(|_| ".."),
            )
            .finish()
    }
}

impl EnvironmentResolutionRequirements {
    pub(crate) fn with_vector_body(mut self, body_id: &BodyId) -> Self {
        self.vector_bodies.insert(body_id.clone());
        self
    }

    pub(crate) fn with_rotation_body(mut self, body_id: &BodyId) -> Self {
        self.vector_bodies.insert(body_id.clone());
        self.rotation_bodies.insert(body_id.clone());
        self
    }

    pub(crate) fn vector_bodies(&self) -> &HashSet<BodyId> {
        &self.vector_bodies
    }

    pub(crate) fn rotation_bodies(&self) -> &HashSet<BodyId> {
        &self.rotation_bodies
    }

    pub(crate) fn with_egm_resolver(
        mut self,
        resolver: Arc<dyn super::egm::EgmPathResolver>,
    ) -> Self {
        self.egm_path_resolver = Some(resolver);
        self
    }

    pub(crate) fn egm_path_resolver(&self) -> Option<&Arc<dyn super::egm::EgmPathResolver>> {
        self.egm_path_resolver.as_ref()
    }

    pub(crate) fn merge_from(&mut self, other: &Self) {
        self.vector_bodies
            .extend(other.vector_bodies.iter().cloned());
        self.rotation_bodies
            .extend(other.rotation_bodies.iter().cloned());
        if self.egm_path_resolver.is_none() {
            self.egm_path_resolver = other.egm_path_resolver.clone();
        }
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
                BodyId::new("sun").expect("static body ids should always be valid"),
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
                    soi_radius_km: 0.0,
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

    fn new_with_handles(
        dynamics: ResolvedDynamicsData,
        central_body_id: Option<BodyId>,
        central_body: Option<CelestialBody>,
        perturbations: Vec<ResolvedPerturbationSpec>,
        body_order: Vec<BodyId>,
        resolved_bodies: HashMap<BodyId, ResolvedBodyInfo>,
        body_providers: HashMap<BodyId, Arc<EphemerisProvider>>,
        rotation_providers: HashMap<BodyId, Arc<RotationProvider>>,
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

    pub(crate) fn dynamics(&self) -> &ResolvedDynamicsData {
        &self.inner.dynamics
    }

    pub(crate) fn nbody_ephemeris(&self) -> Option<&NBodyEphemerisData> {
        match &self.inner.dynamics {
            ResolvedDynamicsData::NBody(data) => Some(data),
            _ => None,
        }
    }

    pub(crate) fn central_body(&self) -> Option<&CelestialBody> {
        self.inner.central_body.as_ref()
    }

    pub(crate) fn central_body_id(&self) -> Option<&BodyId> {
        self.inner.central_body_id.as_ref()
    }

    pub(crate) fn body_order(&self) -> &[BodyId] {
        &self.inner.body_order
    }

    pub(crate) fn resolved_body(&self, body_id: &BodyId) -> Option<&CelestialBody> {
        self.inner
            .resolved_bodies
            .get(body_id)
            .map(|info| &info.body)
    }

    pub(crate) fn resolved_body_by_name(&self, name: &str) -> Option<&CelestialBody> {
        self.inner
            .resolved_bodies
            .iter()
            .find(|(body_id, _)| body_id.as_str().eq_ignore_ascii_case(name))
            .map(|(_, info)| &info.body)
    }

    pub(crate) fn soi_radius_km(&self, body_id: &BodyId) -> Option<f64> {
        self.inner
            .resolved_bodies
            .get(body_id)
            .map(|info| info.soi_radius_km)
    }

    pub(crate) fn soi_radius_km_by_name(&self, name: &str) -> Option<f64> {
        self.inner
            .resolved_bodies
            .iter()
            .find(|(body_id, _)| body_id.as_str().eq_ignore_ascii_case(name))
            .map(|(_, info)| info.soi_radius_km)
    }

    pub(crate) fn resolved_perturbation_specs(&self) -> &[ResolvedPerturbationSpec] {
        &self.inner.perturbations
    }

    pub(crate) fn perturbation_configs(
        &self,
        spacecraft: &crate::mission::spacecraft::Spacecraft,
    ) -> Vec<PerturbationConfig> {
        self.inner
            .perturbations
            .iter()
            .map(|perturbation| perturbation.to_config(spacecraft))
            .collect()
    }

    pub(crate) fn body_provider(&self, body: &BodyId) -> Option<&Arc<EphemerisProvider>> {
        self.inner.body_providers.get(body)
    }

    pub(crate) fn body_provider_by_name(&self, name: &str) -> Option<&Arc<EphemerisProvider>> {
        self.inner
            .body_providers
            .iter()
            .find(|(body_id, _)| body_id.as_str().eq_ignore_ascii_case(name))
            .map(|(_, provider)| provider)
    }

    pub(crate) fn body_id_by_name(&self, name: &str) -> Option<&BodyId> {
        self.inner
            .resolved_bodies
            .keys()
            .find(|body_id| body_id.as_str().eq_ignore_ascii_case(name))
            .or_else(|| {
                self.inner
                    .body_providers
                    .keys()
                    .find(|body_id| body_id.as_str().eq_ignore_ascii_case(name))
            })
            .or_else(|| {
                self.inner
                    .rotation_providers
                    .keys()
                    .find(|body_id| body_id.as_str().eq_ignore_ascii_case(name))
            })
    }

    pub(crate) fn rotation_provider(&self, body: &BodyId) -> Option<&Arc<RotationProvider>> {
        self.inner.rotation_providers.get(body)
    }

    pub(crate) fn rotation_provider_by_name(&self, name: &str) -> Option<&Arc<RotationProvider>> {
        self.inner
            .rotation_providers
            .iter()
            .find(|(body_id, _)| body_id.as_str().eq_ignore_ascii_case(name))
            .map(|(_, provider)| provider)
    }

    pub(crate) fn sun_provider(&self) -> Option<&Arc<EphemerisProvider>> {
        self.provider_for_name("sun")
    }

    pub(crate) fn central_body_provider(&self) -> Option<&Arc<EphemerisProvider>> {
        self.inner
            .central_body_id
            .as_ref()
            .and_then(|body_id| self.inner.body_providers.get(body_id))
    }

    pub(crate) fn central_body_rotation(&self) -> Option<&Arc<RotationProvider>> {
        self.inner
            .central_body_id
            .as_ref()
            .and_then(|body_id| self.inner.rotation_providers.get(body_id))
    }

    pub(crate) fn validate_perturbations(
        &self,
        configs: &[PerturbationConfig],
    ) -> LeibnizResult<()> {
        for config in configs {
            match config {
                PerturbationConfig::Srp { .. } if self.sun_provider().is_none() => {
                    return Err(LeibnizError::validation(
                        "perturbations require a resolved sun provider",
                    ));
                }
                PerturbationConfig::ZonalHarmonics { body, .. }
                | PerturbationConfig::Drag { body, .. }
                | PerturbationConfig::Egm2008 { body, .. }
                    if self.body_provider(body).is_none() =>
                {
                    return Err(LeibnizError::validation(format!(
                        "perturbations require a resolved provider for body '{}'",
                        body.as_str()
                    )));
                }
                PerturbationConfig::Drag { body, .. }
                | PerturbationConfig::Egm2008 { body, .. }
                    if self.rotation_provider(body).is_none() =>
                {
                    return Err(LeibnizError::validation(
                        "perturbations require a resolved body rotation provider",
                    ));
                }
                PerturbationConfig::Srp { occulting_body, .. }
                    if self.body_provider(occulting_body).is_none() =>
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

    pub(crate) fn cache_stats(&self) -> ProviderCacheStats {
        ProviderCacheStats {
            sun: self.sun_provider().map(|provider| provider.cache_stats()),
            central_body: self
                .central_body_provider()
                .map(|provider| provider.cache_stats()),
            rotation: self
                .central_body_rotation()
                .map(|provider| provider.cache_stats()),
        }
    }

    fn provider_for_name(&self, name: &str) -> Option<&Arc<EphemerisProvider>> {
        self.inner
            .body_providers
            .iter()
            .find(|(body_id, _)| body_id.as_str() == name)
            .map(|(_, provider)| provider)
    }

    pub(crate) fn validate_addressable_body(
        &self,
        body_id: &BodyId,
        label: &str,
    ) -> LeibnizResult<()> {
        if self.resolved_body(body_id).is_none() {
            return Err(LeibnizError::validation(format!(
                "{label} '{}' is missing resolved body metadata",
                body_id.as_str()
            )));
        }
        if self.body_provider(body_id).is_none() {
            return Err(LeibnizError::validation(format!(
                "{label} '{}' is missing a resolved ephemeris provider",
                body_id.as_str()
            )));
        }
        Ok(())
    }

    pub(crate) fn validate_resolved_body_metadata(
        &self,
        body_id: &BodyId,
        label: &str,
    ) -> LeibnizResult<()> {
        if self.resolved_body(body_id).is_none() {
            return Err(LeibnizError::validation(format!(
                "{label} '{}' is missing resolved body metadata",
                body_id.as_str()
            )));
        }
        Ok(())
    }

    fn validate_complete_for_scenario(
        &self,
        scenario: &ScenarioSpec,
        requirements: &EnvironmentResolutionRequirements,
    ) -> LeibnizResult<()> {
        super::validation::validate_body_order(scenario, self)?;
        super::validation::validate_scenario_bodies(scenario, self)?;
        super::validation::validate_requirements(requirements, self)?;
        super::validation::validate_perturbations(self.resolved_perturbation_specs(), self)?;
        super::validation::validate_dynamics(self.dynamics(), scenario)?;
        Ok(())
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

    fn central_body_id(&self) -> Option<&BodyId> {
        self.inner.central_body_id.as_ref()
    }

    fn body_order(&self) -> &[BodyId] {
        &self.inner.body_order
    }

    fn resolved_body(&self, id: &BodyId) -> Option<&CelestialBody> {
        self.inner.resolved_bodies.get(id).map(|info| &info.body)
    }

    fn resolved_body_by_name(&self, name: &str) -> Option<&CelestialBody> {
        self.inner
            .resolved_bodies
            .iter()
            .find(|(body_id, _)| body_id.as_str().eq_ignore_ascii_case(name))
            .map(|(_, info)| &info.body)
    }

    fn body_id_by_name(&self, name: &str) -> Option<&BodyId> {
        self.inner
            .resolved_bodies
            .keys()
            .find(|body_id| body_id.as_str().eq_ignore_ascii_case(name))
            .or_else(|| {
                self.inner
                    .body_providers
                    .keys()
                    .find(|body_id| body_id.as_str().eq_ignore_ascii_case(name))
            })
            .or_else(|| {
                self.inner
                    .rotation_providers
                    .keys()
                    .find(|body_id| body_id.as_str().eq_ignore_ascii_case(name))
            })
    }

    fn soi_radius_km(&self, id: &BodyId) -> Option<f64> {
        self.inner
            .resolved_bodies
            .get(id)
            .map(|info| info.soi_radius_km)
    }

    fn soi_radius_km_by_name(&self, name: &str) -> Option<f64> {
        self.inner
            .resolved_bodies
            .iter()
            .find(|(body_id, _)| body_id.as_str().eq_ignore_ascii_case(name))
            .map(|(_, info)| info.soi_radius_km)
    }
}

impl super::ProviderQuery for ResolvedEnvironment {
    fn body_provider(&self, id: &BodyId) -> Option<&Arc<EphemerisProvider>> {
        self.inner.body_providers.get(id)
    }

    fn body_provider_by_name(&self, name: &str) -> Option<&Arc<EphemerisProvider>> {
        self.inner
            .body_providers
            .iter()
            .find(|(body_id, _)| body_id.as_str().eq_ignore_ascii_case(name))
            .map(|(_, provider)| provider)
    }

    fn rotation_provider(&self, id: &BodyId) -> Option<&Arc<RotationProvider>> {
        self.inner.rotation_providers.get(id)
    }

    fn rotation_provider_by_name(&self, name: &str) -> Option<&Arc<RotationProvider>> {
        self.inner
            .rotation_providers
            .iter()
            .find(|(body_id, _)| body_id.as_str().eq_ignore_ascii_case(name))
            .map(|(_, provider)| provider)
    }

    fn sun_provider(&self) -> Option<&Arc<EphemerisProvider>> {
        self.provider_for_name("sun")
    }

    fn central_body_provider(&self) -> Option<&Arc<EphemerisProvider>> {
        self.inner
            .central_body_id
            .as_ref()
            .and_then(|body_id| self.inner.body_providers.get(body_id))
    }

    fn central_body_rotation(&self) -> Option<&Arc<RotationProvider>> {
        self.inner
            .central_body_id
            .as_ref()
            .and_then(|body_id| self.inner.rotation_providers.get(body_id))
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
    fn cache_stats(&self) -> ProviderCacheStats {
        ProviderCacheStats {
            sun: self.sun_provider().map(|provider| provider.cache_stats()),
            central_body: self
                .central_body_provider()
                .map(|provider| provider.cache_stats()),
            rotation: self
                .central_body_rotation()
                .map(|provider| provider.cache_stats()),
        }
    }
}

impl ResolvedDynamicsData {
    pub(crate) fn to_model_spec(&self) -> LeibnizResult<ModelSpec> {
        match self {
            Self::None => Err(LeibnizError::runtime(
                "resolved environment contains unresolved dynamics data",
            )),
            Self::TwoBody { mu } => Ok(ModelSpec::TwoBody {
                mu: GravParam::new(*mu),
            }),
            Self::Cr3bp {
                mass_ratio,
                scaling,
            } => Ok(ModelSpec::Cr3bp {
                mu: GravParam::new(*mass_ratio),
                scaling: *scaling,
            }),
            Self::NBody(data) => build_n_body_model_spec(
                data.central_mu,
                data.third_body_mus.clone(),
                Arc::<[f64]>::from(data.third_body_positions_flat.clone()),
                Arc::<[f64]>::from(data.sample_times_rel.clone()),
            ),
        }
    }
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
    let central_body = resolve_central_body(scenario, ctx)?;
    let central_body_id = scenario.central_body().cloned();
    let perturbation_requirements = PerturbationRequirements::from_scenario(scenario, requirements);
    validate_resolution_epoch(scenario, &perturbation_requirements)?;
    let resolved_bodies = resolve_required_bodies(scenario, &perturbation_requirements, ctx)?;
    let dynamics = resolve_dynamics_data(scenario, t_eval, ctx)?;
    let perturbations = resolve_perturbations(
        scenario.perturbations(),
        ctx,
        requirements.egm_path_resolver(),
    )?;

    let body_providers = match (&dynamics, perturbation_requirements.needs_vectors()) {
        (ResolvedDynamicsData::NBody(data), true) => resolve_nbody_body_handles(
            data,
            &perturbation_requirements,
            central_body_id.as_ref(),
            t_eval,
        )?,
        (_, true) => resolve_spice_body_handles(
            &resolved_bodies,
            central_body.as_ref(),
            scenario.epoch_et(),
            t_eval,
            central_body_id.as_ref(),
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
            scenario.epoch_et(),
            t_eval,
            central_body_id.as_ref(),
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
    environment.validate_complete_for_scenario(scenario, requirements)?;
    Ok(environment)
}

fn validate_resolution_epoch(
    scenario: &ScenarioSpec,
    requirements: &PerturbationRequirements,
) -> LeibnizResult<()> {
    let needs_epoch = match scenario.dynamics() {
        DynamicsSpec::TwoBody => requirements.needs_vectors() || requirements.needs_rotations(),
        DynamicsSpec::NBody => requirements.needs_rotations(),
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
            let body = resolve_body(central_body.as_str(), ctx)?;
            Ok(ResolvedDynamicsData::TwoBody { mu: body.mu_km3_s2 })
        }
        DynamicsSpec::Cr3bp { system } => Ok(ResolvedDynamicsData::Cr3bp {
            mass_ratio: system.mu,
            scaling: Some(Cr3bpScaling {
                l_star: system.distance_scale_km,
                t_star: system.time_scale_s(),
            }),
        }),
        DynamicsSpec::Hamiltonian { .. } => Ok(ResolvedDynamicsData::None),
        DynamicsSpec::NBody => {
            let body_names: Vec<&str> = scenario
                .body_ids()
                .iter()
                .map(|body| body.as_str())
                .collect();
            let central_body = scenario
                .central_body()
                .expect("n-body scenario validation guarantees central_body");
            let epoch_et = scenario
                .epoch_et()
                .expect("n-body scenario validation guarantees epoch_et");
            let t0 = t_eval.first().copied().unwrap_or(0.0);
            let tf = t_eval.last().copied().unwrap_or(t0);
            let ephemeris = build_nbody_ephemeris_from_registry(
                &body_names,
                central_body.as_str(),
                epoch_et,
                t0,
                tf,
                N_BODY_MIN_SAMPLES,
                N_BODY_MAX_SAMPLES,
                N_BODY_SAMPLES_PER_DAY,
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
fn central_body_id_from_body(body: Option<&CelestialBody>) -> Option<BodyId> {
    body.map(|body| BodyId::new(body.key.clone()).expect("registry body ids should be valid"))
}

fn resolve_required_bodies(
    scenario: &ScenarioSpec,
    requirements: &PerturbationRequirements,
    ctx: &Context<'_>,
) -> LeibnizResult<HashMap<BodyId, ResolvedBodyInfo>> {
    let mut bodies = HashMap::new();

    for body_id in scenario.body_ids() {
        if bodies.contains_key(body_id) {
            continue;
        }
        bodies.insert(
            body_id.clone(),
            ResolvedBodyInfo {
                body: resolve_body(body_id.as_str(), ctx)?,
                soi_radius_km: ctx.bodies().soi_km(body_id.as_str()),
            },
        );
    }

    for body_id in requirements
        .vector_bodies
        .iter()
        .chain(requirements.rotation_bodies.iter())
    {
        if bodies.contains_key(body_id) {
            continue;
        }
        bodies.insert(
            body_id.clone(),
            ResolvedBodyInfo {
                body: resolve_body(body_id.as_str(), ctx)?,
                soi_radius_km: ctx.bodies().soi_km(body_id.as_str()),
            },
        );
    }

    Ok(bodies)
}

fn resolve_perturbations(
    specs: &[PerturbationSpec],
    ctx: &Context<'_>,
    egm_resolver: Option<&Arc<dyn super::egm::EgmPathResolver>>,
) -> LeibnizResult<Vec<ResolvedPerturbationSpec>> {
    specs
        .iter()
        .map(|spec| resolve_perturbation(spec, ctx, egm_resolver))
        .collect()
}

fn resolve_perturbation(
    spec: &PerturbationSpec,
    ctx: &Context<'_>,
    egm_resolver: Option<&Arc<dyn super::egm::EgmPathResolver>>,
) -> LeibnizResult<ResolvedPerturbationSpec> {
    match spec {
        PerturbationSpec::ZonalGravity(decl) => {
            let body = resolve_body(decl.body.as_str(), ctx)?;
            let j_coeffs = zonal_coefficients(&body, decl.degree)?;
            Ok(ResolvedPerturbationSpec::Gravity(GravityPerturbationSpec {
                body: decl.body.clone(),
                body_mu: GravParam::new(body.mu_km3_s2),
                body_radius: crate::runtime::units::BodyRadiusKm::new(body.radius_km),
                model: GravityModel::Zonal {
                    j_coeffs,
                    pole_ra: crate::runtime::units::AngleDeg::new(body.physical.pole_ra_deg),
                    pole_dec: crate::runtime::units::AngleDeg::new(body.physical.pole_dec_deg),
                },
            }))
        }
        PerturbationSpec::Egm2008(decl) => {
            let body = resolve_body(decl.body.as_str(), ctx)?;
            let body_mu = GravParam::new(body.mu_km3_s2);
            let body_radius = crate::runtime::units::BodyRadiusKm::new(body.radius_km);
            let coeff_path = resolve_default_egm_coeff_path(decl.body.as_str(), egm_resolver)?;

            Ok(ResolvedPerturbationSpec::Gravity(GravityPerturbationSpec {
                body: decl.body.clone(),
                body_mu,
                body_radius,
                model: GravityModel::Egm2008 {
                    coefficients_file: coeff_path,
                    degree: decl.degree,
                    order: decl.order.unwrap_or(decl.degree),
                },
            }))
        }
        PerturbationSpec::Drag(decl) => {
            let body = resolve_body(decl.body.as_str(), ctx)?;
            let body_radius_km = crate::runtime::units::BodyRadiusKm::new(body.radius_km);
            let omega = omega_from_pole(
                body.physical.pole_ra_deg,
                body.physical.pole_dec_deg,
                body.physical.rotation_rate_rad_s,
            );
            Ok(ResolvedPerturbationSpec::Drag(DragPerturbationSpec {
                body: decl.body.clone(),
                body_radius_km,
                omega,
                atmosphere: resolve_drag_atmosphere_config(&body, decl.atmosphere_model)?,
            }))
        }
        PerturbationSpec::Srp(decl) => {
            let body = resolve_body(decl.body.as_str(), ctx)?;
            let sun = resolve_body("sun", ctx)?;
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
            150.0, 150.0, 4.0, None, 1.0, 0.0, None, None, None, None, false, fallback,
        ),
    }
}

fn resolve_body(body_id: &str, ctx: &Context<'_>) -> LeibnizResult<CelestialBody> {
    ctx.bodies()
        .get(body_id)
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

fn resolve_default_egm_coeff_path(
    body_name: &str,
    resolver: Option<&Arc<dyn super::egm::EgmPathResolver>>,
) -> LeibnizResult<String> {
    use super::egm::{EgmPathResolver, EnvVarEgmPathResolver};
    match resolver {
        Some(custom) => custom.resolve(body_name),
        None => EnvVarEgmPathResolver.resolve(body_name),
    }
}

fn resolve_spice_body_handles(
    required_bodies: &HashMap<BodyId, ResolvedBodyInfo>,
    central_body: Option<&CelestialBody>,
    epoch_et: Option<f64>,
    t_eval: &[f64],
    central_body_id: Option<&BodyId>,
    ctx: &Context<'_>,
) -> LeibnizResult<HashMap<BodyId, Arc<EphemerisProvider>>> {
    let mut providers = HashMap::new();
    if required_bodies.is_empty() || t_eval.len() == 0 {
        return Ok(providers);
    }
    let Some(central_body) = central_body else {
        return Ok(providers);
    };
    let Some(epoch_et) = epoch_et else {
        return Ok(providers);
    };

    let sample_times_rel = sample_times(t_eval[0], *t_eval.last().expect("t_eval is not empty"));
    let sample_times_abs: Vec<f64> = sample_times_rel.iter().map(|&t| epoch_et + t).collect();
    let times = Arc::<[f64]>::from(sample_times_rel);

    for (body_id, body) in required_bodies {
        let positions = if body.body.naif_id == central_body.naif_id {
            Arc::<[f64]>::from(vec![0.0; times.len() * 3])
        } else {
            let states = ctx.spice().spkezr_batch(
                &body.body.naif_id.to_string(),
                &sample_times_abs,
                "ECLIPJ2000",
                "NONE",
                &central_body.naif_id.to_string(),
            )?;
            let mut positions = Vec::with_capacity(states.len() * 3);
            for state in &states {
                positions.extend_from_slice(&state[..3]);
            }
            Arc::<[f64]>::from(positions)
        };

        providers.insert(
            body_id.clone(),
            Arc::new(EphemerisProvider::new_with_offset_and_policy(
                positions,
                times.clone(),
                0,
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
    central_body_id: Option<&BodyId>,
    t_eval: &[f64],
) -> LeibnizResult<HashMap<BodyId, Arc<EphemerisProvider>>> {
    let mut providers = HashMap::new();
    if !requirements.needs_vectors() || t_eval.len() == 0 {
        return Ok(providers);
    }

    let positions = Arc::<[f64]>::from(data.all_positions_flat.clone());
    let times = Arc::<[f64]>::from(data.sample_times_rel.clone());
    let n_samples = data.sample_times_rel.len();

    for body_id in &requirements.vector_bodies {
        let body_index = data
            .body_ids
            .iter()
            .position(|candidate| candidate == body_id.as_str())
            .ok_or_else(|| {
                LeibnizError::validation(format!(
                    "n-body environment does not contain required body '{}'",
                    body_id.as_str()
                ))
            })?;

        providers.insert(
            body_id.clone(),
            Arc::new(EphemerisProvider::new_with_offset_and_policy(
                positions.clone(),
                times.clone(),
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
    required_bodies: &HashMap<BodyId, ResolvedBodyInfo>,
    epoch_et: Option<f64>,
    t_eval: &[f64],
    central_body_id: Option<&BodyId>,
    ctx: &Context<'_>,
) -> LeibnizResult<HashMap<BodyId, Arc<RotationProvider>>> {
    let mut providers = HashMap::new();
    if required_bodies.is_empty() || t_eval.len() == 0 {
        return Ok(providers);
    }
    let Some(epoch_et) = epoch_et else {
        return Ok(providers);
    };

    let sample_times_rel = sample_times(t_eval[0], *t_eval.last().expect("t_eval is not empty"));
    let sample_times_abs: Vec<f64> = sample_times_rel.iter().map(|&t| epoch_et + t).collect();
    let times = Arc::<[f64]>::from(sample_times_rel);

    for (body_id, body) in required_bodies {
        let fixed_frame = ctx
            .spice()
            .validate_body_fixed_frame(&body.body.key)
            .unwrap_or_else(|_| format!("IAU_{}", body.body.key.to_ascii_uppercase()));
        let matrices = ctx
            .spice()
            .pxform_batch("ECLIPJ2000", &fixed_frame, &sample_times_abs)?;
        let mut flat = Vec::with_capacity(matrices.len() * 9);
        for matrix in matrices {
            for row in matrix {
                flat.extend_from_slice(&row);
            }
        }

        providers.insert(
            body_id.clone(),
            Arc::new(RotationProvider::new_sampled_with_policy(
                Arc::<[f64]>::from(flat),
                times.clone(),
                CachePolicy::exact_time(
                    rotation_cache_id(body_id, central_body_id),
                    CacheScope::Propagation,
                ),
            )?),
        );
    }

    Ok(providers)
}

fn vector_cache_id(body_id: &BodyId, central_body_id: Option<&BodyId>) -> &'static str {
    if body_id.as_str() == "sun" {
        SUN_CACHE_ID
    } else if central_body_id.is_some_and(|central| central == body_id) {
        CENTRAL_BODY_CACHE_ID
    } else {
        BODY_VECTOR_CACHE_ID
    }
}

fn rotation_cache_id(body_id: &BodyId, central_body_id: Option<&BodyId>) -> &'static str {
    if central_body_id.is_some_and(|central| central == body_id) {
        ROTATION_CACHE_ID
    } else {
        BODY_ROTATION_CACHE_ID
    }
}

fn sample_times(t0: f64, tf: f64) -> Vec<f64> {
    if SPICE_PROVIDER_SAMPLES <= 1 {
        return vec![t0];
    }
    (0..SPICE_PROVIDER_SAMPLES)
        .map(|i| t0 + (tf - t0) * (i as f64) / ((SPICE_PROVIDER_SAMPLES - 1) as f64))
        .collect()
}

impl PerturbationRequirements {
    fn from_scenario(
        scenario: &ScenarioSpec,
        extra_requirements: &EnvironmentResolutionRequirements,
    ) -> Self {
        let mut requirements = Self::default();
        let sun = BodyId::new("sun").expect("static body ids should always be valid");

        if matches!(
            scenario.dynamics(),
            DynamicsSpec::TwoBody | DynamicsSpec::NBody
        ) {
            for body_id in scenario.body_ids() {
                requirements.vector_bodies.insert(body_id.clone());
            }
        }

        for body_id in &extra_requirements.vector_bodies {
            requirements.vector_bodies.insert(body_id.clone());
        }

        for body_id in &extra_requirements.rotation_bodies {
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
                }
                PerturbationSpec::Egm2008(spec) => {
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
    use std::sync::Arc;

    use super::{
        GravityModel, ResolvedDynamicsData, ResolvedPerturbationSpec, resolve_environment,
        resolve_environment_with_requirements,
    };
    use crate::{
        dynamics::{
            cr3bp::named_system,
            dynamics::{
                ModelSpec,
                perturbations::{ephemeris::EphemerisProvider, rotation::RotationProvider},
            },
        },
        environment::{atmosphere::AtmosphereConfig, bodies::BodyRegistry, spice::SpiceBackend},
        mission::scenario::{
            AtmosphereModelId, BodyId, DragPerturbationDecl, DynamicsSpec, Egm2008PerturbationDecl,
            GravityPerturbationDecl, PerturbationSpec, ScenarioSpec, SrpPerturbationDecl,
        },
        runtime::{
            context::Context,
            errors::{LeibnizError, LeibnizResult},
            validation::Validated,
        },
    };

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

    struct MockEgmResolver {
        path: String,
    }

    impl super::super::egm::EgmPathResolver for MockEgmResolver {
        fn resolve(&self, _body_name: &str) -> LeibnizResult<String> {
            Ok(self.path.clone())
        }
    }

    fn srp_two_body_scenario() -> Validated<ScenarioSpec> {
        ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(0.0),
            Some(BodyId::new("earth").expect("body id should build")),
            vec![BodyId::new("earth").expect("body id should build")],
            vec![PerturbationSpec::Srp(SrpPerturbationDecl {
                body: BodyId::new("earth").expect("body id should build"),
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
            Some(BodyId::new("earth").expect("body id should build")),
            vec![
                BodyId::new("earth").expect("body id should build"),
                BodyId::new("moon").expect("body id should build"),
                BodyId::new("sun").expect("body id should build"),
            ],
            vec![PerturbationSpec::Srp(SrpPerturbationDecl {
                body: BodyId::new("earth").expect("body id should build"),
                eclipse_model: crate::dynamics::dynamics::perturbations::srp::EclipseModel::Conical,
            })],
        )
        .expect("scenario should build")
    }

    fn drag_non_central_two_body_scenario() -> Validated<ScenarioSpec> {
        ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(0.0),
            Some(BodyId::new("earth").expect("body id should build")),
            vec![
                BodyId::new("earth").expect("body id should build"),
                BodyId::new("mars").expect("body id should build"),
            ],
            vec![PerturbationSpec::Drag(DragPerturbationDecl {
                body: BodyId::new("mars").expect("body id should build"),
                atmosphere_model: AtmosphereModelId::Exponential,
            })],
        )
        .expect("scenario should build")
    }

    fn egm_two_body_scenario() -> Validated<ScenarioSpec> {
        ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(0.0),
            Some(BodyId::new("earth").expect("body id should build")),
            vec![BodyId::new("earth").expect("body id should build")],
            vec![PerturbationSpec::Egm2008(Egm2008PerturbationDecl {
                body: BodyId::new("earth").expect("body id should build"),
                degree: 8,
                order: Some(6),
            })],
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
        assert!(env.central_body_rotation().is_none());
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
            Some(BodyId::new("moon").expect("body id should build")),
            vec![BodyId::new("moon").expect("body id should build")],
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
                    (*mu - moon.mu_km3_s2).abs() < 1.0e-12,
                    "two-body runtime mu should come from the symbolic central body during preparation"
                );
            }
            other => panic!("expected resolved two-body dynamics, got {other:?}"),
        }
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
    fn resolve_environment_materializes_handles_for_non_central_perturbation_bodies() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let env = resolve_environment(&drag_non_central_two_body_scenario(), &[0.0, 600.0], &ctx)
            .expect("two-body environment should resolve");
        let mars = BodyId::new("mars").expect("body id should build");

        assert!(env.body_provider(&mars).is_some());
        assert!(env.rotation_provider(&mars).is_some());
        assert!(env.sun_provider().is_none());
    }

    #[test]
    fn resolve_environment_uses_injected_egm_path_resolver() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let requirements = super::EnvironmentResolutionRequirements::default().with_egm_resolver(
            Arc::new(MockEgmResolver {
                path: "mock://earth.egm".into(),
            }),
        );

        let env = resolve_environment_with_requirements(
            &egm_two_body_scenario(),
            &[0.0, 600.0],
            &ctx,
            &requirements,
        )
        .expect("mock EGM resolver should bypass default env-var resolution");

        match env
            .resolved_perturbation_specs()
            .first()
            .expect("resolved EGM perturbation should exist")
        {
            ResolvedPerturbationSpec::Gravity(spec) => match &spec.model {
                GravityModel::Egm2008 {
                    coefficients_file,
                    degree,
                    order,
                } => {
                    assert_eq!(coefficients_file, "mock://earth.egm");
                    assert_eq!(*degree, 8);
                    assert_eq!(*order, 6);
                }
                other => panic!("expected injected EGM gravity model, got {other:?}"),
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
            Some(BodyId::new("earth").expect("body id should build")),
            vec![
                BodyId::new("earth").expect("body id should build"),
                BodyId::new("moon").expect("body id should build"),
            ],
            Vec::new(),
        )
        .expect("scenario should build");

        let env = resolve_environment(&scenario, &[0.0, 600.0], &ctx)
            .expect("two-body environment should resolve");
        let earth = BodyId::new("earth").expect("body id should build");
        let moon = BodyId::new("moon").expect("body id should build");

        assert!(env.rotation_provider(&earth).is_none());
        assert!(env.rotation_provider(&moon).is_none());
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
                BodyId::new("earth").expect("body id should build"),
                BodyId::new("moon").expect("body id should build"),
            ],
            Vec::new(),
        )
        .expect("scenario should build");

        let env = resolve_environment(&scenario, &[0.0, 600.0], &ctx)
            .expect("cr3bp environment should resolve");
        let earth = BodyId::new("earth").expect("body id should build");
        let moon = BodyId::new("moon").expect("body id should build");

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
            Some(BodyId::new("earth").expect("body id should build")),
            vec![BodyId::new("earth").expect("body id should build")],
            vec![PerturbationSpec::Drag(DragPerturbationDecl {
                body: BodyId::new("earth").expect("body id should build"),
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
    fn resolve_environment_derives_nrlmsis21_drag_runtime_from_declarative_selection() {
        let spice = MockSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let scenario = ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(0.0),
            Some(BodyId::new("earth").expect("body id should build")),
            vec![BodyId::new("earth").expect("body id should build")],
            vec![PerturbationSpec::Drag(DragPerturbationDecl {
                body: BodyId::new("earth").expect("body id should build"),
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
                    assert_eq!(config.f107, 150.0);
                    assert_eq!(config.f107a, 150.0);
                    assert_eq!(config.ap, 4.0);
                    assert!(!config.allow_fallback);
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
            Some(BodyId::new("earth").expect("body id should build")),
            vec![
                BodyId::new("earth").expect("body id should build"),
                BodyId::new("mars").expect("body id should build"),
            ],
            vec![PerturbationSpec::Drag(DragPerturbationDecl {
                body: BodyId::new("mars").expect("body id should build"),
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
            Some(BodyId::new("earth").expect("body id should build")),
            vec![
                BodyId::new("earth").expect("body id should build"),
                BodyId::new("moon").expect("body id should build"),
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
        let central_body_rotation: Option<&Arc<RotationProvider>> = env.central_body_rotation();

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
        let two_body = ResolvedDynamicsData::TwoBody { mu: 398600.4418 };
        let two_body_spec = two_body
            .to_model_spec()
            .expect("two-body dynamics should convert");
        match two_body_spec {
            ModelSpec::TwoBody { mu } => assert!((mu.raw() - 398600.4418).abs() < 1.0e-12),
            _ => panic!("expected two-body model spec"),
        }

        let earth_moon = named_system("earth_moon").expect("earth_moon should resolve");
        let cr3bp = ResolvedDynamicsData::Cr3bp {
            mass_ratio: earth_moon.mu,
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
                sample_times,
            } => {
                assert!((central_mu - nbody.central_mu).abs() < 1.0e-12);
                assert_eq!(mus, nbody.third_body_mus);
                assert_eq!(
                    positions.as_ref(),
                    nbody.third_body_positions_flat.as_slice()
                );
                assert_eq!(sample_times.as_ref(), nbody.sample_times_rel.as_slice());
            }
            _ => panic!("expected n-body model spec"),
        }
    }

    #[test]
    fn resolved_dynamics_to_model_spec_rejects_unresolved_variant() {
        let err = ResolvedDynamicsData::None
            .to_model_spec()
            .expect_err("unresolved dynamics should fail conversion");
        assert!(err.to_string().contains("unresolved"));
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
            Some(BodyId::new("earth").expect("body id should build")),
            vec![BodyId::new("earth").expect("body id should build")],
            vec![PerturbationSpec::ZonalGravity(GravityPerturbationDecl {
                body: BodyId::new("earth").expect("body id should build"),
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
        let earth = bodies
            .get("earth")
            .expect("earth should exist in the default registry");

        assert!(env.central_body_provider().is_some());
        assert!(env.central_body_rotation().is_none());
        assert!(env.sun_provider().is_none());
        match perturbation {
            ResolvedPerturbationSpec::Gravity(spec) => {
                assert_eq!(spec.body.as_str(), "earth");
                assert!((spec.body_mu.raw() - 398600.435507).abs() < 1.0e-9);
                assert!((spec.body_radius.raw() - 6378.137).abs() < 1.0e-9);
                match &spec.model {
                    GravityModel::Zonal {
                        j_coeffs,
                        pole_ra,
                        pole_dec,
                    } => {
                        assert_eq!(j_coeffs.len(), 3);
                        assert!((pole_ra.raw() - earth.physical.pole_ra_deg).abs() < 1.0e-12);
                        assert!((pole_dec.raw() - earth.physical.pole_dec_deg).abs() < 1.0e-12);
                    }
                    other => panic!("expected zonal model, got {other:?}"),
                }
            }
            other => panic!("expected resolved gravity perturbation, got {other:?}"),
        }
    }
}
