use std::sync::Arc;

use super::{
    ProviderBundleSpec, ProviderKey, SampledRotationProviderSpec, SampledVectorProviderSpec,
    runtime::ProviderCacheStats,
};
use crate::{
    bodies::CelestialBody,
    context::Context,
    dynamics::{
        NBodyEphemerisData, build_nbody_ephemeris_from_registry,
        cache::{CachePolicy, CacheScope},
        perturbations::{
            PerturbationConfig, ephemeris::EphemerisProvider, rotation::RotationProvider,
        },
    },
    errors::{LeibnizError, LeibnizResult},
    scenario::{DynamicsSpec, GravityModel, PerturbationSpec, ScenarioSpec},
};

const SPICE_PROVIDER_SAMPLES: usize = 200;
const N_BODY_MIN_SAMPLES: usize = 256;
const N_BODY_MAX_SAMPLES: usize = 8192;
const N_BODY_SAMPLES_PER_DAY: f64 = 1.0;
const SUN_CACHE_ID: &str = "cache.providers.sun";
const CENTRAL_BODY_CACHE_ID: &str = "cache.providers.central_body";
const ROTATION_CACHE_ID: &str = "cache.providers.rotation";

#[derive(Debug, Clone, Default)]
pub enum ResolvedDynamicsData {
    #[default]
    None,
    TwoBody {
        mu: f64,
    },
    NBody(NBodyEphemerisData),
    Cr3bp {
        mass_ratio: Option<f64>,
    },
}

#[derive(Clone, Default)]
pub struct ResolvedEnvironment {
    dynamics: ResolvedDynamicsData,
    central_body: Option<CelestialBody>,
    sun_provider: Option<Arc<EphemerisProvider>>,
    central_body_provider: Option<Arc<EphemerisProvider>>,
    central_body_rotation: Option<Arc<RotationProvider>>,
}

#[derive(Debug, Clone, Copy, Default)]
struct PerturbationRequirements {
    sun: bool,
    central_body: bool,
    rotation: bool,
}

impl ResolvedEnvironment {
    pub fn empty() -> Self {
        Self::default()
    }

    pub fn with_legacy_bundle(bundle: &ProviderBundleSpec) -> LeibnizResult<Self> {
        Self::from_legacy_bundle(bundle)
    }

    pub fn from_legacy_bundle(bundle: &ProviderBundleSpec) -> LeibnizResult<Self> {
        Ok(Self {
            dynamics: ResolvedDynamicsData::None,
            central_body: None,
            sun_provider: bundle
                .vector(ProviderKey::Sun)
                .map(|spec| build_vector_from_spec(spec, SUN_CACHE_ID))
                .transpose()?,
            central_body_provider: bundle
                .vector(ProviderKey::CentralBody)
                .map(|spec| build_vector_from_spec(spec, CENTRAL_BODY_CACHE_ID))
                .transpose()?,
            central_body_rotation: bundle
                .rotation()
                .map(|spec| build_rotation_from_spec(spec, ROTATION_CACHE_ID))
                .transpose()?,
        })
    }

    pub fn dynamics(&self) -> &ResolvedDynamicsData {
        &self.dynamics
    }

    pub fn nbody_ephemeris(&self) -> Option<&NBodyEphemerisData> {
        match &self.dynamics {
            ResolvedDynamicsData::NBody(data) => Some(data),
            _ => None,
        }
    }

    pub fn central_body(&self) -> Option<&CelestialBody> {
        self.central_body.as_ref()
    }

    pub fn sun_provider(&self) -> Option<Arc<EphemerisProvider>> {
        self.sun_provider.clone()
    }

    pub fn central_body_provider(&self) -> Option<Arc<EphemerisProvider>> {
        self.central_body_provider.clone()
    }

    pub fn central_body_rotation(&self) -> Option<Arc<RotationProvider>> {
        self.central_body_rotation.clone()
    }

    pub fn validate_perturbations(&self, configs: &[PerturbationConfig]) -> LeibnizResult<()> {
        for config in configs {
            match config {
                PerturbationConfig::Srp { .. } if self.sun_provider.is_none() => {
                    return Err(LeibnizError::validation(
                        "perturbations require a resolved sun provider",
                    ));
                }
                PerturbationConfig::Egm2008 { .. } if self.central_body_rotation.is_none() => {
                    return Err(LeibnizError::validation(
                        "perturbations require a resolved central-body rotation provider",
                    ));
                }
                _ => {}
            }
        }
        Ok(())
    }

    pub fn cache_stats(&self) -> ProviderCacheStats {
        ProviderCacheStats {
            sun: self
                .sun_provider
                .as_ref()
                .map(|provider| provider.cache_stats()),
            central_body: self
                .central_body_provider
                .as_ref()
                .map(|provider| provider.cache_stats()),
            rotation: self
                .central_body_rotation
                .as_ref()
                .map(|provider| provider.cache_stats()),
        }
    }
}

pub fn resolve_environment(
    scenario: &ScenarioSpec,
    t_eval: &[f64],
    ctx: &Context<'_>,
) -> LeibnizResult<ResolvedEnvironment> {
    let central_body = resolve_central_body(scenario, ctx)?;
    let requirements = PerturbationRequirements::from_specs(&scenario.perturbations);
    let dynamics = resolve_dynamics_data(scenario, t_eval, ctx)?;

    let (sun_provider, central_body_provider) = match (&dynamics, requirements.needs_vectors()) {
        (ResolvedDynamicsData::NBody(data), true) => {
            resolve_nbody_vector_handles(data, requirements, t_eval)?
        }
        (_, true) => resolve_spice_vector_handles(
            central_body.as_ref(),
            scenario.epoch_et,
            t_eval,
            requirements,
            ctx,
        )?,
        _ => (None, None),
    };

    let central_body_rotation = if requirements.rotation {
        build_rotation_provider(central_body.as_ref(), scenario.epoch_et, t_eval, ctx)?
    } else {
        None
    };

    Ok(ResolvedEnvironment {
        dynamics,
        central_body,
        sun_provider,
        central_body_provider,
        central_body_rotation,
    })
}

fn resolve_dynamics_data(
    scenario: &ScenarioSpec,
    t_eval: &[f64],
    ctx: &Context<'_>,
) -> LeibnizResult<ResolvedDynamicsData> {
    match &scenario.dynamics {
        DynamicsSpec::TwoBody { mu } => Ok(ResolvedDynamicsData::TwoBody { mu: mu.raw() }),
        DynamicsSpec::Cr3bp { mu, .. } => Ok(ResolvedDynamicsData::Cr3bp {
            mass_ratio: mu.map(|value| value.raw()),
        }),
        DynamicsSpec::Custom { .. } => Ok(ResolvedDynamicsData::None),
        DynamicsSpec::NBody => {
            let body_names: Vec<&str> =
                scenario.body_ids.iter().map(|body| body.as_str()).collect();
            let central_body = scenario
                .central_body
                .as_ref()
                .expect("n-body scenario validation guarantees central_body");
            let epoch_et = scenario
                .epoch_et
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
    let Some(body_id) = scenario.central_body.as_ref() else {
        return Ok(None);
    };
    let body = ctx.bodies().get(body_id.as_str()).ok_or_else(|| {
        LeibnizError::validation(format!("unknown central body '{}'", body_id.as_str()))
    })?;
    Ok(Some(body.clone()))
}

fn resolve_spice_vector_handles(
    central_body: Option<&CelestialBody>,
    epoch_et: Option<f64>,
    t_eval: &[f64],
    requirements: PerturbationRequirements,
    ctx: &Context<'_>,
) -> LeibnizResult<(
    Option<Arc<EphemerisProvider>>,
    Option<Arc<EphemerisProvider>>,
)> {
    if !requirements.needs_vectors() || t_eval.is_empty() {
        return Ok((None, None));
    }
    let Some(central_body) = central_body else {
        return Ok((None, None));
    };
    let Some(epoch_et) = epoch_et else {
        return Ok((None, None));
    };

    let sample_times_rel = sample_times(t_eval[0], *t_eval.last().expect("t_eval is not empty"));
    let sample_times_abs: Vec<f64> = sample_times_rel.iter().map(|&t| epoch_et + t).collect();
    let times = Arc::<[f64]>::from(sample_times_rel);

    let central_is_sun = central_body.naif_id == 10;
    let sun_provider = if requirements.sun {
        let positions = if central_is_sun {
            Arc::<[f64]>::from(vec![0.0; times.len() * 3])
        } else {
            let states = ctx.spice().spkezr_batch(
                "10",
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
        Some(Arc::new(EphemerisProvider::new_with_offset_and_policy(
            positions,
            times.clone(),
            0,
            CachePolicy::exact_time(SUN_CACHE_ID, CacheScope::Propagation),
        )?))
    } else {
        None
    };

    let central_body_provider = if requirements.central_body {
        Some(Arc::new(EphemerisProvider::new_with_offset_and_policy(
            Arc::<[f64]>::from(vec![0.0; times.len() * 3]),
            times,
            0,
            CachePolicy::exact_time(CENTRAL_BODY_CACHE_ID, CacheScope::Propagation),
        )?))
    } else {
        None
    };

    Ok((sun_provider, central_body_provider))
}

fn resolve_nbody_vector_handles(
    data: &NBodyEphemerisData,
    requirements: PerturbationRequirements,
    t_eval: &[f64],
) -> LeibnizResult<(
    Option<Arc<EphemerisProvider>>,
    Option<Arc<EphemerisProvider>>,
)> {
    if !requirements.needs_vectors() || t_eval.is_empty() {
        return Ok((None, None));
    }

    let positions = Arc::<[f64]>::from(data.all_positions_flat.clone());
    let times = Arc::<[f64]>::from(data.sample_times_rel.clone());
    let n_samples = data.sample_times_rel.len();

    let sun_provider = if requirements.sun {
        data.sun_body_index
            .map(|body_index| {
                Ok::<_, LeibnizError>(Arc::new(EphemerisProvider::new_with_offset_and_policy(
                    positions.clone(),
                    times.clone(),
                    body_index * n_samples * 3,
                    CachePolicy::exact_time(SUN_CACHE_ID, CacheScope::Propagation),
                )?))
            })
            .transpose()?
    } else {
        None
    };

    let central_body_provider = if requirements.central_body {
        data.central_body_index
            .map(|body_index| {
                Ok::<_, LeibnizError>(Arc::new(EphemerisProvider::new_with_offset_and_policy(
                    positions.clone(),
                    times.clone(),
                    body_index * n_samples * 3,
                    CachePolicy::exact_time(CENTRAL_BODY_CACHE_ID, CacheScope::Propagation),
                )?))
            })
            .transpose()?
    } else {
        None
    };

    Ok((sun_provider, central_body_provider))
}

fn build_rotation_provider(
    central_body: Option<&CelestialBody>,
    epoch_et: Option<f64>,
    t_eval: &[f64],
    ctx: &Context<'_>,
) -> LeibnizResult<Option<Arc<RotationProvider>>> {
    if t_eval.is_empty() {
        return Ok(None);
    }
    let Some(central_body) = central_body else {
        return Ok(None);
    };
    let Some(epoch_et) = epoch_et else {
        return Ok(None);
    };

    let sample_times_rel = sample_times(t_eval[0], *t_eval.last().expect("t_eval is not empty"));
    let sample_times_abs: Vec<f64> = sample_times_rel.iter().map(|&t| epoch_et + t).collect();
    let fixed_frame = ctx
        .spice()
        .validate_body_fixed_frame(&central_body.key)
        .unwrap_or_else(|_| format!("IAU_{}", central_body.key.to_ascii_uppercase()));
    let matrices = ctx
        .spice()
        .pxform_batch("ECLIPJ2000", &fixed_frame, &sample_times_abs)?;
    let mut flat = Vec::with_capacity(matrices.len() * 9);
    for matrix in matrices {
        for row in matrix {
            flat.extend_from_slice(&row);
        }
    }

    Ok(Some(Arc::new(RotationProvider::new_sampled_with_policy(
        Arc::<[f64]>::from(flat),
        Arc::<[f64]>::from(sample_times_rel),
        CachePolicy::exact_time(ROTATION_CACHE_ID, CacheScope::Propagation),
    )?)))
}

fn build_vector_from_spec(
    spec: &SampledVectorProviderSpec,
    cache_id: &'static str,
) -> LeibnizResult<Arc<EphemerisProvider>> {
    Ok(Arc::new(EphemerisProvider::from_spec(
        spec,
        CachePolicy::exact_time(cache_id, CacheScope::Propagation),
    )?))
}

fn build_rotation_from_spec(
    spec: &SampledRotationProviderSpec,
    cache_id: &'static str,
) -> LeibnizResult<Arc<RotationProvider>> {
    Ok(Arc::new(RotationProvider::from_spec(
        spec,
        CachePolicy::exact_time(cache_id, CacheScope::Propagation),
    )?))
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
    fn from_specs(specs: &[PerturbationSpec]) -> Self {
        let mut requirements = Self::default();
        for spec in specs {
            match spec {
                PerturbationSpec::Srp(_) => {
                    requirements.sun = true;
                    requirements.central_body = true;
                }
                PerturbationSpec::Drag(_) => {
                    requirements.central_body = true;
                    requirements.rotation = true;
                }
                PerturbationSpec::Gravity(spec) => {
                    requirements.central_body = true;
                    if matches!(spec.model, GravityModel::Egm2008 { .. }) {
                        requirements.rotation = true;
                    }
                }
            }
        }
        requirements
    }

    fn needs_vectors(self) -> bool {
        self.sun || self.central_body
    }
}

#[cfg(test)]
mod tests {
    use super::resolve_environment;
    use crate::{
        bodies::BodyRegistry,
        context::Context,
        errors::{LeibnizError, LeibnizResult},
        scenario::{BodyId, DynamicsSpec, PerturbationSpec, ScenarioSpec, SrpPerturbationSpec},
        spice::SpiceBackend,
        units::{BodyRadiusKm, GravParam},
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

    fn srp_two_body_scenario() -> ScenarioSpec {
        ScenarioSpec::new(
            DynamicsSpec::TwoBody {
                mu: GravParam::new(398600.4418),
            },
            "J2000",
            Some(0.0),
            Some(BodyId::new("earth").expect("body id should build")),
            vec![BodyId::new("earth").expect("body id should build")],
            vec![PerturbationSpec::Srp(SrpPerturbationSpec {
                body: BodyId::new("earth").expect("body id should build"),
                occulting_body_radius_km: BodyRadiusKm::new(6378.137),
                sun_radius_km: BodyRadiusKm::new(695700.0),
                eclipse_model: crate::dynamics::perturbations::srp::EclipseModel::Conical,
            })],
        )
        .expect("scenario should build")
    }

    fn srp_nbody_scenario() -> ScenarioSpec {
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
            vec![PerturbationSpec::Srp(SrpPerturbationSpec {
                body: BodyId::new("earth").expect("body id should build"),
                occulting_body_radius_km: BodyRadiusKm::new(6378.137),
                sun_radius_km: BodyRadiusKm::new(695700.0),
                eclipse_model: crate::dynamics::perturbations::srp::EclipseModel::Conical,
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
}
