use std::sync::Arc;

use super::{
    Perturbation, config::PerturbationConfig, drag, ephemeris::EphemerisProvider, gravity,
    gravity_egm2008, rotation::RotationProvider, srp,
};
use crate::{
    dynamics::dynamics::providers::ProviderQuery, mission::scenario::BodyId,
    runtime::errors::LeibnizResult,
};

/// Bundled provider references for perturbation construction.
///
/// Constructed once per body in `build()` and passed to individual
/// perturbation builders, avoiding repeated lookups against the
/// environment.
pub(crate) struct PerturbationProviders {
    pub ephemeris: Option<Arc<EphemerisProvider>>,
    pub rotation: Option<Arc<RotationProvider>>,
    pub sun: Option<Arc<EphemerisProvider>>,
    pub central_body_rotation: Option<Arc<RotationProvider>>,
}

impl PerturbationProviders {
    /// Extract providers from the resolved environment for the given body.
    pub fn from_env(env: &dyn ProviderQuery, body: &BodyId) -> Self {
        Self {
            ephemeris: env.body_provider(body).cloned(),
            rotation: env.rotation_provider(body).cloned(),
            sun: env.sun_provider().cloned(),
            central_body_rotation: env.central_body_rotation().cloned(),
        }
    }
}

pub(crate) fn build(
    config: PerturbationConfig,
    env: &dyn ProviderQuery,
) -> LeibnizResult<Box<dyn Perturbation>> {
    match config {
        PerturbationConfig::Drag {
            body,
            drag: drag_params,
            atmosphere,
        } => {
            let providers = PerturbationProviders::from_env(env, &body);
            drag::build_drag(drag_params, atmosphere, &providers)
        }
        PerturbationConfig::ZonalHarmonics {
            body,
            body_mu,
            body_radius,
            j_coeffs,
            pole_ra,
            pole_dec,
        } => {
            let providers = PerturbationProviders::from_env(env, &body);
            gravity::build_zonal(
                body_mu,
                body_radius,
                j_coeffs,
                pole_ra,
                pole_dec,
                &providers,
            )
        }
        PerturbationConfig::Egm2008 {
            body,
            body_mu,
            body_radius,
            coeff_path,
            degree,
            order,
        } => {
            let providers = PerturbationProviders::from_env(env, &body);
            gravity_egm2008::build_egm2008(
                body_mu,
                body_radius,
                coeff_path,
                degree,
                order,
                &providers,
            )
        }
        PerturbationConfig::Srp {
            occulting_body,
            cr,
            area_m2,
            occulting_body_radius_km,
            sun_radius_km,
            eclipse_model,
        } => {
            let providers = PerturbationProviders::from_env(env, &occulting_body);
            srp::build_srp(
                cr,
                area_m2,
                occulting_body_radius_km,
                sun_radius_km,
                eclipse_model,
                &providers,
            )
        }
    }
}

pub(crate) fn build_many(
    configs: &[PerturbationConfig],
    env: &dyn ProviderQuery,
) -> LeibnizResult<Vec<Box<dyn Perturbation>>> {
    configs
        .iter()
        .cloned()
        .map(|config| build(config, env))
        .collect()
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use super::build_many;
    use crate::{
        dynamics::dynamics::{
            perturbations::{PerturbationConfig, ephemeris::EphemerisProvider, srp::EclipseModel},
            providers::{ResolvedDynamicsData, ResolvedEnvironment},
        },
        environment::bodies::{BodyRegistry, CelestialBody},
        mission::scenario::BodyId,
        runtime::units::{AreaM2, BodyRadiusKm},
    };

    fn earth_body() -> CelestialBody {
        BodyRegistry::default_solar_system()
            .get("earth")
            .expect("earth should exist in the default catalog")
            .clone()
    }

    fn zero_provider() -> Arc<EphemerisProvider> {
        Arc::new(
            EphemerisProvider::new(
                Arc::<[f64]>::from(vec![0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
                Arc::<[f64]>::from(vec![0.0, 60.0]),
            )
            .expect("test provider should build"),
        )
    }

    fn srp_config() -> PerturbationConfig {
        PerturbationConfig::Srp {
            occulting_body: BodyId::new("earth").expect("body id should build"),
            cr: 1.2,
            area_m2: AreaM2::new(12.0),
            occulting_body_radius_km: BodyRadiusKm::new(6378.137),
            sun_radius_km: BodyRadiusKm::new(696_340.0),
            eclipse_model: EclipseModel::Cylindrical,
        }
    }

    fn resolved_environment_with_sun_and_earth() -> ResolvedEnvironment {
        ResolvedEnvironment::new(
            ResolvedDynamicsData::TwoBody { mu: 398600.4418 },
            Some(earth_body()),
            Vec::new(),
            Some(zero_provider()),
            Some(zero_provider()),
            None,
        )
    }

    #[test]
    fn build_many_builds_srp_from_resolved_environment() {
        let perturbations = build_many(&[srp_config()], &resolved_environment_with_sun_and_earth())
            .expect("resolved environment should satisfy SRP builder requirements");

        assert_eq!(perturbations.len(), 1);
    }

    #[test]
    fn build_many_rejects_srp_without_required_resolved_handles() {
        let err = match build_many(
            &[srp_config()],
            &ResolvedEnvironment::new(
                ResolvedDynamicsData::TwoBody { mu: 398600.4418 },
                Some(earth_body()),
                Vec::new(),
                None,
                None,
                None,
            ),
        ) {
            Ok(_) => panic!("missing resolved providers should fail the SRP builder"),
            Err(err) => err,
        };

        assert!(err.to_string().contains("sun ephemeris"));
    }
}
