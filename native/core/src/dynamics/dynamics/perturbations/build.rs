use super::{
    Perturbation, PerturbationProviders,
    config::{
        DragPerturbationConfig, GravityConfig, PerturbationConfig, SphericalHarmonicsConfig,
        SrpConfig,
    },
    drag, gravity, gravity_spherical_harmonic, srp,
};
use crate::{dynamics::dynamics::providers::ProviderQuery, runtime::errors::LeibnizResult};

pub(crate) fn build<Q>(config: PerturbationConfig, env: &Q) -> LeibnizResult<Box<dyn Perturbation>>
where
    Q: ProviderQuery + ?Sized,
{
    match config {
        PerturbationConfig::Drag {
            body,
            drag,
            atmosphere,
        } => {
            let providers = PerturbationProviders::from_providers(env, &body);
            drag::build_drag(DragPerturbationConfig { drag, atmosphere }, &providers)
        }
        PerturbationConfig::ZonalHarmonics {
            body,
            body_mu,
            body_radius,
            j_coeffs,
            pole_ra,
            pole_dec,
        } => {
            let providers = PerturbationProviders::from_providers(env, &body);
            gravity::build_zonal(
                GravityConfig {
                    body,
                    body_mu,
                    body_radius,
                    j_coeffs,
                    pole_ra,
                    pole_dec,
                },
                &providers,
            )
        }
        PerturbationConfig::SphericalHarmonics {
            body,
            body_mu,
            body_radius,
            coeff_path,
            degree,
            order,
        } => {
            let providers = PerturbationProviders::from_providers(env, &body);
            gravity_spherical_harmonic::build_spherical_harmonics(
                SphericalHarmonicsConfig {
                    body,
                    body_mu,
                    body_radius,
                    coeff_path,
                    degree,
                    order,
                },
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
            let providers = PerturbationProviders::from_providers(env, &occulting_body);
            srp::build_srp(
                SrpConfig {
                    occulting_body,
                    cr,
                    area_m2,
                    occulting_body_radius_km,
                    sun_radius_km,
                    eclipse_model,
                },
                &providers,
            )
        }
    }
}

pub(crate) fn build_many<Q>(
    configs: &[PerturbationConfig],
    env: &Q,
) -> LeibnizResult<Vec<Box<dyn Perturbation>>>
where
    Q: ProviderQuery + ?Sized,
{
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
            perturbations::{
                PerturbationConfig, ephemeris::EphemerisProvider, rotation::RotationProvider,
                srp::EclipseModel,
            },
            providers::{ProviderQuery, ResolvedDynamicsData, ResolvedEnvironment},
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

    struct MockProviderEnv {
        earth: Arc<EphemerisProvider>,
        sun: Arc<EphemerisProvider>,
    }

    impl ProviderQuery for MockProviderEnv {
        fn body_provider(&self, id: &BodyId) -> Option<&Arc<EphemerisProvider>> {
            if id.as_str() == "earth" {
                Some(&self.earth)
            } else {
                None
            }
        }

        fn body_provider_by_name(&self, name: &str) -> Option<&Arc<EphemerisProvider>> {
            if name.eq_ignore_ascii_case("earth") {
                Some(&self.earth)
            } else {
                None
            }
        }

        fn rotation_provider(&self, _id: &BodyId) -> Option<&Arc<RotationProvider>> {
            None
        }

        fn rotation_provider_by_name(&self, _name: &str) -> Option<&Arc<RotationProvider>> {
            None
        }

        fn sun_provider(&self) -> Option<&Arc<EphemerisProvider>> {
            Some(&self.sun)
        }

        fn central_body_provider(&self) -> Option<&Arc<EphemerisProvider>> {
            Some(&self.earth)
        }

        fn central_body_rotation(&self) -> Option<&Arc<RotationProvider>> {
            None
        }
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
    fn build_many_accepts_provider_facet_without_resolved_environment() {
        let env = MockProviderEnv {
            earth: zero_provider(),
            sun: zero_provider(),
        };

        let perturbations = build_many(&[srp_config()], &env)
            .expect("provider facet should satisfy SRP builder requirements");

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

    #[test]
    fn build_source_consumes_tagged_config_without_rematching_helpers() {
        let source = include_str!("build.rs").replace('\r', "");
        let production_surface = source
            .split("#[cfg(test)]")
            .next()
            .expect("build source should contain production code before tests");

        assert!(
            !production_surface.contains("ref config @"),
            "builder should destructure PerturbationConfig once instead of rematching it"
        );
        assert!(
            !production_surface.contains(".as_gravity_config("),
            "builder should move zonal gravity config directly into the concrete builder"
        );
        assert!(
            !production_surface.contains(".as_spherical_harmonics_config("),
            "builder should move spherical harmonics config directly into the concrete builder"
        );
        assert!(
            !production_surface.contains(".as_srp_config("),
            "builder should move srp config directly into the concrete builder"
        );
    }
}
