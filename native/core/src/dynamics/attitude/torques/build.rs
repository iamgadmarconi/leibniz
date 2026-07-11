use super::{
    TorqueModel, aero::AeroTorque, config::TorqueModelConfig,
    gravity_gradient::GravityGradientTorque, magnetic::MagneticTorque, srp::SrpTorque,
};
use crate::{
    dynamics::dynamics::{perturbations::PerturbationProviders, providers::ProviderWorldQuery},
    environment::{atmosphere::build_atmosphere, magnetics::build_magnetic_field},
    math::numerics::math::sub3,
    mission::attitude::MassProperties,
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// The only central body the Earth-hardcoded magnetic-field models support.
const MAGNETIC_FIELD_BODY: &str = "earth";

/// Maximum additive environmental torque models retained by one rigid body.
pub const MAX_TORQUE_MODELS: usize = 1_000;

pub(crate) fn validate_torque_model_count(model_count: usize) -> LeibnizResult<()> {
    if model_count > MAX_TORQUE_MODELS {
        return Err(LeibnizError::validation(format!(
            "rigid-body spec has {model_count} torque models, exceeding ceiling {MAX_TORQUE_MODELS}"
        )));
    }
    Ok(())
}

/// Build torque models from pure-data configs and the spacecraft mass
/// properties. Duplicate configs are allowed; the diagnostics channel names
/// (`torque.{term_id}.{index}`) disambiguate by index.
///
/// `environment` is the resolved provider-world facet selected from the full
/// rigid-body demand. `Aero` consumes the named body's ephemeris/rotation
/// providers so force and torque sample the same atmosphere, `Magnetic`
/// consumes central-body metadata for its Earth-only guard, and `Srp` consumes
/// Sun and occulting-body ephemerides. SRP hard-requires those providers;
/// direct internal construction can omit the facet only where a torque model
/// explicitly supports a local provider-free fallback.
///
/// # Reference point — named conversion
///
/// Aero/SRP configs carry CP offsets measured from the body-frame origin
/// (the mission single home, `mission/attitude.rs`), while the Euler
/// equations integrate about the center of mass. The lever arm handed to the
/// torque models is therefore `cp_offset_b_m - com_offset_b_m` (meters, body
/// axes); this is the single place that conversion happens.
pub(crate) fn build_torque_models(
    configs: &[TorqueModelConfig],
    mass_properties: &MassProperties,
    environment: Option<&dyn ProviderWorldQuery>,
) -> LeibnizResult<Vec<Box<dyn TorqueModel>>> {
    validate_torque_model_count(configs.len())?;
    let mut models: Vec<Box<dyn TorqueModel>> = Vec::with_capacity(configs.len());
    for config in configs {
        config.validate()?;
        match config {
            TorqueModelConfig::GravityGradient { mu_km3_s2 } => {
                models.push(Box::new(GravityGradientTorque::new(
                    *mu_km3_s2,
                    mass_properties.inertia_b_kg_m2(),
                )?));
            }
            TorqueModelConfig::Magnetic {
                residual_dipole_b_a_m2,
                field,
            } => {
                // The in-tree field models are Earth-hardcoded (IGRF dipole
                // interprets positions as Earth-centered J2000): reject any
                // propagation base whose central body is known to differ
                // instead of silently applying fictitious LEO-scale torques.
                let field_model = build_magnetic_field(field)?;
                if let Some(central) = environment.and_then(|env| env.central_body_id())
                    && central.as_str() != MAGNETIC_FIELD_BODY
                {
                    return Err(LeibnizError::validation(format!(
                        "magnetic torque model supports only an Earth central body \
                         (the '{}' field model interprets positions as Earth-centered \
                         J2000); propagation central body is '{}'",
                        field_model.model_id(),
                        central.as_str(),
                    )));
                }
                models.push(Box::new(MagneticTorque::new(
                    *residual_dipole_b_a_m2,
                    field_model,
                )?));
            }
            TorqueModelConfig::Aero {
                body,
                cd,
                area_m2,
                cp_offset_b_m,
                body_radius_km,
                omega_rad_s,
                atmosphere,
            } => {
                let atmosphere = build_atmosphere(atmosphere.clone())
                    .map_err(|error| LeibnizError::config(error.to_string()))?;
                // Same provider bundle the drag force perturbation gets for
                // this body: force and torque must sample the SAME
                // atmosphere (M2 force/torque consistency invariant).
                let providers = match environment {
                    Some(env) => PerturbationProviders::from_providers(env, body),
                    None => PerturbationProviders::default(),
                };
                models.push(Box::new(AeroTorque::new(
                    *cd,
                    area_m2.raw(),
                    // NAMED CONVERSION POINT: body-origin CP offset -> lever
                    // arm about the COM (see the function-level docs).
                    sub3(*cp_offset_b_m, mass_properties.com_offset_b_m()),
                    body_radius_km.raw(),
                    *omega_rad_s,
                    atmosphere,
                    &providers,
                )?));
            }
            TorqueModelConfig::Srp {
                occulting_body,
                cr,
                area_m2,
                cp_offset_b_m,
                occulting_body_radius_km,
                sun_radius_km,
                eclipse_model,
            } => {
                let env = environment.ok_or_else(|| {
                    LeibnizError::validation(
                        "srp torque model requires a resolved environment (sun ephemeris)",
                    )
                })?;
                let providers = PerturbationProviders::from_providers(env, occulting_body);
                models.push(Box::new(SrpTorque::new(
                    *cr,
                    area_m2.raw(),
                    // NAMED CONVERSION POINT: body-origin CP offset -> lever
                    // arm about the COM (see the function-level docs).
                    sub3(*cp_offset_b_m, mass_properties.com_offset_b_m()),
                    occulting_body_radius_km.raw(),
                    sun_radius_km.raw(),
                    *eclipse_model,
                    &providers,
                )?));
            }
        }
    }
    Ok(models)
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use super::*;
    use crate::{
        dynamics::{
            attitude::torques::BodyAttitudeSnapshot,
            dynamics::{
                perturbations::{
                    PerturbationStepContext, ephemeris::EphemerisProvider,
                    rotation::RotationProvider, srp::AU_KM,
                },
                providers::{ResolvedDynamicsData, ResolvedEnvironment},
            },
        },
        environment::{
            atmosphere::AtmosphereConfig,
            bodies::{BodyRegistry, CelestialBody},
            eclipse::EclipseModel,
            magnetics::MagneticFieldConfig,
        },
        math::numerics::quaternion::quat_from_axis_angle,
        mission::scenario::BodyRegistryKey,
        runtime::units::{AreaM2, BodyRadiusKm, GravitationalParameterKm3S2},
    };

    const MU_EARTH_KM3_S2: f64 = 398600.4418;
    const EARTH_OMEGA_RAD_S: [f64; 3] = [0.0, 0.0, 7.292_115_0e-5];

    fn grav(value: f64) -> GravitationalParameterKm3S2 {
        GravitationalParameterKm3S2::new(value)
            .expect("test gravitational parameter should be valid")
    }

    fn diag(a: f64, b: f64, c: f64) -> [[f64; 3]; 3] {
        [[a, 0.0, 0.0], [0.0, b, 0.0], [0.0, 0.0, c]]
    }

    fn celestial(name: &str) -> CelestialBody {
        BodyRegistry::default_solar_system()
            .get(name)
            .expect("body should exist in the default catalog")
            .clone()
    }

    fn fixed_provider(position: [f64; 3]) -> Arc<EphemerisProvider> {
        Arc::new(
            EphemerisProvider::new_with_state_samples(
                Arc::<[f64]>::from(position.to_vec()),
                Arc::<[f64]>::from(vec![0.0; 3]),
                Arc::<[f64]>::from(vec![0.0]),
            )
            .expect("provider should build"),
        )
    }

    fn exponential_atmosphere_config() -> AtmosphereConfig {
        AtmosphereConfig::exponential(3.614e-13, 700.0, 88.667)
    }

    fn aero_config(cp_offset_b_m: [f64; 3]) -> TorqueModelConfig {
        TorqueModelConfig::Aero {
            body: BodyRegistryKey::new("earth").expect("body id should build"),
            cd: 2.2,
            area_m2: AreaM2::new(10.0),
            cp_offset_b_m,
            body_radius_km: BodyRadiusKm::new(6378.0),
            omega_rad_s: EARTH_OMEGA_RAD_S,
            atmosphere: exponential_atmosphere_config(),
        }
    }

    fn srp_unshadowed_config(cp_offset_b_m: [f64; 3]) -> TorqueModelConfig {
        TorqueModelConfig::Srp {
            occulting_body: BodyRegistryKey::new("earth").expect("body id should build"),
            cr: 1.2,
            area_m2: AreaM2::new(2.0),
            cp_offset_b_m,
            occulting_body_radius_km: BodyRadiusKm::new(6378.0),
            sun_radius_km: BodyRadiusKm::new(696_340.0),
            eclipse_model: EclipseModel::Cylindrical,
        }
    }

    /// Earth-centered two-body environment with a fixed sun at 1 AU on +x.
    fn sun_environment() -> ResolvedEnvironment {
        ResolvedEnvironment::new(
            ResolvedDynamicsData::TwoBody {
                mu: grav(MU_EARTH_KM3_S2),
            },
            Some(celestial("earth")),
            Vec::new(),
            Some(fixed_provider([AU_KM, 0.0, 0.0])),
            None,
            None,
        )
    }

    #[test]
    fn build_constructs_gravity_gradient_from_mass_properties() {
        let inertia = diag(100.0, 80.0, 60.0);
        let mass_properties = MassProperties::new(inertia, [0.0; 3]).unwrap();
        let configs = [TorqueModelConfig::GravityGradient {
            mu_km3_s2: MU_EARTH_KM3_S2,
        }];

        let models = build_torque_models(&configs, &mass_properties, None).unwrap();
        assert_eq!(models.len(), 1);
        assert_eq!(models[0].term_id(), "gravity_gradient");

        let direct = GravityGradientTorque::new(MU_EARTH_KM3_S2, inertia).unwrap();
        let snapshot = BodyAttitudeSnapshot {
            position_i_km: [4000.0, -3000.0, 5000.0],
            velocity_i_km_s: [0.0; 3],
            q_bi: quat_from_axis_angle([1.0, 2.0, -1.0], 0.7).unwrap(),
            omega_b_rad_s: [0.0; 3],
        };
        let mut step = PerturbationStepContext::default();
        let built_tau = models[0]
            .torque_b_nm(0.0, &snapshot, &mut step)
            .expect("built torque should evaluate")
            .torque_b_nm;
        let direct_tau = direct
            .torque_b_nm(0.0, &snapshot, &mut step)
            .expect("direct torque should evaluate")
            .torque_b_nm;
        assert_eq!(
            built_tau, direct_tau,
            "built model must match direct construction bit-exactly",
        );
        assert!(
            built_tau.iter().any(|&c| c != 0.0),
            "test geometry must produce a nonzero torque",
        );
    }

    #[test]
    fn build_rejects_invalid_config() {
        let mass_properties = MassProperties::new(diag(100.0, 80.0, 60.0), [0.0; 3]).unwrap();
        let configs = [TorqueModelConfig::GravityGradient { mu_km3_s2: -1.0 }];
        assert!(build_torque_models(&configs, &mass_properties, None).is_err());
    }

    #[test]
    fn build_rejects_excessive_model_count_before_capacity_allocation_or_validation() {
        let mass_properties = MassProperties::new(diag(100.0, 80.0, 60.0), [0.0; 3]).unwrap();
        let configs =
            vec![TorqueModelConfig::GravityGradient { mu_km3_s2: -1.0 }; MAX_TORQUE_MODELS + 1];
        let error = match build_torque_models(&configs, &mass_properties, None) {
            Ok(_) => panic!("the model-count budget must run before per-model construction"),
            Err(error) => error,
        };
        assert!(error.to_string().contains("torque models"), "{error}");
    }

    #[test]
    fn build_allows_duplicate_configs() {
        let mass_properties = MassProperties::new(diag(100.0, 80.0, 60.0), [0.0; 3]).unwrap();
        let config = TorqueModelConfig::GravityGradient {
            mu_km3_s2: MU_EARTH_KM3_S2,
        };
        let models =
            build_torque_models(&[config.clone(), config], &mass_properties, None).unwrap();
        assert_eq!(models.len(), 2);
        assert_eq!(models[0].term_id(), "gravity_gradient");
        assert_eq!(models[1].term_id(), "gravity_gradient");
    }

    #[test]
    fn build_constructs_magnetic_and_aero_models_without_environment() {
        let mass_properties = MassProperties::new(diag(100.0, 80.0, 60.0), [0.0; 3]).unwrap();
        let configs = [
            TorqueModelConfig::Magnetic {
                residual_dipole_b_a_m2: [1.0, 0.0, 0.0],
                field: MagneticFieldConfig::Dipole {
                    epoch_decimal_year: 2025.0,
                    gmst0_rad: 0.0,
                },
            },
            aero_config([0.4, -0.1, 0.25]),
        ];

        // Only Srp needs an environment; magnetic + aero build with None.
        let models = build_torque_models(&configs, &mass_properties, None).unwrap();
        let term_ids: Vec<&str> = models.iter().map(|model| model.term_id()).collect();
        assert_eq!(term_ids, ["magnetic", "aero"]);
    }

    /// Reference-point conversion: the aero/SRP lever arm handed to the
    /// torque models must be `cp_offset_b_m - com_offset_b_m` (the Euler
    /// equations are written about the COM).
    #[test]
    fn build_subtracts_com_offset_from_cp_offsets() {
        let com_offset_b_m = [0.3, -0.2, 0.5];
        let inertia = diag(100.0, 80.0, 60.0);
        let props_with_com = MassProperties::new(inertia, com_offset_b_m).unwrap();
        let props_zero_com = MassProperties::new(inertia, [0.0; 3]).unwrap();
        let environment = sun_environment();
        let configs = [
            aero_config(com_offset_b_m),
            srp_unshadowed_config(com_offset_b_m),
        ];
        let snapshot = BodyAttitudeSnapshot {
            position_i_km: [6778.0, 0.0, 0.0],
            velocity_i_km_s: [0.0, 7.67, 0.0],
            q_bi: quat_from_axis_angle([1.0, 2.0, -1.0], 0.7).unwrap(),
            omega_b_rad_s: [0.0; 3],
        };

        // CP exactly at the COM: the lever arm vanishes, so aero and SRP
        // torques must both be exactly zero despite nonzero forces.
        let models = build_torque_models(
            &configs,
            &props_with_com,
            Some(&environment as &dyn ProviderWorldQuery),
        )
        .unwrap();
        for model in &models {
            let mut step = PerturbationStepContext::default();
            assert_eq!(
                model
                    .torque_b_nm(0.0, &snapshot, &mut step)
                    .expect("torque should evaluate")
                    .torque_b_nm,
                [0.0; 3],
                "{}: cp == com must give exactly zero torque",
                model.term_id(),
            );
        }

        // Same configs about a zero COM: the identical nonzero forces now
        // act on a nonzero lever arm, so both torques must be nonzero.
        let models = build_torque_models(
            &configs,
            &props_zero_com,
            Some(&environment as &dyn ProviderWorldQuery),
        )
        .unwrap();
        for model in &models {
            let mut step = PerturbationStepContext::default();
            let tau = model
                .torque_b_nm(0.0, &snapshot, &mut step)
                .expect("torque should evaluate")
                .torque_b_nm;
            assert!(
                tau.iter().any(|&c| c != 0.0),
                "{}: zero COM with the same CP offset must give a nonzero torque",
                model.term_id(),
            );
        }

        // Sign/magnitude check on a lever arm that does not vanish: the
        // built aero model must match a direct construction with
        // cp_offset - com_offset bit-exactly.
        let cp = [0.7, 0.1, -0.3];
        let built = build_torque_models(
            &[aero_config(cp)],
            &props_with_com,
            Some(&environment as &dyn ProviderWorldQuery),
        )
        .unwrap();
        let direct = AeroTorque::new(
            2.2,
            10.0,
            sub3(cp, com_offset_b_m),
            6378.0,
            EARTH_OMEGA_RAD_S,
            build_atmosphere(exponential_atmosphere_config()).expect("atmosphere should build"),
            &PerturbationProviders::default(),
        )
        .unwrap();
        let mut step = PerturbationStepContext::default();
        let built_tau = built[0]
            .torque_b_nm(0.0, &snapshot, &mut step)
            .expect("built torque should evaluate")
            .torque_b_nm;
        let direct_tau = direct
            .torque_b_nm(0.0, &snapshot, &mut step)
            .expect("direct torque should evaluate")
            .torque_b_nm;
        assert!(
            built_tau.iter().any(|&c| c != 0.0),
            "test geometry must produce a nonzero torque",
        );
        assert_eq!(
            built_tau, direct_tau,
            "built lever arm must equal cp_offset - com_offset bit-exactly",
        );
    }

    /// The Aero torque must receive the SAME ephemeris/rotation providers
    /// the drag force perturbation gets for its body (M2 force/torque
    /// consistency invariant).
    #[test]
    fn build_threads_environment_providers_into_aero_torque() {
        let cb_provider = fixed_provider([200.0, -300.0, 150.0]);
        let (sin_t, cos_t) = 0.7_f64.sin_cos();
        let rotation = Arc::new(
            RotationProvider::new_constant([
                [cos_t, sin_t, 0.0],
                [-sin_t, cos_t, 0.0],
                [0.0, 0.0, 1.0],
            ])
            .expect("test rotation should be proper SO(3)"),
        );
        let environment = ResolvedEnvironment::new(
            ResolvedDynamicsData::TwoBody {
                mu: grav(MU_EARTH_KM3_S2),
            },
            Some(celestial("earth")),
            Vec::new(),
            None,
            Some(cb_provider.clone()),
            Some(rotation.clone()),
        );
        let mass_properties = MassProperties::new(diag(100.0, 80.0, 60.0), [0.0; 3]).unwrap();
        let cp = [0.4, -0.1, 0.25];
        let built = build_torque_models(
            &[aero_config(cp)],
            &mass_properties,
            Some(&environment as &dyn ProviderWorldQuery),
        )
        .unwrap();

        let snapshot = BodyAttitudeSnapshot {
            position_i_km: [6800.0, 500.0, 300.0],
            velocity_i_km_s: [0.3, 7.4, 0.8],
            q_bi: quat_from_axis_angle([0.2, -1.0, 0.4], 0.9).unwrap(),
            omega_b_rad_s: [0.0; 3],
        };
        let atmosphere =
            || build_atmosphere(exponential_atmosphere_config()).expect("atmosphere should build");
        let with_providers = AeroTorque::new(
            2.2,
            10.0,
            cp,
            6378.0,
            EARTH_OMEGA_RAD_S,
            atmosphere(),
            &PerturbationProviders {
                ephemeris: Some(cb_provider),
                rotation: Some(rotation),
                ..PerturbationProviders::default()
            },
        )
        .unwrap();
        let bare = AeroTorque::new(
            2.2,
            10.0,
            cp,
            6378.0,
            EARTH_OMEGA_RAD_S,
            atmosphere(),
            &PerturbationProviders::default(),
        )
        .unwrap();

        let mut step = PerturbationStepContext::default();
        let built_tau = built[0]
            .torque_b_nm(0.0, &snapshot, &mut step)
            .expect("built torque should evaluate")
            .torque_b_nm;
        let mut step = PerturbationStepContext::default();
        let provider_tau = with_providers
            .torque_b_nm(0.0, &snapshot, &mut step)
            .expect("provider-backed torque should evaluate")
            .torque_b_nm;
        let mut step = PerturbationStepContext::default();
        let bare_tau = bare
            .torque_b_nm(0.0, &snapshot, &mut step)
            .expect("provider-free torque should evaluate")
            .torque_b_nm;

        assert!(
            built_tau.iter().any(|&c| c != 0.0),
            "test geometry must produce a nonzero torque",
        );
        assert_eq!(
            built_tau, provider_tau,
            "built model must match direct provider-backed construction bit-exactly",
        );
        assert_ne!(
            built_tau, bare_tau,
            "the ephemeris re-centering must change the sampled density, so the \
             provider-free fallback must differ in this geometry",
        );
    }

    /// The Earth-hardcoded magnetic-field model must be rejected on any
    /// propagation base whose central body is known to differ.
    #[test]
    fn build_rejects_magnetic_torque_on_non_earth_central_body() {
        let mass_properties = MassProperties::new(diag(100.0, 80.0, 60.0), [0.0; 3]).unwrap();
        let configs = [TorqueModelConfig::Magnetic {
            residual_dipole_b_a_m2: [1.0, 0.0, 0.0],
            field: MagneticFieldConfig::Dipole {
                epoch_decimal_year: 2025.0,
                gmst0_rad: 0.0,
            },
        }];

        let moon_environment = ResolvedEnvironment::new(
            ResolvedDynamicsData::TwoBody {
                mu: grav(4902.800118),
            },
            Some(celestial("moon")),
            Vec::new(),
            None,
            None,
            None,
        );
        let err = match build_torque_models(
            &configs,
            &mass_properties,
            Some(&moon_environment as &dyn ProviderWorldQuery),
        ) {
            Ok(_) => panic!("magnetic torque over a moon-centered base must be rejected"),
            Err(err) => err,
        };
        assert!(
            matches!(err, LeibnizError::Validation(_)),
            "expected a validation error, got {err:?}",
        );
        let message = err.to_string();
        assert!(
            message.contains("Earth") && message.contains("moon"),
            "error must name the Earth-only constraint and the offending \
             central body: {message}",
        );

        // The same config is accepted on an Earth-centered environment and
        // when no environment (hence no central body) is available.
        let earth_environment = sun_environment();
        assert!(
            build_torque_models(
                &configs,
                &mass_properties,
                Some(&earth_environment as &dyn ProviderWorldQuery),
            )
            .is_ok(),
            "earth-centered base must accept the magnetic torque config",
        );
        assert!(
            build_torque_models(&configs, &mass_properties, None).is_ok(),
            "environment-free builds cannot check the central body and stay permissive",
        );
    }

    #[test]
    fn build_srp_requires_resolved_environment() {
        let mass_properties = MassProperties::new(diag(100.0, 80.0, 60.0), [0.0; 3]).unwrap();
        let configs = [TorqueModelConfig::Srp {
            occulting_body: BodyRegistryKey::new("earth").expect("body id should build"),
            cr: 1.2,
            area_m2: AreaM2::new(2.0),
            cp_offset_b_m: [0.3, -0.2, 0.5],
            occulting_body_radius_km: BodyRadiusKm::new(6378.0),
            sun_radius_km: BodyRadiusKm::new(696_340.0),
            eclipse_model: EclipseModel::Conical,
        }];

        let err = match build_torque_models(&configs, &mass_properties, None) {
            Ok(_) => panic!("srp config without an environment must be rejected"),
            Err(err) => err,
        };
        assert!(
            matches!(err, LeibnizError::Validation(_)),
            "expected a validation error, got {err:?}",
        );
        assert!(
            err.to_string().contains("resolved environment"),
            "error must name the missing resolved environment: {err}",
        );
    }
}
