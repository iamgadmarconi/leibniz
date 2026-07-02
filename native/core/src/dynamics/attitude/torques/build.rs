use super::{TorqueModel, config::TorqueModelConfig, gravity_gradient::GravityGradientTorque};
use crate::{mission::attitude::MassProperties, runtime::errors::LeibnizResult};

/// Build torque models from pure-data configs and the spacecraft mass
/// properties. Duplicate configs are allowed; the diagnostics channel names
/// (`torque.{term_id}.{index}`) disambiguate by index.
pub(crate) fn build_torque_models(
    configs: &[TorqueModelConfig],
    mass_properties: &MassProperties,
) -> LeibnizResult<Vec<Box<dyn TorqueModel>>> {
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
        }
    }
    Ok(models)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        dynamics::{
            attitude::torques::BodyAttitudeSnapshot,
            dynamics::perturbations::PerturbationStepContext,
        },
        math::numerics::quaternion::quat_from_axis_angle,
    };

    const MU_EARTH_KM3_S2: f64 = 398600.4418;

    fn diag(a: f64, b: f64, c: f64) -> [[f64; 3]; 3] {
        [[a, 0.0, 0.0], [0.0, b, 0.0], [0.0, 0.0, c]]
    }

    #[test]
    fn build_constructs_gravity_gradient_from_mass_properties() {
        let inertia = diag(100.0, 80.0, 60.0);
        let mass_properties = MassProperties::new(inertia, [0.0; 3]).unwrap();
        let configs = [TorqueModelConfig::GravityGradient {
            mu_km3_s2: MU_EARTH_KM3_S2,
        }];

        let models = build_torque_models(&configs, &mass_properties).unwrap();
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
        let built_tau = models[0].torque_b_nm(0.0, &snapshot, &mut step);
        let direct_tau = direct.torque_b_nm(0.0, &snapshot, &mut step);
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
        assert!(build_torque_models(&configs, &mass_properties).is_err());
    }

    #[test]
    fn build_allows_duplicate_configs() {
        let mass_properties = MassProperties::new(diag(100.0, 80.0, 60.0), [0.0; 3]).unwrap();
        let config = TorqueModelConfig::GravityGradient {
            mu_km3_s2: MU_EARTH_KM3_S2,
        };
        let models = build_torque_models(&[config.clone(), config], &mass_properties).unwrap();
        assert_eq!(models.len(), 2);
        assert_eq!(models[0].term_id(), "gravity_gradient");
        assert_eq!(models[1].term_id(), "gravity_gradient");
    }
}
