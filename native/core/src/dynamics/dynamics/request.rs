use std::sync::Arc;

use super::{
    catalog::ModelSpec,
    hamiltonian, n_body,
    perturbations::PerturbationConfig,
    providers::{EnvironmentQuery, ProviderQuery, validate_requested_perturbations},
};
use crate::{
    dynamics::maneuvers::SharedGuidanceLaw,
    mission::spacecraft::PropulsionSystem,
    runtime::{
        errors::LeibnizResult,
        state_layout::StateLayout,
        validation::{Validatable, Validated},
    },
};

#[derive(Debug, Clone)]
pub struct ThrustForceConfig {
    pub propulsion: PropulsionSystem,
    pub throttles: Vec<f64>,
    pub guidance: SharedGuidanceLaw,
    pub reference_mass_kg: f64,
}

impl PartialEq for ThrustForceConfig {
    fn eq(&self, other: &Self) -> bool {
        self.propulsion == other.propulsion
            && self.throttles == other.throttles
            && Arc::ptr_eq(&self.guidance, &other.guidance)
            && self.reference_mass_kg == other.reference_mass_kg
    }
}

impl Eq for ThrustForceConfig {}

impl ThrustForceConfig {
    pub fn validate(&self) -> LeibnizResult<()> {
        self.propulsion.validate()?;
        if self.throttles.len() != self.propulsion.thrusters().len() {
            return Err(crate::runtime::errors::LeibnizError::validation(
                "thrust force throttles length must match propulsion thrusters length",
            ));
        }
        for (index, throttle) in self.throttles.iter().enumerate() {
            if !throttle.is_finite() || !(0.0..=1.0).contains(throttle) {
                return Err(crate::runtime::errors::LeibnizError::validation(format!(
                    "thrust force throttle {index} must be finite and in [0.0, 1.0]"
                )));
            }
        }
        if !self.reference_mass_kg.is_finite() || self.reference_mass_kg <= 0.0 {
            return Err(crate::runtime::errors::LeibnizError::validation(
                "thrust force reference_mass_kg must be a finite positive number",
            ));
        }
        if self.propulsion.total_fuel_mass() > self.reference_mass_kg {
            return Err(crate::runtime::errors::LeibnizError::validation(
                "thrust force reference_mass_kg must be greater than or equal to total fuel mass",
            ));
        }
        Ok(())
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ManeuverForceSpec {
    Thrust(ThrustForceConfig),
}

#[derive(Debug, Clone)]
pub(crate) struct ProviderEnvironment(Arc<dyn EnvironmentQuery>);

impl ProviderEnvironment {
    fn new(environment: Arc<dyn EnvironmentQuery>) -> Self {
        Self(environment)
    }
}

impl ProviderQuery for ProviderEnvironment {
    fn body_provider(
        &self,
        id: &crate::mission::scenario::BodyId,
    ) -> Option<&Arc<crate::dynamics::dynamics::perturbations::ephemeris::EphemerisProvider>> {
        self.0.body_provider(id)
    }

    fn body_provider_by_name(
        &self,
        name: &str,
    ) -> Option<&Arc<crate::dynamics::dynamics::perturbations::ephemeris::EphemerisProvider>> {
        self.0.body_provider_by_name(name)
    }

    fn rotation_provider(
        &self,
        id: &crate::mission::scenario::BodyId,
    ) -> Option<&Arc<crate::dynamics::dynamics::perturbations::rotation::RotationProvider>> {
        self.0.rotation_provider(id)
    }

    fn rotation_provider_by_name(
        &self,
        name: &str,
    ) -> Option<&Arc<crate::dynamics::dynamics::perturbations::rotation::RotationProvider>> {
        self.0.rotation_provider_by_name(name)
    }

    fn sun_provider(
        &self,
    ) -> Option<&Arc<crate::dynamics::dynamics::perturbations::ephemeris::EphemerisProvider>> {
        self.0.sun_provider()
    }

    fn central_body_provider(
        &self,
    ) -> Option<&Arc<crate::dynamics::dynamics::perturbations::ephemeris::EphemerisProvider>> {
        self.0.central_body_provider()
    }

    fn central_body_rotation(
        &self,
    ) -> Option<&Arc<crate::dynamics::dynamics::perturbations::rotation::RotationProvider>> {
        self.0.central_body_rotation()
    }
}

pub(crate) struct DynamicsRequest {
    pub model: ModelSpec,
    pub environment: Option<Arc<dyn EnvironmentQuery>>,
    pub provider_environment: Option<ProviderEnvironment>,
    pub perturbations: Vec<PerturbationConfig>,
    pub maneuver_forces: Vec<ManeuverForceSpec>,
    pub state_layout: StateLayout,
}

impl DynamicsRequest {
    pub(crate) fn new(
        model: ModelSpec,
        environment: Option<Arc<dyn EnvironmentQuery>>,
        perturbations: Vec<PerturbationConfig>,
        maneuver_forces: Vec<ManeuverForceSpec>,
        state_layout: StateLayout,
    ) -> Self {
        Self {
            model,
            provider_environment: environment.clone().map(ProviderEnvironment::new),
            environment,
            perturbations,
            maneuver_forces,
            state_layout,
        }
    }
}

impl Validatable for DynamicsRequest {
    fn validate(self) -> LeibnizResult<Validated<Self>> {
        if !self.perturbations.is_empty() {
            let environment = self.provider_environment.as_ref().ok_or_else(|| {
                crate::runtime::errors::LeibnizError::validation(
                    "symbolic perturbation preparation requires a resolved environment",
                )
            })?;
            validate_requested_perturbations(environment, &self.perturbations)?;
        }
        for force in &self.maneuver_forces {
            match force {
                ManeuverForceSpec::Thrust(config) => config.validate()?,
            }
        }
        Ok(Validated::new(self))
    }
}

pub(crate) fn build_n_body_model_spec(
    central_mu: f64,
    mus: Vec<f64>,
    positions: Arc<[f64]>,
    sample_times: Arc<[f64]>,
) -> LeibnizResult<ModelSpec> {
    n_body::build_spec(central_mu, mus, positions, sample_times)
}

pub(crate) fn build_hamiltonian_model_spec(
    jac_h: Vec<Vec<Vec<f64>>>,
    clmo: Vec<Vec<u32>>,
) -> LeibnizResult<ModelSpec> {
    hamiltonian::build_spec(jac_h, clmo)
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use super::DynamicsRequest;
    use crate::{
        dynamics::dynamics::{
            ModelSpec,
            perturbations::{PerturbationConfig, ephemeris::EphemerisProvider, srp::EclipseModel},
            prepare_dynamics,
            providers::{EnvironmentQuery, ResolvedDynamicsData, ResolvedEnvironment},
        },
        environment::bodies::{BodyRegistry, CelestialBody},
        mission::scenario::BodyId,
        runtime::{
            units::{AreaM2, BodyRadiusKm, GravParam},
            validation::Validatable,
        },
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
            occulting_body: BodyId::new("earth").expect("body id"),
            cr: 1.2,
            area_m2: AreaM2::new(12.0),
            occulting_body_radius_km: BodyRadiusKm::new(6378.137),
            sun_radius_km: BodyRadiusKm::new(696_340.0),
            eclipse_model: EclipseModel::Cylindrical,
        }
    }

    #[test]
    fn empty_maneuver_forces_validate_and_prepare_successfully() {
        let validated = Validatable::validate(DynamicsRequest::new(
            ModelSpec::TwoBody {
                mu: GravParam::new(398600.4418),
            },
            Some(Arc::new(ResolvedEnvironment::new(
                ResolvedDynamicsData::TwoBody { mu: 398600.4418 },
                Some(earth_body()),
                Vec::new(),
                None,
                None,
                None,
            )) as Arc<dyn EnvironmentQuery>),
            Vec::new(),
            Vec::new(),
            crate::runtime::state_layout::StateLayout::Translational6,
        ))
        .expect("dynamics request should validate");

        let prepared = prepare_dynamics(validated).expect("dynamics request should prepare");

        assert_eq!(prepared.model.dim(), 6);
    }

    #[test]
    fn requested_perturbations_require_sun_provider() {
        let result = Validatable::validate(DynamicsRequest::new(
            ModelSpec::TwoBody {
                mu: GravParam::new(398600.4418),
            },
            Some(Arc::new(ResolvedEnvironment::new(
                ResolvedDynamicsData::TwoBody { mu: 398600.4418 },
                Some(earth_body()),
                Vec::new(),
                None,
                Some(zero_provider()),
                None,
            )) as Arc<dyn EnvironmentQuery>),
            vec![srp_config()],
            Vec::new(),
            crate::runtime::state_layout::StateLayout::Translational6,
        ));

        let err = match result {
            Ok(_) => panic!("missing sun provider should fail validation"),
            Err(err) => err,
        };
        assert!(err.to_string().contains("resolved sun provider"));
    }
}
