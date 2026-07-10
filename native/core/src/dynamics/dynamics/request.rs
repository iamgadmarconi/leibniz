use std::sync::Arc;

use super::{
    catalog::ModelSpec,
    hamiltonian, n_body,
    perturbations::PerturbationConfig,
    providers::{EnvironmentQuery, ProviderWorldQuery, validate_requested_perturbations},
};
use crate::{
    dynamics::{
        attitude::{ActuatorCommandSource, RigidBodySpec},
        maneuvers::SharedGuidanceLaw,
    },
    environment::frames::InertialAxes,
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
        if !self.throttles.iter().any(|throttle| *throttle > 0.0) {
            return Err(crate::runtime::errors::LeibnizError::validation(
                "thrust force must command at least one positive thruster throttle",
            ));
        }
        self.guidance.validate()?;
        if !self.reference_mass_kg.is_finite() || self.reference_mass_kg <= 0.0 {
            return Err(crate::runtime::errors::LeibnizError::validation(
                "thrust force reference_mass_kg must be a finite positive number",
            ));
        }
        if self.propulsion.total_fuel_mass() >= self.reference_mass_kg {
            return Err(crate::runtime::errors::LeibnizError::validation(
                "thrust force reference_mass_kg must be greater than total fuel mass",
            ));
        }
        Ok(())
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ManeuverForceSpec {
    Thrust(ThrustForceConfig),
}

pub(crate) struct DynamicsRequest {
    pub model: ModelSpec,
    /// Environment coupled to the translational model and symbolic force
    /// perturbations. Its dynamics family must match `model`.
    pub environment: Option<Arc<dyn EnvironmentQuery>>,
    /// Provider/body facet used only by rigid-body torque and actuator
    /// decorators. A pure base override may consume this world without
    /// inheriting or validating against its scenario force-model family.
    pub provider_world: Option<Arc<dyn ProviderWorldQuery>>,
    pub perturbations: Vec<PerturbationConfig>,
    pub maneuver_forces: Vec<ManeuverForceSpec>,
    pub state_layout: StateLayout,
    /// Exact inertial axes for dimensional two-body/n-body coordinates.
    /// Intrinsic rotating/canonical model families carry `None`.
    pub inertial_axes: Option<InertialAxes>,
    pub rigid_body: Option<RigidBodySpec>,
    /// M3: right-continuous ZOH actuator command source; requires a
    /// rigid-body spec carrying an actuator suite.
    pub attitude_commands: Option<Arc<dyn ActuatorCommandSource>>,
}

impl DynamicsRequest {
    pub(crate) fn new(
        model: ModelSpec,
        environment: Option<Arc<dyn EnvironmentQuery>>,
        perturbations: Vec<PerturbationConfig>,
        maneuver_forces: Vec<ManeuverForceSpec>,
        state_layout: StateLayout,
        inertial_axes: Option<InertialAxes>,
    ) -> Self {
        Self {
            model,
            environment,
            provider_world: None,
            perturbations,
            maneuver_forces,
            state_layout,
            inertial_axes,
            rigid_body: None,
            attitude_commands: None,
        }
    }

    pub(crate) fn with_rigid_body(mut self, rigid_body: RigidBodySpec) -> Self {
        self.rigid_body = Some(rigid_body);
        self
    }

    pub(crate) fn with_provider_world(mut self, environment: Arc<dyn ProviderWorldQuery>) -> Self {
        self.provider_world = Some(environment);
        self
    }

    /// M3: attach a ZOH actuator command source (requires a rigid-body spec
    /// with an actuator suite; enforced by `validate_rigid_body`).
    pub(crate) fn with_attitude_commands(mut self, source: Arc<dyn ActuatorCommandSource>) -> Self {
        self.attitude_commands = Some(source);
        self
    }

    /// Cross-field validation for rigid-body requests. The spec's own shape
    /// checks live in `RigidBodySpec::validate` (run again during
    /// composition); this hook validates the spec against the REQUEST fields.
    fn validate_rigid_body(&self) -> LeibnizResult<()> {
        if self.provider_world.is_some() && self.rigid_body.is_none() {
            return Err(crate::runtime::errors::LeibnizError::validation(
                "a rigid-body environment requires a rigid-body spec",
            ));
        }
        // M3: attitude commands only make sense against a rigid-body spec
        // that carries an actuator suite (the ZOH schedule commands devices
        // the suite declares).
        if self.attitude_commands.is_some()
            && !self
                .rigid_body
                .as_ref()
                .is_some_and(|spec| spec.actuators.is_some())
        {
            return Err(crate::runtime::errors::LeibnizError::validation(
                "attitude commands require a rigid-body spec with an actuator suite",
            ));
        }
        let Some(spec) = self.rigid_body.as_ref() else {
            return Ok(());
        };
        match self.state_layout {
            StateLayout::RigidBody(layout) if layout == spec.layout => {}
            other => {
                return Err(crate::runtime::errors::LeibnizError::validation(format!(
                    "rigid-body requests require state_layout \
                     StateLayout::RigidBody matching the rigid-body spec layout \
                     {:?} (request state_layout is {other:?})",
                    spec.layout,
                )));
            }
        }
        if !self.maneuver_forces.is_empty() {
            return Err(crate::runtime::errors::LeibnizError::validation(
                "rigid-body requests must not carry maneuver_forces \
                 (M1: thrust-force coupling to attitude arrives with RCS actuators)",
            ));
        }
        if !spec.layout.coupled() {
            // Attitude-only requests build no translational stack; the
            // `model` field is unused on this path (prepare_dynamics returns
            // before the base ModelSpec is built).
            if !self.perturbations.is_empty() {
                return Err(crate::runtime::errors::LeibnizError::validation(
                    "attitude-only rigid-body requests must not carry perturbations \
                     (the attitude-only path has no translational stack to perturb)",
                ));
            }
        } else {
            match &self.model {
                ModelSpec::TwoBody { .. } | ModelSpec::NBody { .. } => {}
                other => {
                    return Err(crate::runtime::errors::LeibnizError::validation(format!(
                        "coupled rigid-body requests require an inertial dimensional \
                         model family (two_body or n_body); model family '{}' is \
                         rotating or nondimensional and is not supported",
                        super::service::model_family_name(other),
                    )));
                }
            }
        }
        match self.inertial_axes {
            Some(InertialAxes::J2000 | InertialAxes::Icrf) => {}
            Some(InertialAxes::EclipJ2000) => {
                return Err(crate::runtime::errors::LeibnizError::validation(
                    "rigid-body dynamics require J2000 or ICRF axes; ECLIPJ2000 \
                     is not supported because attitude quaternions and torque \
                     geometry are J2000-referenced",
                ));
            }
            None => {
                return Err(crate::runtime::errors::LeibnizError::validation(
                    "rigid-body dynamics require exact J2000 or ICRF inertial axes",
                ));
            }
        }
        Ok(())
    }
}

impl Validatable for DynamicsRequest {
    fn validate(self) -> LeibnizResult<Validated<Self>> {
        match (&self.model, self.inertial_axes) {
            (ModelSpec::TwoBody { .. } | ModelSpec::NBody { .. }, Some(_)) => {}
            (ModelSpec::TwoBody { .. } | ModelSpec::NBody { .. }, None) => {
                return Err(crate::runtime::errors::LeibnizError::validation(
                    "dimensional two_body and n_body dynamics require exact inertial axes",
                ));
            }
            (
                ModelSpec::Cr3bp { .. }
                | ModelSpec::Cr3bpVariational { .. }
                | ModelSpec::Hamiltonian { .. },
                None,
            ) => {}
            (
                ModelSpec::Cr3bp { .. }
                | ModelSpec::Cr3bpVariational { .. }
                | ModelSpec::Hamiltonian { .. },
                Some(_),
            ) => {
                return Err(crate::runtime::errors::LeibnizError::validation(
                    "rotating/canonical dynamics must not be assigned inertial axes",
                ));
            }
        }
        if let Some(environment) = self.environment.as_deref() {
            super::service::validate_model_environment(&self.model, environment)?;
        }
        if !self.perturbations.is_empty() {
            let environment = self.environment.as_deref().ok_or_else(|| {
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
        self.validate_rigid_body()?;
        Ok(Validated::new(self))
    }
}

pub(crate) fn build_n_body_model_spec(
    central_mu: f64,
    mus: Vec<f64>,
    positions: Arc<[f64]>,
    velocities: Arc<[f64]>,
    sample_times: Arc<[f64]>,
) -> LeibnizResult<ModelSpec> {
    n_body::build_spec(central_mu, mus, positions, velocities, sample_times)
}

pub(crate) fn build_hamiltonian_model_spec(
    jac_h: &[Vec<Vec<f64>>],
    clmo: &[Vec<u32>],
) -> LeibnizResult<ModelSpec> {
    hamiltonian::build_spec(jac_h.to_vec(), clmo.to_vec())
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
        environment::{
            bodies::{BodyRegistry, CelestialBody},
            frames::InertialAxes,
        },
        mission::scenario::BodyRegistryKey,
        runtime::{
            units::{AreaM2, BodyRadiusKm, Cr3bpMassRatio, GravitationalParameterKm3S2},
            validation::Validatable,
        },
    };

    fn grav(value: f64) -> GravitationalParameterKm3S2 {
        GravitationalParameterKm3S2::new(value)
            .expect("test gravitational parameter should be valid")
    }

    fn ratio(value: f64) -> Cr3bpMassRatio {
        Cr3bpMassRatio::new(value).expect("test CR3BP mass ratio should be valid")
    }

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
            occulting_body: BodyRegistryKey::new("earth").expect("body id"),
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
                mu: grav(398600.4418),
            },
            Some(Arc::new(ResolvedEnvironment::new(
                ResolvedDynamicsData::TwoBody {
                    mu: grav(398600.4418),
                },
                Some(earth_body()),
                Vec::new(),
                None,
                None,
                None,
            )) as Arc<dyn EnvironmentQuery>),
            Vec::new(),
            Vec::new(),
            crate::runtime::state_layout::StateLayout::Translational6,
            Some(InertialAxes::J2000),
        ))
        .expect("dynamics request should validate");

        let prepared = prepare_dynamics(validated).expect("dynamics request should prepare");

        assert_eq!(prepared.model.dim(), 6);
    }

    #[test]
    fn requested_perturbations_require_sun_provider() {
        let result = Validatable::validate(DynamicsRequest::new(
            ModelSpec::TwoBody {
                mu: grav(398600.4418),
            },
            Some(Arc::new(ResolvedEnvironment::new(
                ResolvedDynamicsData::TwoBody {
                    mu: grav(398600.4418),
                },
                Some(earth_body()),
                Vec::new(),
                None,
                Some(zero_provider()),
                None,
            )) as Arc<dyn EnvironmentQuery>),
            vec![srp_config()],
            Vec::new(),
            crate::runtime::state_layout::StateLayout::Translational6,
            Some(InertialAxes::J2000),
        ));

        let err = match result {
            Ok(_) => panic!("missing sun provider should fail validation"),
            Err(err) => err,
        };
        assert!(err.to_string().contains("resolved sun provider"));
    }

    #[test]
    fn resolved_environment_must_match_requested_model_family() {
        let result = Validatable::validate(DynamicsRequest::new(
            ModelSpec::TwoBody {
                mu: grav(398600.4418),
            },
            Some(Arc::new(ResolvedEnvironment::new(
                ResolvedDynamicsData::Cr3bp {
                    mass_ratio: ratio(0.0121505856),
                    scaling: None,
                },
                None,
                Vec::new(),
                None,
                None,
                None,
            )) as Arc<dyn EnvironmentQuery>),
            Vec::new(),
            Vec::new(),
            crate::runtime::state_layout::StateLayout::Translational6,
            Some(InertialAxes::J2000),
        ));

        let err = match result {
            Ok(_) => panic!("mismatched resolved dynamics family should fail validation"),
            Err(err) => err,
        };
        assert!(
            err.to_string()
                .contains("incompatible with resolved environment dynamics"),
            "unexpected error: {err}"
        );
    }

    #[test]
    fn attitude_commands_require_actuator_suite() {
        use crate::{
            dynamics::attitude::{
                ActuatorCommandSource, ActuatorCommands, ActuatorSuiteSpec, RigidBodySpec,
                ZohCommandSchedule,
            },
            mission::attitude::{MassProperties, ReactionWheelSpec},
            runtime::{
                errors::LeibnizError, rigid_body_layout::RigidBodyLayout, state_layout::StateLayout,
            },
        };

        fn mass_properties() -> MassProperties {
            MassProperties::new(
                [[120.0, 0.0, 0.0], [0.0, 100.0, 0.0], [0.0, 0.0, 80.0]],
                [0.0; 3],
            )
            .expect("SPD inertia should build")
        }

        fn schedule(wheel_count: usize) -> Arc<dyn ActuatorCommandSource> {
            Arc::new(
                ZohCommandSchedule::new(
                    vec![0.0],
                    vec![ActuatorCommands::zeros(wheel_count, 0, 0, 0)],
                )
                .expect("schedule should build"),
            )
        }

        fn expect_suite_rejection(request: DynamicsRequest) {
            let err = match Validatable::validate(request) {
                Ok(_) => panic!("attitude commands without an actuator suite must be rejected"),
                Err(err) => err,
            };
            assert!(
                matches!(err, LeibnizError::Validation(_)),
                "expected a validation error, got {err:?}"
            );
            assert!(
                err.to_string().contains("actuator suite"),
                "rejection must name the missing actuator suite: {err}"
            );
        }

        // Attitude commands on a request without any rigid-body spec.
        expect_suite_rejection(
            DynamicsRequest::new(
                ModelSpec::TwoBody {
                    mu: grav(398600.4418),
                },
                None,
                Vec::new(),
                Vec::new(),
                StateLayout::Translational6,
                Some(InertialAxes::J2000),
            )
            .with_attitude_commands(schedule(0)),
        );

        // Attitude commands against a rigid-body spec without actuators.
        let bare_layout = RigidBodyLayout::new(true, false, 0, 0).expect("layout should build");
        expect_suite_rejection(
            DynamicsRequest::new(
                ModelSpec::TwoBody {
                    mu: grav(398600.4418),
                },
                None,
                Vec::new(),
                Vec::new(),
                StateLayout::RigidBody(bare_layout),
                Some(InertialAxes::J2000),
            )
            .with_rigid_body(RigidBodySpec {
                mass_properties: mass_properties(),
                layout: bare_layout,
                torques: Vec::new(),
                reference_orbit: None,
                actuators: None,
            })
            .with_attitude_commands(schedule(0)),
        );

        // A rigid-body spec with a matching actuator suite accepts them.
        let wheel_layout = RigidBodyLayout::new(true, false, 1, 0).expect("layout should build");
        Validatable::validate(
            DynamicsRequest::new(
                ModelSpec::TwoBody {
                    mu: grav(398600.4418),
                },
                None,
                Vec::new(),
                Vec::new(),
                StateLayout::RigidBody(wheel_layout),
                Some(InertialAxes::J2000),
            )
            .with_rigid_body(RigidBodySpec {
                mass_properties: mass_properties(),
                layout: wheel_layout,
                torques: Vec::new(),
                reference_orbit: None,
                actuators: Some(ActuatorSuiteSpec {
                    reaction_wheels: vec![
                        ReactionWheelSpec::new("rw-z", [0.0, 0.0, 1.0], 0.2, 5.0, 0.05)
                            .expect("wheel spec should build"),
                    ],
                    magnetorquers: Vec::new(),
                    magnetic_field: None,
                    rcs: None,
                    cmgs: Vec::new(),
                }),
            })
            .with_attitude_commands(schedule(1)),
        )
        .expect("attitude commands with an actuator suite should validate");
    }
}
