use std::sync::Arc;

use crate::{
    dynamics::{
        attitude::{
            actuators::{ActuatorSuite, ActuatorSuiteSpec},
            commands::ActuatorCommandSource,
            reference_orbit::ReferenceOrbit,
            rigid_body::RigidBodyDynamics,
            torques::{TorqueModelConfig, build_torque_models, validate_torque_model_count},
        },
        dynamics::{PropagationDynamics, providers::ProviderWorldQuery},
    },
    mission::attitude::MassProperties,
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        rigid_body_layout::RigidBodyLayout,
    },
};

/// Single home for the actuator-count gating rule: the layout gimbal count
/// must equal the CMG count and the layout wheel count must equal the wheel
/// count (both 0 when no actuator suite is declared). Called from both
/// [`RigidBodySpec::validate`] (spec-level counts) and
/// [`RigidBodyDynamics::validate_actuator_support`] (runtime-suite counts) so
/// the rule and its error messages live in exactly one place.
pub(crate) fn check_actuator_counts(
    layout: RigidBodyLayout,
    wheel_count: usize,
    cmg_count: usize,
) -> LeibnizResult<()> {
    if layout.gimbal_count() != cmg_count {
        return Err(LeibnizError::validation(format!(
            "rigid-body layout gimbal_count {} does not match the actuator \
             suite CMG count {}",
            layout.gimbal_count(),
            cmg_count,
        )));
    }
    if layout.wheel_count() != wheel_count {
        return Err(LeibnizError::validation(format!(
            "rigid-body layout wheel_count {} does not match the actuator \
             suite wheel count {}",
            layout.wheel_count(),
            wheel_count,
        )));
    }
    Ok(())
}

/// Validated rigid-body composition input (`*Spec` naming per rules.md).
#[derive(Debug, Clone)]
pub struct RigidBodySpec {
    pub mass_properties: MassProperties,
    pub layout: RigidBodyLayout,
    pub torques: Vec<TorqueModelConfig>,
    /// Some(_) selects attitude-only mode (layout.coupled() must be false).
    pub reference_orbit: Option<ReferenceOrbit>,
    /// M3: actuator suite (RW + MTQ + RCS); None = torque-only rigid body.
    pub actuators: Option<ActuatorSuiteSpec>,
}

impl RigidBodySpec {
    /// Structural validation of the spec shape:
    /// - mass properties and every torque config validate,
    /// - `layout.coupled()` must equal `reference_orbit.is_none()` (coupled
    ///   layouts read r,v from the translational base; attitude-only layouts
    ///   need a reference orbit),
    /// - the layout gimbal count must agree with the actuator suite's CMG
    ///   count (0 when no suite is declared),
    /// - the layout wheel count must agree with the actuator suite's wheel
    ///   count (0 when no suite is declared),
    /// - a present actuator suite spec validates,
    /// - a present reference orbit validates.
    pub fn validate(&self) -> LeibnizResult<()> {
        self.mass_properties.validate()?;
        validate_torque_model_count(self.torques.len())?;
        for torque in &self.torques {
            torque.validate()?;
        }
        if self.layout.coupled() && self.reference_orbit.is_some() {
            return Err(LeibnizError::validation(
                "coupled rigid-body specs must not carry a reference orbit \
                 (the coupled translational base supplies r, v to torque models)",
            ));
        }
        if !self.layout.coupled() && self.reference_orbit.is_none() {
            return Err(LeibnizError::validation(
                "attitude-only rigid-body specs require a reference orbit \
                 (no translational base supplies r, v to torque models)",
            ));
        }
        let suite_wheel_count = self
            .actuators
            .as_ref()
            .map_or(0, ActuatorSuiteSpec::wheel_count);
        let suite_cmg_count = self
            .actuators
            .as_ref()
            .map_or(0, ActuatorSuiteSpec::cmg_count);
        check_actuator_counts(self.layout, suite_wheel_count, suite_cmg_count)?;
        if let Some(actuators) = &self.actuators {
            actuators.validate()?;
        }
        if let Some(reference_orbit) = &self.reference_orbit {
            reference_orbit.validate()?;
        }
        Ok(())
    }
}

/// Build the optional runtime actuator suite for a spec (M3 seam).
///
/// Commands without an actuator suite are rejected here (the frozen M3
/// invariant, also enforced by the `RigidBodyDynamics` constructors).
fn build_actuator_suite(
    spec: &RigidBodySpec,
    environment: Option<&dyn ProviderWorldQuery>,
    commands: Option<&Arc<dyn ActuatorCommandSource>>,
) -> LeibnizResult<Option<ActuatorSuite>> {
    match spec.actuators.as_ref() {
        Some(actuator_spec) => Ok(Some(ActuatorSuite::build(
            actuator_spec,
            &spec.mass_properties,
            environment,
        )?)),
        None if commands.is_some() => Err(LeibnizError::validation(
            "actuator commands require an actuator suite",
        )),
        None => Ok(None),
    }
}

/// Wrap a composed translational stack in coupled rigid-body dynamics.
///
/// Ordering is frozen: translational perturbations compose INSIDE (on
/// `base`), the rigid-body decorator wraps OUTSIDE.
///
/// `environment` is the resolved provider-world facet. Unified propagation
/// supplies it whenever aero, magnetic, SRP, or magnetic-field actuator
/// configuration demands runtime body facts; SRP cannot build without its
/// ephemeris providers. Direct internal construction may omit it only for a
/// provider-free spec or an explicitly supported local-model fallback.
/// `commands` is the right-continuous ZOH actuator command source (M3);
/// it requires `spec.actuators` to be `Some`.
pub(crate) fn compose_rigid_body(
    base: Box<dyn PropagationDynamics>,
    spec: &RigidBodySpec,
    environment: Option<&dyn ProviderWorldQuery>,
    commands: Option<Arc<dyn ActuatorCommandSource>>,
) -> LeibnizResult<Box<dyn PropagationDynamics>> {
    Ok(Box::new(build_coupled_rigid_body(
        spec,
        base,
        environment,
        commands,
    )?))
}

/// Concrete-typed coupled constructor consumed by the M6 coupled AOCS
/// simulation service, which needs `RigidBodyDynamics::set_command_source`;
/// the boxed [`compose_rigid_body`] wrapper remains the propagation-service
/// entry (mirrors [`build_attitude_only_rigid_body`]).
pub(crate) fn build_coupled_rigid_body(
    spec: &RigidBodySpec,
    base: Box<dyn PropagationDynamics>,
    environment: Option<&dyn ProviderWorldQuery>,
    commands: Option<Arc<dyn ActuatorCommandSource>>,
) -> LeibnizResult<RigidBodyDynamics> {
    spec.validate()?;
    if !spec.layout.coupled() {
        return Err(LeibnizError::validation(
            "compose_rigid_body requires a coupled rigid-body layout \
             (attitude-only specs use build_attitude_only)",
        ));
    }
    let actuators = build_actuator_suite(spec, environment, commands.as_ref())?;
    let torques = build_torque_models(&spec.torques, &spec.mass_properties, environment)?;
    RigidBodyDynamics::coupled(
        base,
        &spec.mass_properties,
        spec.layout,
        torques,
        actuators,
        commands,
    )
}

/// Build attitude-only rigid-body dynamics (no translational base; the
/// reference orbit supplies r, v to torque models).
///
/// `environment` is the resolved provider-world facet. Unified propagation
/// supplies it whenever aero, magnetic, SRP, or magnetic-field actuator
/// configuration demands runtime body facts; SRP cannot build without its
/// ephemeris providers. Direct internal construction may omit it only for a
/// provider-free spec or an explicitly supported local-model fallback.
/// `commands` is the right-continuous ZOH actuator command source (M3);
/// it requires `spec.actuators` to be `Some`.
pub(crate) fn build_attitude_only(
    spec: &RigidBodySpec,
    environment: Option<&dyn ProviderWorldQuery>,
    commands: Option<Arc<dyn ActuatorCommandSource>>,
) -> LeibnizResult<Box<dyn PropagationDynamics>> {
    Ok(Box::new(build_attitude_only_rigid_body(
        spec,
        environment,
        commands,
    )?))
}

/// Concrete-typed attitude-only constructor consumed by the M4 adcs
/// simulation service, which needs `RigidBodyDynamics::set_command_source`;
/// the boxed [`build_attitude_only`] wrapper remains the propagation-service
/// entry.
pub(crate) fn build_attitude_only_rigid_body(
    spec: &RigidBodySpec,
    environment: Option<&dyn ProviderWorldQuery>,
    commands: Option<Arc<dyn ActuatorCommandSource>>,
) -> LeibnizResult<RigidBodyDynamics> {
    spec.validate()?;
    if spec.layout.coupled() {
        return Err(LeibnizError::validation(
            "build_attitude_only requires a non-coupled rigid-body layout \
             (coupled specs use compose_rigid_body)",
        ));
    }
    let actuators = build_actuator_suite(spec, environment, commands.as_ref())?;
    let torques = build_torque_models(&spec.torques, &spec.mass_properties, environment)?;
    // Unreachable by validate() above; kept as a defensive guard.
    let reference_orbit = spec.reference_orbit.clone().ok_or_else(|| {
        LeibnizError::validation(
            "attitude-only rigid-body specs require a reference orbit \
             (no translational base supplies r, v to torque models)",
        )
    })?;
    RigidBodyDynamics::attitude_only(
        &spec.mass_properties,
        spec.layout,
        torques,
        reference_orbit,
        actuators,
        commands,
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        dynamics::{
            attitude::commands::ActuatorCommands,
            dynamics::{ModelFactory, ModelSpec},
        },
        mission::attitude::ReactionWheelSpec,
        runtime::units::GravitationalParameterKm3S2,
    };

    const MU_EARTH_KM3_S2: f64 = 398600.4418;

    fn earth_mu() -> GravitationalParameterKm3S2 {
        GravitationalParameterKm3S2::new(MU_EARTH_KM3_S2)
            .expect("Earth gravitational parameter should be valid")
    }

    #[test]
    fn rigid_body_spec_rejects_excessive_torque_models_before_building() {
        let mut spec = spec(layout(true, 0, 0), None);
        spec.torques = vec![
            TorqueModelConfig::GravityGradient {
                mu_km3_s2: MU_EARTH_KM3_S2,
            };
            crate::dynamics::attitude::MAX_TORQUE_MODELS + 1
        ];
        let error = spec
            .validate()
            .expect_err("unbounded torque model lists must be rejected");
        assert!(error.to_string().contains("torque models"), "{error}");
    }

    fn diag(a: f64, b: f64, c: f64) -> [[f64; 3]; 3] {
        [[a, 0.0, 0.0], [0.0, b, 0.0], [0.0, 0.0, c]]
    }

    fn mass_properties() -> MassProperties {
        MassProperties::new(diag(120.0, 100.0, 80.0), [0.0; 3]).expect("SPD inertia should build")
    }

    fn layout(coupled: bool, wheels: u8, gimbals: u8) -> RigidBodyLayout {
        RigidBodyLayout::new(coupled, false, wheels, gimbals).expect("layout should build")
    }

    /// Wheel-only actuator suite spec with `count` z-axis reaction wheels.
    fn wheel_suite_spec(count: usize) -> ActuatorSuiteSpec {
        ActuatorSuiteSpec {
            reaction_wheels: (0..count)
                .map(|i| {
                    ReactionWheelSpec::new(format!("rw-{i}"), [0.0, 0.0, 1.0], 0.1, 50.0, 0.05)
                        .expect("wheel spec should build")
                })
                .collect(),
            magnetorquers: Vec::new(),
            magnetic_field: None,
            rcs: None,
            cmgs: Vec::new(),
        }
    }

    /// CMG-only actuator suite spec with `count` CMGs whose gimbal axes are
    /// z-tilted and wheel axes tangential (unit + orthogonal by
    /// construction).
    fn cmg_suite_spec(count: usize) -> ActuatorSuiteSpec {
        ActuatorSuiteSpec {
            reaction_wheels: Vec::new(),
            magnetorquers: Vec::new(),
            magnetic_field: None,
            rcs: None,
            cmgs: (0..count)
                .map(|j| {
                    let psi = std::f64::consts::FRAC_PI_2 * j as f64;
                    let beta = 54.73_f64.to_radians();
                    crate::mission::attitude::CmgSpec::new(
                        format!("cmg-{j}"),
                        [beta.sin() * psi.cos(), beta.sin() * psi.sin(), beta.cos()],
                        [-psi.sin(), psi.cos(), 0.0],
                        5.0,
                        1.5,
                        None,
                    )
                    .expect("cmg spec should build")
                })
                .collect(),
        }
    }

    /// Test-local held command source (one command set for all t).
    struct Held(ActuatorCommands);

    impl ActuatorCommandSource for Held {
        fn commands_at(&self, _t: f64) -> Option<&ActuatorCommands> {
            Some(&self.0)
        }

        fn discontinuity_times(&self) -> &[f64] {
            &[]
        }
    }

    fn held_wheel_commands(wheel_torques_nm: Vec<f64>) -> Arc<dyn ActuatorCommandSource> {
        Arc::new(Held(ActuatorCommands {
            wheel_torques_nm,
            mtq_dipoles_a_m2: Vec::new(),
            rcs_throttles: Vec::new(),
            cmg_gimbal_rates_rad_s: Vec::new(),
        }))
    }

    fn kepler() -> ReferenceOrbit {
        ReferenceOrbit::Kepler {
            mu_km3_s2: MU_EARTH_KM3_S2,
            r0_km: [7000.0, 0.0, 0.0],
            v0_km_s: [0.0, (MU_EARTH_KM3_S2 / 7000.0).sqrt(), 0.0],
        }
    }

    fn spec(layout: RigidBodyLayout, reference_orbit: Option<ReferenceOrbit>) -> RigidBodySpec {
        RigidBodySpec {
            mass_properties: mass_properties(),
            layout,
            torques: vec![TorqueModelConfig::GravityGradient {
                mu_km3_s2: MU_EARTH_KM3_S2,
            }],
            reference_orbit,
            actuators: None,
        }
    }

    fn unwrap_err<T>(result: LeibnizResult<T>, what: &str) -> LeibnizError {
        match result {
            Ok(_) => panic!("{what} must be rejected"),
            Err(err) => err,
        }
    }

    #[test]
    fn rigid_body_spec_validation_rejects_inconsistent_shapes() {
        // Consistent shapes pass.
        spec(layout(true, 0, 0), None)
            .validate()
            .expect("coupled spec without a reference orbit should validate");
        spec(layout(false, 0, 0), Some(kepler()))
            .validate()
            .expect("attitude-only spec with a reference orbit should validate");

        // Coupled layout carrying a reference orbit.
        let err = unwrap_err(
            spec(layout(true, 0, 0), Some(kepler())).validate(),
            "coupled layout with a reference orbit",
        );
        assert!(
            err.to_string().contains("must not carry a reference orbit"),
            "unexpected error: {err}",
        );

        // Attitude-only layout without a reference orbit.
        let err = unwrap_err(
            spec(layout(false, 0, 0), None).validate(),
            "attitude-only layout without a reference orbit",
        );
        assert!(
            err.to_string().contains("require a reference orbit"),
            "unexpected error: {err}",
        );

        // Wheel states in the layout demand an actuator suite with the same
        // wheel count; the mismatch names both counts.
        let err = unwrap_err(
            spec(layout(false, 2, 0), Some(kepler())).validate(),
            "wheel_count 2 without an actuator suite",
        );
        assert!(
            err.to_string().contains("wheel_count 2") && err.to_string().contains("wheel count 0"),
            "error must name both wheel counts: {err}",
        );

        // Suite/layout wheel-count mismatch is symmetric.
        let mut mismatched = spec(layout(false, 1, 0), Some(kepler()));
        mismatched.actuators = Some(wheel_suite_spec(2));
        let err = unwrap_err(mismatched.validate(), "1-wheel layout with a 2-wheel suite");
        assert!(
            err.to_string().contains("wheel_count 1") && err.to_string().contains("wheel count 2"),
            "error must name both wheel counts: {err}",
        );

        // A matching suite makes wheel states valid.
        let mut matched = spec(layout(false, 1, 0), Some(kepler()));
        matched.actuators = Some(wheel_suite_spec(1));
        matched
            .validate()
            .expect("matching layout/suite wheel counts should validate");

        // Gimbal states in the layout demand an actuator suite with the
        // same CMG count; the mismatch names both counts.
        let err = unwrap_err(
            spec(layout(false, 0, 1), Some(kepler())).validate(),
            "gimbal_count 1 without an actuator suite",
        );
        assert!(
            err.to_string().contains("gimbal_count 1") && err.to_string().contains("CMG count 0"),
            "error must name both gimbal/CMG counts: {err}",
        );

        // Suite/layout CMG-count mismatch is symmetric.
        let mut cmg_mismatched = spec(layout(false, 0, 2), Some(kepler()));
        cmg_mismatched.actuators = Some(cmg_suite_spec(1));
        let err = unwrap_err(
            cmg_mismatched.validate(),
            "2-gimbal layout with a 1-CMG suite",
        );
        assert!(
            err.to_string().contains("gimbal_count 2") && err.to_string().contains("CMG count 1"),
            "error must name both gimbal/CMG counts: {err}",
        );

        // A matching CMG suite makes gimbal states valid.
        let mut cmg_matched = spec(layout(false, 0, 2), Some(kepler()));
        cmg_matched.actuators = Some(cmg_suite_spec(2));
        cmg_matched
            .validate()
            .expect("matching layout/suite CMG counts should validate");

        // Invalid actuator suite specs propagate (a field without magnetorquers
        // is dead configuration — K3 allows magnetorquers WITHOUT a field, since
        // the truth field is a lane property).
        let mut bad_suite = spec(layout(false, 0, 0), Some(kepler()));
        bad_suite.actuators = Some(ActuatorSuiteSpec {
            reaction_wheels: Vec::new(),
            magnetorquers: Vec::new(),
            magnetic_field: Some(crate::environment::magnetics::MagneticFieldConfig::Dipole {
                epoch_decimal_year: 2020.0,
                gmst0_rad: 0.0,
            }),
            rcs: None,
            cmgs: Vec::new(),
        });
        assert!(bad_suite.validate().is_err(), "invalid actuator suite");

        // Invalid torque configs propagate.
        let mut bad_torque = spec(layout(true, 0, 0), None);
        bad_torque.torques = vec![TorqueModelConfig::GravityGradient { mu_km3_s2: -1.0 }];
        assert!(bad_torque.validate().is_err(), "invalid torque config");

        // Invalid reference orbits propagate.
        let bad_orbit = spec(
            layout(false, 0, 0),
            Some(ReferenceOrbit::Kepler {
                mu_km3_s2: MU_EARTH_KM3_S2,
                r0_km: [0.0; 3],
                v0_km_s: [0.0, 7.5, 0.0],
            }),
        );
        assert!(bad_orbit.validate().is_err(), "invalid reference orbit");
    }

    #[test]
    fn compose_entry_points_enforce_layout_mode() {
        let base = ModelFactory::build(&ModelSpec::TwoBody { mu: earth_mu() })
            .expect("two-body base should build");

        // Happy path: coupled composition yields the 13-dim decorator.
        let composed = compose_rigid_body(base, &spec(layout(true, 0, 0), None), None, None)
            .expect("coupled composition should succeed");
        assert_eq!(composed.dim(), 13);

        // compose_rigid_body demands a coupled layout.
        let base = ModelFactory::build(&ModelSpec::TwoBody { mu: earth_mu() })
            .expect("two-body base should build");
        let err = unwrap_err(
            compose_rigid_body(base, &spec(layout(false, 0, 0), Some(kepler())), None, None),
            "attitude-only spec through compose_rigid_body",
        );
        assert!(
            err.to_string().contains("coupled rigid-body layout"),
            "unexpected error: {err}",
        );

        // Happy path: attitude-only build yields the 7-dim model.
        let attitude_only =
            build_attitude_only(&spec(layout(false, 0, 0), Some(kepler())), None, None)
                .expect("attitude-only build should succeed");
        assert_eq!(attitude_only.dim(), 7);

        // build_attitude_only demands a non-coupled layout.
        let err = unwrap_err(
            build_attitude_only(&spec(layout(true, 0, 0), None), None, None),
            "coupled spec through build_attitude_only",
        );
        assert!(
            err.to_string().contains("non-coupled rigid-body layout"),
            "unexpected error: {err}",
        );

        // M3: a 1-wheel suite plus a held command source composes through
        // both entry points at the layout's full dimension.
        let mut actuated = spec(layout(false, 1, 0), Some(kepler()));
        actuated.actuators = Some(wheel_suite_spec(1));
        let model = build_attitude_only(&actuated, None, Some(held_wheel_commands(vec![0.05])))
            .expect("actuated attitude-only build should succeed");
        assert_eq!(model.dim(), actuated.layout.dim());
        assert_eq!(model.dim(), 8);

        let mut actuated_coupled = spec(layout(true, 1, 0), None);
        actuated_coupled.actuators = Some(wheel_suite_spec(1));
        let base = ModelFactory::build(&ModelSpec::TwoBody { mu: earth_mu() })
            .expect("two-body base should build");
        let model = compose_rigid_body(
            base,
            &actuated_coupled,
            None,
            Some(held_wheel_commands(vec![0.05])),
        )
        .expect("actuated coupled composition should succeed");
        assert_eq!(model.dim(), actuated_coupled.layout.dim());
        assert_eq!(model.dim(), 14);

        // Commands without an actuator suite are rejected by both entries.
        let err = unwrap_err(
            build_attitude_only(
                &spec(layout(false, 0, 0), Some(kepler())),
                None,
                Some(held_wheel_commands(Vec::new())),
            ),
            "commands without actuators through build_attitude_only",
        );
        assert!(
            err.to_string().contains("require an actuator suite"),
            "unexpected error: {err}",
        );
        let base = ModelFactory::build(&ModelSpec::TwoBody { mu: earth_mu() })
            .expect("two-body base should build");
        let err = unwrap_err(
            compose_rigid_body(
                base,
                &spec(layout(true, 0, 0), None),
                None,
                Some(held_wheel_commands(Vec::new())),
            ),
            "commands without actuators through compose_rigid_body",
        );
        assert!(
            err.to_string().contains("require an actuator suite"),
            "unexpected error: {err}",
        );
    }
}
