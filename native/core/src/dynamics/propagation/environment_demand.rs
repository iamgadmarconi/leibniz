//! Single derivation authority for propagation environment dependencies.

use crate::{
    dynamics::{
        attitude::{RigidBodySpec, torques::TorqueModelConfig},
        dynamics::providers::ProviderRequirements,
        maneuvers::types::{
            BurnTrigger, EventBodyRef, EventCondition, FiniteBurnDuration, FrameOriginRef,
            FrameReference, ManeuverCommand, ManeuverPlan, OrbitalEventFrameRef,
        },
    },
    mission::scenario::{BodyRegistryKey, ScenarioSpec},
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Whether translational truth is owned by the scenario force world or by a
/// detached explicit/reference model.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum ForceWorldDemand {
    Scenario,
    Detached,
}

/// Complete environment demand derived from one validated propagation
/// request. Provider requirements are symbolic and deterministically ordered;
/// no provider resolution occurs while deriving this value.
#[derive(Debug, Clone)]
pub(crate) struct EnvironmentDemand {
    force_world: ForceWorldDemand,
    providers: ProviderRequirements,
}

impl Default for EnvironmentDemand {
    fn default() -> Self {
        Self {
            force_world: ForceWorldDemand::Detached,
            providers: ProviderRequirements::default(),
        }
    }
}

impl EnvironmentDemand {
    pub(crate) fn derive(
        scenario: &ScenarioSpec,
        force_world: ForceWorldDemand,
        maneuver_plan: &ManeuverPlan,
        rigid_body: Option<&RigidBodySpec>,
    ) -> LeibnizResult<Self> {
        let central_body = scenario.central_body().cloned();
        let mut providers = ProviderRequirements::default();
        contribute_maneuver_requirements(maneuver_plan, central_body.as_ref(), &mut providers)?;
        if let Some(rigid_body) = rigid_body {
            contribute_rigid_body_requirements(rigid_body, central_body.as_ref(), &mut providers)?;
        }
        Ok(Self {
            force_world,
            providers,
        })
    }

    pub(crate) fn force_world(&self) -> ForceWorldDemand {
        self.force_world
    }

    pub(crate) fn providers(&self) -> &ProviderRequirements {
        &self.providers
    }

    pub(crate) fn needs_provider_world(&self) -> bool {
        !self.providers.is_empty()
    }
}

fn require_central_body<'a>(
    central_body: Option<&'a BodyRegistryKey>,
    purpose: &str,
) -> LeibnizResult<&'a BodyRegistryKey> {
    central_body.ok_or_else(|| {
        LeibnizError::validation(format!(
            "{purpose} requires the scenario to declare a central_body"
        ))
    })
}

fn add_metadata(requirements: &mut ProviderRequirements, body: &BodyRegistryKey) {
    *requirements = std::mem::take(requirements).with_metadata_body(body);
}

fn add_vector(requirements: &mut ProviderRequirements, body: &BodyRegistryKey) {
    *requirements = std::mem::take(requirements).with_vector_body(body);
}

fn add_rotation(requirements: &mut ProviderRequirements, body: &BodyRegistryKey) {
    *requirements = std::mem::take(requirements).with_rotation_body(body);
}

fn add_event_body(
    body: &EventBodyRef,
    requirements: &mut ProviderRequirements,
) -> LeibnizResult<()> {
    match body {
        EventBodyRef::Name(body) => {
            add_vector(requirements, body);
            Ok(())
        }
        EventBodyRef::Index(index) => Err(LeibnizError::runtime(format!(
            "validated propagation retained unresolved event body index {index}"
        ))),
    }
}

fn contribute_event_condition(
    condition: &EventCondition,
    central_body: Option<&BodyRegistryKey>,
    requirements: &mut ProviderRequirements,
) -> LeibnizResult<()> {
    match condition {
        EventCondition::ClosestApproach { body }
        | EventCondition::SoiEntry { body }
        | EventCondition::SoiExit { body } => add_event_body(body, requirements),
        EventCondition::EclipseEntry {
            occulting_body,
            sun,
        }
        | EventCondition::EclipseExit {
            occulting_body,
            sun,
        } => {
            add_event_body(occulting_body, requirements)?;
            add_event_body(sun, requirements)
        }
        EventCondition::Periapsis
        | EventCondition::Apoapsis
        | EventCondition::AscendingNode
        | EventCondition::DescendingNode
        | EventCondition::PlaneCrossing { .. }
        | EventCondition::TrueAnomaly { .. }
        | EventCondition::Radius { .. } => {
            add_vector(
                requirements,
                require_central_body(central_body, "orbital event preparation")?,
            );
            Ok(())
        }
        EventCondition::InOrbitalFrame { condition, frame } => {
            if !condition.is_unframed_orbital() {
                return Err(LeibnizError::validation(
                    "an explicit orbital event frame must wrap exactly one unframed apsis, node, plane-crossing, true-anomaly, or radius condition",
                ));
            }
            match frame {
                OrbitalEventFrameRef::CentralBody => {
                    add_vector(
                        requirements,
                        require_central_body(central_body, "orbital event preparation")?,
                    );
                    Ok(())
                }
                OrbitalEventFrameRef::Body(body) => add_event_body(body, requirements),
            }
        }
    }
}

fn contribute_trigger(
    trigger: &BurnTrigger,
    central_body: Option<&BodyRegistryKey>,
    requirements: &mut ProviderRequirements,
) -> LeibnizResult<()> {
    if let BurnTrigger::Event(event) = trigger {
        contribute_event_condition(&event.condition, central_body, requirements)?;
    }
    Ok(())
}

fn contribute_frame(
    frame: &FrameReference,
    central_body: Option<&BodyRegistryKey>,
    requirements: &mut ProviderRequirements,
) -> LeibnizResult<()> {
    match &frame.origin {
        FrameOriginRef::IntegrationOrigin => Ok(()),
        FrameOriginRef::CentralBody => {
            add_vector(
                requirements,
                require_central_body(central_body, "central-body maneuver frame")?,
            );
            Ok(())
        }
        FrameOriginRef::Body(body) => {
            add_vector(requirements, body);
            Ok(())
        }
    }
}

fn contribute_maneuver_requirements(
    plan: &ManeuverPlan,
    central_body: Option<&BodyRegistryKey>,
    requirements: &mut ProviderRequirements,
) -> LeibnizResult<()> {
    for command in plan.commands() {
        match command {
            ManeuverCommand::Impulsive(burn) => {
                contribute_trigger(&burn.trigger, central_body, requirements)?;
                contribute_frame(&burn.frame, central_body, requirements)?;
            }
            ManeuverCommand::Finite(burn) => {
                contribute_trigger(&burn.trigger, central_body, requirements)?;
                contribute_frame(&burn.frame, central_body, requirements)?;
                if let FiniteBurnDuration::UntilEvent(condition) = &burn.duration {
                    contribute_event_condition(condition, central_body, requirements)?;
                }
            }
        }
    }
    Ok(())
}

fn contribute_rigid_body_requirements(
    rigid_body: &RigidBodySpec,
    central_body: Option<&BodyRegistryKey>,
    requirements: &mut ProviderRequirements,
) -> LeibnizResult<()> {
    for torque in &rigid_body.torques {
        match torque {
            TorqueModelConfig::GravityGradient { .. } => {}
            TorqueModelConfig::Magnetic { .. } => add_metadata(
                requirements,
                require_central_body(central_body, "magnetic torque preparation")?,
            ),
            TorqueModelConfig::Aero { body, .. } => {
                add_vector(requirements, body);
                add_rotation(requirements, body);
            }
            TorqueModelConfig::Srp { occulting_body, .. } => {
                add_vector(requirements, occulting_body);
                add_vector(requirements, &BodyRegistryKey::from_static("sun"));
            }
        }
    }
    if rigid_body
        .actuators
        .as_ref()
        .is_some_and(|actuators| actuators.magnetic_field.is_some())
    {
        add_metadata(
            requirements,
            require_central_body(central_body, "magnetorquer field preparation")?,
        );
    }
    Ok(())
}
