//! Trajectory component config and runtime wrapper.

use std::{any::Any, sync::Arc};

use super::{
    ComponentClockRequirement, ComponentCommandOutputs, ComponentObjectStateRole,
    SpacecraftComponentBlueprint,
    kernel::{
        ComponentCadence, ComponentContract, ComponentKind, ObjectStateStore, SimulationComponent,
        SimulationPhase, SimulationTickContext, StateChannel, StateUnitOfWork,
        clock::ClockPlan,
        dynamics::{ObjectStateRead, should_publish_object_state},
    },
};
use crate::{
    dynamics::{
        attitude::{ActuatorSuiteSpec, RigidBodySpec},
        maneuvers::types::ManeuverPlan,
        propagation::{
            PropagationLaneRuntime, PropagationOptions, PropagationRequest, PropagationService,
            PropagationTickSample,
        },
    },
    mission::{
        scenario::ScenarioSpec,
        spacecraft::{Spacecraft, SpacecraftState},
    },
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
        state_layout::StateLayout,
        validation::{Validatable, Validated},
    },
};

/// Trajectory component configuration accepted by the unified simulation API.
#[derive(Debug, Clone)]
pub struct TrajectoryComponentConfig {
    maneuver_plan: ManeuverPlan,
}

impl TrajectoryComponentConfig {
    /// Build a trajectory component config.
    pub fn new(maneuver_plan: ManeuverPlan) -> Self {
        Self { maneuver_plan }
    }

    /// Maneuver plan executed by the trajectory runtime.
    pub fn maneuver_plan(&self) -> &ManeuverPlan {
        &self.maneuver_plan
    }
}

impl SpacecraftComponentBlueprint for TrajectoryComponentConfig {
    fn as_any(&self) -> &dyn Any {
        self
    }

    fn kind(&self) -> ComponentKind {
        ComponentKind::Trajectory
    }

    fn clock_requirement(&self, _simulation_start_s: f64) -> Option<ComponentClockRequirement> {
        None
    }

    fn object_state_role(&self) -> ComponentObjectStateRole {
        ComponentObjectStateRole::Primary
    }

    fn command_outputs(&self) -> ComponentCommandOutputs {
        ComponentCommandOutputs::none()
    }

    fn has_planned_trajectory(&self) -> bool {
        !self.maneuver_plan.is_empty()
    }

    fn validate(&self) -> LeibnizResult<()> {
        self.maneuver_plan.clone().validate().map(|_| ())
    }
}

pub(in crate::simulation) struct TrajectoryComponent {
    contract: ComponentContract,
    runtime: Option<PropagationLaneRuntime>,
    control_dt_s: Option<f64>,
    command_bindings: TrajectoryCommandBindings,
}

#[derive(Debug, Clone, Default)]
pub(in crate::simulation) struct TrajectoryCommandBindings {
    pub(in crate::simulation) actuator_source: Option<String>,
    pub(in crate::simulation) translational_source: Option<String>,
}

impl TrajectoryCommandBindings {
    pub(in crate::simulation) fn has_live_inputs(&self) -> bool {
        self.actuator_source.is_some() || self.translational_source.is_some()
    }
}

impl TrajectoryComponent {
    #[allow(clippy::too_many_arguments)]
    pub(in crate::simulation) fn prepare(
        component_id: String,
        spacecraft: Spacecraft,
        initial_state: SpacecraftState,
        scenario: Arc<Validated<ScenarioSpec>>,
        options: PropagationOptions,
        maneuver_plan: ManeuverPlan,
        clock: &ClockPlan,
        command_bindings: TrajectoryCommandBindings,
        ctx: Context<'_>,
    ) -> LeibnizResult<Self> {
        let rigid_body = trajectory_rigid_body_spec(&spacecraft, &initial_state)?;
        let mut request =
            PropagationRequest::new_shared(spacecraft, initial_state, scenario, options)?;
        if let Some(rigid_body) = rigid_body {
            request = request.with_rigid_body(rigid_body);
        }
        let request = request.with_plan(maneuver_plan);
        let prepared = PropagationService::prepare_with_context(request, ctx)?;
        let runtime = PropagationLaneRuntime::new(prepared);
        let cadence = match clock.control_dt_s() {
            Some(dt_s) => ComponentCadence::ControlTick {
                dt_s,
                tick_count: clock.control_tick_count(),
            },
            None => ComponentCadence::OutputSample,
        };
        let has_live_inputs = command_bindings.has_live_inputs();
        let phase = if has_live_inputs {
            SimulationPhase::Actuation
        } else {
            SimulationPhase::Trajectory
        };
        let reads = if has_live_inputs {
            vec![StateChannel::Actuation]
        } else {
            Vec::new()
        };
        let mut contract = ComponentContract::new(
            component_id,
            ComponentKind::Trajectory,
            phase,
            cadence,
            reads,
            vec![
                StateChannel::ObjectState,
                StateChannel::Trajectory,
                StateChannel::Maneuver,
                StateChannel::Events,
                StateChannel::Diagnostics,
            ],
        );
        if has_live_inputs {
            contract = contract.with_same_tick_reads(vec![StateChannel::Actuation]);
        }
        Ok(Self {
            contract,
            runtime: Some(runtime),
            control_dt_s: clock.control_dt_s(),
            command_bindings,
        })
    }
}

fn trajectory_rigid_body_spec(
    spacecraft: &Spacecraft,
    initial_state: &SpacecraftState,
) -> LeibnizResult<Option<RigidBodySpec>> {
    let StateLayout::RigidBody(layout) = initial_state.state_layout() else {
        return Ok(None);
    };
    if !layout.coupled() {
        return Err(LeibnizError::validation(
            "trajectory components require coupled rigid-body initial states; \
             attitude-only rigid-body states do not carry translational dynamics",
        ));
    }
    let attitude = spacecraft.attitude().ok_or_else(|| {
        LeibnizError::validation(
            "trajectory rigid-body propagation requires spacecraft.attitude \
             mass properties and actuator hardware",
        )
    })?;
    if !attitude.magnetorquers().is_empty() {
        return Err(LeibnizError::validation(
            "trajectory rigid-body propagation with magnetorquers requires a magnetic-field \
             model, which is not yet part of trajectory component config",
        ));
    }

    Ok(Some(RigidBodySpec {
        mass_properties: attitude.mass_properties().clone(),
        layout,
        torques: Vec::new(),
        reference_orbit: None,
        actuators: Some(ActuatorSuiteSpec {
            reaction_wheels: attitude.reaction_wheels().to_vec(),
            magnetorquers: Vec::new(),
            magnetic_field: None,
            cmgs: attitude.cmgs().to_vec(),
            rcs: spacecraft.propulsion().cloned(),
        }),
    }))
}

impl SimulationComponent for TrajectoryComponent {
    fn contract(&self) -> &ComponentContract {
        &self.contract
    }

    fn tick(
        &mut self,
        context: SimulationTickContext<'_>,
        writes: &mut StateUnitOfWork,
    ) -> LeibnizResult<bool> {
        let runtime = self.runtime.as_mut().ok_or_else(|| {
            LeibnizError::runtime("trajectory component was executed after it was finalized")
        })?;
        let tick = context.tick();
        if let Some(sample) = runtime.advance_to(tick.time_s)? {
            stage_trajectory_sample(context.local_state(), writes, sample);
        }
        if let Some(dt_s) = self.control_dt_s {
            if let Some(source) = &self.command_bindings.actuator_source {
                let command = context
                    .local_state()
                    .latest_actuator_command_sample(source)
                    .ok_or_else(|| {
                        LeibnizError::runtime(format!(
                            "trajectory component '{}' requires actuator command sample from '{}' at tick {} (t={} s)",
                            self.contract.id(),
                            source,
                            tick.index,
                            tick.time_s
                        ))
                    })?;
                if (command.time_s - tick.time_s).abs() > ClockPlan::ENDPOINT_TOL_S {
                    return Err(LeibnizError::runtime(format!(
                        "trajectory component '{}' actuator command from '{}' is stale at tick {}: command time {} s, tick time {} s",
                        self.contract.id(),
                        source,
                        tick.index,
                        command.time_s,
                        tick.time_s
                    )));
                }
                runtime.set_held_attitude_commands(command.commands.clone())?;
            }
            if let Some(source) = &self.command_bindings.translational_source {
                let command = context
                    .local_state()
                    .latest_translational_command_sample(source)
                    .ok_or_else(|| {
                        LeibnizError::runtime(format!(
                            "trajectory component '{}' requires translational command sample from '{}' at tick {} (t={} s)",
                            self.contract.id(),
                            source,
                            tick.index,
                            tick.time_s
                        ))
                    })?;
                if (command.time_s - tick.time_s).abs() > ClockPlan::ENDPOINT_TOL_S {
                    return Err(LeibnizError::runtime(format!(
                        "trajectory component '{}' translational command from '{}' is stale at tick {}: command time {} s, tick time {} s",
                        self.contract.id(),
                        source,
                        tick.index,
                        command.time_s,
                        tick.time_s
                    )));
                }
                if let Some(delta_v_km_s) = command.resolved_delta_v_inertial_km_s {
                    runtime.apply_inertial_delta_v(tick.time_s, delta_v_km_s)?;
                }
            }
            let interval_end_s = (tick.time_s + dt_s).min(runtime.t_end_s());
            if let Some(interval) = runtime.advance_interval_to(interval_end_s)? {
                writes.put_trajectory_interval(
                    interval.interval_index,
                    interval.start_time_s,
                    interval.end_time_s,
                    interval.trajectory,
                );
            }
            if let Some(sample) = runtime.advance_to(interval_end_s)? {
                stage_trajectory_sample(context.local_state(), writes, sample);
            }
        }
        Ok(true)
    }

    fn finalize(
        &mut self,
        state: &ObjectStateStore,
        writes: &mut StateUnitOfWork,
    ) -> LeibnizResult<()> {
        let runtime = self.runtime.as_mut().ok_or_else(|| {
            LeibnizError::runtime("trajectory component was finalized more than once")
        })?;
        if let Some(sample) = runtime.advance_to_end()? {
            stage_trajectory_sample(state, writes, sample);
        }
        let runtime = self.runtime.take().ok_or_else(|| {
            LeibnizError::runtime("trajectory component did not materialize a runtime")
        })?;
        let response = runtime.finish()?;
        writes.put_trajectory(response.trajectory);
        writes.put_event(response.event);
        writes.put_maneuver_report(response.maneuver_report);
        writes.put_accel_diagnostics(response.accel_diagnostics);
        writes.put_provider_cache_stats(response.provider_cache_stats);
        writes.put_egm_cache_stats(response.egm_cache_stats);
        Ok(())
    }
}

fn stage_trajectory_sample(
    state: &impl ObjectStateRead,
    writes: &mut StateUnitOfWork,
    sample: PropagationTickSample,
) {
    if let Some(interval) = sample.interval {
        writes.put_trajectory_interval(
            interval.interval_index,
            interval.start_time_s,
            interval.end_time_s,
            interval.trajectory,
        );
    }
    let publish_object_state = should_publish_object_state(state, sample.time_s);
    let sample_state = sample.state;
    if publish_object_state {
        writes.put_object_state_sample(sample.sample_index, sample.time_s, sample_state.clone());
    }
    writes.put_trajectory_sample(sample.sample_index, sample.time_s, sample_state);
}
