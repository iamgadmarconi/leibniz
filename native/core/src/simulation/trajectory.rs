//! Trajectory (universal dynamics) component config and runtime wrapper.
//!
//! K2: this is the single writer of `StateChannel::ObjectState` and
//! `StateChannel::Trajectory` for a lane. It always runs in
//! [`SimulationPhase::Integrate`] (the last executable phase before `Trace`)
//! and advances truth exactly once per tick. The truth model is a lane
//! property ([`LaneDynamicsModel`]): scenario-derived, coupled two-body, or an
//! analytic reference orbit with integrated attitude.

use std::{any::Any, sync::Arc};

use super::{
    ComponentClockRequirement, ComponentCommandOutputs, ComponentObjectStateRole,
    LaneDynamicsModel, SpacecraftComponentBlueprint,
    kernel::{
        ComponentCadence, ComponentContract, ComponentKind, ObjectStateStore, SimulationComponent,
        SimulationPhase, SimulationTickContext, StateChannel, StateUnitOfWork,
        clock::ClockPlan,
        dynamics::{ObjectStateRead, should_publish_object_state},
    },
};
use crate::{
    dynamics::{
        attitude::{ActuatorSuiteSpec, RigidBodySpec, torques::TorqueModelConfig},
        dynamics::ModelSpec,
        maneuvers::types::ManeuverPlan,
        propagation::{
            PropagationLaneRuntime, PropagationOptions, PropagationRequest, PropagationService,
            PropagationTickInterval, PropagationTickSample,
        },
    },
    environment::magnetics::MagneticFieldConfig,
    mission::{
        scenario::ScenarioSpec,
        spacecraft::{Spacecraft, SpacecraftState},
    },
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
        state_layout::StateLayout,
        units::GravParam,
        validation::{Validatable, Validated},
    },
};

/// Frozen K2 component id for the dynamics component synthesized from a lane
/// dynamics spec, so record provenance and command-binding behavior match the
/// explicit-component path. Single-sourced: the compiler synthesizes it and
/// `SimulatedSpacecraft::validate` reserves it against user component ids.
pub(in crate::simulation) const SYNTHESIZED_DYNAMICS_COMPONENT_ID: &str = "trajectory";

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

/// Live command bindings feeding a dynamics lane from same-lane FSW components.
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

/// Inputs to [`TrajectoryComponent::prepare`].
///
/// Carries the lane dynamics model, environmental torques, and truth magnetic
/// field (lane properties in K2) alongside the propagation inputs.
pub(in crate::simulation) struct TrajectoryPrepareParams {
    pub(in crate::simulation) component_id: String,
    pub(in crate::simulation) spacecraft: Spacecraft,
    pub(in crate::simulation) initial_state: SpacecraftState,
    pub(in crate::simulation) scenario: Arc<Validated<ScenarioSpec>>,
    pub(in crate::simulation) options: PropagationOptions,
    pub(in crate::simulation) model: LaneDynamicsModel,
    pub(in crate::simulation) maneuver_plan: ManeuverPlan,
    pub(in crate::simulation) torques: Vec<TorqueModelConfig>,
    pub(in crate::simulation) truth_magnetic_field: Option<MagneticFieldConfig>,
    pub(in crate::simulation) sub_cadence_multiplicity: u32,
    pub(in crate::simulation) command_bindings: TrajectoryCommandBindings,
}

/// Per-tick execution mode selected at prepare time.
enum TrajectoryRunMode {
    /// No control grid: emit one output sample per output-grid tick.
    OutputSample,
    /// Control grid with live command bindings: consume commands and integrate
    /// `[t_k, t_{k+1}]` in-tick (today's live-input body).
    LiveInput { dt_s: f64 },
    /// Control grid, command-free: tick-0 products are seeded and each tick
    /// emits the buffered `t_{k+1}` sample and stages the next interval so the
    /// latest committed interval is always `[t_k, t_{k+1}]`.
    CommandFree { dt_s: f64 },
}

pub(in crate::simulation) struct TrajectoryComponent {
    contract: ComponentContract,
    runtime: Option<PropagationLaneRuntime>,
    run_mode: TrajectoryRunMode,
    t_start_s: f64,
    sub_cadence_multiplicity: u32,
    command_bindings: TrajectoryCommandBindings,
}

impl TrajectoryComponent {
    pub(in crate::simulation) fn prepare(
        params: TrajectoryPrepareParams,
        clock: &ClockPlan,
        ctx: Context<'_>,
    ) -> LeibnizResult<Self> {
        let TrajectoryPrepareParams {
            component_id,
            spacecraft,
            initial_state,
            scenario,
            options,
            model,
            maneuver_plan,
            torques,
            truth_magnetic_field,
            sub_cadence_multiplicity,
            command_bindings,
        } = params;

        let has_live_inputs = command_bindings.has_live_inputs();
        let rigid_body = build_rigid_body_spec(
            &model,
            &spacecraft,
            &initial_state,
            &torques,
            truth_magnetic_field,
        )?;

        // Attitude-only reference-orbit lanes have no translational dynamics:
        // they must reject translational commands and non-empty maneuver plans.
        let attitude_only = matches!(model, LaneDynamicsModel::ReferenceOrbit { .. });
        if attitude_only {
            if command_bindings.translational_source.is_some() {
                return Err(LeibnizError::validation(
                    "reference-orbit dynamics is attitude-only and cannot consume translational \
                     guidance commands; attach a coupled two-body or scenario dynamics lane instead",
                ));
            }
            if !maneuver_plan.is_empty() {
                return Err(LeibnizError::validation(
                    "reference-orbit dynamics is attitude-only and cannot execute a maneuver plan; \
                     attach a coupled two-body or scenario dynamics lane instead",
                ));
            }
        }

        let mut request =
            PropagationRequest::new_shared(spacecraft, initial_state, scenario, options)?;
        if let Some(rigid_body) = rigid_body {
            request = request.with_rigid_body(rigid_body);
        }
        if let LaneDynamicsModel::TwoBody { mu_km3_s2 } = &model {
            request = request.with_base_model_override(ModelSpec::TwoBody {
                mu: GravParam::new(*mu_km3_s2),
            });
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
        let run_mode = match clock.control_dt_s() {
            None => TrajectoryRunMode::OutputSample,
            Some(dt_s) if has_live_inputs => TrajectoryRunMode::LiveInput { dt_s },
            Some(dt_s) => TrajectoryRunMode::CommandFree { dt_s },
        };

        let reads = if has_live_inputs {
            vec![StateChannel::Actuation]
        } else {
            Vec::new()
        };
        let mut contract = ComponentContract::new(
            component_id,
            ComponentKind::Trajectory,
            SimulationPhase::Integrate,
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
        if matches!(run_mode, TrajectoryRunMode::CommandFree { .. }) {
            // Only command-free lanes seed the tick-0 interval and hold the
            // one-interval lookahead; the dependency gates use this to decide
            // whether a latest-available Trajectory read is tick-0 safe.
            contract = contract.with_tick_zero_trajectory_seed();
        }
        Ok(Self {
            contract,
            runtime: Some(runtime),
            run_mode,
            t_start_s: clock.t_start_s(),
            sub_cadence_multiplicity,
            command_bindings,
        })
    }

    fn runtime_mut(&mut self) -> LeibnizResult<&mut PropagationLaneRuntime> {
        self.runtime.as_mut().ok_or_else(|| {
            LeibnizError::runtime("trajectory component was executed after it was finalized")
        })
    }

    /// Anchored control-grid time `t_start + n * dt`.
    ///
    /// FROZEN grid expression (shared with `ClockPlan::tick_time_s` and
    /// `build_segment_t_eval`): always multiplicative from the grid anchor,
    /// never accumulated, so tick boundaries, staged pending-sample times, and
    /// emitted sample times are bit-identical for every `n`. Accumulating
    /// (`tick.time_s + dt`) drifts 1-2 ULP from the anchored expression for
    /// inexact `dt` (e.g. 0.1 s), which exceeds the runtime's pending-sample
    /// match tolerance at large absolute times.
    fn grid_time_s(&self, index: usize, dt_s: f64) -> f64 {
        self.t_start_s + index as f64 * dt_s
    }

    /// Stage a dense interval, folding in the declared interior sub-cadence grid
    /// (a no-op when the multiplicity is 1, keeping interval content
    /// bit-identical for single-cadence lanes).
    fn stage_interval(
        &self,
        writes: &mut StateUnitOfWork,
        interval: PropagationTickInterval,
    ) -> LeibnizResult<()> {
        let interval = self.enrich_interval(interval)?;
        writes.put_trajectory_interval(
            interval.interval_index,
            interval.start_time_s,
            interval.end_time_s,
            interval.trajectory,
        );
        Ok(())
    }

    fn enrich_interval(
        &self,
        interval: PropagationTickInterval,
    ) -> LeibnizResult<PropagationTickInterval> {
        let m = self.sub_cadence_multiplicity;
        if m <= 1 {
            return Ok(interval);
        }
        let span = interval.end_time_s - interval.start_time_s;
        if span <= 0.0 {
            return Ok(interval);
        }
        let mut times: Vec<f64> = interval.trajectory.times().to_vec();
        for j in 1..m {
            times.push(interval.start_time_s + span * (j as f64) / (m as f64));
        }
        times.sort_by(f64::total_cmp);
        times.dedup_by(|a, b| (*a - *b).abs() <= ClockPlan::ENDPOINT_TOL_S);
        let resampled = interval.trajectory.sample_at(&times)?;
        Ok(PropagationTickInterval {
            interval_index: interval.interval_index,
            start_time_s: interval.start_time_s,
            end_time_s: interval.end_time_s,
            trajectory: Arc::new(resampled),
        })
    }

    fn stage_sample(
        &self,
        state: &impl ObjectStateRead,
        writes: &mut StateUnitOfWork,
        sample: PropagationTickSample,
    ) -> LeibnizResult<()> {
        if let Some(interval) = sample.interval {
            self.stage_interval(writes, interval)?;
        }
        let publish_object_state = should_publish_object_state(state, sample.time_s);
        let sample_state = sample.state;
        if publish_object_state {
            writes.put_object_state_sample(
                sample.sample_index,
                sample.time_s,
                sample_state.clone(),
            );
        }
        writes.put_trajectory_sample(sample.sample_index, sample.time_s, sample_state);
        Ok(())
    }

    fn tick_output_sample(
        &mut self,
        context: SimulationTickContext<'_>,
        writes: &mut StateUnitOfWork,
    ) -> LeibnizResult<()> {
        let tick = context.tick();
        let runtime = self.runtime_mut()?;
        if let Some(sample) = runtime.advance_to(tick.time_s)? {
            self.stage_sample(context.local_state(), writes, sample)?;
        }
        Ok(())
    }

    fn tick_live_input(
        &mut self,
        context: SimulationTickContext<'_>,
        writes: &mut StateUnitOfWork,
        dt_s: f64,
    ) -> LeibnizResult<()> {
        let tick = context.tick();
        {
            let runtime = self.runtime_mut()?;
            if let Some(sample) = runtime.advance_to(tick.time_s)? {
                self.stage_sample(context.local_state(), writes, sample)?;
            }
        }
        if let Some(source) = self.command_bindings.actuator_source.clone() {
            let command = context
                .local_state()
                .latest_actuator_command_sample(&source)
                .ok_or_else(|| {
                    LeibnizError::runtime(format!(
                        "trajectory component '{}' requires actuator command sample from '{}' at tick {} (t={} s)",
                        self.contract.id(), source, tick.index, tick.time_s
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
            let commands = command.commands.clone();
            self.runtime_mut()?.set_held_attitude_commands(commands)?;
        }
        if let Some(source) = self.command_bindings.translational_source.clone() {
            let command = context
                .local_state()
                .latest_translational_command_sample(&source)
                .ok_or_else(|| {
                    LeibnizError::runtime(format!(
                        "trajectory component '{}' requires translational command sample from '{}' at tick {} (t={} s)",
                        self.contract.id(), source, tick.index, tick.time_s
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
                self.runtime_mut()?
                    .apply_inertial_delta_v(tick.time_s, delta_v_km_s)?;
            }
        }
        let interval_end_s = {
            let next_tick_time_s = self.grid_time_s(tick.index + 1, dt_s);
            let runtime = self.runtime_mut()?;
            next_tick_time_s.min(runtime.t_end_s())
        };
        if let Some(interval) = self.runtime_mut()?.advance_interval_to(interval_end_s)? {
            self.stage_interval(writes, interval)?;
        }
        if let Some(sample) = self.runtime_mut()?.advance_to(interval_end_s)? {
            self.stage_sample(context.local_state(), writes, sample)?;
        }
        Ok(())
    }

    fn tick_command_free(
        &mut self,
        context: SimulationTickContext<'_>,
        writes: &mut StateUnitOfWork,
        dt_s: f64,
    ) -> LeibnizResult<()> {
        let tick = context.tick();
        // Emit the buffered t_{k+1} sample staged by the previous tick (or the
        // compile-time seed for tick 0). Anchored grid expression: must be
        // bit-identical to the lookahead end staged by the previous tick.
        let emit_time_s = {
            let next_tick_time_s = self.grid_time_s(tick.index + 1, dt_s);
            let runtime = self.runtime_mut()?;
            next_tick_time_s.min(runtime.t_end_s())
        };
        if let Some(sample) = self.runtime_mut()?.advance_to(emit_time_s)? {
            self.stage_sample(context.local_state(), writes, sample)?;
        }
        // Stage the NEXT interval [t_{k+1}, t_{k+2}] unless this is the final
        // tick (no lookahead past t_end).
        let t_end_s = self.runtime_mut()?.t_end_s();
        let lookahead_end_s = self.grid_time_s(tick.index + 2, dt_s).min(t_end_s);
        if lookahead_end_s > emit_time_s + ClockPlan::ENDPOINT_TOL_S
            && let Some(interval) = self.runtime_mut()?.advance_interval_to(lookahead_end_s)?
        {
            self.stage_interval(writes, interval)?;
        }
        Ok(())
    }
}

/// Build the rigid-body composition spec (if any) for a lane dynamics model.
fn build_rigid_body_spec(
    model: &LaneDynamicsModel,
    spacecraft: &Spacecraft,
    initial_state: &SpacecraftState,
    torques: &[TorqueModelConfig],
    truth_magnetic_field: Option<MagneticFieldConfig>,
) -> LeibnizResult<Option<RigidBodySpec>> {
    let StateLayout::RigidBody(layout) = initial_state.state_layout() else {
        // Translational truth: no attitude dynamics. Reference-orbit truth
        // requires an attitude-only rigid-body state.
        if matches!(model, LaneDynamicsModel::ReferenceOrbit { .. }) {
            return Err(LeibnizError::validation(
                "reference-orbit dynamics requires an attitude-only RigidBody initial state \
                 carrying attitude and angular rate",
            ));
        }
        return Ok(None);
    };

    let reference_orbit = match (model, layout.coupled()) {
        (LaneDynamicsModel::Scenario | LaneDynamicsModel::TwoBody { .. }, true) => None,
        (LaneDynamicsModel::Scenario | LaneDynamicsModel::TwoBody { .. }, false) => {
            return Err(LeibnizError::validation(
                "scenario/two-body dynamics requires a coupled RigidBody initial state; \
                 attitude-only states carry no translational dynamics",
            ));
        }
        (LaneDynamicsModel::ReferenceOrbit { orbit }, false) => Some(orbit.clone()),
        (LaneDynamicsModel::ReferenceOrbit { .. }, true) => {
            return Err(LeibnizError::validation(
                "reference-orbit dynamics requires an attitude-only RigidBody initial state, \
                 not a coupled layout",
            ));
        }
    };

    let attitude = spacecraft.attitude().ok_or_else(|| {
        LeibnizError::validation(
            "rigid-body truth propagation requires spacecraft.attitude mass properties and \
             actuator hardware",
        )
    })?;

    if !attitude.magnetorquers().is_empty() && truth_magnetic_field.is_none() {
        return Err(LeibnizError::validation(
            "rigid-body truth propagation with magnetorquers requires a truth magnetic field; \
             set dynamics.truth_magnetic_field so magnetorquer torque can be realized",
        ));
    }

    let actuators = ActuatorSuiteSpec {
        reaction_wheels: attitude.reaction_wheels().to_vec(),
        magnetorquers: attitude.magnetorquers().to_vec(),
        magnetic_field: truth_magnetic_field,
        cmgs: attitude.cmgs().to_vec(),
        rcs: spacecraft.propulsion().cloned(),
    };

    Ok(Some(RigidBodySpec {
        mass_properties: attitude.mass_properties().clone(),
        layout,
        torques: torques.to_vec(),
        reference_orbit,
        actuators: Some(actuators),
    }))
}

impl SimulationComponent for TrajectoryComponent {
    fn contract(&self) -> &ComponentContract {
        &self.contract
    }

    fn seed(
        &mut self,
        state: &ObjectStateStore,
        writes: &mut StateUnitOfWork,
    ) -> LeibnizResult<()> {
        let TrajectoryRunMode::CommandFree { dt_s } = self.run_mode else {
            return Ok(());
        };
        // Stage the tick-0 products: sample(t_0), the dense interval
        // [t_0, t_1], and the buffered t_1 sample (held in the runtime). The
        // object state at t_0 is already the kernel seed, so `stage_sample`
        // skips re-publishing it (only the trajectory sample lands here).
        let t_start_s = self.t_start_s;
        let first_sample = self.runtime_mut()?.advance_to(t_start_s)?;
        if let Some(sample) = first_sample {
            self.stage_sample(state, writes, sample)?;
        }
        let t_end_s = self.runtime_mut()?.t_end_s();
        let interval_end_s = self.grid_time_s(1, dt_s).min(t_end_s);
        if interval_end_s > t_start_s + ClockPlan::ENDPOINT_TOL_S
            && let Some(interval) = self.runtime_mut()?.advance_interval_to(interval_end_s)?
        {
            self.stage_interval(writes, interval)?;
        }
        Ok(())
    }

    fn tick(
        &mut self,
        context: SimulationTickContext<'_>,
        writes: &mut StateUnitOfWork,
    ) -> LeibnizResult<bool> {
        match self.run_mode {
            TrajectoryRunMode::OutputSample => self.tick_output_sample(context, writes)?,
            TrajectoryRunMode::LiveInput { dt_s } => self.tick_live_input(context, writes, dt_s)?,
            TrajectoryRunMode::CommandFree { dt_s } => {
                self.tick_command_free(context, writes, dt_s)?
            }
        }
        Ok(true)
    }

    fn finalize(
        &mut self,
        state: &ObjectStateStore,
        writes: &mut StateUnitOfWork,
    ) -> LeibnizResult<()> {
        let final_sample = self
            .runtime
            .as_mut()
            .ok_or_else(|| {
                LeibnizError::runtime("trajectory component was finalized more than once")
            })?
            .advance_to_end()?;
        if let Some(sample) = final_sample {
            self.stage_sample(state, writes, sample)?;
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
