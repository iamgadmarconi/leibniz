//! Trajectory (universal dynamics) component config and runtime wrapper.
//!
//! K2: this is the single writer of `StateChannel::ObjectState` and
//! `StateChannel::Trajectory` for a lane. It always runs in
//! [`SimulationPhase::Integrate`] (the last executable phase before `Trace`)
//! and advances truth exactly once per tick. The truth model is a lane
//! property ([`LaneDynamicsModel`]): scenario-derived, coupled two-body, or an
//! analytic reference orbit with integrated attitude.

use std::sync::Arc;

use super::{
    LaneDynamicsModel,
    kernel::{
        CommandState, ComponentCadence, ComponentContract, ComponentKind, ComponentStateReader,
        ComponentTickOutcome, CrossObjectStateRead, ObjectStateSample, SimulationComponent,
        SimulationPhase, SimulationTickContext, StatePort, StateReadDependency, StateUnitOfWork,
        clock::ClockPlan, environment::ResolvedSimulationEnvironment,
    },
    rpo::RpoDynamicsSafetyArming,
};
use crate::{
    dynamics::{
        attitude::{ActuatorSuiteSpec, RigidBodySpec, torques::TorqueModelConfig},
        dynamics::ModelSpec,
        maneuvers::types::ManeuverPlan,
        propagation::{
            ArmedTickEventSource, EnvironmentDemand, EventOptions, PropagationLaneRuntime,
            PropagationOptions, PropagationRequest, PropagationService, PropagationTickInterval,
            PropagationTickSample,
        },
        rpo::{
            PreparedSafetyCondition, RelativeState, SafetyMonitor, ScriptedAttitudeMode,
            TargetAttitudeSource, TargetEphemeris, TrajectoryTargetEphemeris,
            events::{SAFETY_EVENT_GTOL, SAFETY_EVENT_XTOL_S, build_safety_event_fn},
        },
    },
    environment::magnetics::MagneticFieldConfig,
    mission::{
        scenario::ScenarioSpec,
        spacecraft::{Spacecraft, SpacecraftState},
    },
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        rigid_body_layout::RigidBodyLayout,
        state_layout::StateLayout,
        units::GravitationalParameterKm3S2,
        validation::{Validatable, Validated},
    },
};

/// Frozen K2 component id for the dynamics component synthesized from a lane
/// dynamics spec, so record provenance and command-binding behavior match the
/// explicit-component path. Single-sourced: the compiler synthesizes it and
/// `SimulatedSpacecraft::validate` reserves it against user component ids.
pub(in crate::simulation) const SYNTHESIZED_DYNAMICS_COMPONENT_ID: &str = "trajectory";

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
    /// Safety-event arming contract handed down by the lane's RPO component
    /// (K4): `(arming source component id, arming)`. Live-input mode only.
    pub(in crate::simulation) safety_arming: Option<(String, RpoDynamicsSafetyArming)>,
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

/// Prepared safety-event arming state for one live-input dynamics lane (K4).
///
/// Built once at prepare time from the RPO config's
/// [`RpoDynamicsSafetyArming`]; per tick the FSW's `EventArmingSample` selects
/// the armed subset of `armable`.
#[derive(Debug)]
struct TrajectorySafetyArming {
    /// Component id of the FSW component publishing per-tick arming samples.
    arming_source: String,
    /// Target lane whose Trajectory channel supplies the ephemeris.
    target_object_id: String,
    /// Prepared armable conditions `(condition index, prepared)` —
    /// Abort/Terminate policies only (mirrors `SafetyMonitor::armed_snapshot`).
    armable: Vec<(usize, PreparedSafetyCondition)>,
    /// Frozen condition ids by condition index.
    condition_ids: Vec<String>,
    /// Coupled rigid-body layout of this lane's flat truth state.
    layout: RigidBodyLayout,
}

pub(in crate::simulation) struct TrajectoryComponent {
    contract: ComponentContract,
    prepared_request: Option<Validated<PropagationRequest>>,
    environment_demand: EnvironmentDemand,
    runtime: Option<PropagationLaneRuntime>,
    run_mode: TrajectoryRunMode,
    t_start_s: f64,
    sub_cadence_multiplicity: u32,
    command_bindings: TrajectoryCommandBindings,
    safety_arming: Option<TrajectorySafetyArming>,
}

/// Prepare the lane's safety-event arming state (K4), rejecting arming on
/// lanes that cannot host it (no live command inputs, or a truth state
/// without a coupled rigid-body layout carrying the chaser `r`, `v` blocks).
fn prepare_safety_arming(
    request: Option<(String, RpoDynamicsSafetyArming)>,
    has_live_inputs: bool,
    initial_state: &SpacecraftState,
) -> LeibnizResult<Option<TrajectorySafetyArming>> {
    let Some((arming_source, arming)) = request else {
        return Ok(None);
    };
    if !has_live_inputs {
        return Err(LeibnizError::validation(
            "dynamics safety arming requires a live-input dynamics lane driven by an FSW \
             component publishing per-tick commands",
        ));
    }
    let StateLayout::RigidBody(layout) = initial_state.state_layout() else {
        return Err(LeibnizError::validation(
            "dynamics safety arming requires a coupled RigidBody initial state carrying the \
             chaser translational blocks",
        ));
    };
    if !layout.coupled() {
        return Err(LeibnizError::validation(
            "dynamics safety arming requires a coupled RigidBody initial state; attitude-only \
             layouts carry no translational safety margins",
        ));
    }
    let monitor = SafetyMonitor::new(&arming.safety)?;
    let armable = monitor.armed_snapshot();
    let condition_ids = (0..arming.safety.conditions.len())
        .map(|index| monitor.condition_id(index))
        .collect();
    Ok(Some(TrajectorySafetyArming {
        arming_source,
        target_object_id: arming.target_object_id,
        armable,
        condition_ids,
        layout,
    }))
}

impl TrajectoryComponent {
    pub(in crate::simulation) fn prepare(
        params: TrajectoryPrepareParams,
        clock: &ClockPlan,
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
            safety_arming,
        } = params;

        let has_live_inputs = command_bindings.has_live_inputs();
        let safety_arming = prepare_safety_arming(safety_arming, has_live_inputs, &initial_state)?;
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
                mu: GravitationalParameterKm3S2::new(*mu_km3_s2)?,
            });
        }
        let prepared_request = request.with_plan(maneuver_plan).validate()?;
        let environment_demand = prepared_request.as_ref().environment_demand()?;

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

        let mut reads = vec![StateReadDependency::new(StatePort::object_state(
            component_id.as_str(),
        ))];
        let mut same_tick_reads = Vec::new();
        if let Some(source) = command_bindings.actuator_source.as_deref() {
            same_tick_reads.push(StatePort::actuator_command(source));
        }
        if let Some(source) = command_bindings.translational_source.as_deref() {
            same_tick_reads.push(StatePort::translational_command(source));
        }
        if let Some(arming) = &safety_arming {
            same_tick_reads.push(StatePort::event_arming(&arming.arming_source));
        }
        reads.extend(
            same_tick_reads
                .iter()
                .cloned()
                .map(StateReadDependency::same_tick),
        );
        let mut contract = ComponentContract::new(
            component_id.as_str(),
            ComponentKind::Trajectory,
            SimulationPhase::Integrate,
            cadence,
            reads,
            vec![
                StatePort::object_state(component_id.as_str()),
                StatePort::trajectory_sample(component_id.as_str()),
                StatePort::trajectory_interval(component_id.as_str()),
                StatePort::trajectory(component_id.as_str()),
                StatePort::located_event(component_id.as_str()),
                StatePort::event(component_id.as_str()),
                StatePort::maneuver_report(component_id.as_str()),
                StatePort::accel_diagnostics(component_id.as_str()),
                StatePort::torque_diagnostics(component_id.as_str()),
            ],
        );
        if !same_tick_reads.is_empty() {
            contract = contract.with_same_tick_reads(same_tick_reads);
        }
        if matches!(run_mode, TrajectoryRunMode::CommandFree { .. }) {
            // Only command-free lanes seed the tick-0 interval and hold the
            // one-interval lookahead; the dependency gates use this to decide
            // whether a latest-available Trajectory read is tick-0 safe.
            contract = contract.with_tick_zero_trajectory_seed();
        }
        if let Some(arming) = &safety_arming {
            // The armed-margin event samples the target lane's latest dense
            // interval; the target is command-free/tick-0-seeded
            // (compile-enforced, see the interval-visibility fork), so its
            // latest interval covers [t_k, t_{k+1}] at every phase of tick k.
            contract = contract.with_cross_object_reads(vec![CrossObjectStateRead::new(
                arming.target_object_id.clone(),
                StatePort::trajectory_interval(SYNTHESIZED_DYNAMICS_COMPONENT_ID),
            )]);
        }
        Ok(Self {
            contract,
            prepared_request: Some(prepared_request),
            environment_demand,
            runtime: None,
            run_mode,
            t_start_s: clock.t_start_s(),
            sub_cadence_multiplicity,
            command_bindings,
            safety_arming,
        })
    }

    fn runtime_mut(&mut self) -> LeibnizResult<&mut PropagationLaneRuntime> {
        self.runtime.as_mut().ok_or_else(|| {
            LeibnizError::runtime(format!(
                "trajectory component '{}' used before execution initialization",
                self.contract.id()
            ))
        })
    }

    pub(in crate::simulation) fn environment_demand(&self) -> &EnvironmentDemand {
        &self.environment_demand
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
        let interval = enrich_interval(interval, self.sub_cadence_multiplicity)?;
        writes.put_trajectory_interval(
            interval.interval_index,
            interval.start_time_s,
            interval.end_time_s,
            interval.trajectory,
        );
        Ok(())
    }

    fn stage_sample(
        &self,
        latest_object_state: Option<&ObjectStateSample>,
        writes: &mut StateUnitOfWork,
        sample: PropagationTickSample,
    ) -> LeibnizResult<bool> {
        let terminal = sample.terminal;
        if let Some(interval) = sample.interval {
            self.stage_interval(writes, interval)?;
        }
        let publish_object_state = should_publish_object_state(latest_object_state, sample.time_s);
        let sample_state = sample.state;
        if publish_object_state {
            writes.put_dynamics_state_sample(sample.sample_index, sample.time_s, sample_state);
        } else {
            let existing = latest_object_state.ok_or_else(|| {
                LeibnizError::runtime(
                    "simulation trajectory projection has no authoritative object-state sample",
                )
            })?;
            // The kernel seed may preserve an absolute `TimeTag` while the
            // prepared propagation emits the same physical row on the
            // normalized epoch-relative axis. Object truth owns that typed
            // metadata; only the canonical numeric row must agree here.
            if existing.state.to_state_vector() != sample_state.to_state_vector() {
                return Err(LeibnizError::runtime(
                    "simulation trajectory projection numeric row disagrees with the authoritative object state at the same time",
                ));
            }
            writes.put_trajectory_state_projection(
                sample.sample_index,
                sample.time_s,
                Arc::clone(&existing.state),
            );
        }
        Ok(terminal)
    }

    fn tick_output_sample(
        &mut self,
        context: SimulationTickContext<'_>,
        writes: &mut StateUnitOfWork,
    ) -> LeibnizResult<bool> {
        let tick = context.tick();
        let runtime = self.runtime_mut()?;
        if let Some(sample) = runtime.advance_to(tick.time_s)? {
            return self.stage_sample(
                context
                    .local_state()
                    .latest_object_state_sample(SYNTHESIZED_DYNAMICS_COMPONENT_ID)?,
                writes,
                sample,
            );
        }
        Ok(false)
    }

    fn tick_live_input(
        &mut self,
        context: SimulationTickContext<'_>,
        writes: &mut StateUnitOfWork,
        dt_s: f64,
    ) -> LeibnizResult<bool> {
        let tick = context.tick();
        {
            let runtime = self.runtime_mut()?;
            if let Some(sample) = runtime.advance_to(tick.time_s)? {
                let terminal = self.stage_sample(
                    context
                        .local_state()
                        .latest_object_state_sample(SYNTHESIZED_DYNAMICS_COMPONENT_ID)?,
                    writes,
                    sample,
                )?;
                if terminal {
                    return Ok(true);
                }
            }
        }
        if let Some(source) = self.command_bindings.actuator_source.clone() {
            let command = context
                .local_state()
                .latest_actuator_command_sample(&source)?
                .ok_or_else(|| {
                    LeibnizError::runtime(format!(
                        "trajectory component '{}' requires actuator command state from '{}' at tick {} (t={} s)",
                        self.contract.id(),
                        source,
                        tick.index,
                        tick.time_s
                    ))
                })?;
            match &command.state {
                CommandState::Active(commands) => {
                    if (command.time_s - tick.time_s).abs() > ClockPlan::ENDPOINT_TOL_S {
                        return Err(LeibnizError::runtime(format!(
                            "trajectory component '{}' actuator command state from '{}' is stale at tick {}: command time {} s, tick time {} s",
                            self.contract.id(),
                            source,
                            tick.index,
                            command.time_s,
                            tick.time_s
                        )));
                    }
                    self.runtime_mut()?
                        .set_held_attitude_commands(commands.clone())?;
                }
                CommandState::Ceased => self.runtime_mut()?.clear_held_attitude_commands()?,
            }
        }
        if let Some(source) = self.command_bindings.translational_source.clone() {
            let command = context
                .local_state()
                .latest_translational_command_sample(&source)?
                .ok_or_else(|| {
                    LeibnizError::runtime(format!(
                        "trajectory component '{}' requires translational command state from '{}' at tick {} (t={} s)",
                        self.contract.id(),
                        source,
                        tick.index,
                        tick.time_s
                    ))
                })?;
            if let CommandState::Active(payload) = &command.state {
                if (command.time_s - tick.time_s).abs() > ClockPlan::ENDPOINT_TOL_S {
                    return Err(LeibnizError::runtime(format!(
                        "trajectory component '{}' translational command state from '{}' is stale at tick {}: command time {} s, tick time {} s",
                        self.contract.id(),
                        source,
                        tick.index,
                        command.time_s,
                        tick.time_s
                    )));
                }
                if let Some(delta_v_km_s) = payload.resolved_delta_v_inertial_km_s {
                    self.runtime_mut()?
                        .apply_inertial_delta_v(tick.time_s, delta_v_km_s)?;
                }
            }
        }
        let interval_end_s = {
            let next_tick_time_s = self.grid_time_s(tick.index + 1, dt_s);
            let runtime = self.runtime_mut()?;
            next_tick_time_s.min(runtime.t_end_s())
        };
        let staged_interval = match self.armed_tick_preparation(&context, interval_end_s)? {
            Some(prepared) => {
                let ArmedTickPreparation {
                    armed,
                    condition_ids,
                    ephemeris,
                    layout,
                } = prepared;
                let mut handler =
                    ArmedSafetyTickHandler::new(armed, condition_ids, &ephemeris, layout)?;
                let interval = self
                    .runtime_mut()?
                    .advance_interval_to_armed(interval_end_s, &mut handler)?;
                // The dynamics NEVER terminates the run and never applies
                // policies — it only locates and records; the FSW observes
                // the LocatedEventSamples at the next tick boundary (or at
                // finalize for final-tick events) and dispatches
                // Terminate/Abort.
                for hit in handler.into_hits() {
                    writes.put_located_event_sample(
                        tick.index,
                        hit.time_s,
                        hit.condition_index,
                        hit.condition_id,
                        hit.margin,
                        hit.state_flat,
                    );
                }
                interval
            }
            None => self.runtime_mut()?.advance_interval_to(interval_end_s)?,
        };
        if let Some(interval) = staged_interval {
            self.stage_interval(writes, interval)?;
        }
        if let Some(sample) = self.runtime_mut()?.advance_to(interval_end_s)? {
            let terminal = self.stage_sample(
                context
                    .local_state()
                    .latest_object_state_sample(SYNTHESIZED_DYNAMICS_COMPONENT_ID)?,
                writes,
                sample,
            )?;
            if terminal {
                return Ok(true);
            }
        }
        Ok(false)
    }

    /// Build the per-tick armed-event handler inputs when this live-input
    /// tick has a live armed safety set (K4). The caller owns the returned
    /// ephemeris and lends it to the [`ArmedSafetyTickHandler`] for the tick.
    ///
    /// Returns `None` (integrate event-free) when the lane has no safety
    /// arming, when the FSW's `EventArmingSample` is MISSING or STALE (the FSW
    /// has stopped — a latched terminal outcome no longer publishes arming
    /// samples), or when the armed index set is empty.
    fn armed_tick_preparation(
        &self,
        context: &SimulationTickContext<'_>,
        interval_end_s: f64,
    ) -> LeibnizResult<Option<ArmedTickPreparation>> {
        let Some(arming) = &self.safety_arming else {
            return Ok(None);
        };
        let tick = context.tick();
        let Some(sample) = context
            .local_state()
            .latest_event_arming_sample(&arming.arming_source)?
        else {
            return Ok(None);
        };
        if (sample.time_s - tick.time_s).abs() > ClockPlan::ENDPOINT_TOL_S {
            return Ok(None);
        }
        let armed: Vec<(usize, PreparedSafetyCondition)> = arming
            .armable
            .iter()
            .filter(|(index, _)| sample.armed_indices.contains(index))
            .cloned()
            .collect();
        if armed.is_empty() {
            return Ok(None);
        }
        let target_state = context
            .simulation_state()
            .object_state(&arming.target_object_id)?
            .ok_or_else(|| {
                LeibnizError::runtime(format!(
                    "trajectory component '{}' safety-arming target object '{}' was absent from the simulation snapshot",
                    self.contract.id(),
                    arming.target_object_id
                ))
            })?;
        target_state.require_lane_valid_at(interval_end_s)?;
        let interval = target_state
            .latest_trajectory_interval(SYNTHESIZED_DYNAMICS_COMPONENT_ID)?
            .ok_or_else(|| {
                LeibnizError::runtime(format!(
                    "trajectory component '{}' requires target object '{}' trajectory interval at tick {} (t={} s)",
                    self.contract.id(),
                    arming.target_object_id,
                    tick.index,
                    tick.time_s
                ))
            })?;
        // The target lane is command-free/tick-0-seeded (compile-enforced),
        // so its latest interval covers [t_k, t_{k+1}] at every phase of
        // tick k.
        if tick.time_s < interval.start_time_s - ClockPlan::ENDPOINT_TOL_S
            || interval_end_s > interval.end_time_s + ClockPlan::ENDPOINT_TOL_S
        {
            return Err(LeibnizError::runtime(format!(
                "trajectory component '{}' safety-arming target interval [{}, {}] s does not cover tick {} segment [{}, {}] s",
                self.contract.id(),
                interval.start_time_s,
                interval.end_time_s,
                tick.index,
                tick.time_s,
                interval_end_s
            )));
        }
        // Any scripted attitude source works here: only `state_at` is
        // consumed by the translational safety margins.
        let ephemeris = TrajectoryTargetEphemeris::new(
            Arc::clone(&interval.trajectory),
            TargetAttitudeSource::Scripted(ScriptedAttitudeMode::LvlhHold),
            None,
        )?;
        Ok(Some(ArmedTickPreparation {
            armed,
            condition_ids: arming.condition_ids.clone(),
            ephemeris,
            layout: arming.layout,
        }))
    }

    fn tick_command_free(
        &mut self,
        context: SimulationTickContext<'_>,
        writes: &mut StateUnitOfWork,
        dt_s: f64,
    ) -> LeibnizResult<bool> {
        let tick = context.tick();
        // Emit the buffered t_{k+1} sample staged by the previous tick (or the
        // execution seed for tick 0). Anchored grid expression: must be
        // bit-identical to the lookahead end staged by the previous tick.
        let emit_time_s = {
            let next_tick_time_s = self.grid_time_s(tick.index + 1, dt_s);
            let runtime = self.runtime_mut()?;
            next_tick_time_s.min(runtime.t_end_s())
        };
        if let Some(sample) = self.runtime_mut()?.advance_to(emit_time_s)? {
            let terminal = self.stage_sample(
                context
                    .local_state()
                    .latest_object_state_sample(SYNTHESIZED_DYNAMICS_COMPONENT_ID)?,
                writes,
                sample,
            )?;
            if terminal {
                return Ok(true);
            }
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
        Ok(false)
    }
}

/// Fold the declared interior sub-cadence grid into a dense interval (a
/// no-op when the multiplicity is 1, keeping interval content bit-identical
/// for single-cadence lanes).
///
/// The resample carries the interval's derivative rows
/// (`Trajectory::sample_at_carrying_derivatives`, state rows bit-identical to
/// a plain `sample_at`): sub-cadence readers re-sample the staged interval
/// off-knot, and a derivative-free resample would silently degrade them from
/// cubic Hermite to linear interpolation. Rigid-body intervals stay
/// derivative-free (the internal rigid-body fallback: quaternion
/// renormalization invalidates the carried derivative).
fn enrich_interval(
    interval: PropagationTickInterval,
    sub_cadence_multiplicity: u32,
) -> LeibnizResult<PropagationTickInterval> {
    let m = sub_cadence_multiplicity;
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
    let resampled = interval.trajectory.sample_at_carrying_derivatives(&times)?;
    Ok(PropagationTickInterval {
        interval_index: interval.interval_index,
        start_time_s: interval.start_time_s,
        end_time_s: interval.end_time_s,
        trajectory: Arc::new(resampled),
    })
}

/// Returns true when no object-state sample already exists at this time;
/// prevents re-publishing the kernel-seeded t_0 object state
/// (`TrajectoryComponent::seed` relies on this).
fn should_publish_object_state(latest: Option<&ObjectStateSample>, time_s: f64) -> bool {
    latest.is_none_or(|sample| (sample.time_s - time_s).abs() > ClockPlan::ENDPOINT_TOL_S)
}

/// One sub-tick safety hit located during a tick coast; staged as a
/// `LocatedEventSample` after the coast completes.
struct LocatedTickHit {
    time_s: f64,
    condition_index: usize,
    condition_id: String,
    margin: f64,
    state_flat: Vec<f64>,
}

/// Owned per-tick armed-event inputs built by
/// `TrajectoryComponent::armed_tick_preparation`: the tick body owns the
/// target ephemeris and lends it to the [`ArmedSafetyTickHandler`] so the
/// handler can cache the built event function (which borrows the ephemeris).
struct ArmedTickPreparation {
    armed: Vec<(usize, PreparedSafetyCondition)>,
    condition_ids: Vec<String>,
    ephemeris: TrajectoryTargetEphemeris,
    layout: RigidBodyLayout,
}

/// Boxed frozen safety-margin evaluator (`build_safety_event_fn`) borrowing
/// the tick's target ephemeris.
type SafetyEventFn<'a> = Box<dyn Fn(f64, &[f64]) -> LeibnizResult<f64> + 'a>;

/// Per-tick armed-event source implementing the frozen RPO safety-event
/// semantics over the lane coast (ported from the retired RPO armed-segment
/// stepping path): the min armed positive-safe margin is the
/// terminal falling event; each refined hit is identified by argmin margin,
/// recorded, and disarmed for the remainder of the tick (frozen stitching
/// rule).
struct ArmedSafetyTickHandler<'a> {
    armed: Vec<(usize, PreparedSafetyCondition)>,
    condition_ids: Vec<String>,
    ephemeris: &'a TrajectoryTargetEphemeris,
    layout: RigidBodyLayout,
    /// Cached event function for the CURRENT armed set (frozen evaluator:
    /// `build_safety_event_fn`). `margin` is called once per accepted
    /// integrator step plus per refinement iteration, so rebuilding the
    /// function (and cloning the armed set) per evaluation is pure overhead;
    /// it is rebuilt only when a hit disarms a condition.
    event_fn: Option<SafetyEventFn<'a>>,
    hits: Vec<LocatedTickHit>,
}

impl<'a> ArmedSafetyTickHandler<'a> {
    fn new(
        armed: Vec<(usize, PreparedSafetyCondition)>,
        condition_ids: Vec<String>,
        ephemeris: &'a TrajectoryTargetEphemeris,
        layout: RigidBodyLayout,
    ) -> LeibnizResult<Self> {
        for (index, _) in &armed {
            if *index >= condition_ids.len() {
                return Err(LeibnizError::validation(format!(
                    "armed safety condition index {index} is outside the {} condition ids",
                    condition_ids.len(),
                )));
            }
        }
        let event_fn = Some(Self::build_event_fn(&armed, ephemeris, layout)?);
        Ok(Self {
            armed,
            condition_ids,
            ephemeris,
            layout,
            event_fn,
            hits: Vec::new(),
        })
    }

    /// Build the frozen min-armed-margin evaluator for the given armed set
    /// (`build_safety_event_fn` takes the set by value, hence the one clone
    /// per armed-set lifetime).
    fn build_event_fn(
        armed: &[(usize, PreparedSafetyCondition)],
        ephemeris: &'a TrajectoryTargetEphemeris,
        layout: RigidBodyLayout,
    ) -> LeibnizResult<SafetyEventFn<'a>> {
        Ok(Box::new(build_safety_event_fn(
            armed.to_vec(),
            ephemeris,
            layout,
        )?))
    }

    fn into_hits(self) -> Vec<LocatedTickHit> {
        self.hits
    }
}

impl ArmedTickEventSource for ArmedSafetyTickHandler<'_> {
    fn options(&self) -> EventOptions {
        // Frozen safety-event numerics (M10, re-frozen for K4): terminal
        // falling crossing refined to SAFETY_EVENT_XTOL_S / SAFETY_EVENT_GTOL.
        EventOptions {
            direction: -1,
            terminal: true,
            xtol: SAFETY_EVENT_XTOL_S,
            gtol: SAFETY_EVENT_GTOL,
        }
    }

    fn margin(&mut self, t: f64, y: &[f64]) -> LeibnizResult<f64> {
        // Frozen evaluator: the min positive-safe margin over the armed
        // subset on the truth relative state (`build_safety_event_fn`),
        // cached for the armed set's lifetime.
        let event_fn = self.event_fn.as_ref().ok_or_else(|| {
            LeibnizError::runtime(
                "armed safety event margin requested after every condition was disarmed",
            )
        })?;
        event_fn(t, y)
    }

    fn on_event(&mut self, t_e: f64, y_e: &[f64]) -> LeibnizResult<bool> {
        if !t_e.is_finite() {
            return Err(LeibnizError::validation(format!(
                "armed safety event time must be finite, got {t_e}"
            )));
        }
        if y_e.len() != self.layout.dim() {
            return Err(LeibnizError::validation(format!(
                "armed safety event state has length {}, expected layout dimension {}",
                y_e.len(),
                self.layout.dim(),
            )));
        }
        if y_e.iter().any(|value| !value.is_finite()) {
            return Err(LeibnizError::validation(
                "armed safety event state must contain only finite values",
            ));
        }
        // Frozen argmin block: identify the fired condition as the argmin
        // margin over the armed subset at (t_e, y_e).
        let (target_r_e, target_v_e) = self.ephemeris.state_at(t_e)?;
        let rel_e = RelativeState::compute_translational(
            target_r_e,
            target_v_e,
            [y_e[0], y_e[1], y_e[2]],
            [y_e[3], y_e[4], y_e[5]],
        )?;
        let mut fired: Option<(usize, f64)> = None;
        for (index, prepared) in &self.armed {
            let margin = prepared.margin(&rel_e)?;
            if fired.is_none_or(|(_, current)| margin.total_cmp(&current).is_lt()) {
                fired = Some((*index, margin));
            }
        }
        let (fired_index, fired_margin) = fired.ok_or_else(|| {
            LeibnizError::validation("armed safety event hit with an empty armed set")
        })?;
        let condition_id = self
            .condition_ids
            .get(fired_index)
            .cloned()
            .ok_or_else(|| {
                LeibnizError::validation(format!(
                    "armed safety event fired unknown condition index {fired_index}"
                ))
            })?;
        let remaining: Vec<_> = self
            .armed
            .iter()
            .filter(|(index, _)| *index != fired_index)
            .cloned()
            .collect();
        let next_event_fn = if remaining.is_empty() {
            None
        } else {
            Some(Self::build_event_fn(
                &remaining,
                self.ephemeris,
                self.layout,
            )?)
        };

        self.hits.push(LocatedTickHit {
            time_s: t_e,
            condition_index: fired_index,
            condition_id,
            margin: fired_margin,
            state_flat: y_e.to_vec(),
        });
        // Frozen stitching rule: the fired condition is disarmed for the
        // remainder of this tick; the FSW re-arms (or latches) at k+1. The
        // armed set changed, so the cached event function is rebuilt.
        self.armed = remaining;
        self.event_fn = next_event_fn;
        Ok(!self.armed.is_empty())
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

    fn initialize(
        &mut self,
        environment: &ResolvedSimulationEnvironment,
        writes: &mut StateUnitOfWork,
    ) -> LeibnizResult<()> {
        let request = self.prepared_request.take().ok_or_else(|| {
            LeibnizError::runtime(format!(
                "trajectory component '{}' lost its prepared request before execution initialization",
                self.contract.id()
            ))
        })?;
        let lane_environment = environment.context_for(&self.environment_demand)?;
        let prepared = PropagationService::prepare_validated_with_execution_environment(
            request,
            lane_environment.force,
            lane_environment.providers,
        )?;
        let runtime = PropagationLaneRuntime::new(prepared);
        let initial_truth_state = runtime.initial_truth_state()?;
        writes.put_object_state_sample(0, self.t_start_s, initial_truth_state);
        self.runtime = Some(runtime);
        Ok(())
    }

    fn seed(
        &mut self,
        state: ComponentStateReader<'_>,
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
            self.stage_sample(
                state.latest_object_state_sample(SYNTHESIZED_DYNAMICS_COMPONENT_ID)?,
                writes,
                sample,
            )?;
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
    ) -> LeibnizResult<ComponentTickOutcome> {
        let terminal = match self.run_mode {
            TrajectoryRunMode::OutputSample => self.tick_output_sample(context, writes)?,
            TrajectoryRunMode::LiveInput { dt_s } => self.tick_live_input(context, writes, dt_s)?,
            TrajectoryRunMode::CommandFree { dt_s } => {
                self.tick_command_free(context, writes, dt_s)?
            }
        };
        Ok(if terminal {
            ComponentTickOutcome::LaneTerminated
        } else {
            ComponentTickOutcome::Continue
        })
    }

    fn finalize(
        self: Box<Self>,
        state: ComponentStateReader<'_>,
        writes: &mut StateUnitOfWork,
    ) -> LeibnizResult<()> {
        let mut component = *self;
        let final_sample = component.runtime_mut()?.advance_to_end()?;
        if let Some(sample) = final_sample {
            component.stage_sample(
                state.latest_object_state_sample(SYNTHESIZED_DYNAMICS_COMPONENT_ID)?,
                writes,
                sample,
            )?;
        }
        let runtime = component.runtime.take().ok_or_else(|| {
            LeibnizError::runtime(format!(
                "trajectory component '{}' finalized before execution initialization",
                component.contract.id()
            ))
        })?;
        let response = runtime.finish()?;
        writes.put_trajectory(response.trajectory);
        writes.put_event(response.event);
        writes.put_maneuver_report(response.maneuver_report);
        writes.put_accel_diagnostics(response.accel_diagnostics);
        writes.put_torque_diagnostics(response.torque_diagnostics);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        dynamics::{
            dynamics::context::UnitSystem,
            rpo::{KeepOutZoneShape, SafetyConditionSpec, SafetyConfig, ViolationPolicy},
            trajectory::{Trajectory, TrajectoryMetadata},
        },
        environment::frames::Frame,
        mission::spacecraft::{FrameSpec, TimeTag},
    };

    const MU_EARTH_KM3_S2: f64 = 398600.4418;
    const R_KM: f64 = 7000.0;

    /// Analytic circular orbit in the inertial x-y plane.
    fn circular_state(t: f64) -> ([f64; 3], [f64; 3], [f64; 3]) {
        let n = (MU_EARTH_KM3_S2 / (R_KM * R_KM * R_KM)).sqrt();
        let v_c = (MU_EARTH_KM3_S2 / R_KM).sqrt();
        let (s, c) = (n * t).sin_cos();
        let r = [R_KM * c, R_KM * s, 0.0];
        let v = [-v_c * s, v_c * c, 0.0];
        let a = [
            -MU_EARTH_KM3_S2 / (R_KM * R_KM * R_KM) * r[0],
            -MU_EARTH_KM3_S2 / (R_KM * R_KM * R_KM) * r[1],
            0.0,
        ];
        (r, v, a)
    }

    fn circular_target_ephemeris() -> TrajectoryTargetEphemeris {
        let step_s = 10.0;
        let duration_s = 120.0;
        let n_points = (duration_s / step_s) as usize + 1;
        let times: Vec<f64> = (0..n_points).map(|i| i as f64 * step_s).collect();
        let mut states = Vec::with_capacity(6 * n_points);
        let mut derivs = Vec::with_capacity(6 * n_points);
        for &t in &times {
            let (r, v, a) = circular_state(t);
            states.extend_from_slice(&r);
            states.extend_from_slice(&v);
            derivs.extend_from_slice(&v);
            derivs.extend_from_slice(&a);
        }
        let trajectory = Trajectory::new(
            times,
            states,
            6,
            Frame::body_j2000("earth"),
            UnitSystem::DimensionalKm,
            TrajectoryMetadata {
                epoch_et: None,
                state_layout: StateLayout::Translational6,
                accepted_steps: 0,
                rejected_steps: 0,
            },
            Some(derivs),
        )
        .expect("circular test trajectory builds");
        TrajectoryTargetEphemeris::new(
            Arc::new(trajectory),
            TargetAttitudeSource::Scripted(ScriptedAttitudeMode::LvlhHold),
            None,
        )
        .expect("target ephemeris builds")
    }

    fn koz_safety() -> SafetyConfig {
        SafetyConfig {
            conditions: vec![
                SafetyConditionSpec::KeepOutZone {
                    shape: KeepOutZoneShape::Sphere { radius_km: 0.05 },
                    policy: ViolationPolicy::Abort,
                },
                SafetyConditionSpec::KeepOutZone {
                    shape: KeepOutZoneShape::Sphere { radius_km: 0.10 },
                    policy: ViolationPolicy::Terminate,
                },
                SafetyConditionSpec::KeepOutZone {
                    shape: KeepOutZoneShape::Sphere { radius_km: 0.02 },
                    policy: ViolationPolicy::Log,
                },
            ],
            passive_abort: None,
        }
    }

    fn coupled_layout() -> RigidBodyLayout {
        RigidBodyLayout::new(true, false, 0, 0).expect("coupled layout builds")
    }

    /// Chaser flat state offset from the target by `offset_km` along +z at `t`.
    fn chaser_state_at(t: f64, offset_km: f64, layout: RigidBodyLayout) -> Vec<f64> {
        let (r, v, _) = circular_state(t);
        let mut y = vec![0.0; layout.dim()];
        y[0..3].copy_from_slice(&[r[0], r[1], r[2] + offset_km]);
        y[3..6].copy_from_slice(&v);
        // Identity quaternion, zero rates.
        y[layout.quat_offset()] = 1.0;
        y
    }

    fn armed_handler(ephemeris: &TrajectoryTargetEphemeris) -> ArmedSafetyTickHandler<'_> {
        let safety = koz_safety();
        let monitor = SafetyMonitor::new(&safety).expect("monitor builds");
        let armable = monitor.armed_snapshot();
        assert_eq!(
            armable.iter().map(|(index, _)| *index).collect::<Vec<_>>(),
            vec![0, 1],
            "only Abort/Terminate conditions arm"
        );
        let condition_ids = (0..safety.conditions.len())
            .map(|index| monitor.condition_id(index))
            .collect();
        ArmedSafetyTickHandler::new(armable, condition_ids, ephemeris, coupled_layout())
            .expect("nonempty armed handler builds")
    }

    #[test]
    fn armed_handler_uses_frozen_safety_event_options() {
        let ephemeris = circular_target_ephemeris();
        let handler = armed_handler(&ephemeris);
        let options = handler.options();
        assert_eq!(options.direction, -1, "violations are falling crossings");
        assert!(options.terminal, "armed safety events are terminal");
        assert_eq!(options.xtol, SAFETY_EVENT_XTOL_S);
        assert_eq!(options.gtol, SAFETY_EVENT_GTOL);
    }

    #[test]
    fn armed_handler_margin_is_min_armed_positive_safe_margin() {
        let ephemeris = circular_target_ephemeris();
        let mut handler = armed_handler(&ephemeris);
        let layout = coupled_layout();
        // 60 m from the target: koz[0] (50 m) margin +10 m, koz[1] (100 m)
        // margin -40 m; the Log-policy koz[2] is NOT armed.
        let y = chaser_state_at(30.0, 0.06, layout);
        let margin = handler.margin(30.0, &y).expect("margin evaluates");
        assert!(
            (margin - (0.06 - 0.10)).abs() < 1.0e-9,
            "min armed margin should be koz[1]'s -0.04 km, got {margin}"
        );
        // Far away: both margins positive, min is the larger-radius KOZ.
        let y_far = chaser_state_at(30.0, 1.0, layout);
        let margin_far = handler.margin(30.0, &y_far).expect("margin evaluates");
        assert!(
            (margin_far - (1.0 - 0.10)).abs() < 1.0e-9,
            "unexpected far margin {margin_far}"
        );
    }

    #[test]
    fn armed_handler_on_event_argmins_records_and_disarms_per_hit() {
        let ephemeris = circular_target_ephemeris();
        let mut handler = armed_handler(&ephemeris);
        let layout = coupled_layout();

        // First hit at 60 m: argmin over {koz[0]: +0.01, koz[1]: -0.04} fires
        // koz[1]; the armed set keeps koz[0], so the tick stays armed.
        let y_first = chaser_state_at(20.0, 0.06, layout);
        let rearmed = handler
            .on_event(20.0, &y_first)
            .expect("first hit dispatches");
        assert!(rearmed, "koz[0] must stay armed after koz[1] fires");

        // The cached event function must have been rebuilt for the reduced
        // armed set: at 60 m only koz[0] (50 m) remains, margin +0.01 —
        // a stale cache would still report koz[1]'s -0.04.
        let margin_after_disarm = handler
            .margin(20.0, &y_first)
            .expect("margin evaluates after disarm");
        assert!(
            (margin_after_disarm - (0.06 - 0.05)).abs() < 1.0e-9,
            "cached event fn must track the disarmed set, got {margin_after_disarm}"
        );

        // Second hit at 30 m: only koz[0] remains armed (margin -0.02); after
        // it fires the armed set is exhausted (frozen stitching rule).
        let y_second = chaser_state_at(40.0, 0.03, layout);
        let rearmed = handler
            .on_event(40.0, &y_second)
            .expect("second hit dispatches");
        assert!(!rearmed, "armed set must be exhausted after both hits");

        let hits = handler.into_hits();
        assert_eq!(hits.len(), 2);
        assert_eq!(hits[0].condition_index, 1);
        assert_eq!(hits[0].condition_id, "koz[1]");
        assert!((hits[0].time_s - 20.0).abs() < 1.0e-12);
        assert!((hits[0].margin - (0.06 - 0.10)).abs() < 1.0e-9);
        assert_eq!(hits[0].state_flat, y_first);
        assert_eq!(hits[1].condition_index, 0);
        assert_eq!(hits[1].condition_id, "koz[0]");
        assert!((hits[1].margin - (0.03 - 0.05)).abs() < 1.0e-9);
    }

    #[test]
    fn armed_handler_rejects_nonfinite_event_inputs_without_disarming_or_recording() {
        let ephemeris = circular_target_ephemeris();
        let mut handler = armed_handler(&ephemeris);
        let mut state = chaser_state_at(20.0, 0.06, coupled_layout());
        state[0] = f64::NAN;

        assert!(handler.margin(20.0, &state).is_err());
        assert!(handler.on_event(20.0, &state).is_err());
        assert_eq!(handler.armed.len(), 2);
        assert!(handler.hits.is_empty());
        assert!(handler.event_fn.is_some());

        let finite_state = chaser_state_at(20.0, 0.06, coupled_layout());
        assert!(handler.on_event(f64::NAN, &finite_state).is_err());
        assert_eq!(handler.armed.len(), 2);
        assert!(handler.hits.is_empty());
    }

    /// Circular-orbit trajectory over `[0, duration_s]` with `step_s` knots,
    /// carrying exact derivative rows (v, a).
    fn circular_trajectory_with_derivatives(step_s: f64, duration_s: f64) -> Trajectory {
        let n_points = (duration_s / step_s).round() as usize + 1;
        let times: Vec<f64> = (0..n_points).map(|i| i as f64 * step_s).collect();
        let mut states = Vec::with_capacity(6 * n_points);
        let mut derivs = Vec::with_capacity(6 * n_points);
        for &t in &times {
            let (r, v, a) = circular_state(t);
            states.extend_from_slice(&r);
            states.extend_from_slice(&v);
            derivs.extend_from_slice(&v);
            derivs.extend_from_slice(&a);
        }
        Trajectory::new(
            times,
            states,
            6,
            Frame::body_j2000("earth"),
            UnitSystem::DimensionalKm,
            TrajectoryMetadata {
                epoch_et: None,
                state_layout: StateLayout::Translational6,
                accepted_steps: 0,
                rejected_steps: 0,
            },
            Some(derivs),
        )
        .expect("circular derivative-carrying trajectory builds")
    }

    #[test]
    fn enrich_interval_carries_derivatives_at_hermite_accuracy() {
        // One 60 s control-tick interval with knots only at the endpoints and
        // exact derivative rows; multiplicity 2 folds in the interior 30 s
        // sub-cadence knot.
        let interval = PropagationTickInterval {
            interval_index: 0,
            start_time_s: 0.0,
            end_time_s: 60.0,
            trajectory: Arc::new(circular_trajectory_with_derivatives(60.0, 60.0)),
        };
        let enriched = enrich_interval(interval, 2).expect("interval enriches");
        assert_eq!(
            enriched.trajectory.times(),
            &[0.0, 30.0, 60.0],
            "the interior sub-cadence knot is folded in"
        );
        assert!(
            enriched.trajectory.derivatives_flat().is_some(),
            "the staged sub-cadence interval must carry derivative rows so \
             off-knot readers stay at cubic Hermite accuracy"
        );

        // Off-knot read inside the second sub-segment: cubic Hermite tracks
        // the analytic circular orbit to sub-meter over this span, while
        // linear interpolation of the 30 s knots is off by ~0.9 km.
        let (r_true, _v_true, _) = circular_state(45.0);
        let state = enriched
            .trajectory
            .state_at(45.0)
            .expect("off-knot state evaluates");
        let (r_interp, _v_interp) = state
            .translational_components()
            .expect("translational components");
        let hermite_err_km = norm3_diff(r_interp, r_true);
        assert!(
            hermite_err_km < 5.0e-3,
            "off-knot read must stay at cubic Hermite accuracy \
             (error {hermite_err_km} km)"
        );

        // Reference linear interpolation between the enriched 30 s knots
        // (what a derivative-free staging degrades to).
        let (r_30, _, _) = circular_state(30.0);
        let (r_60, _, _) = circular_state(60.0);
        let r_linear = [
            0.5 * (r_30[0] + r_60[0]),
            0.5 * (r_30[1] + r_60[1]),
            0.5 * (r_30[2] + r_60[2]),
        ];
        let linear_err_km = norm3_diff(r_linear, r_true);
        assert!(
            linear_err_km > 0.1,
            "test geometry must discriminate Hermite from linear \
             (linear error {linear_err_km} km)"
        );
    }

    #[test]
    fn enrich_interval_multiplicity_one_is_a_no_op() {
        let trajectory = Arc::new(circular_trajectory_with_derivatives(60.0, 60.0));
        let interval = PropagationTickInterval {
            interval_index: 3,
            start_time_s: 0.0,
            end_time_s: 60.0,
            trajectory: Arc::clone(&trajectory),
        };
        let enriched = enrich_interval(interval, 1).expect("no-op enrich");
        assert!(
            Arc::ptr_eq(&enriched.trajectory, &trajectory),
            "multiplicity 1 must stage the interval bit-identically"
        );
        assert_eq!(enriched.interval_index, 3);
    }

    fn norm3_diff(a: [f64; 3], b: [f64; 3]) -> f64 {
        ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
    }

    #[test]
    fn prepare_safety_arming_gates_lane_shape() {
        let arming = || {
            (
                "rpo".to_string(),
                RpoDynamicsSafetyArming {
                    target_object_id: "target".to_string(),
                    safety: koz_safety(),
                },
            )
        };
        let coupled_state = SpacecraftState::rigid_body(
            TimeTag::EphemerisTime(0.0),
            FrameSpec::physical("J2000"),
            coupled_layout(),
            Some(([R_KM, 0.0, 0.0], [0.0, 7.5, 0.0])),
            None,
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            Vec::new(),
            Vec::new(),
        )
        .expect("coupled state builds");

        // No arming request: transparent no-op.
        assert!(
            prepare_safety_arming(None, true, &coupled_state)
                .expect("no-op")
                .is_none()
        );

        // Arming without live command inputs is rejected.
        let err = prepare_safety_arming(Some(arming()), false, &coupled_state)
            .expect_err("command-free lanes cannot arm safety events");
        assert!(
            err.to_string().contains("live-input"),
            "unexpected error: {err}"
        );

        // Arming on a translational-only state is rejected.
        let translational = SpacecraftState::translational(
            TimeTag::EphemerisTime(0.0),
            FrameSpec::physical("J2000"),
            [R_KM, 0.0, 0.0],
            [0.0, 7.5, 0.0],
        )
        .expect("translational state builds");
        let err = prepare_safety_arming(Some(arming()), true, &translational)
            .expect_err("translational states carry no rigid-body layout");
        assert!(
            err.to_string().contains("coupled RigidBody"),
            "unexpected error: {err}"
        );

        // Coupled rigid-body live-input lane: arming is prepared with the
        // armable subset and frozen condition ids.
        let prepared = prepare_safety_arming(Some(arming()), true, &coupled_state)
            .expect("arming prepares")
            .expect("arming present");
        assert_eq!(prepared.arming_source, "rpo");
        assert_eq!(prepared.target_object_id, "target");
        assert_eq!(
            prepared
                .armable
                .iter()
                .map(|(index, _)| *index)
                .collect::<Vec<_>>(),
            vec![0, 1]
        );
        assert_eq!(
            prepared.condition_ids,
            vec!["koz[0]", "koz[1]", "koz[2]"],
            "condition ids are indexed over the FULL condition list"
        );
        assert!(prepared.layout.coupled());
    }
}
