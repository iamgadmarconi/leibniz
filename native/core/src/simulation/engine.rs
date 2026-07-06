//! Simulation engine and lane scheduler.
//!
//! The engine owns the shared clock and the object-lane execution model. Domain
//! components plug into lanes and write their outputs into the lane state store;
//! the public [`SimulationRun`](super::SimulationRun) is assembled from those
//! stores after all lanes complete.

use std::{sync::Arc, time::Instant};

use rayon::prelude::*;

use super::{SimulatedObjectId, SimulationRun, SimulationSpec, SpacecraftRun};
use crate::{
    adcs::{AocsLaneRuntime, AocsSimulationRequest, AocsSimulationService},
    dynamics::{
        dynamics::{
            cache::CacheStats, perturbations::diagnostics::AccelDiagnostics,
            providers::ProviderCacheStats,
        },
        maneuvers::types::ManeuverPlan,
        propagation::{
            PreparedPropagation, PropagationOptions, PropagationRequest, PropagationService,
            service::EventOutcome,
        },
        rpo::{RpoLaneRuntime, RpoSimulationRequest, RpoSimulationService},
        trajectory::Trajectory,
    },
    mission::{
        scenario::ScenarioSpec,
        spacecraft::{Spacecraft, SpacecraftState},
    },
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
        observability::run_observed,
        validation::{Validatable, Validated},
    },
};

const CLOCK_ENDPOINT_TOL_S: f64 = 1.0e-9;

/// Canonical observable time grid for one simulation run.
#[derive(Debug, Clone)]
pub struct SimulationClock {
    samples_s: Arc<[f64]>,
    control_dt_s: Option<f64>,
    control_tick_count: usize,
}

impl SimulationClock {
    /// Build a clock from the validated shared propagation options.
    pub fn from_options(options: &PropagationOptions) -> LeibnizResult<Self> {
        Self::from_options_and_spacecraft(options, &[])
    }

    /// Build a clock from propagation output samples plus every tick-driven
    /// component declared by the modeled spacecraft.
    pub fn from_options_and_spacecraft(
        options: &PropagationOptions,
        spacecraft: &[super::SimulatedSpacecraft],
    ) -> LeibnizResult<Self> {
        crate::dynamics::propagation::validate_t_eval(&options.t_eval)?;
        let samples_s: Arc<[f64]> = Arc::from(options.t_eval.clone().into_boxed_slice());
        let mut control_grid: Option<ComponentClock> = None;
        for object in spacecraft {
            if let Some(request) = object.adcs() {
                record_component_clock(
                    &mut control_grid,
                    "ADCS",
                    request.t_start_s,
                    request.control_dt_s,
                    request.tick_count,
                    &samples_s,
                )?;
            }
            if let Some(request) = object.rpo() {
                record_component_clock(
                    &mut control_grid,
                    "RPO",
                    request.t_start_s,
                    request.control_dt_s,
                    request.tick_count,
                    &samples_s,
                )?;
            }
        }
        if control_grid.is_some() && terminal_event_requested(options) {
            return Err(LeibnizError::validation(
                "terminal propagation events cannot be combined with ADCS/RPO tick-driven components in one unified simulation run",
            ));
        }
        let (control_dt_s, control_tick_count) = match control_grid {
            Some(grid) => {
                validate_output_samples_on_control_grid(&samples_s, grid)?;
                (Some(grid.dt_s), grid.tick_count)
            }
            None => (None, 0),
        };
        Ok(Self {
            samples_s,
            control_dt_s,
            control_tick_count,
        })
    }

    /// Shared output/sample grid in seconds.
    pub fn samples_s(&self) -> &[f64] {
        &self.samples_s
    }

    /// First sample time in seconds.
    pub fn t_start_s(&self) -> f64 {
        self.samples_s[0]
    }

    /// Last sample time in seconds.
    pub fn t_end_s(&self) -> f64 {
        self.samples_s[self.samples_s.len() - 1]
    }

    /// Number of intervals between output samples.
    pub fn interval_count(&self) -> usize {
        self.samples_s.len().saturating_sub(1)
    }

    /// Shared control tick count for executable components.
    pub fn control_tick_count(&self) -> usize {
        self.control_tick_count
    }

    fn require_component_grid(
        &self,
        component: &str,
        t_start_s: f64,
        control_dt_s: f64,
        tick_count: usize,
    ) -> LeibnizResult<()> {
        let Some(clock_dt_s) = self.control_dt_s else {
            return Err(LeibnizError::validation(format!(
                "{component} component cannot attach to a simulation clock without a control grid",
            )));
        };
        let t_final_s = t_start_s + tick_count as f64 * control_dt_s;
        if (t_start_s - self.t_start_s()).abs() <= CLOCK_ENDPOINT_TOL_S
            && (t_final_s - self.t_end_s()).abs() <= CLOCK_ENDPOINT_TOL_S
            && (control_dt_s - clock_dt_s).abs() <= CLOCK_ENDPOINT_TOL_S
            && tick_count == self.control_tick_count
        {
            return Ok(());
        }

        Err(LeibnizError::validation(format!(
            "{component} component grid [start={t_start_s}, dt={control_dt_s}, ticks={tick_count}, end={t_final_s}] must match simulation control grid [start={}, dt={}, ticks={}, end={}]",
            self.t_start_s(),
            clock_dt_s,
            self.control_tick_count,
            self.t_end_s()
        )))
    }
}

fn terminal_event_requested(options: &PropagationOptions) -> bool {
    options.event.event_type.is_some() && options.event.options.terminal
}

#[derive(Debug, Clone, Copy)]
struct ComponentClock {
    t_start_s: f64,
    dt_s: f64,
    tick_count: usize,
}

fn record_component_clock(
    clock: &mut Option<ComponentClock>,
    component: &str,
    t_start_s: f64,
    control_dt_s: f64,
    tick_count: usize,
    samples_s: &[f64],
) -> LeibnizResult<()> {
    let t_final_s = t_start_s + tick_count as f64 * control_dt_s;
    let output_start_s = samples_s[0];
    let output_end_s = samples_s[samples_s.len() - 1];
    if (t_start_s - output_start_s).abs() > CLOCK_ENDPOINT_TOL_S
        || (t_final_s - output_end_s).abs() > CLOCK_ENDPOINT_TOL_S
    {
        return Err(LeibnizError::validation(format!(
            "{component} component span [{t_start_s}, {t_final_s}] s must match simulation clock span [{output_start_s}, {output_end_s}] s",
        )));
    }

    let candidate = ComponentClock {
        t_start_s,
        dt_s: control_dt_s,
        tick_count,
    };
    match clock {
        Some(existing)
            if (existing.t_start_s - candidate.t_start_s).abs() > CLOCK_ENDPOINT_TOL_S
                || (existing.dt_s - candidate.dt_s).abs() > CLOCK_ENDPOINT_TOL_S
                || existing.tick_count != candidate.tick_count =>
        {
            Err(LeibnizError::validation(format!(
                "{component} component grid [start={}, dt={}, ticks={}] must match simulation control grid [start={}, dt={}, ticks={}]",
                candidate.t_start_s,
                candidate.dt_s,
                candidate.tick_count,
                existing.t_start_s,
                existing.dt_s,
                existing.tick_count
            )))
        }
        Some(_) => Ok(()),
        None => {
            *clock = Some(candidate);
            Ok(())
        }
    }
}

fn validate_output_samples_on_control_grid(
    samples_s: &[f64],
    control: ComponentClock,
) -> LeibnizResult<()> {
    for &sample_s in samples_s {
        let tick = (sample_s - control.t_start_s) / control.dt_s;
        let nearest = tick.round();
        if nearest < 0.0
            || nearest > control.tick_count as f64
            || (tick - nearest).abs() > CLOCK_ENDPOINT_TOL_S
        {
            return Err(LeibnizError::validation(format!(
                "simulation output sample {sample_s} s must land on the shared control grid dt={} s",
                control.dt_s
            )));
        }
    }
    Ok(())
}

/// Per-object state accumulated by simulation components.
#[derive(Debug, Default)]
pub struct ObjectStateStore {
    trajectory: Option<Trajectory>,
    event: Option<EventOutcome>,
    maneuver_report: Option<crate::dynamics::propagation::ManeuverExecutionReport>,
    accel_diagnostics: Option<AccelDiagnostics>,
    provider_cache_stats: Option<ProviderCacheStats>,
    egm_cache_stats: Option<CacheStats>,
    adcs: Option<crate::adcs::AocsSimulationResponse>,
    rpo: Option<crate::dynamics::rpo::RpoSimulationResponse>,
}

impl ObjectStateStore {
    /// Recorded translational trajectory, when a trajectory component exists.
    pub fn trajectory(&self) -> Option<&Trajectory> {
        self.trajectory.as_ref()
    }

    /// Recorded maneuver execution report.
    pub fn maneuver_report(
        &self,
    ) -> Option<&crate::dynamics::propagation::ManeuverExecutionReport> {
        self.maneuver_report.as_ref()
    }

    /// Located propagation event, when the trajectory component hit one.
    pub fn event(&self) -> Option<&EventOutcome> {
        self.event.as_ref()
    }

    /// Recorded acceleration diagnostics.
    pub fn accel_diagnostics(&self) -> Option<&AccelDiagnostics> {
        self.accel_diagnostics.as_ref()
    }

    /// Provider cache stats from the trajectory component.
    pub fn provider_cache_stats(&self) -> Option<&ProviderCacheStats> {
        self.provider_cache_stats.as_ref()
    }

    /// EGM cache stats from the trajectory component.
    pub fn egm_cache_stats(&self) -> Option<&CacheStats> {
        self.egm_cache_stats.as_ref()
    }

    /// Recorded ADCS telemetry.
    pub fn adcs(&self) -> Option<&crate::adcs::AocsSimulationResponse> {
        self.adcs.as_ref()
    }

    /// Recorded RPO telemetry.
    pub fn rpo(&self) -> Option<&crate::dynamics::rpo::RpoSimulationResponse> {
        self.rpo.as_ref()
    }
}

/// Component that contributes prepared state or telemetry to a simulation
/// object lane.
pub trait SimulationComponent: Send {
    /// Advance one shared engine control tick. Components that do not own a
    /// tick runtime may no-op here and materialize in `finish`.
    fn advance_next_tick(&mut self, _state: &mut ObjectStateStore) -> LeibnizResult<bool> {
        Ok(false)
    }

    /// Finalize this component and write outputs into `state`.
    fn finish(&mut self, state: &mut ObjectStateStore) -> LeibnizResult<()>;
}

struct TrajectoryComponent {
    prepared: Option<PreparedPropagation<'static>>,
}

impl TrajectoryComponent {
    fn prepare(
        spacecraft: Spacecraft,
        initial_state: SpacecraftState,
        scenario: Arc<Validated<ScenarioSpec>>,
        options: PropagationOptions,
        maneuver_plan: ManeuverPlan,
        ctx: Context<'_>,
    ) -> LeibnizResult<Self> {
        let request = PropagationRequest::new_shared(spacecraft, initial_state, scenario, options)?
            .with_plan(maneuver_plan);
        let prepared = PropagationService::prepare_with_context(request, ctx)?;
        Ok(Self {
            prepared: Some(prepared),
        })
    }
}

impl SimulationComponent for TrajectoryComponent {
    fn finish(&mut self, state: &mut ObjectStateStore) -> LeibnizResult<()> {
        let prepared = self.prepared.take().ok_or_else(|| {
            LeibnizError::runtime("trajectory component was executed more than once in one lane")
        })?;
        let response = PropagationService::run(prepared)?;
        state.trajectory = Some(response.trajectory);
        state.event = response.event;
        state.maneuver_report = response.maneuver_report;
        state.accel_diagnostics = response.accel_diagnostics;
        state.provider_cache_stats = Some(response.provider_cache_stats);
        state.egm_cache_stats = Some(response.egm_cache_stats);
        Ok(())
    }
}

struct AdcsComponent {
    runtime: Option<AocsLaneRuntime>,
}

impl AdcsComponent {
    fn prepare(request: AocsSimulationRequest, clock: &SimulationClock) -> LeibnizResult<Self> {
        clock.require_component_grid(
            "ADCS",
            request.t_start_s,
            request.control_dt_s,
            request.tick_count,
        )?;
        let validated = request.validate()?;
        let prepared = AocsSimulationService::prepare(validated)?;
        let runtime = AocsLaneRuntime::new(prepared)?;
        Ok(Self {
            runtime: Some(runtime),
        })
    }
}

impl SimulationComponent for AdcsComponent {
    fn advance_next_tick(&mut self, _state: &mut ObjectStateStore) -> LeibnizResult<bool> {
        let runtime = self.runtime.as_mut().ok_or_else(|| {
            LeibnizError::runtime("ADCS component was executed after it was finalized")
        })?;
        runtime.advance_next_tick()
    }

    fn finish(&mut self, state: &mut ObjectStateStore) -> LeibnizResult<()> {
        let runtime = self.runtime.take().ok_or_else(|| {
            LeibnizError::runtime("ADCS component was executed more than once in one lane")
        })?;
        let response = runtime.finish()?;
        state.adcs = Some(response);
        Ok(())
    }
}

struct RpoComponent {
    runtime: Option<RpoLaneRuntime>,
}

impl RpoComponent {
    fn prepare(request: RpoSimulationRequest, clock: &SimulationClock) -> LeibnizResult<Self> {
        clock.require_component_grid(
            "RPO",
            request.t_start_s,
            request.control_dt_s,
            request.tick_count,
        )?;
        let validated = request.validate()?;
        let prepared = RpoSimulationService::prepare(validated)?;
        let runtime = RpoLaneRuntime::new(prepared)?;
        Ok(Self {
            runtime: Some(runtime),
        })
    }
}

impl SimulationComponent for RpoComponent {
    fn advance_next_tick(&mut self, _state: &mut ObjectStateStore) -> LeibnizResult<bool> {
        let runtime = self.runtime.as_mut().ok_or_else(|| {
            LeibnizError::runtime("RPO component was executed after it was finalized")
        })?;
        runtime.advance_next_tick()
    }

    fn finish(&mut self, state: &mut ObjectStateStore) -> LeibnizResult<()> {
        let runtime = self.runtime.take().ok_or_else(|| {
            LeibnizError::runtime("RPO component was executed more than once in one lane")
        })?;
        let response = runtime.finish()?;
        state.rpo = Some(response);
        Ok(())
    }
}

/// One independently schedulable spacecraft execution lane.
pub struct SpacecraftLane {
    index: usize,
    id: SimulatedObjectId,
    control_tick_count: usize,
    components: Vec<Box<dyn SimulationComponent>>,
    state: ObjectStateStore,
}

impl SpacecraftLane {
    fn from_object(
        index: usize,
        object: super::SimulatedSpacecraft,
        scenario: Arc<Validated<ScenarioSpec>>,
        options: PropagationOptions,
        clock: &SimulationClock,
        ctx: Context<'_>,
    ) -> LeibnizResult<Self> {
        let (id, spacecraft, initial_state, maneuver_plan, adcs, rpo) = object.into_parts();
        let mut components: Vec<Box<dyn SimulationComponent>> = Vec::new();
        components.push(Box::new(TrajectoryComponent::prepare(
            spacecraft,
            initial_state,
            scenario,
            options,
            maneuver_plan,
            ctx,
        )?));
        if let Some(request) = adcs {
            components.push(Box::new(AdcsComponent::prepare(request, clock)?));
        }
        if let Some(request) = rpo {
            components.push(Box::new(RpoComponent::prepare(request, clock)?));
        }
        Ok(Self {
            index,
            id,
            control_tick_count: clock.control_tick_count(),
            components,
            state: ObjectStateStore::default(),
        })
    }

    fn run(mut self) -> LeibnizResult<LaneOutput> {
        for _ in 0..self.control_tick_count {
            for component in &mut self.components {
                component.advance_next_tick(&mut self.state)?;
            }
        }
        for component in &mut self.components {
            component.finish(&mut self.state)?;
        }
        let trajectory = self.state.trajectory.ok_or_else(|| {
            LeibnizError::runtime(format!(
                "simulation lane '{}' completed without a trajectory state",
                self.id.as_str()
            ))
        })?;
        Ok(LaneOutput {
            index: self.index,
            run: SpacecraftRun {
                id: self.id,
                trajectory,
                event: self.state.event,
                maneuver_report: self.state.maneuver_report,
                accel_diagnostics: self.state.accel_diagnostics,
                provider_cache_stats: self.state.provider_cache_stats,
                egm_cache_stats: self.state.egm_cache_stats,
                adcs: self.state.adcs,
                rpo: self.state.rpo,
            },
        })
    }
}

struct LaneOutput {
    index: usize,
    run: SpacecraftRun,
}

/// Engine-owned scheduler for unified simulation runs.
pub struct SimulationEngine;

impl SimulationEngine {
    /// Run the simulation using parallel spacecraft lanes.
    pub fn run_with_parallelism(
        spec: Validated<SimulationSpec>,
        ctx: Context<'_>,
        max_threads: Option<usize>,
    ) -> LeibnizResult<SimulationRun> {
        if max_threads == Some(0) {
            return Err(LeibnizError::validation(
                "simulation engine: max_threads must be at least 1 (Some(0) is invalid; use None for the global pool)",
            ));
        }

        run_observed("simulation.engine", || {
            let started = Instant::now();
            let (scenario, spacecraft, options) = spec.into_inner().into_parts();
            let clock = SimulationClock::from_options_and_spacecraft(&options, &spacecraft)?;
            let lanes = spacecraft
                .into_iter()
                .enumerate()
                .map(|(index, object)| {
                    SpacecraftLane::from_object(
                        index,
                        object,
                        scenario.clone(),
                        options.clone(),
                        &clock,
                        ctx,
                    )
                })
                .collect::<LeibnizResult<Vec<_>>>()?;
            let lane_count = lanes.len();
            let completed = run_lanes(lanes, max_threads)?;
            let mut slots = (0..lane_count).map(|_| None).collect::<Vec<_>>();
            for output in completed {
                slots[output.index] = Some(output.run);
            }
            let spacecraft = slots
                .into_iter()
                .map(|slot| {
                    slot.ok_or_else(|| {
                        LeibnizError::runtime(
                            "simulation engine: every lane must produce exactly one result",
                        )
                    })
                })
                .collect::<LeibnizResult<Vec<_>>>()?;
            let _wall_time_ms = started.elapsed().as_millis() as u64;
            Ok(SimulationRun { spacecraft })
        })
    }
}

fn run_lanes(
    lanes: Vec<SpacecraftLane>,
    max_threads: Option<usize>,
) -> LeibnizResult<Vec<LaneOutput>> {
    let outputs: Vec<LeibnizResult<LaneOutput>> = match max_threads {
        Some(1) => lanes
            .into_iter()
            .map(SpacecraftLane::run)
            .collect::<Vec<_>>(),
        Some(n) => {
            let pool = rayon::ThreadPoolBuilder::new()
                .num_threads(n)
                .build()
                .map_err(|e| LeibnizError::Runtime(format!("failed to create thread pool: {e}")))?;
            pool.install(|| {
                lanes
                    .into_par_iter()
                    .map(SpacecraftLane::run)
                    .collect::<Vec<_>>()
            })
        }
        None => lanes
            .into_par_iter()
            .map(SpacecraftLane::run)
            .collect::<Vec<_>>(),
    };

    outputs.into_iter().collect()
}
