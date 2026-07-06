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
        dynamics::context::{StateLayout, UnitSystem},
        maneuvers::types::ManeuverPlan,
        propagation::{
            PreparedPropagation, PropagationOptions, PropagationRequest, PropagationService,
        },
        rpo::{RpoLaneRuntime, RpoSimulationRequest, RpoSimulationService},
        trajectory::{Trajectory, TrajectoryMetadata},
    },
    environment::frames::Frame,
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
}

impl SimulationClock {
    /// Build a clock from the validated shared propagation options.
    pub fn from_options(options: &PropagationOptions) -> LeibnizResult<Self> {
        crate::dynamics::propagation::validate_t_eval(&options.t_eval)?;
        Ok(Self {
            samples_s: Arc::from(options.t_eval.clone().into_boxed_slice()),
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
}

/// Per-object state accumulated by simulation components.
#[derive(Debug, Default)]
pub struct ObjectStateStore {
    trajectory: Option<Trajectory>,
    maneuver_report: Option<crate::dynamics::propagation::ManeuverExecutionReport>,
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
    /// Run this prepared component and write outputs into `state`.
    fn run(&mut self, state: &mut ObjectStateStore) -> LeibnizResult<()>;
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
    fn run(&mut self, state: &mut ObjectStateStore) -> LeibnizResult<()> {
        let prepared = self.prepared.take().ok_or_else(|| {
            LeibnizError::runtime("trajectory component was executed more than once in one lane")
        })?;
        let response = PropagationService::run(prepared)?;
        state.trajectory = Some(response.trajectory);
        state.maneuver_report = response.maneuver_report;
        Ok(())
    }
}

struct AdcsComponent {
    runtime: Option<AocsLaneRuntime>,
}

impl AdcsComponent {
    fn prepare(request: AocsSimulationRequest, clock: &SimulationClock) -> LeibnizResult<Self> {
        require_component_span(
            "ADCS",
            request.t_start_s,
            request.control_dt_s,
            request.tick_count,
            clock,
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
    fn run(&mut self, state: &mut ObjectStateStore) -> LeibnizResult<()> {
        let runtime = self.runtime.take().ok_or_else(|| {
            LeibnizError::runtime("ADCS component was executed more than once in one lane")
        })?;
        let response = runtime.run_to_response()?;
        state.adcs = Some(response);
        Ok(())
    }
}

struct RpoComponent {
    runtime: Option<RpoLaneRuntime>,
}

impl RpoComponent {
    fn prepare(request: RpoSimulationRequest, clock: &SimulationClock) -> LeibnizResult<Self> {
        require_component_span(
            "RPO",
            request.t_start_s,
            request.control_dt_s,
            request.tick_count,
            clock,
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
    fn run(&mut self, state: &mut ObjectStateStore) -> LeibnizResult<()> {
        let runtime = self.runtime.take().ok_or_else(|| {
            LeibnizError::runtime("RPO component was executed more than once in one lane")
        })?;
        let response = runtime.run_to_response()?;
        let trajectory = rpo_chaser_trajectory(&response)?;
        // An RPO-attached spacecraft's canonical trajectory is the chaser truth,
        // not the independent propagation seed used to initialize the lane.
        state.trajectory = Some(trajectory);
        state.rpo = Some(response);
        Ok(())
    }
}

fn rpo_chaser_trajectory(
    response: &crate::dynamics::rpo::RpoSimulationResponse,
) -> LeibnizResult<Trajectory> {
    let telemetry = &response.telemetry;
    let mut states_flat = Vec::with_capacity(telemetry.times_s.len() * 6);
    for (position, velocity) in telemetry
        .chaser_r_i_km
        .iter()
        .zip(telemetry.chaser_v_i_km_s.iter())
    {
        states_flat.extend_from_slice(position);
        states_flat.extend_from_slice(velocity);
    }

    Trajectory::new(
        telemetry.times_s.clone(),
        states_flat,
        6,
        Frame::body_j2000("earth"),
        UnitSystem::DimensionalKm,
        TrajectoryMetadata {
            epoch_et: None,
            state_layout: StateLayout::Translational6,
            accepted_steps: 0,
            rejected_steps: 0,
        },
        None,
    )
}

/// One independently schedulable spacecraft execution lane.
pub struct SpacecraftLane {
    index: usize,
    id: SimulatedObjectId,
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
            components,
            state: ObjectStateStore::default(),
        })
    }

    fn run(mut self) -> LeibnizResult<LaneOutput> {
        for component in &mut self.components {
            component.run(&mut self.state)?;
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
                maneuver_report: self.state.maneuver_report,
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
            let clock = SimulationClock::from_options(&options)?;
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

fn require_component_span(
    component: &str,
    t_start_s: f64,
    control_dt_s: f64,
    tick_count: usize,
    clock: &SimulationClock,
) -> LeibnizResult<()> {
    let t_final_s = t_start_s + tick_count as f64 * control_dt_s;
    if (t_start_s - clock.t_start_s()).abs() <= CLOCK_ENDPOINT_TOL_S
        && (t_final_s - clock.t_end_s()).abs() <= CLOCK_ENDPOINT_TOL_S
    {
        return Ok(());
    }

    Err(LeibnizError::validation(format!(
        "{component} component span [{t_start_s}, {t_final_s}] s must match simulation clock span [{}, {}] s",
        clock.t_start_s(),
        clock.t_end_s()
    )))
}
