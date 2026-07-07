//! Spacecraft scheduler for unified simulation runs.

use std::sync::Arc;

use rayon::prelude::*;

use super::{
    compile::{
        ObjectSourceCatalog, validate_component_cadences, validate_component_dependencies,
        validate_lane_clocks,
    },
    component::SimulationPhase,
    lane::{LaneOutput, SimulationClock, SpacecraftLane},
    state::SimulationStateSnapshot,
};
use crate::{
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
        observability::run_observed,
        validation::Validated,
    },
    simulation::{SimulationRun, SimulationSpec},
};

/// Kernel-owned scheduler for unified simulation runs.
pub struct SimulationKernel;

impl SimulationKernel {
    /// Run the simulation using parallel spacecraft lanes.
    pub fn run(
        spec: Validated<SimulationSpec>,
        ctx: Context<'_>,
        parallelism: Option<usize>,
    ) -> LeibnizResult<SimulationRun> {
        if parallelism == Some(0) {
            return Err(LeibnizError::validation(
                "simulation engine: max_threads must be at least 1 (Some(0) is invalid; use None for the global pool)",
            ));
        }

        run_observed("simulation.kernel", || {
            let (scenario, spacecraft, options) = spec.into_inner().into_parts();
            let clock = SimulationClock::from_options_and_spacecraft(&options, &spacecraft)?;
            let catalog = ObjectSourceCatalog::new(&spacecraft);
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
                        &catalog,
                        ctx,
                    )
                })
                .collect::<LeibnizResult<Vec<_>>>()?;
            let lane_count = lanes.len();
            let completed = run_lanes(lanes, parallelism)?;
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
            Ok(SimulationRun {
                time_grid_s: Arc::clone(&clock.samples_s),
                spacecraft,
            })
        })
    }
}

fn run_lanes(
    mut lanes: Vec<SpacecraftLane>,
    max_threads: Option<usize>,
) -> LeibnizResult<Vec<LaneOutput>> {
    validate_lane_clocks(&lanes)?;
    validate_component_cadences(&lanes)?;
    validate_component_dependencies(&lanes)?;
    match max_threads {
        Some(1) => run_lanes_sequential(&mut lanes)?,
        Some(n) => {
            let pool = rayon::ThreadPoolBuilder::new()
                .num_threads(n)
                .build()
                .map_err(|e| LeibnizError::Runtime(format!("failed to create thread pool: {e}")))?;
            pool.install(|| run_lanes_parallel(&mut lanes))?;
        }
        None => run_lanes_parallel(&mut lanes)?,
    };

    Ok(lanes.into_iter().map(SpacecraftLane::into_output).collect())
}

fn run_lanes_sequential(lanes: &mut [SpacecraftLane]) -> LeibnizResult<()> {
    let tick_count = lanes
        .first()
        .map(|lane| lane.clock.execution_tick_count())
        .unwrap_or(0);
    let phases = scheduler_phases(lanes);
    for index in 0..tick_count {
        let tick = lanes[0].simulation_tick(index)?;
        for phase in &phases {
            let snapshot = snapshot_lanes(lanes);
            for lane in lanes.iter_mut() {
                lane.run_phase(tick, *phase, &snapshot)?;
            }
        }
    }
    for lane in lanes.iter_mut() {
        lane.finalize_components()?;
    }
    Ok(())
}

fn run_lanes_parallel(lanes: &mut [SpacecraftLane]) -> LeibnizResult<()> {
    let tick_count = lanes
        .first()
        .map(|lane| lane.clock.execution_tick_count())
        .unwrap_or(0);
    let phases = scheduler_phases(lanes);
    for index in 0..tick_count {
        let tick = lanes[0].simulation_tick(index)?;
        for phase in &phases {
            let snapshot = snapshot_lanes(lanes);
            let results = lanes
                .par_iter_mut()
                .map(|lane| lane.run_phase(tick, *phase, &snapshot))
                .collect::<Vec<_>>();
            collect_lane_results(results)?;
        }
    }
    let results = lanes
        .par_iter_mut()
        .map(SpacecraftLane::finalize_components)
        .collect::<Vec<_>>();
    collect_lane_results(results)
}

fn scheduler_phases(lanes: &[SpacecraftLane]) -> Vec<SimulationPhase> {
    let mut phases = lanes
        .iter()
        .flat_map(SpacecraftLane::component_phases)
        .collect::<Vec<_>>();
    phases.sort();
    phases.dedup();
    phases
}

fn snapshot_lanes(lanes: &[SpacecraftLane]) -> SimulationStateSnapshot {
    SimulationStateSnapshot::from_objects(
        lanes
            .iter()
            .map(|lane| (lane.id.as_str().to_string(), lane.state.snapshot_latest())),
    )
}

fn collect_lane_results(results: Vec<LeibnizResult<()>>) -> LeibnizResult<()> {
    for result in results {
        result?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use super::{
        super::{
            component::{
                ComponentCadence, ComponentContract, ComponentKind, CrossObjectStateRead,
                SimulationComponent, SimulationTickContext, StateChannel,
            },
            state::ObjectStateStore,
            unit_of_work::StateUnitOfWork,
        },
        *,
    };
    use crate::{
        dynamics::{
            dynamics::context::{StateLayout, UnitSystem},
            trajectory::{Trajectory, TrajectoryMetadata},
        },
        environment::frames::Frame,
        simulation::SimulatedObjectId,
    };

    struct BarrierWriter {
        contract: ComponentContract,
    }

    impl BarrierWriter {
        fn new() -> Self {
            Self::new_at_phase(SimulationPhase::Trace)
        }

        fn new_at_phase(phase: SimulationPhase) -> Self {
            Self {
                contract: ComponentContract::new(
                    "writer",
                    ComponentKind::Extension,
                    phase,
                    ComponentCadence::ControlTick {
                        dt_s: 1.0,
                        tick_count: 2,
                    },
                    Vec::new(),
                    vec![StateChannel::Diagnostics],
                ),
            }
        }
    }

    impl SimulationComponent for BarrierWriter {
        fn contract(&self) -> &ComponentContract {
            &self.contract
        }

        fn tick(
            &mut self,
            context: SimulationTickContext<'_>,
            writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<bool> {
            let tick = context.tick();
            writes.put_component_state_sample(
                StateChannel::Diagnostics,
                self.contract.id().to_string(),
                tick.index,
                tick.time_s,
                vec![tick.index as f64],
            );
            Ok(true)
        }

        fn finalize(
            &mut self,
            _state: &ObjectStateStore,
            _writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<()> {
            Ok(())
        }
    }

    struct BarrierReader {
        contract: ComponentContract,
    }

    impl BarrierReader {
        fn new() -> Self {
            Self::new_at_phase(SimulationPhase::Trace)
        }

        fn new_at_phase(phase: SimulationPhase) -> Self {
            Self::with_cross_object_read(
                CrossObjectStateRead::new("source", StateChannel::Diagnostics),
                phase,
            )
        }

        fn new_same_tick_at_phase(phase: SimulationPhase) -> Self {
            Self::with_cross_object_read(
                CrossObjectStateRead::new_same_tick("source", StateChannel::Diagnostics),
                phase,
            )
        }

        fn with_cross_object_read(read: CrossObjectStateRead, phase: SimulationPhase) -> Self {
            Self {
                contract: ComponentContract::new(
                    "reader",
                    ComponentKind::Extension,
                    phase,
                    ComponentCadence::ControlTick {
                        dt_s: 1.0,
                        tick_count: 2,
                    },
                    Vec::new(),
                    vec![StateChannel::Diagnostics],
                )
                .with_cross_object_reads(vec![read]),
            }
        }
    }

    impl SimulationComponent for BarrierReader {
        fn contract(&self) -> &ComponentContract {
            &self.contract
        }

        fn tick(
            &mut self,
            context: SimulationTickContext<'_>,
            writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<bool> {
            let tick = context.tick();
            let source_sample =
                context
                    .simulation_state()
                    .object_state("source")
                    .and_then(|state| {
                        state.latest_component_state_sample(StateChannel::Diagnostics, "writer")
                    });

            if tick.index == 0 {
                if source_sample.is_some() {
                    return Err(LeibnizError::runtime(
                        "tick-0 barrier snapshot should not contain same-tick writes",
                    ));
                }
                return Ok(false);
            }

            let sample = source_sample.ok_or_else(|| {
                LeibnizError::runtime("tick-1 barrier snapshot should contain source tick-0 write")
            })?;
            if sample.sample_index != 0 || sample.time_s != 0.0 {
                return Err(LeibnizError::runtime(format!(
                    "expected source tick-0 sample in tick-1 snapshot, got index={} time={}",
                    sample.sample_index, sample.time_s
                )));
            }
            writes.put_component_state_sample(
                StateChannel::Diagnostics,
                self.contract.id().to_string(),
                tick.index,
                tick.time_s,
                sample
                    .numeric_vector_values()
                    .ok_or_else(|| {
                        LeibnizError::runtime("expected source writer state to be numeric vector")
                    })?
                    .to_vec(),
            );
            Ok(true)
        }

        fn finalize(
            &mut self,
            _state: &ObjectStateStore,
            _writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<()> {
            Ok(())
        }
    }

    struct LocalBarrierReader {
        contract: ComponentContract,
    }

    impl LocalBarrierReader {
        fn new() -> Self {
            Self {
                contract: ComponentContract::new(
                    "local-reader",
                    ComponentKind::Extension,
                    SimulationPhase::Trace,
                    ComponentCadence::ControlTick {
                        dt_s: 1.0,
                        tick_count: 2,
                    },
                    vec![StateChannel::Diagnostics],
                    vec![StateChannel::Diagnostics],
                ),
            }
        }
    }

    impl SimulationComponent for LocalBarrierReader {
        fn contract(&self) -> &ComponentContract {
            &self.contract
        }

        fn tick(
            &mut self,
            context: SimulationTickContext<'_>,
            writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<bool> {
            let tick = context.tick();
            let source_sample = context
                .local_state()
                .latest_component_state_sample(StateChannel::Diagnostics, "writer");

            if tick.index == 0 {
                if source_sample.is_some() {
                    return Err(LeibnizError::runtime(
                        "same-lane phase snapshot should not contain same-tick writes",
                    ));
                }
                return Ok(false);
            }

            let sample = source_sample.ok_or_else(|| {
                LeibnizError::runtime(
                    "tick-1 local phase snapshot should contain local tick-0 write",
                )
            })?;
            if sample.sample_index != 0 || sample.time_s != 0.0 {
                return Err(LeibnizError::runtime(format!(
                    "expected local tick-0 sample in tick-1 snapshot, got index={} time={}",
                    sample.sample_index, sample.time_s
                )));
            }
            writes.put_component_state_sample(
                StateChannel::Diagnostics,
                self.contract.id().to_string(),
                tick.index,
                tick.time_s,
                sample
                    .numeric_vector_values()
                    .ok_or_else(|| {
                        LeibnizError::runtime("expected local writer state to be numeric vector")
                    })?
                    .to_vec(),
            );
            Ok(true)
        }

        fn finalize(
            &mut self,
            _state: &ObjectStateStore,
            _writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<()> {
            Ok(())
        }
    }

    struct LocalPhaseReader {
        contract: ComponentContract,
    }

    impl LocalPhaseReader {
        fn new() -> Self {
            Self {
                contract: ComponentContract::new(
                    "local-phase-reader",
                    ComponentKind::Extension,
                    SimulationPhase::Guidance,
                    ComponentCadence::ControlTick {
                        dt_s: 1.0,
                        tick_count: 2,
                    },
                    Vec::new(),
                    vec![StateChannel::Diagnostics],
                )
                .with_same_tick_reads(vec![StateChannel::Diagnostics]),
            }
        }
    }

    impl SimulationComponent for LocalPhaseReader {
        fn contract(&self) -> &ComponentContract {
            &self.contract
        }

        fn tick(
            &mut self,
            context: SimulationTickContext<'_>,
            writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<bool> {
            let tick = context.tick();
            let sample = context
                .local_state()
                .latest_component_state_sample(StateChannel::Diagnostics, "writer")
                .ok_or_else(|| {
                    LeibnizError::runtime(format!(
                        "same-lane phase barrier snapshot should contain source write at tick {}",
                        tick.index
                    ))
                })?;
            if sample.sample_index != tick.index || sample.time_s != tick.time_s {
                return Err(LeibnizError::runtime(format!(
                    "expected same-tick local sample, got index={} time={}",
                    sample.sample_index, sample.time_s
                )));
            }
            writes.put_component_state_sample(
                StateChannel::Diagnostics,
                self.contract.id().to_string(),
                tick.index,
                tick.time_s,
                sample
                    .numeric_vector_values()
                    .ok_or_else(|| {
                        LeibnizError::runtime("expected local phase state to be numeric vector")
                    })?
                    .to_vec(),
            );
            Ok(true)
        }

        fn finalize(
            &mut self,
            _state: &ObjectStateStore,
            _writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<()> {
            Ok(())
        }
    }

    struct PhaseReader {
        contract: ComponentContract,
    }

    impl PhaseReader {
        fn new() -> Self {
            Self {
                contract: ComponentContract::new(
                    "phase-reader",
                    ComponentKind::Extension,
                    SimulationPhase::Guidance,
                    ComponentCadence::ControlTick {
                        dt_s: 1.0,
                        tick_count: 2,
                    },
                    Vec::new(),
                    vec![StateChannel::Diagnostics],
                )
                .with_cross_object_reads(vec![
                    CrossObjectStateRead::new_same_tick("source", StateChannel::Diagnostics),
                ]),
            }
        }
    }

    impl SimulationComponent for PhaseReader {
        fn contract(&self) -> &ComponentContract {
            &self.contract
        }

        fn tick(
            &mut self,
            context: SimulationTickContext<'_>,
            writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<bool> {
            let tick = context.tick();
            let sample = context
                .simulation_state()
                .object_state("source")
                .and_then(|state| {
                    state.latest_component_state_sample(StateChannel::Diagnostics, "writer")
                })
                .ok_or_else(|| {
                    LeibnizError::runtime(format!(
                        "phase barrier snapshot should contain source write at tick {}",
                        tick.index
                    ))
                })?;
            if sample.sample_index != tick.index || sample.time_s != tick.time_s {
                return Err(LeibnizError::runtime(format!(
                    "expected same-tick source sample, got index={} time={}",
                    sample.sample_index, sample.time_s
                )));
            }
            writes.put_component_state_sample(
                StateChannel::Diagnostics,
                self.contract.id().to_string(),
                tick.index,
                tick.time_s,
                sample
                    .numeric_vector_values()
                    .ok_or_else(|| {
                        LeibnizError::runtime("expected phase writer state to be numeric vector")
                    })?
                    .to_vec(),
            );
            Ok(true)
        }

        fn finalize(
            &mut self,
            _state: &ObjectStateStore,
            _writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<()> {
            Ok(())
        }
    }

    struct IntervalWriter {
        contract: ComponentContract,
    }

    impl IntervalWriter {
        fn new() -> Self {
            Self {
                contract: ComponentContract::new(
                    "interval-writer",
                    ComponentKind::Trajectory,
                    SimulationPhase::Trajectory,
                    ComponentCadence::ControlTick {
                        dt_s: 1.0,
                        tick_count: 2,
                    },
                    Vec::new(),
                    vec![StateChannel::Trajectory],
                ),
            }
        }
    }

    impl SimulationComponent for IntervalWriter {
        fn contract(&self) -> &ComponentContract {
            &self.contract
        }

        fn tick(
            &mut self,
            context: SimulationTickContext<'_>,
            writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<bool> {
            let tick = context.tick();
            writes.put_trajectory_interval(
                tick.index,
                tick.time_s,
                tick.time_s + 1.0,
                test_interval_trajectory(tick.time_s, tick.time_s + 1.0)?,
            );
            Ok(true)
        }

        fn finalize(
            &mut self,
            _state: &ObjectStateStore,
            _writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<()> {
            Ok(())
        }
    }

    struct IntervalReader {
        contract: ComponentContract,
    }

    impl IntervalReader {
        fn new() -> Self {
            Self {
                contract: ComponentContract::new(
                    "interval-reader",
                    ComponentKind::Extension,
                    SimulationPhase::Guidance,
                    ComponentCadence::ControlTick {
                        dt_s: 1.0,
                        tick_count: 2,
                    },
                    Vec::new(),
                    vec![StateChannel::Diagnostics],
                )
                .with_cross_object_reads(vec![
                    CrossObjectStateRead::new_same_tick("source", StateChannel::Trajectory),
                ]),
            }
        }
    }

    impl SimulationComponent for IntervalReader {
        fn contract(&self) -> &ComponentContract {
            &self.contract
        }

        fn tick(
            &mut self,
            context: SimulationTickContext<'_>,
            writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<bool> {
            let tick = context.tick();
            let interval = context
                .simulation_state()
                .object_state("source")
                .and_then(|state| state.latest_trajectory_interval())
                .ok_or_else(|| {
                    LeibnizError::runtime(format!(
                        "phase barrier snapshot should contain source trajectory interval at tick {}",
                        tick.index
                    ))
                })?;
            if interval.interval_index != tick.index
                || interval.start_time_s != tick.time_s
                || interval.end_time_s != tick.time_s + 1.0
            {
                return Err(LeibnizError::runtime(format!(
                    "expected same-tick interval [{}, {}], got index={} [{}, {}]",
                    tick.time_s,
                    tick.time_s + 1.0,
                    interval.interval_index,
                    interval.start_time_s,
                    interval.end_time_s
                )));
            }
            writes.put_component_state_sample(
                StateChannel::Diagnostics,
                self.contract.id().to_string(),
                tick.index,
                tick.time_s,
                vec![interval.trajectory.n_points() as f64],
            );
            Ok(true)
        }

        fn finalize(
            &mut self,
            _state: &ObjectStateStore,
            _writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<()> {
            Ok(())
        }
    }

    struct LocalDependencyProbe {
        contract: ComponentContract,
    }

    impl LocalDependencyProbe {
        fn new(
            id: &str,
            phase: SimulationPhase,
            reads: Vec<StateChannel>,
            writes: Vec<StateChannel>,
        ) -> Self {
            Self {
                contract: ComponentContract::new(
                    id,
                    ComponentKind::Extension,
                    phase,
                    ComponentCadence::ControlTick {
                        dt_s: 1.0,
                        tick_count: 2,
                    },
                    reads,
                    writes,
                ),
            }
        }

        fn new_same_tick(
            id: &str,
            phase: SimulationPhase,
            reads: Vec<StateChannel>,
            writes: Vec<StateChannel>,
        ) -> Self {
            Self {
                contract: ComponentContract::new(
                    id,
                    ComponentKind::Extension,
                    phase,
                    ComponentCadence::ControlTick {
                        dt_s: 1.0,
                        tick_count: 2,
                    },
                    Vec::new(),
                    writes,
                )
                .with_same_tick_reads(reads),
            }
        }
    }

    impl SimulationComponent for LocalDependencyProbe {
        fn contract(&self) -> &ComponentContract {
            &self.contract
        }

        fn tick(
            &mut self,
            _context: SimulationTickContext<'_>,
            _writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<bool> {
            Ok(false)
        }

        fn finalize(
            &mut self,
            _state: &ObjectStateStore,
            _writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<()> {
            Ok(())
        }
    }

    struct CadenceProbe {
        contract: ComponentContract,
    }

    impl CadenceProbe {
        fn new(id: &str, cadence: ComponentCadence) -> Self {
            Self {
                contract: ComponentContract::new(
                    id,
                    ComponentKind::Extension,
                    SimulationPhase::Trace,
                    cadence,
                    Vec::new(),
                    vec![StateChannel::Diagnostics],
                ),
            }
        }
    }

    impl SimulationComponent for CadenceProbe {
        fn contract(&self) -> &ComponentContract {
            &self.contract
        }

        fn tick(
            &mut self,
            context: SimulationTickContext<'_>,
            writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<bool> {
            let tick = context.tick();
            writes.put_component_state_sample(
                StateChannel::Diagnostics,
                self.contract.id().to_string(),
                tick.index,
                tick.time_s,
                vec![tick.time_s],
            );
            Ok(true)
        }

        fn finalize(
            &mut self,
            _state: &ObjectStateStore,
            _writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<()> {
            Ok(())
        }
    }

    fn test_interval_trajectory(
        start_time_s: f64,
        end_time_s: f64,
    ) -> LeibnizResult<Arc<Trajectory>> {
        let states = vec![
            start_time_s,
            0.0,
            0.0,
            1.0,
            0.0,
            0.0,
            end_time_s,
            0.0,
            0.0,
            1.0,
            0.0,
            0.0,
        ];
        let derivatives = vec![1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        Ok(Arc::new(Trajectory::new(
            vec![start_time_s, end_time_s],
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
            Some(derivatives),
        )?))
    }

    fn barrier_clock() -> SimulationClock {
        SimulationClock {
            samples_s: Arc::from(vec![0.0, 2.0].into_boxed_slice()),
            control_dt_s: Some(1.0),
            control_tick_count: 2,
        }
    }

    fn output_sample_clock() -> SimulationClock {
        SimulationClock {
            samples_s: Arc::from(vec![0.0, 60.0, 120.0].into_boxed_slice()),
            control_dt_s: None,
            control_tick_count: 0,
        }
    }

    fn test_lane(
        index: usize,
        id: &str,
        component: Box<dyn SimulationComponent>,
    ) -> LeibnizResult<SpacecraftLane> {
        test_lane_with_components(index, id, vec![component])
    }

    fn test_lane_with_components(
        index: usize,
        id: &str,
        components: Vec<Box<dyn SimulationComponent>>,
    ) -> LeibnizResult<SpacecraftLane> {
        test_lane_with_clock(index, id, barrier_clock(), components)
    }

    fn test_lane_with_clock(
        index: usize,
        id: &str,
        clock: SimulationClock,
        components: Vec<Box<dyn SimulationComponent>>,
    ) -> LeibnizResult<SpacecraftLane> {
        Ok(SpacecraftLane {
            index,
            id: SimulatedObjectId::new(id)?,
            clock,
            components,
            state: ObjectStateStore::default(),
        })
    }

    #[test]
    fn run_lanes_rejects_local_read_without_declared_producer() -> LeibnizResult<()> {
        let lane = test_lane(
            0,
            "source",
            Box::new(LocalDependencyProbe::new(
                "payload-reader",
                SimulationPhase::Payload,
                vec![StateChannel::Payload],
                vec![StateChannel::Diagnostics],
            )),
        )?;

        let err = run_lanes(vec![lane], Some(1))
            .err()
            .expect("missing local producer should fail validation");
        let message = err.to_string();
        assert!(
            message.contains(
                "component 'payload-reader' on object 'source' reads local channel 'payload'"
            ),
            "unexpected error: {message}"
        );
        assert!(
            message.contains("no component declares a write"),
            "unexpected error: {message}"
        );
        Ok(())
    }

    #[test]
    fn run_lanes_rejects_local_read_when_producer_phase_is_later() -> LeibnizResult<()> {
        let lane = test_lane_with_components(
            0,
            "source",
            vec![
                Box::new(LocalDependencyProbe::new(
                    "guidance-reader",
                    SimulationPhase::Guidance,
                    vec![StateChannel::Diagnostics],
                    vec![StateChannel::Events],
                )),
                Box::new(BarrierWriter::new_at_phase(SimulationPhase::Trace)),
            ],
        )?;

        let err = run_lanes(vec![lane], Some(1))
            .err()
            .expect("late local producer should fail validation");
        let message = err.to_string();
        assert!(
            message.contains(
                "component 'guidance-reader' on object 'source' reads local channel 'diagnostics'"
            ),
            "unexpected error: {message}"
        );
        assert!(
            message.contains("producer phase Trace must not run after reader phase Guidance"),
            "unexpected error: {message}"
        );
        Ok(())
    }

    #[test]
    fn run_lanes_rejects_same_tick_local_read_when_producer_phase_is_same() -> LeibnizResult<()> {
        let lane = test_lane_with_components(
            0,
            "source",
            vec![
                Box::new(BarrierWriter::new_at_phase(SimulationPhase::Guidance)),
                Box::new(LocalDependencyProbe::new_same_tick(
                    "guidance-reader",
                    SimulationPhase::Guidance,
                    vec![StateChannel::Diagnostics],
                    vec![StateChannel::Events],
                )),
            ],
        )?;

        let err = run_lanes(vec![lane], Some(1))
            .err()
            .expect("same-phase same-tick local dependency should fail validation");
        let message = err.to_string();
        assert!(
            message.contains(
                "component 'guidance-reader' on object 'source' requires same-tick local channel 'diagnostics'"
            ),
            "unexpected error: {message}"
        );
        assert!(
            message.contains("producer phase Guidance must run before reader phase Guidance"),
            "unexpected error: {message}"
        );
        Ok(())
    }

    #[test]
    fn run_lanes_rejects_same_tick_cross_object_read_when_producer_phase_is_same()
    -> LeibnizResult<()> {
        let err = run_lanes(
            vec![
                test_lane(
                    0,
                    "source",
                    Box::new(BarrierWriter::new_at_phase(SimulationPhase::Guidance)),
                )?,
                test_lane(
                    1,
                    "observer",
                    Box::new(BarrierReader::new_same_tick_at_phase(
                        SimulationPhase::Guidance,
                    )),
                )?,
            ],
            Some(2),
        )
        .err()
        .expect("same-phase same-tick cross-object dependency should fail validation");
        let message = err.to_string();
        assert!(
            message.contains(
                "component 'reader' on object 'observer' requires same-tick channel 'diagnostics' from object 'source'"
            ),
            "unexpected error: {message}"
        );
        assert!(
            message.contains("producer phase Guidance must run before reader phase Guidance"),
            "unexpected error: {message}"
        );
        Ok(())
    }

    #[test]
    fn run_lanes_rejects_spacecraft_lanes_with_different_clocks() -> LeibnizResult<()> {
        let lane_a = test_lane(
            0,
            "a",
            Box::new(CadenceProbe::new(
                "probe-a",
                ComponentCadence::ControlTick {
                    dt_s: 1.0,
                    tick_count: 2,
                },
            )),
        )?;
        let lane_b = test_lane_with_clock(
            1,
            "b",
            SimulationClock {
                samples_s: Arc::from(vec![0.0, 3.0].into_boxed_slice()),
                control_dt_s: Some(1.0),
                control_tick_count: 3,
            },
            vec![Box::new(CadenceProbe::new(
                "probe-b",
                ComponentCadence::ControlTick {
                    dt_s: 1.0,
                    tick_count: 3,
                },
            ))],
        )?;

        let err = run_lanes(vec![lane_a, lane_b], Some(2))
            .err()
            .expect("mixed lane clocks should fail validation");
        let message = err.to_string();
        assert!(
            message.contains("object 'b' uses a different simulation clock than object 'a'"),
            "unexpected error: {message}"
        );
        assert!(
            message.contains("all spacecraft lanes must share one time grid"),
            "unexpected error: {message}"
        );
        Ok(())
    }

    #[test]
    fn run_lanes_rejects_control_tick_cadence_that_does_not_match_clock() -> LeibnizResult<()> {
        let lane = test_lane(
            0,
            "source",
            Box::new(CadenceProbe::new(
                "wrong-grid",
                ComponentCadence::ControlTick {
                    dt_s: 0.5,
                    tick_count: 4,
                },
            )),
        )?;

        let err = run_lanes(vec![lane], Some(1))
            .err()
            .expect("mismatched cadence should fail validation");
        let message = err.to_string();
        assert!(
            message.contains("component 'wrong-grid' on object 'source' declares control grid"),
            "unexpected error: {message}"
        );
        assert!(
            message.contains("simulation clock control grid"),
            "unexpected error: {message}"
        );
        Ok(())
    }

    #[test]
    fn run_lanes_rejects_output_sample_cadence_on_control_grid() -> LeibnizResult<()> {
        let lane = test_lane(
            0,
            "source",
            Box::new(CadenceProbe::new(
                "sample-only",
                ComponentCadence::OutputSample,
            )),
        )?;

        let err = run_lanes(vec![lane], Some(1))
            .err()
            .expect("output sample cadence on a control grid should fail validation");
        let message = err.to_string();
        assert!(
            message.contains(
                "component 'sample-only' on object 'source' declares output-sample cadence"
            ),
            "unexpected error: {message}"
        );
        assert!(
            message.contains("control-grid simulations require component cadence"),
            "unexpected error: {message}"
        );
        Ok(())
    }

    #[test]
    fn run_lanes_accepts_output_sample_cadence_on_output_grid() -> LeibnizResult<()> {
        let outputs = run_lanes(
            vec![test_lane_with_clock(
                0,
                "source",
                output_sample_clock(),
                vec![Box::new(CadenceProbe::new(
                    "sample-only",
                    ComponentCadence::OutputSample,
                ))],
            )?],
            Some(1),
        )?;

        let source = outputs
            .iter()
            .find(|output| output.run.id().as_str() == "source")
            .expect("source lane should produce output");
        let samples = source
            .run
            .state()
            .component_state_samples(StateChannel::Diagnostics, "sample-only");
        assert_eq!(samples.len(), 2);
        assert_eq!(samples[0].sample_index, 0);
        assert_eq!(samples[0].time_s, 0.0);
        assert_eq!(samples[1].sample_index, 1);
        assert_eq!(samples[1].time_s, 60.0);
        Ok(())
    }

    #[test]
    fn run_lanes_uses_global_tick_barriers_between_parallel_lane_steps() -> LeibnizResult<()> {
        let outputs = run_lanes(
            vec![
                test_lane(0, "source", Box::new(BarrierWriter::new()))?,
                test_lane(1, "observer", Box::new(BarrierReader::new()))?,
            ],
            Some(2),
        )?;

        let observer = outputs
            .iter()
            .find(|output| output.run.id().as_str() == "observer")
            .expect("observer lane should produce output");
        let samples = observer
            .run
            .state()
            .component_state_samples(StateChannel::Diagnostics, "reader");
        assert_eq!(samples.len(), 1);
        assert_eq!(samples[0].sample_index, 1);
        assert_eq!(samples[0].time_s, 1.0);
        assert_eq!(samples[0].numeric_vector_values(), Some(&[0.0][..]));
        Ok(())
    }

    #[test]
    fn run_lanes_uses_phase_barrier_for_same_lane_component_reads() -> LeibnizResult<()> {
        let outputs = run_lanes(
            vec![test_lane_with_components(
                0,
                "source",
                vec![
                    Box::new(BarrierWriter::new()),
                    Box::new(LocalBarrierReader::new()),
                ],
            )?],
            Some(1),
        )?;

        let source = outputs
            .iter()
            .find(|output| output.run.id().as_str() == "source")
            .expect("source lane should produce output");
        let samples = source
            .run
            .state()
            .component_state_samples(StateChannel::Diagnostics, "local-reader");
        assert_eq!(samples.len(), 1);
        assert_eq!(samples[0].sample_index, 1);
        assert_eq!(samples[0].time_s, 1.0);
        assert_eq!(samples[0].numeric_vector_values(), Some(&[0.0][..]));
        Ok(())
    }

    #[test]
    fn run_lanes_exposes_same_tick_writes_after_same_lane_phase_barriers() -> LeibnizResult<()> {
        let outputs = run_lanes(
            vec![test_lane_with_components(
                0,
                "source",
                vec![
                    Box::new(BarrierWriter::new_at_phase(SimulationPhase::Trajectory)),
                    Box::new(LocalPhaseReader::new()),
                ],
            )?],
            Some(1),
        )?;

        let source = outputs
            .iter()
            .find(|output| output.run.id().as_str() == "source")
            .expect("source lane should produce output");
        let samples = source
            .run
            .state()
            .component_state_samples(StateChannel::Diagnostics, "local-phase-reader");
        assert_eq!(samples.len(), 2);
        assert_eq!(samples[0].sample_index, 0);
        assert_eq!(samples[0].time_s, 0.0);
        assert_eq!(samples[0].numeric_vector_values(), Some(&[0.0][..]));
        assert_eq!(samples[1].sample_index, 1);
        assert_eq!(samples[1].time_s, 1.0);
        assert_eq!(samples[1].numeric_vector_values(), Some(&[1.0][..]));
        Ok(())
    }

    #[test]
    fn run_lanes_exposes_same_tick_writes_after_global_phase_barriers() -> LeibnizResult<()> {
        let outputs = run_lanes(
            vec![
                test_lane(
                    0,
                    "source",
                    Box::new(BarrierWriter::new_at_phase(SimulationPhase::Trajectory)),
                )?,
                test_lane(1, "observer", Box::new(PhaseReader::new()))?,
            ],
            Some(2),
        )?;

        let observer = outputs
            .iter()
            .find(|output| output.run.id().as_str() == "observer")
            .expect("observer lane should produce output");
        let samples = observer
            .run
            .state()
            .component_state_samples(StateChannel::Diagnostics, "phase-reader");
        assert_eq!(samples.len(), 2);
        assert_eq!(samples[0].sample_index, 0);
        assert_eq!(samples[0].time_s, 0.0);
        assert_eq!(samples[0].numeric_vector_values(), Some(&[0.0][..]));
        assert_eq!(samples[1].sample_index, 1);
        assert_eq!(samples[1].time_s, 1.0);
        assert_eq!(samples[1].numeric_vector_values(), Some(&[1.0][..]));
        Ok(())
    }

    #[test]
    fn run_lanes_exposes_same_tick_trajectory_intervals_after_global_phase_barriers()
    -> LeibnizResult<()> {
        let outputs = run_lanes(
            vec![
                test_lane(0, "source", Box::new(IntervalWriter::new()))?,
                test_lane(1, "observer", Box::new(IntervalReader::new()))?,
            ],
            Some(2),
        )?;

        let observer = outputs
            .iter()
            .find(|output| output.run.id().as_str() == "observer")
            .expect("observer lane should produce output");
        let samples = observer
            .run
            .state()
            .component_state_samples(StateChannel::Diagnostics, "interval-reader");
        assert_eq!(samples.len(), 2);
        assert_eq!(samples[0].sample_index, 0);
        assert_eq!(samples[0].time_s, 0.0);
        assert_eq!(samples[0].numeric_vector_values(), Some(&[2.0][..]));
        assert_eq!(samples[1].sample_index, 1);
        assert_eq!(samples[1].time_s, 1.0);
        assert_eq!(samples[1].numeric_vector_values(), Some(&[2.0][..]));
        Ok(())
    }
}
