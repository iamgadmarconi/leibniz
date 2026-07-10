//! Spacecraft scheduler for unified simulation runs.

use std::sync::Arc;

use rayon::prelude::*;

use super::{
    clock::ClockPlan,
    compile::CompiledSimulation,
    component::{SimulationPhase, SimulationTick},
    environment::ResolvedSimulationEnvironment,
    lane::{LaneOutput, SpacecraftLane},
    snapshot::SnapshotBuilder,
};
use crate::{
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        observability::run_observed,
    },
    simulation::SimulationRun,
};

pub(in crate::simulation) fn execute(
    prepared: CompiledSimulation<'_>,
    parallelism: Option<usize>,
) -> LeibnizResult<SimulationRun> {
    run_observed("simulation.kernel", || {
        let CompiledSimulation {
            clock,
            lanes,
            environment,
        } = prepared;
        let environment = environment.resolve()?;
        let lane_count = lanes.len();
        let completed = run_lanes_with_environment(&clock, lanes, parallelism, &environment)?;
        let mut slots = (0..lane_count).map(|_| None).collect::<Vec<_>>();
        for output in completed {
            if !Arc::ptr_eq(&clock.samples_s, &output.time_grid_s) {
                return Err(LeibnizError::runtime(
                    "simulation kernel: compiled lane did not retain the canonical shared run schedule",
                ));
            }
            slots[output.index] = Some(output.run);
        }
        let spacecraft = slots
            .into_iter()
            .map(|slot| {
                slot.ok_or_else(|| {
                    LeibnizError::runtime(
                        "simulation kernel: every lane must produce exactly one result",
                    )
                })
            })
            .collect::<LeibnizResult<Vec<_>>>()?;
        Ok(SimulationRun {
            time_grid_s: clock.shared_samples_s(),
            spacecraft,
        })
    })
}

fn run_lanes_with_environment(
    clock: &ClockPlan,
    mut lanes: Vec<SpacecraftLane<'_>>,
    max_threads: Option<usize>,
    environment: &ResolvedSimulationEnvironment,
) -> LeibnizResult<Vec<LaneOutput>> {
    match max_threads {
        Some(1) => run_lanes_sequential_with_environment(clock, &mut lanes, environment)?,
        Some(n) => {
            let pool = rayon::ThreadPoolBuilder::new()
                .num_threads(n)
                .build()
                .map_err(|e| LeibnizError::Runtime(format!("failed to create thread pool: {e}")))?;
            pool.install(|| run_lanes_parallel_with_environment(clock, &mut lanes, environment))?;
        }
        None => run_lanes_parallel_with_environment(clock, &mut lanes, environment)?,
    };

    Ok(lanes.into_iter().map(SpacecraftLane::into_output).collect())
}

fn run_lanes_sequential_with_environment(
    clock: &ClockPlan,
    lanes: &mut [SpacecraftLane<'_>],
    environment: &ResolvedSimulationEnvironment,
) -> LeibnizResult<()> {
    seed_lanes_for_execution(clock, lanes, environment)?;
    let tick_count = clock.execution_tick_count();
    let phases = scheduler_phases(lanes);
    let mut snapshots = SnapshotBuilder::new(lanes);
    for index in 0..tick_count {
        let tick = SimulationTick {
            index,
            time_s: clock.tick_time_s(index)?,
        };
        for phase in &phases {
            let snapshot = snapshots.barrier_snapshot(lanes)?;
            for lane in lanes.iter_mut() {
                lane.run_phase(tick, tick_count, *phase, &snapshot)?;
            }
        }
    }
    for lane in lanes.iter_mut() {
        lane.finalize_components(clock.t_end_s())?;
    }
    Ok(())
}

fn run_lanes_parallel_with_environment(
    clock: &ClockPlan,
    lanes: &mut [SpacecraftLane<'_>],
    environment: &ResolvedSimulationEnvironment,
) -> LeibnizResult<()> {
    seed_lanes_for_execution(clock, lanes, environment)?;
    let tick_count = clock.execution_tick_count();
    let phases = scheduler_phases(lanes);
    let mut snapshots = SnapshotBuilder::new(lanes);
    for index in 0..tick_count {
        let tick = SimulationTick {
            index,
            time_s: clock.tick_time_s(index)?,
        };
        for phase in &phases {
            let snapshot = snapshots.barrier_snapshot(lanes)?;
            let results = lanes
                .par_iter_mut()
                .map(|lane| lane.run_phase(tick, tick_count, *phase, &snapshot))
                .collect::<Vec<_>>();
            collect_lane_results(results)?;
        }
    }
    let results = lanes
        .par_iter_mut()
        .map(|lane| lane.finalize_components(clock.t_end_s()))
        .collect::<Vec<_>>();
    collect_lane_results(results)
}

fn seed_lanes_for_execution(
    clock: &ClockPlan,
    lanes: &mut [SpacecraftLane<'_>],
    environment: &ResolvedSimulationEnvironment,
) -> LeibnizResult<()> {
    // Initialization is execution work: it may resolve runtime providers and
    // initialize stateful FSW pipelines. Complete it for every lane before
    // any component performs seed-time integration so a failure cannot leave
    // another lane partially advanced.
    for lane in lanes.iter_mut() {
        lane.initialize_dynamics_component(clock.t_start_s(), environment)?;
    }
    for lane in lanes.iter_mut() {
        lane.initialize_fsw_components(clock.t_start_s(), environment)?;
    }
    // Command-free trajectory seeds integrate the first lookahead interval,
    // so seeding belongs to execution rather than compilation. Run it in
    // deterministic lane/component order immediately before the first phase
    // snapshot, regardless of later sequential or parallel tick execution.
    for lane in lanes {
        lane.seed_components(clock.t_start_s())?;
    }
    Ok(())
}

#[cfg(test)]
fn run_lanes(
    clock: &ClockPlan,
    lanes: Vec<SpacecraftLane<'_>>,
    max_threads: Option<usize>,
) -> LeibnizResult<Vec<LaneOutput>> {
    run_lanes_with_environment(
        clock,
        lanes,
        max_threads,
        &ResolvedSimulationEnvironment::empty(),
    )
}

#[cfg(test)]
fn run_lanes_sequential(clock: &ClockPlan, lanes: &mut [SpacecraftLane<'_>]) -> LeibnizResult<()> {
    run_lanes_sequential_with_environment(clock, lanes, &ResolvedSimulationEnvironment::empty())
}

#[cfg(test)]
fn run_lanes_parallel(clock: &ClockPlan, lanes: &mut [SpacecraftLane<'_>]) -> LeibnizResult<()> {
    run_lanes_parallel_with_environment(clock, lanes, &ResolvedSimulationEnvironment::empty())
}

fn scheduler_phases(lanes: &[SpacecraftLane<'_>]) -> Vec<SimulationPhase> {
    let mut phases = lanes
        .iter()
        .flat_map(SpacecraftLane::component_phases)
        .collect::<Vec<_>>();
    phases.sort();
    phases.dedup();
    phases
}

fn collect_lane_results(results: Vec<LeibnizResult<()>>) -> LeibnizResult<()> {
    for result in results {
        result?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use std::sync::{
        Arc,
        atomic::{AtomicUsize, Ordering},
    };

    use super::{
        super::{
            component::{
                ComponentCadence, ComponentContract, ComponentKind, ComponentStateReader,
                ComponentTickOutcome, CrossObjectStateRead, SimulationComponent, SimulationPhase,
                SimulationTickContext, StateReadDependency,
            },
            state::{ActuatorCommandSample, ObjectStateStore, StateKey, StatePort, WriteStage},
            unit_of_work::StateUnitOfWork,
        },
        *,
    };
    use crate::{
        dynamics::{
            attitude::ActuatorCommands,
            dynamics::context::{StateLayout, UnitSystem},
            trajectory::{Trajectory, TrajectoryMetadata},
        },
        environment::frames::Frame,
        mission::spacecraft::{FrameSpec, SpacecraftState, TimeTag},
        simulation::SimulatedObjectId,
    };

    fn test_contract(
        id: &str,
        kind: ComponentKind,
        phase: SimulationPhase,
        cadence: ComponentCadence,
        reads: Vec<StateReadDependency>,
        writes: Vec<StatePort>,
    ) -> ComponentContract {
        ComponentContract::new(id, kind, phase, cadence, reads, writes)
    }

    fn probe_port(component_id: &str) -> StatePort {
        StatePort::actuator_command(component_id)
    }

    fn put_probe_sample(
        writes: &mut StateUnitOfWork,
        component_id: &str,
        sample_index: usize,
        time_s: f64,
        values: Vec<f64>,
    ) {
        writes.put_actuator_command_sample(
            component_id,
            sample_index,
            time_s,
            ActuatorCommands {
                wheel_torques_nm: values,
                ..ActuatorCommands::default()
            },
        );
    }

    fn probe_values(sample: &ActuatorCommandSample) -> LeibnizResult<&[f64]> {
        sample
            .state
            .active()
            .map(|commands| commands.wheel_torques_nm.as_slice())
            .ok_or_else(|| LeibnizError::runtime("probe command was unexpectedly ceased"))
    }

    fn assert_terminal_cessation(
        samples: &[&ActuatorCommandSample],
        active_count: usize,
        terminal_index: usize,
        terminal_time_s: f64,
    ) {
        assert_eq!(samples.len(), active_count + 1);
        let terminal = samples[active_count];
        assert_eq!(terminal.sample_index, terminal_index);
        assert_eq!(terminal.time_s, terminal_time_s);
        assert!(terminal.state.is_ceased());
    }

    struct BarrierWriter {
        contract: ComponentContract,
    }

    impl BarrierWriter {
        fn new() -> Self {
            Self::new_at_phase(SimulationPhase::CommsTerminal)
        }

        fn new_at_phase(phase: SimulationPhase) -> Self {
            Self {
                contract: test_contract(
                    "writer",
                    ComponentKind::CommsTerminal,
                    phase,
                    ComponentCadence::ControlTick {
                        dt_s: 1.0,
                        tick_count: 2,
                    },
                    Vec::new(),
                    vec![probe_port("writer")],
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
        ) -> LeibnizResult<ComponentTickOutcome> {
            let tick = context.tick();
            put_probe_sample(
                writes,
                self.contract.id(),
                tick.index,
                tick.time_s,
                vec![tick.index as f64],
            );
            Ok(ComponentTickOutcome::Continue)
        }

        fn finalize(
            self: Box<Self>,
            _state: ComponentStateReader<'_>,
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
            Self::new_at_phase(SimulationPhase::CommsTerminal)
        }

        fn new_at_phase(phase: SimulationPhase) -> Self {
            Self::with_cross_object_read(
                CrossObjectStateRead::new("source", probe_port("writer")),
                phase,
            )
        }

        fn with_cross_object_read(read: CrossObjectStateRead, phase: SimulationPhase) -> Self {
            Self {
                contract: test_contract(
                    "reader",
                    ComponentKind::CommsTerminal,
                    phase,
                    ComponentCadence::ControlTick {
                        dt_s: 1.0,
                        tick_count: 2,
                    },
                    Vec::new(),
                    vec![probe_port("reader")],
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
        ) -> LeibnizResult<ComponentTickOutcome> {
            let tick = context.tick();
            let source_sample = match context.simulation_state().object_state("source")? {
                Some(reader) => reader.latest_actuator_command_sample("writer")?,
                None => None,
            };

            if tick.index == 0 {
                if source_sample.is_some() {
                    return Err(LeibnizError::runtime(
                        "tick-0 barrier snapshot should not contain same-tick writes",
                    ));
                }
                return Ok(ComponentTickOutcome::Continue);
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
            put_probe_sample(
                writes,
                self.contract.id(),
                tick.index,
                tick.time_s,
                probe_values(sample)?.to_vec(),
            );
            Ok(ComponentTickOutcome::Continue)
        }

        fn finalize(
            self: Box<Self>,
            _state: ComponentStateReader<'_>,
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
                contract: test_contract(
                    "local-reader",
                    ComponentKind::CommsTerminal,
                    SimulationPhase::CommsTerminal,
                    ComponentCadence::ControlTick {
                        dt_s: 1.0,
                        tick_count: 2,
                    },
                    vec![StateReadDependency::new(probe_port("writer"))],
                    vec![probe_port("local-reader")],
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
        ) -> LeibnizResult<ComponentTickOutcome> {
            let tick = context.tick();
            let source_sample = context
                .local_state()
                .latest_actuator_command_sample("writer")?;

            if tick.index == 0 {
                if source_sample.is_some() {
                    return Err(LeibnizError::runtime(
                        "same-lane phase snapshot should not contain same-tick writes",
                    ));
                }
                return Ok(ComponentTickOutcome::Continue);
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
            put_probe_sample(
                writes,
                self.contract.id(),
                tick.index,
                tick.time_s,
                probe_values(sample)?.to_vec(),
            );
            Ok(ComponentTickOutcome::Continue)
        }

        fn finalize(
            self: Box<Self>,
            _state: ComponentStateReader<'_>,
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
                contract: test_contract(
                    "local-phase-reader",
                    ComponentKind::CommsTerminal,
                    SimulationPhase::Guidance,
                    ComponentCadence::ControlTick {
                        dt_s: 1.0,
                        tick_count: 2,
                    },
                    Vec::new(),
                    vec![probe_port("local-phase-reader")],
                )
                .with_same_tick_reads(vec![probe_port("writer")]),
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
        ) -> LeibnizResult<ComponentTickOutcome> {
            let tick = context.tick();
            let sample = context
                .local_state()
                .latest_actuator_command_sample("writer")?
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
            put_probe_sample(
                writes,
                self.contract.id(),
                tick.index,
                tick.time_s,
                probe_values(sample)?.to_vec(),
            );
            Ok(ComponentTickOutcome::Continue)
        }

        fn finalize(
            self: Box<Self>,
            _state: ComponentStateReader<'_>,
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
                contract: test_contract(
                    "phase-reader",
                    ComponentKind::CommsTerminal,
                    SimulationPhase::Guidance,
                    ComponentCadence::ControlTick {
                        dt_s: 1.0,
                        tick_count: 2,
                    },
                    Vec::new(),
                    vec![probe_port("phase-reader")],
                )
                .with_cross_object_reads(vec![
                    CrossObjectStateRead::new_same_tick("source", probe_port("writer")),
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
        ) -> LeibnizResult<ComponentTickOutcome> {
            let tick = context.tick();
            let sample = context
                .simulation_state()
                .object_state("source")?
                .ok_or_else(|| LeibnizError::runtime("source object is absent from snapshot"))?
                .latest_actuator_command_sample("writer")?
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
            put_probe_sample(
                writes,
                self.contract.id(),
                tick.index,
                tick.time_s,
                probe_values(sample)?.to_vec(),
            );
            Ok(ComponentTickOutcome::Continue)
        }

        fn finalize(
            self: Box<Self>,
            _state: ComponentStateReader<'_>,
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
                contract: test_contract(
                    "interval-writer",
                    ComponentKind::Trajectory,
                    SimulationPhase::Environment,
                    ComponentCadence::ControlTick {
                        dt_s: 1.0,
                        tick_count: 2,
                    },
                    Vec::new(),
                    vec![StatePort::trajectory_interval("interval-writer")],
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
        ) -> LeibnizResult<ComponentTickOutcome> {
            let tick = context.tick();
            writes.put_trajectory_interval(
                tick.index,
                tick.time_s,
                tick.time_s + 1.0,
                test_interval_trajectory(tick.time_s, tick.time_s + 1.0)?,
            );
            Ok(ComponentTickOutcome::Continue)
        }

        fn finalize(
            self: Box<Self>,
            _state: ComponentStateReader<'_>,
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
                contract: test_contract(
                    "interval-reader",
                    ComponentKind::CommsTerminal,
                    SimulationPhase::Guidance,
                    ComponentCadence::ControlTick {
                        dt_s: 1.0,
                        tick_count: 2,
                    },
                    Vec::new(),
                    vec![probe_port("interval-reader")],
                )
                .with_cross_object_reads(vec![
                    CrossObjectStateRead::new_same_tick(
                        "source",
                        StatePort::trajectory_interval("interval-writer"),
                    ),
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
        ) -> LeibnizResult<ComponentTickOutcome> {
            let tick = context.tick();
            let interval = context
                .simulation_state()
                .latest_trajectory_interval("source", "interval-writer")?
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
            put_probe_sample(
                writes,
                self.contract.id(),
                tick.index,
                tick.time_s,
                vec![interval.trajectory.n_points() as f64],
            );
            Ok(ComponentTickOutcome::Continue)
        }

        fn finalize(
            self: Box<Self>,
            _state: ComponentStateReader<'_>,
            _writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<()> {
            Ok(())
        }
    }

    /// K7 barrier-visibility peer: writes its own Diagnostics sample every
    /// tick and cross-object-reads the mirror peer's Diagnostics in the SAME
    /// phase. Asserts (in-tick, tolerance 0) that it never observes a
    /// same-phase write: nothing at tick 0, exactly the peer's tick k-1
    /// sample at tick k. The per-tick sample carries `[tick]` at tick 0 and
    /// `[tick, observed_index, observed_time]` afterwards, staged under the
    /// component's OWN id (commit-time key ownership forbids writing under
    /// any other id).
    struct MutualPhasePeer {
        contract: ComponentContract,
        peer: String,
    }

    impl MutualPhasePeer {
        fn new(peer: &str) -> Self {
            Self {
                contract: test_contract(
                    "peer",
                    ComponentKind::CommsTerminal,
                    SimulationPhase::Guidance,
                    ComponentCadence::ControlTick {
                        dt_s: 1.0,
                        tick_count: 3,
                    },
                    Vec::new(),
                    vec![probe_port("peer")],
                )
                .with_cross_object_reads(vec![CrossObjectStateRead::new(peer, probe_port("peer"))]),
                peer: peer.to_string(),
            }
        }
    }

    impl SimulationComponent for MutualPhasePeer {
        fn contract(&self) -> &ComponentContract {
            &self.contract
        }

        fn tick(
            &mut self,
            context: SimulationTickContext<'_>,
            writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<ComponentTickOutcome> {
            let tick = context.tick();
            let observed = match context.simulation_state().object_state(&self.peer)? {
                Some(reader) => reader.latest_actuator_command_sample("peer")?,
                None => None,
            };

            let mut values = vec![tick.index as f64];
            if tick.index == 0 {
                if observed.is_some() {
                    return Err(LeibnizError::runtime(
                        "tick-0 barrier snapshot must not contain the peer's same-phase write",
                    ));
                }
            } else {
                let sample = observed.ok_or_else(|| {
                    LeibnizError::runtime(format!(
                        "tick-{} barrier snapshot should contain the peer's tick-{} write",
                        tick.index,
                        tick.index - 1
                    ))
                })?;
                // Anchored grid, dt = 1.0, t_start = 0.0: t_{k-1} == (k-1) as
                // f64 exactly (tolerance 0). The peer's latest sample carries
                // its tick index in values[0].
                if sample.sample_index != tick.index - 1 || sample.time_s != (tick.index - 1) as f64
                {
                    return Err(LeibnizError::runtime(format!(
                        "expected peer tick-{} sample, got index={} time={}",
                        tick.index - 1,
                        sample.sample_index,
                        sample.time_s
                    )));
                }
                values.extend([sample.sample_index as f64, sample.time_s]);
            }

            put_probe_sample(writes, self.contract.id(), tick.index, tick.time_s, values);
            Ok(ComponentTickOutcome::Continue)
        }

        fn finalize(
            self: Box<Self>,
            _state: ComponentStateReader<'_>,
            _writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<()> {
            Ok(())
        }
    }

    /// K7: writes a declared typed probe port every tick; no contract in the
    /// first run declares that port as a read anywhere.
    struct PowerWriter {
        contract: ComponentContract,
    }

    impl PowerWriter {
        fn new() -> Self {
            Self {
                contract: test_contract(
                    "power-writer",
                    ComponentKind::CommsTerminal,
                    SimulationPhase::Environment,
                    ComponentCadence::ControlTick {
                        dt_s: 1.0,
                        tick_count: 3,
                    },
                    Vec::new(),
                    vec![probe_port("power-writer")],
                ),
            }
        }
    }

    impl SimulationComponent for PowerWriter {
        fn contract(&self) -> &ComponentContract {
            &self.contract
        }

        fn tick(
            &mut self,
            context: SimulationTickContext<'_>,
            writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<ComponentTickOutcome> {
            let tick = context.tick();
            put_probe_sample(
                writes,
                self.contract.id(),
                tick.index,
                tick.time_s,
                vec![tick.index as f64],
            );
            Ok(ComponentTickOutcome::Continue)
        }

        fn finalize(
            self: Box<Self>,
            _state: ComponentStateReader<'_>,
            _writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<()> {
            Ok(())
        }
    }

    /// Probe that verifies a contract-scoped reader rejects an undeclared port.
    struct UndeclaredPowerProbe {
        contract: ComponentContract,
    }

    impl UndeclaredPowerProbe {
        fn new() -> Self {
            Self {
                contract: test_contract(
                    "power-probe",
                    ComponentKind::CommsTerminal,
                    SimulationPhase::CommsTerminal,
                    ComponentCadence::ControlTick {
                        dt_s: 1.0,
                        tick_count: 3,
                    },
                    Vec::new(),
                    vec![probe_port("power-probe")],
                ),
            }
        }
    }

    impl SimulationComponent for UndeclaredPowerProbe {
        fn contract(&self) -> &ComponentContract {
            &self.contract
        }

        fn tick(
            &mut self,
            context: SimulationTickContext<'_>,
            writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<ComponentTickOutcome> {
            let tick = context.tick();
            let error = context
                .local_state()
                .latest_actuator_command_sample("power-writer")
                .expect_err("an undeclared exact port must be rejected");
            if !error.to_string().contains("attempted an undeclared read") {
                return Err(LeibnizError::runtime(format!(
                    "unexpected undeclared-read error at tick {}: {error}",
                    tick.index,
                )));
            }
            put_probe_sample(
                writes,
                self.contract.id(),
                tick.index,
                tick.time_s,
                vec![tick.index as f64],
            );
            Ok(ComponentTickOutcome::Continue)
        }

        fn finalize(
            self: Box<Self>,
            _state: ComponentStateReader<'_>,
            _writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<()> {
            Ok(())
        }
    }

    /// K7: contract-only co-resident that declares the exact typed writer port
    /// but never ticks. Its declaration contributes to snapshot materialization
    /// without granting that capability to sibling components.
    struct PowerReadDeclarer {
        contract: ComponentContract,
    }

    impl PowerReadDeclarer {
        fn new() -> Self {
            Self {
                contract: test_contract(
                    "power-declarer",
                    ComponentKind::CommsTerminal,
                    SimulationPhase::Guidance,
                    ComponentCadence::ControlTick {
                        dt_s: 1.0,
                        tick_count: 3,
                    },
                    vec![StateReadDependency::new(probe_port("power-writer"))],
                    Vec::new(),
                ),
            }
        }
    }

    impl SimulationComponent for PowerReadDeclarer {
        fn contract(&self) -> &ComponentContract {
            &self.contract
        }

        fn finalize(
            self: Box<Self>,
            _state: ComponentStateReader<'_>,
            _writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<()> {
            Ok(())
        }
    }

    /// Probe that verifies a sibling declaration never grants read authority.
    struct UnionScopePowerProbe {
        contract: ComponentContract,
    }

    impl UnionScopePowerProbe {
        fn new() -> Self {
            Self {
                contract: test_contract(
                    "union-probe",
                    ComponentKind::CommsTerminal,
                    SimulationPhase::CommsTerminal,
                    ComponentCadence::ControlTick {
                        dt_s: 1.0,
                        tick_count: 3,
                    },
                    Vec::new(),
                    vec![probe_port("union-probe")],
                ),
            }
        }
    }

    impl SimulationComponent for UnionScopePowerProbe {
        fn contract(&self) -> &ComponentContract {
            &self.contract
        }

        fn tick(
            &mut self,
            context: SimulationTickContext<'_>,
            writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<ComponentTickOutcome> {
            let tick = context.tick();
            let error = context
                .local_state()
                .latest_actuator_command_sample("power-writer")
                .expect_err("a sibling's declaration must not authorize this reader");
            if !error.to_string().contains("attempted an undeclared read") {
                return Err(LeibnizError::runtime(format!(
                    "unexpected sibling-scope read error at tick {}: {error}",
                    tick.index,
                )));
            }
            put_probe_sample(
                writes,
                self.contract.id(),
                tick.index,
                tick.time_s,
                vec![tick.index as f64],
            );
            Ok(ComponentTickOutcome::Continue)
        }

        fn finalize(
            self: Box<Self>,
            _state: ComponentStateReader<'_>,
            _writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<()> {
            Ok(())
        }
    }

    struct CadenceProbe {
        contract: ComponentContract,
    }

    struct ExecutionSeedProbe {
        contract: ComponentContract,
        initialize_count: Arc<AtomicUsize>,
        seed_count: Arc<AtomicUsize>,
        tick_count: Arc<AtomicUsize>,
    }

    impl ExecutionSeedProbe {
        fn new(
            initialize_count: Arc<AtomicUsize>,
            seed_count: Arc<AtomicUsize>,
            tick_count: Arc<AtomicUsize>,
        ) -> Self {
            Self {
                contract: test_contract(
                    "execution-seed",
                    ComponentKind::CommsTerminal,
                    SimulationPhase::CommsTerminal,
                    ComponentCadence::ControlTick {
                        dt_s: 1.0,
                        tick_count: 2,
                    },
                    Vec::new(),
                    Vec::new(),
                ),
                initialize_count,
                seed_count,
                tick_count,
            }
        }
    }

    impl SimulationComponent for ExecutionSeedProbe {
        fn contract(&self) -> &ComponentContract {
            &self.contract
        }

        fn initialize(
            &mut self,
            _environment: &crate::simulation::kernel::environment::ResolvedSimulationEnvironment,
            _writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<()> {
            self.initialize_count.fetch_add(1, Ordering::SeqCst);
            Ok(())
        }

        fn seed(
            &mut self,
            _state: ComponentStateReader<'_>,
            _writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<()> {
            self.seed_count.fetch_add(1, Ordering::SeqCst);
            Ok(())
        }

        fn tick(
            &mut self,
            _context: SimulationTickContext<'_>,
            _writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<ComponentTickOutcome> {
            if self.initialize_count.load(Ordering::SeqCst) != 1
                || self.seed_count.load(Ordering::SeqCst) != 1
            {
                return Err(LeibnizError::runtime(
                    "component tick ran without exactly one initialization and execution seed",
                ));
            }
            self.tick_count.fetch_add(1, Ordering::SeqCst);
            Ok(ComponentTickOutcome::Continue)
        }

        fn finalize(
            self: Box<Self>,
            _state: ComponentStateReader<'_>,
            _writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<()> {
            Ok(())
        }
    }

    /// Lifecycle probe that publishes a nonzero command for tick 0, then
    /// completes at tick 1 without publishing another command. The scheduler
    /// must replace the held command with an explicit `Ceased` state before
    /// the Integrate phase observes that same tick.
    struct TerminalCommandProbe {
        contract: ComponentContract,
        tick_count: Arc<AtomicUsize>,
        finalize_count: Arc<AtomicUsize>,
        terminal_outcome: ComponentTickOutcome,
    }

    impl TerminalCommandProbe {
        fn new(
            tick_count: Arc<AtomicUsize>,
            finalize_count: Arc<AtomicUsize>,
            terminal_outcome: ComponentTickOutcome,
        ) -> Self {
            Self {
                contract: ComponentContract::new(
                    "terminal-writer",
                    ComponentKind::Adcs,
                    SimulationPhase::Control,
                    ComponentCadence::ControlTick {
                        dt_s: 1.0,
                        tick_count: 4,
                    },
                    Vec::new(),
                    vec![StatePort::actuator_command("terminal-writer")],
                ),
                tick_count,
                finalize_count,
                terminal_outcome,
            }
        }
    }

    impl SimulationComponent for TerminalCommandProbe {
        fn contract(&self) -> &ComponentContract {
            &self.contract
        }

        fn tick(
            &mut self,
            context: SimulationTickContext<'_>,
            writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<ComponentTickOutcome> {
            let tick = context.tick();
            self.tick_count.fetch_add(1, Ordering::SeqCst);
            match tick.index {
                0 => {
                    writes.put_actuator_command_sample(
                        self.contract.id(),
                        tick.index,
                        tick.time_s,
                        ActuatorCommands {
                            wheel_torques_nm: vec![0.2],
                            rcs_throttles: vec![0.75],
                            ..ActuatorCommands::default()
                        },
                    );
                    Ok(ComponentTickOutcome::Continue)
                }
                1 => Ok(self.terminal_outcome),
                _ => Err(LeibnizError::runtime(format!(
                    "completed command producer was reticked at tick {}",
                    tick.index
                ))),
            }
        }

        fn finalize(
            self: Box<Self>,
            _state: ComponentStateReader<'_>,
            writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<()> {
            self.finalize_count.fetch_add(1, Ordering::SeqCst);
            if self.terminal_outcome == ComponentTickOutcome::LaneTerminated {
                writes.put_actuator_command_ceased(self.contract.id(), usize::MAX, 1.0);
            }
            Ok(())
        }
    }

    /// Trajectory probe whose only truth advancement occurs in `finalize`, as
    /// when a terminal event lies after the last shared scheduler sample.
    struct FinalAdvanceTrajectoryProbe {
        contract: ComponentContract,
        terminal_time_s: f64,
    }

    impl FinalAdvanceTrajectoryProbe {
        fn new(terminal_time_s: f64) -> Self {
            Self {
                contract: ComponentContract::new(
                    "final-advance-trajectory",
                    ComponentKind::Trajectory,
                    SimulationPhase::Integrate,
                    ComponentCadence::OutputSample,
                    Vec::new(),
                    vec![
                        StatePort::object_state("final-advance-trajectory"),
                        StatePort::trajectory_sample("final-advance-trajectory"),
                    ],
                ),
                terminal_time_s,
            }
        }
    }

    impl SimulationComponent for FinalAdvanceTrajectoryProbe {
        fn contract(&self) -> &ComponentContract {
            &self.contract
        }

        fn tick(
            &mut self,
            _context: SimulationTickContext<'_>,
            _writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<ComponentTickOutcome> {
            Ok(ComponentTickOutcome::Continue)
        }

        fn finalize(
            self: Box<Self>,
            _state: ComponentStateReader<'_>,
            writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<()> {
            let state = SpacecraftState::translational(
                TimeTag::EphemerisTime(self.terminal_time_s),
                FrameSpec::physical("J2000"),
                [7_000.0, 0.0, 0.0],
                [0.0, 7.5, 0.0],
            )?;
            writes.put_dynamics_state_sample(1, self.terminal_time_s, state);
            Ok(())
        }
    }

    struct FinalizeEpochProbe {
        contract: ComponentContract,
    }

    impl FinalizeEpochProbe {
        fn new() -> Self {
            Self {
                contract: ComponentContract::new(
                    "finalize-epoch-probe",
                    ComponentKind::Adcs,
                    SimulationPhase::Control,
                    ComponentCadence::OutputSample,
                    vec![StateReadDependency::new(StatePort::object_state(
                        "final-advance-trajectory",
                    ))],
                    vec![StatePort::actuator_command("finalize-epoch-probe")],
                ),
            }
        }
    }

    impl SimulationComponent for FinalizeEpochProbe {
        fn contract(&self) -> &ComponentContract {
            &self.contract
        }

        fn tick(
            &mut self,
            _context: SimulationTickContext<'_>,
            _writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<ComponentTickOutcome> {
            Ok(ComponentTickOutcome::Continue)
        }

        fn finalize(
            self: Box<Self>,
            state: ComponentStateReader<'_>,
            writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<()> {
            let final_truth = state
                .latest_object_state_sample("final-advance-trajectory")?
                .ok_or_else(|| {
                    LeibnizError::runtime("finalize epoch probe found no trajectory truth")
                })?;
            put_probe_sample(
                writes,
                self.contract.id(),
                usize::MAX,
                final_truth.time_s,
                vec![final_truth.time_s],
            );
            Ok(())
        }
    }

    /// Integrate-phase observer for the terminal command probe. A positive
    /// value represents live force/mass-flow input; zero represents explicit
    /// cessation. It records every tick so a stale nonzero ZOH is visible.
    struct CommandIntegrationObserver {
        contract: ComponentContract,
    }

    impl CommandIntegrationObserver {
        fn new() -> Self {
            Self {
                contract: ComponentContract::new(
                    "command-observer",
                    ComponentKind::Trajectory,
                    SimulationPhase::Integrate,
                    ComponentCadence::ControlTick {
                        dt_s: 1.0,
                        tick_count: 4,
                    },
                    vec![StateReadDependency::same_tick(StatePort::actuator_command(
                        "terminal-writer",
                    ))],
                    vec![StatePort::actuator_command("command-observer")],
                ),
            }
        }
    }

    impl SimulationComponent for CommandIntegrationObserver {
        fn contract(&self) -> &ComponentContract {
            &self.contract
        }

        fn tick(
            &mut self,
            context: SimulationTickContext<'_>,
            writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<ComponentTickOutcome> {
            let tick = context.tick();
            let command = context
                .local_state()
                .latest_actuator_command_sample("terminal-writer")?
                .ok_or_else(|| LeibnizError::runtime("command observer found no command state"))?;
            let (force_input, torque_input, mass_flow_input) =
                command.state.active().map_or((0.0, 0.0, 0.0), |active| {
                    let throttle_sum = active.rcs_throttles.iter().sum();
                    (
                        throttle_sum,
                        active
                            .wheel_torques_nm
                            .iter()
                            .map(|value| value.abs())
                            .sum(),
                        throttle_sum,
                    )
                });
            put_probe_sample(
                writes,
                self.contract.id(),
                tick.index,
                tick.time_s,
                vec![force_input, torque_input, mass_flow_input],
            );
            Ok(ComponentTickOutcome::Continue)
        }

        fn finalize(
            self: Box<Self>,
            _state: ComponentStateReader<'_>,
            _writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<()> {
            Ok(())
        }
    }

    impl CadenceProbe {
        fn new(id: &str, cadence: ComponentCadence) -> Self {
            Self {
                contract: test_contract(
                    id,
                    ComponentKind::CommsTerminal,
                    SimulationPhase::CommsTerminal,
                    cadence,
                    Vec::new(),
                    vec![probe_port(id)],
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
        ) -> LeibnizResult<ComponentTickOutcome> {
            let tick = context.tick();
            put_probe_sample(
                writes,
                self.contract.id(),
                tick.index,
                tick.time_s,
                vec![tick.time_s],
            );
            Ok(ComponentTickOutcome::Continue)
        }

        fn finalize(
            self: Box<Self>,
            _state: ComponentStateReader<'_>,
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

    fn barrier_clock() -> ClockPlan {
        ClockPlan {
            samples_s: Arc::from(vec![0.0, 2.0].into_boxed_slice()),
            control_dt_s: Some(1.0),
            control_tick_count: 2,
        }
    }

    fn three_tick_clock() -> ClockPlan {
        ClockPlan {
            samples_s: Arc::from(vec![0.0, 3.0].into_boxed_slice()),
            control_dt_s: Some(1.0),
            control_tick_count: 3,
        }
    }

    fn four_tick_clock() -> ClockPlan {
        ClockPlan {
            samples_s: Arc::from(vec![0.0, 4.0].into_boxed_slice()),
            control_dt_s: Some(1.0),
            control_tick_count: 4,
        }
    }

    fn output_sample_clock() -> ClockPlan {
        ClockPlan {
            samples_s: Arc::from(vec![0.0, 60.0, 120.0].into_boxed_slice()),
            control_dt_s: None,
            control_tick_count: 0,
        }
    }

    fn test_lane(
        index: usize,
        id: &str,
        component: Box<dyn SimulationComponent>,
    ) -> LeibnizResult<SpacecraftLane<'static>> {
        test_lane_with_components(index, id, vec![component])
    }

    fn test_lane_with_components(
        index: usize,
        id: &str,
        components: Vec<Box<dyn SimulationComponent>>,
    ) -> LeibnizResult<SpacecraftLane<'static>> {
        Ok(SpacecraftLane::from_components(
            index,
            SimulatedObjectId::new(id)?,
            components,
            ObjectStateStore::default(),
            Arc::from([0.0, 1.0]),
        ))
    }

    /// MILESTONE KEY TEST (K7): a reader must never observe a same-phase
    /// write from another lane — at tick 0 neither mutual peer sees any
    /// sample, at tick k each sees exactly the other's tick k-1 sample —
    /// identically under sequential and parallel scheduling.
    #[test]
    fn barrier_visibility_no_same_phase_reads() -> LeibnizResult<()> {
        let clock = three_tick_clock();
        let build_lanes = || -> LeibnizResult<Vec<SpacecraftLane>> {
            Ok(vec![
                test_lane(0, "alpha", Box::new(MutualPhasePeer::new("beta")))?,
                test_lane(1, "beta", Box::new(MutualPhasePeer::new("alpha")))?,
            ])
        };

        let mut sequential = build_lanes()?;
        run_lanes_sequential(&clock, &mut sequential)?;
        let mut parallel = build_lanes()?;
        run_lanes_parallel(&clock, &mut parallel)?;

        for (sequential_lane, parallel_lane) in sequential.iter().zip(&parallel) {
            for lane in [sequential_lane, parallel_lane] {
                let observed = lane.state.actuator_command_samples("peer");
                // Tick 0 observes nothing (`[tick]` only); ticks 1 and 2
                // observe the peer's previous-tick sample exactly
                // (`[tick, observed_index, observed_time]`, asserted in-tick,
                // tolerance 0).
                assert_terminal_cessation(&observed, 3, 3, 3.0);
                assert_eq!(observed[0].sample_index, 0);
                assert_eq!(observed[0].time_s, 0.0);
                assert_eq!(probe_values(observed[0])?, &[0.0]);
                assert_eq!(observed[1].sample_index, 1);
                assert_eq!(observed[1].time_s, 1.0);
                assert_eq!(probe_values(observed[1])?, &[1.0, 0.0, 0.0]);
                assert_eq!(observed[2].sample_index, 2);
                assert_eq!(observed[2].time_s, 2.0);
                assert_eq!(probe_values(observed[2])?, &[2.0, 1.0, 1.0]);
            }

            // Sequential and parallel runs observe bit-identical behavior.
            let sequential_observed = sequential_lane.state.actuator_command_samples("peer");
            let parallel_observed = parallel_lane.state.actuator_command_samples("peer");
            assert_eq!(sequential_observed.len(), parallel_observed.len());
            for (sequential_sample, parallel_sample) in
                sequential_observed.iter().zip(&parallel_observed).take(3)
            {
                assert_eq!(sequential_sample.sample_index, parallel_sample.sample_index);
                assert_eq!(
                    sequential_sample.time_s.to_bits(),
                    parallel_sample.time_s.to_bits()
                );
                assert_eq!(
                    probe_values(sequential_sample)?,
                    probe_values(parallel_sample)?
                );
            }
        }
        Ok(())
    }

    /// K7: a component cannot read an undeclared exact port even though the
    /// matching record remains present in the lane's store and history.
    #[test]
    fn undeclared_exact_read_is_rejected_while_records_remain_in_store() -> LeibnizResult<()> {
        let outputs = run_lanes(
            &three_tick_clock(),
            vec![test_lane_with_components(
                0,
                "source",
                vec![
                    Box::new(PowerWriter::new()),
                    Box::new(UndeclaredPowerProbe::new()),
                ],
            )?],
            Some(1),
        )?;

        let source = outputs
            .iter()
            .find(|output| output.run.id().as_str() == "source")
            .expect("source lane should produce output");
        // The probe observed an explicit undeclared-read error at every tick.
        let probe_samples = source.run.state().actuator_command_samples("power-probe");
        assert_terminal_cessation(&probe_samples, 3, 3, 3.0);
        // The lane's own store kept every typed writer record (exact count).
        let power_samples = source.run.state().actuator_command_samples("power-writer");
        assert_terminal_cessation(&power_samples, 3, 3, 3.0);
        assert_eq!(power_samples[0].sample_index, 0);
        assert_eq!(power_samples[1].sample_index, 1);
        assert_eq!(power_samples[2].sample_index, 2);
        Ok(())
    }

    /// A co-resident declaration may pull a channel into the shared COW
    /// snapshot, but it never grants another component permission to read the
    /// exact port.
    #[test]
    fn undeclared_read_is_rejected_when_sibling_declares_exact_port() -> LeibnizResult<()> {
        let outputs = run_lanes(
            &three_tick_clock(),
            vec![test_lane_with_components(
                0,
                "source",
                vec![
                    Box::new(PowerWriter::new()),
                    Box::new(PowerReadDeclarer::new()),
                    Box::new(UnionScopePowerProbe::new()),
                ],
            )?],
            Some(1),
        )?;

        let source = outputs
            .iter()
            .find(|output| output.run.id().as_str() == "source")
            .expect("source lane should produce output");
        // The undeclared reader received an explicit contract error at every
        // tick and recorded one successful rejection observation per tick.
        let probe_samples = source.run.state().actuator_command_samples("union-probe");
        assert_terminal_cessation(&probe_samples, 3, 3, 3.0);
        assert_eq!(probe_samples[0].sample_index, 0);
        assert_eq!(probe_samples[1].sample_index, 1);
        assert_eq!(probe_samples[2].sample_index, 2);
        Ok(())
    }

    #[test]
    fn run_lanes_accepts_output_sample_cadence_on_output_grid() -> LeibnizResult<()> {
        let outputs = run_lanes(
            &output_sample_clock(),
            vec![test_lane_with_components(
                0,
                "source",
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
        let samples = source.run.state().actuator_command_samples("sample-only");
        assert_terminal_cessation(&samples, 2, 2, 120.0);
        assert_eq!(samples[0].sample_index, 0);
        assert_eq!(samples[0].time_s, 0.0);
        assert_eq!(samples[1].sample_index, 1);
        assert_eq!(samples[1].time_s, 60.0);
        Ok(())
    }

    #[test]
    fn run_lanes_uses_global_tick_barriers_between_parallel_lane_steps() -> LeibnizResult<()> {
        let outputs = run_lanes(
            &barrier_clock(),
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
        let samples = observer.run.state().actuator_command_samples("reader");
        assert_terminal_cessation(&samples, 1, 2, 2.0);
        assert_eq!(samples[0].sample_index, 1);
        assert_eq!(samples[0].time_s, 1.0);
        assert_eq!(probe_values(samples[0])?, &[0.0]);
        Ok(())
    }

    #[test]
    fn run_lanes_uses_phase_barrier_for_same_lane_component_reads() -> LeibnizResult<()> {
        let outputs = run_lanes(
            &barrier_clock(),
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
        let samples = source.run.state().actuator_command_samples("local-reader");
        assert_terminal_cessation(&samples, 1, 2, 2.0);
        assert_eq!(samples[0].sample_index, 1);
        assert_eq!(samples[0].time_s, 1.0);
        assert_eq!(probe_values(samples[0])?, &[0.0]);
        Ok(())
    }

    #[test]
    fn run_lanes_exposes_same_tick_writes_after_same_lane_phase_barriers() -> LeibnizResult<()> {
        let outputs = run_lanes(
            &barrier_clock(),
            vec![test_lane_with_components(
                0,
                "source",
                vec![
                    Box::new(BarrierWriter::new_at_phase(SimulationPhase::Environment)),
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
            .actuator_command_samples("local-phase-reader");
        assert_terminal_cessation(&samples, 2, 2, 2.0);
        assert_eq!(samples[0].sample_index, 0);
        assert_eq!(samples[0].time_s, 0.0);
        assert_eq!(probe_values(samples[0])?, &[0.0]);
        assert_eq!(samples[1].sample_index, 1);
        assert_eq!(samples[1].time_s, 1.0);
        assert_eq!(probe_values(samples[1])?, &[1.0]);
        Ok(())
    }

    #[test]
    fn run_lanes_exposes_same_tick_writes_after_global_phase_barriers() -> LeibnizResult<()> {
        let outputs = run_lanes(
            &barrier_clock(),
            vec![
                test_lane(
                    0,
                    "source",
                    Box::new(BarrierWriter::new_at_phase(SimulationPhase::Environment)),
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
            .actuator_command_samples("phase-reader");
        assert_terminal_cessation(&samples, 2, 2, 2.0);
        assert_eq!(samples[0].sample_index, 0);
        assert_eq!(samples[0].time_s, 0.0);
        assert_eq!(probe_values(samples[0])?, &[0.0]);
        assert_eq!(samples[1].sample_index, 1);
        assert_eq!(samples[1].time_s, 1.0);
        assert_eq!(probe_values(samples[1])?, &[1.0]);
        Ok(())
    }

    #[test]
    fn run_lanes_exposes_same_tick_trajectory_intervals_after_global_phase_barriers()
    -> LeibnizResult<()> {
        let outputs = run_lanes(
            &barrier_clock(),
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
            .actuator_command_samples("interval-reader");
        assert_terminal_cessation(&samples, 2, 2, 2.0);
        assert_eq!(samples[0].sample_index, 0);
        assert_eq!(samples[0].time_s, 0.0);
        assert_eq!(probe_values(samples[0])?, &[2.0]);
        assert_eq!(samples[1].sample_index, 1);
        assert_eq!(samples[1].time_s, 1.0);
        assert_eq!(probe_values(samples[1])?, &[2.0]);
        Ok(())
    }

    #[test]
    fn scheduler_seeds_prepared_components_exactly_once_before_the_first_tick() -> LeibnizResult<()>
    {
        let initializations = Arc::new(AtomicUsize::new(0));
        let seeds = Arc::new(AtomicUsize::new(0));
        let ticks = Arc::new(AtomicUsize::new(0));
        let lane = test_lane(
            0,
            "execution-seed-lane",
            Box::new(ExecutionSeedProbe::new(
                Arc::clone(&initializations),
                Arc::clone(&seeds),
                Arc::clone(&ticks),
            )),
        )?;

        assert_eq!(initializations.load(Ordering::SeqCst), 0);
        assert_eq!(seeds.load(Ordering::SeqCst), 0);
        run_lanes(&barrier_clock(), vec![lane], Some(1))?;
        assert_eq!(initializations.load(Ordering::SeqCst), 1);
        assert_eq!(seeds.load(Ordering::SeqCst), 1);
        assert_eq!(ticks.load(Ordering::SeqCst), 2);
        Ok(())
    }

    #[test]
    fn scheduler_ceases_terminal_commands_before_integrate_and_finalizes_once() -> LeibnizResult<()>
    {
        let build_lane =
            || -> LeibnizResult<(SpacecraftLane, Arc<AtomicUsize>, Arc<AtomicUsize>)> {
                let ticks = Arc::new(AtomicUsize::new(0));
                let finalizations = Arc::new(AtomicUsize::new(0));
                let lane = test_lane_with_components(
                    0,
                    "terminal-lane",
                    vec![
                        Box::new(TerminalCommandProbe::new(
                            Arc::clone(&ticks),
                            Arc::clone(&finalizations),
                            ComponentTickOutcome::Complete,
                        )),
                        Box::new(CommandIntegrationObserver::new()),
                    ],
                )?;
                Ok((lane, ticks, finalizations))
            };

        let (sequential_lane, sequential_ticks, sequential_finalizations) = build_lane()?;
        let mut sequential = vec![sequential_lane];
        run_lanes_sequential(&four_tick_clock(), &mut sequential)?;
        // A second scheduler finalization request must be an idempotent no-op.
        sequential[0].finalize_components(4.0)?;

        let (parallel_lane, parallel_ticks, parallel_finalizations) = build_lane()?;
        let mut parallel = vec![parallel_lane];
        run_lanes_parallel(&four_tick_clock(), &mut parallel)?;
        parallel[0].finalize_components(4.0)?;

        assert_eq!(sequential_ticks.load(Ordering::SeqCst), 2);
        assert_eq!(parallel_ticks.load(Ordering::SeqCst), 2);
        assert_eq!(sequential_finalizations.load(Ordering::SeqCst), 1);
        assert_eq!(parallel_finalizations.load(Ordering::SeqCst), 1);

        for lane in [&sequential[0], &parallel[0]] {
            let commands = lane.state.actuator_command_samples("terminal-writer");
            assert_eq!(commands.len(), 2);
            assert_eq!(commands[0].sample_index, 0);
            assert_eq!(commands[0].time_s, 0.0);
            assert_eq!(
                commands[0]
                    .state
                    .active()
                    .expect("tick-0 command must be active")
                    .rcs_throttles,
                vec![0.75]
            );
            assert_eq!(commands[1].sample_index, 1);
            assert_eq!(commands[1].time_s, 1.0);
            assert!(commands[1].state.is_ceased());

            let observed = lane.state.actuator_command_samples("command-observer");
            assert_terminal_cessation(&observed, 4, 4, 4.0);
            assert_eq!(probe_values(observed[0])?, &[0.75, 0.2, 0.75]);
            assert_eq!(probe_values(observed[1])?, &[0.0, 0.0, 0.0]);
            assert_eq!(probe_values(observed[2])?, &[0.0, 0.0, 0.0]);
            assert_eq!(probe_values(observed[3])?, &[0.0, 0.0, 0.0]);
        }

        let sequential_observed = sequential[0]
            .state
            .actuator_command_samples("command-observer");
        let parallel_observed = parallel[0]
            .state
            .actuator_command_samples("command-observer");
        for (left, right) in sequential_observed.iter().zip(parallel_observed).take(4) {
            assert_eq!(left.sample_index, right.sample_index);
            assert_eq!(left.time_s.to_bits(), right.time_s.to_bits());
            assert_eq!(probe_values(left)?, probe_values(right)?);
        }
        Ok(())
    }

    #[test]
    fn lane_terminated_stops_later_phases_and_still_finalizes_once() -> LeibnizResult<()> {
        let build_lane =
            || -> LeibnizResult<(SpacecraftLane, Arc<AtomicUsize>, Arc<AtomicUsize>)> {
                let ticks = Arc::new(AtomicUsize::new(0));
                let finalizations = Arc::new(AtomicUsize::new(0));
                let lane = test_lane_with_components(
                    0,
                    "terminated-lane",
                    vec![
                        Box::new(TerminalCommandProbe::new(
                            Arc::clone(&ticks),
                            Arc::clone(&finalizations),
                            ComponentTickOutcome::LaneTerminated,
                        )),
                        Box::new(CommandIntegrationObserver::new()),
                    ],
                )?;
                Ok((lane, ticks, finalizations))
            };

        let (sequential_lane, sequential_ticks, sequential_finalizations) = build_lane()?;
        let mut sequential = vec![sequential_lane];
        run_lanes_sequential(&four_tick_clock(), &mut sequential)?;
        sequential[0].finalize_components(4.0)?;

        let (parallel_lane, parallel_ticks, parallel_finalizations) = build_lane()?;
        let mut parallel = vec![parallel_lane];
        run_lanes_parallel(&four_tick_clock(), &mut parallel)?;
        parallel[0].finalize_components(4.0)?;

        assert_eq!(sequential_ticks.load(Ordering::SeqCst), 2);
        assert_eq!(parallel_ticks.load(Ordering::SeqCst), 2);
        assert_eq!(sequential_finalizations.load(Ordering::SeqCst), 1);
        assert_eq!(parallel_finalizations.load(Ordering::SeqCst), 1);

        for lane in [&sequential[0], &parallel[0]] {
            assert_eq!(lane.state.valid_until_s(), Some(1.0));
            let commands = lane.state.actuator_command_samples("terminal-writer");
            assert_eq!(commands.len(), 3);
            assert!(commands[1].state.is_ceased());
            assert!(commands[2].state.is_ceased());
            let integrations = lane.state.actuator_command_samples("command-observer");
            assert_terminal_cessation(&integrations, 1, 1, 1.0);
            assert_eq!(probe_values(integrations[0])?, &[0.75, 0.2, 0.75]);
            let finalizations = lane
                .state
                .history(&StateKey::actuator_command("terminal-writer"))
                .expect("terminal writer should publish its finalize marker");
            assert_eq!(finalizations.len(), 3);
            assert_eq!(finalizations[2].provenance().stage, WriteStage::Finalize);
            assert_eq!(finalizations[2].provenance().time_s, Some(1.0));
            assert!(
                finalizations[2]
                    .provenance()
                    .time_s
                    .is_some_and(|time_s| time_s <= lane.state.valid_until_s().unwrap())
            );
        }
        Ok(())
    }

    #[test]
    fn final_trajectory_advance_seals_lane_and_sibling_finalizers_at_terminal_epoch()
    -> LeibnizResult<()> {
        let terminal_time_s = 2.5;
        let mut lane = test_lane_with_components(
            0,
            "final-advance-lane",
            vec![
                Box::new(FinalizeEpochProbe::new()),
                Box::new(FinalAdvanceTrajectoryProbe::new(terminal_time_s)),
            ],
        )?;

        lane.finalize_components(4.0)?;

        assert_eq!(lane.state.valid_until_s(), Some(terminal_time_s));
        let final_command = lane
            .state
            .actuator_command_samples("finalize-epoch-probe")
            .into_iter()
            .next()
            .expect("sibling finalization should publish its terminal-epoch record");
        assert_eq!(final_command.time_s, terminal_time_s);
        let record = lane
            .state
            .history(&StateKey::actuator_command("finalize-epoch-probe"))
            .and_then(|records| records.first())
            .expect("sibling finalize record should be retained");
        assert_eq!(record.provenance().time_s, Some(terminal_time_s));
        Ok(())
    }
}
