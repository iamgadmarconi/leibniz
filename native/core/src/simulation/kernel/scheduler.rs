//! Spacecraft scheduler for unified simulation runs.

use std::sync::Arc;

use rayon::prelude::*;

use super::{
    clock::ClockPlan,
    compile::{CompiledSimulation, KernelCompiler},
    component::{SimulationPhase, SimulationTick},
    lane::{LaneOutput, SpacecraftLane},
    snapshot::SnapshotBuilder,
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
                "simulation kernel: max_threads must be at least 1 (Some(0) is invalid; use None for the global pool)",
            ));
        }

        run_observed("simulation.kernel", || {
            let CompiledSimulation { clock, lanes, .. } = KernelCompiler::compile(spec, ctx)?;
            let lane_count = lanes.len();
            let completed = run_lanes(&clock, lanes, parallelism)?;
            let mut slots = (0..lane_count).map(|_| None).collect::<Vec<_>>();
            for output in completed {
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
                time_grid_s: Arc::clone(&clock.samples_s),
                spacecraft,
            })
        })
    }
}

fn run_lanes(
    clock: &ClockPlan,
    mut lanes: Vec<SpacecraftLane>,
    max_threads: Option<usize>,
) -> LeibnizResult<Vec<LaneOutput>> {
    match max_threads {
        Some(1) => run_lanes_sequential(clock, &mut lanes)?,
        Some(n) => {
            let pool = rayon::ThreadPoolBuilder::new()
                .num_threads(n)
                .build()
                .map_err(|e| LeibnizError::Runtime(format!("failed to create thread pool: {e}")))?;
            pool.install(|| run_lanes_parallel(clock, &mut lanes))?;
        }
        None => run_lanes_parallel(clock, &mut lanes)?,
    };

    Ok(lanes.into_iter().map(SpacecraftLane::into_output).collect())
}

fn run_lanes_sequential(clock: &ClockPlan, lanes: &mut [SpacecraftLane]) -> LeibnizResult<()> {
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
                lane.run_phase(tick, *phase, &snapshot)?;
            }
        }
    }
    for lane in lanes.iter_mut() {
        lane.finalize_components()?;
    }
    Ok(())
}

fn run_lanes_parallel(clock: &ClockPlan, lanes: &mut [SpacecraftLane]) -> LeibnizResult<()> {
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
                    SimulationPhase::Environment,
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
                contract: ComponentContract::new(
                    "peer",
                    ComponentKind::Extension,
                    SimulationPhase::Guidance,
                    ComponentCadence::ControlTick {
                        dt_s: 1.0,
                        tick_count: 3,
                    },
                    Vec::new(),
                    vec![StateChannel::Diagnostics],
                )
                .with_cross_object_reads(vec![CrossObjectStateRead::new(
                    peer,
                    StateChannel::Diagnostics,
                )]),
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
        ) -> LeibnizResult<bool> {
            let tick = context.tick();
            let observed = context
                .simulation_state()
                .object_state(&self.peer)
                .and_then(|state| {
                    state.latest_component_state_sample(StateChannel::Diagnostics, "peer")
                });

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

            writes.put_component_state_sample(
                StateChannel::Diagnostics,
                self.contract.id().to_string(),
                tick.index,
                tick.time_s,
                values,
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

    /// K7: writes StateChannel::Power (declared) every tick; no contract in
    /// the run declares Power as a read anywhere.
    struct PowerWriter {
        contract: ComponentContract,
    }

    impl PowerWriter {
        fn new() -> Self {
            Self {
                contract: ComponentContract::new(
                    "power-writer",
                    ComponentKind::Extension,
                    SimulationPhase::Environment,
                    ComponentCadence::ControlTick {
                        dt_s: 1.0,
                        tick_count: 3,
                    },
                    Vec::new(),
                    vec![StateChannel::Power],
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
        ) -> LeibnizResult<bool> {
            let tick = context.tick();
            writes.put_component_state_sample(
                StateChannel::Power,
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

    /// K7: later-phase probe that declares NO Power read — the undeclared
    /// channel must be invisible in its barrier view at every tick even
    /// though the same lane's store holds every Power record.
    struct UndeclaredPowerProbe {
        contract: ComponentContract,
    }

    impl UndeclaredPowerProbe {
        fn new() -> Self {
            Self {
                contract: ComponentContract::new(
                    "power-probe",
                    ComponentKind::Extension,
                    SimulationPhase::Trace,
                    ComponentCadence::ControlTick {
                        dt_s: 1.0,
                        tick_count: 3,
                    },
                    Vec::new(),
                    vec![StateChannel::Diagnostics],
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
        ) -> LeibnizResult<bool> {
            let tick = context.tick();
            if context
                .local_state()
                .latest_component_state_sample(StateChannel::Power, "power-writer")
                .is_some()
            {
                return Err(LeibnizError::runtime(format!(
                    "undeclared Power channel must be invisible at the tick-{} barrier",
                    tick.index
                )));
            }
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

    /// K7: contract-only co-resident that DECLARES `StateChannel::Power` as a
    /// local read but never ticks (default no-op tick) — its declaration alone
    /// pulls Power into the lane's per-object union read scope.
    struct PowerReadDeclarer {
        contract: ComponentContract,
    }

    impl PowerReadDeclarer {
        fn new() -> Self {
            Self {
                contract: ComponentContract::new(
                    "power-declarer",
                    ComponentKind::Extension,
                    SimulationPhase::Guidance,
                    ComponentCadence::ControlTick {
                        dt_s: 1.0,
                        tick_count: 3,
                    },
                    vec![StateChannel::Power],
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
            &mut self,
            _state: &ObjectStateStore,
            _writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<()> {
            Ok(())
        }
    }

    /// K7: later-phase probe that declares NO Power read but EXPECTS to see
    /// the power-writer's same-tick record at the barrier — the per-object
    /// union scope makes an undeclared read succeed whenever any co-resident
    /// contract declares the channel.
    struct UnionScopePowerProbe {
        contract: ComponentContract,
    }

    impl UnionScopePowerProbe {
        fn new() -> Self {
            Self {
                contract: ComponentContract::new(
                    "union-probe",
                    ComponentKind::Extension,
                    SimulationPhase::Trace,
                    ComponentCadence::ControlTick {
                        dt_s: 1.0,
                        tick_count: 3,
                    },
                    Vec::new(),
                    vec![StateChannel::Diagnostics],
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
        ) -> LeibnizResult<bool> {
            let tick = context.tick();
            let sample = context
                .local_state()
                .latest_component_state_sample(StateChannel::Power, "power-writer")
                .ok_or_else(|| {
                    LeibnizError::runtime(format!(
                        "co-declared Power channel must be visible to the undeclared \
                         reader at the tick-{} barrier",
                        tick.index
                    ))
                })?;
            // Writer runs in the earlier Environment phase of the same tick.
            if sample.sample_index != tick.index || sample.time_s != tick.time_s {
                return Err(LeibnizError::runtime(format!(
                    "expected the writer's tick-{} Power sample, got index={} time={}",
                    tick.index, sample.sample_index, sample.time_s
                )));
            }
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
    ) -> LeibnizResult<SpacecraftLane> {
        test_lane_with_components(index, id, vec![component])
    }

    fn test_lane_with_components(
        index: usize,
        id: &str,
        components: Vec<Box<dyn SimulationComponent>>,
    ) -> LeibnizResult<SpacecraftLane> {
        Ok(SpacecraftLane {
            index,
            id: SimulatedObjectId::new(id)?,
            components,
            state: ObjectStateStore::default(),
        })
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
                let observed = lane
                    .state
                    .component_state_samples(StateChannel::Diagnostics, "peer");
                // Tick 0 observes nothing (`[tick]` only); ticks 1 and 2
                // observe the peer's previous-tick sample exactly
                // (`[tick, observed_index, observed_time]`, asserted in-tick,
                // tolerance 0).
                assert_eq!(observed.len(), 3);
                assert_eq!(observed[0].sample_index, 0);
                assert_eq!(observed[0].time_s, 0.0);
                assert_eq!(observed[0].numeric_vector_values(), Some(&[0.0][..]));
                assert_eq!(observed[1].sample_index, 1);
                assert_eq!(observed[1].time_s, 1.0);
                assert_eq!(
                    observed[1].numeric_vector_values(),
                    Some(&[1.0, 0.0, 0.0][..])
                );
                assert_eq!(observed[2].sample_index, 2);
                assert_eq!(observed[2].time_s, 2.0);
                assert_eq!(
                    observed[2].numeric_vector_values(),
                    Some(&[2.0, 1.0, 1.0][..])
                );
            }

            // Sequential and parallel runs observe bit-identical behavior.
            let sequential_observed = sequential_lane
                .state
                .component_state_samples(StateChannel::Diagnostics, "peer");
            let parallel_observed = parallel_lane
                .state
                .component_state_samples(StateChannel::Diagnostics, "peer");
            assert_eq!(sequential_observed.len(), parallel_observed.len());
            for (sequential_sample, parallel_sample) in
                sequential_observed.iter().zip(&parallel_observed)
            {
                assert_eq!(sequential_sample.sample_index, parallel_sample.sample_index);
                assert_eq!(
                    sequential_sample.time_s.to_bits(),
                    parallel_sample.time_s.to_bits()
                );
                assert_eq!(
                    sequential_sample.numeric_vector_values(),
                    parallel_sample.numeric_vector_values()
                );
            }
        }
        Ok(())
    }

    /// K7: an undeclared channel is invisible at the phase barrier while
    /// remaining fully present in the lane's own store and history.
    #[test]
    fn undeclared_channel_invisible_at_barrier_but_kept_in_store() -> LeibnizResult<()> {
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
        // The probe ran at every tick without seeing a Power record.
        let probe_samples = source
            .run
            .state()
            .component_state_samples(StateChannel::Diagnostics, "power-probe");
        assert_eq!(probe_samples.len(), 3);
        // The lane's own store kept every Power record (exact count).
        let power_samples = source
            .run
            .state()
            .component_state_samples(StateChannel::Power, "power-writer");
        assert_eq!(power_samples.len(), 3);
        assert_eq!(power_samples[0].sample_index, 0);
        assert_eq!(power_samples[1].sample_index, 1);
        assert_eq!(power_samples[2].sample_index, 2);
        Ok(())
    }

    /// K7: the leaky half of the visibility rule — barrier read scopes are a
    /// PER-OBJECT UNION, never per reader. While a co-resident contract
    /// (`power-declarer`) declares `StateChannel::Power`, a component that
    /// does NOT declare it still sees the records at the barrier; the moment
    /// the declarer is removed the identical undeclared read silently returns
    /// nothing (the zero-declarer half is pinned by
    /// `undeclared_channel_invisible_at_barrier_but_kept_in_store`). This test
    /// pins the documented union semantics: if per-reader enforcement is ever
    /// introduced, it fails and the frozen doc rule must be revisited.
    #[test]
    fn undeclared_read_visible_while_co_resident_contract_declares_channel() -> LeibnizResult<()> {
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
        // The undeclared reader saw the co-declared Power record at every tick
        // (its tick errors otherwise) and recorded one observation per tick.
        let probe_samples = source
            .run
            .state()
            .component_state_samples(StateChannel::Diagnostics, "union-probe");
        assert_eq!(probe_samples.len(), 3);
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
