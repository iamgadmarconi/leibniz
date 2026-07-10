//! K7 read-scoped copy-on-write barrier snapshots.
//!
//! At every (tick x phase) barrier the scheduler publishes a
//! [`SimulationStateSnapshot`] to all lanes. Pre-K7 that snapshot deep-cloned
//! every lane's full latest map; this module scopes each lane's snapshot to
//! the channels actually read (derived from component contracts) and caches
//! unchanged per-lane snapshots across barriers via `Arc` sharing keyed on
//! [`ObjectStateStore::store_version`](super::state::ObjectStateStore::store_version).
//!
//! Channel unions remain only a copy-on-write snapshot optimization. Runtime
//! visibility is enforced per component by exact contract-scoped readers;
//! sibling declarations cannot authorize a read. Every read names producer,
//! quantity, payload type, and timing, including authoritative object state.
//!
//! Cache soundness: per-object snapshots are immutable once built, and
//! [`ObjectStateStore::store_version`](super::state::ObjectStateStore::store_version)
//! is bumped on every committed write, so an unchanged version proves the
//! cached snapshot is bit-identical to a fresh one — reusing it cannot leak a
//! same-phase write.

use std::{collections::BTreeMap, sync::Arc};

use super::{
    lane::SpacecraftLane,
    state::{ChannelReadScope, ObjectStateSnapshot, SimulationStateSnapshot},
};
use crate::runtime::errors::{LeibnizError, LeibnizResult};

/// K7: derive the per-lane channel read scope a barrier snapshot must cover.
///
/// Rules (fixed by the K7 plan):
/// - every lane id gets an entry;
/// - each exact local read dependency contributes its channel to that lane's
///   copy-on-write scope;
/// - each `contract.cross_object_reads()` entry adds its channel to the scope
///   of the TARGET object id; unknown targets are silently skipped (the
///   compiler already rejects reads against missing objects).
///
/// The scope is the union across ALL phases — coarser than a per-phase scope
/// but correct, and cheap because a snapshot is per-channel `Arc` clones.
pub(in crate::simulation::kernel) fn derive_snapshot_scopes(
    lanes: &[SpacecraftLane<'_>],
) -> BTreeMap<String, ChannelReadScope> {
    let mut scopes = lanes
        .iter()
        .map(|lane| {
            let mut scope = ChannelReadScope::new();
            for contract in lane.component_contracts() {
                for dependency in contract.read_dependencies() {
                    scope.insert(dependency.channel());
                }
            }
            (lane.id.as_str().to_string(), scope)
        })
        .collect::<BTreeMap<_, _>>();
    for lane in lanes {
        for contract in lane.component_contracts() {
            for read in contract.cross_object_reads() {
                if let Some(scope) = scopes.get_mut(read.object_id()) {
                    scope.insert(read.channel());
                }
            }
        }
    }
    scopes
}

/// K7: cached, read-scoped barrier snapshot builder.
///
/// Owned by the scheduler for the duration of one run; rebuilds only the
/// per-lane snapshots whose store version changed since the previous barrier.
pub(in crate::simulation::kernel) struct SnapshotBuilder {
    /// Per-lane channel read scopes derived once at construction.
    scopes: BTreeMap<String, ChannelReadScope>,
    /// Per-lane (store version, shared snapshot) cache, indexed by lane index.
    cache: Vec<Option<(u64, Arc<ObjectStateSnapshot>)>>,
}

impl SnapshotBuilder {
    /// Derive read scopes and size the per-lane cache (all entries empty).
    pub(in crate::simulation::kernel) fn new(lanes: &[SpacecraftLane<'_>]) -> Self {
        Self {
            scopes: derive_snapshot_scopes(lanes),
            cache: (0..lanes.len()).map(|_| None).collect(),
        }
    }

    /// K7: assemble the barrier snapshot for the current phase.
    ///
    /// Per lane: reuse the cached `Arc` when the lane's
    /// `ObjectStateStore::store_version` is unchanged (sound because snapshots
    /// are immutable and an unchanged version means no write happened),
    /// otherwise build a fresh scoped snapshot and update the cache. Every
    /// lane appears in every snapshot (`SpacecraftLane::run_phase` errors on a
    /// missing local object — preserved).
    pub(in crate::simulation::kernel) fn barrier_snapshot(
        &mut self,
        lanes: &[SpacecraftLane<'_>],
    ) -> LeibnizResult<SimulationStateSnapshot> {
        let mut objects = Vec::with_capacity(lanes.len());
        for (index, lane) in lanes.iter().enumerate() {
            let version = lane.state.store_version();
            let shared = match self.cache.get(index) {
                Some(Some((cached_version, snapshot))) if *cached_version == version => {
                    Arc::clone(snapshot)
                }
                _ => {
                    let scope = self.scopes.get(lane.id.as_str()).ok_or_else(|| {
                        LeibnizError::runtime(format!(
                            "simulation kernel: no barrier read scope derived for object '{}'",
                            lane.id.as_str()
                        ))
                    })?;
                    let snapshot = Arc::new(lane.state.snapshot_scoped(scope));
                    self.cache[index] = Some((version, Arc::clone(&snapshot)));
                    snapshot
                }
            };
            objects.push((lane.id.as_str().to_string(), shared));
        }
        Ok(SimulationStateSnapshot::from_shared_objects(objects))
    }
}

#[cfg(test)]
mod tests {
    use super::{
        super::{
            component::{
                ComponentCadence, ComponentContract, ComponentKind, ComponentStateReader,
                CrossObjectStateRead, SimulationComponent, SimulationPhase, SimulationTick,
                StateChannel, StateReadDependency,
            },
            state::{ObjectStateStore, StatePort},
            unit_of_work::StateUnitOfWork,
        },
        *,
    };
    use crate::{
        dynamics::attitude::ActuatorCommands,
        mission::spacecraft::{FrameSpec, SpacecraftState, TimeTag},
        simulation::SimulatedObjectId,
    };

    /// Contract-only component: never ticks in these tests.
    struct ContractOnly {
        contract: ComponentContract,
    }

    impl ContractOnly {
        fn boxed(contract: ComponentContract) -> Box<dyn SimulationComponent> {
            Box::new(Self { contract })
        }
    }

    impl SimulationComponent for ContractOnly {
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

    fn contract(id: &str, reads: Vec<StatePort>, writes: Vec<StatePort>) -> ComponentContract {
        let reads = reads.into_iter().map(StateReadDependency::new).collect();
        ComponentContract::new(
            id,
            ComponentKind::CommsTerminal,
            SimulationPhase::Guidance,
            ComponentCadence::ControlTick {
                dt_s: 1.0,
                tick_count: 2,
            },
            reads,
            writes,
        )
    }

    fn test_lane(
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

    #[test]
    fn scope_derivation_unions_local_and_cross_object() -> LeibnizResult<()> {
        let lanes = vec![
            test_lane(
                0,
                "a",
                vec![ContractOnly::boxed(contract(
                    "a-fsw",
                    vec![
                        StatePort::object_state("trajectory"),
                        StatePort::trajectory_interval("trajectory"),
                    ],
                    vec![StatePort::accel_diagnostics("a-fsw")],
                ))],
            )?,
            test_lane(
                1,
                "b",
                vec![ContractOnly::boxed(
                    contract(
                        "b-fsw",
                        Vec::new(),
                        vec![StatePort::accel_diagnostics("b-fsw")],
                    )
                    .with_cross_object_reads(vec![
                        CrossObjectStateRead::new("a", StatePort::accel_diagnostics("source")),
                        // Unknown target: silently skipped (compiler rejects
                        // missing objects; scope derivation must not invent
                        // entries for them).
                        CrossObjectStateRead::new(
                            "ghost",
                            StatePort::torque_diagnostics("ghost-writer"),
                        ),
                    ]),
                )],
            )?,
        ];

        let scopes = derive_snapshot_scopes(&lanes);
        assert_eq!(scopes.len(), 2);
        assert!(!scopes.contains_key("ghost"));
        assert_eq!(
            scopes["a"].channels().collect::<Vec<_>>(),
            vec![
                StateChannel::ObjectState,
                StateChannel::Trajectory,
                StateChannel::Diagnostics,
            ]
        );
        assert_eq!(
            scopes["b"].channels().collect::<Vec<_>>(),
            Vec::<StateChannel>::new()
        );
        assert!(!scopes["a"].contains(StateChannel::Power));
        assert!(!scopes["b"].contains(StateChannel::Power));
        Ok(())
    }

    #[test]
    fn cache_reuses_snapshots_between_write_free_barriers() -> LeibnizResult<()> {
        let mut lanes = vec![
            test_lane(
                0,
                "a",
                vec![ContractOnly::boxed(contract(
                    "a-fsw",
                    vec![StatePort::actuator_command("a-fsw")],
                    vec![StatePort::actuator_command("a-fsw")],
                ))],
            )?,
            test_lane(
                1,
                "b",
                vec![ContractOnly::boxed(contract(
                    "b-fsw",
                    vec![StatePort::actuator_command("b-fsw")],
                    vec![StatePort::actuator_command("b-fsw")],
                ))],
            )?,
        ];

        let mut builder = SnapshotBuilder::new(&lanes);
        let first = builder.barrier_snapshot(&lanes)?;
        let second = builder.barrier_snapshot(&lanes)?;
        // No intervening writes: every per-object snapshot allocation is
        // reused verbatim (Arc identity, observed through the shared ref).
        for id in ["a", "b"] {
            let first_object = first.object_state(id).expect("object present");
            let second_object = second.object_state(id).expect("object present");
            assert!(
                std::ptr::eq(first_object, second_object),
                "write-free barrier must reuse the cached snapshot for '{id}'"
            );
        }

        // Commit one write to lane "a" only.
        let mut writes = StateUnitOfWork::new();
        writes.put_actuator_command_sample("a-fsw", 0, 0.0, ActuatorCommands::default());
        let writer_contract = lanes[0].components[0].contract().clone();
        writes.commit_tick(
            &mut lanes[0].state,
            &writer_contract,
            SimulationTick {
                index: 0,
                time_s: 0.0,
            },
        )?;

        let third = builder.barrier_snapshot(&lanes)?;
        assert!(
            !std::ptr::eq(
                second.object_state("a").expect("object present"),
                third.object_state("a").expect("object present"),
            ),
            "a written lane must get a rebuilt snapshot"
        );
        assert!(
            std::ptr::eq(
                second.object_state("b").expect("object present"),
                third.object_state("b").expect("object present"),
            ),
            "an unwritten lane must keep its cached snapshot"
        );
        Ok(())
    }

    #[test]
    fn every_lane_present_even_with_empty_reads() -> LeibnizResult<()> {
        let mut lanes = vec![test_lane(
            0,
            "solo",
            vec![ContractOnly::boxed(contract(
                "noop",
                Vec::new(),
                vec![StatePort::accel_diagnostics("noop")],
            ))],
        )?];

        let state = SpacecraftState::translational(
            TimeTag::EphemerisTime(0.0),
            FrameSpec::physical("J2000"),
            [6678.0, 0.0, 0.0],
            [0.0, 7.72585, 0.0],
        )?;
        let mut writes = StateUnitOfWork::new();
        writes.put_object_state_sample(0, 0.0, state);
        let dynamics_contract = ComponentContract::new(
            "trajectory",
            ComponentKind::Trajectory,
            SimulationPhase::Integrate,
            ComponentCadence::ControlTick {
                dt_s: 1.0,
                tick_count: 2,
            },
            Vec::new(),
            vec![StatePort::object_state("trajectory")],
        );
        writes.commit_kernel_seed(&mut lanes[0].state, &dynamics_contract, 0.0)?;

        let mut builder = SnapshotBuilder::new(&lanes);
        let snapshot = builder.barrier_snapshot(&lanes)?;
        let object = snapshot
            .object_state("solo")
            .expect("every lane must appear in every barrier snapshot");
        assert!(
            object.latest_object_state_sample().is_none(),
            "an object with no declared reads remains present but exposes no state channels"
        );
        Ok(())
    }
}
