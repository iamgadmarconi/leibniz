//! K7 read-scoped copy-on-write barrier snapshots.
//!
//! At every (tick x phase) barrier the scheduler publishes a
//! [`SimulationStateSnapshot`] to all lanes. Pre-K7 that snapshot deep-cloned
//! every lane's full latest map; this module scopes each lane's snapshot to
//! the channels actually read (derived from component contracts) and caches
//! unchanged per-lane snapshots across barriers via `Arc` sharing keyed on
//! [`ObjectStateStore::store_version`](super::state::ObjectStateStore::store_version).
//!
//! K7 (FROZEN): contract read declarations are LOAD-BEARING at runtime. A
//! channel no contract declares (locally via `ComponentContract::reads` /
//! same-tick reads, or cross-object via `cross_object_reads`) is invisible at
//! the phase barrier — snapshot readers get `None` — while remaining fully
//! present in the lane's own [`ObjectStateStore`](super::state::ObjectStateStore),
//! its history, and the final `SpacecraftRun`. Visibility is enforced per
//! OBJECT, never per reader: each object gets ONE scope — the union of every
//! co-resident component's declared reads plus every cross-object read
//! targeting it — shared by all readers at all phases. Consequently an
//! UNDECLARED read still succeeds while any other contract declares that
//! channel for the object, and silently returns `None` (indistinguishable
//! from data not yet written) once the lane is reconfigured without the
//! declarer. Components MUST declare every channel they read even when a
//! co-resident already declares it (both halves pinned in scheduler.rs:
//! `undeclared_channel_invisible_at_barrier_but_kept_in_store` and
//! `undeclared_read_visible_while_co_resident_contract_declares_channel`).
//! The only implicit read is
//! `StateChannel::ObjectState`: every lane's scope always contains it because
//! the lane dynamics component reads its own latest object-state sample
//! without declaring it, and the compile-time dependency gates already treat
//! `ObjectState` as universally readable (seeded-read exemptions in
//! `compile.rs`).
//!
//! Cache soundness: per-object snapshots are immutable once built, and
//! [`ObjectStateStore::store_version`](super::state::ObjectStateStore::store_version)
//! is bumped on every committed write, so an unchanged version proves the
//! cached snapshot is bit-identical to a fresh one — reusing it cannot leak a
//! same-phase write.

use std::{collections::BTreeMap, sync::Arc};

use super::{
    component::StateChannel,
    lane::SpacecraftLane,
    state::{ChannelReadScope, ObjectStateSnapshot, SimulationStateSnapshot},
};
use crate::runtime::errors::{LeibnizError, LeibnizResult};

/// K7: derive the per-lane channel read scope a barrier snapshot must cover.
///
/// Rules (fixed by the K7 plan):
/// - every lane id gets an entry, and every scope always contains
///   [`StateChannel::ObjectState`] (undeclared dynamics self-read, see the
///   module header);
/// - each channel in a lane component's `contract.reads()` joins that lane's
///   own scope (`with_same_tick_reads` already folds same-tick channels into
///   `reads()`);
/// - each `contract.cross_object_reads()` entry adds its channel to the scope
///   of the TARGET object id; unknown targets are silently skipped (the
///   compiler already rejects reads against missing objects).
///
/// The scope is the union across ALL phases — coarser than a per-phase scope
/// but correct, and cheap because a snapshot is per-channel `Arc` clones.
pub(in crate::simulation::kernel) fn derive_snapshot_scopes(
    lanes: &[SpacecraftLane],
) -> BTreeMap<String, ChannelReadScope> {
    let mut scopes = lanes
        .iter()
        .map(|lane| {
            let mut scope = ChannelReadScope::new();
            scope.insert(StateChannel::ObjectState);
            for contract in lane.component_contracts() {
                for &channel in contract.reads() {
                    scope.insert(channel);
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
    pub(in crate::simulation::kernel) fn new(lanes: &[SpacecraftLane]) -> Self {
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
        lanes: &[SpacecraftLane],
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
                            "simulation engine: no barrier read scope derived for object '{}'",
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
                ComponentCadence, ComponentContract, ComponentKind, CrossObjectStateRead,
                SimulationComponent, SimulationPhase,
            },
            state::ObjectStateStore,
            unit_of_work::StateUnitOfWork,
        },
        *,
    };
    use crate::{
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
            &mut self,
            _state: &ObjectStateStore,
            _writes: &mut StateUnitOfWork,
        ) -> LeibnizResult<()> {
            Ok(())
        }
    }

    fn contract(
        id: &str,
        reads: Vec<StateChannel>,
        writes: Vec<StateChannel>,
    ) -> ComponentContract {
        ComponentContract::new(
            id,
            ComponentKind::Extension,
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
    ) -> LeibnizResult<SpacecraftLane> {
        Ok(SpacecraftLane {
            index,
            id: SimulatedObjectId::new(id)?,
            components,
            state: ObjectStateStore::default(),
        })
    }

    #[test]
    fn scope_derivation_unions_local_and_cross_object() -> LeibnizResult<()> {
        let lanes = vec![
            test_lane(
                0,
                "a",
                vec![ContractOnly::boxed(contract(
                    "a-fsw",
                    vec![StateChannel::ObjectState, StateChannel::Trajectory],
                    vec![StateChannel::Diagnostics],
                ))],
            )?,
            test_lane(
                1,
                "b",
                vec![ContractOnly::boxed(
                    contract("b-fsw", Vec::new(), vec![StateChannel::Diagnostics])
                        .with_cross_object_reads(vec![
                            CrossObjectStateRead::new("a", StateChannel::Diagnostics),
                            // Unknown target: silently skipped (compiler rejects
                            // missing objects; scope derivation must not invent
                            // entries for them).
                            CrossObjectStateRead::new("ghost", StateChannel::Power),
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
            vec![StateChannel::ObjectState]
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
                    vec![StateChannel::Diagnostics],
                    vec![StateChannel::Diagnostics],
                ))],
            )?,
            test_lane(
                1,
                "b",
                vec![ContractOnly::boxed(contract(
                    "b-fsw",
                    vec![StateChannel::Diagnostics],
                    vec![StateChannel::Diagnostics],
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
        writes.put_component_state_sample(
            StateChannel::Diagnostics,
            "a-fsw".to_string(),
            0,
            0.0,
            vec![1.0],
        );
        writes.commit(&mut lanes[0].state)?;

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
                vec![StateChannel::Diagnostics],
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
        writes.commit(&mut lanes[0].state)?;

        let mut builder = SnapshotBuilder::new(&lanes);
        let snapshot = builder.barrier_snapshot(&lanes)?;
        let object = snapshot
            .object_state("solo")
            .expect("every lane must appear in every barrier snapshot");
        let sample = object
            .latest_object_state_sample()
            .expect("ObjectState is always in scope, even with no declared reads");
        assert_eq!(sample.sample_index, 0);
        assert_eq!(sample.time_s, 0.0);
        Ok(())
    }
}
