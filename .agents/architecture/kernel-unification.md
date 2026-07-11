# Unified Simulation Kernel — Frozen Conventions

Status: adopted 2026-07-06. These conventions are frozen for the K0–K8 kernel-unification
refactor (branch `kernel-unification-leibniz`). Do not re-litigate items marked DECIDED.

The goal is a single unified simulation kernel: one authoritative object-state evolution per lane,
domain components (ADCS, RPO) demoted to strategies over shared state channels, and all legacy
fallback-authority machinery deleted by the end of the sequence.

K5 COMPLETE: the authority-machinery deletion has landed. The single remaining truth story is the
lane dynamics component (kind `Trajectory`) writing `ObjectState`/`Trajectory` in the `Integrate`
phase; everyone else reads. FSW requests carry no truth seeds (the ADCS `q0_bi` /
`omega0_b_rad_s` / `wheel_momenta0_nms` and the RPO chaser `q0_bi` / `omega0_b_rad_s` /
`wheel_momenta0_nms` / `mass0_kg` fields were deleted) and no truth-segment integrator (the
embedded component DTO `run` blocks are `tick_count` + `seed` only, with a stale `run.integrator`
key rejected loudly by `deny_unknown_fields`; the assess operation's truth-integrator knob moved
to `/spec/simulate/integrator` with the frozen DOP853 default). The RPO chaser's
`r0_lvlh_km`/`v0_lvlh_km_s` survive purely as the FSW's a-priori activation anchor, never truth.

K6 COMPLETE: result envelopes are de-duplicated — no component payload carries authoritative
absolute state. `AocsComponentRunResponse.final_attitude_flat` is the attitude-only terminal
convenience block (DECIDED; the trailing `[q(4), omega, h_wheels, delta_gimbals]` slice of the
terminal object state — the former `final_state_flat` translational r/v (and mass) prefix is
deleted). The Python/bindings accessor is renamed with the layout: `AdcsResult.final_attitude`
(bindings getter `final_attitude`, `to_dict` key `"final_attitude"`) replaces
`AdcsResult.final_state` with NO back-compat alias, so stale `final_state[:3]`-as-position
readers fail with `AttributeError` instead of silently reading quaternion components.
`RpoComponentRunResponse.final_chaser_state_flat` is deleted. The per-tick
authoritative-truth echoes the ADCS/RPO components staged on `StateChannel::Attitude` /
`StateChannel::RelativeMotion` are deleted — those channels carry FSW-derived telemetry only. The
`RpoTelemetry` LVLH (and target/chaser inertial) series are KEPT as derived nav telemetry
(DECIDED), reconstructed from truth for analysis. The Python trace surface is
`SpacecraftSimulationResult.object_state_samples` (per-sample times + the `(N, dim)`
`object_state_array` / `object_state_times_s` NumPy views + the `object_state_layout` descriptor
naming block offsets) plus the typed `state_records`. Enforced by
`native/core/tests/unified_engine_refactor.rs` (trace-only contract pins) and the Python
`test_visualization_contract.py`.

K7 COMPLETE: barrier snapshots are now read-scoped copy-on-write. The `ObjectStateStore` keeps
per-channel `Arc`-shared latest maps with per-channel version counters plus a store-wide version
(`kernel/state.rs`); committed writes bump the versions and clone-on-write only the touched
channel's map. A per-run `SnapshotBuilder` (`kernel/snapshot.rs`) derives each object's read scope
once per run — `StateChannel::ObjectState` (the dynamics component's undeclared self-read) plus
every channel in the lane's own contract-declared local reads (`reads()`, which folds same-tick
reads) plus every cross-object read TARGETING that object — and at each (tick x phase) barrier
reuses the previous per-lane snapshot `Arc` whenever the lane's store version is unchanged
(store-version-keyed reuse between write-free barriers; sound because snapshots are immutable and
an unchanged version proves no write landed). Phase-barrier semantics are UNCHANGED: a reader
never observes a same-phase write — proven by `barrier_visibility_no_same_phase_reads`
(`kernel/scheduler.rs` unit tests) identically under sequential and parallel scheduling. NEW
LOAD-BEARING RULE for future components — visibility is enforced per OBJECT, never per reader:
each target object gets ONE barrier read scope, the union of `StateChannel::ObjectState` (the
dynamics self-read), every channel in any co-resident component's declared local reads (`reads`,
which folds same-tick reads), and every `cross_object_reads` entry targeting that object; all
readers at all phases share it. A channel NO contract declares for that object is INVISIBLE at
the phase barrier — snapshot readers get nothing — while remaining fully present in the lane's
own `ObjectStateStore`, its history, and the final trace (pinned by
`undeclared_channel_invisible_at_barrier_but_kept_in_store`). CAUTION (the leaky half, pinned by
`undeclared_read_visible_while_co_resident_contract_declares_channel`): because the scope is a
per-object union, an UNDECLARED read still succeeds while any other contract declares that
channel for the object, and silently flips to returning nothing — indistinguishable from data not
yet written, with no error or log anywhere — the moment the lane is reconfigured without the
declarer. There is no per-reader runtime enforcement or rejection path (`compile.rs` validates
declared reads only), so components MUST declare every channel they read even when a co-resident
component already declares it. Performance, stated precisely: determinism/bit-identity is what
CI enforces (`sequential_and_parallel_bit_identical_at_scale` and
`replay_is_bit_identical_at_scale` run on every default-mode test pass); the K7 performance
result is PARITY WITHIN 10% — machine-local and opt-in, not a speedup. The parity gate runs only
under `LEIBNIZ_BENCH_STRICT=1`, against hardcoded baselines valid on one benchmark machine, and
the measured matched-lineage delta is ~+1.7% SLOWER POST-K7 (integrator-dominated workload).
Benchmarked by
`native/core/tests/kernel_snapshot_perf_k7.rs` (frozen 10-lane constellation: 8 command-free
two-body ring lanes + 2 live-input closed-loop ADCS lanes, 900 ticks at dt 2 s, dev profile;
matched lineage comparison 2026-07-08 — this exact harness run against the PRE-K7 kernel at
commit `4a7e30c1` via a `git archive` export with identical Cargo.lock/toolchain, alternating
processes on the 6P+12E benchmark machine). GATED modes, BOTH asserted only by the env-opt-in
`LEIBNIZ_BENCH_STRICT=1` parity check (1.10x headroom): sequential (`Some(1)`) median
381.7/383.4 ms PRE-K7 vs 387.7/389.7 ms POST-K7 (parity, ~+1.6%); PINNED parallel (`Some(4)` —
the only lineage-comparable parallel configuration on this asymmetric machine) 197.4/198.1 ms
PRE-K7 vs 201.0/203.8 ms POST-K7 (parity, ~+1.8%; ~1.9x over sequential in BOTH lineages). The
strict run PASSED 2026-07-08 (389.3 ms vs the 419.9 ms bound; 201.3 ms vs the 217.1 ms bound).
No absolute win materializes: the workload is integrator-dominated, so the COW saving is bounded
by the small per-barrier latest maps. DEFAULT-POOL (`None`, 18 threads) is reported but never
gated: inside the multi-mode benchmark process its medians look regressed (253.3–280.0 ms PRE vs
358.8–369.4 ms POST across 5 processes each, 2026-07-08), but ISOLATED matched probes
(`isolated_default_pool_probe`, fresh process, 100 consecutive `None` runs under
`/usr/bin/time -l`) measured 35.66 s PRE vs 35.63 s POST wall at the default width (356 ms/run,
instruction counts equal to 0.4%) and 25.4 s vs 25.7 s (+1.3%) at `RAYON_NUM_THREADS=10` — no K7
parallel-path regression exists at any matched isolated configuration; the in-benchmark spread
is a scheduler placement/mode-ordering artifact at pool widths far above the 10-lane job count.

K8 (validation, deletion sweep, docs — completed 2026-07-08): the 15 kernel diagnostics renamed
at K0 (in `kernel/compile.rs`, `lane.rs`, `scheduler.rs`, `snapshot.rs`) carry the
`simulation kernel:` message prefix, and no `simulation engine:` text survives anywhere
(grep-gated). The prefix is deliberately NOT uniform across kernel diagnostics — clock gates
start with `simulation clock` (`kernel/clock.rs`), most compile-time rejections start with
`simulation spacecraft ...` or `simulation component ...` (`kernel/compile.rs`), and runtime
write-contract violations start with `component ...` (`kernel/unit_of_work.rs`) — so an audit
must not grep for a single prefix to enumerate kernel rejection paths. The grep gates extend the
K5 list with `truth_coupled`, the deleted TruthDto mass-carry flag, and the retired `final_state`
translational prefix. M12 baselines were re-derived per §8; the FOV artifact's `1.9e-12` s
re-freeze delta is same-source toolchain drift, not a kernel effect (that scenario executes no
kernel/lane code — attribution in `validation/baselines/leibniz_fov/README.md` and the
VALIDATION_MATRIX K8 note). The K8 comms-golden gate found the python C10 golden already red at
the merge base: the pre-K0 unified-simulation-API refactor dropped the trajectory derivative
columns in the run-surface output-grid resample, silently degrading comms re-sampling from cubic
Hermite to linear; fixed at K8 by `Trajectory::sample_at_carrying_derivatives` (state rows
bit-identical), and the committed golden passes UNREGENERATED — full disclosure in
`validation/VALIDATION_MATRIX.md` ("K8 comms-golden gate"). The architecture pages (adcs.md,
rpo.md, propagation.md, trajectory.md, attitude.md) were swept back in line with the post-K7
code.

## 1. Single writer of truth
Every lane has exactly one DynamicsComponent (kind `Trajectory`), synthesized by the compiler when
not explicit. It is the ONLY writer of `StateChannel::ObjectState` and `StateChannel::Trajectory`.
Zero or ambiguous truth writers is a compile error. `InternalFallback` ceased to exist at K5
(deleted along with `ComponentObjectStateRole`, `ComponentTruthSource`, and the
`ObjectStateDrivenRuntime` drivers — grep-gated, nothing survives in `native/` or `python/`).

## 2. Tick semantics
Tick k covers `[t_k, t_{k+1}]`. FSW phases at tick k read the authoritative state at `t_k`
committed by tick k-1's integration (tick 0 reads the kernel-seeded initial state). Commands staged
during tick k are ZOH over `[t_k, t_{k+1}]`. The `Integrate` phase is ALWAYS LAST; it advances
truth exactly once and publishes `ObjectStateSample(t_{k+1})` plus a dense
`TrajectoryInterval([t_k, t_{k+1}])`. The `Trajectory` and `AttitudeTruth` phases are deleted.

### 2a. Interval visibility per dynamics run mode (the lookahead fork)
The dense-interval COMMIT schedule differs by run mode, so the interval a latest-available reader
sees at tick k is mode-dependent:

- LIVE-INPUT lanes (the dynamics consumes same-tick actuator/translational commands — every lane
  hosting an ADCS or RPO component): tick k's Integrate phase commits `[t_k, t_{k+1}]`. A reader in
  a pre-Integrate phase of tick k therefore sees `[t_{k-1}, t_k]`; at tick 0 NO interval exists yet
  (nothing is seeded).
- COMMAND-FREE lanes (dynamics-only, no live command bindings): the compile-time seed hook stages
  the `[t_0, t_1]` interval plus a buffered `t_1` sample, and tick k's Integrate commits the
  LOOKAHEAD interval `[t_{k+1}, t_{k+2}]`. A reader at any phase of tick k therefore sees
  `[t_k, t_{k+1}]` — the interval covering the current tick — at every tick including tick 0.

Consequences (enforced in code):
- Same-lane FSW sensing (ADCS gyro sub-grid) runs on live-input lanes and MUST use the
  `[t_{k-1}, t_k]` bracket for tick k > 0; tick 0 senses the kernel-seeded initial object state
  only. The runtime staleness gate pins `interval.end_time_s == t_k`.
- Cross-object trajectory consumers that need coverage of `t_k` at every tick (the RPO target
  ephemeris read) may only target tick-0-seeded (command-free) producer lanes, or must run in a
  phase at/after `Integrate`. The compiler rejects a latest-available Trajectory read against an
  unseeded producer whose Integrate phase runs after the reader
  (`ComponentContract::seeds_tick_zero_trajectory`).
- The LOCAL dependency gate (`validate_local_component_dependencies`) is read-mode-aware and
  excludes the reader's own writes when locating producers: a same-tick read requires a strictly
  earlier-phase producer OTHER than the reader (a component can never satisfy its own gate by
  declaring a write to the channel it reads — the former RPO Events self-write pass-through is
  closed), while a latest-available read is satisfied by any producer regardless of phase (it is
  defined to observe the previous tick's committed value); only a channel nobody produces is
  rejected.
- Grid times are ALWAYS the anchored expression `t_start + n * dt` (never accumulated `t + dt`):
  the command-free pending-sample handshake and the live-input tick handoff rely on bit-identical
  boundary times.
- Provenance skew: on a command-free lane the interval `[t_{k+1}, t_{k+2}]` carries the committing
  tick's provenance `tick_index = k`, and the compile-time-seeded `[t_0, t_1]` interval carries
  `tick_index = None`. Consumers must key off interval times, not tick provenance.

## 3. Sub-tick sensing
Sensors sample the latest-available dense interval on a declared interior sub-cadence — the
existing `interior_multiplicity` gyro sub-grid becomes a contract declaration folded into the
dynamics interval `t_eval` (sibling declarations fold via LCM). The bracket per lane mode follows
§2a: live-input FSW at tick k senses the interior of `[t_{k-1}, t_k]`; a command-free lane's
readers see `[t_k, t_{k+1}]`. (Delivered K1–K3, trimmed post-K8: `ComponentContract::with_sub_cadence`
declarations and the overflow-checked LCM fold in `kernel/compile.rs`
(`fold_sub_cadence_multiplicities`), plus the interval enrichment in
`simulation/trajectory.rs::enrich_interval`. The write-only `ClockPlan` sub-cadence registry
(`declare_sub_cadence` / `declared_sub_cadence`) was deleted — no execution path ever read it;
the fold consumes the contract declarations directly.)

## 4. Commands are the only upward channel
ADCS writes `ActuatorCommandSample`; RPO writes `TranslationalCommandSample` (+ resolved inertial
delta-v) and `ActuatorCommandSample`. Dynamics declares same-tick reads on `Actuation`. The compiler
enforces per-lane writer uniqueness per (channel, quantity). (Delivered K1–K4; enforcement
precision as built: the compile-time gates are per-lane exclusive contract writers of
`ObjectState`/`Trajectory` (`enforce_exclusive_channel_writers`), a unique command source per
actuator/translational role (`ChannelRegistry::trajectory_command_bindings`), and a
blueprint-vs-contract consistency gate — a blueprint declaring command outputs must write
`Actuation` in its built contract and vice versa
(`ChannelRegistry::enforce_command_output_consistency`); every commit is additionally
runtime-gated against the writer's declared channels AND against component-scoped key ownership —
a component may only commit component-scoped keys (actuator/translational commands, event arming,
or a closed component output) embedding its OWN id
(`StateUnitOfWork::commit_from_component`) — quantity-level uniqueness on the telemetry-style
channel-level quantities (Events/Maneuver/Diagnostics) is deliberately not policed.)

## 5. Truth models are lane properties, not component properties
Coupled two-body base, analytic Kepler reference orbit (attitude-only mode), truth magnetic field
(dipole/IGRF, needed for MTQ torque realization), rigid-body layout, and torque sources all live in
a lane dynamics spec. `AdcsComponentSpec`/`RpoComponentSpec` carry FSW, sensors, and guidance only.
(Delivered K3–K5: `LaneDynamicsSpec` in `simulation/lane_dynamics.rs`, attached via
`SimulatedSpacecraft::with_dynamics`; the FSW component DTOs are `{environment, fsw, run}` /
target+chaser FSW blocks only.)

### 5a. Environment demand is lane-derived; resolution is run-scoped

Each validated trajectory request derives one `EnvironmentDemand`. It records
whether translational truth uses the scenario force world or a detached
explicit/reference model and declares exact metadata, vector, and rotation
provider requirements for maneuvers, torques, and magnetic-field actuators.
The compiler retains these symbolic demands and unions them in
`SimulationEnvironmentPlan`; it does not resolve providers or initialize
stateful runtimes. Static provider-work validation consumes this same union and
charges the one run-scoped resolution once, including torque and actuator
facets; it never reconstructs a maneuver-only approximation per lane.

After `Simulation::run` begins, the scheduler resolves one immutable run world
before any component initialization. A run containing a scenario-force lane
resolves the full scenario once with the unioned provider requirements. A run
of detached lanes resolves a force-model-free `ProviderWorldSpec` only when
some lane needs provider facts. Provider-only state is exposed through
`ProviderWorldQuery` (body and provider facets only); full `EnvironmentQuery`
objects upcast to that contract without another resolution or state copy. All
lane dynamics runtimes initialize first,
then FSW runtimes, then seed-time integration.

The scheduler projects that run world per lane. Scenario lanes receive a force
environment and provider world; detached lanes never receive the force
environment and receive providers only when demanded. Provider access cannot
select a model family or attach scenario perturbations to an explicit base
model. Canonical body identities cross the resolution boundary; positional
event-body references are eliminated during request validation.

## 6. Events are located by dynamics
RPO's armed-safety sub-tick bisection moves into the propagation `EventDispatcher`; components
observe located events and react at the next tick boundary. (Delivered K4:
`ArmedTickEventSource` + `PropagationLaneRuntime::advance_interval_to_armed` on the lane side;
`RpoFswRuntime::armed_safety_condition_indices` publishing `EventArmingSample`s and
`observe_located_safety_events` consuming `LocatedEventSample`s at the next boundary.)

## 7. The trace is the only consumer surface
Visualization and analysis consume `SimulationRun` (`time_grid_s`, `trajectory`,
`object_state_samples`, `state_records`, component telemetry). No component payload may carry
authoritative absolute state. Enforced by a contract test.

Delivered surface (K6): native `SpacecraftRun::object_state_samples()` (typed
`ObjectStateSample` records: `sample_index`, anchored `time_s` — simulation-relative seconds on
the same axis as `trajectory.times`, never epoch-absolute; the scenario epoch is bookkept once in
the trajectory metadata `epoch_et` — typed `state`) and
`state_record_index()` provenance metadata; Python
`SpacecraftSimulationResult.object_state_samples` typed records plus the
`object_state_times_s` / `object_state_array` (`(N, dim)` NumPy) / `object_state_layout`
(block-offset descriptor) views, all pinned in `to_dict()`. Terminal conveniences on component
payloads are non-authoritative: `final_attitude_flat` (attitude-only, bit-identical suffix of the
terminal object state) and the derived RPO nav-telemetry series. Contract tests:
`unified_engine_refactor.rs::trace_only_consumer_surface_carries_no_component_truth_echoes`
(native) and `test_visualization_contract.py` (Python render-input constructibility).

Delivered serialization (K09/K09T): `SIMULATION_RUN_SCHEMA_VERSION` versions
one complete config-owned serde DTO over the transport-neutral core
`SimulationRun`. Both CLI/config output and native/Python `SimulationRun.to_dict()`
use that same projection, including grid, lane validity, typed object-state
samples and layout, state-record provenance, trajectory/derivatives, events,
maneuvers, diagnostics, and the exhaustive built-in
component-result sum. Acceleration and rigid-body torque diagnostics use
separate typed state ports and are committed only after the propagation
response succeeds; neither uses the deleted generic component-state payload.
Shared provider and gravity-coefficient cache counters are deliberately absent:
their values depend on run-external access order and remain observability-only,
never state-port data or canonical simulation truth.
Each object-state sample has exactly one value-bearing
vector (`state.state_vector`); schema-v3 exposes no legacy duplicate and no
simulation-output version adapter remains. Trajectories carry a stable
`UnitSystem` tag. State layouts, state-record payloads, and component
payloads use exhaustive wire tags rather than Rust `Debug` or `type_name`
strings. ADCS serialization includes transition quaternions and complete
estimator-update/dropout records; RPO serialization includes every relative,
inertial, port, passive-abort, and safety channel plus complete embedded ADCS,
navigation, outcome, burn, transition, capture, and target-attitude provenance.
Canonical JSON construction is pure; optional NDJSON rows are generated in a
separate projection. Typed Python component/sample `to_dict()` methods call the
same config-owned canonical builders rather than parallel serializers.
Projection fails if a completed lane lacks authoritative samples or if
sample/history indices cease to align one-to-one.

Main integration census: this remediation branch is rebased onto `f12748b`,
including `120c7f7` (raw ADCS per-sensor telemetry and commanded MTQ dipole),
`898aca3` (the same raw sensor channels mirrored into RPO), `66543b9`
(`.DS_Store` cleanup), and `f12748b` (exact ephemeris-source state sampling for
transfer porkchops). The shared ADCS telemetry DTO carries
`mtq_dipole_cmd_b_a_m2`; ADCS and RPO reuse one `SensorDto` family; and the
canonical field census covers both channels. Transfer preparation preserves
exact body-state evaluation for porkchop cells and the grid-span/direct-Lambert
parity regressions instead of restoring interpolated provider sampling.

Delivered kernel-spine invariants (K09S): a terminated lane finalizes at its
already-sealed `valid_until_s`, never at a later global run boundary, and the
unit-of-work gate rejects an entire batch before mutation if any logical write
epoch exceeds lane validity. Located-event records preserve both clocks:
`tick_index` identifies the committing scheduler tick while provenance
`time_s` is the refined event epoch. Final component results have one immutable
`Arc<ComponentOutput>` allocation shared by latest state, retained history,
native typed views, and Python result wrappers. Event arming is latest-payload
plus exhaustive payload-free metadata; located events use one COW sequence of
shared event allocations, with no authoritative/mirror payload copies.

Delivered storage (K10): the validated output grid is one `Arc<[f64]>`
allocation shared by propagation options, the clock, every lane, and the
completed run. Immutable trajectory time, state, and derivative buffers are
likewise shared across clones. Each propagated `SpacecraftState` is allocated
once and shared by its authoritative object-state record and transient
trajectory projection. Object-state history and the finalized trajectory are
durable truth; dense trajectory samples and intervals retain only their latest
payload for scheduler visibility while preserving exhaustive payload-free
provenance in `state_record_index()`. Python results are indexed views over one
shared core run, and the canonical JSON projection is materialized lazily once.

K14 convergence closure: tick-zero `ObjectState` is always seeded from the
exact prepared lane-runtime state. The compiler no longer retains a caller
state merely because its flat dimension matches; prepare-time layout promotion
and typed value canonicalization therefore cannot create bit-distinct caller
and runtime truth rows at the same epoch. The transient trajectory projection
must match that authoritative row exactly.

K15 resource closure: `SimulationWorkBudget` is the single aggregate preflight
for lane count, component count, lane ticks, component ticks, and output scalar
work. Config, PyO3, and Python construct no lane adapters or output buffers
until this budget accepts checked products. `ParallelismLimit` is shared by
simulation, coverage, and comms; explicit zero or excessive widths are errors,
and the effective width cannot exceed the bounded work-item count. Trajectory
resampling and comms Cartesian batches likewise validate their complete output
shape before copying or allocation. These contracts keep the unified kernel as
the only execution authority without making it an unbounded resource sink.

## 8. Re-baselining policy (K8 executes it)
ADCS/RPO truth now steps through the propagation runtime instead of `step_event_free_segment` —
outputs WILL differ within integrator tolerance. Validation baselines (M12) are re-derived against
physical references (Orekit/analytic), never against previous run outputs; per-case tolerances
documented.

## DECIDED (was open)
- `SimulationEngine` is renamed `SimulationKernel` (K0).
- `RpoResult` LVLH telemetry is KEPT, labeled derived nav telemetry.
- `AdcsResult` keeps an attitude-only terminal convenience block; the translational r/v block is
  deleted.

## Design-pattern framing
- The kernel is the Service Layer (one public entry `SimulationKernel::run`).
- Components are Strategy implementations over declared state channels.
- `StateUnitOfWork` is the Unit of Work; `SimulationRun`/DTOs are the transfer boundary.
- No "God component" — no domain component secretly owns whole-object truth.
