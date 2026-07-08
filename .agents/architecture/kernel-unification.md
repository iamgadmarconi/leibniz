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
deleted). `RpoComponentRunResponse.final_chaser_state_flat` is deleted. The per-tick
authoritative-truth echoes the ADCS/RPO components staged on `StateChannel::Attitude` /
`StateChannel::RelativeMotion` are deleted — those channels carry FSW-derived telemetry only. The
`RpoTelemetry` LVLH (and target/chaser inertial) series are KEPT as derived nav telemetry
(DECIDED), reconstructed from truth for analysis. The Python trace surface is
`SpacecraftSimulationResult.object_state_samples` (per-sample times + the `(N, dim)`
`object_state_array` / `object_state_times_s` NumPy views + the `object_state_layout` descriptor
naming block offsets) plus the typed `state_records`. Enforced by
`native/core/tests/unified_engine_refactor.rs` (trace-only contract pins) and the Python
`test_visualization_contract.py`.

## 1. Single writer of truth
Every lane has exactly one DynamicsComponent (kind `Trajectory`), synthesized by the compiler when
not explicit. It is the ONLY writer of `StateChannel::ObjectState` and `StateChannel::Trajectory`.
Zero or ambiguous truth writers is a compile error. `InternalFallback` ceased to exist at K5
(deleted along with `ComponentObjectStateRole`, `ComponentTruthSource`, and the
`ObjectStateDrivenRuntime` drivers — grep-gated, nothing survives in `native/` or `python/`).

## 2. Tick semantics
Tick k covers `[t_k, t_{k+1}]`. FSW phases at tick k read the authoritative state at `t_k`
committed by tick k-1's integration (tick 0 reads the kernel-seeded initial state). Commands staged
during tick k are ZOH over `[t_k, t_{k+1}]`. A new `Integrate` phase is ALWAYS LAST (before
`Trace`); it advances truth exactly once and publishes `ObjectStateSample(t_{k+1})` plus a dense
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
- Grid times are ALWAYS the anchored expression `t_start + n * dt` (never accumulated `t + dt`):
  the command-free pending-sample handshake and the live-input tick handoff rely on bit-identical
  boundary times.
- Provenance skew: on a command-free lane the interval `[t_{k+1}, t_{k+2}]` carries the committing
  tick's provenance `tick_index = k`, and the compile-time-seeded `[t_0, t_1]` interval carries
  `tick_index = None`. Consumers must key off interval times, not tick provenance.

## 3. Sub-tick sensing
Sensors sample the latest-available dense interval on a declared interior sub-cadence — the
existing `interior_multiplicity` gyro sub-grid becomes a ClockPlan declaration folded into the
dynamics interval `t_eval` (sibling declarations fold via LCM). The bracket per lane mode follows
§2a: live-input FSW at tick k senses the interior of `[t_{k-1}, t_k]`; a command-free lane's
readers see `[t_k, t_{k+1}]`.

## 4. Commands are the only upward channel
ADCS writes `ActuatorCommandSample`; RPO writes `TranslationalCommandSample` (+ resolved inertial
delta-v) and `ActuatorCommandSample`. Dynamics declares same-tick reads on `Actuation`. The compiler
enforces per-lane writer uniqueness per (channel, quantity).

## 5. Truth models are lane properties, not component properties
Coupled two-body base, analytic Kepler reference orbit (attitude-only mode), truth magnetic field
(dipole/IGRF, needed for MTQ torque realization), rigid-body layout, and torque sources all live in
a lane dynamics spec. `AdcsComponentSpec`/`RpoComponentSpec` carry FSW, sensors, and guidance only.

## 6. Events are located by dynamics
RPO's armed-safety sub-tick bisection moves into the propagation `EventDispatcher`; components
observe located events and react at the next tick boundary.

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

## 8. Re-baselining policy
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
