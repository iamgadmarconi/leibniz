# ADCS Closed-Loop Simulation — Current State

## Overview

The ADCS component (`native/core/src/adcs/`, milestone M4) is the closed-loop
flight-software stack: a tick-driven simulation that closes the loop between
the rigid-body truth dynamics (M1–M3, [attitude.md](attitude.md)) and an FSW
pipeline, recording telemetry into the frozen `AdcsTelemetryView` SoA
contract ([adcs-analysis.md](adcs-analysis.md)). Module map:

- `simulation/` — validated request, `AocsSimulationService`
  (validate → prepare → run, mirroring `PropagationService`), crate-private
  telemetry recorder
- `pipeline.rs` — `FswPipeline`: one control tick in the frozen order
  sense → estimate → guide → control → allocate (one pipeline; the M4
  attitude-only truth loop and the future M6 coupled-truth loop are its two
  drivers)
- `estimation/` — `AttitudeEstimator` seam + the explicit `PerfectNav`
  debug estimator (M5 adds the MEKF)
- `sensors/` — `AttitudeSensor` seam + measurement types (contract only;
  concrete sensor models arrive in M5)
- `guidance/` — `AttitudeGuidance` seam, `InertialHold` / `LvlhHold` /
  `AntennaAlign` (C9) modes, `ModeTimeline` / `ModeManager` mode
  sequencing
- `control/` — `AttitudeController` seam + the quaternion-feedback PD
- `allocation/` — `TorqueAllocator` seam + the wheel pseudoinverse allocator
  with null-space momentum unloading

The run loop drives ONE truth integration segment per control tick via
`propagate_segment` (`native/core/src/dynamics/maneuvers/segment.rs:30`),
holding the tick's allocated `ActuatorCommands` constant over the segment
(exact ZOH) and renormalizing the quaternion block at every segment handoff.
M4 truth is ATTITUDE-ONLY (a `ReferenceOrbit` supplies r, v to guidance and
torque models); coupled 6DOF truth arrives in M6 behind the same pipeline.

The comms C9 milestone adds the `AntennaAlign` guidance mode — hold the
attitude that points a body-frame antenna boresight along a fixed
inertial direction — plus the CLOSED-LOOP tracking modes
`GroundStationTrack` / `TargetTrack` (point the boresight at a MOVING
inertial target), all registered through the same closed
`GuidanceModeConfig` / `GuidanceModeRegistry` seam (wildcard-free arms
in both `build` and `validate`, so each new variant broke compilation at
every match site until it gained one). The tracking modes resolve their
target through the `GuidanceTargetQuery` facet — the C9 env extension of
`GuidanceContext` (`targets: Option<&dyn GuidanceTargetQuery>`, a narrow
facet trait per the target-state rules; implementations own the target
motion model, e.g. a rotating-Earth station). The facet is plumbed
`AocsSimulationRequest.guidance_targets` →
`FswPipeline::with_guidance_targets` → per-tick `GuidanceContext`, and a
tracking timeline without a facet is rejected at the request boundary.
The ADCS M5/M6 `AocsEnvironment` subsumes this facet when it lands —
coordinate rather than fork a second target query.

Everything here is native-core domain code: no serde, no PyO3, no bindings.

## FROZEN Conventions

These conventions are frozen for the ADCS/RPO program; violations are defects.

- **Quaternion**: scalar-first Hamilton `q = [qw, qx, qy, qz]`, representing
  the BODY -> INERTIAL rotation (`v_I = C_BI(q) v_B`); single home
  `native/core/src/math/numerics/quaternion.rs`. No parallel quaternion
  types or alternate sign/ordering conventions.
- **Units**: rotational SI throughout (rad, rad/s, rad/s², N·m, N·m·s,
  kg·m², A·m², T); translational km, km/s. Conversions only at named,
  documented points (the LVLH rate `ω = (r × v)/(r · r)` with r in km and
  v in km/s is rad/s exactly — a named NO-conversion point,
  `native/core/src/adcs/guidance/modes.rs:164`).
- **Tick order**: sense → estimate → guide → control → allocate
  (`FswPipeline::tick`, `native/core/src/adcs/pipeline.rs:97`). On a mode
  transition the controller is reset — controller state never leaks across
  mode boundaries.
- **Truth/FSW seam**: the single shared `ActuatorCommands` struct
  (`native/core/src/dynamics/attitude/commands.rs:54`) with right-continuous
  ZOH actuation. The service holds each tick's commands constant over the
  tick's truth segment (a constant per-segment source IS the exact ZOH; the
  M3 endpoint-leakage hazard cannot occur) and swaps the source only
  BETWEEN segments (`native/core/src/adcs/simulation/service.rs:67`,
  `:248`-`:255`).
- **PerfectNav is explicit, never a default**: `EstimatorConfig` has no
  `Default`; selecting the perfect-navigation debug estimator must be a
  deliberate configuration choice so closed-loop results are never silently
  produced with perfect knowledge. Honest estimators keep the
  `ingest_truth` channel a no-op
  (`native/core/src/adcs/estimation/mod.rs:64`, `:96`).
- **Allocator sign contract** (cross-referenced against
  `ActuatorSuite::evaluate`,
  `native/core/src/dynamics/attitude/actuators/mod.rs:304`): the platform
  reaction torque of the wheel set is `−Σ_i s_i u_i`, so realizing a desired
  body torque `τ` requires motor torques `u = −A_pinv τ`, where column `i`
  of the 3×N allocation matrix `A` is the unit spin axis `s_i`
  (`native/core/src/adcs/allocation/mod.rs:8`-`:12`, `:266`).
- **Determinism**: identical requests give bit-identical responses (test
  invariant, tolerance 0). Tick times are computed multiplicatively, never
  accumulated. The ONLY RNG is the seeded sensor substream
  `SeededRng::substream(seed, "adcs.sensors")` from `math/rng.rs` — created
  but untouched in M4 (empty sensor list), frozen for M5. The bit-frozen
  optimization RNG is never touched.
- **LVLH attitude convention**: desired body axes coincide with the RSW
  triad — body x along R̂ (radial out), body y along Ŝ (along-track), body z
  along Ŵ (orbit normal) (`native/core/src/adcs/guidance/modes.rs:118`).
- **Layering**: `adcs` depends on `mission`, `dynamics`, `environment`, and
  `math` — never the reverse (per `.agents/architecture/rules.md`).
- **No serde / no PyO3**: transport stays in `native/config` and
  `native/bindings`.

## Native Core

### Source Files

- `native/core/src/adcs/mod.rs` — module home, frozen-convention doc header,
  explicit `pub use` re-export lists
- `native/core/src/adcs/simulation/request.rs` — `AocsSimulationRequest` +
  `EstimatorConfig` (validated executable input)
- `native/core/src/adcs/simulation/service.rs` — `AocsSimulationService`
  prepare/run split, `HeldCommands` source, segment-handoff renormalization
- `native/core/src/adcs/simulation/telemetry.rs` — crate-private
  `AocsTelemetryRecorder` emitting the frozen `AdcsTelemetryView`
- `native/core/src/adcs/pipeline.rs` — `FswPipeline` (frozen tick order)
- `native/core/src/adcs/estimation/mod.rs` — `AttitudeTruth`,
  `NavigationState`, `AttitudeEstimator` seam, `PerfectNav`
- `native/core/src/adcs/sensors/mod.rs` — `Measurement` types +
  `AttitudeSensor` seam (M5-ready contract, no models in M4)
- `native/core/src/adcs/guidance/mod.rs` / `modes.rs` / `timeline.rs` —
  guidance seam, modes, registry, timeline/manager
- `native/core/src/adcs/control/mod.rs` / `pd.rs` / `registry.rs` — control
  seam, quaternion-feedback PD, controller registry
- `native/core/src/adcs/allocation/mod.rs` — allocator seam + wheel
  pseudoinverse allocator
- `native/core/tests/adcs_closed_loop_m4.rs` — public-API integration tests
  (milestone key tests)

### Public Types

| Type | Location | Description |
|------|----------|-------------|
| `AocsSimulationRequest` | `native/core/src/adcs/simulation/request.rs:29` | Validated executable input: attitude-only `RigidBodySpec`, initial q/ω/wheel momenta, tick grid, estimator/guidance/controller/allocator configs, integrator, master seed |
| `EstimatorConfig` | `native/core/src/adcs/simulation/request.rs:78` | Estimator selection enum; only `PerfectNav` in M4 — deliberately NOT a `Default` (explicit-never-default) |
| `AocsSimulationResponse` | `native/core/src/adcs/simulation/service.rs:45` | Recorded `AdcsTelemetryView` + final flat truth state + final time + seed |
| `PreparedAocsSimulation` | `native/core/src/adcs/simulation/service.rs:81` | Compiled simulation: concrete `RigidBodyDynamics` truth + assembled `FswPipeline` (fields crate-internal) |
| `AocsSimulationService` | `native/core/src/adcs/simulation/service.rs:106` | Orchestration boundary (unit struct, `run_observed("adcs.simulate", ...)`) |
| `FswPipeline` | `native/core/src/adcs/pipeline.rs:40` | The one FSW pipeline: sensors, estimator, mode manager, controller, allocator, sensor-noise substream |
| `FswTickOutput` | `native/core/src/adcs/pipeline.rs:22` | Everything one tick produced: nav state, reference, active mode id, commanded torque, allocation, optional transition record |
| `AttitudeTruth` | `native/core/src/adcs/estimation/mod.rs:21` | Per-tick truth snapshot handed across the truth/FSW seam (q_bi, ω, wheel momenta, r/v km) — FSW never reads raw state offsets |
| `NavigationState` | `native/core/src/adcs/estimation/mod.rs:40` | Estimated t, q_bi, ω (no covariance in M4; M5 adds it) |
| `AttitudeEstimator` (trait) | `native/core/src/adcs/estimation/mod.rs:51` | Estimator seam: `initialize`, `ingest_truth` (default no-op), `propagate_to`, `update`, `navigation_state` |
| `PerfectNav` | `native/core/src/adcs/estimation/mod.rs:96` | Explicit debug estimator echoing ingested truth (quaternion normalized on read); ignores measurements |
| `MeasurementKind` | `native/core/src/adcs/sensors/mod.rs:25` | Kind-tagged payload (`GyroRate`, `StarTrackerQuaternion`); consumers match exhaustively — no wildcard arms |
| `Measurement` | `native/core/src/adcs/sensors/mod.rs:34` | Time-tagged sensor measurement |
| `AttitudeSensor` (trait) | `native/core/src/adcs/sensors/mod.rs:47` | Sensor seam: `sample(truth, rng)` returns `Option` (`None` = dropout); noise ONLY from the supplied `SeededRng` |
| `AttitudeReference` | `native/core/src/adcs/guidance/mod.rs:19` | Commanded reference: q_ri, reference rate (rad/s), reference angular acceleration slot (rad/s², zero in both M4 modes) |
| `GuidanceContext` | `native/core/src/adcs/guidance/mod.rs:61` | Per-tick guidance inputs: time, nav estimate, inertial orbit r (km) / v (km/s), and the optional C9 `targets` facet (`Option<&dyn GuidanceTargetQuery>`) |
| `GuidanceTargetQuery` (trait) | `native/core/src/adcs/guidance/mod.rs:52` | NEW (C9). Narrow guidance env facet: `target_state_i(target_id, t_s)` → inertial (r km, v km/s) of a named tracking target; fails explicitly for unknown ids, deterministic; subsumed by the M5/M6 `AocsEnvironment` when it lands |
| `AttitudeGuidance` (trait) | `native/core/src/adcs/guidance/mod.rs:44` | Guidance mode seam: stable `mode_id` + `reference(ctx)`; fails explicitly on degenerate input, never silently holds identity |
| `InertialHold` | `native/core/src/adcs/guidance/modes.rs:75` | Fixed reference-to-inertial quaternion hold (canonicalized, normalized at construction) |
| `LvlhHold` | `native/core/src/adcs/guidance/modes.rs:118` | LVLH tracking via `rsw_basis_from_rv` (frozen body-axes-equal-RSW-triad convention) |
| `AntennaAlign` | `native/core/src/adcs/guidance/modes.rs:189` | NEW (C9). Antenna-align guidance: the FROZEN deterministic shortest rotation taking the body `boresight_b` onto the inertial `target_dir_i` (the roll about the boresight is pinned by the shortest-rotation choice — deterministic, not physically constrained); both vectors validated and stored EXACTLY unit; `mode_id` = `"antenna_align"` |
| `GroundStationTrack` / `TargetTrack` | `native/core/src/adcs/guidance/modes.rs:406` / `:439` | NEW (C9 closed-loop). Track a MOVING inertial target (rotating-Earth station / generic target) through the context `targets` facet: `q_ri` is the shared FROZEN shortest rotation (`shortest_rotation_quat`, single home with `AntennaAlign`) taking `boresight_b` onto the line of sight; `omega_ref_b_rad_s` is the EXACT line-of-sight angular velocity `u × u̇` in reference axes (roll rate and los angular acceleration absorbed by feedback until M6); `mode_id` = `"ground_station_track"` / `"target_track"` |
| `GuidanceModeConfig` | `native/core/src/adcs/guidance/modes.rs:469` | Declarative mode config (`InertialHold { q_ri }`, `LvlhHold`, and — C9 — `AntennaAlign { boresight_b, target_dir_i }`, `GroundStationTrack { station_id, boresight_b }`, `TargetTrack { target_id, boresight_b }`); `requires_target_facet()` (`:542`) flags the tracking variants for the request-boundary facet check |
| `GuidanceModeRegistry` | `native/core/src/adcs/guidance/modes.rs:554` | Closed-set registry, compile-checked match with NO wildcard arm (idiom of `build_torque_models`); each C9 variant (`AntennaAlign`, `GroundStationTrack`, `TargetTrack`) gained its arm in BOTH `build` and `validate` |
| `ModeTimelineEntry` | `native/core/src/adcs/guidance/timeline.rs:20` | One timeline entry: activation time + mode config |
| `ModeTimeline` | `native/core/src/adcs/guidance/timeline.rs:29` | Validated chronological timeline; frozen right-continuous lookup matching the ZOH convention |
| `ModeManager` | `native/core/src/adcs/guidance/timeline.rs:79` | Stateful per-tick mode resolution; emits one `ModeTransitionRecord` per mode change (reused from `analysis/adcs` — single home) |
| `ControlInputs` | `native/core/src/adcs/control/mod.rs:20` | Per-tick controller inputs incl. the wheel-momenta plant-feedback slot (consumed by the M6 momentum manager; PD ignores it) |
| `ControllerOutput` | `native/core/src/adcs/control/mod.rs:43` | `BodyTorque` / `Dipole` / `Both` — scaffold-frozen variant set; downstream matches have NO wildcard arm |
| `AttitudeController` (trait) | `native/core/src/adcs/control/mod.rs:58` | Controller seam — THE native extension point: `controller_id`, `control`, `reset` (called on every mode transition) |
| `PdGains` | `native/core/src/adcs/control/pd.rs:18` | Per-axis gains: kp N·m/rad, kd N·m·s/rad; finite and strictly positive |
| `QuaternionFeedbackPd` | `native/core/src/adcs/control/pd.rs:91` | FROZEN control law `τ_i = −kp_i e_i − kd_i (ω − ω_ref)_i` with `e = quat_rotation_vector(quat_error(q_ri, q_bi))`; double-cover safe; memoryless (documented no-op reset) |
| `ControllerConfig` | `native/core/src/adcs/control/registry.rs:11` | Declarative controller config; only `QuaternionFeedbackPd` in M4 |
| `ControllerRegistry` | `native/core/src/adcs/control/registry.rs:27` | Closed-set registry, compile-checked match with NO wildcard arm |
| `WheelAllocatorConfig` | `native/core/src/adcs/allocation/mod.rs:33` | `null_space_unload_per_s` (1/s) — zero disables unloading EXACTLY |
| `AllocationResult` | `native/core/src/adcs/allocation/mod.rs:56` | Commands (frozen seam struct), achieved torque `−A u_clamped` recomputed AFTER clamping, saturation flag, singularity measure `sqrt(det(A Aᵀ))` |
| `TorqueAllocator` (trait) | `native/core/src/adcs/allocation/mod.rs:75` | Allocator seam: `allocator_id` + `allocate(output, wheel_momenta)` |
| `WheelPseudoinverseAllocator` | `native/core/src/adcs/allocation/mod.rs:101` | Precomputed minimum-norm pseudoinverse `A_pinv = Aᵀ(A Aᵀ)⁻¹` + row-space projector; per tick `u = −A_pinv τ − k (I − P) h`, clamped per wheel |

### Public API

| Function / Method | Location | Description |
|--------------------|----------|-------------|
| `AocsSimulationService::simulate` | `native/core/src/adcs/simulation/service.rs:110` | Validate + prepare + run in `run_observed("adcs.simulate", ...)` |
| `AocsSimulationService::prepare` | `native/core/src/adcs/simulation/service.rs:119` | Compile a `Validated` request: concrete attitude-only truth via `build_attitude_only_rigid_body`, assembled pipeline, encoded initial flat state |
| `AocsSimulationService::run` | `native/core/src/adcs/simulation/service.rs:203` | Run loop: per tick decode truth → `FswPipeline::tick` → record → swap held command source → `propagate_segment` over `[t_k, t_{k+1}]` → renormalize quaternion block; terminal sample repeats the still-active hold |
| `AocsSimulationRequest::default_integrator` | `native/core/src/adcs/simulation/request.rs:61` | Plan-frozen DOP853 defaults (rtol 1e-10, atol 1e-12) mirrored from the M3 tests |
| `AocsSimulationRequest::validate` (`Validatable`) | `native/core/src/adcs/simulation/request.rs:93` | Full request validation (see Validation Rules) |
| `EstimatorConfig::validate` | `native/core/src/adcs/simulation/request.rs:85` | Structural estimator-config validation (compile-checked closed set) |
| `FswPipeline::new` / `initialize` | `native/core/src/adcs/pipeline.rs:61` / `:80` | Assemble the five stages + sensor-noise RNG; initialize stages at t_start |
| `FswPipeline::tick` | `native/core/src/adcs/pipeline.rs:97` | One tick in the FROZEN order sense → estimate → guide → control → allocate; resets the controller on mode transitions |
| `AttitudeEstimator` methods | `native/core/src/adcs/estimation/mod.rs:53`-`:76` | `name`, `initialize`, `ingest_truth` (default no-op — honest estimators never see truth), `propagate_to`, `update`, `navigation_state` |
| `PerfectNav::new` | `native/core/src/adcs/estimation/mod.rs:104` | Infallible constructor (house precedent) |
| `AttitudeSensor::sample` | `native/core/src/adcs/sensors/mod.rs:55` | Sample against truth drawing noise from the seeded substream; `None` = dropout (must draw nothing) |
| `AttitudeGuidance::reference` | `native/core/src/adcs/guidance/mod.rs:52` | Evaluate the mode's attitude reference for a tick context |
| `InertialHold::new` / `LvlhHold::new` | `native/core/src/adcs/guidance/modes.rs:86` / `:123` | Mode constructors (`InertialHold` validates + canonicalizes the quaternion) |
| `AntennaAlign::new` | `native/core/src/adcs/guidance/modes.rs:205` | NEW (C9). Validating constructor: `boresight_b` and `target_dir_i` each finite, non-zero, unit within `1e-9` (`UNIT_VEC_TOL`), stored NORMALIZED (exactly unit downstream — the quaternion-home style); degenerate input is rejected explicitly with the field named — guidance never silently holds identity |
| `AntennaAlign::reference` (`AttitudeGuidance` impl) | `native/core/src/adcs/guidance/modes.rs:235` | NEW (C9). The FROZEN deterministic shortest-rotation construction: with `b = boresight_b`, `t = target_dir_i`, `c = b·t`, `axis = b×t` — `‖axis‖ > 1e-12` rotates about the unit axis by `atan2(‖axis‖, c)`; parallel (`c > 0`) is the identity; ANTIPARALLEL rotates by π about the deterministic perpendicular `unit(b × e)`, `e` the standard basis vector along the smallest-magnitude component of `b` (ties broken by lowest index). The result is canonicalized (`quat_canonicalize`); `omega_ref_b_rad_s` and `alpha_ref_b_rad_s2` are exactly zero (the target is inertially fixed — the orbit state is ignored); the reference is constant and bit-stable across ticks and calls (a test asserts `to_bits` equality) |
| `GuidanceModeConfig::validate` | `native/core/src/adcs/guidance/modes.rs:290` | Per-variant structural validation; the C9 `AntennaAlign` arm validates by construct-and-discard through `AntennaAlign::new` (single validation source); NO wildcard arm |
| `GuidanceModeRegistry::build` | `native/core/src/adcs/guidance/modes.rs:318` | Config → boxed mode; NO wildcard arm (the C9 `AntennaAlign` arm boxes `AntennaAlign::new`) |
| `ModeTimeline::new` | `native/core/src/adcs/guidance/timeline.rs:38` | Non-empty, finite strictly increasing starts, every mode config validates |
| `ModeTimeline::entries` / `first_start_s` / `active_index_at` | `native/core/src/adcs/guidance/timeline.rs:54` / `:59` / `:71` | Accessors + frozen right-continuous active-entry lookup (`None` strictly before the first start; last entry active indefinitely) |
| `ModeManager::new` / `resolve` / `active_mode_id` | `native/core/src/adcs/guidance/timeline.rs:91` / `:114` / `:146` | Prebuild one mode per entry; per-tick resolution emitting a transition record with both reference quaternions (first activation emits none) |
| `AttitudeController::control` / `reset` | `native/core/src/adcs/control/mod.rs:63` / `:69` | Compute the tick command; reset internal state (pipeline calls it on every mode transition) |
| `PdGains::validate` | `native/core/src/adcs/control/pd.rs:28` | Every gain finite and strictly positive (zero-gain axis is dead configuration) |
| `QuaternionFeedbackPd::new` | `native/core/src/adcs/control/pd.rs:97` | PD constructor with validated gains |
| `ControllerConfig::validate` / `ControllerRegistry::build` | `native/core/src/adcs/control/registry.rs:19` / `:37` | Config validation; config → boxed controller, NO wildcard arm |
| `WheelAllocatorConfig::validate` | `native/core/src/adcs/allocation/mod.rs:42` | `null_space_unload_per_s` finite and non-negative |
| `WheelPseudoinverseAllocator::new` | `native/core/src/adcs/allocation/mod.rs:121` | Precompute pseudoinverse/projector; at least 3 wheels; gramian determinant guard |
| `TorqueAllocator::allocate` (pseudoinverse impl) | `native/core/src/adcs/allocation/mod.rs:223` | `u = −A_pinv τ − k (I − P) h`, per-wheel symmetric clamp, achieved torque recomputed AFTER clamping; rejects `Dipole`/`Both` until M6 |

### Internal API (crate-private)

| Item | Location | Description |
|------|----------|-------------|
| `AocsTelemetryRecorder` | `native/core/src/adcs/simulation/telemetry.rs:18` | Accumulates per-tick truth + FSW outputs into the frozen SoA contract; wheel channels sample-major flat; recorded wheel torque is the CLAMPED allocated command |
| `AocsTelemetryRecorder::record_tick` / `record_terminal` / `finish` | `native/core/src/adcs/simulation/telemetry.rs:64` / `:105` / `:143` | Per-tick record; terminal sample repeats the held reference/command channels (fresh truth momenta); `finish` validates — the recorder never emits an invalid view |
| `HeldCommands` | `native/core/src/adcs/simulation/service.rs:67` | Constant per-segment `ActuatorCommandSource` (one command set for ALL t, no discontinuities) — a constant source per segment IS the exact ZOH; the M3 endpoint-leakage hazard cannot occur |
| `renormalize_quat_block` | `native/core/src/adcs/simulation/service.rs:297` | Segment-handoff quaternion renormalization (mirror of `renormalize_rigid_body_handoff` in `dynamics/propagation/service.rs`) |
| `RigidBodyDynamics::set_command_source` | `native/core/src/dynamics/attitude/rigid_body.rs:295` | M4 closed-loop seam: swap the held command source BETWEEN segments; the exclusive `&mut self` borrow statically forbids a swap during an in-flight `propagate_segment`; re-enforces commands-require-a-suite |
| `build_attitude_only_rigid_body` | `native/core/src/dynamics/attitude/composition.rs:169` | Concrete-typed attitude-only constructor consumed by the simulation service (which needs `set_command_source`); the boxed `build_attitude_only` wrapper remains the propagation-service entry |

## Validation Rules

`AocsSimulationRequest::validate`
(`native/core/src/adcs/simulation/request.rs:93`):

- `rigid_body.validate()` runs first (layout/suite wheel-count agreement,
  gimbal freeze, reference-orbit pairing — see [attitude.md](attitude.md))
- **M6 gate — coupled layout**: `rigid_body.layout` must NOT be coupled; the
  M4 closed loop is attitude-only, coupled truth arrives M6
  (`native/core/src/adcs/simulation/request.rs:98`)
- `rigid_body.actuators` must declare a reaction-wheel suite with at least
  3 wheels (three-axis control)
  (`native/core/src/adcs/simulation/request.rs:105`, `:113`)
- **M6 gate — MTQ/RCS**: the suite must carry no magnetorquers and no RCS —
  MTQ and RCS allocation arrive M6
  (`native/core/src/adcs/simulation/request.rs:120`)
- **M6 gate — Srp torque**: `rigid_body.torques` must not contain the `Srp`
  variant (needs a resolved environment; environment plumbing arrives with
  the coupled-truth milestone — GravityGradient, Magnetic, Aero all build
  with a `None` environment)
  (`native/core/src/adcs/simulation/request.rs:127`)
- `q0_bi` finite and unit-norm within `1e-9` (`UNIT_QUAT_TOL`,
  `native/core/src/adcs/simulation/request.rs:25`, `:139`, `:144`);
  `omega0_b_rad_s` finite
- `wheel_momenta0_nms` length equals the layout wheel count; entries finite
  (`native/core/src/adcs/simulation/request.rs:157`, `:165`)
- `t_start_s` finite; `control_dt_s` positive finite
- `tick_count` in `[1, MAX_ZOH_COMMAND_TICKS = 250_000]` (every tick becomes
  one truth integration segment;
  `native/core/src/adcs/simulation/request.rs:173`, `:178`)
- guidance timeline first start must be at or before `t_start_s` (a mode
  must be active at every tick;
  `native/core/src/adcs/simulation/request.rs:187`)
- estimator/controller/allocator configs and integrator tolerances/steps
  validate (`native/core/src/adcs/simulation/request.rs:197`-`:205`)

Component-level rules:

- `ModeTimeline::new`: non-empty; finite, strictly increasing start times;
  every mode config validates
  (`native/core/src/adcs/guidance/timeline.rs:38`)
- `InertialHold` / `GuidanceModeConfig::InertialHold`: finite unit
  quaternion within `1e-9` (`native/core/src/adcs/guidance/modes.rs:27`)
- LVLH guidance rejects degenerate geometry BEFORE evaluating the basis
  (non-finite r/v, `|r| <= 1e-6 km`, `|r × v| <= 1e-12 km²/s`) — guidance
  never silently holds identity attitude
  (`native/core/src/adcs/guidance/modes.rs:141`-`:156`)
- `AntennaAlign` / `GuidanceModeConfig::AntennaAlign` (C9):
  `boresight_b` and `target_dir_i` each finite, non-zero, unit within
  `1e-9` (`UNIT_VEC_TOL`), normalized on construction; the config arm
  validates by construct-and-discard through `AntennaAlign::new`
  (single validation source, mirroring the registry arm)
- `GroundStationTrack` / `TargetTrack` (C9 closed-loop): non-empty id,
  unit `boresight_b` (normalized on construction); the reference fails
  loudly — never silently holds identity — on a missing context `targets`
  facet, a facet error, non-finite target/orbit kinematics, or a
  separation `<= 1e-6 km`; `AocsSimulationRequest::validate` rejects a
  tracking timeline without `guidance_targets` at the request boundary
- `ModeManager::resolve` errors when the tick time precedes the first
  timeline start (`native/core/src/adcs/guidance/timeline.rs:118`)
- `PdGains`: every gain finite and strictly positive
  (`native/core/src/adcs/control/pd.rs:28`); the PD rejects non-finite
  nav/reference components BEFORE computing — NaN commands never reach the
  ZOH actuator seam (`native/core/src/adcs/control/pd.rs:114`, `:120`)
- `WheelAllocatorConfig`: `null_space_unload_per_s` finite, `>= 0`
  (`native/core/src/adcs/allocation/mod.rs:42`)
- `WheelPseudoinverseAllocator::new`: at least 3 wheels; spin axes must span
  three axes (`det(A Aᵀ) > MIN_WHEEL_GRAMIAN_DET = 1e-10`, NaN-checked;
  `native/core/src/adcs/allocation/mod.rs:29`, `:121`)
- **M6 gate — dipole allocation**: the wheel allocator rejects
  `ControllerOutput::Dipole` / `Both` with a validation error naming M6
  (`native/core/src/adcs/allocation/mod.rs:230`); the pipeline's exhaustive
  match keeps the placeholder torque out of telemetry
  (`native/core/src/adcs/pipeline.rs:148`)
- `PerfectNav::navigation_state` errors before any truth is ingested and on
  a degenerate truth quaternion
  (`native/core/src/adcs/estimation/mod.rs:151`)
- `AocsTelemetryRecorder`: per-wheel channel lengths must match the wheel
  count; terminal recording requires at least one tick; the finished view
  must validate (`native/core/src/adcs/simulation/telemetry.rs:52`, `:113`,
  `:159`)

## Cross-References

- Rigid-body truth dynamics, actuator suites, `ActuatorCommands` /
  right-continuous ZOH, and the M4 command seams
  (`RigidBodyDynamics::set_command_source`,
  `build_attitude_only_rigid_body`): [attitude.md](attitude.md)
- Frozen telemetry contract (`AdcsTelemetryView`, `ModeTransitionRecord`)
  and the pointing/agility/budget metrics consuming it:
  [adcs-analysis.md](adcs-analysis.md)
- Quaternion home and seeded RNG substreams: [attitude.md](attitude.md)
  (M0 tables); hardware specs (`ReactionWheelSpec`, `MassProperties`):
  `native/core/src/mission/attitude.rs`
- Truth segments run through `propagate_segment` and the integrator stack:
  [dynamics.md](dynamics.md), [propagation.md](propagation.md)
- Plan: ADCS/RPO master plan milestone M4 (closed loop with perfect
  navigation). Next: M5 adds sensor models + MEKF behind the frozen
  `AttitudeSensor` / `AttitudeEstimator` seams; M6 adds coupled 6DOF truth,
  CMG/MTQ/RCS allocation, and the momentum manager behind the same pipeline
- Comms C9 coupling: the closed-loop deliverable is `GroundStationTrack`
  / `TargetTrack` (moving-target tracking through the
  `GuidanceTargetQuery` env extension of `GuidanceContext`; key oracle:
  the closed-loop pass tracks a rotating-Earth station within the
  controller settle bounds — `adcs_ground_station_track_c9.rs`), with
  `AntennaAlign` as the fixed-direction sibling ([comms.md](comms.md));
  the post-hoc side (the `AttitudeSource` seam over
  `AdcsTelemetryView.q_true_bi`) is documented in
  [adcs-analysis.md](adcs-analysis.md)
- Validation coverage: `validation/VALIDATION_MATRIX.md`, sections
  "Closed-Loop ADCS with Perfect Navigation (M4) Native Cases" and
  "ADCS Attitude Coupling (C9) Native Cases"; public-API
  integration tests `native/core/tests/adcs_closed_loop_m4.rs` and
  `native/core/tests/adcs_antenna_align_c9.rs`
