# Propagation — Current State

## Overview

Propagation is the native-core service boundary for executing typed dynamics requests. It owns the request model, validation, environment resolution, maneuver execution, event detection, and diagnostics. Since the unified-simulation cutover it is consumed as the lane truth engine of the unified kernel and as the internal engine of analysis operations; standalone batch and Python propagation runners were retired (execution flows through `Simulation.run()` / the unified `simulate` operation).

### Environment demand and execution preparation

Validation produces one canonical `EnvironmentDemand` from the complete
request. It selects either the scenario force world or a detached explicit or
reference model, then accumulates exact metadata, vector, and rotation
requirements from maneuver triggers and frames, aero/SRP/magnetic torque
configs, and magnetic-field actuators. Positional event-body references are
resolved to canonical `BodyRegistryKey` identities at the request boundary, so
index semantics do not cross into provider resolution.

Standalone internal propagation may resolve that demand directly. Unified
simulation instead retains the validated request and demand during compilation,
unions every lane demand into the run-scoped environment plan, and prepares the
runtime only after execution begins. `PropagationContext` receives two explicit
facets: an optional force environment that alone may select scenario dynamics
and perturbations, and an optional provider world used by maneuver geometry,
finite-burn guidance, rigid-body torques, and actuators. A detached lane can
therefore use provider data without inheriting scenario forces.

## Native Core

### Source Files

- `native/core/src/dynamics/propagation/mod.rs`
- `native/core/src/dynamics/propagation/request.rs`
- `native/core/src/dynamics/propagation/service.rs`
- `native/core/src/dynamics/propagation/environment_demand.rs`
- `native/core/src/dynamics/propagation/shared_context.rs`
- `native/core/src/dynamics/propagation/options.rs`
- `native/core/src/dynamics/propagation/events.rs`
- `native/core/src/dynamics/propagation/diagnostics.rs`

### Public Types
| Type | Location | Description |
|------|----------|-------------|
| `PropagationRequest` | `native/core/src/dynamics/propagation/request.rs:79` | Canonical scenario-backed propagation request |
| `PropagationResponse` | `native/core/src/dynamics/propagation/service.rs:140` | Single-run result envelope with trajectory and diagnostics |
| `PropagationService` | `native/core/src/dynamics/propagation/service.rs:292` | Stateless service with propagate/prepare/run methods |
| `PropagationOptions` | `native/core/src/dynamics/propagation/options.rs:12` | Holds t_eval, integrator, event, diagnostics, output_sampling |
| `OutputSampling` | `native/core/src/dynamics/propagation/options.rs:5` | Enum: `RequestedGrid` (default) or `RuntimeAcceptedSteps` |
| `NativeEventConfig` | `native/core/src/dynamics/propagation/request.rs:46` | Raw event type/component/value with options |
| `EventLocator` | `native/core/src/dynamics/propagation/events.rs:84` | Resolved event geometry: PlaneCrossing or SphereCrossing |
| `EventOptions` | `native/core/src/dynamics/propagation/events.rs:206` | Direction, terminal flag, xtol, gtol |
| `EventOutcome` | `native/core/src/dynamics/propagation/service.rs:58` | Detected event time, state, edge, and value |
| `NativeEventKind` | `native/core/src/dynamics/propagation/events.rs:18` | Enum: PlaneCrossing, SphereCrossing |
| `NativeEventDescriptor` | `native/core/src/dynamics/propagation/events.rs:8` | Static descriptor for a native event kind |
| `DiagnosticsOptions` | `native/core/src/dynamics/propagation/diagnostics.rs` | Independent acceleration and rigid-body torque request flags plus one shared bounded `max_points` |
| `PropagationExecutionInputs` | `native/core/src/dynamics/propagation/request.rs:70` | Flattened y0, t_eval, integrator, event, diagnostics |
| `ManeuverOutcome` | `native/core/src/dynamics/propagation/service.rs:91` | Per-command maneuver result with epochs and delta-v |
| `ManeuverOutcomeKind` | `native/core/src/dynamics/propagation/service.rs:71` | Impulsive or Finite |
| `ManeuverOutcomeStatus` | `native/core/src/dynamics/propagation/service.rs:80` | Executed, Incomplete, Unresolved, or Skipped with one canonical wire tag |
| `ManeuverExecutionReport` | `native/core/src/dynamics/propagation/service.rs:130` | Summary: outcomes list, total delta-v, unresolved count |
| `MAX_T_EVAL_POINTS` | `native/core/src/dynamics/propagation/request.rs:25` | 250,000 point cap |
| `MAX_INTEGRATOR_STEPS` | `native/core/src/dynamics/propagation/request.rs:26` | 10,000,000 step cap |
| `DEFAULT_ACCEL_DIAGNOSTIC_POINTS` | `native/core/src/dynamics/propagation/diagnostics.rs:6` | 4,000 default |
| `MAX_ACCEL_DIAGNOSTIC_POINTS` | `native/core/src/dynamics/propagation/diagnostics.rs:7` | 50,000 cap |
| `MAX_DIAGNOSTIC_POINTS` | `native/core/src/dynamics/propagation/diagnostics.rs` | Canonical 50,000-point cap shared by acceleration and torque diagnostics |

### Public API
| Function / Method | Location | Description |
|--------------------|----------|-------------|
| `PropagationService::propagate` | `native/core/src/dynamics/propagation/service.rs:301` | Full pipeline: validate, prepare, run |
| `PropagationService::prepare_with_context` | `native/core/src/dynamics/propagation/service.rs` | Validate, derive demand, resolve its exact environment facets, and build PreparedPropagation |
| `PropagationService::run` | `native/core/src/dynamics/propagation/service.rs:336` | Execute a PreparedPropagation, return response |
| `PropagationRequest::new` | `native/core/src/dynamics/propagation/request.rs:107` | Build request with empty maneuver plan |
| `PropagationRequest::from_scenario_spec_with_spacecraft_state` | `native/core/src/dynamics/propagation/request.rs:380` | Build request with all parts including maneuver plan |
| `PropagationRequest::with_plan` | `native/core/src/dynamics/propagation/request.rs:145` | Replace default empty maneuver plan |
| `PropagationRequest::with_rigid_body` | `native/core/src/dynamics/propagation/request.rs:157` | M3: attach a `RigidBodySpec` for coupled rigid-body propagation (aggregate constructors defer validation for rigid-body states to the service boundary, `:393`-`:406`) |
| `PropagationRequest::with_attitude_commands` | `native/core/src/dynamics/propagation/request.rs:183` | M3: attach a right-continuous `ZohCommandSchedule` (stored behind `Arc`, shared with the prepared dynamics); requires a rigid-body spec whose actuator suite matches the schedule's per-device counts |
| `PropagationRequest::rigid_body` / `attitude_commands` | `native/core/src/dynamics/propagation/request.rs:209` / `:214` | M3 accessors for the attached spec / schedule |
| `PropagationRequest::validate` | `native/core/src/dynamics/propagation/request.rs:432` | Validate dimensions, frames, epochs, maneuvers |
| `PropagationRequest::execution_inputs` | `native/core/src/dynamics/propagation/request.rs:290` | Flatten request into PropagationExecutionInputs |
| `PropagationRequest::frame_origin` | `native/core/src/dynamics/propagation/request.rs:337` | Derive FrameOrigin from model spec |
| `PropagationOptions::new` | `native/core/src/dynamics/propagation/options.rs:21` | Build options with RequestedGrid default, then validate |
| `PropagationOptions::with_output_sampling` | `native/core/src/dynamics/propagation/options.rs:38` | Override output sampling policy |
| `validate_t_eval` | `native/core/src/dynamics/propagation/request.rs:28` | Require >= 2 sorted finite points within cap |
| `validate_direction` | `native/core/src/dynamics/propagation/events.rs:66` | Direction must be -1, 0, or 1 |
| `validate_event_tolerances` | `native/core/src/dynamics/propagation/events.rs:73` | xtol and gtol must be finite and positive |
| `EventLocator::from_native` | `native/core/src/dynamics/propagation/events.rs:90` | Parse event_type string into typed locator |
| `EventLocator::build_event_fn` | `native/core/src/dynamics/propagation/events.rs:124` | Build integration event function with dim check |
| `DiagnosticsOptions::validate` | `native/core/src/dynamics/propagation/diagnostics.rs:26` | Reject zero or oversized max_points |
| `validate_history_budget` | `native/core/src/dynamics/propagation/diagnostics.rs:42` | Reject excessive steps * dim product |
| `collect_requested_accel_diagnostics` | `native/core/src/dynamics/propagation/diagnostics.rs:58` | Sample accel breakdown from integration result |
| `collect_requested_torque_diagnostics` | `native/core/src/dynamics/propagation/diagnostics.rs` | Require prepared rigid-body dynamics and sample the existing fallible atomic torque provider from the same stitched history |

### Internal Types
| Type | Location | Description |
|------|----------|-------------|
| `EnvironmentDemand` | `native/core/src/dynamics/propagation/environment_demand.rs` | Single request-level authority for force-world selection and exact provider requirements |
| `ForceWorldDemand` | `native/core/src/dynamics/propagation/environment_demand.rs` | Distinguishes scenario-owned translational truth from detached explicit/reference truth |
| `SharedPropagationContext` | `native/core/src/dynamics/propagation/shared_context.rs` | Invariant-bearing scenario model specification plus non-optional resolved full environment |
| `SharedPropagationContext::from_scenario_with_requirements` | `native/core/src/dynamics/propagation/shared_context.rs` | Resolve a full scenario force world with additional provider requirements |
| `PropagationContext` | `native/core/src/dynamics/propagation/service.rs` | Preparation aggregate with separate force-environment and provider-world facets |
| `PreparedPropagation` | `native/core/src/dynamics/propagation/service.rs:2319` | Carries y0, t_eval, integrator, event, dynamics, plan |
| `PreparedExecutionPlan` | `native/core/src/dynamics/propagation/service.rs:242` | Ordered list of prepared runtime commands |
| `PreparedRuntimeCommand` | `native/core/src/dynamics/propagation/service.rs:221` | Impulsive or Finite prepared command |
| `PropagationService::prepare_with_shared_context` | `native/core/src/dynamics/propagation/service.rs:323` | Prepare using pre-resolved shared context (batch path) |
| `PropagationService::prepare_validated_with_execution_environment` | `native/core/src/dynamics/propagation/service.rs` | Compile a validated lane against the exact run-scoped force/provider facets selected by its Environment Demand |
| `PropagationService::propagate_registered_model_analysis` | `native/core/src/dynamics/propagation/service.rs:340` | Internal path for registered-model analysis |
| `PropagationRequest::validate_rigid_body` | `native/core/src/dynamics/propagation/request.rs:590` | M3 cross-field validation (runs before dimension checks, `:431`): rigid-body state requires a spec; spec re-validates; state layout must equal the spec layout exactly; coupled-only; two-body/n-body scenarios only; schedule/suite per-device count agreement |
| `coast_rigid_body_segments` | `native/core/src/dynamics/propagation/service.rs:1989` | M3 ZOH tick segmentation: coasts split at every command discontinuity strictly inside `(t_start, t_end)`; renormalizes the flat handoff state's quaternion between segments; stops early on a terminal event |
| `renormalize_rigid_body_handoff` | `native/core/src/dynamics/propagation/service.rs:2058` | Projects the handoff quaternion block back onto the unit sphere via `quat_normalize` (frozen scalar-first Hamilton home); errors on a degenerate norm |
| `PreparedPropagation.attitude_commands` / `rigid_body_layout` | `native/core/src/dynamics/propagation/service.rs:2332` / `:2335` | M3 fields carried to `run_prepared` (`:361`), which routes rigid-body-with-schedule runs into `coast_rigid_body_segments` instead of the command queue |
| `PreparedPropagation::promote_runtime_mass_state` (RigidBody arm) | `native/core/src/dynamics/propagation/service.rs:2432` | Mass-sensitive (drag/SRP) rigid-body propagation requires a `has_mass` layout (mass lives in the flat state; no promotion, structural length checks only) |

### Rigid-Body Propagation (M3)

- **Request surface**: a coupled rigid-body run is a normal scenario-backed
  request over a two-body or n-body scenario whose initial state is
  `SpacecraftState::rigid_body`, plus `with_rigid_body(RigidBodySpec)` and
  optionally `with_attitude_commands(ZohCommandSchedule)`. The aggregate
  constructors deliberately DEFER validation for rigid-body initial states
  (the spec is attached by builders after construction); the service
  boundary re-runs full validation on every request
  (`native/core/src/dynamics/propagation/request.rs:393`-`:406`).
- **Model dimension**: a rigid-body request wraps a 6-dimensional
  translational scenario base; the runtime dimension is the layout's full
  flat dimension (`native/core/src/dynamics/propagation/request.rs:286`).
- **Tick segmentation**: with a schedule attached, `run_prepared` replaces
  the maneuver command queue with `coast_rigid_body_segments`
  (`native/core/src/dynamics/propagation/service.rs:366`-`:398`, `:1989`):
  one coast per ZOH interval, split at every command discontinuity strictly
  inside the open span, so adaptive integrators never step across a command
  discontinuity. A rigid body WITHOUT a schedule coasts through the normal
  path. Exact ZOH semantics via the per-segment hold: the service brackets
  each segment with `ZohCommandSchedule::begin_segment_hold(segment_start)`
  / `end_segment_hold`, so every stage evaluation — including final stages
  evaluated exactly at the segment's closed right endpoint — resolves the
  segment's OWN command (a raw right-continuous lookup would hand those
  endpoint stages the NEXT command, leaving an irreducible ~1e-7 N·m·s
  wheel-momentum artifact per boundary). Each segment's dense-output
  densification floor is proportional to its share of the requested grid
  (capped at the full-grid floor), keeping total rows
  `O(t_eval.len() + 2·segment_count)` instead of
  `O(tick_count × t_eval.len())`; `ZohCommandSchedule::new` additionally
  caps tick counts at `MAX_ZOH_COMMAND_TICKS = 250_000`. Request
  validation rejects schedules whose tick times never intersect the
  closed `t_eval` span (time-base mismatch guard,
  `native/core/src/dynamics/propagation/request.rs`).
- **Quaternion renormalization between coast segments**: the flat handoff
  state's quaternion block is renormalized between segments
  (`renormalize_rigid_body_handoff`,
  `native/core/src/dynamics/propagation/service.rs:2049`, `:2058`); recorded
  trajectory rows are deliberately NOT renormalized in the segment loop.
- **Stitched boundaries and requested-grid resampling**:
  `stitch_integration_segments` replaces each overlapping boundary row with
  the NEXT segment's first row (which starts from the renormalized
  handoff); when segment boundaries densify the output beyond the requested
  grid, the `OutputSampling::RequestedGrid` policy resamples via
  `Trajectory::sample_at_carrying_derivatives`
  (`native/core/src/dynamics/trajectory/mod.rs:1062`; state rows
  bit-identical to `sample_at`): non-rigid-body outputs KEEP their
  derivative columns (K8 — dropping them silently degraded downstream
  comms re-sampling to linear interpolation and invalidated the committed
  C10 comms golden), while rigid-body layouts fall back to the exact
  `Trajectory::sample_at` behavior, which renormalizes rigid-body
  quaternion rows (`native/core/src/dynamics/trajectory/mod.rs:1006`,
  `:1024`, `:1210`) — so every emitted rigid-body quaternion row is
  unit-norm.

## Bindings (PyO3)

### Source Files

- `native/bindings/src/modules/dynamics/propagation.rs`
- `native/bindings/src/types/dynamics/propagation_options.rs`
- `native/bindings/src/types/runtime/result.rs`

### Types
| Binding Type | Location | Maps To |
|--------------|----------|---------|
| `PyPropagationOptions` | `native/bindings/src/types/dynamics/propagation_options.rs:64` | `PropagationOptions` |
| `DiagnosticsConfig` | `native/bindings/src/types/dynamics/propagation_options.rs:15` | `DiagnosticsOptions` |
| `LeibnizErrorInfo` | `native/bindings/src/types/runtime/result.rs:681` | `LeibnizError` |
| `ManeuverOutcome` (binding) | `native/bindings/src/types/runtime/result.rs:22` | `ManeuverOutcome` (core) |
| `ManeuverExecutionReport` (binding) | `native/bindings/src/types/runtime/result.rs:134` | `ManeuverExecutionReport` (core) |
| `PyEventOutcome` | `native/bindings/src/types/runtime/result.rs:189` | `EventOutcome` (core) |
| `PyCacheStats` | `native/bindings/src/types/runtime/result.rs` | Runtime cache observability only; not canonical simulation truth |
| `PyProviderCacheStats` | `native/bindings/src/types/runtime/result.rs` | Runtime provider-cache observability only; not a Simulation Run field |
| `AccelerationDiagnostics` (binding) | `native/bindings/src/types/runtime/result.rs:484` | `AccelDiagnostics` (core) |
| `RigidBodyTorqueDiagnostics` (binding) | `native/bindings/src/types/runtime/result.rs` | `TorqueDiagnostics` (core), including aligned density provenance and shared vector reshaping helpers |
| `TrajectoryQuantities` | `native/bindings/src/types/runtime/result.rs:858` | Derived trajectory quantities |
| `ModelInfo` | `native/bindings/src/types/runtime/result.rs:935` | Dynamics model descriptor |

### Exports
| Function | Location | Description |
|----------|----------|-------------|
| `propagate_typed` / `propagate_batch_typed` | HISTORY — deleted | The direct propagation pyfunctions were retired with the standalone runners (unified-simulation cutover); `register_does_not_export_removed_legacy_names` (`native/bindings/src/modules/dynamics/propagation.rs:254`) pins their absence. Propagation runs execute through the unified `run_simulation` |
| `list_models` | `native/bindings/src/modules/dynamics/propagation.rs:19` | List registered dynamics model descriptors |
| `resample_trajectory` | `native/bindings/src/modules/dynamics/propagation.rs:36` | Interpolate trajectory onto new time grid |
| `trajectory_derived_quantities` | `native/bindings/src/modules/dynamics/propagation.rs:58` | Compute radius, speed, energy, angular momentum |
| `register` | `native/bindings/src/modules/dynamics/propagation.rs:68` | Register the surviving exports plus the shared `MAX_DIAGNOSTIC_POINTS`, compatibility `MAX_ACCEL_DIAGNOSTIC_POINTS`, and integrator/time-grid limits |

## Python API

HISTORY — the `python/src/leibniz/api/dynamics/propagator.py` facade
(`Propagator`, its `PropagationResponse` / batch wrappers,
`IntegratorConfig`, `AccelerationDiagnosticsConfig`) was RETIRED by the
unified-simulation cutover; `python/tests/api/dynamics/test_propagator.py` pins the
retirement, and `python/tests/api/mission/unified_simulation_migration_checklist.md` records
`Simulation.run()` / `run_simulation()` as the only Python execution
surface. Propagation is configured per spacecraft via the `dynamics` block
(`Simulation.add_spacecraft(..., dynamics=...)`) plus the simulation-level
propagation options (integrator at `/spec/simulate/integrator` on the
assess operation). `PropagationDiagnosticsConfig` independently requests
acceleration and rigid-body torque diagnostics; the legacy
`AccelerationDiagnosticsConfig` is a thin acceleration-only adapter.

## Validation Rules

- `t_eval`: at least 2 entries, at most 250,000, strictly increasing, all finite
- Integrator steps: max 10,000,000
- Event direction: must be -1, 0, or 1
- Event tolerances (xtol, gtol): must be finite and positive
- Diagnostics max_points: must be 1..50,000
- Diagnostic history budget: `max_steps * model_dim <= 12,000,000`
- Torque diagnostics require rigid-body truth with at least one configured torque source
- `y0` must be non-empty, all finite, length matches model dimension
- Spacecraft and state validated independently
- Scenario epoch and state epoch must be compatible when both present
- Maneuver plan validated against state layout
- Every finite burn is bounded by the requested propagation end. Fixed burns
  stop at the earlier of their natural end or the request deadline; event and
  depletion searches run only inside that same interval.
- A burn that began but did not satisfy its duration condition by the deadline
  reports `Incomplete`, its partial mass and delta-v contribution, and no
  completion epoch. It is executed, not completed, and does not increment the
  unresolved-trigger count.
- Batch size capped at 100,000
- Rigid-body requests (M3, `native/core/src/dynamics/propagation/request.rs:563`):
  - A rigid-body initial-state layout requires an attached `RigidBodySpec`
    (and attitude commands require a spec with an actuator suite); the spec
    re-validates at the request boundary
  - The initial-state layout must equal the spec layout exactly
  - Coupled layouts only — attitude-only rigid bodies propagate at the
    dynamics layer
  - Scenario dynamics family must be two-body or n-body (cr3bp is
    rotating/nondimensional, hamiltonian has no translational base)
  - The maneuver plan must be empty (the shared translational-only maneuver
    guard rejects rigid-body layouts; `run_prepared` re-guards the ZOH path,
    `native/core/src/dynamics/propagation/service.rs:368`)
  - Attitude-command schedules must agree with the actuator suite per
    device: wheel, magnetorquer, and RCS counts
    (`native/core/src/dynamics/propagation/request.rs:614`-`:638`)
  - Mass-sensitive propagation (drag or SRP) over a rigid-body layout
    requires `has_mass = true` so the mass state lives in the flat state
    (`native/core/src/dynamics/propagation/service.rs:2470`)
- Propagation event locators validate their raw transport values and build an
  opaque `SurfaceEvent` before integration. There is no unchecked event
  builder; wrong dimensions, non-finite targets, non-positive sphere radii,
  and unknown direction codes remain errors.
- Event evaluation and root refinement propagate non-finite values and
  dimension mismatches. `CrossingDirection` is the only direction type in
  the integration loop; integer conversion is confined to validated wire
  boundaries.

## Cross-References

- [scenario.md](../scenario.md) — ScenarioSpec is a required input to PropagationRequest
- [spacecraft.md](../spacecraft.md) — Spacecraft and SpacecraftState are required inputs
- [maneuver.md](../maneuver.md) — ManeuverPlan is optionally attached to requests
- [trajectory.md](../trajectory.md) — Trajectory is the primary output on PropagationResponse
- [context.md](../context.md) — Context supplies runtime capabilities (SPICE, bodies)
- [environment.md](../environment.md) — Environment Demand, scenario force world, Provider World, and run-scoped resolution
- [attitude.md](attitude.md) — `RigidBodySpec`, `ActuatorSuiteSpec`, `ActuatorCommands`, and `ZohCommandSchedule` consumed by the M3 rigid-body path; validation coverage in `validation/VALIDATION_MATRIX.md`, section "Actuators and ZOH Command Segmentation (M3) Native Cases" (in-module tests `native/core/src/dynamics/propagation/tests_actuators_m3.rs`, plus `native/core/tests/rigid_body_layout_audit.rs`)
