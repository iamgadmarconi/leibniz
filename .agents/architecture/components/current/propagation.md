# Propagation — Current State

## Overview

Propagation is the native-core service boundary for executing typed dynamics requests. It owns the request model, validation, environment resolution, maneuver execution, event detection, diagnostics, and batch parallelism. The Python facade is a thin wrapper that delegates to native bindings.

## Native Core

### Source Files

- `native/core/src/dynamics/propagation/mod.rs`
- `native/core/src/dynamics/propagation/request.rs`
- `native/core/src/dynamics/propagation/service.rs`
- `native/core/src/dynamics/propagation/shared_context.rs`
- `native/core/src/dynamics/propagation/batch.rs`
- `native/core/src/dynamics/propagation/options.rs`
- `native/core/src/dynamics/propagation/events.rs`
- `native/core/src/dynamics/propagation/diagnostics.rs`

### Public Types
| Type | Location | Description |
|------|----------|-------------|
| `PropagationRequest` | `native/core/src/dynamics/propagation/request.rs:79` | Canonical scenario-backed propagation request |
| `PropagationResponse` | `native/core/src/dynamics/propagation/service.rs:84` | Single-run result envelope with trajectory and diagnostics |
| `PropagationService` | `native/core/src/dynamics/propagation/service.rs:620` | Stateless service with propagate/prepare/run methods |
| `PropagationOptions` | `native/core/src/dynamics/propagation/options.rs:12` | Holds t_eval, integrator, event, diagnostics, output_sampling |
| `OutputSampling` | `native/core/src/dynamics/propagation/options.rs:5` | Enum: `RequestedGrid` (default) or `RuntimeAcceptedSteps` |
| `NativeEventConfig` | `native/core/src/dynamics/propagation/request.rs:37` | Raw event type/component/value with options |
| `EventLocator` | `native/core/src/dynamics/propagation/events.rs:84` | Resolved event geometry: PlaneCrossing or SphereCrossing |
| `EventOptions` | `native/core/src/dynamics/propagation/events.rs:206` | Direction, terminal flag, xtol, gtol |
| `EventOutcome` | `native/core/src/dynamics/propagation/service.rs:40` | Detected event time, state, edge, and value |
| `NativeEventKind` | `native/core/src/dynamics/propagation/events.rs:18` | Enum: PlaneCrossing, SphereCrossing |
| `NativeEventDescriptor` | `native/core/src/dynamics/propagation/events.rs:8` | Static descriptor for a native event kind |
| `DiagnosticsOptions` | `native/core/src/dynamics/propagation/diagnostics.rs:11` | Accel diagnostics enable flag and max_points |
| `PropagationExecutionInputs` | `native/core/src/dynamics/propagation/request.rs:61` | Flattened y0, t_eval, integrator, event, diagnostics |
| `ManeuverOutcome` | `native/core/src/dynamics/propagation/service.rs:65` | Per-command maneuver result with epochs and delta-v |
| `ManeuverOutcomeKind` | `native/core/src/dynamics/propagation/service.rs:52` | Impulsive or Finite |
| `ManeuverOutcomeStatus` | `native/core/src/dynamics/propagation/service.rs:57` | Executed, Unresolved, or Skipped |
| `ManeuverExecutionReport` | `native/core/src/dynamics/propagation/service.rs:78` | Summary: outcomes list, total delta-v, unresolved count |
| `BatchPropagationService` | `native/core/src/dynamics/propagation/batch.rs:188` | Stateless batch runner using rayon parallelism |
| `BatchPropagationResponse` | `native/core/src/dynamics/propagation/batch.rs:151` | Batch result: per-item results and wall_time_ms |
| `BatchItemResult` | `native/core/src/dynamics/propagation/batch.rs:26` | Ok(PropagationResponse) or Err(LeibnizError) |
| `MAX_BATCH_SIZE` | `native/core/src/dynamics/propagation/batch.rs:19` | 100,000 item cap |
| `MAX_T_EVAL_POINTS` | `native/core/src/dynamics/propagation/request.rs:16` | 250,000 point cap |
| `MAX_INTEGRATOR_STEPS` | `native/core/src/dynamics/propagation/request.rs:17` | 10,000,000 step cap |
| `DEFAULT_ACCEL_DIAGNOSTIC_POINTS` | `native/core/src/dynamics/propagation/diagnostics.rs:6` | 4,000 default |
| `MAX_ACCEL_DIAGNOSTIC_POINTS` | `native/core/src/dynamics/propagation/diagnostics.rs:7` | 50,000 cap |

### Public API
| Function / Method | Location | Description |
|--------------------|----------|-------------|
| `PropagationService::propagate` | `native/core/src/dynamics/propagation/service.rs:623` | Full pipeline: validate, prepare, run |
| `PropagationService::prepare_with_context` | `native/core/src/dynamics/propagation/service.rs:631` | Validate and resolve environment into PreparedPropagation |
| `PropagationService::run` | `native/core/src/dynamics/propagation/service.rs:647` | Execute a PreparedPropagation, return response |
| `PropagationRequest::new` | `native/core/src/dynamics/propagation/request.rs:88` | Build request with empty maneuver plan |
| `PropagationRequest::from_scenario_spec_with_spacecraft_state` | `native/core/src/dynamics/propagation/request.rs:231` | Build request with all parts including maneuver plan |
| `PropagationRequest::with_plan` | `native/core/src/dynamics/propagation/request.rs:103` | Replace default empty maneuver plan |
| `PropagationRequest::with_rigid_body` | `native/core/src/dynamics/propagation/request.rs:152` | M3: attach a `RigidBodySpec` for coupled rigid-body propagation (aggregate constructors defer validation for rigid-body states to the service boundary, `:393`-`:406`) |
| `PropagationRequest::with_attitude_commands` | `native/core/src/dynamics/propagation/request.rs:162` | M3: attach a right-continuous `ZohCommandSchedule` (stored behind `Arc`, shared with the prepared dynamics); requires a rigid-body spec whose actuator suite matches the schedule's per-device counts |
| `PropagationRequest::rigid_body` / `attitude_commands` | `native/core/src/dynamics/propagation/request.rs:188` / `:193` | M3 accessors for the attached spec / schedule |
| `PropagationRequest::validate` | `native/core/src/dynamics/propagation/request.rs:252` | Validate dimensions, frames, epochs, maneuvers |
| `PropagationRequest::execution_inputs` | `native/core/src/dynamics/propagation/request.rs:160` | Flatten request into PropagationExecutionInputs |
| `PropagationRequest::frame_origin` | `native/core/src/dynamics/propagation/request.rs:190` | Derive FrameOrigin from model spec |
| `PropagationOptions::new` | `native/core/src/dynamics/propagation/options.rs:21` | Build options with RequestedGrid default, then validate |
| `PropagationOptions::with_output_sampling` | `native/core/src/dynamics/propagation/options.rs:38` | Override output sampling policy |
| `BatchPropagationService::run_with_parallelism` | `native/core/src/dynamics/propagation/batch.rs:202` | Batch entrypoint with optional thread cap |
| `BatchPropagationResponse::success_count` | `native/core/src/dynamics/propagation/batch.rs:169` | Count of Ok results |
| `BatchPropagationResponse::failure_count` | `native/core/src/dynamics/propagation/batch.rs:174` | Count of Err results |
| `validate_t_eval` | `native/core/src/dynamics/propagation/request.rs:19` | Require >= 2 sorted finite points within cap |
| `validate_direction` | `native/core/src/dynamics/propagation/events.rs:66` | Direction must be -1, 0, or 1 |
| `validate_event_tolerances` | `native/core/src/dynamics/propagation/events.rs:73` | xtol and gtol must be finite and positive |
| `EventLocator::from_native` | `native/core/src/dynamics/propagation/events.rs:90` | Parse event_type string into typed locator |
| `EventLocator::build_event_fn` | `native/core/src/dynamics/propagation/events.rs:124` | Build integration event function with dim check |
| `DiagnosticsOptions::validate` | `native/core/src/dynamics/propagation/diagnostics.rs:26` | Reject zero or oversized max_points |
| `validate_history_budget` | `native/core/src/dynamics/propagation/diagnostics.rs:42` | Reject excessive steps * dim product |
| `collect_requested_accel_diagnostics` | `native/core/src/dynamics/propagation/diagnostics.rs:58` | Sample accel breakdown from integration result |

### Internal Types
| Type | Location | Description |
|------|----------|-------------|
| `SharedPropagationContext` | `native/core/src/dynamics/propagation/shared_context.rs:15` | Enum: ScenarioResolved or ModelOnly |
| `SharedPropagationContext::from_scenario_with_requirements` | `native/core/src/dynamics/propagation/shared_context.rs:55` | Resolve environment for a scenario group |
| `SharedPropagationContext::from_registered_model` | `native/core/src/dynamics/propagation/shared_context.rs:33` | ModelOnly variant from a registered dynamics model |
| `SharedPropagationContext::from_scenario` | `native/core/src/dynamics/propagation/shared_context.rs:42` | Convenience: default requirements |
| `PreparedPropagation` | `native/core/src/dynamics/propagation/service.rs:1435` | Carries y0, t_eval, integrator, event, dynamics, plan |
| `PreparedExecutionPlan` | `native/core/src/dynamics/propagation/service.rs:169` | Ordered list of prepared runtime commands |
| `PreparedRuntimeCommand` | `native/core/src/dynamics/propagation/service.rs:148` | Impulsive or Finite prepared command |
| `PropagationService::prepare_with_shared_context` | `native/core/src/dynamics/propagation/service.rs:639` | Prepare using pre-resolved shared context (batch path) |
| `PropagationService::propagate_registered_model_analysis` | `native/core/src/dynamics/propagation/service.rs:651` | Internal path for registered-model analysis |
| `PropagationRequest::validate_rigid_body` | `native/core/src/dynamics/propagation/request.rs:563` | M3 cross-field validation (runs before dimension checks, `:431`): rigid-body state requires a spec; spec re-validates; state layout must equal the spec layout exactly; coupled-only; two-body/n-body scenarios only; schedule/suite per-device count agreement |
| `coast_rigid_body_segments` | `native/core/src/dynamics/propagation/service.rs:930` | M3 ZOH tick segmentation: coasts split at every command discontinuity strictly inside `(t_start, t_end)`; renormalizes the flat handoff state's quaternion between segments; stops early on a terminal event |
| `renormalize_rigid_body_handoff` | `native/core/src/dynamics/propagation/service.rs:985` | Projects the handoff quaternion block back onto the unit sphere via `quat_normalize` (frozen scalar-first Hamilton home); errors on a degenerate norm |
| `PreparedPropagation.attitude_commands` / `rigid_body_layout` | `native/core/src/dynamics/propagation/service.rs:1232` / `:1235` | M3 fields carried to `run_prepared`, which routes rigid-body-with-schedule runs into `coast_rigid_body_segments` instead of the command queue (`:366`-`:398`) |
| `PreparedPropagation::promote_runtime_mass_state` (RigidBody arm) | `native/core/src/dynamics/propagation/service.rs:1369` | Mass-sensitive (drag/SRP) rigid-body propagation requires a `has_mass` layout (mass lives in the flat state; no promotion, structural length checks only) |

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
  (`native/core/src/dynamics/propagation/service.rs:366`-`:398`, `:930`):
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
  `native/core/src/dynamics/propagation/service.rs:976`, `:985`); recorded
  trajectory rows are deliberately NOT renormalized in the segment loop.
- **Stitched boundaries and requested-grid resampling**:
  `stitch_integration_segments` replaces each overlapping boundary row with
  the NEXT segment's first row (which starts from the renormalized
  handoff); when segment boundaries densify the output beyond the requested
  grid, the `OutputSampling::RequestedGrid` policy resamples via
  `Trajectory::sample_at`, which renormalizes rigid-body quaternion rows
  (`native/core/src/dynamics/trajectory/mod.rs:1002`, `:1020`, `:1171`) —
  so every emitted rigid-body quaternion row is unit-norm.

## Bindings (PyO3)

### Source Files

- `native/bindings/src/modules/dynamics/propagation.rs`
- `native/bindings/src/types/dynamics/propagation_request.rs`
- `native/bindings/src/types/dynamics/propagation_options.rs`
- `native/bindings/src/types/runtime/result.rs`

### Types
| Binding Type | Location | Maps To |
|--------------|----------|---------|
| `PyPropagationRequest` | `native/bindings/src/types/dynamics/propagation_request.rs:18` | `PropagationRequest` |
| `PyPropagationOptions` | `native/bindings/src/types/dynamics/propagation_options.rs:64` | `PropagationOptions` |
| `DiagnosticsConfig` | `native/bindings/src/types/dynamics/propagation_options.rs:15` | `DiagnosticsOptions` |
| `PropagationResponse` (binding) | `native/bindings/src/types/runtime/result.rs:358` | `PropagationResponse` (core) |
| `BatchItemResult` (binding) | `native/bindings/src/types/runtime/result.rs:723` | `BatchItemResult` (core) |
| `BatchPropagationResponse` (binding) | `native/bindings/src/types/runtime/result.rs:774` | `BatchPropagationResponse` (core) |
| `LeibnizErrorInfo` | `native/bindings/src/types/runtime/result.rs:654` | `LeibnizError` |
| `ManeuverOutcome` (binding) | `native/bindings/src/types/runtime/result.rs:14` | `ManeuverOutcome` (core) |
| `ManeuverExecutionReport` (binding) | `native/bindings/src/types/runtime/result.rs:118` | `ManeuverExecutionReport` (core) |
| `PyEventOutcome` | `native/bindings/src/types/runtime/result.rs:171` | `EventOutcome` (core) |
| `PyCacheStats` | `native/bindings/src/types/runtime/result.rs:227` | `CacheStats` |
| `PyProviderCacheStats` | `native/bindings/src/types/runtime/result.rs:308` | `ProviderCacheStats` |
| `AccelerationDiagnostics` (binding) | `native/bindings/src/types/runtime/result.rs:459` | `AccelDiagnostics` (core) |
| `TrajectoryQuantities` | `native/bindings/src/types/runtime/result.rs:827` | Derived trajectory quantities |
| `ModelInfo` | `native/bindings/src/types/runtime/result.rs:901` | Dynamics model descriptor |

### Exports
| Function | Location | Description |
|----------|----------|-------------|
| `propagate_typed` | `native/bindings/src/modules/dynamics/propagation.rs:102` | Single propagation via PropagationService |
| `propagate_batch_typed` | `native/bindings/src/modules/dynamics/propagation.rs:116` | Batch propagation via BatchPropagationService |
| `list_models` | `native/bindings/src/modules/dynamics/propagation.rs:31` | List registered dynamics model descriptors |
| `resample_trajectory` | `native/bindings/src/modules/dynamics/propagation.rs:48` | Interpolate trajectory onto new time grid |
| `trajectory_derived_quantities` | `native/bindings/src/modules/dynamics/propagation.rs:79` | Compute radius, speed, energy, angular momentum |
| `register` | `native/bindings/src/modules/dynamics/propagation.rs:165` | Register all exports on the Python module |

## Python API

### Source Files

- `python/src/leibniz/api/dynamics/propagator.py`

### Classes & Methods
| Class.method | Location | Description |
|--------------|----------|-------------|
| `PropagationResponse.__init__` | `python/src/leibniz/api/dynamics/propagator.py:30` | Wraps native response object |
| `PropagationResponse.trajectory` | `python/src/leibniz/api/dynamics/propagator.py:34` | Trajectory property |
| `PropagationResponse.event` | `python/src/leibniz/api/dynamics/propagator.py:38` | Event outcome property |
| `PropagationResponse.maneuver_report` | `python/src/leibniz/api/dynamics/propagator.py:42` | Maneuver execution report property |
| `PropagationResponse.accel_diagnostics` | `python/src/leibniz/api/dynamics/propagator.py:46` | Acceleration diagnostics property |
| `PropagationResponse.provider_cache_stats` | `python/src/leibniz/api/dynamics/propagator.py:50` | Provider cache stats property |
| `PropagationResponse.egm_cache_stats` | `python/src/leibniz/api/dynamics/propagator.py:54` | EGM cache stats property |
| `PropagationResponse.to_dict` | `python/src/leibniz/api/dynamics/propagator.py:57` | Serialize response to dict |
| `BatchItemResult.__init__` | `python/src/leibniz/api/dynamics/propagator.py:65` | Wraps native batch item |
| `BatchItemResult.is_ok` | `python/src/leibniz/api/dynamics/propagator.py:80` | True if response present |
| `BatchItemResult.is_err` | `python/src/leibniz/api/dynamics/propagator.py:83` | True if error present |
| `BatchPropagationResponse.__init__` | `python/src/leibniz/api/dynamics/propagator.py:91` | Wraps native batch response |
| `BatchPropagationResponse.results` | `python/src/leibniz/api/dynamics/propagator.py:99` | List of BatchItemResult |
| `BatchPropagationResponse.wall_time_ms` | `python/src/leibniz/api/dynamics/propagator.py:103` | Wall-clock time |
| `BatchPropagationResponse.success_count` | `python/src/leibniz/api/dynamics/propagator.py:107` | Number of successful items |
| `BatchPropagationResponse.failure_count` | `python/src/leibniz/api/dynamics/propagator.py:111` | Number of failed items |
| `IntegratorConfig.__init__` | `python/src/leibniz/api/dynamics/propagator.py:118` | Dataclass: method, rtol, atol, max_step, max_steps, order |
| `IntegratorConfig.to_native` | `python/src/leibniz/api/dynamics/propagator.py:141` | Convert to native Integrator |
| `AccelerationDiagnosticsConfig.__init__` | `python/src/leibniz/api/dynamics/propagator.py:155` | Dataclass: enabled, max_points |
| `AccelerationDiagnosticsConfig.to_native` | `python/src/leibniz/api/dynamics/propagator.py:168` | Convert to native DiagnosticsConfig |
| `Propagator.__init__` | `python/src/leibniz/api/dynamics/propagator.py:185` | Accepts optional IntegratorConfig and diagnostics |
| `Propagator.list_models` | `python/src/leibniz/api/dynamics/propagator.py:204` | Static: list registered dynamics models |
| `Propagator.propagate` | `python/src/leibniz/api/dynamics/propagator.py:209` | Single propagation, requires ctx |
| `Propagator.propagate_batch` | `python/src/leibniz/api/dynamics/propagator.py:233` | Batch propagation, requires ctx |
| `Propagator._build_native_request` | `python/src/leibniz/api/dynamics/propagator.py:290` | Internal: build PyPropagationRequest |

## Validation Rules

- `t_eval`: at least 2 entries, at most 250,000, strictly increasing, all finite
- Integrator steps: max 10,000,000
- Event direction: must be -1, 0, or 1
- Event tolerances (xtol, gtol): must be finite and positive
- Diagnostics max_points: must be 1..50,000
- Diagnostic history budget: `max_steps * model_dim <= 12,000,000`
- `y0` must be non-empty, all finite, length matches model dimension
- Spacecraft and state validated independently
- Scenario epoch and state epoch must be compatible when both present
- Maneuver plan validated against state layout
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
    (`native/core/src/dynamics/propagation/service.rs:1369`)

## Cross-References

- [scenario.md](../scenario.md) — ScenarioSpec is a required input to PropagationRequest
- [spacecraft.md](../spacecraft.md) — Spacecraft and SpacecraftState are required inputs
- [maneuver.md](../maneuver.md) — ManeuverPlan is optionally attached to requests
- [trajectory.md](../trajectory.md) — Trajectory is the primary output on PropagationResponse
- [context.md](../context.md) — Context supplies runtime environment (SPICE, bodies)
- [environment.md](../environment.md) — SharedPropagationContext resolves ResolvedEnvironment from Context
- [attitude.md](attitude.md) — `RigidBodySpec`, `ActuatorSuiteSpec`, `ActuatorCommands`, and `ZohCommandSchedule` consumed by the M3 rigid-body path; validation coverage in `validation/VALIDATION_MATRIX.md`, section "Actuators and ZOH Command Segmentation (M3) Native Cases" (public-API tests `native/core/tests/attitude_actuators_m3.rs`, `native/core/tests/rigid_body_layout_audit.rs`)
