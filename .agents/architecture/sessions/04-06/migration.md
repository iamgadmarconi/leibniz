# Propagation Migration Plan

This file is the execution plan for collapsing the current mixed-generation
propagation stack into one typed native-owned path.

This is not another architecture document. It is the delete order, type
introduction order, binding consolidation order, Python thinning order, test
migration order, and gate list.

Authoritative runtime-environment ownership and `Context` behavior are defined
in [context.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/context.md).

## Current-Branch Notes

These branch-specific facts shape the plan:

- The public Python API in `python/leibniz/api/propagator.py` currently calls:
  - `_native.propagate_scenario_batch(...)`
  - `_native.integrate_jit(...)` for `CustomDynamics`
- The legacy binding entry points still exist in
  `native/python/src/bindings/propagation.rs`, but they do not appear to have
  internal Python API callers on this branch.
- The helper names `_build_typed_request`, `_build_perturbations`, and
  `_build_shared_nbody` do not exist on this branch.
- The live Python orchestration equivalents are:
  - `_scenario_to_native(...)`
  - `_spacecraft_to_native(...)`
  - `Propagator.propagate_batch(...)`
  - `Propagator._propagate_custom(...)`
  - `Propagator._build_integrator(...)`
  - `Propagator._build_integrator_native(...)`
- There is strong native-core propagation coverage in:
  - `native/core/src/propagation/request.rs`
  - `native/core/src/propagation/service.rs`
  - `native/core/src/propagation/batch.rs`
- Current core still expects provider bundles on the request path:
  - `PropagationRequest` carries `ProviderBundleSpec`
  - native core converts that into `ProviderRuntimeSet`
  - bindings currently construct those bundles for both typed and scenario
    batch paths
- `native/core/src/propagation/service.rs` already contains a partially landed
  scenario-backed preparation seam using `Context`, but the surrounding stack
  has not converged on that ownership boundary yet
- There is effectively no dedicated propagation binding coverage in
  `native/python/src/bindings/propagation.rs`.
- There do not appear to be repo-local Python API tests under `python/tests/`
  on this branch.
- A repo-wide grep over `python/**/*.py` for the propagation kill-list names
  found direct references only in `python/leibniz/api/propagator.py`.
- `python/leibniz/api/simulation.py` does not call killed bindings directly,
  but it depends on `Propagator.propagate_batch(...)` and therefore is an
  indirect downstream consumer of the propagation migration.
- `python/leibniz/api/planner.py` does not call killed propagation bindings
  directly, but it produces `_native.ImpulsiveBurn` and `_native.EventCondition`
  objects consumed by `Propagator` / `Simulation`, so maneuver-related request
  changes must include planner parity checks.
- `python/leibniz/api/cr3bp.py` uses a separate CR3BP analysis surface and does
  not reference the propagation kill list on this branch.

## Mandatory Downstream Consumer Audit

Before deleting any propagation binding or Python orchestration helper, run a
repo-wide grep for every kill-list symbol across all Python files.

Required audit scope:

- `python/**/*.py`

Required symbol set:

- `integrate_native`
- `integrate_nbody`
- `integrate_native_with_maneuvers`
- `integrate_nbody_with_maneuvers`
- `integrate_batch`
- `integrate_batch_heterogeneous`
- `propagate_scenario_batch`
- `propagate_batch_typed`
- `integrate_jit`
- `parse_burns`
- `parse_batch_request`

This audit is not optional. It must be repeated at the start of each delete
phase because new internal call sites can appear while the branch is in
transition.

### Current-Branch Audit Result

Direct kill-list consumers found by grep:

- [propagator.py](C:/Users/Gad/Documents/Code/Personal/leibniz/python/leibniz/api/propagator.py)
  - `_native.propagate_scenario_batch(...)`
  - `_native.integrate_jit(...)`

Indirect downstream consumers that must still be checked during migration:

- [simulation.py](C:/Users/Gad/Documents/Code/Personal/leibniz/python/leibniz/api/simulation.py)
  - depends on `Propagator.propagate_batch(...)`
  - consumes `Planner.burns`
- [planner.py](C:/Users/Gad/Documents/Code/Personal/leibniz/python/leibniz/api/planner.py)
  - emits `_native.ImpulsiveBurn`
  - emits `_native.EventCondition`
  - will be affected by maneuver payload migration even though it does not call
    the killed propagation bindings directly
- [results.py](C:/Users/Gad/Documents/Code/Personal/leibniz/python/leibniz/api/results.py)
  - does not call the killed bindings directly
  - wraps `_native.Trajectory` and will need parity checks when propagation
    response/trajectory APIs change
- [frames.py](C:/Users/Gad/Documents/Code/Personal/leibniz/python/leibniz/api/frames.py)
  - does not call the killed bindings directly
  - consumes `_native.Trajectory`, so it is part of regression verification for
    result-shape changes
- [cr3bp.py](C:/Users/Gad/Documents/Code/Personal/leibniz/python/leibniz/api/cr3bp.py)
  - no direct dependency on the propagation kill list on this branch

The plan below must preserve both:

- direct call-site safety
- indirect downstream behavior through `Simulation`, planner-produced burns, and
  trajectory consumers

## 1. Kill List

Delete means delete. No compatibility shim beyond the phase explicitly named
below.

### 1.1 Binding Entry Points

| Delete item | Current file | Delete in | Replacement | What must move first |
| --- | --- | --- | --- | --- |
| `integrate_native` | `native/python/src/bindings/propagation.rs` | Phase 4 | `propagate_batch_typed([request], ctx, max_threads=None)` via Python `Propagator.propagate()` | `PyPropagationRequest` must be request-centric, `PropagationService::propagate(request, ctx)` must exist, single-item typed path must be tested |
| `integrate_nbody` | `native/python/src/bindings/propagation.rs` | Phase 4 | Same typed request path; n-body is expressed through `ScenarioSpec.dynamics` | `ScenarioSpec` must own body set + epoch, `Context::resolve_environment(...)` or equivalent core resolver must be wired through `PropagationService::prepare`, typed n-body parity tests must exist |
| `integrate_native_with_maneuvers` | `native/python/src/bindings/propagation.rs` | Phase 4 | Same typed request path with typed impulsive burns on the request; later `ManeuverPlan` | Typed request path must carry existing typed `ImpulsiveBurn` objects and preserve `resolved_maneuver_epochs` |
| `integrate_nbody_with_maneuvers` | `native/python/src/bindings/propagation.rs` | Phase 4 | Same typed request path with typed impulsive burns on the request; later `ManeuverPlan` | Same as above, plus n-body provider resolution must already be core-owned through `Context` |
| `integrate_batch` | `native/python/src/bindings/propagation.rs` | Phase 4 | `propagate_batch_typed(requests, ctx, max_threads)` | Typed batch path must cover homogeneous batches and preserve `BatchPropagationResult` behavior |
| `integrate_batch_heterogeneous` | `native/python/src/bindings/propagation.rs` | Phase 4 | `propagate_batch_typed(requests, ctx, max_threads)` | `PyPropagationRequest` must support heterogeneous requests without dict parsing; per-item error tests must exist |
| `propagate_scenario_batch` | `native/python/src/bindings/propagation.rs` | Phase 3 | Python `Propagator` constructs `PyPropagationRequest` directly and calls `propagate_batch_typed` | `PyScenarioSpec`, `PySpacecraftSpec`, `PySpacecraftState`, and `PyPropagationOptions` must exist and be consumed by `PyPropagationRequest` |
| `integrate_jit` | `native/python/src/bindings/propagation.rs` | Phase 5A | `propagate_batch_typed` with `ScenarioSpec.dynamics = CustomDynamics` | Custom dynamics must be representable in `ScenarioSpec` / `PyPropagationRequest`; current custom-path Python tests must be migrated first |

### 1.2 Binding-Layer Parsers and Orchestration Helpers

| Delete item | Current file | Delete in | Replacement | What must move first |
| --- | --- | --- | --- | --- |
| `parse_batch_request` | `native/python/src/bindings/propagation.rs` | Phase 4 | No replacement; typed `PyPropagationRequest` becomes the only request input | `integrate_batch_heterogeneous` must already be deleted |
| `parse_burns` | `native/python/src/bindings/propagation.rs` | Phase 4 | No replacement for dict parsing; use typed `ImpulsiveBurn` / later `ManeuverPlan` | All maneuver-capable legacy binding entry points must already be deleted |
| `parse_event_trigger` | `native/python/src/bindings/propagation.rs` | Phase 4 | No replacement for dict parsing; use typed `EventCondition` / later `ManeuverPlan` | `parse_burns` callers must already be gone |
| `ProviderArrays` | `native/python/src/bindings/propagation.rs` | Phase 4 | None | All kwargs/array-based propagation entry points must already be gone |
| `SpiceParams` | `native/python/src/bindings/propagation.rs` | Phase 4 | None | Same as above |
| `EventParams` | `native/python/src/bindings/propagation.rs` | Phase 4 | None | Same as above |
| `DiagParams` | `native/python/src/bindings/propagation.rs` | Phase 4 | None | Same as above |
| `build_provider_bundle(...)` | `native/python/src/bindings/provider_inputs.rs` | Phase 4 | None in bindings; provider resolution moves to native core under `Context::resolve_environment(...)` or equivalent internal core resolver | `PyPropagationRequest::to_core_request()` and `propagate_scenario_batch()` must stop constructing `ProviderBundleSpec`, and core provider-resolution tests must exist |
| `build_nbody_provider_bundle(...)` | `native/python/src/bindings/provider_inputs.rs` | Phase 4 | None in bindings; n-body provider resolution moves to native core under `Context::resolve_environment(...)` or equivalent internal core resolver | Same as above |
| `build_provider_bundle_from_spice(...)` | `native/python/src/bindings/provider_inputs.rs` | Phase 4 | None in bindings; core resolves bodies/providers from `Context::resolve_environment(...)` or equivalent internal core resolver | Same as above |
| `NativeProviderInputs` | `native/python/src/bindings/provider_inputs.rs` | Phase 4 | None | `build_provider_bundle(...)` already deleted |
| `NbodyProviderInputs` | `native/python/src/bindings/provider_inputs.rs` | Phase 4 | None | `build_nbody_provider_bundle(...)` already deleted |

### 1.3 Python Orchestration

The helper names from earlier branch discussion do not exist here. Delete the
live equivalents instead.

| Delete item | Current file | Delete in | Replacement | What must move first |
| --- | --- | --- | --- | --- |
| `_scenario_to_native(...)` | `python/leibniz/api/propagator.py` | Phase 3 | `Scenario.to_native()` or inline `PyScenarioSpec` access inside `PyPropagationRequest` construction | `Scenario` must become a thin builder over `PyScenarioSpec` |
| `_spacecraft_to_native(...)` | `python/leibniz/api/propagator.py` | Phase 3 | `Spacecraft.to_native_spec()` + `Spacecraft.state.to_native()` or direct DTO access inside `PyPropagationRequest` construction | `Spacecraft` must become a thin builder over `PySpacecraftSpec` + `PySpacecraftState` |
| `Propagator._build_integrator(...)` | `python/leibniz/api/propagator.py` | Phase 3 | `PropagationOptions` / `PyPropagationOptions` construction | `PropagationOptions` and `PyPropagationOptions` must exist |
| `Propagator._build_integrator_native(...)` | `python/leibniz/api/propagator.py` | Phase 3 | Same as above | Same as above |
| `Propagator.propagate_batch(...)` orchestration body | `python/leibniz/api/propagator.py` | Phase 3 | Thin DTO construction + `_native.propagate_batch_typed(...)` + result wrapping | Canonical typed binding path must be complete and tested |
| `Propagator._propagate_custom(...)` | `python/leibniz/api/propagator.py` | Phase 5A | Same typed request path with custom dynamics inside `ScenarioSpec.dynamics` | `integrate_jit` must already be removable |

## 2. Type Introduction Sequence

This order is by dependency, not importance.

### Step 1: Introduce `Spacecraft` and `SpacecraftState`

**New Rust types**

- Add native-core `Spacecraft`
- Add native-core `SpacecraftState`
- Keep them minimal at first:
  - physical properties on `Spacecraft`
  - position / velocity / epoch / frame on `SpacecraftState`

**Binding DTO changes**

- Split current `PySpacecraftSpec` responsibilities:
  - keep a DTO for physical properties
  - add a DTO for state
- Do not keep `y0` as the only state transport once this step lands

**Python facade changes**

- `python/leibniz/api/spacecraft.py` continues to expose one `Spacecraft`
  object, but internally it must distinguish:
  - vehicle properties
  - state
- `set_state(...)` becomes a builder for the state DTO, not a raw vector holder

**Unblocks**

- request-centric `PyPropagationRequest`
- typed trajectory point-query materialization later
- moving drag / SRP coupling out of ad hoc `y0 + mass_kg + area_m2 + cd + cr`
  bundles

### Step 2: Introduce `ScenarioSpec`

**New Rust types**

- Add native-core `ScenarioSpec`
- It must own:
  - dynamics variant
  - perturbation specs
  - body set
  - epoch
  - frame

**Binding DTO changes**

- Rework `PyScenarioSpec` so it stops carrying raw perturbation dicts as the
  authoritative payload
- Do not keep `perturbations: Option<PyDict>` as the end state

**Python facade changes**

- `python/leibniz/api/scenario.py` becomes a fluent builder over structured
  scenario data
- Body addition can still validate through `_native.Context().bodies()`, but it
  should store symbolic body ids, not `_native.CelestialBody` objects as the
  authoritative scenario state

**Unblocks**

- moving provider resolution under `Context`
- removing `build_provider_bundle*` from bindings
- deleting `propagate_scenario_batch`

### Step 3: Move Environment Resolution Under `Context`

This is the hard migration step. It is not implied by `ScenarioSpec`; it must
be implemented explicitly.

**New Rust API**

- Add a native-core environment-resolution capability owned by `Context` or a
  context-backed internal resolver called only from core
- The transitional concrete contract should be explicit:

```rust
impl Context<'_> {
    fn resolve_environment(
        &self,
        scenario: &ScenarioSpec,
        t_span: (f64, f64),
    ) -> LeibnizResult<ResolvedEnvironment>;
}
```

- If the final implementation chooses a helper object instead of a method on
  `Context`, that is acceptable, but the ownership rule is fixed:
  - the capability is native-core
  - it uses `Context`
  - bindings do not build provider bundles
- `ResolvedEnvironment` is an internal core type, not a public request/binding
  type
- For n-body, this resolver may internally call
  `build_nbody_ephemeris_from_registry(...)`, but only inside native core
- `PropagationService::prepare(request, ctx)` becomes the sole caller of this
  capability

**Binding DTO changes**

- `PyPropagationRequest::to_core_request()` stops calling:
  - `build_provider_bundle(...)`
  - `build_nbody_provider_bundle(...)`
  - `build_provider_bundle_from_spice(...)`
- `propagate_scenario_batch()` stops pre-building shared n-body ephemeris and
  provider bundles
- DTOs carry only symbolic scenario/body information plus execution inputs

**Provider-type removal**

The provider-bundle vocabulary is removed from the architecture in this step:

- `ProviderBundleSpec` — removed from `PropagationRequest` and all DTOs
- `ProviderKey` — deleted; force-model construction receives typed handles
  from `ResolvedEnvironment`, not keyed lookups
- `ProviderRuntimeSet` — deleted; replaced by `ResolvedEnvironment`
- `SampledVectorProviderSpec` / `SampledRotationProviderSpec` — deleted from
  specs and DTOs; pre-sampling becomes internal to `ResolvedEnvironment`
- `PerturbationDescriptor::required_providers` — deleted; the resolver
  inspects `PerturbationConfig` variants to know what to resolve

What survives:

- `EphemerisProvider` (the runtime interpolating handle) — this is the right
  abstraction at the force-model level
- Pre-sampled position arrays as private data inside `ResolvedEnvironment`
- `Arc<EphemerisProvider>` as fields on concrete force models

The perturbation `build(config, providers: &ProviderRuntimeSet)` signature
becomes `build(config, env: &ResolvedEnvironment)` or receives needed
`Arc<EphemerisProvider>` handles directly as typed arguments.

**Python facade changes**

- No Python code precomputes provider arrays or SPICE-backed provider bundles
- No Python path decides whether the provider source is sampled arrays vs SPICE

**Tests required**

- native-core tests for provider resolution from `ScenarioSpec + Context` for:
  - two-body perturbation cases requiring Sun / central-body providers
  - n-body scenarios requiring shared ephemeris sampling
- parity tests showing typed propagation works without any binding-layer
  provider construction

**Unblocks**

- deleting `provider_inputs.rs` helpers
- deleting provider-array structs in bindings
- deleting `propagate_scenario_batch(...)`
- deleting the explicit-arrays / SPICE fallback generation in bindings

### Step 4: Introduce `PropagationOptions`

**New Rust types**

- Add native-core `PropagationOptions`
- Put integrator, diagnostics, and sampling there

**Binding DTO changes**

- Add `PyPropagationOptions`
- Stop making `Integrator` and `DiagnosticsConfig` the only propagation-method
  carriers

**Python facade changes**

- `Propagator` config objects become thin builders for `PyPropagationOptions`
- The native integrator object is no longer assembled ad hoc in
  `propagator.py`

**Unblocks**

- deleting `_build_integrator(...)`
- deleting `_build_integrator_native(...)`
- moving all execution-method choices into the request path

### Step 5: Redefine `PropagationRequest` as Composition of the Above

**New Rust types**

- Redefine native-core `PropagationRequest` so it is composed from:
  - `Spacecraft`
  - `SpacecraftState`
  - `ScenarioSpec`
  - `PropagationOptions`
  - optional typed impulsive-burn payload for now

**Binding DTO changes**

- Replace the current model-centric `PyPropagationRequest(model, y0, t_eval, ...)`
  shape
- Make `PyPropagationRequest` request-centric
- Current model helper classes (`TwoBodyModel`, `Cr3bpModel`, `NBodyModel`)
  become transitional and should stop being the primary constructor surface

**Python facade changes**

- `Propagator.propagate_batch(...)` builds one `PyPropagationRequest` per item
- No Python code should assemble provider bundles or perturbation configs here

**Unblocks**

- canonical typed batch binding
- legacy binding deletion
- one request shape for both single-item and batch propagation

### Step 6: Add One Core Entry Point

**New Rust API**

- Add `PropagationService::propagate(request, ctx)` that owns the full
  validate-prepare-run sequence:

  ```rust
  pub fn propagate(request: PropagationRequest, ctx: &Context)
      -> LeibnizResult<PropagationResponse>
  {
      let validated = Validatable::validate(request)?;
      let prepared = Self::prepare(validated, ctx)?;
      Self::run(prepared)
  }
  ```

- Keep `prepare(...)` and `run(...)` as public for advanced use, but
  `propagate(...)` becomes the canonical entry point
- Update `BatchPropagationService::run_with_parallelism` to:
  - Accept `ctx` alongside requests
  - Route each item through `PropagationService::propagate(req, ctx)` instead
    of the current inline `Validatable::validate(req).and_then(PropagationService::run)`
  - This eliminates the inconsistency where batch validates internally but
    single-item callers had to validate externally

**Binding DTO changes**

- `propagate_batch_typed(...)` becomes a thin adapter over:
  - `PyPropagationRequest -> PropagationRequest`
  - `BatchPropagationService::run_with_parallelism(requests, ctx, max_threads)`
  - where batch internally calls `PropagationService::propagate(...)`

**Python facade changes**

- `Propagator.propagate(...)` becomes a batch-of-one wrapper
- `Propagator.propagate_batch(...)` becomes:
  - construct requests
  - call native
  - wrap results

**Unblocks**

- deleting `propagate_scenario_batch`
- deleting all kwargs / dict propagation bindings

### Step 7: Add `ManeuverPlan` Later

This is not on the critical path for deleting the old kwargs / dict generation.

**New Rust types**

- Add native-core `ManeuverPlan` only when finite-burn work starts

**Binding DTO changes**

- Add `PyManeuverPlan`
- Move typed impulsive burns off `PySpacecraftSpec`
- Stop carrying maneuver payloads as side data on spacecraft DTOs

**Python facade changes**

- Planner emits `ManeuverPlan`
- Propagator consumes `ManeuverPlan`

**Unblocks**

- finite burns
- one maneuver representation across planning and propagation

## 3. Binding Consolidation Plan

### 3.1 Target Surviving Functions

**Required survivor**

- `propagate_batch_typed(requests, ctx, max_threads=None)`

**Temporary second survivor**

- `integrate_jit(...)`
- Keep this only until custom dynamics is expressible inside the typed request
  path

### 3.2 Target Binding Signature

Python-visible target:

```python
propagate_batch_typed(
    requests: list[PyPropagationRequest],
    ctx: Context,
    max_threads: int | None = None,
) -> BatchPropagationResult
```

Rust-side target:

```rust
#[pyfunction]
#[pyo3(signature = (requests, ctx, max_threads = None))]
fn propagate_batch_typed<'py>(
    py: Python<'py>,
    requests: Vec<PyPropagationRequest>,
    ctx: &PyContext,
    max_threads: Option<usize>,
) -> PyResult<BatchPropagationResult>
```

Single-item propagation does not get a separate binding. Python wraps a
one-element batch.

### 3.3 Function Survival by Phase

| Phase | Functions that remain registered |
| --- | --- |
| Phase 0 | Current full set |
| Phase 1 | Current full set |
| Phase 2 | Current full set plus request-centric `propagate_batch_typed` |
| Phase 3 | `propagate_batch_typed`, `integrate_jit`, non-propagation helpers |
| Phase 4 | `propagate_batch_typed`, `integrate_jit`, non-propagation helpers |
| Phase 5A | `propagate_batch_typed`, non-propagation helpers |

### 3.4 Exact Deletion Order

1. Stop adding new call sites to any binding other than `propagate_batch_typed`
   and temporary `integrate_jit`.
2. Switch `python/leibniz/api/propagator.py` off `propagate_scenario_batch`.
3. Delete `propagate_scenario_batch`.
4. Delete all kwargs / dict / legacy maneuver bindings in one change set.
5. Delete provider-array binding helpers in one change set immediately after no
   binding call path constructs providers.
6. Delete `integrate_jit` only after custom dynamics has a typed request path.

## 4. Python Thinning Plan

### 4.1 `python/leibniz/api/propagator.py`

| Method / helper | Keep? | Final responsibility |
| --- | --- | --- |
| `propagate(...)` | Keep | Batch-of-one wrapper only |
| `propagate_batch(...)` | Keep | Validate list lengths, build `PyPropagationRequest` objects, call `_native.propagate_batch_typed(...)`, wrap results |
| `_scenario_to_native(...)` | Delete | Replaced by `Scenario` DTO access |
| `_spacecraft_to_native(...)` | Delete | Replaced by `Spacecraft` DTO access |
| `_build_integrator(...)` | Delete | Replaced by `PropagationOptions` / `PyPropagationOptions` |
| `_build_integrator_native(...)` | Delete | Replaced by `PropagationOptions` / `PyPropagationOptions` |
| `_propagate_custom(...)` | Delete in Phase 5A | Replaced by canonical typed request path for custom dynamics |
| `list_models()` | Keep | Native pass-through |
| `validate_equations()` | Keep | Native pass-through |

The final body of `propagate_batch(...)` should be structurally boring:

1. validate Python inputs
2. build typed DTOs
3. call native batch binding
4. convert `BatchPropagationResult` into Python `PropagationResult` wrappers

### 4.1A Downstream Propagation Consumers

These files are not themselves part of the binding kill list, but they must be
explicitly checked whenever `propagator.py` changes.

| File | Direct kill-list dependency? | Required migration action |
| --- | --- | --- |
| `python/leibniz/api/simulation.py` | No | Keep `Simulation.run()` passing through the thinned `Propagator` API; add regression tests for planner-attached burns and batch result wrapping |
| `python/leibniz/api/planner.py` | No | Keep planner-produced `_native.ImpulsiveBurn` / `_native.EventCondition` inputs compatible until `ManeuverPlan` replaces them |
| `python/leibniz/api/results.py` | No | Re-run regression checks on `TrajectoryResult` wrappers whenever propagation result payloads change |
| `python/leibniz/api/frames.py` | No | Re-run frame-transform and ground-track checks whenever trajectory payload behavior changes |
| `python/leibniz/api/cr3bp.py` | No | No Phase 4 migration work expected on this branch; only re-audit if new propagation calls are introduced |

### 4.2 `python/leibniz/api/scenario.py`

| Method / helper | Keep? | Final responsibility |
| --- | --- | --- |
| `add_body(...)` / `add_bodies(...)` | Keep | Validate names through context if needed; store symbolic body ids on the builder |
| `set_two_body(...)` / `set_nbody(...)` / `set_cr3bp(...)` / `set_custom(...)` | Keep | Populate typed dynamics data only |
| `add_gravity(...)` / `add_drag(...)` / `add_srp(...)` | Keep | Populate typed perturbation data only |
| direct storage of `_native.CelestialBody` as authoritative scenario state | Delete | Scenario stores symbolic ids / typed DTO fields |
| raw perturbation dicts as authoritative payload | Delete | Scenario builds typed perturbation DTOs |

The file should end as a thin builder over `PyScenarioSpec`.

### 4.3 `python/leibniz/api/spacecraft.py`

| Method / helper | Keep? | Final responsibility |
| --- | --- | --- |
| constructor | Keep | Build physical-property DTO state |
| `set_state(...)` | Keep | Build `PySpacecraftState`, not a raw propagation vector |
| `add_instrument(...)` / `remove_instrument(...)` / `instrument(...)` | Keep | Unchanged; not on the propagation critical path |
| `Satellite` / `StateVector` as authoritative propagation payloads | Delete | Replace with thin wrappers over native DTO intent |

The file should end as a thin builder over:

- `PySpacecraftSpec`
- `PySpacecraftState`

Instruments remain orthogonal and do not block propagation thinning.

## 5. Test Migration Plan

## 5.1 What Exists Today

Current reliable propagation coverage is in native core:

- `native/core/src/propagation/request.rs`
- `native/core/src/propagation/service.rs`
- `native/core/src/propagation/batch.rs`

What is missing today:

- dedicated propagation binding tests in `native/python/src/bindings/propagation.rs`
- repo-local Python API tests for `python/leibniz/api/propagator.py`

This means most of the work here is adding coverage before deletion, not merely
migrating existing tests.

In addition, downstream regression coverage is currently missing for:

- `python/leibniz/api/simulation.py`
- planner-attached burn propagation through `Simulation.run()`
- Python wrappers over `_native.Trajectory` consumers such as
  `results.py` / `frames.py`

## 5.2 Tests to Add Before Deleting Anything

Add binding/API coverage first.

| Add test coverage for | Suggested location | Must exist before |
| --- | --- | --- |
| current Python `Propagator.propagate()` and `propagate_batch()` happy paths | `python/tests/api/test_propagator.py` | Any Python-path thinning |
| current custom-dynamics path (`integrate_jit`) | `python/tests/api/test_propagator.py` | Any change to `_propagate_custom(...)` |
| core environment resolution from `ScenarioSpec + Context` | `native/core/src/propagation/service.rs` tests and/or dedicated provider-resolution tests under `native/core/src/dynamics/providers` | Deleting binding provider helpers |
| n-body shared environment resolution in core | `native/core/src/propagation/service.rs` tests and/or dedicated provider-resolution tests under `native/core/src/dynamics/providers` | Deleting `propagate_scenario_batch` and `build_nbody_provider_bundle(...)` |
| `Simulation.run()` through the thinned propagator path | `python/tests/api/test_simulation.py` | Deleting `propagate_scenario_batch` |
| planner-produced burns flowing through `Simulation.run()` | `python/tests/api/test_simulation.py` | Deleting legacy maneuver-capable bindings |
| trajectory wrapper parity for propagation results | `python/tests/api/test_results.py` | Any propagation response / trajectory wrapper change |
| frame / ground-track parity on propagated trajectories | `python/tests/api/test_frames.py` | Any propagation result or trajectory API change |
| canonical typed batch binding success / item failure | `native/python/src/bindings/propagation.rs` tests or a dedicated native-python integration test file | Deleting `integrate_batch*` |
| `PyPropagationRequest` conversion to core request | `native/python/src/types/propagation_request.rs` tests | Replacing `propagate_scenario_batch` |
| request composition validation for new types | `native/core/src/propagation/request.rs` tests | Redefining `PropagationRequest` |
| `PropagationService::propagate(request, ctx)` wrapper | `native/core/src/propagation/service.rs` tests | Switching bindings to the new entry point |
| batch per-item error behavior with shared context | `native/core/src/propagation/batch.rs` tests | Deleting `integrate_batch_heterogeneous` |

## 5.3 Tests to Delete or Rewrite Per Phase

| Phase | Delete / rewrite | Replacement |
| --- | --- | --- |
| Phase 3 | Any tests that call `propagate_scenario_batch` directly | Tests that call `propagate_batch_typed` through Python `Propagator` |
| Phase 4 | Any tests that call `integrate_native`, `integrate_nbody`, `integrate_native_with_maneuvers`, `integrate_nbody_with_maneuvers`, `integrate_batch`, or `integrate_batch_heterogeneous` | Typed request tests only |
| Phase 4 | Any tests that assert dict / kwargs parser behavior | Typed DTO validation tests |
| Phase 5A | Any tests that call `integrate_jit` directly | Typed custom-dynamics request tests |

## 5.4 Required Negative Coverage

After each delete phase, add one test that asserts the removed binding names are
no longer registered on the module.

Without that, the code can drift back into a mixed-generation state.

## 6. Phasing With Explicit Gates

## Phase 0: Coverage Baseline

**Done when**

- repo-local tests exist for current Python propagation happy paths
- binding-level tests exist for canonical typed batch propagation success and
  per-item failure
- custom dynamics path has at least one explicit test

**Phase 1 cannot start until**

- all of the above is checked in

## Phase 1: Core Domain Types Land

**Scope**

- introduce `Spacecraft`
- introduce `SpacecraftState`
- introduce `ScenarioSpec`
- introduce `PropagationOptions`
- keep legacy/public surfaces alive

**Done when**

- native-core types exist
- binding DTOs exist or are split appropriately
- `PropagationRequest` can be built from those types
- request validation tests cover the new composition shape
- current Python API still passes through existing tests

**Phase 1B cannot start until**

- request composition no longer depends on raw `y0 + t_eval + model + perturbations dict`
  as the only canonical shape

## Phase 1B: Context Takes Over Environment Resolution

**Scope**

- add the explicit native-core environment-resolution capability
- move all SPICE / provider-bundle / shared n-body ephemeris construction out
  of bindings
- route provider resolution through `PropagationService::prepare(..., ctx)`

**Done when**

- `Context::resolve_environment(&ScenarioSpec, t_span)` or an equivalent
  internal core resolver exists and is tested
- `PyPropagationRequest::to_core_request()` no longer constructs
  `ProviderBundleSpec`
- `propagate_scenario_batch()` no longer calls:
  - `build_provider_bundle(...)`
  - `build_nbody_provider_bundle(...)`
  - `build_provider_bundle_from_spice(...)`
  - `build_nbody_ephemeris_from_registry(...)`
- two-body and n-body environment-resolution parity tests pass in native core
- any surviving provider-bundle types are private core implementation detail
  only

**Phase 2 cannot start until**

- no binding code path constructs provider bundles or precomputed n-body
  ephemeris

## Phase 2: Canonical Request Path Lands

**Scope**

- redefine `PyPropagationRequest` around the new core composition
- add `PropagationService::propagate(request, ctx)`
- update batch service to run through that entry point
- make `propagate_batch_typed` the canonical typed binding

**Done when**

- `propagate_batch_typed` can execute two-body, CR3BP, and n-body requests
- the typed request path relies on core provider resolution, not binding-side
  provider construction
- `PropagationService::propagate(request, ctx)` exists and is tested
- `propagate_batch_typed` parity tests pass

**Phase 3 cannot start until**

- there is one complete typed path for every propagation mode used by
  `python/leibniz/api/propagator.py`

## Phase 3: Python API Switches to the Canonical Typed Path

**Scope**

- switch `Propagator.propagate_batch()` to `propagate_batch_typed`
- make `Scenario` a thin builder over `PyScenarioSpec`
- make `Spacecraft` a thin builder over `PySpacecraftSpec` +
  `PySpacecraftState`
- remove Python integrator assembly

**Done when**

- `python/leibniz/api/propagator.py` no longer calls `propagate_scenario_batch`
- `_scenario_to_native(...)` is deleted
- `_spacecraft_to_native(...)` is deleted
- `_build_integrator(...)` is deleted
- `_build_integrator_native(...)` is deleted
- `propagate_scenario_batch` is deleted from bindings and module registration
- Python API tests pass only through the typed batch binding
- repo-wide grep across `python/**/*.py` shows no remaining
  `propagate_scenario_batch` call sites
- `Simulation.run()` regression tests pass on the new path

**Phase 4 cannot start until**

- no repo-internal code path calls `propagate_scenario_batch`

## Phase 4: Legacy Binding Generation Is Removed

**Scope**

- delete the kwargs/dict generation
- delete binding-layer provider-array plumbing
- remove dead exports

**Done when**

- deleted from code and registration:
  - `integrate_native`
  - `integrate_nbody`
  - `integrate_native_with_maneuvers`
  - `integrate_nbody_with_maneuvers`
  - `integrate_batch`
  - `integrate_batch_heterogeneous`
  - `parse_batch_request`
  - `parse_burns`
  - `parse_event_trigger`
  - `ProviderArrays`
  - `SpiceParams`
  - `EventParams`
  - `DiagParams`
  - `build_provider_bundle(...)`
  - `build_nbody_provider_bundle(...)`
  - `build_provider_bundle_from_spice(...)`
- module export test proves those names are absent
- typed request tests cover the same functional surface
- repo-wide grep across `python/**/*.py` shows no remaining references to any
  deleted propagation binding name
- planner-burn and simulation regression tests still pass

**Phase 5A cannot start until**

- no binding code constructs `ProviderBundleSpec` from Python-owned arrays or
  SPICE fallback helpers

## Phase 5A: Custom Dynamics Folds Into the Canonical Path

**Scope**

- move custom symbolic dynamics into `ScenarioSpec.dynamics`
- remove the `integrate_jit` special path from Python API and bindings

**Done when**

- `Propagator._propagate_custom(...)` is deleted
- `integrate_jit` is deleted from bindings and registration
- custom dynamics uses `propagate_batch_typed`
- custom dynamics tests pass on the typed request path

## Phase 5B: ManeuverPlan Lands Later

This phase is explicitly later and does not block Phase 4.

**Scope**

- introduce `ManeuverPlan`
- move burns off spacecraft DTOs
- unify planner output and propagator input

**Done when**

- typed impulsive burns are no longer attached to `PySpacecraftSpec`
- planner outputs `ManeuverPlan`
- propagator consumes `ManeuverPlan`
- finite-burn work can build on the same path

## 7. What This File Does Not Include

This file intentionally does not repeat:

- target type definitions
- pattern vocabulary
- SOTA comparisons
- migration rationale

Those already live in the architecture set and gap analysis.

This file is only the execution sequence.
