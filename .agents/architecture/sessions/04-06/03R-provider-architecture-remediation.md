# Session 03R - Provider Architecture Remediation

## Goal
The provider-bundle vocabulary (`ProviderBundleSpec`, `ProviderKey`,
`ProviderRuntimeSet`, `PerturbationDescriptor::required_providers`) is
removed from the codebase. Force models receive resolved
`Arc<EphemerisProvider>` handles from a `ResolvedEnvironment` that separates
dynamics data from perturbation environment. Perturbation resolution no
longer dispatches on dynamics variant.

## Background
Sessions 0-4 landed the typed request path, `PropagationService::propagate`,
and `Context`-backed provider resolution. But the provider-bundle types
survived as intermediaries: `resolve_providers` returns `ProviderResolution
{ providers: ProviderBundleSpec, ... }`, and perturbation builders still
receive `&ProviderRuntimeSet` keyed by `ProviderKey`. This session finishes
what Session 03 specified in the updated architecture specs.

## Preconditions
- Sessions 00 through 04 are complete.
- `PropagationService::propagate(request, ctx)` exists.
- `Context::resolve_providers(scenario, t_eval)` exists.
- `resolve_providers(scenario, t_eval, ctx)` exists in `resolution.rs`.

## Scope

### 1. Introduce `ResolvedEnvironment`

Create `ResolvedEnvironment` as an internal core type that separates two
concerns:

**Dynamics data** (varies by `DynamicsSpec`):
- TwoBody: `mu` only
- NBody: `NBodyEphemerisData` (third_body_positions, mus, sample_times)
- CR3BP: mass ratio

**Perturbation environment** (uniform, does not dispatch on dynamics variant):
- `Option<Arc<EphemerisProvider>>` for sun
- `Option<Arc<EphemerisProvider>>` for central body
- Optional rotation handle for central body
- Resolved body constants

The perturbation environment branch inspects `ScenarioSpec.perturbations` to
determine what handles to build. It does not check `DynamicsSpec`.

For n-body scenarios, perturbation handles may be extracted from the same
`NBodyEphemerisData` used by the dynamics model. This is a sharing
optimization inside `ResolvedEnvironment`, not a coupling.

**File:** new type in `native/core/src/dynamics/providers/resolution.rs` or
a new `native/core/src/propagation/environment.rs`.

### 2. Replace `resolve_providers` with `resolve_environment`

Modify `resolution.rs`:
- Rename `resolve_providers` to `resolve_environment` (or equivalent).
- Return `ResolvedEnvironment` instead of `ProviderResolution`.
- Delete `resolve_twobody_providers` and `resolve_nbody_providers` as
  separate functions. Dynamics data resolution dispatches on `DynamicsSpec`.
  Perturbation environment resolution is one uniform path.
- `query_sun_providers` and `extract_sun_providers` are replaced by the
  uniform perturbation resolver.

Update `Context::resolve_providers` wrapper to match.

### 3. Change perturbation build signatures

For each perturbation type (`srp.rs`, `drag.rs`, `gravity.rs`,
`gravity_egm2008.rs`):
- Change `build(config, providers: &ProviderRuntimeSet)` to
  `build(config, env: &ResolvedEnvironment)`.
- Perturbation builders call typed methods on `ResolvedEnvironment`
  (e.g. `env.sun_provider()`, `env.central_body_provider()`,
  `env.central_body_rotation()`) instead of keyed lookups via
  `providers.vector(ProviderKey::Sun)`.

### 4. Delete provider-bundle types

- Delete `ProviderKey` enum from `registry.rs`.
- Delete `ProviderRuntimeSet` from `runtime.rs`.
- Delete `ProviderBundleSpec` from `spec.rs` (or wherever it lives).
- Delete `SampledVectorProviderSpec` from `spec.rs` if no longer needed
  (pre-sampling data moves inside `ResolvedEnvironment`).
- Delete `PerturbationDescriptor::required_providers` field from
  `registry.rs`.
- Delete `build_many`'s dependency on `ProviderRuntimeSet` — it should
  accept `&ResolvedEnvironment`.

### 5. Remove `ProviderBundleSpec` from `PropagationRequest`

- Remove `providers: ProviderBundleSpec` field from `PropagationRequest`.
- `PropagationService::prepare_with_context` builds `ResolvedEnvironment`
  internally and passes it to perturbation/dynamics builders.
- The old `PropagationService::prepare(request)` (without ctx) should be
  removed or restricted to perturbation-free requests only.

### 6. Remove the `ctx: Option` split in batch

- `BatchPropagationService::run_with_parallelism` currently has an
  `if let Some(ctx)` branch. Remove the `None` fallback. `ctx` should be
  required (non-optional) since all propagation goes through
  `propagate(request, ctx)`.
- Delete `BatchPropagationService::run(requests)` (no-ctx variant) or make
  it require a ctx parameter.

### 7. Update `PropagationService` entry points

After this session, the service surface should be:

```rust
// Canonical single-item entry point
PropagationService::propagate(request, ctx) -> LeibnizResult<PropagationResponse>

// Advanced use (inspect/cache prepared form)
PropagationService::prepare_with_context(request, ctx) -> LeibnizResult<PreparedPropagation>
PropagationService::run(prepared) -> LeibnizResult<PropagationResponse>

// Deleted or restricted:
// PropagationService::prepare(request) [no ctx] — remove or gate behind no-perturbation check
```

## What survives
- `EphemerisProvider` — the runtime interpolating handle.
- `Arc<EphemerisProvider>` as fields on concrete force model structs.
- `NBodyEphemerisData` and `build_nbody_ephemeris_from_registry` — called
  internally by the environment resolver.
- Pre-sampled position arrays as private data inside `ResolvedEnvironment`.

## Constraints
- Do not change Python API or public binding signatures.
- Do not delete legacy bindings (that's Session 06).
- Do not switch Python off `propagate_scenario_batch` (that's Session 05).
- Legacy binding paths that still construct `ProviderBundleSpec` may need a
  temporary bridge (e.g. `ResolvedEnvironment::from_legacy_bundle`) until
  they are deleted in Session 06. Keep that bridge minimal and clearly marked.

## Acceptance criteria
- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `pytest python/tests/` passes.
- `git grep -n "ProviderBundleSpec" -- native/core/src/propagation/request.rs` returns no matches.
- `git grep -n "ProviderKey" -- native/core/src/dynamics/perturbations/` returns no matches.
- `git grep -n "ProviderRuntimeSet" -- native/core/src/dynamics/perturbations/` returns no matches.
- `git grep -n "required_providers" -- native/core/src/dynamics/perturbations/registry.rs` returns no matches.
- `git grep -n "resolve_twobody_providers\|resolve_nbody_providers" -- native/core/src/` returns no matches.
- `git grep -n "ResolvedEnvironment" -- native/core/src/` returns matches in the new path.
- `git grep -n "fn propagate(" -- native/core/src/propagation/service.rs` returns the ctx-taking entry point.
- `git grep -rn "ctx: Option" -- native/core/src/propagation/batch.rs` returns no matches.

## Out of scope
- Switching Python API (Session 05).
- Deleting legacy bindings (Session 06).
- Custom dynamics (Session 07).
- ManeuverPlan (Session 08).
- Shared-environment batch grouping (future optimization).
