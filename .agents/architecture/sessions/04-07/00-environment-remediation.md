# Session 00 - Environment Remediation

## Goal

Close the remaining gaps between the current `ResolvedEnvironment`
implementation and the target architecture in
[environment.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/environment.md):
tighten visibility, fix accessor ergonomics, eliminate the redundant dynamics
dispatch in preparation, and extract a resolution seam for future batch
sharing.

## Background

Session 03R introduced `ResolvedEnvironment` with the two-concern separation
and deleted the provider-bundle vocabulary. The structural migration landed
correctly. An audit against environment.md found five gaps: `pub` visibility
instead of `pub(crate)`, `Arc`-cloning accessors instead of `&Arc` references,
a second `DynamicsSpec` dispatch in `from_request_inner` that rebuilds
`ModelSpec` from environment fields, a semantically vacant `empty()` /
`Default` path, and no batch sharing seam.

## Preconditions

- Sessions 00 through 08 (04-08 batch) are complete.
- `cargo test -p native-core` passes on current branch.
- `cargo test -p native-python` passes on current branch.
- `ResolvedEnvironment` exists in `native/core/src/dynamics/providers/resolution.rs` with the two-concern split.
- Perturbation builders receive `&ResolvedEnvironment`.
- Provider-bundle types (`ProviderBundleSpec`, `ProviderKey`, `ProviderRuntimeSet`) are deleted.

## Scope

### 1. Tighten visibility to `pub(crate)`

Per environment.md Section B.5, `ResolvedEnvironment` is core-internal and
never crosses the Python/Rust boundary.

- Modify `native/core/src/dynamics/providers/resolution.rs`; change `pub struct ResolvedEnvironment` to `pub(crate) struct`, `pub enum ResolvedDynamicsData` to `pub(crate) enum`, all `pub fn` accessors on `ResolvedEnvironment` to `pub(crate) fn`, and `pub fn resolve_environment(...)` to `pub(crate) fn`.
- Modify `native/core/src/dynamics/providers/mod.rs`; change `pub use resolution::{...}` to `pub(crate) use resolution::{...}`.
- Fix any resulting compilation errors in other crates. If binding or Python crates reference `ResolvedEnvironment` directly, that reference is itself a violation — remove it.

### 2. Return `&Arc` references from accessors

Per environment.md Section B.4, accessors should return borrowed references to
avoid unnecessary refcount traffic on integration hot paths.

- Modify `native/core/src/dynamics/providers/resolution.rs`; change `sun_provider()` to return `Option<&Arc<EphemerisProvider>>` (was `Option<Arc<...>>` via `.clone()`), and same for `central_body_provider()` and `central_body_rotation()`.
- Modify `native/core/src/dynamics/perturbations/srp.rs`, `drag.rs`, `gravity.rs`, `gravity_egm2008.rs`; update each perturbation builder to `.clone()` only at the point where it takes ownership of the `Arc`, not on every access.

### 3. Add `ModelSpec` extraction to `ResolvedDynamicsData`

Per environment.md Sections B.1 and B.6, the environment owns resolved
dynamics data and should produce the `ModelSpec` directly, without the caller
re-dispatching on `DynamicsSpec`.

- Modify `native/core/src/dynamics/providers/resolution.rs`; add `ResolvedDynamicsData::to_model_spec(&self) -> LeibnizResult<ModelSpec>` that converts each variant (`TwoBody`, `NBody`, `Cr3bp`) into the corresponding `ModelSpec`, and returns an error for `None`.
- Modify `native/core/src/propagation/service.rs`, `PreparedPropagation::from_request_inner`; replace the nested `match &scenario.dynamics` block under the `PropagationModel::Scenario` branch with a call to `environment.dynamics().to_model_spec()`. Remove the direct calls to `scenario.to_model_spec()` and `build_n_body_model_spec(...)` for the scenario path. The `DynamicsSpec::Custom` branch remains separate.

### 4. Replace `empty()` / `Default` with explicit `unresolved()`

The `None` variant and `Default` derive exist for non-scenario paths. Make the
intent explicit rather than hiding it behind `Default`.

- Modify `native/core/src/dynamics/providers/resolution.rs`; remove `#[derive(Default)]` from `ResolvedDynamicsData` and `ResolvedEnvironment`, remove `ResolvedEnvironment::empty()`, and add `ResolvedEnvironment::unresolved() -> Self` to signal "no scenario was resolved".
- Modify `native/core/src/propagation/service.rs`; update the two call sites that use `ResolvedEnvironment::empty()` (`PropagationModel::Spec` and `PropagationModel::Custom` branches) to use `ResolvedEnvironment::unresolved()`.

### 5. Extract `resolve_scenario` seam

Per
[propagation.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/propagation.md)
Section D.2c and environment.md Section B.6, batch execution should resolve
environment once per scenario group. This step introduces the structural seam
without full grouping logic.

- Modify `native/core/src/propagation/service.rs`; extract environment resolution plus `ModelSpec` extraction from `from_request_inner` into a standalone `resolve_scenario(scenario, t_eval, ctx) -> LeibnizResult<(ResolvedEnvironment, ModelSpec)>` function.
- Add `PreparedPropagation::from_resolved(request, environment, model_spec) -> LeibnizResult<Self>` as a `pub(crate)` entry point that accepts a pre-resolved environment, enabling future batch sharing.
- Verify `from_request_inner` calls `resolve_scenario` for the scenario path and `from_resolved` internally.

## Constraints

- Do not change Python API or public binding signatures.
- Do not implement full batch grouping or `ScenarioSpec` equality/hashing.
- Do not change `EphemerisProvider`, `RotationProvider`, or `NBodyEphemerisData` internals.
- Do not change `DynamicsService::prepare` or perturbation trait signatures.
- Keep `PropagationService::prepare(request)` (no-ctx path) functional for non-scenario use cases.

## Acceptance criteria

- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `pytest python/tests/` passes.
- `git grep -n "pub struct ResolvedEnvironment" -- native/core/src/` returns no matches (should be `pub(crate) struct`).
- `git grep -n "pub enum ResolvedDynamicsData" -- native/core/src/` returns no matches (should be `pub(crate) enum`).
- `git grep -n "pub use resolution" -- native/core/src/dynamics/providers/mod.rs` returns no matches (should be `pub(crate) use`).
- `git grep -n "\.clone()" -- native/core/src/dynamics/providers/resolution.rs` does not appear in `sun_provider`, `central_body_provider`, or `central_body_rotation` method bodies.
- `git grep -n "scenario.to_model_spec\|build_n_body_model_spec" -- native/core/src/propagation/service.rs` returns no matches in the scenario preparation path.
- `git grep -n "fn to_model_spec" -- native/core/src/dynamics/providers/resolution.rs` returns one match.
- `git grep -n "empty()" -- native/core/src/dynamics/providers/resolution.rs` returns no matches.
- `git grep -n "fn unresolved" -- native/core/src/dynamics/providers/resolution.rs` returns one match.
- `git grep -n "fn resolve_scenario" -- native/core/src/propagation/service.rs` returns one match.
- `git grep -n "fn from_resolved" -- native/core/src/propagation/service.rs` returns one match.

## Out of scope

- Full batch grouping by compatible `ScenarioSpec` (Session 01).
- `ScenarioSpec` equality/hashing for batch partitioning (Session 01).
- Batch performance benchmarks.
- Changing `EphemerisProvider` interpolation strategy.
