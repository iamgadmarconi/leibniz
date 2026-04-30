# Session 01 - Batch Environment Sharing

## Goal

`BatchPropagationService` groups requests by compatible `ScenarioSpec`,
resolves `ResolvedEnvironment` once per group, and distributes the shared
environment across items. Heterogeneous batches degenerate to singleton groups
without special-casing.

## Preconditions

- Session 00 (04-09 batch) is complete.
- `resolve_scenario(scenario, t_eval, ctx)` exists in `native/core/src/propagation/service.rs`.
- `PreparedPropagation::from_resolved(request, environment, model_spec)` exists.
- `ResolvedEnvironment` is `pub(crate)` and derives `Clone`.

## Scope

### 1. Add structural equality to `ScenarioSpec`

Batch grouping requires determining which requests share a compatible scenario.
Two scenarios are compatible when they would produce the same
`ResolvedEnvironment` for the same time span.

- Modify `native/core/src/scenario.rs`; derive or implement `PartialEq` and `Eq` on `ScenarioSpec`, `DynamicsSpec`, `PerturbationSpec`, and their contained types (`GravityPerturbationSpec`, `DragPerturbationSpec`, `SrpPerturbationSpec`, `GravityModel`, `BodyId`).
- Do not implement `Hash` — grouping will use sequential partitioning, not a hash map, since batch sizes are bounded by `MAX_BATCH_SIZE` and scenarios are typically uniform or near-uniform.
- Add tests confirming that two identically constructed scenarios are equal and that a single field difference makes them unequal.

### 2. Add time-span compatibility check

Two requests are group-compatible when they share the same `ScenarioSpec` and
their `t_eval` spans overlap sufficiently that a single pre-sampled environment
covers both. The simplest correct rule: same scenario and the union
`[min(t0), max(tf)]` is used as the resolution span.

- Create a helper in `native/core/src/propagation/batch.rs`:
  ```rust
  struct ScenarioGroup {
      scenario: ScenarioSpec,
      t_span: [f64; 2],
      indices: Vec<usize>,
  }
  ```
- Add `fn partition_by_scenario(requests: &[PropagationRequest]) -> Vec<ScenarioGroup>` that groups requests by equal `ScenarioSpec`, computes the union time span per group, and records original indices for order preservation. Non-scenario requests (`PropagationModel::Spec`, `PropagationModel::Custom`) each form a singleton group.

### 3. Implement shared-environment batch pipeline

Per
[propagation.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/propagation.md)
Section D.2c and
[environment.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/environment.md)
Section B.6, the batch service should resolve once per group and bind per-item
spacecraft/state/options on top.

- Modify `native/core/src/propagation/batch.rs`, `run_with_context_inner`:
  - Call `partition_by_scenario` to form groups.
  - For each group with a scenario: call `resolve_scenario(scenario, t_span, ctx)` once.
  - For each item in the group: call `PreparedPropagation::from_resolved(request, environment.clone(), model_spec.clone())`.
  - For singleton non-scenario groups: fall through to the existing `PropagationService::propagate(request, ctx)` path.
  - Preserve input order: scatter results back by original index.
  - Preserve per-item error isolation: if environment resolution fails for a group, every item in that group gets `BatchItemResult::Err(e.clone())`.
- Rayon parallelism applies at the item level within and across groups, not at the group level.

### 4. Tests

- Add test in `native/core/src/propagation/batch.rs`: batch of N requests with the same two-body scenario calls `resolve_environment` once (verify via a counting wrapper or by confirming identical `ProviderCacheStats` across items).
- Add test: batch of requests with two distinct scenarios produces two groups, each resolved independently.
- Add test: mixed batch of scenario-backed and spec-backed requests handles both paths.
- Add test: if one group's resolution fails, only that group's items are `Err`; the other group succeeds.
- Existing batch tests must continue to pass unchanged.

## Constraints

- Do not change Python API or public binding signatures.
- Do not change `PropagationService::propagate` or `PreparedPropagation::from_request_inner` — the single-item path is unchanged.
- Do not implement `Hash` on `ScenarioSpec` unless sequential partitioning proves insufficient.
- Do not change `ResolvedEnvironment` internals or visibility (already `pub(crate)` from Session 00).
- Preserve input order and per-item error isolation.

## Acceptance criteria

- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `pytest python/tests/` passes.
- `git grep -n "PartialEq" -- native/core/src/scenario.rs` returns matches on `ScenarioSpec`, `DynamicsSpec`, and `PerturbationSpec` derives.
- `git grep -n "fn partition_by_scenario" -- native/core/src/propagation/batch.rs` returns one match.
- `git grep -n "resolve_scenario" -- native/core/src/propagation/batch.rs` returns at least one match.
- `git grep -n "from_resolved" -- native/core/src/propagation/batch.rs` returns at least one match.
- A test exists that verifies shared environment resolution across batch items with the same scenario.
- A test exists that verifies per-group error isolation.
- Existing batch tests pass without modification.

## Out of scope

- `Hash` on `ScenarioSpec`.
- Cross-group parallelism optimizations (group-level task scheduling).
- Batch performance benchmarks or profiling.
- Python-level batch API changes.
- Shared-environment metrics or observability.
