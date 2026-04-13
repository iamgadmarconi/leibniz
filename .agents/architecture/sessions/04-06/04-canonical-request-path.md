# Session 04 - Canonical Request Path

## Goal
`propagate_batch_typed` is the complete typed path for two-body, CR3BP, and
n-body propagation. There is exactly one validate-prepare-run pipeline:
`PropagationService::propagate(request, ctx)`. Batch execution calls it
per-item instead of inlining its own validate+run sequence.

## Preconditions
- Sessions 00 through 03 are complete.
- No binding code path still constructs provider bundles or shared n-body ephemeris.

## Scope
- Modify `native/core/src/propagation/request.rs`; make `PropagationRequest` a
  composition of `Spacecraft`, `SpacecraftState`, `ScenarioSpec`,
  `PropagationOptions`, and the temporary typed impulsive-burn payload.
- Modify `native/core/src/propagation/service.rs`:
  - Add `PropagationService::propagate(request, ctx)` that owns the full
    validate-prepare-run sequence internally.
  - Keep `prepare(...)` and `run(...)` as public for advanced use.
  - `propagate(...)` is the canonical entry point — all other callers
    (batch, bindings) go through it.
- Modify `native/core/src/propagation/batch.rs`:
  - Add `ctx` parameter to `BatchPropagationService::run_with_parallelism`.
  - Replace the inline `Validatable::validate(req).and_then(PropagationService::run)`
    closure with a call to `PropagationService::propagate(req, ctx)`.
  - This eliminates the current inconsistency where batch validates internally
    but single-item callers had to validate externally before calling `run()`.
  - Preserve input order and per-item error isolation.
- Modify `native/core/src/propagation/mod.rs`; export the new service surface.
- Modify `native/python/src/types/propagation_request.rs`; make
  `PyPropagationRequest` request-centric instead of model-plus-raw-vector-centric.
- Modify `native/python/src/bindings/propagation.rs`; make
  `propagate_batch_typed(requests, ctx, max_threads)` the typed adapter over
  the new request/service flow.
- Tests in `request.rs`, `service.rs`, `batch.rs`, and binding-level; cover
  two-body, CR3BP, n-body, batch success, and per-item failure.

## Constraints
- Keep `propagate_scenario_batch` and the legacy kwargs/dict bindings registered for now.
- Keep `integrate_jit` alive for custom dynamics until the custom-dynamics session.
- Do not change public Python API behavior in this session.
- Do not implement shared-environment batch grouping in this session.

## Acceptance criteria
- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `pytest python/tests/api/test_propagator.py` passes.
- `git grep -n "pub fn propagate(" -- native/core/src/propagation/service.rs` returns the new request-plus-context entrypoint.
- `git grep -n "Validatable::validate" -- native/core/src/propagation/batch.rs` returns no matches (batch no longer inlines validate+run).
- `git grep -n "pub(crate) model:" -- native/python/src/types/propagation_request.rs` returns no matches.
- `git grep -n "pub(crate) y0:" -- native/python/src/types/propagation_request.rs` returns no matches.

## Out of scope
- Switching Python off `propagate_scenario_batch`.
- Deleting legacy bindings.
- Custom dynamics migration.
- Maneuver-plan rollout.
- Shared-environment batch grouping (future optimization).

