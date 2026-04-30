# Session 07 - Custom Dynamics Typed Path

## Goal
Custom symbolic dynamics uses the same typed request path as every other propagation mode, and `integrate_jit` plus `_propagate_custom(...)` are removed.

## Preconditions
- Sessions 00 through 06 are complete.
- Typed propagation already owns scenario/state/options/provider preparation for two-body, CR3BP, and n-body modes.

## Scope
- Modify `native/core/src/scenario.rs`; add the custom-dynamics variant needed by `ScenarioSpec.dynamics`.
- Modify `native/core/src/propagation/request.rs` and `native/core/src/propagation/service.rs`; prepare and run custom dynamics through the regular request/service pipeline.
- Modify `native/python/src/types/scenario_spec.rs`; encode custom dynamics on `PyScenarioSpec`.
- Modify `native/python/src/types/propagation_request.rs`; build custom-dynamics requests without a special-case binding entrypoint.
- Modify `native/python/src/bindings/propagation.rs`; delete `integrate_jit` and its module registration.
- Modify `python/leibniz/api/propagator.py`; delete `_propagate_custom(...)` and route custom dynamics through normal `propagate_batch()` request creation.
- Modify `python/tests/api/test_propagator.py`; migrate custom-dynamics coverage to the typed path.

## Constraints
- Keep public `Scenario.set_custom(...)` and `Propagator` method signatures stable.
- Do not introduce `ManeuverPlan` in this session.
- Do not mix planner/propagator maneuver payload work into this session.

## Acceptance criteria
- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `pytest python/tests/api/test_propagator.py` passes.
- `git grep -n "integrate_jit" -- native/python/src python/leibniz/api/propagator.py` returns no matches.
- `git grep -n "_propagate_custom" -- python/leibniz/api/propagator.py` returns no matches.

## Out of scope
- Maneuver-plan integration.
- Planner refactor beyond what custom dynamics needs to keep tests passing.
- Legacy planning dict cleanup.
