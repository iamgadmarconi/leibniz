# Session 00 - Coverage Baseline

## Goal
Repo-local tests cover the current propagation surfaces, and the mandatory delete-phase grep audit is reproducible on this branch.

## Preconditions
- None.

## Scope
- Create `python/tests/api/test_propagator.py`; cover `Propagator.propagate()`, `Propagator.propagate_batch()`, and the current `integrate_jit` custom-dynamics flow.
- Create `python/tests/api/test_simulation.py`; cover `Simulation.run()` with plain propagation and planner-attached burns.
- Create `python/tests/api/test_results.py`; add regression checks for propagated-trajectory result wrappers.
- Create `python/tests/api/test_frames.py`; add regression checks for frame transforms and ground tracks on propagated trajectories.
- Modify `native/python/src/bindings/propagation.rs`; add tests for `propagate_batch_typed` success, per-item failure, and module-export checks that later delete sessions can extend.
- Modify `native/python/src/types/propagation_request.rs`; add tests for the current `PyPropagationRequest -> PropagationRequest` conversion path.

## Constraints
- Do not change propagation behavior, public Python method signatures, or binding registration.
- Do not delete, deprecate, or hide any propagation binding.
- Do not move provider resolution, request composition, or maneuver ownership in this session.

## Acceptance criteria
- `cargo test -p native-python` passes.
- `pytest python/tests/api/test_propagator.py python/tests/api/test_simulation.py python/tests/api/test_results.py python/tests/api/test_frames.py` passes.
- `git grep -n -E "integrate_native|integrate_nbody|integrate_native_with_maneuvers|integrate_nbody_with_maneuvers|integrate_batch|integrate_batch_heterogeneous|propagate_scenario_batch|propagate_batch_typed|integrate_jit|parse_burns|parse_batch_request" -- python` shows direct matches only in `python/leibniz/api/propagator.py`.

## Out of scope
- Introducing `Spacecraft`, `SpacecraftState`, `ScenarioSpec`, or `PropagationOptions`.
- Switching Python off `propagate_scenario_batch`.
- Deleting legacy bindings or provider helper code.

