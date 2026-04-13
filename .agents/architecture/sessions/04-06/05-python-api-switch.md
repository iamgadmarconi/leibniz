# Session 05 - Python API Switch

## Goal
The public Python propagation API builds typed requests directly, and no repo-internal Python code calls `propagate_scenario_batch` anymore.

## Preconditions
- Sessions 00 through 04 and 03R are complete.
- Provider-bundle types are removed from core; `ResolvedEnvironment` is the
  sole internal environment backend.
- `propagate_batch_typed` covers every propagation mode used by `python/leibniz/api/propagator.py` except the still-separate custom-dynamics flow.

## Scope
- Modify `python/leibniz/api/propagator.py`; delete `_scenario_to_native(...)`, `_spacecraft_to_native(...)`, `_build_integrator(...)`, and `_build_integrator_native(...)`, build `PyPropagationRequest` plus `PyPropagationOptions` directly, and keep `propagate(...)` as a batch-of-one wrapper.
- Modify `python/leibniz/api/scenario.py`; expose only the typed data needed for request construction.
- Modify `python/leibniz/api/spacecraft.py`; expose only the typed data needed for request construction.
- Modify `python/leibniz/api/simulation.py`; keep `Simulation.run()` working through the typed request path and preserve planner-produced burn propagation.
- Modify `native/python/src/bindings/propagation.rs`; delete `propagate_scenario_batch` and its module registration.
- Modify `python/tests/api/test_propagator.py`, `python/tests/api/test_simulation.py`, `python/tests/api/test_results.py`, and `python/tests/api/test_frames.py`; update coverage to run only through the typed batch binding.

## Constraints
- Keep public `Propagator.propagate()` and `Propagator.propagate_batch()` signatures stable.
- Keep `integrate_jit` and `_propagate_custom(...)` alive until the custom-dynamics session.
- Do not delete the legacy kwargs/dict bindings in this session; only remove `propagate_scenario_batch`.

## Acceptance criteria
- `cargo test -p native-python` passes.
- `pytest python/tests/api/test_propagator.py python/tests/api/test_simulation.py python/tests/api/test_results.py python/tests/api/test_frames.py` passes.
- `git grep -n "propagate_scenario_batch" -- python native/python/src/bindings/propagation.rs` returns no matches.
- `git grep -n "_scenario_to_native" -- python/leibniz/api/propagator.py` returns no matches.
- `git grep -n "_spacecraft_to_native" -- python/leibniz/api/propagator.py` returns no matches.
- `git grep -n "_build_integrator" -- python/leibniz/api/propagator.py` returns no matches.
- `git grep -n "_build_integrator_native" -- python/leibniz/api/propagator.py` returns no matches.

## Out of scope
- Deleting `integrate_native*`, `integrate_batch*`, or provider helper code.
- Custom dynamics migration.
- Maneuver-plan changes.

