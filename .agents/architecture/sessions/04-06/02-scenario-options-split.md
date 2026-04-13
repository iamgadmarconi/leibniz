# Session 02 - Scenario And Options Split

## Goal
The typed request path carries `ScenarioSpec` and `PropagationOptions`, and Python scenario/config builders store structured scenario and execution data without changing the public propagation call path yet.

## Preconditions
- Sessions 00 and 01 are complete.
- The typed request path already accepts split spacecraft configuration and state.

## Scope
- Create `native/core/src/scenario.rs`; introduce `ScenarioSpec` and only the typed dynamics, perturbation, body, frame, and epoch fields needed by current two-body, CR3BP, n-body, and custom scenario declarations.
- Create `native/core/src/propagation/options.rs`; introduce `PropagationOptions` for integrator, diagnostics, sampling, and event settings currently carried ad hoc.
- Modify `native/core/src/lib.rs`; export the new `scenario` module.
- Modify `native/core/src/propagation/mod.rs`; export `PropagationOptions`.
- Modify `native/core/src/propagation/request.rs`; add typed request construction from `ScenarioSpec` plus `PropagationOptions`.
- Modify `native/python/src/types/scenario_spec.rs`; make `PyScenarioSpec` carry typed dynamics, symbolic body ids, frame/epoch data, and typed perturbation payloads, and keep the temporary raw-compatibility field only for `propagate_scenario_batch`.
- Create `native/python/src/types/propagation_options.rs`; introduce `PyPropagationOptions`.
- Modify `native/python/src/types/mod.rs`; register `PyPropagationOptions`.
- Modify `native/python/src/types/propagation_request.rs`; make the typed request path consume `PyScenarioSpec` plus `PyPropagationOptions`.
- Modify `python/leibniz/api/scenario.py`; store symbolic body ids and structured perturbation data as the authoritative builder state.
- Modify `native/core/src/propagation/request.rs` tests and `native/python/src/types/propagation_request.rs` tests; cover typed scenario/options validation.

## Constraints
- Do not move provider resolution under `Context` yet.
- Do not switch `python/leibniz/api/propagator.py` off the legacy scenario batch path yet.
- Keep Python-side integrator assembly unchanged until the Python switch session.
- Do not delete `propagate_scenario_batch`, `integrate_jit`, or any kwargs/dict binding in this session.

## Acceptance criteria
- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `pytest python/tests/api/test_propagator.py` passes.
- `git grep -n "pub struct ScenarioSpec" -- native/core/src/scenario.rs` returns one match.
- `git grep -n "pub struct PyPropagationOptions" -- native/python/src/types/propagation_options.rs` returns one match.
- `git grep -n "propagate_scenario_batch" -- python/leibniz/api/propagator.py` still returns one match.

## Out of scope
- Provider resolution changes.
- Python call-site switching.
- Legacy binding deletion.
- Batch grouping changes.

