# Session 01 - Spacecraft State Split

## Goal

Native core and the typed binding request path represent spacecraft configuration and spacecraft state as separate types, while the public Python propagation API still behaves exactly as it does today.

## Preconditions

- Session 00 is complete.
- Repo-local Python propagation tests and native-python tests pass on the current branch.

## Scope

- Create `native/core/src/spacecraft.rs`; introduce `Spacecraft`, `PhysicalProperties`, `SpacecraftState`, and only the supporting time/frame/state-layout types needed for the current translational propagation inputs.
- Modify `native/core/src/lib.rs`; export the new `spacecraft` module.
- Modify `native/core/src/propagation/request.rs`; allow typed request construction from `Spacecraft` plus `SpacecraftState` while keeping current legacy constructors available.
- Modify `native/python/src/types/scenario_spec.rs`; keep `PySpacecraftSpec` for physical properties, add `PySpacecraftState`, and keep the temporary `y0` compatibility field only for `propagate_scenario_batch`.
- Modify `native/python/src/types/propagation_request.rs`; make the typed request path consume `PySpacecraftSpec` plus `PySpacecraftState` instead of a raw `y0`-only contract.
- Modify `native/python/src/types/mod.rs`; register `PySpacecraftState`.
- Modify `python/leibniz/api/spacecraft.py`; store physical properties and state separately and make `set_state(...)` build the typed state object.
- Modify `native/core/src/propagation/request.rs` tests and `native/python/src/types/propagation_request.rs` tests; cover invalid state shape and typed request composition.

## Constraints

- Do not change `Propagator.propagate()` or `Propagator.propagate_batch()` signatures.
- Do not switch Python off `propagate_scenario_batch` yet.
- Do not change `Scenario`, provider resolution, or custom dynamics behavior in this session.
- Do not move maneuver ownership onto the new core `Spacecraft`.

## Acceptance criteria

- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `pytest python/tests/api/test_propagator.py` passes.
- `git grep -n "pub struct SpacecraftState" -- native/core/src/spacecraft.rs` returns one match.
- `git grep -n "pub struct PySpacecraftState" -- native/python/src/types/scenario_spec.rs` returns one match.
- `git grep -n "propagate_scenario_batch" -- python/leibniz/api/propagator.py` still returns one match.

## Out of scope

- Introducing `ScenarioSpec` or `PropagationOptions`.
- Moving provider resolution under `Context`.
- Deleting any binding entrypoint.
- Changing custom dynamics or maneuver-plan handling.

