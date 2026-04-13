# Session 06 - Legacy Binding Removal

## Goal
The only propagation bindings left are `propagate_batch_typed` and temporary `integrate_jit`, and all kwargs/dict/provider-array propagation generation is gone.

## Preconditions
- Sessions 00 through 05 are complete.
- The mandatory grep audit over `python/**/*.py` shows no internal Python call sites for `integrate_native`, `integrate_nbody`, `integrate_native_with_maneuvers`, `integrate_nbody_with_maneuvers`, `integrate_batch`, `integrate_batch_heterogeneous`, `parse_batch_request`, or `parse_burns`.

## Scope
- Modify `native/python/src/bindings/propagation.rs`; delete `integrate_native`, `integrate_nbody`, `integrate_native_with_maneuvers`, `integrate_nbody_with_maneuvers`, `integrate_batch`, `integrate_batch_heterogeneous`, `parse_batch_request`, `parse_burns`, `parse_event_trigger`, `ProviderArrays`, `SpiceParams`, `EventParams`, and `DiagParams`.
- Delete `native/python/src/bindings/provider_inputs.rs`.
- Modify `native/python/src/bindings/mod.rs`; remove `provider_inputs`.
- Modify `native/python/src/bindings/propagation.rs` tests; add explicit export-absence checks for every removed name.
- Modify `python/tests/api/test_propagator.py` and `python/tests/api/test_simulation.py`; keep batch and planner-burn regression coverage on the typed path only.

## Constraints
- Keep `integrate_jit` registered and working until the custom-dynamics session.
- Do not change public Python class names or planner burn inputs in this session.
- Do not introduce `ManeuverPlan` yet.

## Acceptance criteria
- `cargo test -p native-python` passes.
- `pytest python/tests/api/test_propagator.py python/tests/api/test_simulation.py` passes.
- `git grep -n -E "integrate_native|integrate_nbody|integrate_native_with_maneuvers|integrate_nbody_with_maneuvers|integrate_batch|integrate_batch_heterogeneous|parse_batch_request|parse_burns|parse_event_trigger" -- native/python/src` returns no matches.
- `git grep -n "provider_inputs" -- native/python/src` returns no matches.
- `git grep -n -E "integrate_native|integrate_nbody|integrate_native_with_maneuvers|integrate_nbody_with_maneuvers|integrate_batch|integrate_batch_heterogeneous|parse_batch_request|parse_burns" -- python` returns no matches.

## Out of scope
- Custom dynamics fold-in.
- Maneuver-plan rollout.
- Shared-environment batch grouping.

