# Session 03 - Propagation Single Pipeline And Response Closure

## Goal

Remove the remaining alternate propagation entry, request transport, batch, and
response seams so every supported propagation flow enters through one
context-backed pipeline and returns one canonical result model.

This session implements
[definitions.md Definition 5](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/definitions.md),
[definitions.md Definition 9](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/definitions.md),
[definitions.md Definition 11](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/definitions.md),
and addresses
[migration.md G3](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/migration.md)
plus the propagation-specific findings from the component audit.

## Preconditions

- [00-spacecraft-and-shared-state-contract-closure.md](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/00-spacecraft-and-shared-state-contract-closure.md)
  is complete.
- [01-dynamics-family-unification-and-alternate-seam-deletion.md](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/01-dynamics-family-unification-and-alternate-seam-deletion.md)
  is complete.
- [02-context-mandatory-runtime-entry-and-no-context-surface-deletion.md](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/02-context-mandatory-runtime-entry-and-no-context-surface-deletion.md)
  is complete.
- [02-trajectory-layout-contract-and-consumer-closure.md](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/02-trajectory-layout-contract-and-consumer-closure.md)
  is complete.
- `cargo test -p native-core` passes on the current branch.
- `cargo test -p native-python` passes on the current branch.

## Current-Branch State

- Propagation still preserves alternate preparation seams and compatibility-era
  request transport shapes.
- Batch execution and single-item execution still carry family carve-outs and
  legacy request/result helpers.
- `PropagationRequest` still keeps an internal unvalidated construction helper
  that makes the validated request boundary look optional.
- `resolved_maneuver_epochs` still survives beside the canonical maneuver
  report.
- Binding/Python result wrappers and in-repo tests still preserve
  `resolved_maneuver_epochs` as a supported compatibility-era response field.

## Scope

### 1. Collapse public propagation entry onto one typed request boundary

- Replace anonymous tuple transport with an explicit binding-side propagation
  request DTO.
- Delete public no-context or alternate propagation preparation seams so
  supported callers enter through
  `PropagationRequest + Context -> prepare_with_context(...) -> run(...)`.
- Keep `PropagationRequest` the only canonical propagation input model.
- Remove or quarantine unvalidated request-construction helpers so supported
  propagation request assembly cannot bypass canonical validation semantics.

### 2. Make Python propagation a nearly pure thin facade

- Remove batch-of-one exception semantics and any other propagation-facade
  behavior that changes native error or execution meaning.
- Move canonical request assembly, validation shaping, and runtime policy into
  native core or typed binding DTOs.
- Keep Python `Propagator` as a thin facade over typed DTO construction and
  native result wrapping only.

### 3. Make batch and single-item propagation use the same canonical pipeline

- Ensure two-body, n-body, CR3BP, Hamiltonian, variational, and maneuver-aware
  scenario-backed propagation all prepare through the same pipeline.
- Remove family carve-outs that survive only because of deleted alternate
  dynamics seams.
- Keep per-item batch failure isolation without alternate request or result
  models.

### 4. Collapse result and maneuver-report ownership onto canonical envelopes

- Delete `resolved_maneuver_epochs` and any equivalent compatibility fields.
- Expose maneuver execution semantics through `ManeuverExecutionReport` only.
- Keep Python and binding wrappers as thin adapters over `PropagationResponse`
  and `BatchPropagationResponse`, not parallel result contracts.
- Migrate `native/python/src/types/result.rs`,
  `python/leibniz/api/propagator.py`, and in-repo propagation/planning/simulation
  tests off `resolved_maneuver_epochs` in the same change.

### 5. Add regression coverage

- Add native-core and native-python tests for explicit request DTO transport.
- Add end-to-end tests proving all supported families use the same preparation
  and response pipeline.
- Add tests proving the canonical result envelope is the only public response
  contract.
- Add tests proving Python `Propagator` no longer changes native error
  semantics or owns runtime policy beyond thin facade behavior.

## Constraints

- Do not redesign planner request models in this session.
- Do not redesign transfer request models in this session.
- Do not keep tuple transport or compatibility response fields as hidden public
  shims.

## Acceptance Criteria

- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `git grep -n "prepare_custom_model|prepare_from_resolved|resolved_maneuver_epochs|core_request_from_transport|from_scenario_spec_with_spacecraft_state_unvalidated" -- native/core/src/propagation native/python/src/bindings/propagation.rs native/python/src/types/result.rs python/leibniz/api/propagator.py python/tests/api/test_propagator.py python/tests/api/test_simulation.py python/tests/api/test_planner.py`
  returns no matches.
- `git grep -n "ValidationError" -- python/leibniz/api/propagator.py python/leibniz/api/simulation.py`
  returns no matches on propagation facade error handling.
- Native-core and native-python tests prove all supported scenario-backed
  families propagate through `prepare_with_context(...)` and canonical response
  envelopes only.
- Python/binding transport no longer relies on anonymous tuple request shapes.

## Out Of Scope

- Transfer service redesign.
- Planner/report redesign outside propagation result ownership.
- Non-propagation batching APIs.
