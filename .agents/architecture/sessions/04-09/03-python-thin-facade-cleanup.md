# Session 03 - Python Thin Facade Cleanup

## Goal

Finish the transport-layer cleanup so PyO3 bindings and high-level Python
wrappers are thin adapters over the canonical native request, state, and result
models, not parallel architecture boundaries. This session addresses the
transport-adjacent drift in
[migration.md G7](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/migration.md)
and the remaining wrapper alignment work implied by
[definitions.md Definition 4](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/definitions.md),
[Definition 5](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/definitions.md),
and
[Definition 6](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/definitions.md).

## Preconditions

- Sessions 00:
  - [00-planning-prepared-context-ownership.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/00-planning-prepared-context-ownership.md)
  - [00-declarative-scenario-request-shapes.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/00-declarative-scenario-request-shapes.md)
  are complete.
- Sessions 01:
  - [01-state-layout-family-contract.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/01-state-layout-family-contract.md)
  are complete.
- Sessions 02:
  - [02-canonical-maneuver-runtime.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/02-canonical-maneuver-runtime.md)
  - [02-history-result-compatibility-deletion.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/02-history-result-compatibility-deletion.md)
  are complete.

## Current-Branch State

- Wrapper request types still act like public request boundaries above the
canonical native constructors/services.
- Some core/user-facing error text still mentions the Python service layer as
if it were an architecture dependency.
- Python `SpacecraftState` still truncates part of the richer logical state that
native core already carries.

## Scope

### 1. Remove wrapper request boundaries as architecture surfaces

- Delete or internalize `PyPropagationRequest` and `PyPlanningRequest` as public
architecture-defining types.
- Keep binding request modules limited to typed extraction, error translation,
and calls into canonical native constructors/services.
- Do not preserve wrapper-owned validation or conversion logic as a second
stable boundary once the canonical core request contracts are in place.

### 2. Align Python `SpacecraftState` with the core logical state model

- Expose mass, attitude, angular-rate, and additional-state semantics wherever
native core already carries them.
- Keep Python typed state materialization aligned with native `StateLayout` and
`Trajectory.state_at(...)` behavior.
- Do not introduce extra truncation or flattening beyond what native core
itself exposes.

### 3. Clean up transport-adjacent naming and error drift

- Remove core error strings that refer to a Python service layer or other
transport-specific ownership.
- Keep binding modules named and structured as transport adapters, not parallel
services.
- Preserve architecture-doc-approved internal builder/factory names unless a
change is directly required by the frozen docs.

### 4. Add regression coverage for the thin facade

- Add tests that request extraction stays transport-only and does not recreate
native validation semantics in a parallel wrapper layer.
- Add tests that Python-facing `SpacecraftState` surfaces the richer logical
state fields carried by core.
- Add tests that user-facing planning/propagation errors no longer mention
transport-layer ownership.

## Constraints

- Do not invent new Python-only domain types.
- Do not re-expand wrapper-owned validation after deleting it.
- Do not rename internal core builder/factory types unless required by the
frozen architecture docs.

## Acceptance criteria

- `cargo test -p native-python` passes.
- `pytest python/tests/` passes.
- `git grep -n "PyPropagationRequest" -- native/python/src python/leibniz/api`
returns no matches.
- `git grep -n "PyPlanningRequest" -- native/python/src python/leibniz/api`
returns no matches.
- `git grep -n "Python service layer for ephemeris" -- native/core/src`
returns no matches.
- Python-facing `SpacecraftState` wrappers expose the core logical fields
without dropping attitude, angular-rate, or additional-state semantics that
core already carries.

## Out of scope

- New user-facing planning DSLs.
- Native core maneuver runtime changes.
- New visualization/reporting APIs unrelated to canonical native results.

