# Session 02 - Result Envelope and History Wrapper Deletion

## Goal

Make `PropagationResponse` and `Trajectory` the only supported execution and
history surfaces in bindings and Python, deleting flattened field-bag results
and wrapper-first history classes. This session implements
[definitions.md Definition 6](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/definitions.md)
and closes
[migration.md G6](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/migration.md).

## Preconditions

- Sessions 00:
  - [00-timetag-logical-state-contract.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/00-timetag-logical-state-contract.md)
  are complete.
- Sessions 01:
  - [01-hamiltonian-opaque-runtime-boundary.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/01-hamiltonian-opaque-runtime-boundary.md)
  are complete.

## Current-Branch State

- Native core already owns the right response/history split, but binding and
  Python surfaces still flatten or duplicate parts of it.
- `PropagationResult`, `BatchPropagationResult`, `TrajectoryResult`, and
  `SimulationResult` still act like parallel public envelopes.
- Wrapper history helpers still cache or expose duplicated `times`/`states`
  arrays as if they were peers of native `Trajectory`.

## Scope

### 1. Mirror native `PropagationResponse` faithfully in bindings

- Replace field-bag `PropagationResult` and `BatchPropagationResult` shapes in
  `native/python/src/types/result.rs` with thin adapters over canonical native
  response envelopes.
- Preserve response-level metadata on the canonical response object rather than
  flattening or omitting it.
- Keep per-item batch failure/success results first-class at the canonical
  public boundary.

### 2. Delete wrapper-first history classes

- Remove `TrajectoryResult` and `SimulationResult` as supported peers of native
  `Trajectory`.
- Move Python-side trajectory convenience behavior onto canonical native-backed
  objects or thin helpers layered directly over `.trajectory`.
- Delete duplicated wrapper-owned `times`, `states`, and equivalent cached
  arrays where they redefine trajectory ownership.

### 3. Keep batch and convenience APIs envelope-shaped

- Update `python/leibniz/api/propagator.py`, `python/leibniz/api/results.py`,
  and `python/leibniz/api/simulation.py` so convenience helpers delegate to
  canonical response/trajectory types.
- Preserve partial-success batch semantics instead of raising away failed
  siblings.
- Do not invent a richer Python-only result model than native
  `PropagationResponse`.

### 4. Add regression coverage for canonical results

- Add tests proving Python history access, slicing, and resampling delegate to
  canonical `Trajectory` behavior.
- Add tests proving maneuver-report and response metadata reach Python through
  the canonical response object.
- Add tests proving batch propagation preserves partial success/failure
  envelopes.

## Constraints

- Do not redesign native `Trajectory` storage.
- Do not reintroduce wrapper-first history classes under new names.
- Do not add Python-only response metadata that is richer than native
  `PropagationResponse`.

## Acceptance criteria

- `cargo test -p native-python` passes.
- `pytest python/tests/` passes.
- `git grep -n "class TrajectoryResult" -- python/leibniz/api`
  returns no matches.
- `git grep -n "class SimulationResult" -- python/leibniz/api`
  returns no matches.
- `git grep -n "class PropagationResult\\|class BatchPropagationResult" -- python/leibniz/api`
  returns no matches.
- Public Python propagation helpers expose history through canonical
  `.trajectory` access and outcomes through canonical response objects rather
  than duplicated `times`/`states` bags.
- Python tests prove batch propagation preserves per-item partial-success
  envelopes.

## Out of scope

- Transfer- or CR3BP-specific result redesign beyond canonical envelope
  alignment.
- New visualization/reporting APIs.
- Transport-helper naming cleanup outside result/history surfaces.
