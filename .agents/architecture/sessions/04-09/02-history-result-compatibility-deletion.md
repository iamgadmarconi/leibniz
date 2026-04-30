# Session 02 - History and Result Compatibility Deletion

## Goal

Delete the remaining public compatibility surfaces that treat flattened arrays,
raw point-query results, or helper-only maneuver fields as peers of the
canonical `Trajectory` and `PropagationResponse` model. This session implements
[definitions.md Definition 6](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/definitions.md)
and closes
[migration.md G6](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/migration.md).

## Preconditions

- Sessions 01:
  - [01-state-layout-family-contract.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/01-state-layout-family-contract.md)
  are complete.

## Current-Branch State

- Native `Trajectory` already owns typed point queries, but public compatibility
  APIs still expose parallel flattened history and raw-vector-centric access.
- Python result wrappers duplicate trajectory arrays and maneuver-derived fields
  outside the canonical response envelope.
- High-level batch propagation still collapses partial success by raising on the
  first failed item.

## Scope

### 1. Make `Trajectory` the only public history owner

- Move public wrapper access to trajectory history and metadata through
  `.trajectory`.
- Replace Python-side slicing, resampling, or window helpers that rebuild
  trajectories from duplicated flattened arrays with delegation to native
  `Trajectory` operations.
- Keep typed point queries canonical; raw-vector helpers may survive only as
  explicit compatibility shims, not as peer public contracts.

### 2. Make `PropagationResponse` the only public execution-outcome owner

- Move callers off duplicated `times`, `states`, `derivatives`,
  step-count, and helper-only maneuver fields stored beside `.trajectory`.
- Expose `ManeuverExecutionReport` as the canonical maneuver execution surface.
- Remove `resolved_maneuver_epochs` and equivalent helper-only outcome fields
  from public compatibility models.

### 3. Preserve batch envelope semantics at the public API

- Keep per-item batch success/failure results as first-class public outputs.
- Remove high-level Python behavior that raises on the first failed item and
  discards successful siblings.
- Keep convenience helpers thin wrappers over the batch envelope rather than a
  competing result model.

### 4. Add regression coverage for the canonical result model

- Add tests that wrapper history access and slicing delegate to native
  `Trajectory` behavior.
- Add tests that maneuver reporting reaches Python through the canonical
  response/report surface.
- Add tests that high-level batch propagation preserves partial success and
  failure envelopes.

## Constraints

- Do not redesign native `Trajectory` storage layout.
- Do not invent a richer Python-only result schema than native
  `PropagationResponse`.
- Do not remove native raw-vector helpers if they still survive as explicit
  compatibility-only APIs.

## Acceptance criteria

- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `pytest python/tests/` passes.
- `git grep -n "resolved_maneuver_epochs" -- native/python/src/types/result.rs python/leibniz/api`
  returns no matches.
- Public Python result wrappers expose history through `.trajectory` and
  execution outcomes through canonical response/report objects rather than
  duplicated flat fields.
- Top-level batch propagation preserves per-item partial-success envelopes
  instead of raising away failures.

## Out of scope

- Python request-wrapper deletion.
- Core maneuver runtime unification.
- Planning prepared-context ownership.
