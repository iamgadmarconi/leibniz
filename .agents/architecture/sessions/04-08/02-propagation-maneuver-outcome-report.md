# Session 02 - Propagation Maneuver Outcome Report

## Goal

Move maneuver execution reporting onto the canonical propagation result
envelope, keyed by stable command identity. This session implements
[definitions.md Definition 5](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/definitions.md)
and closes
[migration.md G7](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/migration.md).

## Preconditions

- Sessions 01:
  - [01-canonical-maneuver-lowering.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/01-canonical-maneuver-lowering.md)
  - [01-maneuver-event-environment-unification.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/01-maneuver-event-environment-unification.md)
  are complete.

## Current-Branch State

- Maneuver results are reconstructed heuristically from `delta_v` and frame.
- Command identity does not survive end to end.
- Step metadata and maneuver execution details are lost or stranded in private
  maneuver-only types.

## Scope

### 1. Define the canonical result types

- Add `ManeuverExecutionReport` and `ManeuverOutcome` to the canonical
  propagation result envelope.
- Use `command_index` as the stable identity key.

### 2. Preserve identity through execution

- Carry `command_index` through lowering, execution, and response building.
- Remove heuristic first-match reconstruction based on `delta_v` and frame.

### 3. Preserve execution metadata

- Keep accepted/rejected step counts and maneuver execution metadata on the
  canonical response path.
- Keep aggregate totals and unresolved-command counts on the maneuver report,
  not in ad hoc Python helpers.

### 4. Compatibility

- `resolved_maneuver_epochs` may survive temporarily as a derived compatibility
  field, but it is not the canonical report model.

### 5. Add tests

- Add tests for:
  - identical event-triggered commands with different `command_index`
  - unresolved/skipped command reporting
  - step metadata preservation for maneuvered runs

## Constraints

- Do not move maneuver reporting onto `Trajectory`.
- Do not introduce a second Python-only canonical result model in this session.
- Do not rely on `delta_v`/frame heuristics once stable command identity exists.

## Acceptance criteria

- `cargo test -p native-core` passes.
- `git grep -n "delta_v" -- native/core/src/propagation/service.rs`
  returns no maneuver-result identity reconstruction heuristic.
- `PropagationResponse` owns the canonical maneuver execution report.
- Maneuvered runs preserve accepted/rejected step metadata.

## Out of scope

- High-level Python facade alignment.
- Planning report redesign.
