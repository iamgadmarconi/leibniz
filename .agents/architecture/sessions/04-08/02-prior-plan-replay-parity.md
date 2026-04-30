# Session 02 - Prior Plan Replay Parity

## Goal

`prior_plan` replay uses the same prepared maneuver semantics as propagation,
instead of replaying only a narrow inertial/integration-origin subset through a
Kepler helper. This session implements
[definitions.md Definition 4](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/definitions.md)
and closes
[migration.md G4](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/migration.md).

## Preconditions

- Sessions 01:
  - [01-canonical-maneuver-lowering.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/01-canonical-maneuver-lowering.md)
  - [01-planning-prepared-context.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/01-planning-prepared-context.md)
  are complete.

## Current-Branch State

- Planning emits richer maneuver commands than replay can currently consume.
- Replay still advances plans through a Kepler-only special case.
- Body-origin and event-triggered commands do not round-trip reliably.

## Scope

### 1. Route replay through canonical lowering

- Replace any `prior_plan` advancement path based on `propagate_kep` or other
  special-case replay helpers with canonical prepared maneuver lowering.
- Replay must share the same trigger and frame-origin semantics as propagation.

### 2. Freeze the supported replay set

- Support all maneuver semantics already supported by the canonical propagation
  path.
- Explicitly reject unsupported semantics early rather than approximating them.

### 3. Add replay parity tests

- Add tests covering:
  - inertial impulsive commands
  - body-origin/non-inertial impulsive commands
  - event-triggered impulsive commands supported by propagation
- Add explicit rejection tests for any maneuver semantics not yet supported by
  the canonical propagation path.

## Constraints

- Do not silently coerce unsupported commands into inertial or integration-origin
  replay.
- Do not keep a second set of replay semantics just for planning.

## Acceptance criteria

- `cargo test -p native-core` passes.
- `git grep -n "propagate_kep" -- native/core/src/objectives`
  returns no `prior_plan` replay path.
- `prior_plan` replay uses canonical prepared maneuver lowering or rejects the
  command explicitly and early.

## Out of scope

- Python result wrapper updates.
- Propagation maneuver report redesign.
