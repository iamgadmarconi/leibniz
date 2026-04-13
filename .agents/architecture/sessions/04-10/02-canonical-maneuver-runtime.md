# Session 02 - Canonical Maneuver Runtime

## Goal

Collapse maneuvered execution onto the canonical prepared propagation pipeline,
so `PreparedPropagation` is the only maneuver runtime and declaration order
remains plan-owned through execution and reporting. This session implements the
runtime half of
[definitions.md Definition 3](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/definitions.md)
and closes the runtime half of
[migration.md G3](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/migration.md).

## Preconditions

- Sessions 00:
  - [00-context-required-propagation-boundary.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/00-context-required-propagation-boundary.md)
  are complete.
- Sessions 01:
  - [01-plan-native-maneuver-planning.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/01-plan-native-maneuver-planning.md)
  are complete.

## Current-Branch State

- `PropagationService::run(prepared)` still branches into a second maneuver
  execution path.
- The maneuver runtime still owns bucket-based ordering and skipping policy
  across fixed-epoch and event-triggered commands.
- Maneuver-only helper entrypoints and helper result types still survive beside
  canonical `PropagationResponse`.

## Scope

### 1. Collapse maneuvered execution onto `PreparedPropagation`

- Route maneuvered and non-maneuvered runs through the same prepared execution
  path in `native/core/src/propagation/service.rs`.
- Keep impulsive commands in prepared event actions/detectors and finite
  commands in prepared continuous force/mass-flow contributions.
- Do not preserve a second public maneuver execution subsystem once
  preparation is complete.

### 2. Make declaration order authoritative through execution

- Preserve plan declaration order across fixed-epoch and event-triggered
  commands.
- Remove executor-owned bucket ordering or skipping behavior as supported
  semantics.
- Keep `command_index`, maneuver identity, and report ordering stable through
  canonical response building.

### 3. Move structural maneuver errors fully to preparation

- Surface overlap, span, dimension, incompatible-command, and equivalent
  structural errors during plan construction or `prepare(...)`.
- Keep the run phase responsible only for runtime trigger resolution and
  execution outcomes.
- Do not leave run-time structural validation branches hidden inside the
  unified runtime path.

### 4. Delete maneuver-only helper seams

- Remove or internalize `propagate_maneuver_plan*`,
  `execute_prepared_plan`, `ManeuverTrajectory`, and equivalent helper-only
  runtime entrypoints/results that bypass canonical `PropagationResponse`.
- Migrate remaining callers onto canonical `Trajectory` and
  `ManeuverExecutionReport`.
- Keep any temporary adapter private and deletion-oriented if unavoidable
  during the session.

### 5. Add regression coverage for the unified runtime

- Add tests covering mixed fixed-epoch and event-triggered plans preserving
  declaration order.
- Add tests proving structural errors surface before `run(...)` begins.
- Add tests proving maneuver identity and reporting survive through the unified
  prepared runtime path.

## Constraints

- Do not redesign planning prepared-context ownership here.
- Do not reintroduce a maneuver-only result envelope beside canonical
  propagation results.
- Do not preserve `resolved_maneuver_epochs` as a replacement for canonical
  report identity.

## Acceptance criteria

- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `git grep -n "execute_prepared_plan" -- native/core/src/propagation/service.rs`
  returns no matches.
- `git grep -n "propagate_maneuver_plan" -- native/core/src/propagation/service.rs native/python/src python/leibniz/api`
  returns no matches.
- Native-core tests cover mixed fixed-epoch and event-triggered plans
  preserving declaration order.
- Native-core tests prove structural maneuver errors are raised during
  preparation, not during `run(...)`.

## Out of scope

- Python result-envelope/history-wrapper deletion.
- Hamiltonian opaque-history semantics.
- CR3BP history-carrier convergence.
