# Session 02 - Canonical Maneuver Runtime

## Goal

Collapse maneuvered propagation onto the canonical prepared propagation
pipeline, so `PreparedPropagation` is the only maneuver runtime and declaration
order remains plan-owned end to end. This session implements
[definitions.md Definition 3](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/definitions.md)
and closes the runtime half of
[migration.md G3](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/migration.md).

## Preconditions

- Sessions 00:
  - [00-context-required-scenario-preparation.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/00-context-required-scenario-preparation.md)
  are complete.
- Sessions 01:
  - [01-validated-maneuver-plan-construction.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/01-validated-maneuver-plan-construction.md)
  are complete.

## Current-Branch State

- `PropagationService::run(prepared)` still branches into a second maneuver
  executor path.
- Mixed fixed-epoch and event-triggered commands are repartitioned into bucket
  classes and reordered by executor policy.
- Structural maneuver validation still leaks into the run path after
  `PreparedPropagation` already exists.
- Maneuver-only helper entrypoints still survive beside the canonical response
  path.

## Scope

### 1. Collapse maneuvered runs into the canonical prepared pipeline

- Route maneuvered and non-maneuvered runs through the same
  `PreparedPropagation` execution path.
- Keep impulsive maneuver actions in the prepared event pipeline and finite
  maneuvers in prepared continuous force/mass-flow contributions.
- Do not preserve a second public maneuver runtime subsystem once preparation is
  complete.

### 2. Make plan-owned ordering authoritative

- Preserve declaration order across fixed-epoch and event-triggered commands.
- Executors may resolve trigger times at runtime, but they may not repartition
  commands into epoch/event buckets and invent a second ordering policy.
- Keep `command_index` and maneuver identity stable through execution and
  canonical response building.

### 3. Move structural maneuver errors to preparation

- Surface overlap, span, dimension, and incompatible-command validation during
  plan construction or `prepare(...)`, not inside the run path.
- Keep the run phase responsible for execution outcomes and runtime trigger
  resolution only.

### 4. Delete maneuver-only helper seams

- Migrate callers onto `PropagationResponse` and `ManeuverExecutionReport`.
- Remove or internalize maneuver-only helper entrypoints and helper result
  types that bypass the canonical response path.

### 5. Add regression tests for the unified runtime

- Add tests for mixed fixed-epoch and event-triggered plans preserving
  declaration order.
- Add tests that structural errors surface before `run(...)` begins.
- Add tests that maneuvered runs still preserve canonical maneuver identity and
  reporting through the unified runtime path.

## Constraints

- Do not redesign `PlanningResult` or `PlanningReport` here.
- Do not reintroduce `resolved_maneuver_epochs` as a canonical reporting model.
- Do not add a second prepared maneuver runtime type.

## Acceptance criteria

- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `git grep -n "execute_prepared_plan" -- native/core/src/propagation/service.rs`
  returns no matches.
- No `PropagationService::run(prepared)` branch selects a separate maneuver
  executor once `PreparedPropagation` exists.
- Native-core tests cover mixed fixed-epoch and event-triggered plans
  preserving declaration order.
- Native-core tests show structural maneuver errors are raised during
  preparation, not during run.
- Public maneuver-only helper entrypoints beside canonical
  `PropagationResponse` are removed or private.

## Out of scope

- Public result/history compatibility cleanup.
- Python request/state wrapper cleanup.
- Planning environment ownership.
