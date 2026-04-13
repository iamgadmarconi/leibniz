# Session 01 - Canonical Maneuver Lowering

## Goal

All maneuver execution flows through `PropagationService::prepare(...)` and
`PreparedPropagation`. Impulsive commands lower into prepared event actions and
finite commands lower into prepared force providers. No public or cross-service
parallel maneuver execution path survives. This session implements
[definitions.md Definition 1](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/definitions.md)
and closes
[migration.md G1](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/migration.md).

## Preconditions

- Sessions 00:
  - [00-propagation-request-boundary.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/00-propagation-request-boundary.md)
  - [00-maneuver-symbolic-grammar.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/00-maneuver-symbolic-grammar.md)
  - [00-environment-builder-contract.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/00-environment-builder-contract.md)
  are complete.

## Current-Branch State

- Maneuvered runs still branch into a parallel sequencer path.
- Pure impulsive plans can still bypass prepared maneuver lowering.
- Planner/objective code can still call maneuver execution paths directly
  instead of converging on `PropagationService`.

## Scope

### 1. Complete impulsive lowering in `prepare(...)`

- Ensure impulsive commands are compiled into prepared event actions/detectors
  inside `PropagationService::prepare(...)`.
- Remove any pure-impulsive fallback that ignores prepared lowering once
  `PreparedPropagation` exists.

### 2. Keep finite lowering on the same boundary

- If finite maneuver support already exists, its runtime lowering must also
  remain under `prepare(...)`.
- Any private `PreparedManeuverPlan` helper may survive only as a lowering
  artifact.

### 3. Remove public bypass seams

- Route planner/objective and other cross-service maneuver execution through the
  canonical propagation boundary.
- Demote any standalone maneuver execution service or sequencer API to a
  private compatibility helper or delete it.

### 4. Add regression tests

- Add tests covering:
  - impulsive-only plans
  - mixed maneuver paths
  - cross-service callers that previously bypassed `PropagationService`

## Constraints

- Do not redesign propagation response reporting in this session.
- Do not add a second prepared runtime object beside `PreparedPropagation`.
- Do not reintroduce raw burn-list execution under a new name.

## Acceptance criteria

- `cargo test -p native-core` passes.
- `git grep -n "impulsive_burns()" -- native/core/src/propagation/service.rs`
  returns no matches in the canonical execution path.
- `git grep -n "maneuvers/service.rs" -- native/core/src/objectives`
  returns no direct maneuver execution call sites.
- The canonical maneuvered execution path goes through prepared propagation for
  impulsive and finite maneuver support.

## Out of scope

- `EventContext` collapse.
- Planning prepared context.
- Maneuver execution reporting.
