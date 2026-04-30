# Session 01 - Plan-Native Maneuver Planning

## Goal

Make planning and prior-plan replay operate on canonical `ManeuverCommand` /
`ManeuverPlan` data and canonical propagation outputs, not burn-centric
intermediates or `ManeuverTrajectory`. This session implements the planning and
replay rules in
[definitions.md Definition 2](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/definitions.md)
and
[Definition 3](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/definitions.md),
and closes the planning half of
[migration.md G3](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/migration.md).

## Preconditions

- Sessions 00:
  - [00-planning-runtime-environment-ownership.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/00-planning-runtime-environment-ownership.md)
  are complete.

## Current-Branch State

- Planning report and merge logic still treat burn lists as the native working
  model.
- Prior-plan replay still depends on `ManeuverTrajectory` rather than canonical
  propagation outputs.
- The Python planner facade still projects canonical plans back onto burn
  counts and burn lists as the primary public shape.

## Scope

### 1. Make `ManeuverPlan` the native planning working model

- Update `native/core/src/objectives/types.rs`,
  `native/core/src/objectives/planner.rs`, and related planning helpers so
  validated `ManeuverCommand` / `ManeuverPlan` data is the native maneuver
  representation throughout planning execution.
- Remove `Vec<ImpulsiveBurnSpec>` and similar burn-only carriers from planning
  internals where they still act as canonical working state.
- Keep burn lists as report projections only where they remain useful for
  user-facing summaries.

### 2. Replay prior plans from canonical propagation outputs

- Move prior-plan replay in `native/core/src/objectives/service.rs` and related
  request helpers onto `PropagationResponse`, `Trajectory`, and
  `ManeuverExecutionReport`.
- Remove `ManeuverTrajectory` as a supported planning or replay boundary.
- Keep replayed state and epoch derivation below the prepared planning path
  established in Session 00.

### 3. Keep Python planner surfaces canonical-plan-first

- Update `python/leibniz/api/planner.py` so canonical plan identity and command
  structure are primary.
- Keep burn counts, `PlannedBurn` projections, and similar views as derived
  report conveniences rather than the authoritative model.
- Do not preserve Python-only burn-centric plan state that diverges from the
  native canonical plan.

### 4. Add regression coverage for plan-native planning

- Add tests proving planning emits a canonical `ManeuverPlan` before final
  merge-time wrapping.
- Add tests proving prior-plan replay consumes canonical propagation outputs
  rather than `ManeuverTrajectory`.
- Add tests proving report-level burn projections preserve maneuver identity and
  declaration order without becoming the native planning source of truth.

## Constraints

- Do not unify `PropagationService::run(prepared)` in this session.
- Do not preserve `ManeuverTrajectory` as a compatibility result boundary.
- Do not redesign Python propagation result wrappers here.

## Acceptance criteria

- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `git grep -n "Vec<ImpulsiveBurnSpec>" -- native/core/src/objectives`
  returns no matches.
- `git grep -n "ManeuverTrajectory" -- native/core/src/objectives python/leibniz/api/planner.py`
  returns no matches.
- Native-core tests prove planning and prior-plan replay consume canonical
  `ManeuverPlan`, `PropagationResponse`, and `Trajectory` boundaries.
- Python planner tests prove canonical plan identity is primary and burn lists
  are derived projections.

## Out of scope

- Canonical maneuver runtime unification inside `PropagationService::run(...)`.
- Result-envelope/history-wrapper cleanup.
- Transfer and CR3BP service-boundary work.
