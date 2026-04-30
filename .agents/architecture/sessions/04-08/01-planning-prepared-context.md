# Session 01 - Planning Prepared Context

## Goal

Introduce a planning-side prepared boundary so planning/objective code gets
authoritative time-varying body access for a planning window from `Context`,
rather than freezing body metadata at one epoch or reconstructing ad hoc
environment state. This session implements
[definitions.md Definition 3](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/definitions.md)
and closes the main correctness issue in
[migration.md G3](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/migration.md).

## Preconditions

- Sessions 00:
  - [00-maneuver-symbolic-grammar.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/00-maneuver-symbolic-grammar.md)
  - [00-environment-builder-contract.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/00-environment-builder-contract.md)
  are complete.

## Current-Branch State

- Planning currently samples body ephemerides at a single epoch and then uses
  them as if they were time-varying.
- Planning/objective code still reconstructs scenario/environment facts outside
  a dedicated preparation boundary.

## Scope

### 1. Introduce the planning preparation boundary

- Add `PlanningService::prepare(..., ctx)` or an equivalent native-core entry
  that builds `PreparedPlanningContext`.
- `PreparedPlanningContext` owns or references authoritative time-varying body
  access for the full planning window.

### 2. Define the planning window contract

- Planning requests must carry or derive the time span needed for objective
  search.
- Planning preparation must build body-access runtime state for that time span,
  not just for one epoch.

### 3. Route objective/planner code through the prepared boundary

- Replace single-epoch body-ephemeris freezing and ad hoc environment harvests
  with prepared planning/runtime access.
- Keep `ScenarioSpec + Context` as the source of truth for planning world data.

### 4. Add correctness tests

- Add planning tests that require time-varying body motion over the planning
  horizon.
- Include rendezvous/flyby/SOI/eclipse-oriented coverage where the previous
  single-epoch freeze would have been wrong.

## Constraints

- Do not redefine `ResolvedEnvironment` as the only possible planning object.
  `PreparedPlanningContext` may reuse `ResolvedEnvironment` internally or use a
  narrower projection.
- Do not implement `prior_plan` replay parity in this session.
- Do not leave a static one-epoch fallback hidden inside the prepared planning
  path.

## Acceptance criteria

- `cargo test -p native-core` passes.
- `git grep -n "&\\[epoch_et\\]" -- native/core/src/objectives native/core/src/transfers`
  returns no planning-context construction path that freezes one epoch and uses
  it as a dynamic ephemeris.
- Native planning/objective code obtains body/environment runtime data through a
  dedicated prepared boundary.

## Out of scope

- `prior_plan` replay.
- Propagation response redesign.
- High-level Python wrapper alignment.
