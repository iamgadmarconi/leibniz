# Session 00 - Planning Prepared Context Ownership

## Goal

Make `PreparedPlanningContext` the only architecture-level prepared object on
the planning side, with all planning environment access and replay state
prepared inside native core after detached execution begins. This session
implements
[definitions.md Definition 1](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/definitions.md)
and
[Definition 2](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/definitions.md),
and closes the remaining planning-side ownership drift in
[migration.md G1](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/migration.md)
and
[migration.md G2](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/migration.md).

## Preconditions

- [definitions.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/definitions.md)
  is authoritative for 04-10 session authoring.
- `cargo test -p native-core` passes on the current branch.
- `cargo test -p native-python` passes on the current branch.

## Current-Branch State

- Planning currently prepares overlapping runtime facts through
  `planning_reference_mu(...)`, direct `ResolvedEnvironment` lookups, and
  side-body ephemeris helpers.
- `PreparedPlanningContext` exists, but the data it carries is still assembled
  from multiple helper seams instead of one canonical preparation boundary.
- Objective bindings still build core planning request state before `py.detach`,
  so part of planning preparation timing remains above detached native
  execution.

## Scope

### 1. Make `PlanningService::prepare(...)` the only planning preparation boundary

- Ensure bindings and high-level wrappers only construct typed transport DTOs
  before detaching.
- Move all planning environment resolution, prepared-context construction, and
  replay-state assembly behind native-core `PlanningService::prepare(...)`.
- Do not allow binding code to call `PlanningService::prepare(...)` or
  `Context::resolve_environment(...)` before detached execution starts.

### 2. Collapse planning-side environment projection under `PreparedPlanningContext`

- Consolidate `planning_reference_mu(...)`,
  `scenario_body_ephemerides(...)`, and any equivalent helper seams under the
  canonical planning preparation path.
- `PreparedPlanningContext` must own, directly or indirectly:
  - the authoritative planning window
  - time-varying body access for that window
  - central-body or frame metadata required by planning objectives
  - any replayed state or epoch derived from `prior_plan`

### 3. Keep the planning projection below the architecture boundary

- If planning derives its runtime world from `ResolvedEnvironment`, keep that
  projection private below `PlanningService::prepare(...)`.
- Do not add public planning requests that carry body ephemeris tables,
  resolved body metadata, or other prepared world facts.
- Objective code should consume `PreparedPlanningContext`, not re-open ad hoc
  `Context` lookups to recover environment data.

### 4. Add tests around prepared planning ownership

- Add or update tests that exercise multi-epoch planning windows and verify the
  prepared context provides time-varying body access through the full window.
- Add coverage for `prior_plan`-aware preparation so replayed state and timing
  also flow through `PreparedPlanningContext`.

## Constraints

- Do not introduce a second public planning environment contract beside
  `PreparedPlanningContext`.
- Do not redesign propagation-side `ResolvedEnvironment` ownership here.
- Do not leave the old helper seams alive as long-lived parallel preparation
  paths.

## Acceptance criteria

- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `git grep -n "planning_reference_mu" -- native/core/src/objectives native/core/src/transfers`
  returns no matches.
- `git grep -n "scenario_body_ephemerides" -- native/core/src/objectives native/core/src/transfers`
  returns no matches.
- `git grep -n "PlanningService::prepare" -- native/python/src/bindings native/python/src/types`
  returns no matches.
- Native planning/objective code obtains body and environment runtime data only
  through `PreparedPlanningContext`.

## Out of scope

- Propagation-side context-required preparation.
- Maneuver runtime unification.
- Public result / history compatibility cleanup.
