# Session 00 - Planning Runtime Environment Ownership

## Goal

Collapse planning onto one canonical runtime-environment story, so
`PreparedPlanningContext` is a prepared projection derived below
`PlanningService::prepare(...)` rather than a second planning-owned world view.
This session implements
[definitions.md Definition 2](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/definitions.md)
and the planning-entry part of
[Definition 1](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/definitions.md),
and closes
[migration.md G2](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/migration.md).

## Preconditions

- [definitions.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/definitions.md)
  is authoritative for 04-10 session authoring.
- `cargo test -p native-core` passes on the current branch.

## Current-Branch State

- `PreparedPlanningContext` exists, but still stores planning-only runtime
  facts beside the canonical resolved-environment path.
- Planning preparation still seeds dynamics data and body-access tables outside
  canonical environment ownership.
- Objective and planner code still depend on that side projection instead of a
  single prepared planning boundary.

## Scope

### 1. Rebuild `PreparedPlanningContext` as a canonical prepared projection

- Treat `PreparedPlanningContext` as the only architecture-level planning
  prepared object in `native/core/src/objectives/service.rs`.
- Keep any projection of `ResolvedEnvironment` below
  `PlanningService::prepare(...)`; do not expose a second public environment
  contract on the planning side.
- Remove planning-only runtime bags whose contents duplicate prepared
  environment facts already owned by core preparation.

### 2. Move planning-window and body-access derivation fully below
`PlanningService::prepare(...)`

- Make the planning window authoritative on the prepared context.
- Derive time-varying body access, central-body metadata, frame metadata, and
  replayed state/epoch below native preparation rather than in objective code.
- Delete or privatize helper seams such as
  `prepare_planning_body_access(...)` and
  `seed_mu_for_planning_window(...)` instead of preserving them as accepted
  architecture.

### 3. Route objective and planner code through prepared planning context only

- Update `native/core/src/objectives/coast.rs`,
  `native/core/src/objectives/planner.rs`, and related planning helpers to
  consume prepared runtime facts rather than reopening `Context`,
  `ScenarioSpec`, or direct SPICE access above the prepared boundary.
- Keep prior-plan replay inputs and planning-time body access on the prepared
  context rather than in ad hoc downstream lookups.
- Do not leave a static one-epoch fallback hidden inside the new ownership
  path.

### 4. Add regression coverage for canonical planning ownership

- Add planning tests that require time-varying body motion over the planning
  window.
- Add replay-oriented tests proving prior-plan state and epoch are derived
  below `PlanningService::prepare(...)`.
- Add regression coverage that planning objectives do not perform direct body
  lookup or SPICE resampling outside the prepared context path.

## Constraints

- Do not introduce a second public planning environment contract beside
  `PreparedPlanningContext`.
- Do not redesign maneuver ordering or canonical run-time maneuver execution in
  this session.
- Do not preserve planning-owned body ephemeris tables as accepted API
  surfaces.

## Acceptance criteria

- `cargo test -p native-core` passes.
- `git grep -n "prepare_planning_body_access" -- native/core/src/objectives`
  returns no matches.
- `git grep -n "seed_mu_for_planning_window" -- native/core/src/objectives`
  returns no matches.
- Native-core tests prove planning body access is derived below
  `PlanningService::prepare(...)` and consumed through
  `PreparedPlanningContext`.
- Native-core tests prove planning objectives require time-varying body motion
  over the prepared planning window rather than a planning-owned side
  projection.

## Out of scope

- Burn-centric planning model cleanup.
- Canonical maneuver runtime unification.
- Python result-envelope cleanup.
