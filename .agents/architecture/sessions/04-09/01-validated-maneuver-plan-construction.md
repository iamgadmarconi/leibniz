# Session 01 - Validated Maneuver Plan Construction

## Goal

Make `ManeuverPlan` a validated, declaration-ordered control program with no
unchecked public construction path and no planner bypass around its invariants.
This session implements
[definitions.md Definition 3](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/definitions.md),
especially the validated-construction and declaration-order rules, and closes
the plan-invariant half of
[migration.md G3](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/migration.md).

## Preconditions

- Sessions 00:
  - [00-planning-prepared-context-ownership.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/00-planning-prepared-context-ownership.md)
  - [00-declarative-scenario-request-shapes.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/00-declarative-scenario-request-shapes.md)
  are complete.

## Current-Branch State

- `ManeuverPlan` still has unchecked construction helpers such as
  `from_burns(...)`.
- Planner and service code still produce plans through legacy construction
  paths that bypass the canonical validation boundary.
- Declaration order and fixed-epoch monotonicity are only partially enforced
  before execution begins.

## Scope

### 1. Make validated constructors canonical

- Deprecate and delete public unchecked construction helpers such as
  `from_burns(...)`.
- Ensure planner and service code construct `ManeuverPlan` only through
  validated constructors or `Validated<ManeuverPlan>`-style boundaries.
- If a short-lived migration adapter remains, keep it private and one-way.

### 2. Freeze declaration-order semantics on the plan

- Treat command declaration order as the canonical precedence order stored by
  `ManeuverPlan`.
- Reject plans whose fixed-epoch commands are not monotone within that declared
  order.
- Do not introduce executor-only ordering metadata that would become a second
  policy beside the plan itself.

### 3. Shift structural ownership to construction/preparation

- Express span compatibility, overlap checks, and dimension compatibility as
  plan-construction or prepare-time invariants rather than late executor
  behavior.
- Ensure planner-produced `prior_plan` outputs and search results surface plan
  invalidity before those plans become canonical propagation inputs.

### 4. Add regression tests for canonical plan ownership

- Add tests that cover fixed-epoch monotonic rejection.
- Add tests that cover declaration-order preservation through planner-produced
  and service-produced plans.
- Add tests that prove unchecked public construction paths are gone.

## Constraints

- Do not unify maneuver runtime execution here; that work lands in a later
  session.
- Do not redesign maneuver reporting in this session.
- Do not add new public compatibility constructors.

## Acceptance criteria

- `cargo test -p native-core` passes.
- `git grep -n "from_burns" -- native/core/src/objectives native/core/src/maneuvers native/python/src python/leibniz/api`
  returns no canonical caller or public-constructor matches.
- Native-core tests cover fixed-epoch monotonic rejection.
- Native-core tests cover declaration-order preservation from planner output to
  canonical `ManeuverPlan`.
- Planner and service outputs hand back validated `ManeuverPlan` instances
  only.

## Out of scope

- Canonical maneuver runtime unification inside `PropagationService::run(...)`.
- `PropagationResponse` / `ManeuverExecutionReport` result ownership.
- Python thin-facade cleanup.
