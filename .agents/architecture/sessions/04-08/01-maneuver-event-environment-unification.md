# Session 01 - Maneuver Event Environment Unification

## Goal

Collapse maneuver-event runtime environment ownership into
`ResolvedEnvironment` and prepared propagation. `EventContext` may survive only
as a private, derived transitional helper built inside `prepare(...)`, not as a
public request/runtime carrier. This session implements
[definitions.md Definition 2](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/definitions.md)
and closes
[migration.md G2](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/migration.md).

## Preconditions

- Sessions 00:
  - [00-propagation-request-boundary.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/00-propagation-request-boundary.md)
  - [00-environment-builder-contract.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/00-environment-builder-contract.md)
  are complete.

## Current-Branch State

- Named-body, SOI, eclipse, and true-anomaly maneuver-event logic still depends
  on `EventContext`.
- Some body/frame/event resolution state still leaks through public request or
  binding surfaces.
- Planning and maneuver-event boundaries are not yet using one authoritative
  runtime environment contract.

## Scope

### 1. Move event runtime ownership under `prepare(...)`

- Build any event-runtime helper state from `ResolvedEnvironment` inside
  `PropagationService::prepare(...)`.
- Remove public request ownership of maneuver-event environment metadata.

### 2. Rewire maneuver-event conditions

- Route named-body, SOI, eclipse, body-relative frame-origin, and true-anomaly
  event evaluation through prepared runtime data derived from
  `ResolvedEnvironment`.
- Keep body lookup, planetary constants, and frame metadata as runtime facts
  supplied by `Context` and prepared environment state.

### 3. Move context-dependent binding logic down

- Remove binding-side or PyO3-side SOI/body preparation that still needs
  `PyContext`.
- The binding layer may keep typed DTO extraction only.

### 4. Add tests

- Add tests covering named-body triggers, SOI entry/exit, eclipse triggers, and
  frame-origin body resolution without a public `EventContext`.

## Constraints

- Do not redesign the planning boundary in this session.
- Do not reintroduce a second runtime environment bag under a new type name.
- If `EventContext` survives temporarily, it must be private to native core and
  derived only from `ResolvedEnvironment`.

## Acceptance criteria

- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `git grep -n "event_context" -- native/core/src/propagation/request.rs`
  returns no matches.
- `git grep -n "PyContext" -- native/python/src/types/burn.rs`
  returns no SOI/body preparation constructor dependency.
- Maneuver-event runtime logic consumes prepared environment data rather than a
  public request-owned environment bag.

## Out of scope

- Canonical maneuver outcome reporting.
- `prior_plan` replay.
- Python result-wrapper thinning.
