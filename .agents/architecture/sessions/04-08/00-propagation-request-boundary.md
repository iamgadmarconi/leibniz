# Session 00 - Propagation Request Boundary

## Goal

`PropagationRequest` becomes a strictly declarative boundary object whose
architecture-level fields are only:

- `spacecraft`
- `initial_state`
- `scenario`
- `maneuver_plan`
- `options`

All executable runtime state moves below `PropagationService::prepare(...)`.
This session implements
[definitions.md Definition 6](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/definitions.md)
and closes the request-boundary drift called out in
[migration.md G5](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/migration.md).

## Preconditions

- [definitions.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/definitions.md)
  is authoritative for 04-10 session authoring.
- `cargo test -p native-core` passes on the current branch.
- `cargo test -p native-python` passes on the current branch.

## Current-Branch State

- `PropagationRequest` still carries executable/runtime fields such as `y0`,
  event state, and `event_context`.
- Some preparation-time maneuver and event metadata is still threaded through
  public request objects instead of being built inside `prepare()`.
- The typed request path is already the canonical public path, so this session
  is a boundary cleanup, not a public API redesign.

## Scope

### 1. Freeze the architecture-level request shape

- Modify `native/core/src/propagation/request.rs` so the canonical request model
  is composed only from `Spacecraft`, `SpacecraftState`, `ScenarioSpec`,
  optional `ManeuverPlan`, and `PropagationOptions`.
- Any compatibility helpers that still need legacy transport fields must move
  behind private construction helpers or transitional internal structs. They are
  not part of the stable request contract.

### 2. Remove runtime carriers from public request types

- Remove `event_context` from the public `PropagationRequest` surface.
- Remove any request-level runtime fields that duplicate prepared event state,
  resolved body metadata, or prebuilt event detectors.
- Update native/python request DTOs to mirror the declarative request only.

### 3. Move executable initialization into preparation

- `PropagationService::prepare(...)` becomes responsible for:
  - deriving runtime initial vectors
  - constructing any temporary event/maneuver runtime helpers
  - binding request data to resolved environment data
- No public request constructor should need to precompute maneuver or event
  runtime artifacts.

### 4. Strengthen validation and tests

- Add or update tests so declarative request construction and preparation are
  covered independently.
- Add regression coverage that a typed request can be created without any
  request-owned runtime helper state.

## Constraints

- Do not change the public conceptual request model.
- Do not implement maneuver lowering in this session; this session only moves
  executable state out of the request boundary.
- Do not add new compatibility transport fields.

## Acceptance criteria

- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `pytest python/tests/` passes.
- `git grep -n "event_context" -- native/core/src/propagation/request.rs`
  returns no matches.
- `git grep -n "event_context" -- native/python/src/types/propagation_request.rs`
  returns no matches.
- The canonical `PropagationRequest` definition contains only declarative
  propagation inputs plus validation/helpers.

## Out of scope

- Canonical maneuver lowering.
- Planning preparation.
- Propagation response / maneuver report redesign.
