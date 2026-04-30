# Session 00 - Maneuver Symbolic Grammar

## Goal

Freeze the declarative maneuver grammar so architecture-facing maneuver objects
stay symbolic until `prepare(...)`. This session implements
[definitions.md Definition 1A](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/definitions.md)
and prevents mixed symbolic/runtime maneuver fields from surviving into later
04-10 work.

## Preconditions

- [definitions.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/definitions.md)
  is authoritative for 04-10 session authoring.
- `cargo test -p native-core` passes on the current branch.

## Current-Branch State

- `ManeuverPlan` is already the canonical declarative maneuver input.
- The remaining gap is that some maneuver types still mix symbolic references
  with resolved runtime fields, especially around frame origins and body
  references.
- Planning and propagation both depend on the same grammar, so this session
  must land before replay or canonical lowering work.

## Scope

### 1. Normalize the command grammar

- Ensure the canonical declarative grammar is:
  - `ManeuverPlan`
  - `ManeuverCommand`
  - `BurnTrigger`
  - `EventTrigger`
  - `FrameReference`
  - `FrameOriginRef`
- If current names differ, normalize them to the definitions file.

### 2. Remove resolved runtime fields from command types

- Remove architecture-facing fields such as:
  - resolved `frame_origin: [f64; 6]`
  - request-owned body index caches
  - provider/runtime handles
  - prebuilt event detector instances
- Keep only symbolic command data plus intrinsic numeric command parameters.

### 3. Align bindings and DTOs

- Ensure `PyManeuverPlan`, `PyManeuverCommand`, and related trigger/frame DTOs
  mirror the same symbolic grammar rather than inventing a second transport
  schema.
- If body references still use strings at the binding surface, they must remain
  symbolic and must not be mixed with resolved runtime vectors.

### 4. Add grammar-focused tests

- Add tests covering:
  - frame origin symbolic encoding
  - trigger encoding
  - command ordering and validation
  - DTO round-trip behavior without runtime leakage

## Constraints

- Do not implement canonical maneuver lowering in this session.
- Do not implement finite-burn integration in this session.
- Do not preserve mixed symbolic/runtime maneuver fields under renamed types.

## Acceptance criteria

- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `git grep -n "frame_origin: \\[f64; 6\\]" -- native/core/src/maneuvers`
  returns no matches in architecture-facing maneuver types.
- `git grep -n "frame_body" -- native/core/src/maneuvers`
  returns no matches in architecture-facing maneuver types.
- `ManeuverPlan` and `PyManeuverPlan` expose the same symbolic maneuver grammar.

## Out of scope

- Prepared event/force lowering.
- `prior_plan` replay parity.
- Propagation response reporting.
