# Session 02 - Trajectory Schema And Compatibility Cleanup

## Goal

Collapse the remaining wrapper-owned trajectory schema and compatibility drift
onto canonical native `Trajectory` / `PropagationResponse` ownership. This
session implements
[definitions.md Definition 6](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-11/definitions.md)
and addresses the trajectory half of
[migration.md G7](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-11/migration.md).

## Preconditions

- [02-spacecraft-payload-transport-and-knot-query-parity.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-11/02-spacecraft-payload-transport-and-knot-query-parity.md)
  is complete if it changes the Python trajectory surface.

## Current-Branch State

- Public raw-vector `interpolate_at(...)` still survives beside typed
  `state_at(...)`.
- High-level serialization still defines a wrapper-owned trajectory schema.
- Some helper code still rebuilds `Trajectory` from Python-side arrays.

## Scope

### 1. Quarantine or remove raw-vector compatibility as canonical API

- Remove `interpolate_at(...)` as a first-class public contract, or quarantine
  it explicitly as compatibility debt.
- Keep typed point-query surfaces canonical.

### 2. Delegate serialization/schema to native trajectory ownership

- Replace wrapper-owned trajectory schema helpers with canonical native-backed
  serialization.
- Stop renaming/reframing core metadata fields in wrapper-owned schemas.

### 3. Remove Python-owned trajectory rebuilding from canonical paths

- Stop reconstructing native `Trajectory` objects from Python arrays for
  canonical behavior.
- Keep any surviving reconstruction logic private, narrow, and clearly
  noncanonical.

### 4. Add regression coverage

- Add tests proving canonical schema delegation to native `Trajectory`.
- Add tests proving typed and serialized trajectory views stay aligned.

## Constraints

- Do not redesign the native `Trajectory` storage model.
- Do not conflate this session with propagation facade error-policy cleanup.

## Acceptance Criteria

- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- Native-python tests prove canonical serialization delegates to native
  `Trajectory`.
- Public wrapper code no longer rebuilds native `Trajectory` as the canonical
  behavior path.

## Out Of Scope

- General visualization helpers.
- Non-trajectory result-envelope cleanup beyond what schema delegation needs.
