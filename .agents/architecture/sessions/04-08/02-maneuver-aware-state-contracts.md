# Session 02 - Maneuver-Aware State Contracts

## Goal

Make maneuver-aware runtime contributors use the same explicit state-family
system as the rest of the architecture. Continuous thrust and mass depletion
must target explicit `StateLayout` families instead of raw index conventions.
This session implements
[definitions.md Definition 7](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/definitions.md)
and closes the remaining typed-state ambiguity in
[migration.md G6](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/migration.md).

## Preconditions

- Sessions 00:
  - [00-trajectory-layout-operation-matrix.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/00-trajectory-layout-operation-matrix.md)
  - [00-environment-builder-contract.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/00-environment-builder-contract.md)
  are complete.

## Current-Branch State

- `StateLayout` already includes `TranslationalMass7`, but maneuver-aware mass
  handling can still fall back to raw index conventions.
- `VariationalDynamics` still exists as a separate seam.
- The architecture needs one explicit state-family system even if some
  implementation traits remain transitional.

## Scope

### 1. Freeze the supported minimum state families

- Keep the architecture-level state families explicit:
  - `Translational6`
  - `TranslationalMass7`
  - `Variational42`
  - `Arbitrary`

### 2. Route maneuver-aware contributors through explicit state families

- Continuous thrust and mass-depletion runtime contributors must target the
  explicit mass-augmented state family, not raw `y[6]` assumptions.
- Any typed contributor interface must align with `StateLayout` semantics.

### 3. Demote separate state-family seams

- `VariationalDynamics` may survive as a transitional implementation seam, but
  it must not define a second architecture-level state system.

### 4. Add tests

- Add tests covering:
  - mass-augmented finite-thrust state handling
  - layout preservation through maneuver-aware propagation
  - rejection of raw-index-only paths in architecture-facing contributors

## Constraints

- Do not introduce new augmented state families in this session.
- Do not implement attitude dynamics here.
- Do not change trajectory/report ownership boundaries.

## Acceptance criteria

- `cargo test -p native-core` passes.
- `TranslationalMass7` is the explicit minimum mass-coupled physical state
  family used by maneuver-aware runtime contributors.
- New maneuver-aware runtime code does not depend on raw `y[6]` conventions in
  architecture-facing paths.
- `VariationalDynamics` does not remain the only place where augmented-state
  semantics are defined.

## Out of scope

- Attitude-augmented state layouts.
- Python facade alignment.
- Propagation maneuver reporting.
