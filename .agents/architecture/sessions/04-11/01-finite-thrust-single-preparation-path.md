# Session 01 - Finite-Thrust Single Preparation Path

## Goal

Collapse continuous maneuver force lowering onto one canonical
`DynamicsRequest -> PreparedDynamics` path instead of rebuilding thrust-bearing
dynamics per command. This session addresses the dynamics half of
[migration.md G3](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-11/migration.md)
and the remaining lowering drift highlighted by the dynamics and maneuver
audits.

## Preconditions

- Sessions 00 are complete.

## Current-Branch State

- Coast dynamics are prepared once.
- Finite commands still rebuild their own thrust-bearing `DynamicsRequest` /
  `PreparedDynamics` path later in maneuver preparation.
- The architecture already wants one canonical lowering story for continuous
  maneuver forces.

## Scope

### 1. Use one canonical continuous-force lowering path

- Lower finite-thrust maneuver forces through one canonical
  `DynamicsRequest -> prepare_dynamics(...) -> PreparedDynamics` path.
- Remove the secondary “prepare coast, then rebuild thrust-bearing dynamics per
  command” shape from the accepted runtime model.

### 2. Keep maneuver semantics native and shared

- Preserve the native distinction between impulsive event actions and finite
  continuous-force contributions.
- Do not move maneuver-force composition back into adapters or specialized
  helper stacks.

### 3. Add regression coverage

- Add native-core tests proving finite-thrust preparation uses one canonical
  path.
- Add regression tests for mixed maneuver plans so continuous-force lowering
  does not regress while removing the duplicate path.

## Constraints

- Do not redesign the higher-level `ManeuverPlan` model here.
- Do not bundle Python report cleanup into this session.

## Acceptance Criteria

- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- Native-core tests prove finite-thrust force lowering happens through one
  canonical prepared-dynamics path.

## Out Of Scope

- Hamiltonian typed transport.
- Transfer request/result redesign.
