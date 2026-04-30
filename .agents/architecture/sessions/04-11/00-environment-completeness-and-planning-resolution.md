# Session 00 - Environment Completeness And Planning Resolution

## Goal

Make environment completeness a resolution-time invariant and remove duplicate
planning-side environment materialization. This session implements
[definitions.md Definition 2](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-11/definitions.md)
and addresses
[migration.md G2](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-11/migration.md).

## Preconditions

- [00-validated-scenario-and-propagation-request-hardening.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-11/00-validated-scenario-and-propagation-request-hardening.md)
  is complete.

## Current-Branch State

- `resolve_environment(...)` can still return environments that enumerate bodies
  without complete provider/metadata materialization.
- `PlanningService::prepare` still resolves the same scenario twice.
- Some planning/environment consumers still rely on late failure or silent
  fallback behavior.

## Scope

### 1. Enforce environment completeness at resolution time

- If a body is addressable through `body_order` or downstream canonical lookup,
  ensure required metadata/providers exist or fail immediately.
- Remove or narrow any nominally “resolved” environment shape that still defers
  obvious completeness failures.

### 2. Remove duplicate planning resolution

- Collapse planning-side scenario resolution so one authoritative
  `ResolvedEnvironment` is reused through `PreparedPlanningContext`.
- Do not preserve duplicate “seed environment” and “full environment” material
  paths as accepted steady state.

### 3. Remove silent fallback from missing resolved metadata

- Replace radius/provider fallbacks that fabricate default values with explicit
  validation/runtime failure at the correct boundary.
- Keep canonical consumers strict once the environment is supposed to be
  resolved.

### 4. Add regression coverage

- Add tests proving incomplete environment resolution fails before downstream
  event/planning preparation.
- Add tests proving planning resolves a scenario once for its canonical
  prepared context.

## Constraints

- Do not redesign the declarative scenario boundary here.
- Do not move transfer canonicalization into this session.
- Do not preserve incomplete `ResolvedEnvironment` as a supported runtime shape.

## Acceptance Criteria

- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- Native-core tests prove missing provider/metadata state fails in
  `resolve_environment(...)`.
- Native-core tests prove planning does not resolve the same scenario twice in
  the canonical prepared path.

## Out Of Scope

- Facade-level propagation policy cleanup.
- Transfer request/result redesign.
