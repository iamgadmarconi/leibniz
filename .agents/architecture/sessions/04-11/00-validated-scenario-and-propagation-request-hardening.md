# Session 00 - Validated Scenario And Propagation Request Hardening

## Goal

Make `ScenarioSpec` a truly enforced value object and harden the canonical
scenario-backed `PropagationRequest` into a concrete, non-nullable contract.
This session implements
[definitions.md Definition 1](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-11/definitions.md)
and addresses
[migration.md G1](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-11/migration.md).

## Preconditions

- [definitions.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-11/definitions.md)
  is authoritative for 04-11 session authoring.
- `cargo test -p native-core` passes on the current branch.
- `cargo test -p native-python` passes on the current branch.

## Current-Branch State

- `ScenarioSpec` still exposes public fields.
- Canonical `PropagationRequest` still stores core scenario-backed fields as
  `Option<_>`.
- Compatibility-era shape still survives in native core even though the
  canonical path is already typed.

## Scope

### 1. Enforce validated `ScenarioSpec` construction

- Remove or internalize public writable fields that allow bypassing
  `ScenarioSpec::new(...)` / validated construction.
- Keep canonical invariants enforced at construction and boundary entry.
- Update direct consumers to work through validated accessors/builders instead
  of raw field mutation.

### 2. Harden canonical scenario-backed `PropagationRequest`

- Make the scenario-backed request shape concrete for `spacecraft`,
  `initial_state`, `scenario`, and `options`.
- Keep any compatibility/internal alternate shape private if it must survive
  temporarily.
- Do not preserve public nullability in the accepted architecture.

### 3. Keep public request composition typed and explicit

- Preserve `PropagationRequest` as the canonical native request boundary.
- Do not move composition semantics back into Python or bindings while removing
  internal nullability.
- Ensure the canonical request remains compatible with existing batch and
  service entrypoints.

### 4. Add regression coverage for the hardened boundary

- Add native-core tests proving invalid direct construction paths are closed.
- Add tests proving scenario-backed `PropagationRequest` cannot exist in a
  partially populated public shape.

## Constraints

- Do not redesign transfer or CR3BP service boundaries here.
- Do not bundle environment-completeness logic into this session.
- Do not preserve public compatibility fields just to avoid touchpoints.

## Acceptance Criteria

- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `git grep -n "pub .*: Option<" -- native/core/src/propagation/request.rs`
  returns no matches for canonical scenario-backed request fields.
- Native-core tests prove `ScenarioSpec` invariants cannot be bypassed through
  public field mutation.

## Out Of Scope

- Environment completeness and duplicate planning resolution.
- Hamiltonian typed transport.
- Python adapter/schema cleanup.
