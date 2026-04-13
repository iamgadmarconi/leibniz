# Session 01 - CR3BP Typed Service Entry And System DTO

## Goal

Make public CR3BP entrypoints adapter-only by routing them through one typed
native service boundary with explicit system DTO/value objects. This session
implements
[definitions.md Definition 4](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-11/definitions.md)
and addresses
[migration.md G4](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-11/migration.md).

## Preconditions

- Sessions 00 are complete.

## Current-Branch State

- Major CR3BP workflows already go through `Cr3bpService`.
- Public initial-condition entry still calls deep helper functions directly.
- Public CR3BP system transport is still fragmented across raw IDs,
  descriptors, and raw `mu`.
- `convert_cr3bp_output(...)` still survives as a parallel public contract.

## Scope

### 1. Introduce one explicit public CR3BP system/request DTO family

- Converge public CR3BP system transport on explicit native-owned system
  DTO/value objects.
- Stop mixing raw `system_id`, descriptor, and raw `mu` shapes at the public
  service boundary.

### 2. Route public initial-condition entry through `Cr3bpService`

- Add or finish a typed native service entrypoint for corrected initial
  conditions / seeds.
- Remove direct binding calls to deep helper graphs from supported public
  entrypoints.

### 3. Delete parallel CR3BP public conversion contracts

- Remove or quarantine `convert_cr3bp_output(...)` as a noncanonical public
  contract.
- Keep any surviving conversion logic strictly secondary to canonical native
  results.

### 4. Add regression coverage

- Add native-python tests proving every supported public CR3BP entrypoint calls
  one typed native service boundary.
- Add tests proving dynamic-system support survives the new DTO family.

## Constraints

- Do not redesign CR3BP history ownership in this session.
- Do not move transfer result redesign into this session.

## Acceptance Criteria

- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `git grep -n "lissajous_seed\\|corrected_initial_condition" -- native/python/src/bindings/cr3bp.rs`
  returns no matches on supported public entrypoints.
- Public CR3BP tests prove one typed native service boundary owns corrected
  initial-condition entry.

## Out Of Scope

- CR3BP bounded-history canonicalization.
- Transfer integration cleanup beyond typed CR3BP entry.
