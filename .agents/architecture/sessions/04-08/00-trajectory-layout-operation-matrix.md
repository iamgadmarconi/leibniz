# Session 00 - Trajectory Layout Operation Matrix

## Goal

Make the `StateLayout` operation matrix explicit and enforced in native core
and bindings. This session implements
[definitions.md Definition 7A](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/definitions.md)
so later 04-10 state-contract work has a fixed behavioral target.

## Preconditions

- [definitions.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/definitions.md)
  is authoritative for 04-10 session authoring.
- Typed point-query support already exists in native core and bindings.

## Current-Branch State

- `Trajectory` is already the canonical state-history object.
- `StateLayout` already includes `Translational6`, `TranslationalMass7`,
  `Variational42`, and `Arbitrary`.
- The remaining gap is that not every helper has the same explicit per-layout
  allow/reject/preserve behavior.

## Scope

### 1. Enforce the per-layout operation matrix in native core

- Implement the explicit allow/reject rules for:
  - `state_at(t)` / `interpolate_at(t)`
  - `sample_at(times)` / `resample(grid)`
  - translational projections
  - frame conversion
  - local orbital transforms
  - export/diagnostic helpers

### 2. Remove `dim`-only semantic dispatch

- Any helper that makes a semantic decision from raw `dim` alone must switch to
  `StateLayout`.
- `dim` may remain a storage/shape fact, but not the semantic authority.

### 3. Align binding behavior

- Bindings and high-level wrappers must preserve native layout behavior.
- If an operation is rejected in native core for a layout, Python must surface
  that same rejection rather than guessing or flattening.

### 4. Add matrix-driven tests

- Add tests for each supported layout and operation pair.
- Add explicit rejection tests for unsupported layout/operation combinations.

## Constraints

- Do not introduce new state-layout families in this session.
- Do not redesign `SpacecraftState`.
- Do not redesign propagation result ownership.

## Acceptance criteria

- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- Semantic trajectory helpers branch on `StateLayout`, not on `dim` alone.
- Unsupported frame-conversion and local-orbital operations reject explicitly
  for `Variational42` and `Arbitrary` unless a helper documents a narrower
  supported projection.

## Out of scope

- New augmented state families.
- Finite-thrust integration.
- Propagation response reporting.
