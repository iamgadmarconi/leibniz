# Session 01 - StateLayout Consolidation

## Goal
Establish a single canonical `StateLayout` enum referenced by both the
dynamics layer and the spacecraft/trajectory layer. The current codebase has
two divergent definitions:

- `native/core/src/dynamics/context.rs` line 17:
  `StateLayout { Translational6, Variational42, Arbitrary }`
- `native/core/src/spacecraft.rs` line 124:
  `StateLayout { Translational6 }`

This duplication is the root cause of the gap identified in
[trajectory.md B.3](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/trajectory.md):
"trajectory consumers must branch on `StateLayout`, not on raw `dim` alone,
when semantics matter." The two enums disagree on what layouts exist, making
it impossible for `SpacecraftState` to represent trajectories that use
`Variational42` or `Arbitrary` layouts.

## Preconditions
- Session 00 (Trajectory Coverage Baseline) is complete.
- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.

## Scope

### 1. Promote `StateLayout` to a shared module

The canonical definition should live in a location importable by both
`dynamics` and `spacecraft` without a circular dependency.

- Create `native/core/src/state_layout.rs` containing the `StateLayout`
  enum with all three variants: `Translational6`, `Variational42`,
  `Arbitrary`.
- Add `expected_dim()` method on the shared enum:
  ```rust
  impl StateLayout {
      pub fn expected_dim(self) -> Option<usize> {
          match self {
              Self::Translational6 => Some(6),
              Self::Variational42 => Some(42),
              Self::Arbitrary => None,
          }
      }
  }
  ```
- Re-export from `native/core/src/dynamics/context.rs` via
  `pub use crate::state_layout::StateLayout;` so that all existing
  `use dynamics::context::StateLayout` imports continue to compile.
- Export from the crate root (`native/core/src/lib.rs`) as
  `pub mod state_layout;`.

### 2. Remove the spacecraft-local `StateLayout`

- Delete the `StateLayout` enum and its `impl` block from
  `native/core/src/spacecraft.rs` (lines 124-135).
- Replace with `use crate::state_layout::StateLayout;`.
- Update `SpacecraftState` to use the shared enum. The existing
  `Translational6` variant name is unchanged, so
  `SpacecraftState::translational()` continues to compile.
- The spacecraft-local `expected_dim()` method (returning `usize`) is
  replaced by the shared `expected_dim()` method (returning
  `Option<usize>`). Update call sites to unwrap where the variant is
  known, or handle `None` for `Arbitrary`.

### 3. Update all imports

- Search for all `use ... StateLayout` imports across `native/core/src/`
  and `native/python/src/`. Update any that reference the deleted
  spacecraft-local definition.
- Verify that `TrajectoryMetadata.state_layout` and
  `SpacecraftState.state_layout` now use the same type.

### 4. Tests

- Verify that `SpacecraftState::translational()` still works with the
  shared `StateLayout::Translational6`.
- Add a compile-time test (or static assertion) that
  `TrajectoryMetadata.state_layout` and `SpacecraftState.state_layout`
  are the same type (a function that accepts both proves it).
- Verify all existing tests pass unchanged.

## Constraints
- Do not add new `StateLayout` variants in this session. Variant extension
  is the concern of spacecraft session 01 (Extended State Layout).
- Do not change the `DynamicsContext` struct or its constructors.
- Do not change public Python API or binding signatures.
- The re-export from `dynamics::context` must be preserved so existing
  import paths continue to work.

## Acceptance criteria
- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `git grep -rn "pub enum StateLayout" -- native/core/src/` returns
  exactly one match (in `state_layout.rs`).
- `git grep -n "use crate::state_layout::StateLayout" -- native/core/src/spacecraft.rs`
  returns one match.
- `git grep -n "pub use crate::state_layout::StateLayout" -- native/core/src/dynamics/context.rs`
  returns one match.

## Out of scope
- Adding new layout variants (`TranslationalMass7`, attitude layouts).
- Typed point-query materializer (spacecraft session 02).
- Layout-aware frame conversion guards (trajectory session 02).
