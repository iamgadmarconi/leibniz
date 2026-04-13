# Session 02 - Layout-Aware Guards

## Goal
Frame conversion and interpolation operations on `Trajectory` branch on
`metadata.state_layout` rather than raw `dim`, closing the gap identified in
[trajectory.md B.3](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/trajectory.md)
and
[trajectory.md B.5](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/trajectory.md):
"frame conversion is layout-aware and must reject unsupported state layouts
rather than guessing from `dim`."

After this session, a `Variational42` trajectory is explicitly rejected by
frame conversion (because only the translational prefix is convertible and
the full-state conversion has not been implemented), rather than rejected
with a generic "dim must be 6" error.

## Preconditions
- Session 01 (StateLayout Consolidation) is complete.
- A single canonical `StateLayout` enum is in
  `native/core/src/state_layout.rs`.
- `cargo test -p native-core` passes.

## Scope

### 1. Replace dim checks with layout checks in frame conversion

- Modify `native/core/src/trajectory/mod.rs`, `transform_frame()`:
  replace the call to `flat_to_states6(&self.states_flat, self.dim)?`
  with a layout guard:
  ```rust
  match self.metadata.state_layout {
      StateLayout::Translational6 => { /* proceed with flat_to_states6 */ }
      StateLayout::Variational42 => {
          return Err(LeibnizError::validation(
              "frame conversion for Variational42 trajectories is not yet \
               supported; convert the translational prefix separately"
          ));
      }
      StateLayout::Arbitrary => {
          return Err(LeibnizError::validation(
              "frame conversion requires a known state layout, got Arbitrary"
          ));
      }
  }
  ```
  After the guard, `flat_to_states6` can assume dim == 6 because
  `Translational6` guarantees it. The dim check inside `flat_to_states6`
  becomes a defensive assertion rather than the primary guard.

- Apply the same pattern to `dimensionalize()` and
  `transform_to_local_orbital()`.

### 2. Document interpolation layout semantics

- Add a doc comment to `Trajectory::sample_at()` stating the layout
  policy:
  - `Translational6`: all 6 components are interpolated
    (Hermite or linear).
  - `Variational42`: all 42 components are interpolated. This is
    mathematically valid for resampling but callers should be aware the
    STM block is interpolated element-wise, which may not preserve
    symplecticity.
  - `Arbitrary`: all components interpolated without semantic guarantees.
- Do not change the interpolation behavior. The documentation makes the
  current behavior explicit policy, which is the requirement in
  [trajectory.md B.4](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/trajectory.md).

### 3. Tests

- Add a test that constructs a `Variational42` trajectory (dim=42) and
  verifies that `transform_frame()` returns an error mentioning
  "Variational42" (not "dim").
- Add a test that constructs an `Arbitrary` trajectory and verifies that
  `transform_frame()` returns an error mentioning "Arbitrary".
- Add a test that `sample_at()` succeeds for a `Variational42` trajectory
  (interpolation is valid; only frame conversion is rejected).
- Verify all existing `Translational6` frame conversion tests pass
  unchanged.

## Constraints
- Do not change the interpolation algorithm or results for any layout.
- Do not implement frame conversion for `Variational42` (that is future
  scope for when the translational-prefix extraction is designed).
- Do not change `flat_to_states6()` signature; it remains a private helper
  called after the layout guard.
- Do not change public Python API or binding signatures.
- Retain `flat_to_states6()` dim assertion as a defensive secondary check.

## Acceptance criteria
- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `git grep -n "state_layout" -- native/core/src/trajectory/mod.rs` returns
  at least 3 new matches in the frame conversion methods (one per method
  that previously checked only `dim`).
- A test in `native/core/src/trajectory/mod.rs` verifies that
  `transform_frame()` on a `Variational42` trajectory returns an error
  containing "Variational42".
- A test verifies that `transform_frame()` on an `Arbitrary` trajectory
  returns an error containing "Arbitrary".
- A test verifies that `sample_at()` succeeds on a `Variational42`
  trajectory.

## Out of scope
- Implementing frame conversion for the translational prefix of
  `Variational42` trajectories.
- Changing interpolation behavior for any layout.
- Out-of-bounds policy (session 04).
