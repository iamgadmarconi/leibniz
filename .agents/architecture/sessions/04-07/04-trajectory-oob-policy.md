# Session 04 - Out-of-Bounds Policy

## Goal
Out-of-bounds trajectory query behavior is documented as explicit
native-core policy and tested as a contract, closing the gap identified in
[trajectory.md B.7](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/trajectory.md):
"Out-of-bounds behavior must be a native-core policy, not a Python
accident."

The current implementation clamps out-of-bounds queries to the nearest
boundary state. This behavior lives inside `resample_matrix()` /
`hermite_resample_matrix()` in
`native/core/src/numerics/interpolation.rs` but is not documented or
tested as an explicit contract.

## Preconditions
- Session 00 (Trajectory Coverage Baseline) is complete.
- `cargo test -p native-core` passes.

## Scope

### 1. Document the clamping policy on `Trajectory::sample_at()`

- Add an `# Out-of-bounds behavior` section to the doc comment on
  `Trajectory::sample_at()` in `native/core/src/trajectory/mod.rs`:
  ```
  /// # Out-of-bounds behavior
  ///
  /// Target times before the first knot are clamped to the first state.
  /// Target times after the last knot are clamped to the last state.
  /// This is explicit native-core policy, not an interpolation accident.
  ```

### 2. Document on `StateProvider for Trajectory`

- Add a doc comment on the `StateProvider` impl for `Trajectory` in
  `native/core/src/access/provider.rs` noting the same clamping policy
  applies to `state_at()` queries outside the trajectory time bounds.

### 3. Add explicit boundary tests

- Add tests in `native/core/src/trajectory/mod.rs`:
  - `sample_at()` with a target time before `times[0]` returns the first
    state.
  - `sample_at()` with a target time after `times[last]` returns the last
    state.
  - `sample_at()` with target times both inside and outside the range
    returns clamped values for the out-of-range entries and interpolated
    values for the in-range entries.
- Add tests in `native/core/src/access/provider.rs`:
  - `StateProvider::state_at()` with an epoch before `time_bounds().0`
    returns the first state.
  - `StateProvider::state_at()` with an epoch after `time_bounds().1`
    returns the last state.

### 4. Verify Python does not override the policy

- Confirm that `native/python/src/types/trajectory.rs` methods
  (`sample_at`, `interpolate_at`, `resample`) do not add their own
  boundary clamping or rejection. They should pass through to native core
  and inherit its policy. Add a comment in the binding noting this:
  ```rust
  // Out-of-bounds behavior: native core clamps to boundary state.
  // See Trajectory::sample_at() doc comment.
  ```

## Constraints
- Do not change the clamping behavior. This session documents and tests
  the existing behavior as policy.
- Do not add a configurable out-of-bounds policy. A future session may
  introduce `OutOfBoundsPolicy { Clamp, Error, Extrapolate }` if needed;
  this session establishes the baseline.
- Do not change public Python API or binding signatures.

## Acceptance criteria
- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `git grep -n "Out-of-bounds" -- native/core/src/trajectory/mod.rs`
  returns at least one match (the doc comment).
- A test in `native/core/src/trajectory/mod.rs` explicitly exercises
  `sample_at()` with a before-first-knot time and asserts the first-state
  result.
- A test in `native/core/src/trajectory/mod.rs` explicitly exercises
  `sample_at()` with an after-last-knot time and asserts the last-state
  result.
- A test in `native/core/src/access/provider.rs` exercises
  `StateProvider::state_at()` outside the trajectory time bounds.

## Out of scope
- Configurable out-of-bounds policy enum.
- Changing the clamping behavior.
- Error-on-out-of-bounds option.
