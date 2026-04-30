# Session 03 - Binding Layout Contract

## Goal
The Python binding trajectory constructor propagates `state_layout`
faithfully from metadata rather than inferring it from `dim`, closing the
gap identified in
[trajectory.md B.3](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/trajectory.md):
"trajectory consumers must branch on `StateLayout`, not on raw `dim` alone,
when semantics matter."

The current binding constructor at
`native/python/src/types/trajectory.rs` lines 87-93:
```rust
state_layout: if dim == 6 {
    StateLayout::Translational6
} else if dim == 42 {
    StateLayout::Variational42
} else {
    StateLayout::Arbitrary
}
```
is the exact anti-pattern the spec warns against.

## Preconditions
- Session 01 (StateLayout Consolidation) is complete.
- A single canonical `StateLayout` enum is available.
- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.

## Scope

### 1. Accept explicit `state_layout` in the Python binding constructor

- Modify `native/python/src/types/trajectory.rs`, `Trajectory::new()`:
  add an optional `state_layout: Option<&str>` parameter (keyword-only).
- When provided, parse the string to `StateLayout`:
  - `"translational6"` -> `StateLayout::Translational6`
  - `"variational42"` -> `StateLayout::Variational42`
  - `"arbitrary"` -> `StateLayout::Arbitrary`
  - Unknown values -> `PyValueError`
- When not provided, fall back to `StateLayout::Arbitrary`.
  Do **not** infer from `dim`. Trajectories constructed from raw numpy
  arrays in Python have no semantic layout unless the caller declares one.
  `Arbitrary` is the safe default per
  [trajectory.md B.3](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/trajectory.md).

### 2. Expose `state_layout` as a read-only property

- Add a `#[getter]` on `Trajectory`:
  ```rust
  #[getter]
  fn state_layout(&self) -> &str {
      match self.inner.metadata().state_layout {
          StateLayout::Translational6 => "translational6",
          StateLayout::Variational42 => "variational42",
          StateLayout::Arbitrary => "arbitrary",
      }
  }
  ```
- This allows Python consumers to inspect trajectory semantics without
  relying on `dim`.

### 3. Preserve layout through internal construction paths

- Verify that trajectories constructed inside the bindings layer (e.g.
  `PropagationResult` extracting trajectory from `PropagationResponse`)
  carry the correct `state_layout` from native core without re-inferring.
  This should already be the case since those paths wrap `CoreTrajectory`
  directly. Confirm with a test.

### 4. Update `interpolate_at` return contract

- `Trajectory::interpolate_at(t)` currently returns `Vec<f64>`. This is
  the raw-vector surface identified in
  [trajectory.md A.3](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/trajectory.md).
  Do not change the return type in this session (typed point-query is
  spacecraft session 03), but add a doc comment noting the typed
  alternative will replace this.

### 5. Tests

- Add a test that constructs a `Trajectory` from Python with
  `state_layout="translational6"` and verifies the getter returns
  `"translational6"`.
- Add a test that constructs a `Trajectory` without `state_layout` and
  verifies the getter returns `"arbitrary"`.
- Add a test that a trajectory returned from native propagation carries
  the correct layout (not `"arbitrary"`).
- Verify all existing Python binding tests pass unchanged.

## Constraints
- Do not change the `Trajectory` constructor signature beyond adding the
  optional `state_layout` parameter.
- Do not change `CoreTrajectory` fields or behavior.
- Do not implement typed point-query (`interpolate_at` ->
  `SpacecraftState`). That is spacecraft session 03.
- Existing code that constructs `Trajectory` without `state_layout` must
  continue to work (the parameter is optional).

## Acceptance criteria
- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `git grep -n "if dim == 6" -- native/python/src/types/trajectory.rs`
  returns no matches.
- `git grep -n "if dim == 42" -- native/python/src/types/trajectory.rs`
  returns no matches.
- `git grep -n "state_layout" -- native/python/src/types/trajectory.rs`
  returns at least 3 matches (constructor parameter, getter, metadata
  plumbing).
- A test verifies the `state_layout` getter on a Python-constructed
  trajectory.
- A test verifies the `state_layout` getter on a propagation-produced
  trajectory.

## Out of scope
- Typed point-query binding (spacecraft session 03).
- Python API changes beyond the new optional parameter and getter.
- Layout-aware frame conversion (trajectory session 02; this session is
  independent).
