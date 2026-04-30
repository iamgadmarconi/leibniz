# Session 00 - Trajectory Coverage Baseline

## Goal
Existing trajectory interpolation, frame conversion, and metadata
propagation paths have test coverage that will catch regressions during the
structural sessions that follow.

## Preconditions
- None.

## Scope
- Review `native/core/src/trajectory/mod.rs` tests; confirm coverage for:
  - `Trajectory::new()` construction with valid and invalid inputs
  - `state_at_index()` for in-range and out-of-range indices
  - `sample_at()` with and without derivative data (Hermite vs linear)
  - `transform_frame()` for at least one inertial-to-inertial conversion
  - `dimensionalize()` for nondimensional CR3BP trajectories
  - `to_target_frame()` with and without scaling
  - `with_states()`, `with_derivatives()` builder methods
  - Metadata preservation across `sample_at()` and `transform_frame()`
- Review `native/core/src/access/provider.rs` tests; confirm
  `StateProvider for Trajectory` is covered at knot points and midpoints.
- Review `native/python/src/types/trajectory.rs`; confirm the Python
  binding constructor, `sample_at`, `resample`, `interpolate_at`, and
  `to_frame` have at least one test each (or are exercised by integration
  tests in `python/tests/`).
- Add missing coverage if any of the above are not tested.
- Verify `cargo test -p native-core` passes as the baseline gate.

## Constraints
- Do not rename, restructure, or delete any type or function.
- Do not change any public API or behavior.

## Acceptance criteria
- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `git grep -n "#\[test\]" -- native/core/src/trajectory/mod.rs` returns at
  least 5 matches (construction, index access, interpolation, frame
  conversion, metadata preservation).
- `git grep -n "#\[test\]" -- native/core/src/access/provider.rs` returns at
  least 3 matches (trajectory `state_at`, `time_bounds`, trait object
  safety).

## Out of scope
- Changing `Trajectory` fields or API surface.
- Changing `StateLayout` definitions.
- Any Python API changes.
