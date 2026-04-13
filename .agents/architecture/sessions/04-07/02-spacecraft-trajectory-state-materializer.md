# Session 02 - Trajectory State Materializer

## Goal
`Trajectory` exposes a `state_at(t) -> SpacecraftState` method that
materializes a typed state value object from an interpolated time query.
This closes the dependency chain defined in
[trajectory.md B.2](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/trajectory.md):
"define native-core `SpacecraftState` (done), then add native trajectory
point-query materializers that decode `states_flat + state_layout ->
SpacecraftState`."

Today, trajectory point access returns raw slices (`state_at_index(i) ->
&[f64]`) or another `Trajectory` (`sample_at(&times)`). There is no method
that produces the canonical `SpacecraftState` value object. The point-query
policy in
[trajectory.md B.2](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/trajectory.md)
requires that `state_at(t)` returns the full logical state represented by the
trajectory layout, not a silent truncation to the translational prefix.

## Preconditions
- Spacecraft session 01 (Extended State Layout) is complete.
- `SpacecraftState` has optional `mass_kg`, `attitude`, `angular_rate`, and
  `additional_state` fields.
- `StateLayout` has `Translational6`, `TranslationalMass7`, and
  `Variational42` variants.
- `cargo test -p native-core` passes.

## Scope

### 1. Add `Trajectory::state_at(t)` materializer

- Modify `native/core/src/trajectory/mod.rs`; add:
  ```rust
  pub fn state_at(&self, t: f64) -> LeibnizResult<SpacecraftState> { ... }
  ```
- Implementation: interpolate the state vector at `t` using the existing
  interpolation infrastructure (`sample_at` or direct Hermite/linear
  interpolation on the knot data), then decode the flat vector into a
  `SpacecraftState` based on `self.metadata.state_layout`.
- Decoding rules:
  - `Translational6`: position + velocity
  - `TranslationalMass7`: position + velocity + mass_kg
  - `Variational42`: position + velocity + 36-element additional_state
- Frame metadata: derive `TimeTag` from `self.metadata.epoch_et` and `t`.
  Derive `FrameSpec` from `self.frame`.

### 2. Add `Trajectory::state_at_index(i)` typed variant

- Modify `native/core/src/trajectory/mod.rs`; add:
  ```rust
  pub fn typed_state_at_index(&self, i: usize) -> LeibnizResult<SpacecraftState> { ... }
  ```
- Implementation: extract the flat state slice at index `i` and decode
  using the same layout logic as `state_at(t)`.

### 3. Add `Trajectory::initial_state()` and `final_state()` helpers

- Convenience methods that call `typed_state_at_index(0)` and
  `typed_state_at_index(n_points - 1)`.

### 4. Tests

- Add unit tests for:
  - `state_at(t)` on a two-body trajectory returns a `SpacecraftState` with
    `StateLayout::Translational6`, correct position/velocity, and
    appropriate `TimeTag`/`FrameSpec`.
  - `state_at(t)` interpolates between knots (not just at knot times).
  - `initial_state()` and `final_state()` match the first and last knot
    data.
  - `state_at(t)` outside the trajectory time span returns an error.
  - A variational trajectory returns a `SpacecraftState` with
    `StateLayout::Variational42` and populated `additional_state`.

## Constraints
- Do not change `Trajectory` storage format (`states_flat`, `times`).
- Do not change `PropagationResponse` fields.
- Do not change existing `sample_at()` or raw `states_flat()` accessors.
- The materializer is additive; all existing trajectory consumers continue
  to work through raw access.
- Interpolation should use the existing Hermite path when derivatives are
  available, linear otherwise.

## Acceptance criteria
- `cargo test -p native-core` passes.
- `git grep -n "fn state_at" -- native/core/src/trajectory/mod.rs` returns
  at least one match.
- `git grep -n "fn initial_state" -- native/core/src/trajectory/mod.rs`
  returns at least one match.
- `git grep -n "fn final_state" -- native/core/src/trajectory/mod.rs`
  returns at least one match.
- A test verifies that `state_at(t)` on a propagated trajectory returns a
  `SpacecraftState` whose `to_state_vector()` matches the interpolated flat
  data.
- All existing trajectory and propagation tests pass unchanged.

## Out of scope
- Exposing `state_at` through bindings (session 03).
- Frame conversion on the materialized state.
- Changing trajectory storage to `Vec<SpacecraftState>`.
