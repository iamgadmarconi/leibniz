# Session 03 - Typed Point-Query Binding

## Goal
`PySpacecraftState` is exposed as the typed point-query result for
trajectory queries at the binding and Python layers. This closes the
dependency chain defined in
[trajectory.md B.2](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/trajectory.md)
step 3: "expose typed point-query results through bindings as
`PySpacecraftState`," and
[spacecraft.md D.2 item 1](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/spacecraft.md):
"Expose `PySpacecraftState` as the typed point-query result for
trajectories."

Today, Python trajectory queries return raw vectors or numpy arrays. After
this session, `Trajectory.state_at(t)` returns a `PySpacecraftState` with
typed position, velocity, frame, epoch, and optional mass/additional-state
fields.

## Preconditions
- Spacecraft session 02 (Trajectory State Materializer) is complete.
- `Trajectory::state_at(t) -> SpacecraftState` exists in native core.
- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.

## Scope

### 1. Extend `PySpacecraftState` for output use

- Modify `native/python/src/types/scenario_spec.rs`, `PySpacecraftState`;
  add optional output fields that the current input-only shape lacks:
  - `mass_kg: Option<f64>`
  - `additional_state: Vec<f64>`
  - `state_layout: String` (e.g. "translational6", "translational_mass7",
    "variational42")
- Add `PySpacecraftState::from_core_state(state: CoreSpacecraftState)` that
  populates all fields from the native value object.
- Keep the existing `PySpacecraftState::new()` constructor unchanged for
  input use.

### 2. Add `state_at` to the binding `Trajectory`

- Modify `native/python/src/types/trajectory.rs`; add a `state_at(t)`
  method on the binding `Trajectory` type that calls
  `self.inner.state_at(t)` and wraps the result in `PySpacecraftState`.
- Add `initial_state()` and `final_state()` convenience methods.

### 3. Expose through Python

- The Python `Trajectory` wrapper should surface `state_at(t)`,
  `initial_state()`, and `final_state()` returning `PySpacecraftState`.
- Update Python `PropagationResult` or trajectory wrappers as needed.

### 4. Tests

- Add binding-level tests verifying that `state_at(t)` on a propagated
  trajectory returns a `PySpacecraftState` with correct fields.
- Verify `initial_state()` and `final_state()` return expected values.
- Verify that existing Python trajectory access (raw arrays, numpy) is
  unchanged.

## Constraints
- Do not remove existing raw-vector trajectory access. The typed
  `state_at` is additive.
- Do not change `PropagationResponse` or `PropagationResult` structure.
- `PySpacecraftState` must remain usable as both an input DTO (for request
  construction) and an output DTO (for trajectory queries). The
  `from_core_state()` factory method is the output path; `new()` remains
  the input path.
- Do not change public Python API signatures for propagation request
  construction.

## Acceptance criteria
- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `git grep -n "fn state_at" -- native/python/src/types/trajectory.rs`
  returns at least one match.
- `git grep -n "from_core_state" -- native/python/src/types/scenario_spec.rs`
  returns at least one match.
- A binding-level test verifies that `state_at(t)` returns a
  `PySpacecraftState` with the expected position and velocity.
- All existing Python trajectory tests pass unchanged.

## Out of scope
- Migrating all Python consumers from raw arrays to typed state queries.
- Frame conversion on `PySpacecraftState`.
- `SpacecraftStateSample` as a separate type (the spec says
  `SpacecraftState` is the canonical query result;
  [trajectory.md B.2](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/trajectory.md)).
