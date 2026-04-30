# Session 01 - Extended State Layout

## Goal
`SpacecraftState` carries optional mass, attitude, angular rate, and
additional state fields, and `StateLayout` declares the corresponding
variants, so that finite-burn, variational, and future attitude-augmented
trajectories can be represented through the canonical state value object.
This closes the gaps identified in
[spacecraft.md C.1](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/spacecraft.md):
"`SpacecraftState` should represent the full logical propagated state, not
only the translational prefix."

The `StateLayout` enum must stay aligned with the `DynamicsState` types
introduced in dynamics sessions 04 and 05 (`TranslationalState6`,
`VariationalState42`) so that trajectory metadata and spacecraft state
agree on layout semantics.

## Preconditions
- Dynamics session 05 (Variational Typed Unification) is complete.
- `TranslationalState6` and `VariationalState42` exist as `DynamicsState`
  types.
- `cargo test -p native-core` passes.

## Scope

### 1. Extend `StateLayout`

- Modify `native/core/src/spacecraft.rs`; add variants:
  ```rust
  pub enum StateLayout {
      Translational6,
      TranslationalMass7,
      Variational42,
  }
  ```
- Update `StateLayout::expected_dim()` for each variant.

### 2. Extend `SpacecraftState`

- Modify `native/core/src/spacecraft.rs`; add optional fields:
  ```rust
  pub struct SpacecraftState {
      pub time: TimeTag,
      pub frame: FrameSpec,
      pub state_layout: StateLayout,
      pub position: [f64; 3],
      pub velocity: [f64; 3],
      pub mass_kg: Option<f64>,
      pub attitude: Option<[f64; 4]>,
      pub angular_rate: Option<[f64; 3]>,
      pub additional_state: Vec<f64>,
  }
  ```
- Update `SpacecraftState::translational()` to set all optional fields to
  `None` / empty. Existing call sites remain unchanged.
- Add `SpacecraftState::translational_mass()` constructor that populates
  `mass_kg` and uses `StateLayout::TranslationalMass7`.
- Add `SpacecraftState::from_state_vector()` to dispatch on vector length:
  6 -> `Translational6`, 7 -> `TranslationalMass7`, 42 -> `Variational42`.
- Update `SpacecraftState::to_state_vector()` to include optional fields
  when present, respecting `state_layout`.
- Update `SpacecraftState::validate()` to check that optional fields are
  consistent with `state_layout` (e.g. `TranslationalMass7` requires
  `mass_kg.is_some()`).

### 3. Update bindings

- Modify `native/python/src/types/scenario_spec.rs`, `PySpacecraftState`;
  update `to_core_state()` to handle 7-element state vectors when mass is
  included.
- Keep 6-element as the default path. Do not require Python callers to
  change for translational-only propagation.

### 4. Tests

- Add unit tests for:
  - `SpacecraftState::translational_mass()` construction and round-trip
  - `SpacecraftState::from_state_vector()` with 6, 7, and 42 element inputs
  - `SpacecraftState::validate()` rejects mismatched layout/fields
  - `StateLayout::expected_dim()` for all variants
- Verify all existing propagation tests pass unchanged.

## Constraints
- Existing `SpacecraftState::translational()` call sites must compile
  unchanged. Optional fields default to `None` / empty.
- Do not change `PropagationService` or `PropagationRequest` behavior.
- Do not change the trajectory `states_flat` storage format.
- `attitude` and `angular_rate` fields are declared but not populated by
  any propagation path in this session. They reserve the architectural seam
  for future attitude propagation.
- `Variational42` layout decodes the 36-element STM block into
  `additional_state`. No separate STM field is introduced.

## Acceptance criteria
- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `git grep -n "TranslationalMass7" -- native/core/src/spacecraft.rs`
  returns at least one match.
- `git grep -n "Variational42" -- native/core/src/spacecraft.rs` returns
  at least one match.
- `git grep -n "mass_kg:" -- native/core/src/spacecraft.rs` returns at
  least one match inside `SpacecraftState`.
- `git grep -n "additional_state:" -- native/core/src/spacecraft.rs`
  returns at least one match inside `SpacecraftState`.
- All existing propagation and spacecraft tests pass unchanged.

## Out of scope
- Populating `mass_kg` during finite-burn propagation (depends on dynamics
  session 06 ManeuverForceSpec and a future mass-depletion model).
- Populating `attitude` / `angular_rate` during propagation (future ADCS
  model).
- Changing trajectory storage format from flat vectors.
- `FrameSpec` origin/axes decomposition (low-priority; current `name` +
  `semantics` is sufficient for all active propagation modes).
