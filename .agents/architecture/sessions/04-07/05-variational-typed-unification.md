# Session 05 - Variational Typed Unification

## Goal
Variational/STM dynamics declare their augmented state representation through
the `DynamicsState` + `TypedDynamics` contract introduced in Session 04. The
current standalone `VariationalDynamics` trait is connected to the typed state
system rather than existing as an isolated extension. This closes the gap
identified in
[dynamics.md section A.1](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/dynamics.md):
"the separate `VariationalDynamics` trait has not yet been unified into one
clearly documented typed state contract for model authors."

## Preconditions
- Sessions 00 through 04 are complete.
- `DynamicsState`, `TypedDynamics`, `TranslationalState6`, and
  `TypedDynamicsAdapter` exist and are tested.

## Scope

### 1. Introduce `VariationalState42`

- Add to `native/core/src/dynamics/state.rs`:
  ```rust
  #[derive(Clone)]
  pub struct VariationalState42 {
      pub base: TranslationalState6,
      pub stm_flat: [f64; 36],
  }

  impl DynamicsState for VariationalState42 {
      const DIM: usize = 42;
      fn layout() -> StateLayout { StateLayout::Variational42 }
  }
  ```

### 2. Implement `TypedDynamics` for CR3BP variational model

- Modify `native/core/src/dynamics/cr3bp.rs`; implement `TypedDynamics`
  for `Cr3bpVariational` (or the equivalent variational model struct) with
  `State = VariationalState42`.
- The `rhs_typed()` implementation should decode the 42-element state into
  `VariationalState42`, compute the base 6D RHS plus the 36D STM derivative,
  and write the full 42-element output.

### 3. Connect `VariationalDynamics` to typed contracts

- Modify `native/core/src/dynamics/variational.rs`; add a blanket or manual
  bridge so that `VariationalDynamics` implementors that also implement
  `TypedDynamics` with an augmented state can share computation.
- The goal is not to delete `VariationalDynamics` but to ensure that the
  augmented state shape is declared through `DynamicsState` rather than
  inferred from raw slice lengths.
- Update `StmPropagationResult` extraction to use the typed state's
  `split` semantics where practical.

### 4. Update STM propagation paths

- Modify `native/core/src/dynamics/cr3bp.rs`; ensure `compute_stm()` and
  `compute_monodromy()` use the variational model through the typed path
  (or at minimum, the model they construct declares `VariationalState42`).
- Verify that the manifold computation in `native/core/src/cr3bp/manifolds.rs`
  continues to work (it uses a local `VariationalPropagationModel` struct
  that implements `DynamicsModel` directly — this is acceptable as an
  internal seam but should return `DynamicsContext::variational()`).

### 5. Tests

- Add round-trip tests for `VariationalState42` encode/decode.
- Verify CR3BP STM propagation produces identical results through the typed
  variational path.
- Verify `compute_monodromy()` is unaffected.

## Constraints
- `VariationalDynamics` trait may remain as a parallel interface for now.
  This session connects it to the typed state system; full replacement is
  a future concern.
- Do not change public Python API or binding signatures.
- Do not change the manifold computation in `cr3bp/manifolds.rs` beyond
  ensuring its internal model returns proper `DynamicsContext`.
- Bit-identical STM results are required.

## Acceptance criteria
- `cargo test -p native-core` passes.
- `git grep -n "pub struct VariationalState42" -- native/core/src/dynamics/` returns one match.
- `git grep -n "impl DynamicsState for VariationalState42" -- native/core/src/dynamics/` returns one match.
- `git grep -n "impl TypedDynamics for.*Variational" -- native/core/src/dynamics/cr3bp.rs` returns one match.
- All existing CR3BP and STM tests pass unchanged.

## Out of scope
- Typed state for future augmented states (mass, attitude).
- Generalizing `VariationalState<Base, N>` with const generics. The concrete
  `VariationalState42` is sufficient for now; the generic form is a future
  evolution noted in
  [dynamics.md section B.2](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/dynamics.md).
- Maneuver force seam (Session 06).
