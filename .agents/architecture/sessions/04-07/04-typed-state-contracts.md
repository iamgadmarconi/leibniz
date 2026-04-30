# Session 04 - Typed State Contracts

## Goal
Model authors declare the state representation their dynamics operate on
through compile-time typed contracts. The current erased `PropagationDynamics`
boundary remains as the object-safe execution interface, but it is no longer
the *only* authoring surface. This implements the typed model contract defined
in
[dynamics.md section B.2](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/dynamics.md).

## Preconditions
- Sessions 00 through 03 are complete.
- `DynamicsBuilder` is the canonical preparation entry point.
- `DynamicsSpec` is the single declarative type at the scenario boundary.

## Scope

### 1. Introduce `DynamicsState` trait

- Create trait in `native/core/src/dynamics/state.rs`:
  ```rust
  pub trait DynamicsState: Clone + Send + Sync + 'static {
      const DIM: usize;
      fn layout() -> StateLayout;
  }
  ```
- Implement for the first concrete state family:
  ```rust
  #[derive(Clone)]
  pub struct TranslationalState6 {
      pub position: [f64; 3],
      pub velocity: [f64; 3],
  }

  impl DynamicsState for TranslationalState6 {
      const DIM: usize = 6;
      fn layout() -> StateLayout { StateLayout::Translational6 }
  }
  ```
- Export from `native/core/src/dynamics/mod.rs`.

### 2. Introduce `TypedDynamics` trait

- Add to `native/core/src/dynamics/state.rs` (or `mod.rs`):
  ```rust
  pub trait TypedDynamics: Send {
      type State: DynamicsState;

      fn name(&self) -> &'static str;
      fn rhs_typed(
          &self,
          t: f64,
          state: &Self::State,
          dy: &mut [f64],
      ) -> LeibnizResult<()>;
      fn context(&self) -> DynamicsContext;
  }
  ```

### 3. Implement adapter from `TypedDynamics` to `PropagationDynamics`

- Add to `native/core/src/dynamics/state.rs`:
  ```rust
  pub struct TypedDynamicsAdapter<T: TypedDynamics> {
      inner: T,
  }

  impl<T: TypedDynamics> DynamicsModel for TypedDynamicsAdapter<T> {
      fn name(&self) -> &'static str { self.inner.name() }
      fn dim(&self) -> usize { T::State::DIM }
      fn rhs(&self, t: f64, y: &[f64], dy: &mut [f64]) -> LeibnizResult<()> {
          // decode y into T::State, call rhs_typed, write dy
      }
      fn context(&self) -> DynamicsContext { self.inner.context() }
  }
  ```
  The adapter erases the typed contract into the object-safe
  `PropagationDynamics` boundary, as specified in
  [dynamics.md section B.2](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/dynamics.md).

### 4. Implement `TypedDynamics` for existing model families

- Modify `native/core/src/dynamics/two_body.rs`; implement `TypedDynamics`
  for `TwoBodyModel` with `State = TranslationalState6`.
- Modify `native/core/src/dynamics/cr3bp.rs`; implement `TypedDynamics`
  for `Cr3bpModel` with `State = TranslationalState6`.
- Modify `native/core/src/dynamics/n_body.rs`; implement `TypedDynamics`
  for `NBodyModel` with `State = TranslationalState6`.
- Each implementation's `rhs_typed()` should call the same core computation
  as the current `rhs()`. Refactor shared math into helper functions if
  needed to avoid duplication.

### 5. Update `ModelFactory` to use the adapter

- Modify `native/core/src/dynamics/catalog.rs`; model `build` functions
  should construct the typed model and wrap it in `TypedDynamicsAdapter`
  before returning `Box<dyn PropagationDynamics>`.
- This is an internal change. The factory return type remains
  `Box<dyn PropagationDynamics>`.

### 6. Tests

- Add unit tests in `native/core/src/dynamics/state.rs` for
  `TranslationalState6` encode/decode round-trip.
- Add tests verifying that `TypedDynamicsAdapter`-wrapped models produce
  identical results to the current direct `DynamicsModel` implementations.
- Verify two-body, CR3BP, and n-body propagation results are unchanged.

## Constraints
- `PropagationDynamics` and `DynamicsModel` traits are unchanged. The erased
  boundary remains object-safe.
- Existing models must produce bit-identical results through the adapter.
- `DynamicsContext` is unchanged.
- Do not implement typed state for Hamiltonian or JIT/Custom models in this
  session. They continue to implement `DynamicsModel` directly with
  `DynamicsContext::arbitrary()`.
- Do not change public Python API or binding signatures.

## Acceptance criteria
- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `git grep -n "pub trait DynamicsState" -- native/core/src/dynamics/` returns one match.
- `git grep -n "pub trait TypedDynamics" -- native/core/src/dynamics/` returns one match.
- `git grep -n "pub struct TranslationalState6" -- native/core/src/dynamics/` returns one match.
- `git grep -n "TypedDynamicsAdapter" -- native/core/src/dynamics/catalog.rs` returns at least one match (factory uses adapter).
- All existing propagation tests pass unchanged.

## Out of scope
- Typed state for Hamiltonian or Custom/JIT models.
- Perturbation trait generalization to typed state.
- Variational state (Session 05).
- Maneuver force seam (Session 06).
