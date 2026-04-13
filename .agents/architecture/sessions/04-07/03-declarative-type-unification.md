# Session 03 - Declarative Type Unification

## Goal
`DynamicsSpec` is the single declarative type for model family selection at
the scenario and request boundary. `ModelSpec` is internal to the dynamics
module as the factory input. `PropagationModel::Spec(ModelSpec)` is removed.
This closes the dual-type surface gap where `DynamicsSpec` and `ModelSpec`
are parallel enums with mismatched variants, as identified against
[dynamics.md section B.2](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/dynamics.md).

## Preconditions
- Sessions 00 through 02 are complete.
- Custom/JIT dynamics already route through `DynamicsBuilder`.
- `PropagationModel::build()` is already removed.

## Scope

### 1. Add `Hamiltonian` variant to `DynamicsSpec`

- Modify `native/core/src/scenario.rs`; add `DynamicsSpec::Hamiltonian`
  carrying the polynomial system data needed by the Hamiltonian model factory.
- Add the corresponding `to_model_spec()` conversion so
  `DynamicsSpec::Hamiltonian` maps to `ModelSpec::Hamiltonian`.
- Update `DynamicsSpec::validate()` for the new variant.

### 2. Make `ModelSpec` internal

- Modify `native/core/src/dynamics/mod.rs`; change `ModelSpec` export
  visibility from `pub` to `pub(crate)`.
- Modify `native/core/src/dynamics/catalog.rs`; keep `ModelSpec` as an
  internal factory input type. No external module should import `ModelSpec`
  directly.
- Update any binding code that currently imports `ModelSpec` to use
  `DynamicsSpec` instead.

### 3. Eliminate `PropagationModel::Spec`

- Modify `native/core/src/propagation/request.rs`; remove the
  `PropagationModel::Spec(ModelSpec)` variant. Callers that previously
  constructed `PropagationModel::Spec` should construct a
  `PropagationModel::Scenario(ScenarioSpec)` with the appropriate
  `DynamicsSpec` variant instead.
- Update `PropagationRequest` factory methods that accepted `ModelSpec`
  (e.g. `from_parts_unvalidated`, `from_hamiltonian_inputs`) to accept
  `ScenarioSpec` or `DynamicsSpec` instead.
- Update `from_request_inner()` to remove the `PropagationModel::Spec`
  match arm.

### 4. Update tests

- Modify tests in `native/core/src/propagation/service.rs` and
  `native/core/src/propagation/request.rs`; replace `PropagationModel::Spec`
  usage with the scenario-based path.
- Ensure Hamiltonian propagation tests use `DynamicsSpec::Hamiltonian` through
  `ScenarioSpec`.

## Constraints
- `ModelSpec` continues to exist as an internal type. This session changes
  visibility, not existence.
- Do not change `DynamicsBuilder::prepare()` internals.
- Do not change public Python API or binding signatures.
- Keep `PropagationModel::Custom` for internal/test use.
- Do not change `DynamicsSpec::Custom` behavior (it already routes through
  `DynamicsBuilder` after Session 02).

## Acceptance criteria
- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `git grep -n "PropagationModel::Spec" -- native/core/src/` returns no matches.
- `git grep -n "pub enum ModelSpec" -- native/core/src/dynamics/catalog.rs` returns one match (still exists internally).
- `git grep -n "pub use catalog::.*ModelSpec" -- native/core/src/dynamics/mod.rs` returns no matches (no longer publicly re-exported) or shows `pub(crate)`.
- `git grep -n "DynamicsSpec::Hamiltonian" -- native/core/src/scenario.rs` returns one match.
- `git grep -n "ModelSpec" -- native/python/src/` returns no matches (bindings no longer reference `ModelSpec`).

## Out of scope
- Typed state contracts (Session 04).
- Variational unification (Session 05).
- Maneuver force seam (Session 06).
