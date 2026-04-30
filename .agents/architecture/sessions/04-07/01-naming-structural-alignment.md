# Session 01 - Naming and Structural Alignment

## Goal
The dynamics preparation type is named `DynamicsBuilder` as specified in
[dynamics.md section D](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/dynamics.md),
and `PreparedPropagation` holds `PreparedDynamics` as a composed field rather
than destructuring it into separate `model` and `environment` fields, as
specified in
[dynamics.md section B.6](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/dynamics.md).

## Preconditions
- Session 00 is complete.
- `cargo test -p native-core` passes.

## Scope

### 1. Rename `DynamicsService` to `DynamicsBuilder`

- Modify `native/core/src/dynamics/service.rs`; rename the struct and impl
  block from `DynamicsService` to `DynamicsBuilder`.
- Modify `native/core/src/dynamics/mod.rs`; update the re-export.
- Modify `native/core/src/propagation/service.rs`; update imports and call
  sites.
- Modify `native/core/src/propagation/request.rs`; update imports and the
  `PropagationModel::build()` call site.
- Update any other files that import `DynamicsService`.

### 2. Compose `PreparedDynamics` in `PreparedPropagation`

- Modify `native/core/src/propagation/service.rs`; replace the flat fields:
  ```rust
  model: Box<dyn PropagationDynamics>,
  environment: ResolvedEnvironment,
  ```
  with a single composed field:
  ```rust
  dynamics: PreparedDynamics,
  ```
- Update all field access within `PreparedPropagation` methods to go through
  `self.dynamics.model` and `self.dynamics.environment`.
- Update `from_request_inner()` to store `PreparedDynamics` directly instead
  of destructuring it.

## Constraints
- Pure rename and field restructuring. No behavior change.
- Do not change any public Python API or binding signature.
- Do not change `DynamicsBuilder::prepare()` logic or `PreparedDynamics`
  fields.
- Do not touch `PropagationModel` enum structure in this session.

## Acceptance criteria
- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `git grep -n "DynamicsService" -- native/core/src/` returns no matches.
- `git grep -n "DynamicsBuilder" -- native/core/src/dynamics/service.rs` returns the struct definition.
- `git grep -n "pub struct DynamicsBuilder" -- native/core/src/dynamics/service.rs` returns one match.
- `git grep -n "dynamics: PreparedDynamics" -- native/core/src/propagation/service.rs` returns one match inside `PreparedPropagation`.
- `git grep -n "model: Box<dyn PropagationDynamics>" -- native/core/src/propagation/service.rs` returns no matches inside `PreparedPropagation`.

## Out of scope
- Routing Custom dynamics through `DynamicsBuilder`.
- Removing `PropagationModel::build()`.
- Declarative type unification.
- Typed state contracts.
