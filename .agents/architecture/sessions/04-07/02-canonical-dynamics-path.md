# Session 02 - Canonical Dynamics Path

## Goal

All dynamics preparation flows through `DynamicsBuilder::prepare()`. There are
no bypass paths where `from_request_inner()` constructs models directly, and
`PropagationModel` no longer offers a `build()` method that circumvents the
preparation pipeline. This closes the cross-layer drift described in
[dynamics.md section A.3](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/dynamics.md)
and enforces the invocation boundary defined in
[dynamics.md section B.7](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/dynamics.md).

## Preconditions

- Session 01 is complete.
- `DynamicsBuilder` exists and `PreparedPropagation` holds `PreparedDynamics`.

## Scope

### 1. Route Custom/JIT dynamics through `DynamicsBuilder`

- Modify `native/core/src/dynamics/service.rs`; extend
`DynamicsBuilder::prepare()` (or `build_model()`) to handle a JIT/Custom
model spec. When the request's model spec indicates custom dynamics,
`DynamicsBuilder` compiles via `JitSystem` and returns the result as a
`Box<dyn PropagationDynamics>`.
- Add a `ModelSpec::Custom` variant to `native/core/src/dynamics/catalog.rs`,
or add a parallel path in `DynamicsBuilder::build_model()` that accepts
custom equation data without going through the `ModelFactory` registry.
The JIT compilation call must move from `from_request_inner()` into the
dynamics builder.

### 2. Remove JIT compilation from `from_request_inner()`

- Modify `native/core/src/propagation/service.rs`; replace the
`DynamicsSpec::Custom` match arm in `from_request_inner()` that currently
calls `JitSystem::compile(...)` directly. Instead, build a
`DynamicsRequest` with the custom model spec and route through
`DynamicsBuilder::prepare()`, the same as every other dynamics family.

### 3. Remove `PropagationModel::build()`

- Modify `native/core/src/propagation/request.rs`; delete the
`PropagationModel::build()` method. Model construction belongs exclusively
to `DynamicsBuilder` in native core, not on a request/transport type.
Any call sites that used `PropagationModel::build()` should be replaced
with the `DynamicsRequest` -> `DynamicsBuilder::prepare()` pipeline.

### 4. Restrict `PropagationModel::Custom`

- `PropagationModel::Custom(Box<dyn PropagationDynamics>)` is an escape hatch
for internal testing and advanced native-only use. Mark it with a doc
comment stating this intent. In `from_request_inner()`, the Custom variant
should still bypass preparation (it holds a pre-built model), but it should
be treated as an internal seam, not a first-class public API path.
- If `PropagationModel::Custom` is only used in tests within
`propagation/service.rs`, consider making it `#[cfg(test)]` or
`pub(crate)`.

## Constraints

- Do not change `DynamicsBuilder::prepare()` signature or `PreparedDynamics`
structure.
- Do not change public Python API or binding signatures.
- Do not change the Custom dynamics user-facing behavior (same equations,
same constants, same results).
- Keep `PropagationModel::Spec` path functional for now; it will be addressed
in Session 03.

## Acceptance criteria

- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `git grep -n "JitSystem::compile" -- native/core/src/propagation/service.rs` returns no matches.
- `git grep -n "JitSystem::compile" -- native/core/src/dynamics/` returns at least one match (the builder now owns compilation).
- `git grep -n "fn build(" -- native/core/src/propagation/request.rs` returns no matches on `PropagationModel`.
- The existing custom dynamics test
`scenario_backed_custom_dynamics_runs_through_canonical_entrypoint` still
passes unchanged.

## Out of scope

- Eliminating `PropagationModel::Spec` (Session 03).
- Unifying `DynamicsSpec` and `ModelSpec` (Session 03).
- Typed state contracts (Session 04).

