# Session 00 - Scenario Validation Hardening

## Goal

`ScenarioSpec` validates that every perturbation body reference is a member of
`body_ids`, and all consumers of `ScenarioSpec` receive it through a
`Validated<ScenarioSpec>` wrapper that proves validation has occurred. This
closes the validation gaps identified against
[scenario.md section B.2](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/scenario.md)
(validated construction) and
[scenario.md section B.3](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/scenario.md)
(body membership invariants).

## Preconditions

- None. This session has no cross-track dependencies.
- `cargo test -p native-core` passes on current branch.
- `cargo test -p native-python` passes on current branch.

## Scope

### 1. Validate perturbation body membership

`ScenarioSpec::validate()` currently checks that `central_body` is in
`body_ids` but does not check perturbation body references.

- Modify `native/core/src/scenario.rs`, `ScenarioSpec::validate()`; after
  the existing `central_body` membership check, iterate
  `self.perturbations` and verify that each perturbation's `BodyId`
  (`GravityPerturbationSpec.body`, `DragPerturbationSpec.body`,
  `SrpPerturbationSpec.body`) is present in `self.body_ids`. Return a
  validation error naming the offending body and perturbation kind if not.
- Add a helper method on `PerturbationSpec`:
  ```rust
  fn body_id(&self) -> &BodyId
  ```
  that returns the body reference for any variant, to avoid match arms in
  the validation loop.

### 2. Add tests for perturbation body membership validation

- Add test: constructing a `ScenarioSpec` with a gravity perturbation on a
  body not in `body_ids` returns a validation error.
- Add test: constructing a `ScenarioSpec` with a drag perturbation on a body
  not in `body_ids` returns a validation error.
- Add test: constructing a `ScenarioSpec` where all perturbation bodies are
  in `body_ids` succeeds.

### 3. Implement `Validatable` for `ScenarioSpec`

The codebase uses `Validatable` / `Validated<T>` (see
`native/core/src/validation.rs`) as a compile-time proof that validation has
occurred. `PropagationRequest` already uses this pattern.

- Modify `native/core/src/scenario.rs`; implement
  `Validatable for ScenarioSpec` by delegating to `self.validate()`.
- Change `ScenarioSpec::new()` to return `Validated<ScenarioSpec>` instead
  of `ScenarioSpec`. Callers that need the inner value can use
  `validated.into_inner()` or `&*validated`.
- Update call sites in:
  - `native/core/src/propagation/request.rs` (factory methods that accept
    `ScenarioSpec`)
  - `native/core/src/propagation/service.rs` (`from_request_inner` scenario
    path)
  - `native/python/src/types/scenario_spec.rs` (`to_core_scenario`)
  - Any test files that construct `ScenarioSpec` directly.
- Where a call site already re-validates (e.g. `PropagationRequest`
  validation calls `scenario.validate()`), remove the redundant check and
  rely on `Validated<ScenarioSpec>` proving it.

### 4. Update binding conversion

- Modify `native/python/src/types/scenario_spec.rs`,
  `PyScenarioSpec::to_core_scenario()`; this already calls
  `CoreScenarioSpec::new(...)` which validates. After Session S0, this call
  returns `Validated<CoreScenarioSpec>`. Extract the inner value for storage
  on `PropagationRequest`, or propagate the `Validated` wrapper if the
  request accepts it.

## Constraints

- Pure validation and type-wrapper changes. No behavior change for valid
  inputs.
- Do not change the fields of `ScenarioSpec`, `PerturbationSpec`, or
  `BodyId`.
- Do not change public Python API or binding constructor signatures.
- Do not change `ResolvedEnvironment` or `Context`.

## Acceptance criteria

- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `pytest python/tests/` passes.
- `git grep -n "fn body_id" -- native/core/src/scenario.rs` returns one
  match on `PerturbationSpec`.
- `git grep -n "Validatable for ScenarioSpec" -- native/core/src/scenario.rs`
  returns one match.
- A test exists that rejects a scenario where a perturbation body is not in
  `body_ids`.
- A test exists that accepts a scenario where all perturbation bodies are in
  `body_ids`.

## Out of scope

- Changing `PyScenarioSpec` structure (scenario session 01).
- Removing redundant `PropagationRequest` fields (scenario session 02).
- Declarative perturbation specs (scenario session 03).
