# Session 00 - Coverage Baseline

## Goal
Existing dynamics preparation and propagation paths have test coverage that
will catch regressions during the structural sessions that follow.

## Preconditions
- None.

## Scope
- Review `native/core/src/dynamics/service.rs` tests; confirm
  `DynamicsService::prepare()` is covered for two-body, CR3BP, and n-body with
  and without perturbations.
- Review `native/core/src/propagation/service.rs` tests; confirm all three
  `PropagationModel` paths (Spec, Scenario, Custom) are covered.
- Add missing coverage if any of the following are not tested:
  - `DynamicsService::prepare()` with at least one perturbation
  - `PropagationModel::Spec` path through `from_request_inner()`
  - `PropagationModel::Scenario` path for Custom/JIT dynamics
  - `PropagationModel::Scenario` path for CR3BP
  - `PropagationModel::Custom` path
  - `PreparedDynamics` fields are usable after preparation
- Verify `cargo test -p native-core` passes as the baseline gate.

## Constraints
- Do not rename, restructure, or delete any type or function.
- Do not change any public API or behavior.

## Acceptance criteria
- `cargo test -p native-core` passes.
- `git grep -n "#\[test\]" -- native/core/src/dynamics/service.rs native/core/src/propagation/service.rs` returns at least one match per file.
- Each `PropagationModel` variant has at least one test exercising it through
  `PropagationService::prepare()` or `PropagationService::propagate()`.

## Out of scope
- Renaming `DynamicsService`.
- Changing `PreparedPropagation` structure.
- Any Python or binding changes.
