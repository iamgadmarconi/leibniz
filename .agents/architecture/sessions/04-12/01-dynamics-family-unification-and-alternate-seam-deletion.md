# Session 01 - Dynamics Family Unification And Alternate Seam Deletion

## Goal

Converge all supported dynamics families onto the typed registry/preparation
path and delete the remaining alternate authoring and execution seams.

This session implements
[definitions.md Definition 5](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/definitions.md)
and addresses
[migration.md G3](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/migration.md)
plus the dynamics-specific findings from the component audit.

## Preconditions

- [00-spacecraft-and-shared-state-contract-closure.md](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/00-spacecraft-and-shared-state-contract-closure.md)
  is complete.
- `cargo test -p native-core` passes on the current branch.

## Current-Branch State

- `ModelSpec::Custom` and `prepare_custom_model(...)` still power real
  production callers.
- STM / variational propagation still keeps a parallel helper path.
- First-class family preparation still depends on compatibility-era layout or
  runtime augmentation seams where the architecture wants explicit typed
  families.

## Scope

### 1. Delete alternate first-class dynamics entry surfaces

- Remove public or production `ModelSpec::Custom`, `prepare_custom_model(...)`,
  `propagate_stm(...)`, `compute_stm(...)`, and equivalent alternate
  authoring/execution seams.
- Migrate CR3BP, maneuver, and objective callers that still rely on those seams
  to first-class typed families.

### 2. Make every supported family registry-owned and typed

- Ensure two-body, n-body, CR3BP, Hamiltonian, and variational/STM-capable
  propagation all build through `ModelFactory` plus canonical typed preparation.
- Ensure all first-class families are authored through `TypedDynamics` and
  erased through the canonical typed-to-runtime adapter path.
- Keep `DynamicsContext` as runtime metadata, not as an escape hatch for
  first-class family definition.
- Remove first-class reliance on compatibility-era layout semantics.

### 3. Make maneuver-aware state compatibility explicit

- Move finite-thrust compatibility onto explicit typed family/layout support
  rather than ad hoc layout fabrication or runtime-only augmentation seams.
- Keep perturbation and maneuver compatibility validation inside canonical
  dynamics preparation.

### 4. Add regression coverage

- Add native-core tests proving every supported family prepares through the same
  typed dynamics path.
- Add caller-level tests proving migrated CR3BP/objective/maneuver paths no
  longer need the deleted seams.
- Add caller-level tests proving CR3BP correction/corrector flows no longer
  depend on `propagate_stm(...)`, `compute_stm(...)`, or equivalent helper-only
  STM seams outside the canonical typed family path.
- Add negative tests proving deleted alternate seams cannot be used.

## Constraints

- Do not redesign transfer service boundaries in this session.
- Do not redesign public CR3BP analysis APIs beyond migrating their internal
  propagation use.
- Do not keep private bridges unless they are mechanically necessary, local,
  one-way, and clearly on the path to deletion within 04-12.

## Acceptance Criteria

- `cargo test -p native-core` passes.
- `git grep -n "prepare_custom_model|ModelSpec::Custom|propagate_stm|compute_stm" -- native/core/src native/python/src python/leibniz/api`
  returns no matches in production code outside tests.
- Native-core tests prove Hamiltonian, CR3BP, variational, and maneuver-aware
  families all prepare through the canonical typed dynamics path.
- Native-core tests prove CR3BP correction/corrector flows no longer keep an
  STM-only helper execution seam beside the canonical typed dynamics path.
- No first-class family is authored directly through `DynamicsModel`.
- No first-class dynamics family relies on `DynamicsContext::arbitrary()` as its
  public canonical contract.

## Out Of Scope

- Python propagation request DTO cleanup.
- Trajectory consumer cleanup outside callers touched by deleted dynamics seams.
- Transfer or planner API redesign.
