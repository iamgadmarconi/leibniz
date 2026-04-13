# Session 00 - Scenario Declarative Boundary And Typed Transport Closure

## Goal

Close `scenario` to green by making `ScenarioSpec` fully declarative, fully
typed across Python/PyO3/native transport, and the required shared-world input
for scenario-backed symbolic workflows.

This session implements
[definitions.md Definition 1](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/definitions.md),
[definitions.md Definition 2](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/definitions.md),
and addresses
[migration.md G1](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/migration.md)
plus the scenario-specific findings from the component audit.

## Preconditions

- [definitions.md](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/definitions.md)
  is authoritative for 04-12 session authoring.
- `cargo test -p native-core` passes on the current branch.
- `cargo test -p native-python` passes on the current branch.

## Current-Branch State

- `PyScenarioSpec` still carries perturbations through `Py<PyAny>` and still
  normalizes the legacy `nbody_epoch` alias.
- Python `Scenario` still injects runtime-bearing defaults and assembly policy
  into scenario authoring.
- Scenario-backed consumers still decompose world semantics into raw fragments
  in places where `ScenarioSpec` should be the canonical shared input.

## Scope

### 1. Remove adapter-era scenario transport drift

- Replace `Py<PyAny>` perturbation transport with fully typed perturbation DTOs.
- Delete `nbody_epoch` alias normalization and converge Python, PyO3, and core
  on one canonical scenario field set.
- Remove compatibility extraction paths that preserve the old transport model.

### 2. Make perturbation declarations fully declarative

- Remove runtime-bearing atmosphere, weather, provider-source, and similar
  execution policy from scenario-owned declarations and Python scenario helpers.
- Keep only shared world-model selections, typed ids, and typed enums on
  `ScenarioSpec`.
- Move runtime sourcing, defaulting, and backend selection into native
  preparation/resolution.

### 3. Make `ScenarioSpec` the required shared-world input

- Migrate service-backed symbolic workflows that still decompose the world into
  raw body/epoch/central-body fragments to accept `ScenarioSpec` or canonical
  requests that embed it.
- Delete touched raw scenario-fragment request shapes instead of preserving
  them as parallel paths.

### 4. Add regression coverage

- Add tests proving scenario perturbation transport is fully typed end to end.
- Add tests proving the `nbody_epoch` alias no longer exists on supported code
  paths.
- Add tests proving scenario-backed service consumers no longer require
  Python-owned world-fragment assembly.

## Constraints

- Do not preserve `PyAny` perturbation transport, alias fields, or compatibility
  extraction helpers.
- Do not move runtime state back onto `ScenarioSpec`, DTOs, or Python facades.
- Do not redesign transfer result typing here beyond what is required to remove
  scenario bypasses.

## Acceptance Criteria

- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `git grep -n "Py<PyAny>" -- native/python/src/types/scenario_spec.rs`
  returns no matches.
- `git grep -n "nbody_epoch" -- native/python/src/types/scenario_spec.rs python/leibniz/api/scenario.py`
  returns no matches.
- Native-core or native-python tests prove scenario-backed symbolic workflows
  no longer depend on raw world-fragment request shapes.

## Out Of Scope

- Transfer result-model cleanup.
- Public no-context service-surface deletion.
