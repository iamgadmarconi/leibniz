# Session 00 - Declarative Scenario and Request Shapes

## Goal

Keep `ScenarioSpec` and the canonical `PropagationRequest` strictly
declarative, with runtime provider selection, resolved constants, and execution
helpers moved below preparation. This session implements
[definitions.md Definition 4](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/definitions.md)
and the request-shape part of
[Definition 1](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/definitions.md),
and closes
[migration.md G4](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/migration.md).

## Preconditions

- [definitions.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/definitions.md)
  is authoritative for 04-10 session authoring.
- `cargo test -p native-core` passes on the current branch.
- `cargo test -p native-python` passes on the current branch.
- `pytest python/tests/` passes on the current branch.

## Current-Branch State

- Architecture-facing scenario declarations still admit resolved constants,
  runtime override values, and source-selection details.
- The canonical propagation request still mixes declarative inputs with
  executable/runtime helper fields.
- Python scenario construction still keeps raw perturbation dict state and
  resolves some runtime values before native conversion.

## Scope

### 1. Narrow `ScenarioSpec` to symbolic declarative inputs

- Keep body identifiers, environment-model identifiers, eclipse/atmosphere
  selections, harmonic degree/order selections, and similar symbolic model
  choices.
- Remove architecture-facing body constants, rotation overrides, radii, and
  equivalent runtime-resolved physical values from public scenario declarations.
- Remove public source-selection fields such as coefficient-path or
  environment-variable-driven runtime resolution from declarative scenario
  shapes.

### 2. Keep runtime/provider resolution below `prepare(...)`

- Move runtime data-source selection and resolved physical constants under
  `Context`, `ResolvedEnvironment`, or private provider configuration.
- Do not allow public scenario/request DTOs to carry provider handles,
  pre-resolved body metadata, or executable runtime bundles.
- Keep private preparation-time adapters one-way and deletion-oriented if they
  are temporarily needed during migration.

### 3. Tighten the canonical propagation request shape

- Converge the public architecture-facing request on:
  - `spacecraft`
  - `initial_state`
  - `scenario`
  - optional `maneuver_plan`
  - `options`
- Delete or internalize legacy request fields such as raw executable state,
  prebuilt model/runtime carriers, or custom execution bundles.

### 4. Remove Python-side semantic shaping

- Replace raw perturbation dict storage with typed perturbation/spec wrappers
  only.
- Stop resolving two-body `mu` or comparable runtime values in Python before
  native preparation.
- Keep Python scenario/request APIs transport-oriented and declarative.

### 5. Add regression coverage

- Add tests that prove typed scenario/request DTOs can be created without any
  runtime/provider state.
- Add tests that prove provider/source resolution still occurs during native
  preparation, not during declarative DTO construction.

## Constraints

- Do not redesign `ResolvedEnvironment`; this session only tightens the
  declarative inputs that feed it.
- Do not change planning-side ownership in this session.
- Do not implement typed state-family cleanup here.

## Acceptance criteria

- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `pytest python/tests/` passes.
- `git grep -n "_perturbation_records" -- python/leibniz/api/scenario.py`
  returns no matches.
- `git grep -n "coeff_path" -- native/core/src/scenario.rs native/core/src/propagation/request.rs native/python/src/types python/leibniz/api`
  returns no public declarative carrier matches.
- `git grep -n "custom_execution\\|raw_state" -- native/core/src/propagation/request.rs`
  returns no matches.
- The canonical `PropagationRequest` definition exposes only declarative
  propagation inputs plus validation helpers.

## Out of scope

- Context-required scenario-backed preparation.
- Planning prepared context ownership.
- Python result/history compatibility cleanup.
