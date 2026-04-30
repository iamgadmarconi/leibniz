# Session 01 - Typed Scenario DTO

## Goal

`PyScenarioSpec` mirrors the native `ScenarioSpec` model with typed dynamics
variants instead of a flat bag of optional fields keyed by a string
`dynamics_type`. The binding DTO becomes a model mirror that `to_core_scenario`
can convert without string dispatch. This closes the DTO gap identified in
[scenario.md section A.3](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/scenario.md)
and enforces the binding layer responsibility defined in
[scenario.md section C.2](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/scenario.md):
bindings should convert scenario, not interpret it.

## Preconditions

- Scenario session 00 is complete (`Validated<ScenarioSpec>` exists).
- 04-09 dynamics session 03 (Declarative Type Unification) is complete:
  `DynamicsSpec` is the single canonical declarative type, `ModelSpec` is
  internal, and `PropagationModel::Spec` is removed. This ensures the DTO
  targets the unified vocabulary.
- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.

## Background

`PyScenarioSpec` in `native/python/src/types/scenario_spec.rs` currently has:

```rust
pub(crate) dynamics_type: String,       // "two_body" | "cr3bp" | "nbody" | "custom"
pub(crate) mu: Option<f64>,
pub(crate) cr3bp_system: Option<String>,
pub(crate) cr3bp_mu: Option<f64>,
pub(crate) custom_equations: Vec<String>,
pub(crate) custom_constants: HashMap<String, f64>,
```

This is the "A.3 Current Binding DTO" shape that
[scenario.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/scenario.md)
calls out as incomplete. The string dispatch in `to_core_scenario()` and the
string check in `propagation.rs:119` (`req.scenario.dynamics_type == "cr3bp"`)
are symptoms of this shape.

## Scope

### 1. Define `PyDynamicsSpec` enum

- Create a new PyO3 enum (or use tagged union via `#[pyclass]` subclasses)
  in `native/python/src/types/scenario_spec.rs`:
  ```rust
  enum PyDynamicsSpec {
      TwoBody { mu: f64 },
      Cr3bp { system: Option<String>, mu: Option<f64> },
      NBody,
      Custom { equations: Vec<String>, constants: HashMap<String, f64> },
  }
  ```
  PyO3 complex enums are supported via `#[pyclass]` on each variant struct
  and a dispatch wrapper. Choose the pattern that best fits the existing
  PyO3 version in use.
- Add `PyDynamicsSpec::to_core(&self) -> PyResult<CoreDynamicsSpec>` as a
  direct structural conversion with no string dispatch.

### 2. Restructure `PyScenarioSpec`

- Modify `native/python/src/types/scenario_spec.rs`; replace the flat
  dynamics fields on `PyScenarioSpec`:
  ```rust
  // Remove:
  dynamics_type: String,
  mu: Option<f64>,
  cr3bp_system: Option<String>,
  cr3bp_mu: Option<f64>,
  custom_equations: Vec<String>,
  custom_constants: HashMap<String, f64>,

  // Add:
  dynamics: PyDynamicsSpec,
  ```
- Keep `body_names`, `nbody_epoch`, `epoch_et`, `central_body`, `frame`,
  and `typed_perturbations` fields unchanged.
- Update `PyScenarioSpec::new()` constructor: accept `dynamics` as a
  `PyDynamicsSpec` (or as variant-specific arguments that build one).
- Update `PyScenarioSpec::from_parts()` accordingly.
- Update `PyScenarioSpec::to_core_scenario()` to call
  `self.dynamics.to_core()` instead of the match on `self.dynamics_type`.

### 3. Remove string dispatch from propagation binding

- Modify `native/python/src/bindings/propagation.rs`; replace the
  `req.scenario.dynamics_type == "cr3bp"` string check (line ~119) with a
  typed match on `req.scenario.dynamics`. The CR3BP body resolution should
  dispatch on the `PyDynamicsSpec::Cr3bp` variant directly.

### 4. Update Python scenario conversion

- Modify `python/leibniz/api/scenario.py`, `to_native_spec()`; build the
  new `PyDynamicsSpec` variant instead of passing `dynamics_type` as a
  string with flat optional fields. The Python `Dynamics` dataclasses
  (`TwoBodyDynamics`, `CR3BPDynamics`, `NBodyDynamics`, `CustomDynamics`)
  should map directly to the corresponding `PyDynamicsSpec` variant.
- If the Python `Dynamics` union type and `PyDynamicsSpec` are structurally
  identical, consider whether the Python dataclasses can be simplified or
  whether they should remain as the user-facing builder types that convert
  into the binding type.

### 5. Update `clone_ref` and `__repr__`

- Modify `PyScenarioSpec::clone_ref()` to clone the new `dynamics` field.
- Modify `PyScenarioSpec::__repr__()` to format from the typed variant
  instead of the string field.

### 6. Update tests

- Modify tests in `native/python/src/types/propagation_request.rs` and
  `native/python/src/bindings/propagation.rs`; update all `PyScenarioSpec`
  construction to use the typed dynamics field.
- Verify all Python tests pass through the new typed path.

## Constraints

- Do not change the public Python `Scenario` API or the `Dynamics`
  dataclass signatures. The change is internal to the binding transport.
- Do not change `ScenarioSpec` or `DynamicsSpec` in native core.
- Do not change `PerturbationSpec` types or the `typed_perturbations` field
  (that is scenario session 03's concern).
- Keep backward-compatible `PyScenarioSpec` Python construction if existing
  tests or notebooks construct it directly. If no external consumers exist,
  a clean break is acceptable.

## Acceptance criteria

- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `pytest python/tests/` passes.
- `git grep -n "dynamics_type" -- native/python/src/types/scenario_spec.rs`
  returns no matches.
- `git grep -n "dynamics_type" -- native/python/src/bindings/propagation.rs`
  returns no matches.
- `git grep -n "PyDynamicsSpec" -- native/python/src/types/scenario_spec.rs`
  returns at least one match.
- `PyScenarioSpec::to_core_scenario()` contains no string match/dispatch on
  a dynamics type string.

## Out of scope

- Removing redundant `PropagationRequest` fields (scenario session 02).
- Declarative perturbation specs (scenario session 03).
- Changing `PerturbationSpec` builder types or Python perturbation API.
