# Session 02 - Scenario Request Cleanup

## Goal

`PropagationRequest` uses `ScenarioSpec` as the sole carrier of scenario
semantics. The redundant flat fields (`perturbations`, `epoch_et`,
`central_body`) that duplicate scenario content are removed. This enforces the
design goal from
[scenario.md section B.1](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/scenario.md)
that application services consume `ScenarioSpec`, not raw scenario fragments,
and aligns with
[propagation.md section B.4](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/propagation.md)
which defines `PropagationRequest` as a composed request, not a denormalized
transport.

## Preconditions

- Scenario session 01 is complete (typed binding DTO).
- 04-09 dynamics session 03 is complete: `PropagationModel::Spec` is removed,
  so the primary consumer of the non-scenario flat fields is gone.
- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.

## Background

`PropagationRequest` in `native/core/src/propagation/request.rs` currently
carries:

```rust
pub scenario: Option<ScenarioSpec>,       // canonical scenario
pub perturbations: Vec<PerturbationConfig>, // redundant: duplicates scenario.perturbations
pub epoch_et: Option<f64>,                // redundant: duplicates scenario.epoch_et
pub central_body: Option<String>,         // redundant: duplicates scenario.central_body
```

The flat fields exist because the `PropagationModel::Spec` path allowed
requests without a scenario. After dynamics Session 03 removes that path,
all non-custom requests flow through `ScenarioSpec` and the flat fields
become dead weight.

The `PropagationModel::Custom` escape hatch may still need `y0` and
integrator config but does not need scenario-level fields.

## Scope

### 1. Audit surviving non-scenario request paths

- Identify all `PropagationRequest` factory methods in
  `native/core/src/propagation/request.rs`. List which ones populate the
  flat fields without a scenario. After dynamics Session 03, the only
  surviving path should be `PropagationModel::Custom`.
- For `PropagationModel::Custom`: verify it does not depend on `epoch_et`,
  `central_body`, or `perturbations` from the request (custom dynamics are
  self-contained JIT systems with no perturbation support per
  `ScenarioSpec::validate()`).

### 2. Remove redundant flat fields

- Modify `native/core/src/propagation/request.rs`; remove:
  ```rust
  pub perturbations: Vec<PerturbationConfig>,
  pub epoch_et: Option<f64>,
  pub central_body: Option<String>,
  ```
- Change `scenario: Option<ScenarioSpec>` to `scenario: ScenarioSpec` if
  the custom path can carry a minimal scenario, or keep `Option` and derive
  the values from `scenario.as_ref()` at the single point of use. The
  cleaner option is to require a scenario on all requests and have custom
  dynamics produce a minimal `ScenarioSpec` with `DynamicsSpec::Custom`.

### 3. Update `frame_origin()` and other accessors

- Modify `PropagationRequest::frame_origin()`; derive `central_body` from
  `self.scenario.central_body` instead of `self.central_body`. If the
  scenario is `Option`, use `.and_then(|s| s.central_body.as_ref())`.
- Update any other method on `PropagationRequest` that reads the removed
  fields.

### 4. Update preparation path

- Modify `native/core/src/propagation/service.rs`,
  `PreparedPropagation::from_request_inner()`; the scenario path already
  reads perturbations and epoch from the scenario. Remove any fallback reads
  from the flat request fields.
- Verify that `to_perturbation_configs(spacecraft)` is called on
  `scenario.perturbations`, not on `request.perturbations`.

### 5. Update request factory methods

- Modify all factory methods on `PropagationRequest`
  (`from_scenario_spec_with_spacecraft_state`,
  `from_custom_scenario_with_raw_state`, etc.); stop populating the removed
  fields.
- Modify `native/python/src/types/propagation_request.rs`,
  `to_core_request()`; stop setting the removed fields.

### 6. Update binding metadata extraction

- Modify `native/python/src/bindings/propagation.rs`,
  `propagate_batch_typed()`; the CR3BP body resolution metadata currently
  reads from `req.scenario` via the typed DTO (after Session S1). Verify it
  does not depend on any removed request fields.

## Constraints

- Do not change `ScenarioSpec`, `PerturbationSpec`, or `DynamicsSpec`.
- Do not change public Python API or binding constructor signatures.
- Do not change `ResolvedEnvironment` or `Context`.
- Keep `PropagationModel::Custom` functional as an internal escape hatch.

## Acceptance criteria

- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `pytest python/tests/` passes.
- `git grep -n "pub perturbations: Vec<PerturbationConfig>" -- native/core/src/propagation/request.rs`
  returns no matches on `PropagationRequest` (the field is gone).
- `git grep -n "pub epoch_et: Option<f64>" -- native/core/src/propagation/request.rs`
  returns no matches on `PropagationRequest`.
- `git grep -n "pub central_body: Option<String>" -- native/core/src/propagation/request.rs`
  returns no matches on `PropagationRequest`.
- `PropagationRequest::frame_origin()` derives its body from
  `self.scenario` or `self.model`, not from a flat `central_body` field.

## Out of scope

- Declarative perturbation specs (scenario session 03).
- Cross-service scenario reuse (scenario session 04).
- Changing `PropagationResponse` or `Trajectory` types.
