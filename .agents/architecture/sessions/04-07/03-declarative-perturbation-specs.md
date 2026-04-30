# Session 03 - Declarative Perturbation Specs

## Goal

`PerturbationSpec` on `ScenarioSpec` becomes fully declarative: it carries body
identity and model-family selection, not pre-resolved physical constants. Body
constants (mu, radius, J-coefficients, pole orientation, rotation rate,
atmosphere defaults) are resolved from the `BodyRegistry` during native
`Context::resolve_environment()`, not at Python builder time. This aligns with
the resolution boundary defined in
[scenario.md section B.6](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/scenario.md)
("Context resolves scenario references; ScenarioSpec does not") and the Python
responsibility boundary in
[scenario.md section C.1](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/scenario.md)
("Python should not be responsible for provider-bundle assembly").

## Preconditions

- Scenario session 00 is complete (`Validated<ScenarioSpec>`, perturbation
  body membership validation).
- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.

## Background

Currently, perturbation specs carry pre-resolved body constants:

```rust
// native/core/src/scenario.rs
pub struct GravityPerturbationSpec {
    pub body: BodyId,
    pub body_mu: GravParam,        // resolved at Python builder time
    pub body_radius: BodyRadiusKm, // resolved at Python builder time
    pub model: GravityModel,       // Zonal { j_coeffs, pole_ra, pole_dec } or Egm2008 { ... }
}
```

The `j_coeffs`, `pole_ra`, `pole_dec`, `body_mu`, `body_radius` values are
looked up from `BodyRegistry` by `PyScenarioZonalHarmonics::for_body()` at
Python construction time. The same pattern applies to
`DragPerturbationSpec` (omega, body_radius) and `SrpPerturbationSpec`
(occulting_body_radius, sun_radius).

This means:
- A `ScenarioSpec` cannot be constructed without a live `Context` / registry.
- Two scenarios with the same declarative intent but different registry
  versions may silently differ.
- The Python builder layer does resolution work that
  [scenario.md B.6](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/scenario.md)
  assigns to native preparation.
- Scenarios are not trivially serializable (the resolved constants are
  implicit state, not declared configuration).

## Scope

### 1. Split perturbation types into declarative and resolved forms

Introduce declarative perturbation types alongside the existing resolved ones.
The declarative types carry only what the user declares; the resolved types
carry what `Context` provides.

- Modify `native/core/src/scenario.rs`; rename existing types and add
  declarative equivalents:

  **Gravity (zonal):**
  ```rust
  pub struct GravityPerturbationDecl {
      pub body: BodyId,
      pub degree: usize,  // user says "degree 4", resolution provides j_coeffs
  }
  ```
  The existing `GravityPerturbationSpec` (with mu, radius, j_coeffs)
  becomes the resolved form used after `resolve_environment`.

  **Gravity (EGM2008):**
  ```rust
  pub struct Egm2008PerturbationDecl {
      pub body: BodyId,
      pub degree: usize,
      pub order: Option<usize>,  // defaults to degree
      pub coeff_path: Option<String>,  // None = use default for body
  }
  ```

  **Drag:**
  ```rust
  pub struct DragPerturbationDecl {
      pub body: BodyId,
      pub atmosphere: AtmosphereConfig,  // model family + params (already typed)
  }
  ```
  Resolution provides `body_radius_km` and `omega` from the registry.

  **SRP:**
  ```rust
  pub struct SrpPerturbationDecl {
      pub body: BodyId,
      pub eclipse_model: EclipseModel,
  }
  ```
  Resolution provides `occulting_body_radius_km` and `sun_radius_km`.

- Replace `PerturbationSpec` variants to use declarative types:
  ```rust
  pub enum PerturbationSpec {
      ZonalGravity(GravityPerturbationDecl),
      Egm2008(Egm2008PerturbationDecl),
      Drag(DragPerturbationDecl),
      Srp(SrpPerturbationDecl),
  }
  ```

### 2. Resolve perturbation constants during environment resolution

- Modify `native/core/src/dynamics/providers/resolution.rs`,
  `resolve_environment()`; add a resolution step that converts each
  `PerturbationSpec` (declarative) into the corresponding resolved form
  by looking up body constants from `ctx.bodies()`.
  - For zonal gravity: look up `mu`, `radius`, `j_coeffs[..degree-1]`,
    `pole_ra`, `pole_dec` from the body registry.
  - For EGM2008: look up `mu`, `radius`; resolve `coeff_path` to default
    if `None`.
  - For drag: look up `body_radius_km`, compute `omega` from pole
    orientation and rotation rate.
  - For SRP: look up `occulting_body_radius_km` from the perturbation body
    and `sun_radius_km` from the sun entry.
- Store the resolved perturbation forms on `ResolvedEnvironment` or return
  them as part of the resolution output, so
  `ScenarioSpec::to_perturbation_configs(spacecraft)` can work with
  resolved data.

### 3. Update `ScenarioSpec::to_perturbation_configs`

- Modify `native/core/src/scenario.rs`; change
  `to_perturbation_configs(&self, spacecraft)` to accept the resolved
  perturbation data (from `ResolvedEnvironment`) rather than reading from
  `self.perturbations` directly. The method may move to
  `ResolvedEnvironment` or take the resolved perturbation list as a
  parameter.

### 4. Update binding perturbation types

- Modify `native/python/src/types/scenario_spec.rs`;
  `PyScenarioZonalHarmonics`, `PyScenarioEgm2008`,
  `PyScenarioAtmosphericDrag`, and `PyScenarioSolarRadiationPressure`
  should carry only the declarative fields. Remove the pre-resolved
  constants (`body_mu`, `body_radius`, `j_coeffs`, `pole_ra`, `pole_dec`,
  `omega`) from these types.
- The `for_body()` static methods should still accept a `PyContext` for
  *validation* (confirm body exists, confirm degree is within registry
  data range), but should not extract and bake in physical constants.
- Update `extract_scenario_perturbations()` to produce the declarative
  `CorePerturbationSpec` variants.

### 5. Update Python scenario builder

- Modify `python/leibniz/api/scenario.py`; `add_gravity()`, `add_drag()`,
  `add_srp()` should pass only the user's declared intent (body name,
  degree, atmosphere model, eclipse model) to the native binding types.
  They should not call registry lookups that bake in physical constants.
- If the `for_body()` static methods remain for validation, they should
  return the declarative type without resolved constants.

### 6. Handle manual construction

- The `PyScenarioZonalHarmonics.__init__()` (non-`for_body`) path currently
  accepts explicit `body_mu`, `body_radius`, `j_coeffs`. This path is for
  advanced users who want to override registry values. It should remain as
  an alternative constructor that produces the resolved form directly,
  bypassing `Context` resolution. Model this as a separate
  `PerturbationSpec` variant or as an override mechanism on the declarative
  type.
- Document the two paths: declarative (body + degree, resolved later) and
  explicit (user-provided constants, no resolution needed).

## Constraints

- Do not change the public Python `Scenario.add_gravity()`,
  `Scenario.add_drag()`, `Scenario.add_srp()` signatures. The user-facing
  API stays the same; only the internal resolution boundary shifts.
- Do not change `ResolvedEnvironment` fields from environment session 00
  (environment remediation). Add resolved perturbation data as a new field or return
  value.
- Do not change `Context` or `SpiceBackend` interfaces.
- Keep the manual/explicit construction path functional for advanced users.
- The `AtmosphereConfig` type is already well-typed and does not need
  splitting; it can remain on the declarative type as-is.

## Acceptance criteria

- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `pytest python/tests/` passes.
- `git grep -n "body_mu" -- native/core/src/scenario.rs` returns no matches
  on any `PerturbationSpec` variant (resolved constants are not on the
  declarative spec).
- `git grep -n "body_radius" -- native/core/src/scenario.rs` returns no
  matches on `DragPerturbationSpec` or `SrpPerturbationSpec` variants in the
  `PerturbationSpec` enum (resolved constants are not on the declarative
  spec).
- `git grep -n "j_coeffs" -- native/core/src/scenario.rs` returns no
  matches on the `PerturbationSpec` enum variants.
- `git grep -n "body_mu\|body_radius\|j_coeffs\|pole_ra\|pole_dec" -- native/python/src/types/scenario_spec.rs`
  returns no matches on the `for_body()` return types (binding DTOs carry
  declarative data only).
- Perturbation body constant resolution happens inside
  `resolve_environment()` or a function it calls, verified by:
  `git grep -n "bodies().get" -- native/core/src/dynamics/providers/resolution.rs`
  returns matches for perturbation body lookups.
- The existing propagation integration tests produce numerically identical
  results (the same constants are resolved, just at a different time).

## Out of scope

- Cross-service scenario reuse (scenario session 04).
- Changing `AtmosphereConfig` internals or atmosphere model selection.
- Adding new perturbation types.
- Serialization / deserialization of `ScenarioSpec` (a future benefit of
  this session, but not delivered here).
