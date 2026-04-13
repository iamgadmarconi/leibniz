# Session 00 - Spacecraft Subsystem Specs

## Goal
`Spacecraft` carries optional subsystem specifications so that propulsion,
payload/instrument, and future attitude-related configuration have a native-core
home. This closes the gap identified in
[spacecraft.md C.1](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/spacecraft.md):
"`Spacecraft` owns optional subsystem specs: propulsion, payloads/instruments,
attitude-related config."

Today, instruments exist only in Python (`python/leibniz/api/spacecraft.py`,
`_instruments: dict[str, Instrument]`). There is no native `PropulsionSpec` or
`PayloadSpec`. This is the "Python becomes the domain owner by default"
anti-pattern that
[spacecraft.md C.6](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/spacecraft.md)
warns about.

## Preconditions
- `cargo test -p native-core` passes.

## Scope

### 1. Define `PropulsionSpec` placeholder

- Add to `native/core/src/spacecraft.rs`:
  ```rust
  #[derive(Debug, Clone, PartialEq)]
  pub struct PropulsionSpec {
      pub isp_s: f64,
      pub thrust_n: f64,
      pub fuel_mass_kg: f64,
  }
  ```
- Add `PropulsionSpec::validate()` checking that all values are finite and
  non-negative.

### 2. Define `PayloadSpec` placeholder

- Add to `native/core/src/spacecraft.rs`:
  ```rust
  #[derive(Debug, Clone, PartialEq)]
  pub struct PayloadSpec {
      pub name: String,
  }
  ```
- Add `PayloadSpec::validate()` checking that name is non-empty.

### 3. Extend `Spacecraft`

- Modify `native/core/src/spacecraft.rs`; add optional subsystem fields:
  ```rust
  pub struct Spacecraft {
      pub physical: PhysicalProperties,
      pub propulsion: Option<PropulsionSpec>,
      pub payloads: Vec<PayloadSpec>,
  }
  ```
- Update `Spacecraft::new()` to keep its current signature accepting only
  `PhysicalProperties`, with `propulsion: None` and `payloads: Vec::new()`
  as defaults. This preserves backward compatibility for all existing call
  sites.
- Add `Spacecraft::with_propulsion()` and `Spacecraft::with_payloads()`
  builder methods.
- Update `Spacecraft::validate()` to validate subsystem specs when present.

### 4. Tests

- Add unit tests in `native/core/src/spacecraft.rs` for:
  - `PropulsionSpec::validate()` with valid and invalid inputs
  - `PayloadSpec::validate()` with empty name
  - `Spacecraft::new()` still works with only `PhysicalProperties`
  - `Spacecraft::with_propulsion()` carries the spec through
  - `Spacecraft::validate()` catches invalid subsystem specs
- Verify all existing propagation tests pass unchanged.

## Constraints
- Subsystem specs are placeholders. They establish the architectural seam,
  not a complete propulsion or instrument model.
- Existing `Spacecraft::new(physical)` call sites must compile unchanged.
- Do not change `PropagationService`, `ScenarioSpec`, or
  `PropagationRequest` behavior.
- Do not change public Python API signatures for propagation.

## Acceptance criteria
- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `git grep -n "pub struct PropulsionSpec" -- native/core/src/spacecraft.rs`
  returns one match.
- `git grep -n "pub struct PayloadSpec" -- native/core/src/spacecraft.rs`
  returns one match.
- `git grep -n "propulsion:" -- native/core/src/spacecraft.rs` returns at
  least one match inside `Spacecraft`.
- All existing propagation and spacecraft tests pass unchanged.

## Out of scope
- Finite-burn thrust model implementation (depends on dynamics session 06).
- Native instrument/sensor model implementation.
- Migrating Python `Instrument` to native `PayloadSpec`.
- Attitude subsystem spec.
