# Session 05 - Propulsion Consumer Migration

## Goal
Update all downstream consumers of the old `PropulsionSpec` to use the new
`PropulsionSystem` type introduced in session 04. This covers Python bindings,
scenario validation, and any other modules that reference the propulsion field
on `Spacecraft`.

## Preconditions
- Session 04 (Composable Thruster Model) is complete.
- `PropulsionSystem`, `ThrusterSpec`, and `FuelTank` exist in
  `native/core/src/spacecraft.rs`.
- `PropulsionSpec` has been removed.
- `cargo test -p native-core` passes.

## Scope

### 1. Update Python binding types

- Modify `native/python/src/types/burn.rs`: if `PropulsionSpec` is referenced,
  replace with `PropulsionSystem` conversion.
- Modify `native/python/src/types/scenario_spec.rs`: update
  `PySpacecraftSpec` to accept propulsion system as a list of thruster dicts
  and a list of tank dicts with a thruster-tank mapping. The Python-facing
  shape should be:
  ```python
  {
      "thrusters": [
          {
              "name": "RCS-1",
              "position_b": [0.5, 0.0, 0.0],
              "direction_b": [0.0, 0.0, 1.0],
              "max_thrust_n": 22.0,
              "isp_s": 220.0,
          },
          ...
      ],
      "tanks": [
          {"name": "main-tank", "fuel_mass_kg": 50.0},
          ...
      ],
      "thruster_tank_map": [0, 0, ...]
  }
  ```
- Add `to_core_propulsion()` conversion on the binding type that produces
  `PropulsionSystem`.

### 2. Update `maneuver_plan.rs` bindings

- Modify `native/python/src/types/maneuver_plan.rs`: if `PropulsionSpec`
  fields (`isp_s`, `thrust_n`, `fuel_mass_kg`) are referenced for burn
  feasibility or delta-v conversion, update to extract from
  `PropulsionSystem` (e.g., select a thruster by name or use aggregate
  values).

### 3. Update `objectives.rs` bindings

- Modify `native/python/src/types/objectives.rs`: if propulsion parameters
  are threaded into planning context, update to source from
  `PropulsionSystem`.

### 4. Update scenario validation

- Modify `native/core/src/validation.rs`: if spacecraft propulsion is
  validated at the scenario level, update validation to check
  `PropulsionSystem` invariants.
- Modify `native/core/src/scenario.rs`: if `ScenarioSpec` references
  propulsion for perturbation config or dynamics preparation, update to
  use `PropulsionSystem`.

### 5. Backward-compatible Python API convenience

- If the current Python API allows specifying propulsion as scalar values
  (`isp_s`, `thrust_n`, `fuel_mass_kg`), add a convenience constructor that
  wraps these into a single-thruster `PropulsionSystem` with a single tank
  and origin-mounted thruster pointing along +X body axis. This preserves
  backward compatibility for users who do not need multi-thruster or
  body-frame modeling.

### 6. Tests

- Add binding-layer tests for:
  - `to_core_propulsion()` with valid multi-thruster input
  - `to_core_propulsion()` with single-thruster convenience input
  - Rejection of invalid inputs (out-of-bounds tank index, empty thrusters)
- Verify all existing Python-facing tests pass unchanged.

## Constraints
- Do not change the `PropulsionSystem` type definition (that was session 04).
- Do not introduce finite-burn maneuver handling. This session only updates
  the propulsion *configuration* path, not the execution path.
- The Python convenience constructor for single-thruster systems is optional
  ergonomics, not a separate code path. It must produce the same
  `PropulsionSystem` type.
- Do not change `PropagationService` or `DynamicsService` behavior.

## Acceptance criteria
- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `git grep -n "PropulsionSpec" -- native/python/` returns zero matches.
- `git grep -n "PropulsionSystem" -- native/python/src/types/scenario_spec.rs`
  returns at least one match.
- All existing propagation, maneuver, and scenario tests pass unchanged.

## Out of scope
- Finite-burn dynamics or maneuver integration.
- GuidanceLaw trait or FiniteBurnSpec (maneuver track sessions 03-04).
- ThrustPerturbation in dynamics (dynamics track session 07).
- Python-side Spacecraft class restructuring beyond propulsion transport.
