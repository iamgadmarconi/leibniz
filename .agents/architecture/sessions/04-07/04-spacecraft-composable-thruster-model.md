# Session 04 - Composable Thruster Model

## Goal
Replace the placeholder `PropulsionSpec` (single-thruster scalar bag) with a
composable propulsion system: individual `ThrusterSpec` structs with body-frame
mounting geometry, `FuelTank` structs, and a `PropulsionSystem` that composes
them. This enables future attitude dynamics by providing the position and
direction data needed to compute thrust torque via moment-arm cross products.

This closes the gap identified in
[spacecraft.md C.1](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/spacecraft.md):
"`Spacecraft` owns optional subsystem specs: propulsion, payloads/instruments,
attitude-related config" and advances it beyond the placeholder landed in
session 00.

The design follows Basilisk's `THRSimConfig` pattern (per-thruster body-frame
`position_b` + `direction_b` enabling `torque = r x F`), GMAT's tank-thruster
association model, and Orekit's separation of propulsion model from trigger
and guidance.

## Preconditions
- Session 00 (Spacecraft Subsystem Specs) is complete.
- `PropulsionSpec`, `Spacecraft`, and existing tests compile and pass.
- `cargo test -p native-core` passes.

## Scope

### 1. Define `ThrusterSpec`

- Add to `native/core/src/spacecraft.rs`:
  ```rust
  #[derive(Debug, Clone, PartialEq)]
  pub struct ThrusterSpec {
      pub name: String,
      pub position_b: [f64; 3],   // mount position in body frame [m]
      pub direction_b: [f64; 3],  // thrust direction unit vector in body frame
      pub max_thrust_n: f64,      // maximum thrust [N]
      pub isp_s: f64,             // specific impulse [s]
  }
  ```
- Add `ThrusterSpec::validate()` checking:
  - `name` is non-empty
  - `max_thrust_n` and `isp_s` are finite and non-negative
  - `direction_b` is a unit vector (within tolerance) or auto-normalize with
    validation error if zero-length
  - `position_b` components are finite

### 2. Add derived methods to `ThrusterSpec`

- `force_b(&self, throttle: f64) -> [f64; 3]`: thrust vector in body frame.
  `throttle * max_thrust_n * direction_b`. Throttle is clamped to `[0.0, 1.0]`.
- `torque_b(&self, throttle: f64) -> [f64; 3]`: torque about body origin.
  `cross(position_b, force_b(throttle))`.
- `mass_flow_rate(&self, throttle: f64) -> f64`: fuel consumption rate in kg/s.
  `throttle * max_thrust_n / (isp_s * G0)` where `G0 = 9.80665`.

### 3. Define `FuelTank`

- Add to `native/core/src/spacecraft.rs`:
  ```rust
  #[derive(Debug, Clone, PartialEq)]
  pub struct FuelTank {
      pub name: String,
      pub fuel_mass_kg: f64,
  }
  ```
- Add `FuelTank::validate()` checking:
  - `name` is non-empty
  - `fuel_mass_kg` is finite and non-negative

### 4. Define `PropulsionSystem`

- Add to `native/core/src/spacecraft.rs`:
  ```rust
  #[derive(Debug, Clone, PartialEq)]
  pub struct PropulsionSystem {
      pub tanks: Vec<FuelTank>,
      pub thrusters: Vec<ThrusterSpec>,
      pub thruster_tank_map: Vec<usize>,  // thrusters[i] draws from tanks[thruster_tank_map[i]]
  }
  ```
- Add `PropulsionSystem::validate()` checking:
  - at least one thruster
  - at least one tank
  - `thruster_tank_map.len() == thrusters.len()`
  - all indices in `thruster_tank_map` are valid into `tanks`
  - no duplicate thruster names
  - no duplicate tank names
  - all thrusters and tanks individually validate

### 5. Add derived methods to `PropulsionSystem`

- `total_force_b(&self, throttles: &[f64]) -> [f64; 3]`: sum of forces from
  all thrusters. Panics if `throttles.len() != thrusters.len()`.
- `total_torque_b(&self, throttles: &[f64]) -> [f64; 3]`: sum of torques from
  all thrusters.
- `total_mass_flow(&self, throttles: &[f64]) -> f64`: sum of mass flow rates
  from all thrusters.
- `total_fuel_mass(&self) -> f64`: sum of all tank fuel masses.

### 6. Replace `PropulsionSpec` on `Spacecraft`

- Change `Spacecraft.propulsion` from `Option<PropulsionSpec>` to
  `Option<PropulsionSystem>`.
- Update `Spacecraft::with_propulsion()` signature to accept
  `PropulsionSystem`.
- Update `Spacecraft::validate()` to delegate to
  `PropulsionSystem::validate()`.

### 7. Remove `PropulsionSpec`

- Delete the `PropulsionSpec` struct and its `validate()` impl.
- Remove associated tests (`propulsion_spec_validate_accepts_valid_values`,
  `propulsion_spec_validate_rejects_invalid_values`).

### 8. Tests

- Add unit tests for:
  - `ThrusterSpec::validate()` with valid and invalid inputs (zero direction,
    negative thrust, empty name)
  - `ThrusterSpec::force_b()` and `torque_b()` with known geometry
  - `ThrusterSpec::mass_flow_rate()` against hand-calculated values
  - `FuelTank::validate()` with valid and invalid inputs
  - `PropulsionSystem::validate()` with out-of-bounds tank index, duplicate
    names, empty thruster list
  - `PropulsionSystem::total_force_b()` with multiple thrusters verifying
    vector sum
  - `PropulsionSystem::total_torque_b()` with known geometry verifying
    cross-product sum
  - `Spacecraft::with_propulsion()` carries `PropulsionSystem` through
  - `Spacecraft::validate()` catches invalid propulsion system
- Verify all existing spacecraft and propagation tests pass unchanged.

## Constraints
- `PropulsionSpec` is fully removed, not deprecated alongside the new types.
- Existing `Spacecraft::new(physical)` call sites must compile unchanged
  (propulsion defaults to `None`).
- Do not change `PropagationService`, `DynamicsService`, `ScenarioSpec`, or
  `ManeuverPlan` in this session. Consumer migration is session 05.
- Do not introduce attitude state or rotational dynamics. Body-frame position
  and direction are declared for future torque computation but are not consumed
  by any dynamics model in this session.
- `G0` constant (`9.80665 m/s^2`) should be defined once, not duplicated. Place
  in an appropriate constants location or at module level.

## Acceptance criteria
- `cargo test -p native-core` passes.
- `git grep -n "PropulsionSpec" -- native/core/src/spacecraft.rs` returns zero
  matches.
- `git grep -n "ThrusterSpec" -- native/core/src/spacecraft.rs` returns at
  least one match.
- `git grep -n "FuelTank" -- native/core/src/spacecraft.rs` returns at least
  one match.
- `git grep -n "PropulsionSystem" -- native/core/src/spacecraft.rs` returns at
  least one match.
- `git grep -n "position_b" -- native/core/src/spacecraft.rs` returns at least
  one match.
- `git grep -n "direction_b" -- native/core/src/spacecraft.rs` returns at least
  one match.
- `git grep -n "torque_b" -- native/core/src/spacecraft.rs` returns at least
  one match.
- All existing propagation and spacecraft tests pass unchanged.

## Out of scope
- Python binding updates for the new propulsion types (session 05).
- Scenario/validation updates for the new types (session 05).
- Finite-burn dynamics or maneuver integration.
- Attitude state, inertia tensor, or rotational EOM.
- Tank thermodynamic models (pressure, temperature, blow-down curves).
- Thruster ramp profiles or duty cycle modeling.
- Multiple-tank blending (mixRatio). Each thruster draws from exactly one tank.

## Reference Library Patterns Applied

| Pattern | Source | Application |
| --- | --- | --- |
| Per-thruster body-frame position + direction | Basilisk `THRSimConfig` | `ThrusterSpec.position_b`, `direction_b` |
| Torque via moment arm cross product | Basilisk `computeForceTorque()` | `ThrusterSpec::torque_b()` |
| Tank-thruster association | GMAT `Thruster.tankNames` | `PropulsionSystem.thruster_tank_map` |
| Separation of propulsion model from guidance | Orekit `PropulsionModel` / `ManeuverTriggers` | Propulsion types here; guidance in maneuver track |
| Isp-based mass flow rate | All four libraries | `mass_flow_rate = thrust / (isp * g0)` |
