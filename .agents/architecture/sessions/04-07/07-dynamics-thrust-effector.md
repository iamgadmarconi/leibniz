# Session 07 - Thrust Effector

## Goal
Implement `ThrustPerturbation` as a dynamics force contributor that computes
translational acceleration from a `PropulsionSystem` and guidance law, and
integrates mass depletion as an additional state derivative. This fills the
`ManeuverForceSpec` seam established in dynamics session 06 with a concrete
thrust model.

The design follows Basilisk's `ThrusterDynamicEffector` pattern (thrust as
a composable dynamics effector) and Orekit's `PropulsionModel` pattern (thrust
acceleration = thrust vector / mass, mass derivative = -flow rate).

## Preconditions
- Dynamics session 06 (Maneuver Force Seam) is complete.
- `ManeuverForceSpec` exists on `DynamicsRequest`.
- `DynamicsBuilder::prepare()` accepts and threads `maneuver_forces`.
- Spacecraft session 04 (Composable Thruster Model) is complete.
- `PropulsionSystem` exists with `total_force_b()`, `total_torque_b()`,
  `total_mass_flow()`.
- Maneuver session 03 (Finite Burn Model) is complete.
- `GuidanceLaw` trait exists.
- `cargo test -p native-core` passes.

## Scope

### 1. Populate `ManeuverForceSpec`

- Modify `native/core/src/dynamics/request.rs`: replace the placeholder
  `ManeuverForceSpec` with a concrete variant:
  ```rust
  pub enum ManeuverForceSpec {
      Thrust(ThrustForceConfig),
  }

  pub struct ThrustForceConfig {
      pub propulsion: PropulsionSystem,
      pub throttles: Vec<f64>,
      pub guidance: Arc<dyn GuidanceLaw>,
  }
  ```
- `ThrustForceConfig` carries the resolved propulsion system, throttle
  vector, and guidance law for a single active finite burn.

### 2. Implement `ThrustPerturbation`

- Add new file `native/core/src/dynamics/perturbations/thrust.rs`:
  ```rust
  pub struct ThrustPerturbation {
      propulsion: PropulsionSystem,
      throttles: Vec<f64>,
      guidance: Arc<dyn GuidanceLaw>,
  }
  ```
- Implement the `Perturbation` trait (or equivalent acceleration
  contribution interface):
  - `acceleration(t, state, mass) -> [f64; 3]`:
    1. Query `guidance.direction(t, state)` for thrust direction
    2. Query `guidance.throttle(t, state)` for throttle scaling
    3. Compute `force_inertial = rotate_body_to_inertial(total_force_b(throttles * guidance_throttle), guidance_direction)`
    4. Return `force_inertial / current_mass`
  - The body-to-inertial rotation uses the guidance direction to define
    the thrust pointing. For `FixedGuidance`, this is constant. For
    `VelocityAlignedGuidance`, it aligns the net body-frame thrust vector
    with the velocity direction.

### 3. Mass derivative contribution

- `ThrustPerturbation` also provides a mass derivative:
  `dm/dt = -total_mass_flow(throttles * guidance_throttle)`.
- This is added to the state derivatives at the mass index position
  when the state layout includes mass (`TranslationalMass7` or future
  augmented layouts).
- When mass reaches zero (or total fuel is depleted), throttle is forced
  to zero.

### 4. Compose into dynamics builder

- Modify `native/core/src/dynamics/service.rs`: when
  `DynamicsRequest.maneuver_forces` contains `ManeuverForceSpec::Thrust`
  entries, construct `ThrustPerturbation` and add it to the runtime
  perturbation stack alongside drag, SRP, and gravity.
- The thrust perturbation participates in the same RHS evaluation loop
  as all other perturbations.

### 5. Register in perturbation module

- Add `thrust` to `native/core/src/dynamics/perturbations/mod.rs` exports.
- Follow the same module pattern as `drag.rs`, `gravity.rs`, `srp.rs`.

### 6. Tests

- Add unit tests for:
  - `ThrustPerturbation::acceleration()` with `FixedGuidance`: verify
    acceleration magnitude equals `thrust / mass` and direction matches
    guidance
  - `ThrustPerturbation` mass derivative: verify `dm/dt` matches
    expected flow rate
  - Zero-fuel cutoff: verify throttle goes to zero when fuel is depleted
  - Integration with `DynamicsBuilder::prepare()`: verify thrust
    perturbation appears in the prepared model when `maneuver_forces`
    is non-empty
  - Integration with `DynamicsBuilder::prepare()`: verify no thrust
    perturbation when `maneuver_forces` is empty (backward compatibility)
- Verify all existing dynamics and propagation tests pass unchanged.

## Constraints
- Thrust perturbation must implement the same trait/interface as existing
  perturbations (drag, SRP, gravity). No special-case code paths in the
  RHS evaluator.
- The body-to-inertial rotation for thrust direction is simplified in
  this session: it uses the guidance law's direction output as the
  inertial thrust direction. Full body-frame attitude propagation is
  out of scope.
- Mass derivative is only active when the state layout includes mass.
  For `Translational6` state (no mass state), thrust is still applied
  as acceleration but mass is not depleted.
- Do not add torque contributions to the dynamics. Torque computation
  methods exist on `ThrusterSpec` but are not consumed until attitude
  dynamics are implemented.

## Acceptance criteria
- `cargo test -p native-core` passes.
- `git grep -n "ThrustPerturbation" -- native/core/src/dynamics/` returns
  at least one match.
- `git grep -n "thrust" -- native/core/src/dynamics/perturbations/mod.rs`
  returns at least one match.
- A dynamics model prepared with `ManeuverForceSpec::Thrust` produces
  non-zero acceleration at evaluation time.
- A dynamics model prepared with empty `maneuver_forces` behaves
  identically to before this session.
- All existing dynamics, propagation, and maneuver tests pass unchanged.

## Out of scope
- Attitude dynamics or torque integration (future Phase 5).
- Thruster ramp profiles, duty cycle, or blow-down curves.
- Variable throttle scheduling (throttle changes within a single segment).
- Polynomial steering profiles on the guidance law.
- Python binding exposure of thrust perturbation diagnostics.
- Acceleration diagnostics breakout for thrust contribution (can be added
  later alongside existing drag/SRP diagnostics).
