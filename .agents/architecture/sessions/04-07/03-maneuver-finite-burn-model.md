# Session 03 - Finite Burn Model

## Goal
Introduce the `GuidanceLaw` trait, `FiniteBurnSpec`, and the
`ManeuverCommand::Finite` variant so that `ManeuverPlan` can express
continuous finite-thrust burns alongside existing impulsive commands. This
establishes the maneuver-side type contracts for finite-thrust propagation
without implementing the dynamics integration.

The design follows Nyx's `GuidanceLaw` trait pattern (decouple steering
logic from dynamics) and Orekit's separation of propulsion model, trigger,
and attitude provider.

## Preconditions
- Maneuver session 00 (Maneuver Command Model) is complete.
- `ManeuverCommand` enum exists with at least the `Impulsive` variant.
- Spacecraft session 04 (Composable Thruster Model) is complete.
- `PropulsionSystem`, `ThrusterSpec` exist in
  `native/core/src/spacecraft.rs`.
- `ManeuverForceSpec` seam exists on `DynamicsRequest` (dynamics session 06).
- `cargo test -p native-core` passes.

## Scope

### 1. Define `GuidanceLaw` trait

- Add new file `native/core/src/maneuvers/guidance.rs`:
  ```rust
  pub trait GuidanceLaw: Send + Sync {
      /// Thrust direction in the specified frame at time t given state.
      fn direction(&self, t: f64, state: &[f64]) -> [f64; 3];

      /// Throttle level [0.0, 1.0] at time t given state.
      fn throttle(&self, t: f64, state: &[f64]) -> f64;
  }
  ```
- This is the minimal trait following Nyx's pattern. Direction and throttle
  are functions of time and state, allowing both open-loop (time-based) and
  closed-loop (state-based) guidance.

### 2. Implement built-in guidance modes

- Add to `native/core/src/maneuvers/guidance.rs`:
  ```rust
  pub struct FixedGuidance {
      pub direction: [f64; 3],
      pub throttle: f64,
  }

  pub struct VelocityAlignedGuidance {
      pub throttle: f64,
  }
  ```
- `FixedGuidance` returns a constant direction and throttle (simplest case).
- `VelocityAlignedGuidance` computes direction as `v / |v|` from the state
  vector (thrust along velocity).
- Both implement `GuidanceLaw`.

### 3. Define `FiniteBurnSpec`

- Add to `native/core/src/maneuvers/types.rs`:
  ```rust
  pub struct FiniteBurnSpec {
      pub thruster_throttles: Vec<(String, f64)>,  // (thruster_name, throttle)
      pub trigger: BurnTrigger,
      pub duration: FiniteBurnDuration,
      pub frame: BurnFrame,
      pub guidance: Box<dyn GuidanceLaw>,
  }

  pub enum FiniteBurnDuration {
      FixedSeconds(f64),
      UntilEvent(EventCondition),
      UntilDepletion,
  }
  ```
- `thruster_throttles` maps thruster names to throttle levels, allowing
  selective activation of thrusters from the `PropulsionSystem`.
- `FiniteBurnDuration` follows GMAT's `FiniteBurn` pattern of supporting
  fixed-duration, event-terminated, and burn-to-depletion modes.

### 4. Add `Finite` variant to `ManeuverCommand`

- Modify `native/core/src/maneuvers/types.rs`; extend `ManeuverCommand`:
  ```rust
  pub enum ManeuverCommand {
      Impulsive(ImpulsiveBurnSpec),
      Finite(FiniteBurnSpec),
  }
  ```

### 5. Update `ManeuverPlan` validation

- Extend `ManeuverPlan::validate()` to validate `FiniteBurnSpec` entries:
  - `thruster_throttles` is non-empty
  - all throttle values are in `[0.0, 1.0]`
  - `FiniteBurnDuration::FixedSeconds` is positive and finite
  - guidance law is present (non-null box)
- Validation does NOT check thruster names against `PropulsionSystem` at
  this level. That cross-validation happens at preparation time when
  `Spacecraft` and `ManeuverPlan` are composed.

### 6. Update module exports

- Add `guidance` to `native/core/src/maneuvers/mod.rs` exports.
- Re-export `GuidanceLaw`, `FixedGuidance`, `VelocityAlignedGuidance`,
  `FiniteBurnSpec`, `FiniteBurnDuration`.

### 7. Tests

- Add unit tests for:
  - `FixedGuidance` returns constant direction and throttle
  - `VelocityAlignedGuidance` computes correct direction from state vector
  - `FiniteBurnSpec` validation with valid and invalid inputs
  - `ManeuverPlan` validation accepts plans with mixed impulsive and finite
    commands
  - `ManeuverPlan` validation rejects invalid finite burn specs
- Verify all existing maneuver tests pass unchanged.

## Constraints
- No dynamics integration of finite burns. This session defines the type
  contracts only.
- No changes to `PropagationService` segment handling or sequence execution.
- `GuidanceLaw` is `Send + Sync` to allow use in threaded propagation.
- The `Box<dyn GuidanceLaw>` on `FiniteBurnSpec` means `FiniteBurnSpec` is
  not `Clone`. If `ManeuverCommand` needs `Clone`, use `Arc<dyn GuidanceLaw>`
  instead and document the choice.
- Do not implement polynomial steering profiles (Nyx's angle-based
  `MnvrRepr::Angles`) in this session. `FixedGuidance` and
  `VelocityAlignedGuidance` are sufficient initial modes.

## Acceptance criteria
- `cargo test -p native-core` passes.
- `git grep -n "GuidanceLaw" -- native/core/src/maneuvers/guidance.rs`
  returns at least one match.
- `git grep -n "FiniteBurnSpec" -- native/core/src/maneuvers/types.rs`
  returns at least one match.
- `git grep -n "ManeuverCommand::Finite" -- native/core/src/maneuvers/`
  returns at least one match.
- All existing maneuver and propagation tests pass unchanged.

## Out of scope
- Finite burn segment integration in propagation (maneuver session 04).
- ThrustPerturbation dynamics (dynamics session 07).
- Polynomial or optimal steering profiles.
- Thruster-name cross-validation against PropulsionSystem at plan level.
- Python binding exposure of finite burn types.
