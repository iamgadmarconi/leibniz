# Session 04 - Finite Burn Segment Integration

## Goal
Wire `ManeuverCommand::Finite` into the propagation segment loop so that
finite-thrust burns are integrated as continuous acceleration over a time
span, with mass depletion, alongside the existing impulsive burn path. This
connects the maneuver-side type contracts (session 03) to the dynamics-side
thrust effector (dynamics session 07) through the preparation pipeline.

## Preconditions
- Maneuver session 03 (Finite Burn Model) is complete.
- `FiniteBurnSpec`, `GuidanceLaw`, `ManeuverCommand::Finite` exist.
- Dynamics session 07 (Thrust Effector) is complete.
- `ThrustPerturbation` exists and integrates into the dynamics force path.
- Spacecraft session 04 (Composable Thruster Model) is complete.
- `PropulsionSystem` exists with `total_force_b()`, `total_mass_flow()`.
- `cargo test -p native-core` passes.

## Scope

### 1. Finite burn segment partitioning

- Modify `native/core/src/maneuvers/segment.rs`: extend the segment
  partitioner to handle `ManeuverCommand::Finite` entries.
- For epoch-triggered finite burns with `FiniteBurnDuration::FixedSeconds`:
  the segment runs from trigger epoch to `trigger_epoch + duration_s`.
  During this segment, the dynamics model includes the thrust perturbation.
- For event-triggered finite burns: the segment starts at the event
  detection epoch and terminates at the specified duration or secondary
  event.
- For `UntilDepletion`: the segment terminates when
  `PropulsionSystem::total_fuel_mass()` reaches zero, implemented as a
  zero-crossing event on remaining fuel mass.

### 2. Thrust-to-dynamics handoff

- At segment preparation time, resolve `FiniteBurnSpec.thruster_throttles`
  against `Spacecraft.propulsion` to produce a concrete throttle vector.
  Error if any thruster name is not found.
- Construct `ManeuverForceSpec` from the resolved finite burn and pass it
  into `DynamicsRequest.maneuver_forces`.
- `DynamicsBuilder::prepare()` composes the thrust perturbation into the
  runtime force model alongside drag, SRP, and gravity perturbations.

### 3. Mass state integration

- During finite-burn segments, the state vector is extended to include mass
  as an additional integrated variable.
- The mass derivative is `-total_mass_flow(throttles)`.
- At segment boundaries (burn start/end), the state vector dimension
  transitions between `Translational6` and the mass-augmented layout.
- After the burn segment, the depleted mass is applied to the spacecraft
  for subsequent segments.

### 4. Update sequence execution

- Modify `native/core/src/maneuvers/sequence.rs`: the sequence executor
  must handle mixed impulsive + finite burn command lists.
- Impulsive burns remain instantaneous velocity changes at segment
  boundaries.
- Finite burns produce continuous trajectory segments with thrust
  acceleration and mass depletion.
- The `ManeuverTrajectory` output should include finite burn metadata:
  actual burn duration, fuel consumed, achieved delta-v.

### 5. Tests

- Add integration tests for:
  - Single finite burn with `FixedGuidance` + `FixedSeconds` duration:
    verify thrust acceleration appears in trajectory derivatives
  - Mass depletion: verify final mass equals initial minus integrated flow
  - Mixed plan: impulsive + finite burns in sequence, verify segment
    boundaries are correct
  - `UntilDepletion` termination: verify propagation stops when fuel runs
    out
  - Thruster name resolution: verify error on unknown thruster name
- Verify all existing impulsive-only maneuver tests pass unchanged.

## Constraints
- Impulsive burn handling must remain unchanged. Existing impulsive-only
  tests must not break.
- Finite burn segments must use the same integrator as the surrounding
  propagation. No separate integrator selection for burns.
- The state vector dimension change at burn boundaries must be handled
  cleanly (either via state augmentation or by running the burn segment
  with a separate dynamics model dimension).
- Do not implement attitude dynamics or rotational state. The thrust
  force is computed in body frame and rotated to inertial using the
  guidance law direction, not an attitude propagation.

## Acceptance criteria
- `cargo test -p native-core` passes.
- A propagation request with a `ManeuverCommand::Finite` entry produces
  a trajectory with non-zero thrust acceleration during the burn arc.
- Mass at end of finite burn segment is less than initial mass.
- All existing impulsive-only maneuver tests pass unchanged.

## Out of scope
- Attitude propagation or rotational dynamics.
- Optimal finite burn placement or primer vector extension for finite burns.
- Python binding exposure of finite burn execution results.
- Variable thrust profiles (throttle as function of time).
- Multi-segment finite burns with coast arcs in between (handled by
  multiple `ManeuverCommand::Finite` entries in sequence).
