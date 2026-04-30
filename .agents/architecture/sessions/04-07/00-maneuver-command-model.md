# Session 00 - Maneuver Command Model

## Goal

`ManeuverPlan` owns typed `ManeuverCommand` values instead of a flat
`Vec<ImpulsiveBurnSpec>`. `ImpulsiveBurnSpec` uses a semantic
`FrameOriginRef` instead of mixed raw fields. `ManeuverPlan` implements
`Validatable`. This closes the type-system gaps identified in
[maneuver.md section B.2](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/maneuver.md)
and
[maneuver.md section B.3](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/maneuver.md).

## Context

The 04-08 session set (specifically
[08-maneuver-plan-rollout](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-08/08-maneuver-plan-rollout.md))
landed the major structural wins:

- `PropagationRequest` consumes `ManeuverPlan`, not raw burn lists
  ([maneuver.md D.2](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/maneuver.md))
- Python `PlanningResult` separates plan from report
  ([maneuver.md D.1](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/maneuver.md))
- `PyManeuverPlan` typed DTO exists at the binding boundary
  ([maneuver.md D.3](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/maneuver.md))
- Legacy dict-parsing entrypoints (`parse_burns`, `integrate_*_with_maneuvers`)
  are removed
  ([maneuver.md D.5](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/maneuver.md))

The 04-09 dynamics sessions landed the maneuver force seam on `DynamicsRequest`
([06-maneuver-force-seam](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-09/06-maneuver-force-seam.md)),
establishing the preparation boundary for future finite-thrust composition.

The remaining gaps are type-system refinement and boundary cleanup:

1. `ManeuverPlan` is a flat burn list, not a typed command program
2. `ImpulsiveBurnSpec` mixes abstraction levels for frame origin
3. `ManeuverPlan` has no `Validatable` impl
4. `PyManeuverPlan` carries a dual representation (Session 01)
5. body-name resolution happens in bindings, not core preparation (Session 01)
6. objective/context/constraint parsing is semantic work in bindings (Session 02)

This session addresses gaps 1-3.

## Current-Branch State

- `ManeuverPlan` in `native/core/src/maneuvers/types.rs` (line 222) is
  `burns: Vec<ImpulsiveBurnSpec>` + `total_delta_v: f64`. There is no
  `ManeuverCommand` enum.

- `ImpulsiveBurnSpec` in `native/core/src/maneuvers/types.rs` (line 142)
  carries both `frame_origin: [f64; 6]` (resolved runtime state) and
  `frame_body: Option<String>` (symbolic reference) as sibling fields.

- `ManeuverKind` enum exists in `native/core/src/maneuvers/types.rs` (line 18)
  with `Impulsive` and `FiniteBurn` variants, but it is not used by
  `ManeuverPlan`. It is a classification tag, not a command wrapper.

## Preconditions

- Sessions 00 through 06 (dynamics alignment) are complete.
- `ManeuverPlan` is already consumed by `PropagationRequest`.

## Scope

### 1. Introduce `FrameOriginRef`

- Add to `native/core/src/maneuvers/types.rs`:
  ```rust
  /// Semantic reference for the frame origin used in LVLH/VNB burns.
  /// Resolved into a runtime state vector during preparation.
  #[derive(Debug, Clone, PartialEq)]
  pub enum FrameOriginRef {
      /// Use the integration frame origin (zero offset). Correct when the
      /// integration frame is already body-centered.
      IntegrationOrigin,
      /// Use the scenario's central body.
      CentralBody,
      /// Use a named body, resolved via Context at preparation time.
      Body(String),
  }
  ```
- Add `FrameReference` value object:
  ```rust
  /// Complete frame specification for a burn's delta-V vector.
  #[derive(Debug, Clone, PartialEq)]
  pub struct FrameReference {
      /// Basis directions (Inertial, LVLH, VNB).
      pub basis: BurnFrame,
      /// Origin for relative state computation.
      pub origin: FrameOriginRef,
  }
  ```

### 2. Update `ImpulsiveBurnSpec`

- Replace the mixed fields:
  ```rust
  // Remove:
  pub frame: BurnFrame,
  pub frame_origin: [f64; 6],
  pub frame_body: Option<String>,

  // Replace with:
  pub frame: FrameReference,
  ```
- Update constructors (`new`, `with_frame`, `event_triggered`) to build
  `FrameReference` values. `new()` and `with_frame()` should default to
  `FrameOriginRef::IntegrationOrigin`.
- Update all internal call sites that read `frame_origin` or `frame_body`
  to work through `FrameReference`. The preparation path in
  `native/core/src/maneuvers/impulsive.rs` and
  `native/core/src/maneuvers/sequence.rs` should resolve `FrameOriginRef`
  into a concrete `[f64; 6]` state vector at execution time using the
  existing `EventContext` body-state lookup.

### 3. Introduce `ManeuverCommand`

- Add to `native/core/src/maneuvers/types.rs`:
  ```rust
  /// A single command in a maneuver plan.
  #[derive(Debug, Clone, PartialEq)]
  pub enum ManeuverCommand {
      /// Instantaneous velocity change.
      Impulsive(ImpulsiveBurnSpec),
      // Future variants:
      // Finite(FiniteBurnSpec),
      // LowThrust(LowThrustSpec),
  }
  ```
- Add convenience accessors:
  ```rust
  impl ManeuverCommand {
      pub fn as_impulsive(&self) -> Option<&ImpulsiveBurnSpec> { ... }
      pub fn is_impulsive(&self) -> bool { ... }
  }
  ```
- Remove `ManeuverKind` enum (line 18). It is an unused classification tag
  that `ManeuverCommand` supersedes.

### 4. Update `ManeuverPlan`

- Replace the flat burn list:
  ```rust
  // Remove:
  pub burns: Vec<ImpulsiveBurnSpec>,
  pub total_delta_v: f64,

  // Replace with:
  commands: Vec<ManeuverCommand>,
  ```
- Make `commands` private. Access through methods:
  ```rust
  impl ManeuverPlan {
      pub fn new(commands: Vec<ManeuverCommand>) -> LeibnizResult<Validated<Self>> { ... }
      pub fn commands(&self) -> &[ManeuverCommand] { ... }
      pub fn impulsive_burns(&self) -> impl Iterator<Item = &ImpulsiveBurnSpec> { ... }
      pub fn total_delta_v(&self) -> f64 { ... }
      pub fn len(&self) -> usize { ... }
      pub fn is_empty(&self) -> bool { ... }
  }
  ```
- `from_burns()` remains as a convenience constructor that wraps each
  `ImpulsiveBurnSpec` in `ManeuverCommand::Impulsive`.
- `total_delta_v` becomes a computed method, not a stored field.

### 5. Implement `Validatable` for `ManeuverPlan`

- Add validation in `native/core/src/maneuvers/types.rs`:
  - all delta-V components are finite
  - epoch-triggered burns have finite, non-negative epochs
  - event-triggered burns have valid occurrence counts (>= 1)
  - frame references are internally consistent (Inertial burns do not
    require a body origin)
- Return `Validated<ManeuverPlan>` from the validated constructor.

### 6. Update propagation consumers

- Update `native/core/src/propagation/request.rs`;
  `PropagationRequest.maneuver_plan` type remains `ManeuverPlan` (not
  `Validated<ManeuverPlan>`; validation happens at the service boundary).
- Update `native/core/src/maneuvers/sequence.rs`;
  `propagate_with_maneuvers_ctx()` iterates `plan.impulsive_burns()`
  instead of `plan.burns`.
- Update `native/core/src/maneuvers/impulsive.rs`; burn application uses
  `FrameReference` instead of separate `frame` + `frame_origin` fields.
  The resolution of `FrameOriginRef` into a concrete state vector should
  use the existing `EventContext` body-state lookup path.

### 7. Tests

- Add unit tests for `FrameOriginRef` and `FrameReference` construction.
- Add unit tests for `ManeuverCommand` accessor methods.
- Add validation tests for `ManeuverPlan`: valid plans pass, invalid
  delta-V (NaN, infinite) is rejected, invalid epoch is rejected.
- Verify all existing maneuver propagation tests pass unchanged (the
  `from_burns()` convenience path preserves backward compatibility).

## Constraints

- No finite-burn or low-thrust command implementation. Future variants are
  comments only.
- No changes to `ManeuverTrajectory` or `ManeuverLeg`.
- No changes to public Python API or binding signatures in this session.
  `PyManeuverPlan` continues to use `to_core_plan()` (cleaned up in
  Session 01).
- `FrameOriginRef` resolution uses the existing `EventContext` body-state
  lookup path, not a new resolution mechanism.
- The `ManeuverForceSpec` seam from
  [06-maneuver-force-seam](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-09/06-maneuver-force-seam.md)
  is not connected to `ManeuverCommand` in this session. That connection
  happens when finite-thrust is actually implemented.

## Acceptance criteria

- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `git grep -n "pub enum ManeuverCommand" -- native/core/src/maneuvers/types.rs` returns one match.
- `git grep -n "pub enum FrameOriginRef" -- native/core/src/maneuvers/types.rs` returns one match.
- `git grep -n "pub struct FrameReference" -- native/core/src/maneuvers/types.rs` returns one match.
- `git grep -n "pub enum ManeuverKind" -- native/core/src/maneuvers/types.rs` returns no matches.
- `git grep -n "frame_origin: \[f64" -- native/core/src/maneuvers/types.rs` returns no matches.
- `git grep -n "frame_body: Option<String>" -- native/core/src/maneuvers/types.rs` returns no matches.
- `git grep -n "commands:" -- native/core/src/maneuvers/types.rs` returns a match inside `ManeuverPlan`.
- `git grep -n "impl Validatable for ManeuverPlan" -- native/core/src/maneuvers/` returns one match.
- All existing propagation and maneuver tests pass unchanged.

## Out of scope

- Finite-burn or low-thrust command types beyond commented placeholders.
- Binding-layer cleanup (Session 01).
- Objective/planning boundary cleanup (Session 02).
- Mass-state dynamics or thrust-mass coupling.
