# Session 01 - Maneuver Binding Canonical Path

## Goal

`PyManeuverPlan` is a thin wrapper around a single `CoreManeuverPlan`,
not a dual-representation object. Body-name resolution moves out of
the bindings layer and into native core preparation. This closes the
binding boundary issues identified in
[maneuver.md section C.2](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/maneuver.md)
and completes the typed DTO goal of
[maneuver.md section D.3](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/maneuver.md).

## Preconditions

- Session 00 (maneuver command model) is complete.
- `ManeuverPlan` uses `ManeuverCommand` and `FrameReference`.

## Current-Branch State

- `PyManeuverPlan` in `native/python/src/types/maneuver_plan.rs` (line 6)
  holds `burns: Vec<ImpulsiveBurn>` AND `core_plan: Option<CoreManeuverPlan>`.
  Callers must handle both representations. `to_core_plan(body_names)` does
  body-name resolution inside the bindings layer.
  The spec says bindings should be transport adapters only
  ([maneuver.md C.2](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/maneuver.md)).

## Scope

### 1. Eliminate dual representation in `PyManeuverPlan`

- Modify `native/python/src/types/maneuver_plan.rs`; remove the
  `burns: Vec<ImpulsiveBurn>` field. `PyManeuverPlan` should hold only:
  ```rust
  pub(crate) plan: CoreManeuverPlan,
  ```
- Remove the `Option` wrapper on the core plan. Construction always
  produces a `CoreManeuverPlan`.
- `PyManeuverPlan::new(burns)` converts `Vec<ImpulsiveBurn>` into
  `CoreManeuverPlan` at construction time, not at `to_core_plan()` time.
- Remove `to_core_plan(body_names)`. Replace with a simple accessor:
  ```rust
  pub(crate) fn core_plan(&self) -> &CoreManeuverPlan { &self.plan }
  ```

### 2. Move body-name resolution into core preparation

- The current `ImpulsiveBurn::to_core_spec(body_names)` in
  `native/python/src/types/burn.rs` resolves `frame_body` strings into
  body indices using a scenario body-name list. After Session 00,
  `ImpulsiveBurnSpec` uses `FrameOriginRef::Body(String)` which is
  resolved at propagation preparation time, not at DTO conversion time.
- Remove the `body_names` parameter from `ImpulsiveBurn::to_core_spec()`.
  The binding-layer conversion should produce an `ImpulsiveBurnSpec` with
  a symbolic `FrameOriginRef::Body(name)`, deferring resolution to
  native preparation.
- Update `native/python/src/types/burn.rs` accordingly.

### 3. Update binding call sites

- Modify `native/python/src/bindings/propagation.rs`; where
  `PyManeuverPlan` is unpacked for `PropagationRequest`, call
  `.core_plan()` instead of `.to_core_plan(body_names)`.
- Modify `native/python/src/types/propagation_request.rs` if it passes
  body-name lists to `PyManeuverPlan`.
- Modify `native/python/src/bindings/objectives.rs`; where
  `ObjectivePlanResult` constructs a `PyManeuverPlan`, use `from_core()`
  (no body-name resolution needed).

### 4. Update `PyManeuverPlan` Python-facing methods

- `burn_count` getter reads from `self.plan.len()`.
- `total_delta_v` getter reads from `self.plan.total_delta_v()`.
- `__bool__` and `__repr__` use the single core plan.
- `from_core()` simplifies to direct field assignment.

### 5. Tests

- Add a unit test constructing `PyManeuverPlan` from `Vec<ImpulsiveBurn>`
  and verifying the core plan is immediately available.
- Verify `burn_count` and `total_delta_v` are correct.
- Verify all existing binding-level and Python-level maneuver tests pass.

## Constraints

- No changes to `ManeuverPlan` or `ManeuverCommand` types (landed in
  Session 00).
- No changes to Python `ManeuverPlan` or `PlanningResult` classes.
- No changes to objective parsing (Session 02).
- `ImpulsiveBurn` (the binding-layer DTO) continues to exist as a
  Python-facing typed object. Only its conversion to core types changes.

## Acceptance criteria

- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `pytest python/tests/` passes.
- `git grep -n "core_plan: Option" -- native/python/src/types/maneuver_plan.rs` returns no matches.
- `git grep -n "burns: Vec<ImpulsiveBurn>" -- native/python/src/types/maneuver_plan.rs` returns no matches.
- `git grep -n "to_core_plan" -- native/python/src/types/maneuver_plan.rs` returns no matches.
- `git grep -n "body_names" -- native/python/src/types/maneuver_plan.rs` returns no matches.
- All existing propagation and planner tests pass unchanged.

## Out of scope

- Objective/context dict parsing cleanup (Session 02).
- Python `Planner` API changes.
- New Python-facing `ManeuverPlan` builder methods.
