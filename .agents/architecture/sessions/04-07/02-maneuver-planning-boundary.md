# Session 02 - Maneuver Planning Boundary Cleanup

## Goal

Objective, context, and constraint parsing semantics move from the
bindings layer into native core. The bindings layer becomes a thin
extractor that converts Python types into typed Rust DTOs and calls
native planning services. Python `Planner._build_context()` is replaced
with typed native request construction through `ScenarioSpec + Context`.
This closes the boundary leakage issues identified in
[maneuver.md sections C.1, C.2, C.3](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/maneuver.md)
and completes migration step
[maneuver.md D.4](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/maneuver.md).

## Preconditions

- Sessions 00 and 01 (maneuver command model and binding canonical path)
  are complete.
- `PyManeuverPlan` is a single-representation wrapper.
- `ManeuverPlan` uses `ManeuverCommand` and `FrameReference`.

## Current-Branch State

- `parse_context()`, `parse_constraints()`, `parse_objective()`, and
  `parse_prior_burns()` in `native/python/src/bindings/objectives.rs`
  (lines 249-566) perform scenario-aware semantic work: dynamics mode
  parsing, integrator config construction, body ephemeris assembly,
  time-window parsing, and constraint interpretation.
  The spec says this belongs in native core
  ([maneuver.md C.2, C.3, D.4](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/maneuver.md)).

- Python `Planner._build_context()` in `python/leibniz/api/planner.py`
  (line 318) assembles a raw dict with dynamics_mode, mu, central_body,
  body_names, etc. This is a second context schema alongside `Context<'a>`.
  The spec says Python should not own context dict schemas as the canonical
  contract
  ([maneuver.md C.1](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/maneuver.md)).

## Scope

### 1. Define typed `PlanningRequest` in native core

- Add to `native/core/src/maneuvers/` (new file or extend `types.rs`):
  ```rust
  pub struct PlanningRequest {
      pub objective: PlanningObjective,
      pub context: PlanningContext,
      pub constraints: ObjectiveConstraints,
      pub strategy: SolverStrategy,
      pub prior_burns: Vec<ImpulsiveBurnSpec>,
  }
  ```
  `PlanningObjective` is the existing objective type from
  `native/core/src/objectives/types.rs`, promoted to the planning
  request boundary.
- `PlanningContext` should carry the resolved fields that
  `parse_context()` currently assembles from dicts: state, epoch, mu,
  dynamics mode, integrator config, body ephemerides, central body
  radius. These fields already exist in
  `native/core/src/objectives/types.rs` as `PlanningContext`.
  The change is making it the *canonical* input rather than having
  the binding layer construct it from raw dicts.

### 2. Move parsing semantics into core

- Add a `PlanningRequest::from_scenario_and_spacecraft()` (or equivalent
  builder) in native core that derives `PlanningContext` from
  `ScenarioSpec + Spacecraft + Context`, rather than from raw dict
  fields.
- For the objective parsing: the binding layer currently does extensive
  string-matching and dict-unpacking in `parse_objective()` (lines
  249-431 of `objectives.rs`). Introduce typed `PyPlanningObjective`
  and `PyPlanningConstraints` DTOs at the binding boundary. The binding
  layer extracts typed fields from Python; native core interprets them.
- This is the largest sub-step. It should be done incrementally:
  first introduce the typed boundary DTOs, then migrate parsing logic
  behind them, then remove the raw dict path.

### 3. Simplify binding-layer `objectives.rs`

- `parse_context()` should be replaced by constructing a
  `PyPlanningContext` DTO from typed Python fields, then converting
  it to `CorePlanningContext`.
- `parse_constraints()` should become extraction from a typed
  `PyPlanningConstraints` DTO.
- `parse_objective()` should become extraction from a typed
  `PyPlanningObjective` DTO hierarchy.
- `parse_prior_burns()` should become extraction from a typed
  `PyManeuverPlan` (the plan already carries burns).
- The dict-key-based `get_str`, `get_f64`, `get_opt_f64` helpers should
  either be removed or shrink significantly.

### 4. Update Python `Planner`

- Replace `_build_context()` dict assembly in
  `python/leibniz/api/planner.py` (line 318) with construction of a
  typed native planning request object. The Python planner should pass
  `scenario.to_native_spec()` and `spacecraft` to the native layer,
  not hand-assemble a dict with `dynamics_mode`, `mu`,
  `central_body_radius`, etc.
- `solve()` should call a typed native entry point that accepts the
  new `PlanningRequest` (or its PyO3 equivalent), not
  `_native.plan_objective(objective_dict, context_dict, ...)`.
- Objective dict schemas (`{"type": "set_apoapsis", ...}`) should
  become typed Python objects or typed native DTOs. If this is too
  large for one session, the objective dict can remain as a
  transitional input with the binding layer doing thin extraction
  only, and full typing deferred to a follow-up.

### 5. Tests

- Add unit tests for `PlanningRequest` construction from
  `ScenarioSpec + Spacecraft + Context`.
- Verify planner solve produces identical results through the new path.
- Verify all existing planner and propagation tests pass.

## Constraints

- Do not change planning physics or solver behavior.
- Do not remove `plan_objective` binding function until the new typed
  entry point is stable and all Python tests pass through it.
- If full objective typing is too large, keep objective dicts as a
  transitional input with the binding layer doing extraction only
  (no semantic interpretation). Document the remaining objective-typing
  debt clearly.
- Do not change `ManeuverPlan`, `ManeuverCommand`, or `FrameReference`
  types (landed in Session 00).
- Do not change `PyManeuverPlan` structure (landed in Session 01).

## Acceptance criteria

- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `pytest python/tests/` passes.
- `git grep -n "fn parse_context" -- native/python/src/bindings/objectives.rs` returns no matches (or the function is a thin DTO extractor, not a semantic parser).
- `git grep -n "_build_context" -- python/leibniz/api/planner.py` returns no matches.
- `git grep -n "dynamics_mode" -- python/leibniz/api/planner.py` returns no matches.
- `git grep -n "PlanningRequest" -- native/core/src/` returns at least one match.
- All existing planner, propagation, and simulation tests pass unchanged.

## Out of scope

- Full typed objective hierarchy (can be a follow-up if scoping requires it).
- New planning features or solver algorithms.
- Finite-burn planning.
- Constraint dict schema evolution beyond what is needed to move parsing
  into core.
