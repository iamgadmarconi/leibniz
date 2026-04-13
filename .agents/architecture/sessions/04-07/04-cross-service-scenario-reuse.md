# Session 04 - Cross-Service Scenario Reuse

## Goal

`ScenarioSpec` is consumed by at least one service beyond propagation,
demonstrating the cross-service reuse that
[scenario.md section C.3](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/scenario.md)
identifies as "one of the main architectural benefits of creating it." The
`Planner` module is the primary target, as it already consumes scenario-like
inputs and would benefit most immediately from a shared world model.

## Preconditions

- Scenario sessions 00 and 03 are complete (validated, declarative `ScenarioSpec`).
- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.

## Background

[scenario.md section C.3](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/scenario.md)
states:

> Once `ScenarioSpec` exists in native core, it should be reusable by:
> propagation, planning, transfers, coverage, access.

Currently, `ScenarioSpec` is consumed only by `PropagationService` and
`BatchPropagationService`. Other modules reconstruct scenario semantics
independently:

- `Planner` in `python/leibniz/api/planner.py` calls `propagate` internally
  but constructs its own scenario fragments.
- `Transfers` in `python/leibniz/api/transfers.py` accesses body constants
  directly without going through `ScenarioSpec`.
- `Coverage` in `python/leibniz/api/coverage.py` propagates through
  `Simulation` which uses `Scenario` but the coverage logic itself does not
  consume `ScenarioSpec` at the native level.

## Scope

### 1. Audit current Planner scenario consumption

- Read `python/leibniz/api/planner.py` and identify every point where the
  planner accesses scenario-like data: dynamics type, body constants, frame,
  epoch, central body. Document which of these are currently sourced from
  the Python `Scenario` object vs. reconstructed independently.
- Identify the native planner entry points (if any) and what scenario data
  they accept.

### 2. Route Planner through `ScenarioSpec`

- Modify the planner's propagation calls to accept and forward
  `ScenarioSpec` (or the Python `Scenario` that converts to one) rather
  than extracting scenario fragments ad hoc.
- If the planner performs body constant lookups (mu for delta-v
  calculations, radius for altitude constraints), route those through
  `Context::resolve_environment()` using the `ScenarioSpec` rather than
  performing independent registry lookups.
- Ensure the planner's `solve()` method uses the same `ScenarioSpec` for
  all internal propagation calls, so the world model is consistent across
  the planning horizon.

### 3. Verify Transfers module compatibility

- Read `python/leibniz/api/transfers.py` and identify whether it could
  accept a `ScenarioSpec` for body constant lookups (mu values for Lambert
  solvers, departure/arrival body radii). If the integration is
  straightforward, include it. If it requires significant refactoring,
  document it as a future session.

### 4. Add integration test

- Add a test that demonstrates the same `ScenarioSpec` being used by both
  propagation and planning in a single workflow, confirming consistent world
  model semantics.

## Constraints

- Do not change the public Python `Planner` or `Transfers` API signatures.
  Internal routing changes only.
- Do not change `ScenarioSpec`, `PerturbationSpec`, or `Context`.
- Do not introduce new native service types for planning or transfers; this
  session routes existing Python-level modules through the existing native
  `ScenarioSpec`.
- Keep the scope focused on demonstrating reuse, not on refactoring the
  entire planner or transfers architecture.

## Acceptance criteria

- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `pytest python/tests/` passes.
- At least one non-propagation service (planner or transfers) accepts or
  consumes `ScenarioSpec` / Python `Scenario` as its world model input
  rather than reconstructing scenario fragments independently.
- An integration test exists that uses the same `Scenario` for both
  propagation and planning.

## Out of scope

- Native-level planning or transfers services (future architecture work).
- Coverage or access analysis integration.
- `ScenarioSpec` serialization or persistence.
- New architecture specs for planning or transfers.
