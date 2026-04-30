# Session 05 - Maneuver Command-Centric Runtime And Report Closure

## Goal

Close the remaining maneuver delta to green by making `ManeuverPlan` and native
maneuver reports the only supported execution/report contracts end to end.

This session implements
[definitions.md Definition 10](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/definitions.md)
and addresses
[migration.md G4](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/migration.md)
plus the maneuver-specific findings from the component audit.

## Preconditions

- [01-dynamics-family-unification-and-alternate-seam-deletion.md](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/01-dynamics-family-unification-and-alternate-seam-deletion.md)
  is complete.
- [03-propagation-single-pipeline-and-response-closure.md](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/03-propagation-single-pipeline-and-response-closure.md)
  is complete.
- [04-planning-objectives-resolved-runtime-and-command-fidelity-closure.md](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/04-planning-objectives-resolved-runtime-and-command-fidelity-closure.md)
  is complete.

## Current-Branch State

- Python now has frame-origin parity and can surface finite commands in reports.
- Propagation-side maneuver execution and reporting still retain burn-era public
  seams after the planning boundary.
- Burn-era compatibility fields still survive beside canonical plan/report
  ownership.

## Scope

### 1. Make native command-centric plans and reports authoritative end to end

- Keep `ManeuverPlan`, `PlanningResult`, and `ManeuverExecutionReport` as the
  only canonical maneuver execution/report surfaces.
- Remove impulsive-only report shaping, burn-centric counts/aggregates, and any
  command-lossy serialization path from native, PyO3, and Python layers.
- Preserve diagnostics, element targets, capture-body context, and finite-
  command details without rebuilding them from burn summaries.

### 2. Delete burn-era public seams

- Remove `resolved_maneuver_epochs` as a supported public result contract.
- Remove public `burn_count`, impulsive-only `total_delta_v`,
  `ObjectiveBurnResult`, and similar burn-era naming or compatibility fields
  from canonical maneuver/report surfaces.
- Keep any surviving burn summary explicitly secondary and derived from the
  canonical native report, not the other way around.

### 3. Delete partial alternate maneuver execution paths

- Remove any helper-only maneuver execution path that supports only a subset of
  triggers, frame origins, or command kinds.
- For any public propagation family that remains unsupported for maneuvers,
  reject that combination at the canonical request boundary instead of
  preserving a narrowed alternate runtime.
- Do not leave one code path for canonical prepared maneuver execution and
  another for compatibility behavior.

### 4. Add regression coverage

- Add native-core, native-python, and Python tests for command-centric
  planning/report fidelity, finite-command replay, report provenance, and
  explicit rejection of unsupported family+plan combinations.
- Prove no supported public maneuver path depends on burn-only compatibility
  fields.

## Constraints

- Do not invent a second canonical maneuver result model.
- Do not preserve deprecation-only maneuver/report wrappers as accepted public
  architecture.

## Acceptance Criteria

- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `pytest python/tests/api/test_planner.py python/tests/api/test_propagator.py python/tests/api/test_simulation.py -q`
  passes.
- `git grep -n "resolved_maneuver_epochs\\|burn_count\\|total_delta_v\\|ObjectiveBurnResult" -- native/python/src/types python/leibniz/api native/core/src/objectives native/core/src/maneuvers`
  returns no matches on canonical public maneuver/report surfaces.
- End-to-end tests prove supported public maneuver execution uses one canonical
  prepared-propagation path, and unsupported family+plan combinations fail at
  request validation with no helper fallback.

## Out Of Scope

- New maneuver objective types unrelated to canonical plan/report closure.
- Visualization-only maneuver summaries that consume canonical native reports
  without redefining them.
