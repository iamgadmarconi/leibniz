# Session 04 - Planning Objectives Resolved Runtime And Command Fidelity Closure

## Goal

Close planning/objectives to green by making `PlanningService` and objective
workflows execute on resolved runtime world data and canonical propagation
semantics only, with command-centric native planning results and a thin Python
planner facade.

This session implements
[definitions.md Definition 9](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/definitions.md),
[definitions.md Definition 12](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/definitions.md),
and addresses
[migration.md G2](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/migration.md),
[migration.md G4](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/migration.md),
and [migration.md G6](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/migration.md)
for the planning/objectives surface.

## Preconditions

- [01-environment-unified-runtime-world-and-no-unresolved-seams.md](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/01-environment-unified-runtime-world-and-no-unresolved-seams.md)
  is complete.
- [03-propagation-single-pipeline-and-response-closure.md](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/03-propagation-single-pipeline-and-response-closure.md)
  is complete.

## Current-Branch State

- Planning still derives some runtime facts outside `ResolvedEnvironment`.
- Objective workflows still preserve model downgrades or helper behavior that
  diverges from canonical propagation semantics.
- Planning preparation still re-enters propagation to reconstruct runtime
  state.
- Python `Planner` still owns request/result behavior beyond a thin facade.

## Scope

### 1. Make planning fully resolved-environment-backed

- Remove direct planning-side body/constant lookup outside
  `ResolvedEnvironment`.
- Make planning seed data, central-body constants, and all symbolic world facts
  flow through the canonical resolved-runtime boundary.
- Delete parallel planning world projections or reduced-world accessors that
  survive beside `ResolvedEnvironment`.

### 2. Remove objective-side model degradation and helper divergence

- Delete CR3BP, N-body, or other supported-family downgrades to narrower model
  behavior in objective execution.
- Keep planning/objective propagation semantics aligned with the canonical
  propagation pipeline, not a planner-local approximation.
- Remove helper or replay behavior that exists only because planning does not
  trust the canonical prepared runtime.

### 3. Delete propagation replay as planning preparation

- Remove full propagation replay loops from `PlanningService::prepare(...)`
  where they are used to reconstruct canonical runtime state.
- Keep prior-plan reuse and objective preparation on native-owned planning
  structures, not propagation-driven re-simulation during prepare.

### 4. Make planning results command-centric and facade-neutral

- Keep `PlanningResult` and native planning reports as the canonical planning
  output surfaces.
- Remove Python `Planner` request/result policy that changes native meaning or
  reconstructs command/burn/report semantics.
- Preserve diagnostics, targets, and provenance from native planning results
  without lossy reconstruction.

### 5. Add regression coverage

- Add native-core, native-python, and Python tests proving planning uses
  `ResolvedEnvironment` and canonical propagation semantics only.
- Add tests proving supported family planning no longer degrades to narrower
  fallback models.
- Add tests proving Python `Planner` is a thin facade over native planning
  requests and results.

## Constraints

- Do not redesign transfer or CR3BP service boundaries in this session.
- Do not preserve objective-specific helper fallbacks or replay loops as
  “temporary” architecture.
- Do not invent a second canonical planning result model.

## Acceptance Criteria

- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `pytest python/tests/api/test_planner.py -q` passes.
- `git grep -n "planning_seed_mu\\|prepare_custom_model" -- native/core/src/objectives`
  returns no matches.
- Native-core tests prove supported objective planning does not degrade CR3BP,
  N-body, or other first-class families to narrower fallback execution.
- Native-python/Python tests prove `Planner` no longer reconstructs canonical
  planning semantics outside native results.

## Out Of Scope

- Propagation-side maneuver execution reporting after planning returns a plan.
- New objective types unrelated to closure of the current planning boundary.
