# 04-10 Architecture Migration Findings

This document consolidates the 2026-04-10 architecture audit set into one
current-branch delta document for the 04-10 session pack.

It is not a replacement for the component specs. It is the deduplicated
gap inventory after verifying the audit claims against the current branch.

For 04-10, this gap inventory is deletion-oriented. Legacy, compatibility, and
parallel execution or result paths should be migrated off and removed
aggressively, not preserved as long-lived supported seams.

## Scope

- Static source inspection only.
- No numerical propagation scenarios or performance runs were executed for this
  synthesis.
- The source of truth for this file is the current branch code plus the
  architecture docs in
  [components](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/components)
  and
  [rules.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/rules.md).
- Audit wording was treated as input, not authority. Where audit prose and code
  disagreed, code/spec evidence won.

## Executive Summary

- The branch is materially closer to target than the combined audits suggest.
  `Context::resolve_environment(...)`, `ResolvedEnvironment`, typed propagation
  requests, `PreparedPlanningContext`, `ManeuverExecutionReport`, and native
  typed trajectory point queries are all already landed.
- Two audit claims did not survive code verification:
  planning no longer freezes body ephemerides at one epoch, and propagation
  already preserves stable maneuver outcome identity on the canonical response.
- The remaining drift is narrower and more concrete:
  context-backed preparation is still not the only service boundary, planning
  still owns a side environment projection, maneuvered runs still branch into a
  second execution engine, declarative scenario/request inputs still carry
  runtime-provider data, typed state semantics remain partially inferred, and
  public compatibility APIs still expose parallel raw or flattened result
  shapes.
- 04-10 should treat those compatibility surfaces as removal targets. The goal
  is not to keep a stable dual-path API; it is to move callers to the canonical
  path and delete the alternates.

## Confirmed Alignment

The following areas are already aligned enough that they should not be restated
as open 04-10 migration gaps:

- Native core resolves scenario runtime state through
  [context.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/context.rs#L28)
  and
  [propagation/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/propagation/service.rs#L1205).
- Planning already has a real prepared boundary in
  [objectives/types.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/objectives/types.rs#L280),
  and the current tests confirm multi-epoch body tables for rendezvous, flyby,
  and SOI windows in
  [objectives/request.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/objectives/request.rs#L524),
  [objectives/request.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/objectives/request.rs#L565),
  and
  [objectives/request.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/objectives/request.rs#L602).
- Propagation already has a canonical maneuver report with stable
  `command_index` ownership in
  [propagation/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/propagation/service.rs#L58),
  [propagation/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/propagation/service.rs#L70),
  and
  [propagation/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/propagation/service.rs#L251).
- Native trajectory queries already materialize typed state through
  [trajectory/mod.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/trajectory/mod.rs#L200)
  and carry `TranslationalMass7` semantics through
  [trajectory/mod.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/trajectory/mod.rs#L812).
- Native batch propagation already preserves per-item success/failure envelopes
  in
  [propagation.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/python/src/bindings/propagation.rs#L103)
  and
  [result.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/python/src/types/result.rs#L616),
  even though the high-level Python facade still collapses them.

## Consolidated Findings

### G1. Context-backed preparation is still not the only service boundary

**Severity:** High

Scenario-backed propagation and planning still have alternate preparation seams
that sit outside the intended `request + Context -> prepare(...)` boundary.

**Key evidence**

- [propagation/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/propagation/service.rs#L354)
  keeps public `prepare(request)` beside
  [propagation/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/propagation/service.rs#L359),
  and
  [propagation/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/propagation/service.rs#L1247)
  only rejects missing context after entering scenario-backed preparation.
- [propagation/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/propagation/service.rs#L1581)
  prepares custom-model maneuver plans with `None`, while
  [event_conditions.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/maneuvers/event_conditions.rs#L448)
  and
  [event_conditions.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/maneuvers/event_conditions.rs#L486)
  fall back to fixed-origin/default-`mu` behavior when no prepared environment
  is available.
- [objectives.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/python/src/bindings/objectives.rs#L35)
  and
  [planning_request.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/python/src/types/planning_request.rs#L82)
  build the core `PlanningRequest` before `py.detach`, so
  `PlanningService::prepare(...)` and `ctx.resolve_environment(...)` can run in
  the binding path.

**Impact**

- Scenario-backed work still has more than one service shape.
- Context-free custom-model maneuver preparation can silently lose
  environment-backed frame/body/`mu` semantics.
- Objective bindings still own part of preparation timing instead of staying
  transport-only.
- These alternate service seams are removal targets, not candidates for
  permanent coexistence.

### G2. Planning still owns a side environment projection outside the canonical propagation environment

**Severity:** High

Planning now has a real prepared boundary, but it still prepares and owns its
own runtime world instead of consuming a shared environment projection from the
same canonical environment path as propagation.

**Key evidence**

- [objectives/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/objectives/service.rs#L66)
  computes `planning_reference_mu(...)`,
  [objectives/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/objectives/service.rs#L76)
  separately resolves `ResolvedEnvironment`, and
  [objectives/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/objectives/service.rs#L121)
  stores `body_ephemerides` on `PreparedPlanningContext`.
- [transfers/scenario.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/transfers/scenario.rs#L14)
  still builds planning ephemeris tables directly from `Context`.
- [objectives/types.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/objectives/types.rs#L280)
  makes `PreparedPlanningContext` the planning-side prepared object, but the
  data it carries is still sourced from multiple helpers.

**Impact**

- Propagation and planning still prepare overlapping runtime facts through
  different helper seams.
- The remaining problem is ownership duplication, not static sampling. The
  older "single-epoch freeze" audit claim is now stale against the current
  branch.
- Further planning work can still drift into ad hoc `Context` lookups unless
  the shared environment projection is tightened.
- The planning-side helper seams should be consolidated or deleted, not carried
  forward as parallel supported preparation paths.

### G3. Maneuvered propagation still branches into a second execution engine, and plan invariants are not fully owned by `prepare()`

**Severity:** High

The code now has better maneuver reporting, but maneuvered runs still diverge
from the canonical continuous prepared pipeline and still leave ordering and
structural checks partly outside validated plan construction.

**Key evidence**

- [propagation/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/propagation/service.rs#L442)
  branches `run(prepared)` into `run_continuous(...)` or
  `execute_prepared_plan(...)` depending on maneuver presence.
- [propagation/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/propagation/service.rs#L569)
  partitions commands into epoch and event buckets,
  [propagation/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/propagation/service.rs#L600)
  sorts the epoch bucket, and
  [propagation/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/propagation/service.rs#L617)
  appends event commands afterward.
- [propagation/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/propagation/service.rs#L527)
  and
  [propagation/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/propagation/service.rs#L652)
  still emit validation errors from the run path after `PreparedPropagation`
  exists.
- [maneuvers/types.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/maneuvers/types.rs#L324)
  exposes unchecked `from_burns(...)`, and planner code still uses it in
  [objectives/planner.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/objectives/planner.rs#L436)
  and
  [objectives/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/objectives/service.rs#L729).
- [propagation/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/propagation/service.rs#L405)
  and
  [propagation/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/propagation/service.rs#L417)
  keep maneuver-only helper entrypoints beside the canonical response path.

**Impact**

- Maneuver execution semantics still depend on which internal entrypoint a
  caller uses.
- Mixed-trigger command order is still executor policy, not solely plan-owned
  semantics.
- Structural maneuver errors are not fully shifted to the prepare boundary.
- Maneuver-only helper entrypoints are legacy seams and should be deleted once
  callers are routed through canonical propagation.

### G4. Declarative scenario and request boundaries still admit runtime-provider state

**Severity:** High

The high-level architecture wants `ScenarioSpec` and the canonical propagation
request to stay declarative, but current code still carries resolved constants,
data-source choices, and runtime execution helpers inside those layers.

**Key evidence**

- [scenario.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/scenario.rs#L364)
  through
  [scenario.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/scenario.rs#L489)
  define perturbation declarations with body constants, rotation overrides, and
  SRP override data.
- [resolution.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/dynamics/providers/resolution.rs#L507)
  through
  [resolution.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/dynamics/providers/resolution.rs#L647)
  preferentially consume override values and `coeff_path`, including
  `LEIBNIZ_DATA`-driven coefficient resolution.
- [propagation/request.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/propagation/request.rs#L84)
  still mixes the declarative request shape with internal `model`,
  `raw_state`, and `custom_execution` fields, and
  [propagation/request.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/propagation/request.rs#L124)
  reconstructs execution inputs from them.
- [scenario.py](C:/Users/Gad/Documents/Code/Personal/leibniz/python/leibniz/api/scenario.py#L54)
  keeps `_perturbation_records` as raw dict state, and
  [scenario.py](C:/Users/Gad/Documents/Code/Personal/leibniz/python/leibniz/api/scenario.py#L182)
  still resolves two-body `mu` in Python before native conversion.

**Impact**

- Scenario inputs still select data sources and embed resolved constants that
  should belong to `Context` or private runtime preparation.
- The canonical request boundary is looser than the architecture docs describe.
- Python remains partly semantic for scenario construction instead of purely
  typed transport.
- These runtime-bearing declarative shapes should be tightened by removing the
  legacy fields, not by documenting them as an accepted compatibility layer.

### G5. Typed state and maneuver-aware dynamics contracts remain transitional

**Severity:** Medium-High

The typed dynamics model is real, but several important seams still infer or
rewrite state semantics instead of making them explicit first-class contracts.

**Key evidence**

- [dynamics/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/dynamics/service.rs#L170)
  relabels `Arbitrary` models into fixed layouts, and
  [propagation/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/propagation/service.rs#L1607)
  still infers `StateLayout` from vector length.
- [hamiltonian.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/dynamics/hamiltonian.rs#L159)
  declares the built-in Hamiltonian model as `arbitrary()`.
- [dynamics/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/dynamics/service.rs#L24)
  and
  [composition.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/dynamics/perturbations/composition.rs#L139)
  keep finite-thrust mass handling wrapper-based and translational-slot aware.
- [variational.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/dynamics/variational.rs#L40)
  still exposes a separate `VariationalDynamics` trait.
- [spacecraft.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/spacecraft.rs#L365)
  carries attitude and angular-rate on core `SpacecraftState`, while
  [spacecraft.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/python/src/types/spacecraft.rs#L267)
  and
  [spacecraft.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/python/src/types/spacecraft.rs#L415)
  still flatten Python state into position, velocity, optional mass, and
  `additional_state`.
- [propagation_request.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/python/src/types/propagation_request.rs#L89)
  and
  [propagation/request.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/propagation/request.rs#L331)
  validate frame string and dimensions, but do not enforce dynamics-specific
  state semantics end to end.

**Impact**

- Layout semantics can still be inferred or rewritten instead of explicitly
  declared.
- Maneuver-aware mass depletion remains a special wrapper path rather than a
  uniformly typed family.
- Core and binding state models are still not aligned for richer extended
  state.
- Transitional relabeling and wrapper conventions should be removed once the
  explicit typed-state path is in place.

### G6. The canonical history/result model is native, but public compatibility APIs still preserve parallel raw and flattened shapes

**Severity:** Medium

Native trajectory and propagation responses are largely in the right shape, but
public compatibility surfaces still expose legacy result schemas beside the
canonical model.

**Key evidence**

- [trajectory/mod.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/trajectory/mod.rs#L200)
  provides typed `state_at(t)`, but
  [trajectory/mod.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/trajectory/mod.rs#L219)
  keeps `interpolate_at(t)` as `Vec<f64>`.
- [result.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/python/src/types/result.rs#L163)
  still duplicates `times`, `states`, `derivatives`, step counts, and
  `resolved_maneuver_epochs` outside `.trajectory`.
- [results.py](C:/Users/Gad/Documents/Code/Personal/leibniz/python/leibniz/api/results.py#L232)
  rebuilds sliced trajectories from flattened arrays instead of delegating to a
  native trajectory window operation.
- [propagator.py](C:/Users/Gad/Documents/Code/Personal/leibniz/python/leibniz/api/propagator.py#L219)
  returns `list[PropagationResult]` and raises on the first failed batch item
  even though the native/binding layer already exposes a batch envelope in
  [result.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/python/src/types/result.rs#L616).

**Impact**

- The public API still encourages callers to treat flattened arrays as peers of
  `Trajectory`.
- Some Python helpers remain lossy relative to native trajectory semantics.
- Batch partial-success behavior is preserved internally but obscured at the
  top-level Python facade.
- These compatibility APIs should be retired and deleted after caller
  migration, not preserved as a second supported result model.

### G7. Layering and naming drift remains in transport-adjacent code

**Severity:** Low-Medium

Most of the stack is now transport-neutral, but a few naming and boundary
signals still blur ownership and contradict
[rules.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/rules.md).

**Key evidence**

- [planner.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/objectives/planner.rs#L261)
  still returns a core validation error that says MGA planning requires the
  "Python service layer for ephemeris".
- [propagation_request.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/python/src/types/propagation_request.rs#L18)
  and
  [planning_request.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/python/src/types/planning_request.rs#L16)
  remain public wrapper request types that perform their own validation and
  conversion above the canonical core request constructors.
- [dynamics/service.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/dynamics/service.rs#L17)
  still uses the `DynamicsBuilder` name even though the type is a stateless
  orchestration surface.

**Impact**

- The remaining wrapper vocabulary still suggests parallel service boundaries.
- The rules-level cleanup is smaller than the runtime cleanup, but it still
  matters for future session authors and doc accuracy.

## 04-10 Migration Priorities

1. Make context-backed preparation the only scenario-backed service boundary.
   Delete public context-free scenario helpers, move objective preparation
   fully behind detached native execution, and reject context-free maneuver
   semantics that need runtime environment data.
2. Collapse planning onto one environment-preparation story.
   Keep `PreparedPlanningContext`, but make it a projection from the same
   canonical runtime environment path instead of a side-car world assembled from
   separate helpers. Delete or inline the overlapping helper seams once that
   path lands.
3. Eliminate the second maneuver runtime.
   Fold maneuver execution semantics into the canonical prepared propagation
   pipeline, move structural checks to `prepare()`, and make plan-owned order
   explicit instead of executor-bucket ordering. Remove maneuver-only helper
   entrypoints once callers are migrated.
4. Tighten declarative boundaries.
   Remove runtime/provider/source-selection data from architecture-facing
   scenario/request shapes and stop adding new Python-side semantic shaping.
5. Finish the typed state-family boundary.
   Remove arbitrary-to-fixed relabeling, make maneuver-aware mass/variational
   extensions explicit typed families, and align binding/Python state shapes
   with core `SpacecraftState`.
6. Delete compatibility APIs instead of normalizing them.
   Migrate callers to `Trajectory`, `PropagationResponse`, and batch-envelope
   semantics, then remove flattened/raw helper surfaces rather than preserving
   explicit long-lived shims.
7. Clean up the remaining rules drift after the runtime boundaries are fixed.
   That work is real, but it should follow the larger boundary fixes rather than
   lead them.

## Relation to 04-09 Notes

Relative to the 04-09 session reference docs in
[definitions.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-09/definitions.md)
and
[migration.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-09/migration.md),
the delta is narrower than it first appeared:

- Planning already has `PreparedPlanningContext` and time-varying body tables,
  so 04-10 should focus on ownership consolidation, not on inventing a planning
  prepared boundary from scratch.
- `ManeuverExecutionReport` is already landed on `PropagationResponse`, so the
  remaining report work is to retire parallel helper/result surfaces, not to
  invent a brand-new reporting object.
- The real open work is concentrated in service-boundary cleanup, maneuver-run
  unification, declarative input tightening, and typed state-family completion.

## Net

The 04-10 branch delta is smaller and more precise than the raw audit stack
implies.

The main remaining work is:

- make context-backed preparation canonical everywhere
- stop planning from owning a side environment world
- collapse maneuvered propagation onto one prepared runtime
- remove runtime/provider data from declarative shapes
- finish the typed state-family boundary
- delete legacy public compatibility surfaces so they stop existing as parallel
  supported paths
