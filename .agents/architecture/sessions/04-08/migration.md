# 04-10 Architecture Migration Findings

This file consolidates the 2026-04-10 architecture audit notes into one
current-branch delta document.

It is not a replacement for the architecture specs. It is the deduplicated
gap inventory after the 04-08 and 04-09 rollout work.

## Scope

- Static source inspection only.
- No numerical propagation scenarios or integration tests were run.
- One audit ran `cargo check -p native-core --lib` successfully.
- Findings below are deduplicated from the audit notes collected for this
session.

## Executive Summary

- Scenario and environment ownership are materially closer to target.
`Context::resolve_environment(...)`, `ResolvedEnvironment`, native
`ScenarioSpec`, and the typed propagation request path are already in place.
- The remaining architecture debt is concentrated in maneuver planning,
maneuver execution, and propagation result ownership.
- Several architecture docs now lag the code. The main risk is following stale
"current architecture" sections instead of the actual landed path.

## Confirmed Alignment

The audit notes consistently found the following areas already converged or
substantially improved:

- Scenario-backed propagation resolves environment through `Context` and uses
`ResolvedEnvironment`.
- The old provider-bundle vocabulary no longer appears to drive runtime
propagation.
- Typed propagation requests carry `ManeuverPlan` instead of raw burn lists.
- Native `ScenarioSpec`, `Spacecraft`, `SpacecraftState`, `Trajectory`, and
typed request/binding DTOs are largely landed.
- Batch propagation already shares one resolved environment per scenario group.
- Python/PyO3 is materially thinner than older spec text implies, even though a
few wrapper/result seams still lag the native model.

## Consolidated Findings

### G1. Maneuver execution is not fully lowered during `prepare()`

**Severity:** High

Maneuvered runs still split into a parallel runtime/sequencer path. Impulsive
commands are not fully lowered into the prepared event pipeline, and some
entrypoints still bypass `PropagationService`.

**Key evidence**

- `native/core/src/propagation/service.rs:168`
- `native/core/src/propagation/service.rs:218`
- `native/core/src/propagation/service.rs:579`
- `native/core/src/maneuvers/sequence.rs:61`
- `native/core/src/maneuvers/sequence.rs:160`
- `native/core/src/maneuvers/service.rs:44`
- `native/core/src/objectives/planner.rs:489`
- `native/core/src/objectives/problems/element.rs:411`

**Impact**

- Maneuver execution semantics still depend on which caller path is used.
- Pure impulsive plans still bypass `PreparedManeuverPlan`.
- Planner/objective code can diverge from canonical propagation behavior.

### G2. Runtime environment ownership is still split between `ResolvedEnvironment` and `EventContext`

**Severity:** High

Maneuver event evaluation still depends on `EventContext` instead of the
prepared environment as the sole runtime source of truth. This is most visible
for named-body, SOI, eclipse, and true-anomaly triggers.

**Key evidence**

- `native/core/src/propagation/request.rs:94`
- `native/core/src/propagation/request.rs:242`
- `native/core/src/propagation/request.rs:314`
- `native/core/src/propagation/service.rs:653`
- `native/core/src/maneuvers/event_conditions.rs:375`
- `native/core/src/maneuvers/event_conditions.rs:422`
- `native/core/src/maneuvers/segment.rs:78`
- `native/core/src/dynamics/providers/resolution.rs:171`

**Impact**

- Non-n-body maneuver events can fall back to defaults or fail to resolve named
bodies.
- Scenario-owned body data is duplicated into public request/runtime objects.
- Body/frame/event resolution is still not confined to one core prepare
boundary.

### G3. Planner body ephemerides are frozen at one epoch

**Severity:** High

Objective planning currently samples body ephemerides at a single epoch and
then queries them as though they were time-varying. Body-relative planning
logic therefore risks treating the target body as fixed in place.

**Key evidence**

- `native/core/src/objectives/service.rs:97`
- `native/core/src/objectives/types.rs:285`
- `native/core/src/transfers/scenario.rs:10`
- `native/core/src/transfers/mga/ephemeris.rs:24`
- `native/core/src/objectives/coast.rs:138`

**Impact**

- Rendezvous, flyby, SOI, and eclipse planning can be materially incorrect.
- Planning consumes prepared-like runtime data outside the canonical resolver
boundary.
- This is the clearest remaining correctness bug in the planning path.

### G4. `prior_plan` reuse does not share canonical execution semantics

**Severity:** High

Planning can emit richer maneuver commands than
`PlanningContext::advance_through_plan(...)` can later consume. The reuse path
only supports a narrow inertial/integration-origin impulsive subset and
advances it with a Kepler-only helper instead of the propagation service.

**Key evidence**

- `native/core/src/objectives/planner.rs:124`
- `native/core/src/objectives/planner.rs:206`
- `native/core/src/objectives/request.rs:66`
- `native/core/src/objectives/request.rs:278`
- `native/core/src/objectives/types.rs:311`
- `native/core/src/objectives/types.rs:323`

**Impact**

- Escape/capture/body-origin burns are not reusable as `prior_plan`.
- Finite burns and unresolved event-triggered burns cannot round-trip through
planning.
- `ManeuverPlan` is canonical in shape but not yet canonical in end-to-end
behavior.

### G5. Request/preparation boundary still leaks executable runtime state

**Severity:** Medium

The typed request path is much cleaner than before, but `PropagationRequest`
still carries executable/runtime fields (`y0`, integrator state, event state,
`event_context`) and preparation mutates maneuver metadata after request
construction.

**Key evidence**

- `native/core/src/propagation/request.rs:94`
- `native/core/src/propagation/request.rs:144`
- `native/core/src/propagation/request.rs:314`
- `native/core/src/propagation/service.rs:653`
- `native/python/src/types/burn.rs:287`

**Impact**

- The public request type is looser than the declarative service boundary
described in `propagation.md`.
- Some preparation-time lookup logic still lives above native `prepare()`.

### G6. Typed maneuver-aware state contracts are incomplete

**Severity:** Medium

The typed dynamics contract is only partially realized for mass-augmented and
maneuver-aware states. Finite-thrust mass handling still relies on wrappers and
raw index conventions, and `VariationalDynamics` remains a separate trait.

**Key evidence**

- `native/core/src/dynamics/state.rs:24`
- `native/core/src/dynamics/state.rs:51`
- `native/core/src/state_layout.rs:2`
- `native/core/src/dynamics/service.rs:23`
- `native/core/src/dynamics/perturbations/thrust.rs:39`
- `native/core/src/dynamics/perturbations/composition.rs:116`
- `native/core/src/dynamics/variational.rs:40`
- `native/core/src/dynamics/cr3bp.rs:225`
- `native/core/src/dynamics/cr3bp.rs:242`

**Impact**

- Maneuver-aware dynamics still depend on erased conventions.
- The compile-time contract the specs describe is not yet the universal
authoring boundary.

### G7. Maneuver execution results lose identity and diagnostics

**Severity:** High

Command identity and execution diagnostics are not preserved end-to-end.
Reported maneuver epochs are reconstructed heuristically from `delta_v` and
frame, and the maneuver-to-trajectory bridge drops step counts and other
execution data.

**Key evidence**

- `native/core/src/maneuvers/prepared.rs:30`
- `native/core/src/maneuvers/prepared.rs:66`
- `native/core/src/maneuvers/sequence.rs:211`
- `native/core/src/maneuvers/sequence.rs:443`
- `native/core/src/maneuvers/types.rs:542`
- `native/core/src/maneuvers/types.rs:565`
- `native/core/src/maneuvers/types.rs:598`
- `native/core/src/propagation/service.rs:254`
- `native/core/src/propagation/service.rs:255`
- `native/core/src/propagation/service.rs:275`

**Impact**

- Two identical event-triggered burns can be assigned the wrong epoch.
- Maneuvered runs lose accepted/rejected integration step metadata.
- Execution reports (`total_delta_v`, unresolved burns, finite burn details)
die inside internal maneuver types instead of surviving on the canonical
service response.

### G8. High-level Python maneuver/result facades still lag the native model

**Severity:** Low-Medium

The binding layer is much thinner than older docs imply, but a few seams still
expose only the impulsive subset or maintain parallel presentation models. Some
context-dependent SOI preparation also still lives in PyO3 constructors.

**Key evidence**

- `python/leibniz/api/planner.py:126`
- `python/leibniz/api/planner.py:155`
- `native/python/src/types/maneuver_command.rs:14`
- `native/python/src/types/burn.rs:287`
- `python/leibniz/api/propagator.py:81`
- `python/leibniz/api/simulation.py:24`
- `python/leibniz/api/results.py:146`

**Impact**

- Finite maneuver semantics are not fully surfaced through the Python API.
- Python wrappers still flatten part of the native result model.
- The remaining binding logic is smaller, but still above the ideal thin-facade
target.

## Already Landed / Spec Now Stale

The audit notes repeatedly found doc drift where the code is already ahead of
the spec. The biggest stale areas are:

- [maneuver.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/maneuver.md)
still describes older raw-burn and missing-plan states even though native
`ManeuverPlan`, typed request conversion, and plan/report separation already
exist.
- [propagation.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/propagation.md)
"current architecture" sections lag the typed request path and the removal of
legacy binding entrypoints from the exported propagation module.
- [trajectory.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/trajectory.md)
is stale on typed point-query support and on the presence of
`TranslationalMass7`.
- Older text that treats Python/PyO3 as the primary owner of maneuver semantics
is no longer accurate for most of the stack.

This means the migration work is narrower than some spec sections suggest. The
remaining debt is mostly inside native-core maneuver preparation, execution,
reporting, and planning reuse.

## 04-10 Migration Priorities

1. Unify maneuver lowering and execution under
  `PropagationService::prepare(...)` and `PreparedPropagation`.
   Remove the pure-impulsive fallback and direct sequencer bypasses so all
   callers use the same prepared event pipeline.
2. Collapse `EventContext` into prepared environment ownership.
  Named-body, SOI, eclipse, true-anomaly, and body-frame resolution should
   come from `ResolvedEnvironment` and prepared providers, not a parallel
   runtime context carried on public requests.
3. Add a dedicated planning preparation boundary.
  Planning should not sample body ephemerides once and treat them as
   time-varying, and it should not call `resolve_environment()` as an ad hoc
   metadata source.
4. Make `prior_plan` reuse call the canonical maneuver execution path.
  Planning reuse needs parity with propagation, including body-origin frames,
   finite commands, and event-triggered commands.
5. Preserve command identity and maneuver execution reports end-to-end.
  Carry `command_index` through execution and response building, remove
   heuristic epoch matching, and forward full maneuver diagnostics through
   bindings and Python.
6. Refresh stale architecture docs after the runtime boundaries are fixed.
  The "current architecture" sections should reflect what already landed so
   future work targets the actual remaining gaps.

## Relation to 04-09 Rollout Notes

Most of the open work is a continuation of the 04-09 plan rather than a
brand-new track:

- [02-maneuver-planning-boundary](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-09/02-maneuver-planning-boundary.md)
should expand to cover time-varying planning ephemerides and `prior_plan`
execution parity.
- [02-propagation-output-ownership](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-09/02-propagation-output-ownership.md)
should expand to include stable maneuver execution reports keyed by
`command_index`.
- [04-cross-service-scenario-reuse](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-09/04-cross-service-scenario-reuse.md)
should explicitly cover maneuver-event and body-resolution reuse outside pure
n-body.
- [03-maneuver-finite-burn-model](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-09/03-maneuver-finite-burn-model.md)
and
[04-maneuver-finite-burn-integration](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-09/04-maneuver-finite-burn-integration.md)
remain the right home for canonical prepared maneuver lowering.
- [04-typed-state-contracts](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-09/04-typed-state-contracts.md)
and
[05-variational-typed-unification](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-09/05-variational-typed-unification.md)
remain the right home for the remaining maneuver-aware typed-state gaps.

## Net

The architecture is materially closer to target than the older specs imply.
The biggest remaining work is not broad Python-to-native migration anymore. It
is narrower native-core boundary cleanup:

- prepared maneuver lowering must become canonical
- planning must stop owning frozen body metadata and Kepler-only plan replay
- maneuver execution must preserve identity and diagnostics on the canonical
response path
- stale specs must be updated so future migration work targets the real delta

