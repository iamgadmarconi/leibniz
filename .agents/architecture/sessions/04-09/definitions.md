# 04-10 Missing Architecture Definitions

This document freezes the definitions that are still too underspecified in the
current architecture set to safely hand off 04-10 implementation work.

The goal is not to restate the full architecture. The goal is to define the
remaining contracts, names, ownership boundaries, allowed or disallowed shapes,
and session-authoring constraints that are still loose after the 04-10 audit
deduplication.

04-10 is also explicitly deletion-biased. If a legacy, compatibility, or
parallel path conflicts with the frozen contracts below, the migration target
is to deprecate and delete that path aggressively rather than preserve it as a
long-lived shim.

## Scope

- This file is derived from the current branch code, the component specs in
[context.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/components/context.md),
[environment.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/components/environment.md),
[maneuver.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/components/maneuver.md),
[propagation.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/components/propagation.md),
[scenario.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/components/scenario.md),
[spacecraft.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/components/spacecraft.md),
[trajectory.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/components/trajectory.md),
and
[rules.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/rules.md).
- The motivating local gap set is the deduplicated inventory in
[migration.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/migration.md).
- This file defines only the missing contracts that still need freezing.
- This file does not define session sequencing, task breakdown, or file-level
implementation steps.

## Research Baseline

The definitions below are grounded by official documentation for Orekit, GMAT,
Nyx/ANISE, and Basilisk. External libraries inform ownership boundaries and
allowed shapes; they do not replace Leibniz local specs or verified code.

### Research Baseline by Library

- Orekit:
strong precedent for `DataContext`-style runtime ownership, materialized
event detectors, impulsive maneuvers as event-triggered resets, finite
maneuvers as continuous force models, and bounded ephemeris/history objects.
Relevant sources:
[propagation architecture](https://www.orekit.org/site-orekit-13.1.1/architecture/propagation.html),
[maneuvers architecture](https://www.orekit.org/site-orekit-latest/architecture/maneuvers.html),
[data contexts](https://www.orekit.org/static/data/contexts.html),
[SpacecraftState](https://www.orekit.org/static/apidocs/org/orekit/propagation/SpacecraftState.html),
[EventDetectorsProvider](https://www.orekit.org/site-orekit-13.1/apidocs/org/orekit/propagation/events/EventDetectorsProvider.html).
- GMAT:
strong precedent for a declarative resource graph plus a distinct initialized
execution sandbox, symbolic references resolved late, and strict separation
between impulsive commands and interval finite-burn activation. Weak
precedent for request-scoped environment ownership because GMAT is startup and
global-environment oriented. Relevant sources:
[Architectural Specification](https://gmat.atlassian.net/wiki/spaces/GW/pages/380273335/Architectural+Specification),
[Script Language](https://documentation.help/GMAT/ScriptLanguage.html),
[Propagate](https://documentation.help/gmat/Propagate.html),
[BeginFiniteBurn](https://documentation.help/GMAT/BeginFiniteBurn.html),
[FindEvents](https://documentation.help/gmat/FindEvents.html).
- Nyx/ANISE:
strongest precedent for an owned runtime almanac/context, typed state and
analysis layers, a clean spec-vs-runtime split between identifiers and loaded
properties, and explicit query or reporting products separate from execution.
Relevant sources:
[Almanac and context](https://nyxspace.com/anise/explanation/almanac-and-context/),
[Frame Safety](https://nyxspace.com/anise/explanation/frame-safety/),
[Analysis API](https://nyxspace.com/anise/reference/analysis-api/),
[Nyx targeting](https://nyxspace.com/nyxspace/MathSpec/optimization/targeting/),
[PropInstance](https://rustdoc.nyxspace.com/nyx_space/propagators/struct.PropInstance.html).
- Basilisk:
strong precedent for setup-vs-runtime separation (`Reset()` vs `Update()`),
a single runtime owner assembling the coupled vehicle model, state-owning vs
force-only contributors, and recorder or presentation separation. Weak
precedent for a rich event-detector architecture. Relevant sources:
[Process and Task Creation](https://avslab.github.io/basilisk/Learn/bskPrinciples/bskPrinciples-1.html),
[spacecraft](https://avslab.github.io/basilisk/Documentation/simulation/dynamics/spacecraft/spacecraft.html),
[reactionWheelStateEffector](https://avslab.github.io/basilisk/Documentation/simulation/dynamics/reactionWheels/reactionWheelStateEffector.html),
[Recording Messages](https://avslab.github.io/basilisk/Learn/bskPrinciples/bskPrinciples-4.html),
[scenarioOrbitManeuver](https://avslab.github.io/basilisk/examples/scenarioOrbitManeuver.html).

### Consensus Used for 04-10 Definitions

- Runtime world access should be owned by a context/almanac/data backend, not
embedded in declarative mission objects.
- Impulsive maneuvers and finite maneuvers should remain different runtime
architectures.
- Event detectors or triggers are materialized for execution or analysis; they
are not durable architecture-level spec objects with live runtime handles.
- Bounded trajectory history is distinct from execution state and from
reporting or presentation products.
- Typed or augmented state needs an explicit contract; "dimension implies
semantics" is weak precedent across all four libraries.

### Disagreements Resolved for Leibniz

- GMAT's global environment model is not adopted. Leibniz already has
`Context` and `ResolvedEnvironment`, so Nyx/ANISE and Orekit are the better
precedent for runtime ownership.
- Orekit and GMAT are stronger on impulsive-vs-finite maneuver separation than
Nyx public docs. Leibniz follows that split.
- Basilisk is useful for state-owner vs force-contributor boundaries, but not
for rich event ownership. Leibniz should not cargo-cult Basilisk's weaker
event model.

## Local Gap Inventory

The current branch already has the broad target architecture:

- `Context::resolve_environment(...)` and `ResolvedEnvironment` are the native
runtime environment center of gravity.
- `PreparedPlanningContext` already exists as the planning-side prepared
boundary.
- `ManeuverExecutionReport` already exists on `PropagationResponse`.
- `Trajectory.state_at(t)` already materializes typed `SpacecraftState`.

The unresolved areas that still need freezing are narrower:

1. scenario-backed preparation still has alternate context-free or pre-detach
  seams
2. planning still prepares a side environment projection outside the canonical
  propagation environment path
3. maneuver execution still has a second runtime engine and weak validated-plan
  invariants
4. declarative scenario and request shapes still admit runtime-provider state
5. typed state-family semantics are still partially inferred or relabeled
6. public compatibility APIs still preserve raw or flattened history and result
  shapes beside the canonical model

The definitions below freeze only those gaps.

## Legacy Deletion Policy

For 04-10, legacy or compatibility seams are not treated as stable migration
tools. They are treated as debt to remove.

That means:

- when a canonical boundary already exists, parallel helper paths should be
  deleted rather than normalized
- deprecation should lead directly to removal in the same session pack unless a
  mechanically unavoidable caller migration requires a very short-lived private
  bridge
- public compatibility APIs are not acceptable "temporary architecture"
  surfaces for 04-10
- private migration shims are acceptable only when they are one-way adapters on
  the path to deletion and do not create a second supported boundary

## Naming Decisions

These names are canonical for 04-10 session authoring:

- `Context`
- `ResolvedEnvironment`
- `PreparedPropagation`
- `PreparedPlanningContext`
- `PropagationResponse`
- `Trajectory`
- `ManeuverPlan`
- `ManeuverExecutionReport`
- `ManeuverOutcome`
- `SpacecraftState`
- `StateLayout`

These names or shapes are legacy and must be deprecated and deleted. They are
not architecture-level targets:

- public scenario-backed `PropagationService::prepare(request)` without
`Context`
- `ManeuverTrajectory` as a canonical service result
- raw-vector `Trajectory.interpolate_at(t)` as a canonical typed point query
- `_perturbation_records` as a public Python scenario schema
- `PyPropagationRequest` and `PyPlanningRequest` as architecture-defining
request boundaries

## Definition 1: Canonical Preparation Boundaries

### Definition

Scenario-backed execution has exactly two architecture-level prepared
boundaries:

```text
PropagationRequest + Context
  -> PropagationService::prepare_with_context(...)
  -> PreparedPropagation
  -> PropagationService::run(prepared)

planning transport inputs + Context
  -> PlanningService::prepare(...)
  -> PreparedPlanningContext
  -> objective evaluation
```

Bindings may construct typed transport DTOs, but they do not own environment
resolution, prepared-state creation, or runtime materialization timing.

### Required Rule

Public scenario-backed preparation requires `Context` at the service edge.
Any public scenario-backed preparation surface that does not require `Context`
must be deleted. If a narrow context-free custom-model helper remains at all,
it is a private model-local helper only and must not survive as a public or
cross-service migration seam.

### Definition 1A: Private Context-Free Custom-Model Limits

If Leibniz keeps any context-free custom-model propagation helper, it is not a
compatibility path. It is a narrow private helper restricted to model-local
semantics only. For 04-10 authoring, that means:

- allowed:
epoch-triggered impulsive commands whose frame semantics are fully resolvable
without body lookup or environment `mu`
- disallowed:
body-origin frames, central-body frames, named-body event conditions, SOI
conditions, eclipse conditions, and any trigger semantics that need prepared
environment data

Unsupported context-free semantics must fail during preparation. They must not
fall back to fixed origins or default gravitational parameters.

### Disallowed Shapes

- a public scenario-backed `prepare(request)` surface that "sometimes" requires
context only after entering preparation
- binding-layer calls that run `PlanningService::prepare(...)` before detached
native execution
- new request types that carry pre-resolved body or event runtime state above
native preparation

### SOTA Basis

- Nyx/ANISE `Almanac` is the runtime-owned world context.
- Orekit materializes detectors and data-backed runtime objects during
propagator setup, not in declarative spec objects.
- GMAT resolves symbolic resource references when it initializes the execution
sandbox, not in the script declaration phase.
- Basilisk separates build/setup from runtime via `Reset()` and `Update()`.

## Definition 2: Planning Runtime Ownership

### Definition

`PreparedPlanningContext` is the only architecture-level prepared object on the
planning side.

It may internally contain or derive from a projection of
`ResolvedEnvironment`, but that projection is an implementation detail below
`PlanningService::prepare(...)`. Planning does not get its own parallel
environment service contract.

### Required Contents

`PreparedPlanningContext` must own, directly or indirectly:

- the authoritative planning window
- time-varying body access for that window when an objective needs body motion
- central-body or frame metadata needed by planning objectives
- any replayed state or epoch that results from applying `prior_plan`

### Required Rule

Any planning-only helper that still exists today, including
`planning_reference_mu(...)` or `scenario_body_ephemerides(...)`, must either
be consolidated under `PlanningService::prepare(...)` as a clearly private
implementation detail or be deleted. 04-10 sessions must not preserve those
helpers as stable seams, and they may not elevate them into public request or
binding contracts.

### Disallowed Shapes

- public planning requests that carry body ephemeris tables or resolved body
metadata
- objective code that performs ad hoc `Context` lookups above the prepared
planning boundary just to recover environment facts
- planning helpers that treat raw scenario declarations as a second runtime
environment source of truth beside the prepared planning context

### SOTA Basis

- Nyx analysis/reporting APIs consume explicit runtime context and return typed
query products for the requested window.
- Orekit keeps bounded history and detector materialization tied to the prepared
run setup.
- GMAT distinguishes declared resources from initialized execution objects,
including ephemeris or reporting products.

## Definition 3: Maneuver Runtime, Ordering, and Validated Plan Ownership

### Definition

`ManeuverPlan` is the canonical validated control program for maneuver
execution.

`PreparedPropagation` is the only architecture-level prepared maneuver runtime.
Impulsive commands lower into prepared trigger or action wiring. Finite commands
lower into continuous runtime force and mass-flow contributions.

### Required Rule

Declaration order is the canonical precedence order of commands.

Additional static rules:

- commands with explicit fixed epochs must already be monotone within that
declared order
- executors may resolve trigger times at runtime, but they may not repartition
commands into trigger-class buckets and invent a second ordering policy
- `prepare(...)` owns structural validation such as span compatibility,
dimension compatibility, and plan overlap checks

### Validated Construction Rule

Only validated constructors define architecture-level `ManeuverPlan` creation.
Unchecked helpers such as `from_burns(...)` are legacy construction paths. They
must be deprecated and deleted or reduced to private migration glue that
disappears once callers are moved. They must not remain public canonical
construction surfaces.

### Disallowed Shapes

- a public maneuver execution engine beside `PropagationService`
- plan execution that changes behavior based on whether the caller used
`PropagationResponse` or a maneuver-only helper result
- run-time validation errors for maneuver structure after `PreparedPropagation`
exists
- planner-generated plans that bypass validated construction and then become
canonical inputs elsewhere

### SOTA Basis

- Orekit models impulses as event-triggered resets and finite maneuvers as
continuous force models.
- GMAT keeps `Maneuver` and `BeginFiniteBurn` or `EndFiniteBurn` as distinct
execution shapes inside the ordered mission sequence.
- Basilisk fits finite actuation into the runtime effector model rather than
post-hoc state edits.

## Definition 4: Declarative Scenario and Request Shapes Must Not Own Runtime Source Selection

### Definition

`ScenarioSpec` and the canonical architecture-facing propagation request remain
declarative.

Allowed scenario-side content is symbolic identity and model selection, such as:

- body identifiers
- environment-model identifiers
- eclipse model identifiers
- atmosphere model identifiers
- harmonic degree or order selection

Runtime source selection and resolved physical constants belong below
`prepare(...)` in `Context`, `ResolvedEnvironment`, or private provider
configuration.

### Disallowed Shapes

- body constants on architecture-facing perturbation declarations:
`body_mu`, `body_radius`, `omega`, `sun_radius_km`,
`occulting_body_radius_km`, or equivalent renamed forms
- data-source selectors such as `coeff_path` or environment-variable-driven
source resolution on public scenario declarations
- public request fields that turn the canonical request into an executable
runtime bundle
- new Python scenario APIs that store long-lived raw dict perturbation schema as
the canonical public contract

### SOTA Basis

- Nyx/ANISE separates value identifiers from runtime-loaded frame and almanac
properties.
- Orekit keeps data-context ownership outside mission-spec objects.
- GMAT resolves resource names late during sandbox initialization instead of
embedding live object pointers in the script.

## Definition 5: Typed State-Family Contract

### Definition

`StateLayout` is a semantic contract, not a dimension hint.

The architecture-level families currently frozen for 04-10 are:

- `Translational6`
- `TranslationalMass7`
- `Variational42`
- `Arbitrary`

`Arbitrary` is opaque. It may not become a fixed family by relabeling on
dimension alone. Any future fixed family requires an explicit adapter or a new
typed contract.

### Required Rules

- no arbitrary-to-fixed relabeling based only on vector length
- no maneuver-aware mass semantics hidden in raw index conventions such as
"slot 6 is mass"
- no second architecture-level typed-state system beside `StateLayout`
- dynamics-specific frame and time semantics must be validated at the native
request or preparation boundary, not inferred from default Python DTO values
- supported trajectory point queries materialize `SpacecraftState` for the
active fixed layout

### Binding and Python Rule

Binding/Python `SpacecraftState` representations should converge on the richer
core logical state shape. They may not add more truncation than core already
has. Attitude, angular-rate, and additional-state semantics remain part of the
canonical logical state model even if some public surfaces are still catching
up.

### Disallowed Shapes

- a built-in model that declares `Arbitrary` and then becomes
`Translational6` or `Variational42` only because its vector length happens to
match
- maneuver-aware dynamics that depend on wrapper conventions while `StateLayout`
remains decorative
- public APIs that keep raw-vector point queries on canonical names when a
typed `SpacecraftState` query exists

### SOTA Basis

- Nyx uses typed `Spacecraft` or `State` models plus an owned runtime context.
- Basilisk distinguishes state-owning effectors from force-only contributors.
- Orekit keeps `SpacecraftState` as the instantaneous full state and uses
separate extension providers for additional data.

## Definition 6: Canonical History, Result, and Reporting Ownership

### Definition

`Trajectory` owns bounded state history and trajectory-local metadata.

`PropagationResponse` owns execution outcomes:

- event outcome
- maneuver execution report
- acceleration diagnostics
- cache or execution metadata

`ManeuverExecutionReport` with stable `command_index` ownership is the
canonical maneuver reporting model.

### Required Rule

Any compatibility surface that still exposes flattened arrays, raw-vector point
queries, `resolved_maneuver_epochs`, or maneuver-only helper results is legacy
debt. 04-10 sessions should migrate callers to `Trajectory`,
`PropagationResponse`, and `ManeuverExecutionReport`, then deprecate and delete
those legacy surfaces instead of preserving them as parallel supported APIs.

### Batch Rule

Batch propagation semantics are envelope-shaped. Per-item failures are first-
class results at the canonical boundary even if convenience Python APIs choose
to raise.

### Disallowed Shapes

- a Python-only result or report schema that becomes richer or more canonical
than native `PropagationResponse`
- sliced or resampled trajectory helpers that reconstruct new trajectories from
flattened arrays and silently drop native metadata semantics
- maneuver reporting that depends on helper-only result types instead of the
canonical response report

### SOTA Basis

- Orekit separates bounded ephemeris/history from step handlers and output
writers.
- GMAT separates execution state from ephemeris files and report resources.
- Nyx separates analysis results from state evolution.
- Basilisk separates message recorders from visualization and plotting.

## Explicit Non-Goals

These definitions do not authorize:

- a new public environment carrier beside `ResolvedEnvironment`
- a second public prepared runtime beside `PreparedPropagation`
- a second planning environment contract beside `PreparedPlanningContext`
- a new raw-vector history API treated as first-class
- a GMAT-style global environment singleton replacing `Context`
- a Basilisk-style imperative scripting layer as Leibniz's canonical mission
authoring model

## Session Authoring Implications

04-10 session files should treat these definitions as frozen.

That means:

- session files may choose file order and task order
- session files may use extremely short-lived private adapters only when needed
  to complete a deletion-oriented migration step
- session files should remove compatibility APIs and alternate runtime seams as
  soon as their canonical replacement lands

But session files may not redefine:

- where context-backed preparation happens
- who owns planning runtime environment access
- who owns maneuver ordering and structural validation
- what counts as declarative scenario/request input
- how typed state families are represented
- where execution history stops and reporting begins

## Net

The 04-10 architecture does not need another broad redesign round.

It needs session work written against a smaller frozen contract set:

- `Context` and `ResolvedEnvironment` own runtime world access
- `PreparedPropagation` and `PreparedPlanningContext` are the only prepared
boundaries that matter architecturally
- `ManeuverPlan` is validated, ordered control input, not a loose bag of burns
- declarative scenario/request shapes stop before runtime source selection
- `StateLayout`, `SpacecraftState`, `Trajectory`, and `PropagationResponse`
  remain the canonical typed history and reporting model
- legacy compatibility paths are migration targets for deletion, not permanent
  architectural escape hatches
