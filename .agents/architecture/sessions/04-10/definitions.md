# 04-10 Missing Architecture Definitions

This document freezes the definitions that are still too underspecified in the
current architecture set to safely hand off 04-10 implementation work.

The goal is not to restate the full architecture. The goal is to define the
remaining contracts, names, ownership boundaries, allowed and disallowed
shapes, and session-authoring constraints that are still loose after the
04-10 audit synthesis.

04-10 is explicitly deletion-biased. If a legacy, compatibility, or parallel
path conflicts with the frozen contracts below, the migration target is to
deprecate and delete that path aggressively rather than preserve it as a
long-lived shim.

## Scope

- This file is derived from the current branch code, the component specs in
  [cr3bp.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/components/cr3bp.md),
  [context.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/components/context.md),
  [dynamics.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/components/dynamics.md),
  [environment.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/components/environment.md),
  [hamiltonian.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/components/hamiltonian.md),
  [maneuver.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/components/maneuver.md),
  [propagation.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/components/propagation.md),
  [scenario.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/components/scenario.md),
  [spacecraft.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/components/spacecraft.md),
  [transfers.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/components/transfers.md),
  [trajectory.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/components/trajectory.md),
  and
  [rules.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/rules.md).
- The motivating current-state gaps are the deduplicated findings in
  [migration.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/migration.md).
- This file defines only the missing contracts that still need freezing.
- This file does not define session sequencing, file-by-file implementation
  plans, or API migration choreography.

## Research Baseline

The definitions below are grounded by official documentation for Orekit, GMAT,
Nyx/ANISE, and Basilisk. External libraries inform ownership decisions and
allowed shapes; they do not replace Leibniz local specs or verified code.

### Research Baseline by Library

- Orekit:
  strongest precedent for a runtime-owned environment context (`DataContext`),
  propagator-local detector materialization, impulsive maneuvers as event
  resets, finite maneuvers as force-model composition, bounded ephemeris
  capture, and a state envelope (`SpacecraftState`) that carries mass,
  attitude, and additional data together.
  Sources:
  [Data contexts](https://www.orekit.org/static/data/contexts.html),
  [SpacecraftState API](https://www.orekit.org/site-orekit-latest/apidocs/org/orekit/propagation/SpacecraftState.html),
  [AdditionalDataProvider API](https://www.orekit.org/site-orekit-13.1/apidocs/org/orekit/propagation/AdditionalDataProvider.html),
  [Propagator API](https://www.orekit.org/site-orekit-latest/apidocs/org/orekit/propagation/Propagator.html),
  [Propagation architecture](https://www.orekit.org/site-orekit-11.0.1/architecture/propagation.html),
  [EventDetectorsProvider API](https://www.orekit.org/site-orekit-latest/apidocs/org/orekit/propagation/events/EventDetectorsProvider.html),
  [Forces architecture](https://www.orekit.org/site-orekit-13.0.2/architecture/forces.html),
  [Maneuvers architecture](https://www.orekit.org/site-orekit-latest/architecture/maneuvers.html).
- GMAT:
  strongest precedent for declarative resources vs initialized runtime sandbox,
  late binding of symbolic references, ordered command ownership, explicit
  impulsive-vs-finite command split, and clean execution-vs-presentation
  separation through publisher/subscriber layers.
  Sources:
  [Architectural Specification](https://gmat.atlassian.net/wiki/spaces/GW/pages/380273335/Architectural+Specification),
  [Functional Specifications](https://gmat.atlassian.net/wiki/spaces/GW/pages/380273347/Functional+Specifications),
  [How to Add a New Command](https://gmat.atlassian.net/wiki/spaces/GW/pages/380273296/How%2Bto%2BAdd%2Ba%2BNew%2BCommand),
  [How the Publisher Works](https://gmat.atlassian.net/wiki/spaces/GW/pages/380273187/How+the+Publisher+Works),
  [FRR-38 Calculation Parameters](https://gmat.atlassian.net/wiki/spaces/GW/pages/380273367/FRR-38%2BCalculation%2BParameters).
- Nyx/ANISE:
  strongest precedent for an owned runtime almanac/context, typed state and
  frame semantics, interpolated history as a first-class analysis object,
  event reporting as analysis products rather than durable runtime handles, and
  augmented-state workflows that remain explicit.
  Sources:
  [ANISE: The Almanac and the Context Pattern](https://nyxspace.com/anise/explanation/almanac-and-context/),
  [ANISE: Analysis API](https://nyxspace.com/anise/reference/analysis-api/),
  [ANISE: Orbital Elements](https://nyxspace.com/anise/reference/mathspec/orbital_elements/),
  [ANISE: Interpolation Index](https://nyxspace.com/anise/reference/mathspec/interpolation/),
  [Nyx: Targeting](https://nyxspace.com/nyxspace/MathSpec/optimization/targeting/),
  [Nyx: Orbit Determination Overview](https://nyxspace.com/nyxspace/MathSpec/orbit_determination/overview/).
- Basilisk:
  strongest precedent for setup-vs-runtime phase separation, module-owned state
  augmentation, finite-thrust physics living in effectors rather than post-hoc
  reporting, and recorder/viz separation from execution. Weak precedent for a
  declarative mission-spec layer or a central event engine.
  Sources:
  [Basilisk Module Checkout List](https://lasp.github.io/basilisk/developer/module-checklist.html),
  [thrFiringSchmitt](https://lasp.github.io/basilisk/api/modules/fswAlgorithms/effectorInterfaces/thrFiringSchmitt/thrFiringSchmitt.html),
  [thrusterDynamicEffector](https://lasp.github.io/basilisk/api/modules/simulation/dynamics/Thrusters/thrusterDynamicEffector/thrusterDynamicEffector.html),
  [thrusterStateEffector](https://lasp.github.io/basilisk/api/modules/simulation/dynamics/Thrusters/thrusterStateEffector/thrusterStateEffector.html),
  [hillPoint](https://lasp.github.io/basilisk/api/modules/fswAlgorithms/attGuidance/hillPoint/hillPoint.html),
  [orbElemConvert](https://lasp.github.io/basilisk/api/modules/simulation/dynamics/DynOutput/orbElemConvert/orbElemConvert.html),
  [vizInterface](https://lasp.github.io/basilisk/api/modules/simulation/vizard/vizInterface/vizInterface.html),
  [Recording Messages](https://lasp.github.io/basilisk/Learn/bsk-principles/bskPrinciples-4.html).

### Consensus Used for 04-10 Definitions

- Runtime world access should be owned by a context/almanac/data backend, not
  embedded in declarative mission objects or transport adapters.
- Impulsive maneuvers and finite maneuvers should remain distinct runtime
  mechanisms.
- Event detectors/triggers are materialized for execution or analysis; they are
  not durable architecture-level objects with live runtime handles.
- Bounded trajectory history is distinct from execution state and from
  reporting/presentation products.
- Typed or augmented state needs an explicit contract; dimension alone is weak
  precedent across all four libraries.

### Disagreements Resolved for Leibniz

- GMAT's global-environment flavor is not adopted. Leibniz already has
  `Context` and `ResolvedEnvironment`, so Nyx/ANISE and Orekit are better
  precedents for runtime ownership.
- Orekit and GMAT are stronger precedents for impulsive-vs-finite maneuver
  separation than Nyx public docs. Leibniz follows that split.
- Basilisk is useful for state-owner vs force-contributor boundaries, but it is
  not a precedent for a declarative mission authoring model or a central event
  subsystem.
- Nyx is useful for context and analysis boundaries, but it is not a precedent
  for a finished finite-burn planning architecture.

## Local Gap Inventory

The current branch already has the broad target architecture:

- `Context::resolve_environment(...)` and `ResolvedEnvironment` are the native
  runtime environment center of gravity.
- `PreparedPlanningContext` already exists as the planning-side prepared
  boundary.
- `PropagationResponse` already carries the canonical trajectory payload and
  maneuver execution report.
- `Trajectory.state_at(t)` already materializes typed `SpacecraftState`.

The unresolved areas that still need freezing are narrower:

1. scenario-backed service entry still has alternate context-free or
   adapter-owned seams
2. planning still prepares a side environment projection outside the canonical
   runtime world
3. maneuver execution, replay, and planning representation still split across a
   second runtime and burn-centric intermediates
4. declarative scenario inputs still admit runtime/provider/source-selection
   policy
5. typed state/time semantics are still incomplete, and Hamiltonian still needs
   implementation conformance to its newly frozen architecture
6. canonical result/history ownership still gets diluted by wrapper-first and
   partial-envelope surfaces
7. CR3BP and transfer workflows now have explicit native service/object
   families, but the current branch still routes too much orchestration and
   history shaping through bindings and compatibility seams

## Legacy Deletion Policy

For 04-10, legacy or compatibility seams are not treated as stable migration
tools. They are treated as debt to remove.

That means:

- when a canonical boundary already exists, parallel helper paths should be
  deleted rather than normalized
- deprecation should lead directly to removal in the same session pack unless a
  mechanically unavoidable caller migration requires a very short-lived private
  bridge
- public compatibility APIs are not acceptable temporary architecture surfaces
  for 04-10
- private migration shims are acceptable only when they are one-way adapters on
  the path to deletion, do not create a second supported boundary, and do not
  survive the 04-10 session pack as an acceptable end state

## Naming Decisions

These names are canonical for 04-10 session authoring:

- `Context`
- `ResolvedEnvironment`
- `PreparedPropagation`
- `PreparedPlanningContext`
- `PropagationResponse`
- `BatchPropagationResponse`
- `Trajectory`
- `ManeuverPlan`
- `ManeuverExecutionReport`
- `TransferService`
- `TransferRequest`
- `PreparedTransfer`
- `TransferResult`
- `Cr3bpSystemId`
- `Cr3bpSystemDescriptor`
- `Cr3bpDynamicSystem`
- `Cr3bpSystemRegistry`
- `PolynomialSystem`
- `SpacecraftState`
- `TimeTag`
- `StateLayout`

These names or shapes are legacy, compatibility, or non-target seams. They are
not architecture-level targets:

- public scenario-backed `PropagationService::prepare(request)` without
  `Context`
- `ManeuverTrajectory` as a supported service result
- binding-side `resolve_two_body_mu(...)`
- binding-side central-body inference or body-state fallback for
  scenario-backed transfer work
- `TrajectoryStateSamples`, `GeneratedTrajectory`, or
  `Cr3bpTrajectoryOverlay` as canonical shared-history carriers
- public helper use of `prepare_custom_model(...)` as a supported CR3BP or
  Hamiltonian execution boundary
- wrapper-first history surfaces such as `TrajectoryResult` becoming the
  primary trajectory contract

## Definition 1: Canonical Service Entry and Preparation Boundaries

### Definition

Any scenario-backed application service enters native execution with typed
declarative inputs plus `Context` at the native service edge.

For 04-10, the canonical prepared boundaries are:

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

Bindings may construct typed transport DTOs and move detached execution, but
they do not own environment resolution, central-body inference, symbolic
constant resolution, or runtime materialization timing.

### Required Rule

Public scenario-backed preparation requires `Context` at the service edge.
Any public scenario-backed preparation surface that does not require `Context`
must be deleted.

04-10 does not preserve any public context-free propagation helper. If
custom-model execution needs helper seams during migration, they may exist only
as private implementation details and must not survive as exported public
architecture. Hamiltonian is a first-class runtime family and must converge on
the same public service boundary discipline rather than remaining in the
`custom/Hamiltonian helper` bucket.

### Allowed Shapes

- private or explicitly model-local helpers for explicit numeric custom-model
  execution where all required semantics are fully contained in the provided
  model input
- detached bindings that finish DTO extraction first, then enter native service
  execution with owned Rust values
- typed Hamiltonian requests entering the shared propagation service boundary

### Disallowed Shapes

- public scenario-backed `prepare(request)` surfaces that defer `Context`
  failure until after entering preparation
- binding-side symbolic `mu` resolution, central-body inference, or
  frame/body-runtime assembly as the canonical path for scenario-backed flows
- binding-side calls to deep helper APIs such as `get_body_state()` or direct
  frame helper orchestration in place of a native service boundary
- public helper use of `prepare_custom_model(...)` to stand in for supported
  CR3BP or Hamiltonian execution architecture

### SOTA Basis

- Orekit `DataContext` owns factories and runtime environment access.
- GMAT resolves symbolic references when the Sandbox initializes, not in the
  declarative script layer.
- Nyx/ANISE materializes runtime context in the `Almanac`, separate from
  declarative setup.
- Basilisk separates setup and execution through explicit lifecycle phases.

## Definition 2: Planning Runtime Ownership

### Definition

`PreparedPlanningContext` is the only architecture-level prepared object on the
planning side.

It may internally contain or derive from a projection of
`ResolvedEnvironment`, but that projection is an implementation detail below
`PlanningService::prepare(...)`. Planning does not get a second public
environment service contract.

### Required Contents

`PreparedPlanningContext` must own, directly or indirectly:

- the authoritative planning window
- any time-varying body access needed by planning objectives for that window
- central-body or frame metadata needed by planning objectives
- replayed state and epoch derived from `prior_plan`

### Required Rule

All planning-side runtime facts are derived below
`PlanningService::prepare(...)`.

Helpers such as `seed_mu_for_planning_window(...)` or
`prepare_planning_body_access(...)` may survive only as private implementation
details on the path to deletion. They must not become public architecture
seams, request fields, or binding responsibilities, and they must not survive
04-10 as accepted long-term planning boundaries.

Prior-plan replay must converge on canonical propagation outputs:
`PropagationResponse`, `Trajectory`, and `ManeuverExecutionReport`.
`ManeuverTrajectory` is not a supported planning boundary.

### Disallowed Shapes

- public planning requests that carry body ephemeris tables, resolved body
  metadata, or replay-only runtime state
- objective code that reopens raw `Context` or `ScenarioSpec` lookups above the
  prepared planning boundary to recover runtime facts
- replay logic that depends on helper-only maneuver result types as a permanent
  supported contract

### SOTA Basis

- Nyx/ANISE analysis APIs consume explicit runtime context and return structured
  query products for the requested window.
- Orekit keeps bounded ephemeris/history and event materialization tied to the
  prepared run setup.
- GMAT distinguishes declared resources from initialized execution objects.

## Definition 3: Maneuver Runtime, Ordering, and Plan-Native Planning

### Definition

`ManeuverPlan` is the canonical validated control program for maneuver
execution.

`PreparedPropagation` is the only architecture-level prepared maneuver runtime.
Impulsive commands lower into prepared event actions/detectors. Finite commands
lower into continuous force and mass-flow contributions inside the main
prepared dynamics path.

Planning may emit burn-centric report views, but native planning and replay
boundaries converge on `ManeuverCommand`/`ManeuverPlan` plus canonical
propagation outputs.

### Required Rules

- declaration order is the canonical precedence order across all command kinds
- `prepare(...)` owns structural validation and cross-command compatibility
- planner/reporting burn lists are projections for reporting only; they are not
  the canonical internal maneuver representation
- helper seams such as `ManeuverTrajectory` and
  `propagate_maneuver_plan*` are deletion-target compatibility layers only

### Allowed Shapes

- report-level burn projections such as `StepResult.burns`
- short-lived private lowering helpers that emit force contributions and event
  actions into `PreparedPropagation`

### Disallowed Shapes

- executor-owned bucket ordering as a supported semantics contract
- run-time structural maneuver validation after `PreparedPropagation` exists
- planner-generated plans that bypass validated construction and only become
  canonical later
- public maneuver execution engines or result types beside canonical
  propagation

### SOTA Basis

- Orekit models impulses as event-triggered state resets and finite maneuvers
  as force-model composition.
- GMAT keeps impulsive and finite-burn command families distinct inside the
  ordered mission sequence.
- Basilisk places finite-thrust behavior in effectors/state owners rather than
  in post-hoc reporting layers.

## Definition 4: Declarative Scenario Inputs Stop Before Runtime Source Selection

### Definition

`ScenarioSpec` remains the declarative world description.

Allowed scenario-side content is symbolic identity and model selection, such
as:

- body identifiers
- frame/epoch/world membership
- environment-model identifiers
- atmosphere/eclipse/gravity model family selection

Runtime source selection, resolved physical constants, ephemeris lookup policy,
and coefficient-file discovery belong below `prepare(...)` in `Context`,
`ResolvedEnvironment`, or private provider configuration.

### Required Rule

Existing compatibility fields that pin resolved constants or file-source policy
are migration debt, not the target contract. 04-10 session authoring should
remove them from public architecture-facing shapes, not extend them. If a
mechanically unavoidable translation step survives temporarily, it must remain
private and be deleted by the end of the 04-10 session pack.

Bindings and Python facades may not resolve symbolic two-body `mu`, infer
central bodies for scenario-backed work, or construct body-state runtime data
outside native core preparation.

### Disallowed Shapes

- body constants on architecture-facing perturbation declarations:
  `body_mu`, `body_radius`, `body_radius_km`, `omega`,
  `occulting_body_radius_km`, `sun_radius_km`, or equivalent renamed forms
- public source selectors such as coefficient paths or environment-variable
  lookup policy on architecture-facing scenario declarations
- binding-side symbolic `mu` resolution, central-body inference, or
  `get_body_state()` fallback as canonical architecture behavior
- new transport APIs that decompose scenario-backed work into raw body/epoch
  fragments instead of reusing the native scenario/context boundary

### SOTA Basis

- Nyx/ANISE separates identifiers from runtime-loaded almanac/frame data.
- Orekit keeps data-context ownership outside mission-spec objects.
- GMAT stores symbolic references in the model and binds them late during
  execution-sandbox initialization.

## Definition 5: Typed State, TimeTag, and Hamiltonian Semantics

### Definition

`StateLayout` and `TimeTag` are semantic contracts, not dimension or scalar
hints.

The architecture-level fixed layout families frozen for 04-10 are:

- `Translational6`
- `TranslationalMass7`
- `Variational42`
- `Arbitrary`

`Arbitrary` is opaque. It does not become a fixed family by dimension alone.
Hamiltonian is not a translational family until Leibniz defines one explicitly.

### Required Rules

- only `TimeTag::EphemerisTime` compares directly to `ScenarioSpec.epoch_et`
- `TimeTag::RelativeSeconds` and `TimeTag::Nondimensional` require explicit
  coherence rules; raw-value equality with scenario epoch is disallowed
- core logical state constructors must cover the same logical state fields that
  `SpacecraftState` owns:
  position, velocity, optional mass, optional attitude, optional angular rate,
  and additional state
- Hamiltonian remains opaque/arbitrary until a dedicated canonical state family
  exists; it may not advertise `Translational6` semantics
- no dimension-only relabeling or hidden slot conventions are allowed to carry
  maneuver-aware mass semantics

### Allowed Shapes

- typed trajectory queries that materialize the full logical `SpacecraftState`
  for supported fixed layouts
- explicit future state families once Leibniz defines their semantics

### Disallowed Shapes

- validation that collapses all `TimeTag` variants onto one scalar meaning
- built-in models that advertise translational Cartesian layout for canonical
  non-translational coordinates
- binding/Python state surfaces richer than the core logical constructor
  surface they wrap

### SOTA Basis

- Orekit `SpacecraftState` carries mass, attitude, and additional data together
  with explicit compatibility checks.
- Nyx/ANISE uses typed orbit/frame state rather than anonymous vectors.
- Basilisk augments state inside the owning module instead of relying on one
  implicit global slot convention.

## Definition 6: Canonical History, Response, and Analysis Ownership

### Definition

`Trajectory` owns bounded state history and trajectory-local metadata.

`PropagationResponse` and `BatchPropagationResponse` own run-level outcomes:

- event outcome
- maneuver execution report
- acceleration diagnostics
- resolved maneuver epochs when exposed
- cache/execution metadata

Convenience methods may exist on canonical native-backed objects, but named
wrapper/result compatibility layers are migration debt rather than supported
architecture surfaces.

### Required Rules

- bindings should mirror the native response envelope faithfully when response
  fields are exposed at all
- convenience accessors belong on canonical native-backed types rather than on
  parallel wrapper/result classes
- reporting, export, and visualization products consume trajectory/response
  outputs; they do not redefine trajectory or response ownership

### Batch Rule

Batch propagation semantics are envelope-shaped. Per-item failures are
first-class results at the canonical boundary even if single-item convenience
APIs choose to raise.

### Disallowed Shapes

- Python-only result objects richer or more canonical than native
  `PropagationResponse`
- wrapper-first APIs that obscure response-level metadata or make native
  `Trajectory` secondary
- new helper result types that duplicate history/report ownership already held
  by canonical native objects
- durable compatibility classes such as `TrajectoryResult`, `SimulationResult`,
  or field-bag `PropagationResult` surviving 04-10 as accepted secondary API
  surfaces

### SOTA Basis

- Orekit separates bounded ephemeris/history capture from sampled step-handler
  reporting.
- GMAT separates execution state from report files, ephemeris files, and other
  subscribers.
- Nyx/ANISE returns event reports and arc reports as structured analysis
  products over propagated history.
- Basilisk keeps recorders and Vizard presentation separate from simulation
  execution.

## Definition 7: Native Domain-Service Boundaries for Transfers, CR3BP, and Hamiltonian

### Definition

CR3BP, transfers, and Hamiltonian work now have explicit architecture-level
native boundary objects and service families. 04-10 session authoring must use
those families directly rather than treating them as generic binding-bypass
cleanup.

The frozen rule set is:

- scenario-backed CR3BP propagation enters only through the shared propagation
  boundary:
  `PropagationRequest + Context -> PropagationService::prepare_with_context(...)`
- CR3BP-specific analysis enters through native-core CR3BP services/workflows
  with typed requests/results
- fully explicit numeric transfer utilities may remain direct domain calls only
  when every runtime fact is already numeric and explicit
- any transfer workflow that depends on named bodies, epochs, `ScenarioSpec`,
  `Context`, `SpacecraftState`, `Trajectory`, planning products, or
  CR3BP-produced products enters through
  `TransferRequest -> PreparedTransfer -> TransferService -> TransferResult`
- Hamiltonian domain math and normal-form/transform work stay in
  `native/core::hamiltonian`
- Hamiltonian runtime execution stays on the shared propagation service
  boundary; it does not get a second public execution stack

### Required Rules

- bindings and Python may transport typed CR3BP, transfer, and Hamiltonian
  inputs, but they may not own orchestration for supported public workflows
- `TransferService` must become the real application boundary for
  context-/history-/body-name-backed transfer work
- CR3BP bounded propagated history converges on canonical `Trajectory`
  ownership; specialized CR3BP result types remain only for non-history domain
  products
- Hamiltonian history remains opaque at the shared layout boundary until a
  dedicated Hamiltonian state family exists
- CR3BP scaling semantics are fixed: position uses distance scale, velocity
  uses velocity scale

### Allowed Shapes

- direct Lambert, porkchop, flyby, and Tisserand domain utilities when all
  runtime facts are already explicit numeric inputs
- specialized CR3BP or Hamiltonian domain results that are not shared
  propagated-history envelopes
- private transfer-local sample containers or CR3BP/manifold samples below
  native prepared/runtime service boundaries

### Disallowed Shapes

- binding-side central-body inference, ephemeris reconstruction, or
  `get_body_state()` fallback as supported transfer architecture
- binding-side calls to deep CR3BP helpers or `prepare_custom_model(...)` as
  the supported CR3BP public boundary
- `TrajectoryStateSamples`, `GeneratedTrajectory`, `Cr3bpTrajectoryOverlay`,
  or binding-owned ephemeris tables presented as peers to canonical `Trajectory`
- public Hamiltonian helper seams that bypass shared propagation service entry
- any scaling path that applies CR3BP distance scale to velocity components

### SOTA Basis

- Orekit and Nyx separate reusable propagated history from domain-specific
  analysis/report products.
- GMAT keeps mission/command orchestration inside native execution boundaries,
  not adapter layers.
- Basilisk is useful for domain-module ownership, but not as a precedent for
  binding-owned workflow composition.

## Explicit Non-Goals

These definitions do not authorize:

- a new public environment carrier beside `ResolvedEnvironment`
- a second planning environment contract beside `PreparedPlanningContext`
- a second prepared maneuver runtime beside `PreparedPropagation`
- a second public CR3BP propagation stack beside the shared propagation service
- binding-owned transfer orchestration as an accepted long-term boundary
- a wrapper-first history API treated as the canonical trajectory contract
- a GMAT-style global environment singleton replacing `Context`
- a Basilisk-style imperative mission authoring model as Leibniz's canonical
  architecture
- a new transfer-specific public wrapper family invented only to excuse
  binding-side bypasses
- a public translationalized Hamiltonian history API before a dedicated
  Hamiltonian state family exists

## Session Authoring Implications

04-10 session files should treat these definitions as frozen.

That means:

- session files may choose file order and task order
- session files may use extremely short-lived private adapters only when needed
  to complete a deletion-oriented migration step
- session files should converge transfer, CR3BP, and Hamiltonian work on the
  explicit native boundary objects frozen by Definitions 1, 5, and 7
- session files should remove compatibility APIs and alternate runtime seams as
  soon as their canonical replacement lands
- no session may end with a compatibility adapter, wrapper result type, or
  alternate public entrypoint still treated as an acceptable steady state

But session files may not redefine:

- where context-backed preparation happens
- who owns planning runtime environment access
- who owns maneuver ordering and structural validation
- what counts as declarative scenario input
- how `TimeTag`, `StateLayout`, and Hamiltonian semantics are interpreted
- who owns transfer, CR3BP, and Hamiltonian public service boundaries
- where execution history stops and reporting/presentation begins

## Net

The 04-10 architecture does not need another broad redesign round.

It needs session work written against a smaller frozen contract set:

- `Context` and `ResolvedEnvironment` own runtime world access
- `PreparedPropagation` and `PreparedPlanningContext` are the only prepared
  boundaries that matter architecturally
- `ManeuverPlan` is a validated, ordered control program, not a loose bag of
  burns
- declarative scenario input stops before runtime source selection
- `TimeTag`, `StateLayout`, `SpacecraftState`, and Hamiltonian semantics are
  explicit contracts, not inference rules
- CR3BP, transfers, and Hamiltonian each have explicit native service/domain
  boundaries, but none of them get a second public propagation/history stack
- `Trajectory`, `PropagationResponse`, and `BatchPropagationResponse` remain
  the canonical history and result surfaces
- legacy compatibility, fallback, and wrapper-first paths are migration targets
  for deletion, not permanent escape hatches
