# 04-10 Missing Architecture Definitions

This document freezes the definitions that are still too underspecified in the
current architecture set to safely hand off 04-10 implementation sessions.

The goal is not to restate the whole architecture. The goal is to define the
remaining contracts precisely enough that session files can direct work without
letting agents invent their own runtime seams, reporting models, or planning
boundaries.

## Scope

- This file is derived from:
  - the refreshed architecture specs in `.agents/architecture/*.md`
  - the current gap inventory in
  [migration.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/migration.md)
- This file defines:
  - exact missing contracts
  - allowed names
  - disallowed alternate shapes
  - boundaries that 04-10 session files must preserve
- This file does not define:
  - exact session sequencing
  - exact test plans
  - exact file-level implementation steps

## Research Baseline

These definitions are informed by official reference material from Nyx, Orekit,
GMAT, and Basilisk.

### Nyx

- Continuous thrust and other perturbations are force providers, while guidance
remains separate:
[Nyx dynamics module](https://rustdoc.nyxspace.com/nyx_space/dynamics/index.html),
[GEO low thrust orbit raising](https://nyxspace.com/nyxspace/showcase/03_geo_analysis/)
- Orbit/state objects are Cartesian plus epoch and frame metadata:
[Orbital elements](https://nyxspace.com/anise/reference/mathspec/orbital_elements/),
[Orbit structure tutorial](https://nyxspace.com/anise/tutorials/Tutorial%2003%20-%20Defining%20and%20working%20with%20the%20Orbit%20structure/)
- Estimation and STM states are augmentations of a propagated reference state:
[State transition matrix (STM)](https://nyxspace.com/nyxspace/MathSpec/optimization/stm/)
- Query and event reporting are explicit, time-indexed, and context-driven:
[Analysis API](https://nyxspace.com/anise/reference/analysis-api/)
- Ephemeris/context ownership is local and explicit, not global:
[Almanac and context](https://nyxspace.com/anise/explanation/almanac-and-context/),
[Hifitime design](https://nyxspace.com/hifitime/design/)

### Orekit

- Impulsive maneuvers are event-triggered state resets, not force models:
[Maneuvers architecture](https://www.orekit.org/site-orekit-latest/architecture/maneuvers.html),
[ImpulseManeuver Javadoc](https://www.orekit.org/static/apidocs/org/orekit/forces/maneuvers/ImpulseManeuver.html)
- Finite maneuvers are continuous force models with trigger and propulsion
composition:
[Maneuver Javadoc](https://www.orekit.org/static/apidocs/org/orekit/forces/maneuvers/Maneuver.html)
- Event detectors are materialized for a propagator run, not reused as
pre-bound runtime objects:
[EventDetectorsProvider Javadoc](https://www.orekit.org/site-orekit-latest/apidocs/org/orekit/propagation/events/EventDetectorsProvider.html),
[StartStopEventsTrigger Javadoc](https://www.orekit.org/static/apidocs/org/orekit/forces/maneuvers/trigger/StartStopEventsTrigger.html)
- Final state and bounded trajectory/ephemeris are separate concepts:
[Propagator Javadoc](https://www.orekit.org/static/apidocs/org/orekit/propagation/Propagator.html),
[EphemerisGenerator Javadoc](https://www.orekit.org/site-orekit-13.1/apidocs/org/orekit/propagation/EphemerisGenerator.html),
[BoundedPropagator Javadoc](https://www.orekit.org/static/apidocs/org/orekit/propagation/BoundedPropagator.html),
[SpacecraftState Javadoc](https://www.orekit.org/static/apidocs/org/orekit/propagation/SpacecraftState.html)

### GMAT

- Impulsive and finite maneuvers are distinct execution models:
[Maneuver](https://documentation.help/GMAT/Maneuver.html),
[BeginFiniteBurn](https://documentation.help/GMAT/BeginFiniteBurn.html)
- Finite burns are resource-graph driven through spacecraft, thrusters, and
tanks:
[FiniteBurn](https://documentation.help/gmat/FiniteBurn.html),
[ChemicalThruster](https://documentation.help/gmat/Thruster.html),
[ChemicalTank](https://documentation.help/GMAT/FuelTank.html)
- Parallel environment mirrors must stay synchronized:
[EclipseLocator](https://documentation.help/GMAT/EclipseLocator.html),
[ContactLocator](https://documentation.help/GMAT/ContactLocator.html)
- Reporting is a separate concern from execution:
[Report](https://documentation.help/GMAT/Report.html),
[ReportFile](https://documentation.help/GMAT/ReportFile.html),
[Calculation Parameters](https://documentation.help/GMAT/CalculationParameters.html)

### Basilisk

- State-owning effectors and force-only effectors are separate:
[stateEffector](https://hanspeterschaub.info/bskOlderDocs/bsk_2_6_0/Documentation/simulation/dynamics/_GeneralModuleFiles/stateEffector.html),
[dynamicEffector](https://hanspeterschaub.info/basilisk/Documentation/simulation/dynamics/_GeneralModuleFiles/dynamicEffector.html)
- One runtime owner assembles and integrates the full vehicle model:
[spacecraft](https://hanspeterschaub.info/bskOlderDocs/bsk_2_7_35/Documentation/simulation/dynamics/spacecraft/spacecraft.html),
[dynamicObject](https://hanspeterschaub.info/bskOlderDocs/bsk_2_0_7/Documentation/simulation/dynamics/_GeneralModuleFiles/dynamicObject.html),
[hubEffector](https://hanspeterschaub.info/basilisk/Documentation/simulation/dynamics/_GeneralModuleFiles/hubEffector.html)
- Thruster force/torque production and mass-flow treatment are related but not
identical concerns:
[thrusterStateEffector](https://hanspeterschaub.info/basilisk/Documentation/simulation/dynamics/Thrusters/thrusterStateEffector/thrusterStateEffector.html),
[forceTorqueThrForceMapping](https://hanspeterschaub.info/basilisk/Documentation/fswAlgorithms/effectorInterfaces/forceTorqueThrForceMapping/forceTorqueThrForceMapping.html)

## Local Gap Inventory

The refreshed architecture set already defines the broad target correctly:

- `Context::resolve_environment(...)` and `ResolvedEnvironment` are the runtime
environment center of gravity.
- `ScenarioSpec`, `Spacecraft`, `SpacecraftState`, `Trajectory`, and typed
propagation request DTOs are already the canonical public model.
- `ManeuverPlan` is already the canonical declarative maneuver input.

The remaining problem is not missing architecture direction. The remaining
problem is that a few implementation contracts are still not frozen tightly
enough.

The open areas called out by
[migration.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/migration.md)
are:

1. prepare-time maneuver lowering is still incomplete
2. `EventContext` remains a parallel runtime carrier
3. planning still reconstructs or freezes body ephemerides outside a dedicated
  preparation boundary
4. `prior_plan` replay does not use canonical propagation semantics
5. maneuver result ownership and command identity are still lossy
6. new maneuver-aware state work could still drift into raw-index conventions

The definitions below freeze those contracts.

## Naming Decisions

These names are now defined and should be used consistently in 04-10 session
files.

- `PreparedPropagation`
  - the only architecture-level prepared runtime boundary object
- `PreparedDynamics`
  - private prepared dynamics/runtime factoring under `PreparedPropagation`
- `PreparedPlanningContext`
  - the planning-side prepared boundary object introduced by 04-10 definitions
- `ManeuverExecutionReport`
  - the canonical propagation-side report for maneuver execution outcomes
- `ManeuverOutcome`
  - one per-command outcome record keyed by `command_index`
- `ResolvedEnvironment`
  - the sole architecture-level runtime environment object

These names are explicitly not architecture-level target objects:

- `EventContext`
  - transitional adapter only, if it survives at all
- `ManeuverSummary`
  - derived presentation/reporting name only
- `ManeuverSource`
  - planning provenance only, not executable plan ownership
- `ProviderBundleSpec`, `ProviderRuntimeSet`, `ProviderKey`
  - removed vocabulary, not to be reintroduced

## Definition 1: Canonical Maneuver Lowering Boundary

### Definition

Leibniz has one canonical maneuver execution model:

```text
ManeuverPlan
  -> PropagationService::prepare(..., ctx)
     -> impulsive commands lower into prepared event actions / detectors
     -> finite commands lower into prepared force providers plus mass-flow logic
  -> PreparedPropagation
  -> PropagationService::run(prepared)
```

Impulsive maneuvers are discrete state transitions.

Finite maneuvers are continuous force-producing runtime contributions.

Guidance is not the propagator and is not the plan. Guidance is an input used
to configure continuous maneuver behavior during preparation.

### Allowed Internal Factoring

- A private `PreparedManeuverPlan` helper may exist.
- If it exists, it is a lowering artifact only.
- It may emit prepared event actions, trigger factories, force providers, and
mass-flow providers.
- It must not define a second public run loop, sequencer API, or result model.

### Disallowed Shapes

- no public maneuver execution path beside `PropagationService`
- no direct planner/objective calls into a parallel maneuver sequencer
- no pure-impulsive bypass that ignores prepared maneuver lowering once
`PreparedPropagation` exists
- no modeling impulsive maneuvers as continuous forces
- no modeling finite burns as one-shot state resets

### SOTA Basis

- Orekit treats impulsive maneuvers as event-triggered state resets and finite
maneuvers as `ForceModel`s.
- GMAT separates `Maneuver` from `BeginFiniteBurn` / `EndFiniteBurn`.
- Nyx models continuous thrust as force-level dynamics plus guidance.
- Basilisk separates state-owning and force-producing effectors.

## Definition 1A: Maneuver Symbolic Grammar

### Definition

The canonical declarative maneuver grammar is:

```text
ManeuverPlan
  - commands: Vec<ManeuverCommand>

ManeuverCommand
  - Impulsive(ImpulsiveBurnSpec)
  - Finite(FiniteBurnSpec)                 [target grammar; implementation may lag]

ImpulsiveBurnSpec
  - trigger: BurnTrigger
  - delta_v_mps: [f64; 3]
  - frame: FrameReference

FiniteBurnSpec
  - trigger
  - guidance
  - propulsion selection
  - optional stop condition

BurnTrigger
  - Epoch(f64)
  - Event(EventTrigger)

EventTrigger
  - condition
  - occurrence
  - window
  - offset

FrameReference
  - basis: BurnFrame
  - origin: FrameOriginRef

FrameOriginRef
  - IntegrationOrigin
  - CentralBody
  - Body(BodyId or canonical body identifier)
```

### Required Rule

Everything in that grammar stays symbolic until `prepare(...)`, except values
that are already intrinsically numeric command parameters such as `delta_v_mps`
or an explicit epoch.

In particular, these may not appear on architecture-facing maneuver commands:

- resolved `frame_origin: [f64; 6]`
- request-owned body index caches
- provider/runtime handles
- prebuilt event detectors

### Immediate Compatibility Rule

If current code still uses string body names in some maneuver types, 04-10
sessions may normalize them progressively, but they must not introduce new
mixed symbolic/runtime fields.

## Definition 2: Runtime Environment Ownership for Maneuver Events

### Definition

`ResolvedEnvironment` is the only architecture-level runtime environment object.

Body lookup, SOI lookup, eclipse inputs, body-relative frame-origin resolution,
planetary constants, and other maneuver-event runtime facts are all derived
from:

```text
ScenarioSpec + Context -> ResolvedEnvironment -> PreparedPropagation
```

`PropagationRequest` remains declarative and does not own runtime body or event
resolution state.

### Transitional Rule

If 04-10 implementation keeps an `EventContext` adapter temporarily, it must:

- be built inside `PropagationService::prepare(...)`
- be private to native core
- be derived only from `ResolvedEnvironment` and prepared runtime state
- not appear on `PropagationRequest`
- not become a second source of truth

### Required Ownership Split

- `ScenarioSpec`
  - symbolic body identities and declarative configuration
- `Context`
  - runtime registry/almanac/frame backend access
- `ResolvedEnvironment`
  - resolved runtime handles and environment-side facts
- `PreparedPropagation`
  - run-scoped prepared event and force runtime

### Disallowed Shapes

- body-name resolution at run time above native preparation
- request-owned `event_context`
- duplicated SPICE/almanac-style runtime carriers with independent
configuration
- planning or bindings reconstructing a second body/environment bag from raw
arrays

### SOTA Basis

- Nyx/ANISE uses caller-owned almanac/context objects instead of a hidden global
registry.
- GMAT explicitly warns that parallel SPICE-side environment configuration must
stay synchronized with core celestial-body data.

## Definition 2A: `ProviderRuntimeSet` Fate

### Definition

`ProviderRuntimeSet` is not an architecture-level contract.

If it survives in code, it survives only as a strictly private implementation
detail below `ResolvedEnvironment` or inside native-core preparation helpers.

### Required Rule

Architecture-facing and builder-facing contracts consume:

- `ResolvedEnvironment`
- prepared event/runtime helpers derived from `ResolvedEnvironment`

They do not consume `ProviderRuntimeSet` directly.

### Disallowed Shapes

- perturbation builders whose stable contract is `build(config, providers: &ProviderRuntimeSet)`
- new event or planning builders that depend on `ProviderRuntimeSet`
- reintroducing provider-bundle vocabulary under new names

## Definition 3: Planning Preparation Boundary

### Definition

Planning gets its own prepared boundary:

```text
PlanningRequest + Context
  -> PlanningService::prepare(..., ctx)
  -> PreparedPlanningContext
  -> planning/objective evaluation
```

`PreparedPlanningContext` is the only planning-side object allowed to own
time-varying body access prepared for a planning window.

`PreparedPlanningContext` may internally reuse `ResolvedEnvironment` or a
narrower planning-specific projection of the same resolved runtime data, but
that choice is private implementation detail.

### Required Contents

`PreparedPlanningContext` must own, directly or indirectly:

- the planning time span
- authoritative time-varying body ephemeris access for that span
- frame/body resolution helpers needed by planning objectives
- any planning-only caches derived from `Context`

### Hard Rule

Planning must never treat a single-epoch body sample as a time-varying body
table unless an objective explicitly declares that it requires a static snapshot
only.

### Disallowed Shapes

- `planning_context_from_scenario(...)` freezing one epoch and treating it as a
dynamic ephemeris
- objective code calling `Context::resolve_environment()` ad hoc just to harvest
metadata
- raw sampled body arrays attached to public planning requests

### SOTA Basis

- Orekit materializes event detectors for a propagation run rather than treating
them as pre-bound reusable runtime objects.
- Nyx analysis APIs require explicit observation/query context and return
time-indexed event/interval products rather than relying on hidden global
state.

## Definition 4: Canonical `prior_plan` Replay Semantics

### Definition

`prior_plan` replay uses the same native lowering semantics as propagation.

That means replay must flow through the canonical maneuver preparation path, not
through a Kepler-only special case such as `propagate_kep`.

### Immediate Rule

For 04-10 session authoring, support is defined this way:

- any maneuver semantics supported by the canonical propagation path must be
supported by `prior_plan` replay
- any maneuver semantics not yet supported by the canonical propagation path
must be rejected explicitly and early
- unsupported commands must never be silently approximated by inertial-only
replay

### Minimum Supported Replay Set

Once 04-10 sessions land, replay must support at least:

- impulsive commands with inertial frames
- impulsive commands with non-inertial/body-origin frame references
- event-triggered impulsive commands whose trigger semantics are supported by
propagation

Finite commands are part of the target contract as soon as finite maneuver
lowering is canonical in propagation.

### Disallowed Shapes

- separate "planning replay semantics" that differ from propagation semantics
- implicit coercion of body-origin commands into integration-origin commands
- ignoring triggers during replay because they are inconvenient to lower

### SOTA Basis

- Orekit’s impulsive maneuvers are event-driven resets on the propagation path,
not a separate replay approximation.
- GMAT treats finite maneuvers as interval execution within propagation, not as
an abstract burn list to be post-processed separately.

## Definition 5: Canonical Maneuver Outcome Model

### Definition

`PropagationResponse` is the canonical owner of maneuver execution reporting.

The target reporting object is:

```text
PropagationResponse
  - trajectory: Trajectory
  - event: Option<EventOutcome>
  - maneuver_report: Option<ManeuverExecutionReport>
  - accel_diagnostics: Option<AccelDiagnostics>
  - provider_cache_stats
  - egm_cache_stats
  - execution_metadata
```

The canonical maneuver report shape is:

```text
ManeuverExecutionReport
  - outcomes: Vec<ManeuverOutcome>
  - total_delta_v_mps: f64
  - unresolved_command_count: usize

ManeuverOutcome
  - command_index: usize
  - kind
  - status
  - scheduled_epoch_et: Option<f64>
  - executed_epoch_et: Option<f64>
  - delta_v_mps: Option<[f64; 3]>
  - mass_delta_kg: Option<f64>
  - message: Option<String>
```

### Required Semantics

- `command_index` is the stable identity key
- report entries are not reconstructed heuristically from `delta_v` and frame
- unresolved or skipped commands are represented explicitly as statuses
- aggregate totals live on `ManeuverExecutionReport`, not as ad hoc helper
calculations in Python

`resolved_maneuver_epochs` may survive temporarily as a derived compatibility
field, but it is not the target canonical report model.

### Step Metadata Rule

Accepted/rejected integration step counts remain service/trajectory execution
metadata. They must not be zeroed out because maneuver execution passed through
an internal shim.

### Disallowed Shapes

- maneuver result identity recovered by first-match heuristics
- maneuver report data buried only inside private maneuver-internal types
- a second Python-only result model that becomes more canonical than
`PropagationResponse`

### SOTA Basis

- Orekit separates final propagated state, bounded ephemeris, and detector
products instead of collapsing them into one ad hoc trajectory object.
- GMAT separates execution from reporting and distinguishes point-in-sequence
reports from continuous streamed output.

## Definition 6: Declarative Request vs Runtime State Boundary

### Definition

The architecture-level request model is declarative:

```text
PropagationRequest
  - spacecraft: Spacecraft
  - initial_state: SpacecraftState
  - scenario: ScenarioSpec
  - maneuver_plan: Option<ManeuverPlan>
  - options: PropagationOptions
```

Runtime-prepared state belongs below `prepare(...)`.

### Required Rule

If legacy transport fields survive temporarily in code, they are compatibility
artifacts only. They are not architecture-level request fields and 04-10
sessions must not add new dependencies on them.

That applies especially to:

- `event_context`
- pre-resolved body arrays
- pre-lowered maneuver runtime state
- ad hoc event detector instances stored on requests

### Disallowed Shapes

- request objects that become executable runtimes
- binding-layer constructors that bake in context-dependent SOI/body/runtime
facts as if they were declarative
- new public APIs that expose raw request vectors instead of `SpacecraftState`

### SOTA Basis

- Orekit uses immutable `SpacecraftState` as the propagation boundary object.
- Nyx/ANISE keeps ephemeris/context ownership in the runtime context, not on
declarative state/spec types.
- Basilisk separates setup/config ownership from runtime integrated ownership.

## Definition 7: Continuous Thrust and Augmented State Families

### Definition

Continuous thrust is a force-provider concern plus a separate mass-flow concern.

When mass depletion is active, the propagated physical state must use an
explicit mass-augmented state family, not raw index conventions.

For 04-10 work, the canonical minimum mass-coupled physical layout is:

- `TranslationalMass7`

The minimum architecture-level state-layout families are:

- `Translational6`
- `TranslationalMass7`
- `Variational42`
- `Arbitrary`

Variational, estimation, and other augmentations compose on top of an explicit
physical state family. They do not justify a separate hidden physical-state
convention.

### Required Rules

- no new raw `y[6]` mass conventions in architecture-facing code
- force generation and propellant depletion are related but distinct runtime
contributions
- new maneuver-aware runtime contributors must target the same typed
state-family system used by `StateLayout`; they must not introduce a second
architecture-level state contract
- trajectory point queries return the full logical `SpacecraftState` for the
active `StateLayout`
- trajectory and response semantics stay separate:
`Trajectory` owns state history, `PropagationResponse` owns maneuver/event
execution reporting

`VariationalDynamics` may survive temporarily as an implementation seam, but it
is transitional only. It does not define a second architecture-level state
family system.

### Disallowed Shapes

- a finite-thrust path that secretly mutates mass without an explicit state
layout contract
- a separate wrapper trait that becomes the real maneuver-aware state contract
while `StateLayout` stays decorative

### SOTA Basis

- Nyx treats force models and augmented STM/estimation state as explicit,
composable concepts.
- Basilisk separates state-owning and force-only effectors and routes mass-flow
separately from thrust generation.
- Orekit keeps `SpacecraftState` as the full instantaneous state and
`BoundedPropagator` as the bounded history object.

## Definition 7A: `StateLayout` Operation Matrix

### Definition

The per-layout operation rules are:


| Operation                                                             | `Translational6`                | `TranslationalMass7`                                                                 | `Variational42`                                               | `Arbitrary`                                                        |
| --------------------------------------------------------------------- | ------------------------------- | ------------------------------------------------------------------------------------ | ------------------------------------------------------------- | ------------------------------------------------------------------ |
| `state_at(t)` / `interpolate_at(t)`                                   | return full translational state | return translational state plus mass                                                 | return full logical state including augmented block           | only if native code has an explicit materializer; otherwise reject |
| `sample_at(times)` / `resample(grid)`                                 | allowed                         | allowed, preserving mass column                                                      | allowed if layout metadata is preserved                       | allowed as opaque storage operation                                |
| translational projections (`positions`, `velocities`, future `pv_at`) | allowed                         | allowed on translational prefix; must not drop mass silently from full-state queries | allowed only as explicit translational projection             | reject unless explicit projection is defined                       |
| frame conversion                                                      | allowed                         | allowed when conversion preserves translational prefix and mass untouched            | reject until an explicit augmented-layout rule is implemented | reject                                                             |
| local orbital transforms                                              | allowed                         | allowed on translational prefix with layout preserved                                | reject until explicitly defined                               | reject                                                             |
| export / diagnostics helpers                                          | allowed                         | allowed with explicit mass handling                                                  | allowed only when helper documents augmented-state handling   | opaque only; no translational assumptions                          |


### Required Rule

Helpers must branch on `StateLayout`, not on `dim` alone, whenever semantics
matter.

If an operation is not explicitly allowed for a layout, native core must reject
it rather than guessing.

## Explicit Non-Goals

These definitions do not authorize the following 04-10 inventions:

- a new public propagation service beside `PropagationService`
- a new public maneuver runtime beside `PreparedPropagation`
- a new public environment carrier beside `ResolvedEnvironment`
- a Python-only result/report schema that outranks native core
- a planning API that keeps raw body tables on public requests
- a new provider-bundle family under a different name

## Session Authoring Implications

04-10 session files should be authored against these frozen definitions.

In practice that means:

- session specs may decompose the work
- session specs may choose file order and test order
- session specs may choose whether private helper types survive temporarily

But session specs may not redefine:

- where maneuver lowering lives
- where runtime environment truth lives
- where planning gets prepared body access
- where maneuver results are reported
- what counts as the declarative request model
- how mass-coupled maneuver states are represented architecturally

## Net

The 04-10 work does not need another broad architecture round. It needs
session files written against these definitions.

The main architectural rule is now explicit:

- declarative specs live above `prepare(...)`
- `Context` and `ResolvedEnvironment` own runtime world access
- `PreparedPropagation` owns executable maneuver/runtime wiring
- planning gets its own prepared boundary
- `PropagationResponse` owns maneuver execution reporting

