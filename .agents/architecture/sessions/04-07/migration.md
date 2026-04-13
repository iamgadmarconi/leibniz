# Architecture Alignment Plan

This file is the execution plan for closing the gaps between the current
implementation and the target architecture defined in the architecture specs.

It covers five alignment tracks:

1. **Dynamics track** — closes gaps against
   [dynamics.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/dynamics.md)
2. **Scenario track** — closes gaps against
   [scenario.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/scenario.md)
3. **Maneuver track** — closes gaps against
   [maneuver.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/maneuver.md)
4. **Spacecraft track** — closes gaps against
   [spacecraft.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/spacecraft.md)
5. **Trajectory track** — closes gaps against
   [trajectory.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/trajectory.md)

This is not another architecture document. It is the session order, naming
correction order, type introduction order, and gate list for bringing the
runtime stacks into full alignment with the specs.

The target architecture is authoritative. This plan implements it.

---

# Dynamics Track

## Dynamics Context

The 04-08 session set landed the typed propagation path, `Context`-backed
environment resolution, `ResolvedEnvironment`, `ScenarioSpec`, and the
canonical `PropagationService::propagate(request, ctx)` entry point.

The dynamics *foundation* is solid. The gaps are:

1. naming drift between code and spec vocabulary
2. structural shortcuts that let two of three `PropagationModel` variants
   bypass the dynamics preparation pipeline
3. a dual declarative type surface (`DynamicsSpec` + `ModelSpec`) with no
   single canonical entry
4. missing typed state contracts (`DynamicsState`, `TypedDynamics`) that the
   spec defines as the compile-time model authoring boundary
5. `VariationalDynamics` isolated from the typed state system
6. no preparation seam for finite-thrust maneuver forces on `DynamicsRequest`

## Dynamics Current-Branch State

These branch-specific facts shape the dynamics plan:

- `DynamicsService` is a unit struct with `prepare()` and `build_model()` in
  `native/core/src/dynamics/service.rs`. The spec names this `DynamicsBuilder`.
- `PreparedPropagation` in `native/core/src/propagation/service.rs` holds
  `model: Box<dyn PropagationDynamics>` and `environment: ResolvedEnvironment`
  as separate flat fields. The spec says it should hold
  `dynamics: PreparedDynamics`.
- `PropagationModel` in `native/core/src/propagation/request.rs` is a
  three-variant enum: `Spec(ModelSpec)`, `Scenario(ScenarioSpec)`,
  `Custom(Box<dyn PropagationDynamics>)`. Each variant takes a different
  preparation path through `from_request_inner()`.
- `PropagationModel::build()` exists on the request enum itself, allowing
  model construction outside the dynamics builder.
- Custom/JIT dynamics are compiled directly inside `from_request_inner()`,
  bypassing `DynamicsRequest` and `DynamicsService::prepare()`.
- `DynamicsSpec` (scenario-level) and `ModelSpec` (factory-level) are parallel
  enums with different variant sets and a partial `to_model_spec()` conversion.
  `Hamiltonian` exists only on `ModelSpec`; `Custom` exists only on
  `DynamicsSpec`.
- There is no `DynamicsState` or `TypedDynamics` trait. All models go directly
  to erased `rhs(t, y: &[f64], dy: &mut [f64])`.
- `VariationalDynamics` in `native/core/src/dynamics/variational.rs` is a
  standalone trait not connected to any typed state system.
- `DynamicsRequest` has no `maneuver_forces` field.

## Dynamics Session Sequence

| Session | Title | Concern |
| --- | --- | --- |
| 00 | Coverage Baseline | test gates before structural changes |
| 01 | Naming and Structural Alignment | rename `DynamicsService`, compose `PreparedDynamics` |
| 02 | Canonical Dynamics Path | route all dynamics through `DynamicsBuilder::prepare()` |
| 03 | Declarative Type Unification | single declarative entry via `DynamicsSpec` |
| 04 | Typed State Contracts | `DynamicsState` + `TypedDynamics` traits |
| 05 | Variational Typed Unification | connect `VariationalDynamics` to typed state system |
| 06 | Maneuver Force Seam | `ManeuverForceSpec` on `DynamicsRequest` |

Dynamics sessions are sequentially gated. Each session's preconditions name
the prior sessions that must be complete.

## Dynamics Relationship to Architecture Specs

- [dynamics.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/dynamics.md)
  is the primary target. Sessions 01-06 close gaps against sections A.1, B.1
  through B.7, C.3, and D.
- [propagation.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/propagation.md)
  defines `PropagationService` as the public orchestration boundary. Session 02
  enforces that boundary for all dynamics families.
- [scenario.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/scenario.md)
  defines `ScenarioSpec` as the declarative owner. Session 03 makes
  `DynamicsSpec` the single canonical declarative type at the scenario boundary.

---

# Scenario Track

## Scenario Context

The 04-08 session set landed the core scenario architecture: native
`ScenarioSpec`, typed `PerturbationSpec`, `BodyId`, `Context`-backed
`ResolvedEnvironment`, and `PropagationService::propagate(request, ctx)`. The
dynamics and environment tracks (above and in
[00-environment-remediation.md](00-environment-remediation.md)) are closing
dynamics-side gaps (`DynamicsBuilder`, `PreparedDynamics`, declarative type
unification, batch environment sharing).

The scenario *foundation* is solid. The gaps are at the edges where the
native model meets the binding and Python layers, and where reuse beyond
propagation has not yet been exercised.

## Scenario Current-Branch State

These branch-specific facts shape the scenario plan:

- `ScenarioSpec` exists in `native/core/src/scenario.rs` with the correct
  shape: `dynamics`, `frame`, `epoch_et`, `central_body`, `body_ids`,
  `perturbations`. Construction validates via `ScenarioSpec::new()`.
- `ScenarioSpec::validate()` checks that `central_body` is in `body_ids`, but
  does not check that perturbation body references
  (`GravityPerturbationSpec.body`, etc.) are also members.
- `ScenarioSpec` uses raw `ScenarioSpec::new() -> LeibnizResult<Self>` but
  does not produce `Validated<ScenarioSpec>`, unlike `PropagationRequest`
  which uses the `Validatable` / `Validated<T>` pattern.
- `PyScenarioSpec` in `native/python/src/types/scenario_spec.rs` is
  transport-shaped: `dynamics_type: String`, `mu: Option<f64>`,
  `cr3bp_system: Option<String>`, `cr3bp_mu: Option<f64>`,
  `custom_equations: Vec<String>`, `custom_constants: HashMap<String, f64>`,
  `typed_perturbations: Vec<Py<PyAny>>`. The binding dispatches on the string
  `dynamics_type` in `to_core_scenario()` and in
  `propagation.rs:119` (`req.scenario.dynamics_type == "cr3bp"`).
- `PyScenarioZonalHarmonics::for_body()`,
  `PyScenarioAtmosphericDrag::for_body()`, and
  `PyScenarioSolarRadiationPressure::for_body()` resolve body physical
  constants (mu, radius, J-coefficients, pole orientation, rotation rate) from
  the `BodyRegistry` via `PyContext` at Python builder time. The resolved
  values are baked into the `PerturbationSpec` before it reaches native
  preparation.
- `PropagationRequest` in `native/core/src/propagation/request.rs` carries
  `scenario: Option<ScenarioSpec>` alongside redundant flat fields:
  `perturbations: Vec<PerturbationConfig>`, `epoch_et: Option<f64>`,
  `central_body: Option<String>`. The flat fields service legacy non-scenario
  paths (`PropagationModel::Spec`, `PropagationModel::Custom`).
- Python `Scenario` class in `python/leibniz/api/scenario.py` is
  simultaneously a builder, a resolver (calls native Context during
  `add_gravity`/`add_drag`/`add_srp`), and the source of truth for
  perturbation state via `_perturbation_records`.
- `ScenarioSpec` is consumed only by propagation (`PropagationService`,
  `BatchPropagationService`). `Planner`, `Transfers`, `Coverage`, and
  `Cr3bp` modules do their own scenario interpretation or bypass
  `ScenarioSpec` entirely.

## Scenario Gaps Against scenario.md

| # | Gap | Spec Reference | Severity |
| --- | --- | --- | --- |
| G1 | Perturbation body refs not validated against `body_ids` | [scenario.md B.3](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/scenario.md) | Medium |
| G2 | No `Validated<ScenarioSpec>` wrapper | [scenario.md B.2](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/scenario.md) | Low |
| G3 | `PyScenarioSpec` is transport-shaped, not model-shaped | [scenario.md A.3, C.2](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/scenario.md) | High |
| G4 | Python builder pre-resolves perturbation constants at build time | [scenario.md B.2, B.6, C.1](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/scenario.md) | Medium |
| G5 | `PropagationRequest` carries redundant flat fields alongside `ScenarioSpec` | [scenario.md B.1](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/scenario.md), [propagation.md B.4](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/propagation.md) | Medium |
| G6 | Cross-service scenario reuse not exercised | [scenario.md C.3](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/scenario.md) | Low |

## Dependencies on Dynamics Track

- **G5** depends on dynamics session 03 (Declarative Type Unification),
  which eliminates `PropagationModel::Spec` and removes the primary consumer
  of the redundant flat fields.
- **G3** should land after dynamics session 03 so the DTO can target the
  unified `DynamicsSpec` vocabulary directly.
- **G1** and **G2** have no cross-track dependencies and can proceed
  immediately.

## Scenario Session Sequence

| Session | Title | Gaps | Dependency |
| --- | --- | --- | --- |
| 00 | [Scenario Validation Hardening](00-scenario-validation-hardening.md) | G1, G2 | none |
| 01 | [Typed Scenario DTO](01-typed-scenario-dto.md) | G3 | dynamics 03 |
| 02 | [Scenario Request Cleanup](02-scenario-request-cleanup.md) | G5 | dynamics 03, scenario 01 |
| 03 | [Declarative Perturbation Specs](03-declarative-perturbation-specs.md) | G4 | scenario 00 |
| 04 | [Cross-Service Scenario Reuse](04-cross-service-scenario-reuse.md) | G6 | scenario 00, scenario 03 |

Sessions 00 and 03 form one sequential track (validation, then declarative
perturbations). Sessions 01 and 02 form a second sequential track (typed DTO,
then request cleanup) that gates on dynamics session 03. Session 04 gates on
both tracks.

## Scenario Relationship to Architecture Specs

- [scenario.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/scenario.md)
  is the primary target. Scenario sessions 00-04 close gaps against sections
  A.3, B.1 through B.6, C.1, C.2, C.3, and D.1 through D.4.
- [dynamics.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/dynamics.md)
  defines `DynamicsSpec` as the canonical declarative type. Scenario session
  01 ensures the binding DTO maps directly to the unified `DynamicsSpec`
  vocabulary established by dynamics session 03.
- [propagation.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/propagation.md)
  defines `PropagationRequest` as the service boundary input. Scenario
  session 02 removes redundant flat fields so `PropagationRequest` consumes
  `ScenarioSpec` as the sole scenario carrier.
- [environment.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/environment.md)
  defines `ResolvedEnvironment` as the resolved runtime form. Scenario
  session 03 shifts perturbation constant resolution from Python builder time
  into native `Context::resolve_environment()`, aligning with the environment
  spec's resolution boundary.

---

# Maneuver Track

## Maneuver Context

The 04-08 session set (specifically
[08-maneuver-plan-rollout](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-08/08-maneuver-plan-rollout.md))
landed the major structural wins:

- `PropagationRequest` consumes `ManeuverPlan`, not raw burn lists
  ([maneuver.md D.2](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/maneuver.md))
- Python `PlanningResult` separates plan from report
  ([maneuver.md D.1](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/maneuver.md))
- `PyManeuverPlan` typed DTO exists at the binding boundary
  ([maneuver.md D.3](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/maneuver.md))
- Legacy dict-parsing entrypoints (`parse_burns`, `integrate_*_with_maneuvers`)
  are removed
  ([maneuver.md D.5](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/maneuver.md))

The dynamics track session 06
([06-maneuver-force-seam](06-maneuver-force-seam.md)) landed the
`ManeuverForceSpec` seam on `DynamicsRequest`, establishing the preparation
boundary for future finite-thrust composition.

The maneuver *foundation* is solid. The gaps are type-system refinement and
boundary cleanup.

## Maneuver Current-Branch State

These branch-specific facts shape the maneuver plan:

- `ManeuverPlan` in `native/core/src/maneuvers/types.rs` (line 222) is
  `burns: Vec<ImpulsiveBurnSpec>` + `total_delta_v: f64`. There is no
  `ManeuverCommand` enum.
  The spec says it should own `commands: Vec<ManeuverCommand>`
  ([maneuver.md B.3](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/maneuver.md)).
- `ImpulsiveBurnSpec` in `native/core/src/maneuvers/types.rs` (line 142)
  carries both `frame_origin: [f64; 6]` (resolved runtime state) and
  `frame_body: Option<String>` (symbolic reference) as sibling fields.
  The spec says these should be unified into a semantic
  `FrameOriginRef` value object
  ([maneuver.md B.3](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/maneuver.md)).
- `ManeuverKind` enum exists in `native/core/src/maneuvers/types.rs` (line 18)
  with `Impulsive` and `FiniteBurn` variants, but it is not used by
  `ManeuverPlan`. It is a classification tag, not a command wrapper.
- `PyManeuverPlan` in `native/python/src/types/maneuver_plan.rs` (line 6) holds
  `burns: Vec<ImpulsiveBurn>` AND `core_plan: Option<CoreManeuverPlan>`.
  Callers must handle both representations. `to_core_plan(body_names)` does
  body-name resolution inside the bindings layer.
  The spec says bindings should be transport adapters only
  ([maneuver.md C.2](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/maneuver.md)).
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

## Maneuver Gaps Against maneuver.md

| # | Gap | Spec Reference | Severity |
| --- | --- | --- | --- |
| G1 | `ManeuverPlan` is a flat burn list, not a typed command program | [maneuver.md B.2, B.3](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/maneuver.md) | High |
| G2 | `ImpulsiveBurnSpec` mixes abstraction levels for frame origin | [maneuver.md B.3](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/maneuver.md) | Medium |
| G3 | `ManeuverPlan` has no `Validatable` impl | [maneuver.md B.2](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/maneuver.md) | Medium |
| G4 | `PyManeuverPlan` carries dual representation (`burns` + `Option<CoreManeuverPlan>`) | [maneuver.md C.2, D.3](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/maneuver.md) | High |
| G5 | Body-name resolution happens in bindings, not core preparation | [maneuver.md C.2, C.3](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/maneuver.md) | Medium |
| G6 | Objective/context/constraint parsing is semantic work in bindings | [maneuver.md C.1, C.2, C.3, D.4](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/maneuver.md) | High |

## Dependencies on Dynamics Track

- **G1-G3** have no cross-track dependencies and can proceed immediately
  after dynamics session 06 is complete.
- **G4-G5** depend on maneuver session 00 (command model) so that the
  binding layer converts to the new `FrameOriginRef` / `ManeuverCommand`
  types.
- **G6** depends on maneuver sessions 00 and 01 so that the typed planning
  boundary targets the refined core types.

## Maneuver Session Sequence

| Session | Title | Gaps | Dependency |
| --- | --- | --- | --- |
| 00 | [Maneuver Command Model](00-maneuver-command-model.md) | G1, G2, G3 | dynamics 06 |
| 01 | [Maneuver Binding Canonical Path](01-maneuver-binding-canonical-path.md) | G4, G5 | maneuver 00 |
| 02 | [Maneuver Planning Boundary](02-maneuver-planning-boundary.md) | G6 | maneuver 01 |

Sessions are sequentially gated. Session 00 gates on the dynamics track
completing through session 06 (maneuver force seam). Sessions 01 and 02
are a single sequential chain within the maneuver track.

## Maneuver Relationship to Architecture Specs

- [maneuver.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/maneuver.md)
  is the primary target. Maneuver sessions 00-02 close gaps against sections
  B.2, B.3, C.1, C.2, C.3, D.3, and D.4.
- [dynamics.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/dynamics.md)
  defines `DynamicsBuilder` and `PreparedDynamics`. Maneuver session 00's
  `ManeuverCommand` model is shaped so that finite-thrust commands will lower
  into `DynamicsRequest.maneuver_forces` through the seam established in
  dynamics session 06.
- [propagation.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/propagation.md)
  defines `PropagationService` as the public orchestration boundary. Maneuver
  session 01 ensures maneuver plans flow through that boundary without
  binding-layer semantic intervention.
- [scenario.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/scenario.md)
  defines `ScenarioSpec` as the declarative owner of world context. Maneuver
  session 02 routes planning context resolution through `ScenarioSpec + Context`
  instead of Python-assembled dicts.

---

# Spacecraft Track

## Spacecraft Context

The 04-08 session set landed the core spacecraft architecture: native
`Spacecraft`, `PhysicalProperties`, `SpacecraftState`, `TimeTag`,
`FrameSpec`, `FrameSemantics`, `StateLayout`, and the typed request path
through `PropagationRequest` with `Spacecraft + SpacecraftState` composition.

The spacecraft *foundation* is solid. The ownership model is correct:

- `Spacecraft` is a validated configuration value object in native core
- `SpacecraftState` is a value object with Cartesian position/velocity, frame
  metadata, and time tag
- `ScenarioSpec.to_perturbation_configs(&spacecraft)` merges environmental
  model choices with vehicle coefficients
- `Context` is threaded into preparation, not stored on specs
- Identity (`name`) lives on `PySpacecraftSpec` in the binding layer, not on
  native `Spacecraft`
- CR3BP is handled through `FrameSemantics::RotatingNondimensional` +
  `TimeTag::Nondimensional` without a second state type

The gaps are domain-model enrichment: extended state representations,
subsystem specs, and the trajectory-to-state materializer that closes the
loop between propagation output and the `SpacecraftState` value object.

## Spacecraft Current-Branch State

These branch-specific facts shape the spacecraft plan:

- `SpacecraftState` in `native/core/src/spacecraft.rs` has only `position:
  [f64; 3]` and `velocity: [f64; 3]`. The spec calls for optional `mass_kg`,
  `attitude`, `angular_rate`, and `additional_state` fields
  ([spacecraft.md C.1](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/spacecraft.md)).
- `StateLayout` in `native/core/src/spacecraft.rs` has a single variant:
  `Translational6`. The spec calls for `TranslationalMass7`, `Variational42`,
  and future attitude layouts. Dynamics session 04 introduces
  `TranslationalState6` and session 05 introduces `VariationalState42` as
  `DynamicsState` types, but `StateLayout` on `SpacecraftState` has not been
  extended to match.
- `Spacecraft` in `native/core/src/spacecraft.rs` has only `pub physical:
  PhysicalProperties`. The spec calls for optional `propulsion:
  Option<PropulsionSpec>` and `payloads: Vec<PayloadSpec>`
  ([spacecraft.md C.1](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/spacecraft.md)).
- `Trajectory` in `native/core/src/trajectory/mod.rs` stores `states_flat`
  and `metadata.state_layout` but has no method that materializes a
  `SpacecraftState` from a time query. The trajectory spec calls for
  `Trajectory.state_at(t) -> SpacecraftState`
  ([trajectory.md B.2](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/trajectory.md)).
- `PySpacecraftState` in `native/python/src/types/scenario_spec.rs` is used
  as a request input transport. It is not used as a trajectory point-query
  result
  ([spacecraft.md D.2 item 1](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/spacecraft.md)).
- Python `Spacecraft` in `python/leibniz/api/spacecraft.py` owns
  `_instruments: dict[str, Instrument]`. There is no `PayloadSpec` in native
  core. Instruments exist only in Python.

## Spacecraft Gaps Against spacecraft.md

| # | Gap | Spec Reference | Severity |
| --- | --- | --- | --- |
| G1 | `SpacecraftState` missing optional fields (`mass_kg`, `attitude`, `angular_rate`, `additional_state`) | [spacecraft.md C.1](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/spacecraft.md) | Medium |
| G2 | `StateLayout` has only `Translational6`; missing `TranslationalMass7`, `Variational42` | [spacecraft.md C.1](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/spacecraft.md), [dynamics.md B.2](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/dynamics.md) | Medium |
| G3 | `Spacecraft` has no subsystem specs (`PropulsionSpec`, `PayloadSpec`) | [spacecraft.md C.1](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/spacecraft.md) | Low-Medium |
| G4 | No `Trajectory.state_at(t) -> SpacecraftState` materializer | [trajectory.md B.2](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/trajectory.md) | Medium |
| G5 | `PySpacecraftState` not used as trajectory point-query result | [spacecraft.md D.2 item 1](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/spacecraft.md), [trajectory.md B.2](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/trajectory.md) | Medium |
| G6 | Instruments/payloads exist only in Python, not in native core | [spacecraft.md C.6](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/spacecraft.md) | Low |

## Dependencies on Other Tracks

- **G1** and **G2** should land after dynamics session 05 (Variational Typed
  Unification), which introduces `VariationalState42`. The spacecraft
  `StateLayout` enum must stay aligned with the dynamics `DynamicsState`
  layouts.
- **G3** and **G6** have no cross-track dependencies and can proceed
  immediately.
- **G4** depends on spacecraft G1 and G2 (extended state must exist before
  the materializer can decode it).
- **G5** depends on spacecraft G4 (native materializer must exist before the
  binding can expose it).

## Spacecraft Session Sequence

| Session | Title | Gaps | Dependency |
| --- | --- | --- | --- |
| 00 | [Spacecraft Subsystem Specs](00-spacecraft-subsystem-specs.md) | G3, G6 | none |
| 01 | [Extended State Layout](01-spacecraft-extended-state-layout.md) | G1, G2 | dynamics 05 |
| 02 | [Trajectory State Materializer](02-spacecraft-trajectory-state-materializer.md) | G4 | spacecraft 01 |
| 03 | [Typed Point-Query Binding](03-spacecraft-typed-point-query-binding.md) | G5 | spacecraft 02 |

Session 00 is independent (subsystem specs). Sessions 01-03 form a
sequential chain gated on dynamics session 05.

## Spacecraft Relationship to Architecture Specs

- [spacecraft.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/spacecraft.md)
  is the primary target. Sessions 00-03 close gaps against sections C.1, C.5,
  C.6, C.7, D.1 items 1-2, and D.2 item 1.
- [trajectory.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/trajectory.md)
  defines `Trajectory.state_at(t) -> SpacecraftState` as the canonical
  point-query contract. Session 02 implements this. Session 03 exposes it
  through bindings, closing trajectory.md B.2 dependency steps 2-3.
- [dynamics.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/dynamics.md)
  defines `DynamicsState` and `StateLayout` in the dynamics layer. Session
  01 aligns the spacecraft `StateLayout` enum with the dynamics-layer
  variants so that trajectory metadata and spacecraft state agree on layout
  semantics.
- [propagation.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/propagation.md)
  owns `PropagationResponse`. Session 02 does not change
  `PropagationResponse`; it adds a materializer on `Trajectory` that
  consumers call on the response payload.

## Already Covered by Other Tracks

- **Binding-layer resampling**: covered by
  [02-propagation-output-ownership.md](02-propagation-output-ownership.md).
- **PropagationRequest redundant flat fields**: covered by
  [02-scenario-request-cleanup.md](02-scenario-request-cleanup.md).
- **Identity on PySpacecraftSpec**: correctly placed in binding layer per
  spacecraft.md C.2. No action needed.

---

# Trajectory Track

## Trajectory Context

The native `Trajectory` type in `native/core/src/trajectory/mod.rs` is
structurally sound: it carries the correct fields (`times`, `states_flat`,
`derivatives_flat`, `dim`, `frame`, `units`, `metadata: TrajectoryMetadata`),
implements interpolation with Hermite/linear fallback, supports bulk frame
conversion through `Context`-backed `FrameTransformService`, and serves as
the canonical payload on `PropagationResponse`.

Downstream consumption is well-established: `Trajectory` implements
`StateProvider` for access computation, supports local orbital frame
transforms (LVLH, VNB, RTN), and preserves metadata across resampling
and frame conversion.

The Python binding layer (`native/python/src/types/trajectory.rs`) wraps
`CoreTrajectory` with a thin facade exposing `sample_at`, `resample`,
`interpolate_at`, `to_frame`, `dimensionalize`, and projection getters
(`positions`, `velocities`).

The trajectory *foundation* is solid. The gaps are:

1. two divergent `StateLayout` enums with no single canonical source
2. frame conversion guards that check `dim` instead of `state_layout`
3. the Python binding constructor that infers `state_layout` from `dim`
4. no explicit out-of-bounds query policy documented or tested

The typed point-query gap (`Trajectory.state_at(t) -> SpacecraftState` and
`PySpacecraftState` as query result) is tracked by the spacecraft alignment
track sessions 02 and 03. This plan does not duplicate that work; it
establishes the trajectory-side prerequisites those sessions depend on.

## Trajectory Current-Branch State

These branch-specific facts shape the trajectory plan:

- `StateLayout` in `native/core/src/dynamics/context.rs` (line 17) has
  three variants: `Translational6`, `Variational42`, `Arbitrary`. This is
  the version used by `DynamicsContext`, `TrajectoryMetadata`, and all
  propagation output paths.
- `StateLayout` in `native/core/src/spacecraft.rs` (line 124) has one
  variant: `Translational6`. This is the version used by `SpacecraftState`.
  It is a separate enum definition with no relationship to the dynamics
  version.
- `Trajectory::transform_frame()`, `Trajectory::dimensionalize()`, and
  `Trajectory::transform_to_local_orbital()` all call `flat_to_states6()`
  which rejects `dim != 6`. They do not check `metadata.state_layout`. The
  spec says "trajectory consumers must branch on `StateLayout`, not on raw
  `dim` alone, when semantics matter"
  ([trajectory.md B.3](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/trajectory.md)).
- The Python binding `Trajectory::new()` constructor in
  `native/python/src/types/trajectory.rs` (lines 87-93) infers
  `state_layout` from `dim`:
  `if dim == 6 { Translational6 } else if dim == 42 { Variational42 } else { Arbitrary }`.
  This is the exact anti-pattern
  [trajectory.md B.3](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/trajectory.md)
  warns against.
- `Trajectory::sample_at()` interpolates the full flat buffer without
  branching on `state_layout`. For `Translational6` this is correct. For
  `Variational42` or future augmented states, blind interpolation of the
  STM block may produce physically meaningless results.
- Out-of-bounds clamping lives inside `resample_matrix()` /
  `hermite_resample_matrix()` in
  `native/core/src/numerics/interpolation.rs`. The behavior is correct but
  not documented as policy, not tested as a contract, and not referenced in
  the Python layer.
  [trajectory.md B.7](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/trajectory.md)
  says "Out-of-bounds behavior must be a native-core policy, not a Python
  accident."

## Trajectory Gaps Against trajectory.md

| # | Gap | Spec Reference | Severity |
| --- | --- | --- | --- |
| G1 | Two divergent `StateLayout` enums (`spacecraft.rs` vs `dynamics/context.rs`) | [trajectory.md B.3](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/trajectory.md), [dynamics.md B.2](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/dynamics.md) | High |
| G2 | Frame conversion guards check `dim`, not `state_layout` | [trajectory.md B.3, B.5](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/trajectory.md) | Medium |
| G3 | Interpolation does not branch on layout for augmented states | [trajectory.md B.4](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/trajectory.md) | Medium |
| G4 | Python binding infers `state_layout` from `dim` | [trajectory.md B.3](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/trajectory.md) | High |
| G5 | Out-of-bounds clamping is implicit, not explicit policy | [trajectory.md B.7](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/trajectory.md) | Low |

## Dependencies on Other Tracks

- **G1** must land before spacecraft session 01 (Extended State Layout),
  which extends `StateLayout` variants on `SpacecraftState`. The
  consolidation must happen first so both domains reference the same enum.
- **G2** and **G3** have no cross-track dependencies.
- **G4** has no cross-track dependencies but should land after G1 (so the
  binding references the consolidated enum).
- **G5** has no cross-track dependencies.
- Spacecraft session 02 (Trajectory State Materializer) depends on G1 and
  G2 being complete. The materializer must decode
  `states_flat + state_layout -> SpacecraftState`, which requires a single
  canonical `StateLayout` and layout-aware operations.

## Trajectory Session Sequence

| Session | Title | Gaps | Dependency |
| --- | --- | --- | --- |
| 00 | [Coverage Baseline](00-trajectory-coverage-baseline.md) | — | none |
| 01 | [StateLayout Consolidation](01-trajectory-state-layout-consolidation.md) | G1 | session 00 |
| 02 | [Layout-Aware Guards](02-trajectory-layout-aware-guards.md) | G2, G3 | session 01 |
| 03 | [Binding Layout Contract](03-trajectory-binding-layout-contract.md) | G4 | session 01 |
| 04 | [Out-of-Bounds Policy](04-trajectory-oob-policy.md) | G5 | session 00 |

Sessions 01, 02, and 03 form a sequential chain. Session 04 is independent
and gates only on the coverage baseline.

## Trajectory Relationship to Architecture Specs

- [trajectory.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/trajectory.md)
  is the primary target. Sessions 00-04 close gaps against sections B.3,
  B.4, B.5, and B.7.
- [dynamics.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/dynamics.md)
  defines `StateLayout` in the dynamics layer. Session 01 consolidates
  the two divergent enums so dynamics and trajectory agree on layout
  semantics.
- [spacecraft.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/spacecraft.md)
  defines `SpacecraftState` as the point-query result. The spacecraft
  alignment track sessions 02 and 03 implement the typed point-query
  chain (`Trajectory.state_at(t) -> SpacecraftState`, `PySpacecraftState`
  as query result). Those sessions depend on trajectory sessions 01 and 02
  from this plan.
- [propagation.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/propagation.md)
  owns `PropagationResponse`. This plan does not change
  `PropagationResponse`; it fixes the trajectory payload's internal layout
  contracts.

## Already Covered by Other Tracks

- **Typed point-query** (`Trajectory.state_at(t) -> SpacecraftState`):
  covered by spacecraft session 02.
- **`PySpacecraftState` as query result**: covered by spacecraft session 03.
- **`PropagationResponse` envelope**: already correct; no action needed.
- **Binding-layer resampling**: covered by
  [02-propagation-output-ownership.md](02-propagation-output-ownership.md).

---

# Composable Propulsion Migration

## Propulsion Migration Context

The spacecraft track session 00 landed a placeholder `PropulsionSpec` (three
scalar fields: `isp_s`, `thrust_n`, `fuel_mass_kg`) to reserve the
architectural seam for propulsion on `Spacecraft`. The dynamics track session
06 landed the `ManeuverForceSpec` seam on `DynamicsRequest` for future
finite-thrust composition.

These placeholders must now be replaced with a composable thruster model that:

1. models individual thrusters with body-frame mounting geometry
2. supports multiple thrusters per spacecraft
3. enables torque computation via moment-arm cross products for future
   attitude dynamics
4. provides fuel tank association and mass depletion
5. connects to the dynamics force path through the existing perturbation
   and maneuver-force seams

## Reference Library Survey

The design is informed by four reference libraries:

| Library | Thruster Model | Multi-Thruster | Torque (r x F) | Tank Association |
| --- | --- | --- | --- | --- |
| **Basilisk** | Per-thruster: position_b, direction_b, max_thrust, Isp | N thrusters on DynEffector | Yes, first-class + swirl torque | Mass depletion with blow-down |
| **GMAT** | Per-thruster: location[3], direction[3] on Hardware | Vec\<Thruster\> on Spacecraft | Fields exist, not computed | Multi-tank via mixRatio |
| **Orekit** | PropulsionModel trait: thrust vector + flow rate | Multiple Maneuver ForceModels | No body-frame torque | Flow rate as mass derivative |
| **Nyx** | Single Thruster(thrust_N, isp_s) per spacecraft | No multi-thruster | No | Single prop_mass on Spacecraft |

**Basilisk** is the primary model for body-frame mounting and attitude-coupled
torque. **Orekit** provides the best trait decomposition (propulsion model /
trigger / guidance separation). **GMAT** informs the tank-thruster association
pattern. **Nyx** informs the `GuidanceLaw` trait design.

## Cross-Track Session Map

The propulsion migration spans three tracks with the following new sessions:

### Spacecraft Track (new sessions 04-05)

| Session | Title | Purpose |
| --- | --- | --- |
| 04 | [Composable Thruster Model](04-spacecraft-composable-thruster-model.md) | Replace `PropulsionSpec` with `ThrusterSpec` + `FuelTank` + `PropulsionSystem` |
| 05 | [Propulsion Consumer Migration](05-spacecraft-propulsion-consumer-migration.md) | Update Python bindings, scenario validation, and all downstream consumers |

### Maneuver Track (new sessions 03-04)

| Session | Title | Purpose |
| --- | --- | --- |
| 03 | [Finite Burn Model](03-maneuver-finite-burn-model.md) | `GuidanceLaw` trait + `FiniteBurnSpec` + `ManeuverCommand::Finite` |
| 04 | [Finite Burn Segment Integration](04-maneuver-finite-burn-integration.md) | Wire finite burns into propagation segment loop with mass depletion |

### Dynamics Track (new session 07)

| Session | Title | Purpose |
| --- | --- | --- |
| 07 | [Thrust Effector](07-dynamics-thrust-effector.md) | `ThrustPerturbation` as dynamics force contributor + mass state integration |

## Dependency Graph

```text
Spacecraft 04 (Composable Thruster Model)
    │
    ├──→ Spacecraft 05 (Consumer Migration)
    │
    ├──→ Maneuver 03 (Finite Burn Model)
    │        │
    │        └──→ Maneuver 04 (Finite Burn Integration)
    │                  │
    │                  └──→ [requires Dynamics 07]
    │
    └──→ Dynamics 07 (Thrust Effector)
              │
              └──→ [requires Dynamics 06 ManeuverForceSpec seam]
```

**Execution order:**

1. **Spacecraft 04** — standalone, depends only on spacecraft 00
2. **Spacecraft 05** and **Maneuver 03** — parallel, both depend on spacecraft 04
3. **Dynamics 07** — depends on spacecraft 04 + dynamics 06
4. **Maneuver 04** — depends on maneuver 03 + dynamics 07

Spacecraft 05 (consumer migration) and Maneuver 03 (type contracts) can
proceed in parallel once Spacecraft 04 lands. Dynamics 07 and Maneuver 03
can also proceed in parallel. Maneuver 04 is the integration session that
requires all preceding sessions.

## Updated Spacecraft Session Table

| Session | Title | Gaps | Dependency |
| --- | --- | --- | --- |
| 00 | [Spacecraft Subsystem Specs](00-spacecraft-subsystem-specs.md) | G3, G6 | none |
| 01 | [Extended State Layout](01-spacecraft-extended-state-layout.md) | G1, G2 | dynamics 05 |
| 02 | [Trajectory State Materializer](02-spacecraft-trajectory-state-materializer.md) | G4 | spacecraft 01 |
| 03 | [Typed Point-Query Binding](03-spacecraft-typed-point-query-binding.md) | G5 | spacecraft 02 |
| 04 | [Composable Thruster Model](04-spacecraft-composable-thruster-model.md) | propulsion | spacecraft 00 |
| 05 | [Propulsion Consumer Migration](05-spacecraft-propulsion-consumer-migration.md) | propulsion | spacecraft 04 |

Sessions 04-05 form a sequential chain independent of sessions 01-03.

## Updated Maneuver Session Table

| Session | Title | Gaps | Dependency |
| --- | --- | --- | --- |
| 00 | [Maneuver Command Model](00-maneuver-command-model.md) | G1, G2, G3 | dynamics 06 |
| 01 | [Maneuver Binding Canonical Path](01-maneuver-binding-canonical-path.md) | G4, G5 | maneuver 00 |
| 02 | [Maneuver Planning Boundary](02-maneuver-planning-boundary.md) | G6 | maneuver 01 |
| 03 | [Finite Burn Model](03-maneuver-finite-burn-model.md) | finite-thrust types | maneuver 00, spacecraft 04 |
| 04 | [Finite Burn Segment Integration](04-maneuver-finite-burn-integration.md) | finite-thrust execution | maneuver 03, dynamics 07 |

Sessions 03-04 branch from maneuver 00 and form a new sequential chain.

## Updated Dynamics Session Table

| Session | Title | Concern |
| --- | --- | --- |
| 00 | Coverage Baseline | test gates before structural changes |
| 01 | Naming and Structural Alignment | rename `DynamicsService`, compose `PreparedDynamics` |
| 02 | Canonical Dynamics Path | route all dynamics through `DynamicsBuilder::prepare()` |
| 03 | Declarative Type Unification | single declarative entry via `DynamicsSpec` |
| 04 | Typed State Contracts | `DynamicsState` + `TypedDynamics` traits |
| 05 | Variational Typed Unification | connect `VariationalDynamics` to typed state system |
| 06 | Maneuver Force Seam | `ManeuverForceSpec` on `DynamicsRequest` |
| 07 | [Thrust Effector](07-dynamics-thrust-effector.md) | `ThrustPerturbation` + mass state integration |

Session 07 gates on sessions 06 (ManeuverForceSpec seam) and spacecraft 04
(PropulsionSystem types).

## Future: Attitude Dynamics (Phase 5, not in this plan)

The composable thruster model is explicitly designed to support attitude
dynamics as a future additive change:

- `ThrusterSpec::torque_b()` already computes the moment arm cross product
- `PropulsionSystem::total_torque_b()` sums torques from all thrusters
- `StateLayout` can be extended with attitude variants (`[r, v, q, omega]`)
- `PhysicalProperties` can be extended with `inertia_tensor: [[f64; 3]; 3]`
- `ThrustPerturbation` can expand to return both force and torque

No current session needs to change for this. It is purely additive work
gated on a future attitude dynamics track.
