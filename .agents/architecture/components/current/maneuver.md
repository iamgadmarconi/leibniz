# Maneuver — Current State

## Overview

ManeuverPlan is a validated command list consumed by both planning and propagation.
Planning decomposes declarative objectives into concrete burns via recipes.
Propagation executes the plan and returns a ManeuverExecutionReport.
Planning accepts a candidate only after canonical propagation has rebuilt its
step states and proven that every command executed and every requested
postcondition holds; candidate assembly alone never claims convergence.
Finite guidance produces one fallible, validated GuidanceCommand per evaluation;
mass-bearing propagation derives thrust acceleration and mass flow from that same
command so neither channel can clamp, suppress, or independently resample it.

## Native Core

### Source Files

- `native/core/src/dynamics/maneuvers/mod.rs`
- `native/core/src/dynamics/maneuvers/types.rs`
- `native/core/src/dynamics/maneuvers/guidance.rs`
- `native/core/src/dynamics/maneuvers/primer.rs`
- `native/core/src/dynamics/maneuvers/event_conditions.rs`
- `native/core/src/dynamics/maneuvers/segment.rs`
- `native/core/src/dynamics/maneuvers/event_search.rs`
- `native/core/src/dynamics/integrators/mod.rs`
- `native/core/src/dynamics/propagation/event_dispatch.rs`
- `native/core/src/dynamics/rpo/events.rs`
- `native/core/src/mission/objectives/mod.rs`
- `native/core/src/mission/objectives/types.rs`
- `native/core/src/mission/objectives/request.rs`
- `native/core/src/mission/objectives/service.rs`
- `native/core/src/mission/objectives/planner.rs`
- `native/core/src/mission/objectives/problems/transfer/mod.rs`
- `native/core/src/mission/objectives/problems/transfer/burns.rs`
- `native/core/src/mission/objectives/problems/transfer/capture.rs`
- `native/core/src/mission/recipes/mod.rs`
- `native/core/src/mission/recipes/types.rs`
- `native/core/src/mission/recipes/registry.rs`
- `native/core/src/dynamics/propagation/request.rs`
- `native/core/src/dynamics/propagation/service.rs`

### Public Types
| Type | Location | Description |
|------|----------|-------------|
| ManeuverPlan | native/core/src/dynamics/maneuvers/types.rs:380 | Validated sequence of maneuver commands |
| ManeuverCommand | native/core/src/dynamics/maneuvers/types.rs:324 | Impulsive or Finite burn command |
| ImpulsiveBurnSpec | native/core/src/dynamics/maneuvers/types.rs:235 | Single impulsive burn with trigger, dv, frame |
| FiniteBurnSpec | native/core/src/dynamics/maneuvers/types.rs:304 | Continuous thrust burn with guidance law |
| BurnTrigger | native/core/src/dynamics/maneuvers/types.rs:180 | Epoch or Event trigger for a burn |
| EventTrigger | native/core/src/dynamics/maneuvers/types.rs:166 | Event condition, occurrence, window, offset |
| EventCondition | native/core/src/dynamics/maneuvers/types.rs:77 | Orbital event type (periapsis, apoapsis, etc.) |
| BurnFrame | native/core/src/dynamics/maneuvers/types.rs:16 | Frame basis: Inertial, Lvlh, Vnb |
| FrameReference | native/core/src/dynamics/maneuvers/types.rs:200 | Basis + origin for a burn's dv vector |
| FrameOriginRef | native/core/src/dynamics/maneuvers/types.rs:189 | IntegrationOrigin, CentralBody, or Body(name) |
| FiniteBurnDuration | native/core/src/dynamics/maneuvers/types.rs:297 | FixedSeconds, UntilEvent, UntilDepletion |
| EventBodyRef | native/core/src/dynamics/maneuvers/types.rs:53 | Body reference by index or name |
| CrossingDirection | native/core/src/dynamics/maneuvers/types.rs:32 | Either, Ascending, Descending |
| GuidanceCommand | native/core/src/dynamics/maneuvers/guidance.rs:23 | Validated unit direction and throttle evaluated atomically |
| GuidanceLaw | native/core/src/dynamics/maneuvers/guidance.rs:68 | Fallible finite-burn guidance strategy |
| SharedGuidanceLaw | native/core/src/dynamics/maneuvers/guidance.rs:92 | Arc\<dyn GuidanceLaw\> |
| FixedGuidance | native/core/src/dynamics/maneuvers/guidance.rs:97 | Valid-by-construction constant command |
| VelocityAlignedGuidance | native/core/src/dynamics/maneuvers/guidance.rs:127 | Validated throttle with fallible velocity alignment |
| PrimerAnalysisSpec | native/core/src/dynamics/maneuvers/primer.rs:42 | Config for primer vector analysis |
| PrimerSample | native/core/src/dynamics/maneuvers/primer.rs:59 | Primer state at a single time instant |
| PrimerAnalysisResult | native/core/src/dynamics/maneuvers/primer.rs:110 | Full primer analysis output |
| PrimerViolation | native/core/src/dynamics/maneuvers/primer.rs:89 | Detected Lawden optimality violation |
| PrimerOptimizationSpec | native/core/src/dynamics/maneuvers/primer.rs:123 | Config for iterative primer improvement |
| PrimerOptimizationResult | native/core/src/dynamics/maneuvers/primer.rs:138 | Improved plan + analysis from primer |
| ManeuverObjective | native/core/src/mission/objectives/types.rs:178 | Declarative objective enum (30 variants) |
| ObjectiveConstraints | native/core/src/mission/objectives/types.rs:653 | Max burns, dv, time window, burn timing |
| SolverStrategy | native/core/src/mission/objectives/types.rs:686 | Auto, Analytical, Local, Global, Hybrid |
| PlanningResult | native/core/src/mission/objectives/types.rs:821 | Plan + PlanningReport |
| PlanningReport | native/core/src/mission/objectives/types.rs:809 | Convergence, recipe, steps, diagnostics |
| StepResult | native/core/src/mission/objectives/types.rs:754 | Single recipe step output |
| TransferMetadata | native/core/src/mission/objectives/types.rs:717 | C3, DLA, RLA, v-inf, B-plane data |
| BPlaneInfo | native/core/src/mission/objectives/types.rs:741 | B-plane coordinates for transfers |
| PlanningRequest | native/core/src/mission/objectives/request.rs:15 | Typed request boundary for planning |
| PlanningService | native/core/src/mission/objectives/service.rs:36 | Public planning service entry point |
| RecipeStep | native/core/src/mission/recipes/types.rs:48 | A single step in a recipe decomposition |
| StepKind | native/core/src/mission/recipes/types.rs:88 | What a step asks the planner to do |
| RecipeInfo | native/core/src/mission/recipes/types.rs:198 | Name, description, score for a recipe |
| PropagationRequest | native/core/src/dynamics/propagation/request.rs:79 | Propagation input with optional plan |
| PropagationResponse | native/core/src/dynamics/propagation/service.rs:84 | Trajectory, event, maneuver report |
| ManeuverExecutionReport | native/core/src/dynamics/propagation/service.rs:78 | Outcomes, total dv, unresolved count |
| ManeuverOutcome | native/core/src/dynamics/propagation/service.rs:65 | Per-command execution record |
| PropagationService | native/core/src/dynamics/propagation/service.rs:620 | Propagation execution entry point |

### Public API
| Function / Method | Location | Description |
|--------------------|----------|-------------|
| ManeuverPlan::new | native/core/src/dynamics/maneuvers/types.rs:385 | Validate and create a plan |
| ManeuverPlan::commands | native/core/src/dynamics/maneuvers/types.rs:397 | Borrow the command slice |
| ManeuverPlan::impulsive_burns | native/core/src/dynamics/maneuvers/types.rs:401 | Iterator over impulsive burns |
| ManeuverPlan::len | native/core/src/dynamics/maneuvers/types.rs:393 | Number of commands |
| ManeuverPlan::is_empty | native/core/src/dynamics/maneuvers/types.rs:389 | True if no commands |
| ImpulsiveBurnSpec::new | native/core/src/dynamics/maneuvers/types.rs:246 | Epoch-triggered burn constructor |
| ImpulsiveBurnSpec::with_frame | native/core/src/dynamics/maneuvers/types.rs:255 | Epoch-triggered burn with frame |
| ImpulsiveBurnSpec::event_triggered | native/core/src/dynamics/maneuvers/types.rs:264 | Event-triggered burn constructor |
| ImpulsiveBurnSpec::epoch | native/core/src/dynamics/maneuvers/types.rs:273 | Explicit epoch for epoch triggers |
| ImpulsiveBurnSpec::magnitude | native/core/src/dynamics/maneuvers/types.rs:281 | Delta-V magnitude (km/s) |
| GuidanceCommand::new | native/core/src/dynamics/maneuvers/guidance.rs:30 | Validate and canonicalize direction and throttle together |
| FixedGuidance::new | native/core/src/dynamics/maneuvers/guidance.rs:104 | Build validated constant finite-burn guidance |
| VelocityAlignedGuidance::new | native/core/src/dynamics/maneuvers/guidance.rs:133 | Build velocity-aligned guidance with a validated throttle |
| GuidanceLaw::evaluate | native/core/src/dynamics/maneuvers/guidance.rs:78 | Fallibly evaluate one atomic GuidanceCommand |
| PlanningRequest::from_scenario_spec_with_spacecraft_state | native/core/src/mission/objectives/request.rs:50 | Build a planning request |
| PlanningService::prepare | native/core/src/mission/objectives/service.rs:40 | Resolve environment, build context |
| PlanningService::plan | native/core/src/mission/objectives/service.rs:122 | Execute planning on a request |
| PlanningService::list_available_recipes | native/core/src/mission/objectives/service.rs:126 | List applicable recipes for a request |
| PropagationRequest::new | native/core/src/dynamics/propagation/request.rs:88 | Build request without maneuver plan |
| PropagationRequest::with_plan | native/core/src/dynamics/propagation/request.rs:103 | Attach a maneuver plan to a request |
| PropagationRequest::from_scenario_spec_with_spacecraft_state | native/core/src/dynamics/propagation/request.rs:231 | Full request constructor |
| PropagationRequest::maneuver_plan | native/core/src/dynamics/propagation/request.rs:120 | Borrow the attached plan |
| PropagationService::propagate | native/core/src/dynamics/propagation/service.rs:623 | Run propagation with plan execution |

### Internal Types
| Type | Location | Description |
|------|----------|-------------|
| PreparedPlanningContext | native/core/src/mission/objectives/types.rs:358 | Resolved state, mu, dynamics, bodies |
| ObjectivePlanner | native/core/src/mission/objectives/service.rs:494 | Recipe-driven planning coordinator |
| RecipeRegistry | native/core/src/mission/recipes/registry.rs:24 | Built-in recipe store and matcher |
| Recipe (trait) | native/core/src/mission/recipes/types.rs:21 | Interface for objective decomposition |
| CoastUntil | native/core/src/mission/recipes/types.rs:167 | Event, Duration, or Epoch coast target |
| ScanVariable | native/core/src/mission/recipes/types.rs:179 | DepartureEpoch, ArrivalEpoch, TimeOfFlight |
| RefinedEventHit | native/core/src/dynamics/integrators/mod.rs | Valid-by-construction refined epoch, exact finite state, edge, and switching value |
| SegmentResult | native/core/src/dynamics/maneuvers/segment.rs:14 | Propagation segment output with one optional RefinedEventHit |
| PreparedFrameResolver | native/core/src/dynamics/maneuvers/event_conditions.rs:106 | Fixed, Body, or Dominant origin |
| PreparedEventCondition | native/core/src/dynamics/maneuvers/event_conditions.rs:123 | Resolved event condition for runtime |
| PreparedBodyStateSource | native/core/src/dynamics/maneuvers/event_conditions.rs:16 | Ephemeris-backed body state provider |
| BuiltEventFn | native/core/src/dynamics/maneuvers/event_conditions.rs:10 | Fallible event function + direction |

### Planning Geometry Invariants

- VNB maneuver construction requires a finite non-zero velocity and angular momentum. Undefined radial-state geometry is an error; planning never substitutes inertial +X or +Z axes.
- Escape C3 is finite and nonnegative. A supplied outbound asymptote is finite, non-zero, and compatible with the fixed periapsis position and requested hyperbola; only an absent asymptote selects tangential escape.
- Capture arrival metadata is all-or-error. B-plane coordinates and incoming v-infinity come from the same B-plane solution, and composite capture plans preserve that metadata.

### Validated Objective and Solver Authority

- `ManeuverObjective`, `ObjectiveConstraints`, and their nested value descriptions are validated at the `PlanningRequest` and `ObjectivePlanner` executable boundaries. Raw public enum and struct syntax is descriptive input, not an executable planning value; every core, config, and Python entry point delegates to the same core validation methods before recipe selection or solver execution.
- A planning candidate is an uncommitted unit of work. Canonical plan replay threads the actual state and epoch through every reported step, requires an execution outcome for every command, recomputes delta-v, and only then marks the complete `PlanningResult` converged. The top-level plan and the concatenated step plans must be identical.
- N-body objective models come only from the prepared `PlanningContext` and its resolved environment. No objective helper may intersect, cap, or regrid raw ephemeris tables into an alternate model with a different coverage policy.
- Canonical replay, element solving, and primer refinement share one planning propagation adapter. It rebases absolute planning epochs and maneuver triggers through the canonical time-axis policy onto the prepared model's scenario-relative clock, revalidates the executable plan, and restores fixed epochs only when returning an accepted public plan. Registered-model analysis is never called directly on an absolute planning grid.
- Objective limits are acceptance postconditions when a recipe cannot encode them directly. Burn count, total delta-v, objective time window, and burn timing either hold for the replayed whole result or reject it; commands are never truncated and stale report or final-state projections are never returned.
- An absent `WaitFor` event is an explicit unsatisfied objective and terminates sequence planning. Occurrence zero is invalid input; it is never normalized into the first occurrence.
- Requested primer refinement is all-or-error. Model construction, propagation, primer analysis, optimization, and final replay failures retain their stage provenance. An accepted replacement rebuilds the plan, steps, diagnostics, convergence, and final state together.
- Element targeting accepts only a successful solver termination with the exact finite decision and residual cardinalities, residuals within SQP tolerance, execution of every decision burn, and replayed target residuals within the same tolerance. Penalty values and initial-state substitution cannot become successful output.
- Period-dependent planning uses one fallible elliptic-period contract. Non-finite, hyperbolic, and parabolic initial geometry and nonpositive derived phasing periods fail before solver setup or recipe command construction.
- Element targeting selects one representation for the whole request. Classical and equinoctial targets cannot be mixed, and singular classical fields are never filtered away: the complete requested final geometry is either meaningful and preserved or rejected before recipe selection.
- Burn location is executable state, not recipe metadata. Apsis-changing recipes first coast to the required opposite apsis, circularization selects and reaches its declared apsis, and plane matching reaches the target plane's validated intersection before applying the burn.
- Gauss variational-equation seeds are fallible optimizer hints. Undefined bases, invalid sensitivities, and unreachable anomaly geometry propagate as errors instead of conventional axes or zero-duration coasts; absence is reserved for objectives with no applicable analytical seed.
- Recipe discovery and execution share one availability contract. A recipe is listed only when `ObjectivePlanner` can execute every emitted step; MGA is therefore exposed through the transfer service, not as a planner recipe with an unimplemented step.
- Recipe vocabulary is executable by construction. `RecipeStep` carries only an executable kind; unread labels/per-step constraints, unconstructible analytical-plane-change/scan variants, and the successful empty Scan arm are absent. Global `ObjectiveConstraints` remains the one planning-acceptance constraint authority.
- A physical planning or Cartesian-propagation request has one epoch policy. Ephemeris time must equal the scenario epoch, `RelativeSeconds(0)` denotes that scenario epoch, non-zero relative offsets are rejected when a scenario is present, and nondimensional time is rejected for physical-seconds operations.
- `SolverStrategy::Analytical` is a capability contract. The planner's `ensure_solver_supported` boundary rejects element targeting, optimizer-backed capture, and multiple-gravity-assist objectives before execution instead of silently selecting SQP or another numerical solver.
- Maneuver optimization has one executable authority: mission objective planning plus Canonical Plan Replay. The former callerless `dynamics/maneuvers/optimizer.rs` prototype is absent; a second optimizer may be introduced only with a concrete public contract, full solver-result validation, and canonical replay.
- Classical transfer construction has the same authority boundary. The callerless canonical-XY Hohmann, bi-elliptic, plane-change, and two-impulse helpers are absent; mission objective solvers construct burns from the prepared state, frame, dynamics, and environment before Canonical Plan Replay.

## Fallible QP/SQP Subproblem Authority (O01)

The dense active-set QP is a fallible subproblem, not a best-effort step
generator. Before matrix indexing or allocation it validates exact Hessian,
Jacobian, constraint, point, and bound cardinality; finite numeric inputs;
ordered bounds; symmetry; and positive definiteness. KKT systems are solved
without zero-vector fallback, and singular/rank-deficient systems are typed
errors.

An accepted QP has converged its active set and passed explicit equality,
inequality, stationarity, and multiplier-sign residual checks. `QpSolution`
therefore represents success only; failure is `QpError`. SQP terminates with
`NumericalFailure` when its subproblem fails and never substitutes a zero step
or absent multiplier.

### Source Files

- `native/core/src/math/optimization/qp.rs` — validated fallible active-set QP,
  KKT solve, and final primal/dual residual oracle
- `native/core/src/math/optimization/sqp.rs` — authoritative propagation of QP
  failure into nonlinear-solver termination

### Validation Rules

- QP dimensions and all finite-domain values are validated before indexing.
- Lower/upper bounds are ordered and permit only the appropriate signed
  infinity for an open side.
- The Hessian is finite, symmetric, and positive definite.
- Singular KKT systems, active-set exhaustion, infeasibility, non-finite
  output, or excessive primal/dual residuals are errors.
- SQP consumes steps and exact-cardinality multipliers only from a successful
  QP result.

## Selected Encounter and Transfer Replay Authority (T02 / LNZ-H052-LNZ-H054)

Body-transfer selection produces one `SelectedEncounter`: the exact departure
epoch paired with one invariant-bearing `EncounterTarget`. Departure epoch,
arrival epoch, time of flight, authoritative body state, encounter handoff,
and rendezvous or hyperbolic geometry are projections of those values. Recipe
expansion does not independently recompute a Hohmann time of flight or target
state after selecting a scan result.

A hyperbolic `EncounterTarget` binds the required body identity, periapsis,
B-plane, arrival asymptote, body state, and handoff state. Flyby and orbit
insertion therefore target physical periapsis geometry rather than the body
center. Orbit insertion passes the same target from Lambert transfer into
capture, and capture requires that body identity and exact handoff rather than
falling back to generic element targeting.

The planner canonically replays each candidate step before threading its state
and epoch to the next step. An impulsive maneuver at a propagation endpoint
records its post-burn state, so an arrival-match or capture command -- not a
pre-burn trajectory sample -- owns the accepted final state.

### Source Files

- `native/core/src/mission/objectives/types.rs` -- `EncounterTarget` and
  `SelectedEncounter` invariants
- `native/core/src/dynamics/transfers/scan.rs` -- exact selected body-transfer
  epochs, target state, and inbound asymptote
- `native/core/src/mission/recipes/body.rs` -- physical body encounter recipe
  construction
- `native/core/src/mission/objectives/problems/transfer/lambert.rs` -- exact
  transfer execution and arrival matching
- `native/core/src/mission/objectives/planner.rs` -- per-step canonical replay
  and capture handoff enforcement
- `native/core/src/dynamics/propagation/service.rs` -- post-impulse endpoint
  state authority

### Validation Rules

- Transfer planning preserves the selected departure and arrival epochs and
  exact target-body state without a second time-of-flight calculation.
- One encounter target governs flyby periapsis, B-plane, asymptote, capture
  body, encounter epoch, and transfer-to-capture handoff.
- A replayed Lambert plan includes the arrival-matching impulse and reproduces
  its final state through independent canonical propagation.
- Capture without a body identity or without the selected encounter handoff is
  invalid.

## Complete Event-Hit Authority (P07 / LNZ-H060)

An event is successful only when one `RefinedEventHit` binds its finite refined
epoch to the exact-dimension finite state evaluated there, together with the
crossing edge and finite switching-function value. `IntegrationResult`,
`SegmentResult`, propagation responses, event dispatch, coast recording,
mission adapters, and Python projections expose views of that one value rather
than independently optional metadata.

Event conditions and frame-origin resolution are fallible before state
indexing. Provider-supplied velocity remains authoritative, and absent body or
frame state is never replaced by a zero origin. A detected bracket that cannot
be refined is an integration error with bracket provenance; the target time,
final trajectory state, bracket endpoint, empty state, or non-finite sentinel
cannot stand in for the missing crossing. RPO margin bisection likewise returns
success only after root or interval tolerance convergence.

### Source Files

- `native/core/src/dynamics/integrators/mod.rs` -- validated atomic event-hit
  value and read-only result projections
- `native/core/src/dynamics/integrators/adaptive.rs` -- adaptive-integrator hit
  construction
- `native/core/src/dynamics/integrators/fixed.rs` -- fixed-step hit construction
- `native/core/src/dynamics/integrators/symplectic.rs` -- symplectic hit
  construction
- `native/core/src/dynamics/maneuvers/event_conditions.rs` -- fallible event
  evaluation and authoritative frame/body state
- `native/core/src/dynamics/maneuvers/event_search.rs` -- occurrence search
  without missing-metadata substitution
- `native/core/src/dynamics/propagation/finite_burn.rs` -- request-deadline
  authority for fixed, until-event, and until-depletion burns
- `native/core/src/dynamics/propagation/event_dispatch.rs` -- validated
  crossing refinement and dispatch
- `native/core/src/dynamics/propagation/service.rs` -- coast and event-record
  consumption
- `native/core/src/dynamics/rpo/events.rs` -- convergence-only RPO margin
  bisection

### Validation Rules

- A hit epoch, switching value, and every state component are finite; state
  cardinality equals the integrated dynamics dimension exactly.
- Event metadata is atomic: there is no state in which a hit flag exists
  without its refined epoch and state, or vice versa.
- Non-finite switching functions, invalid states, unresolved origins, invalid
  brackets, refinement exhaustion, and missing refined metadata are typed
  errors.
- Consumers record or dispatch only the validated hit. They never substitute
  target time, final state, an endpoint, an empty vector, zero origin, or a
  non-finite sentinel.
- A finite burn whose event or depletion condition is absent remains a valid
  partial execution only through the request deadline. It reports incomplete,
  never a fabricated completion at an arbitrary search horizon.
- RPO bisection reports a crossing only after value or interval tolerance is
  satisfied; exhausting its iteration budget is an error.

## Bindings (PyO3)

### Source Files

- `native/bindings/src/types/mission/maneuver_plan.rs`
- `native/bindings/src/types/mission/maneuver_command.rs`
- `native/bindings/src/types/mission/objectives.rs`
- `native/bindings/src/modules/mission/objectives.rs`

### Types
| Binding Type | Location | Maps To |
|--------------|----------|---------|
| PyManeuverPlan | native/bindings/src/types/mission/maneuver_plan.rs:8 | ManeuverPlan |
| PyManeuverCommand | native/bindings/src/types/mission/maneuver_command.rs:15 | ManeuverCommand |
| PyPlanningResult | native/bindings/src/types/mission/objectives.rs:451 | PlanningResult |
| PlanningReport | native/bindings/src/types/mission/objectives.rs:347 | PlanningReport |
| PlanningStepResult | native/bindings/src/types/mission/objectives.rs:19 | StepResult |
| PlanningTransferMetadata | native/bindings/src/types/mission/objectives.rs:159 | TransferMetadata |
| PlanningBPlaneInfo | native/bindings/src/types/mission/objectives.rs:107 | BPlaneInfo |
| PlanningDiagnostics | native/bindings/src/types/mission/objectives.rs:259 | SolverDiagnostics |
| PlanningElementTarget | native/bindings/src/types/mission/objectives.rs:311 | ElementTarget |

### Exports
| Function | Location | Description |
|----------|----------|-------------|
| plan_objective | native/bindings/src/modules/mission/objectives.rs:38 | Solve objective via PlanningService::plan |
| list_available_recipes | native/bindings/src/modules/mission/objectives.rs:83 | List recipes for an objective |
| register | native/bindings/src/modules/mission/objectives.rs:121 | Register both functions on the module |
| PyManeuverPlan::new | native/bindings/src/types/mission/maneuver_plan.rs:16 | Construct from PyManeuverCommand list |
| PyManeuverCommand::impulsive | native/bindings/src/types/mission/maneuver_command.rs:31 | Build impulsive command |
| PyManeuverCommand::finite | native/bindings/src/types/mission/maneuver_command.rs:52 | Build finite command |

## Python API

### Source Files

- `python/src/leibniz/api/mission/planner.py`

### Classes & Methods
| Class.method | Location | Description |
|--------------|----------|-------------|
| EventTrigger | python/src/leibniz/api/mission/planner.py:52 | Event-trigger wrapper with factory methods |
| EventTrigger.periapsis | python/src/leibniz/api/mission/planner.py:69 | Periapsis event trigger |
| EventTrigger.apoapsis | python/src/leibniz/api/mission/planner.py:85 | Apoapsis event trigger |
| EventTrigger.ascending_node | python/src/leibniz/api/mission/planner.py:101 | Ascending node event trigger |
| EventTrigger.descending_node | python/src/leibniz/api/mission/planner.py:117 | Descending node event trigger |
| EventTrigger.true_anomaly | python/src/leibniz/api/mission/planner.py:133 | True anomaly crossing trigger |
| EventTrigger.radius | python/src/leibniz/api/mission/planner.py:151 | Radius crossing trigger |
| EventTrigger.closest_approach | python/src/leibniz/api/mission/planner.py:171 | Closest approach to body |
| EventTrigger.soi_entry | python/src/leibniz/api/mission/planner.py:189 | SOI entry trigger |
| EventTrigger.soi_exit | python/src/leibniz/api/mission/planner.py:207 | SOI exit trigger |
| EventTrigger.eclipse_entry | python/src/leibniz/api/mission/planner.py:225 | Eclipse entry trigger |
| EventTrigger.eclipse_exit | python/src/leibniz/api/mission/planner.py:244 | Eclipse exit trigger |
| BurnTrigger | python/src/leibniz/api/mission/planner.py:268 | Epoch or event burn trigger |
| BurnTrigger.epoch | python/src/leibniz/api/mission/planner.py:289 | Fixed-epoch trigger |
| BurnTrigger.event | python/src/leibniz/api/mission/planner.py:293 | Event-based trigger |
| ImpulsiveBurn | python/src/leibniz/api/mission/planner.py:303 | Impulsive burn with dv, frame, trigger |
| ManeuverCommand | python/src/leibniz/api/mission/planner.py:339 | Command wrapper with factory methods |
| ManeuverCommand.impulsive | python/src/leibniz/api/mission/planner.py:360 | Build impulsive command |
| ManeuverCommand.finite | python/src/leibniz/api/mission/planner.py:369 | Build finite command |
| ManeuverPlan | python/src/leibniz/api/mission/planner.py:413 | Executable plan wrapper |
| ManeuverPlan.command_count | python/src/leibniz/api/mission/planner.py:430 | Number of commands |
| ManeuverPlan.commands | python/src/leibniz/api/mission/planner.py:434 | List of ManeuverCommand wrappers |
| RecipeInfo | python/src/leibniz/api/mission/planner.py:407 | Dataclass: name, description, score |
| StepResult | python/src/leibniz/api/mission/planner.py:448 | Wrapper over native step result |
| PlanningReport | python/src/leibniz/api/mission/planner.py:493 | Wrapper over native planning report |
| PlanningResult | python/src/leibniz/api/mission/planner.py:538 | Wrapper over native planning result |
| PlanningResult.plan | python/src/leibniz/api/mission/planner.py:549 | The canonical ManeuverPlan |
| PlanningResult.report | python/src/leibniz/api/mission/planner.py:553 | The PlanningReport |
| Planner | python/src/leibniz/api/mission/planner.py:591 | Stateful planner for objectives |
| Planner.add_impulsive_burn | python/src/leibniz/api/mission/planner.py:619 | Append an impulsive burn command |
| Planner.add_finite_burn | python/src/leibniz/api/mission/planner.py:654 | Append a finite burn command |
| Planner.add_command | python/src/leibniz/api/mission/planner.py:695 | Append a pre-built command |
| Planner.add_objective | python/src/leibniz/api/mission/planner.py:706 | Add a ManeuverObjective |
| Planner.set_constraints | python/src/leibniz/api/mission/planner.py:713 | Set ObjectiveConstraints |
| Planner.solve | python/src/leibniz/api/mission/planner.py:744 | Execute planning, return PlanningResult |
| Planner.list_recipes | python/src/leibniz/api/mission/planner.py:777 | List applicable recipes |
| Planner.maneuver_plan | python/src/leibniz/api/mission/planner.py:604 | Build ManeuverPlan from added commands |

## Validation Rules

- Impulsive delta-v must be all-finite.
- Epoch triggers must be finite and non-negative.
- Event triggers require occurrence >= 1.
- Event windows must be finite with end > start.
- Named event bodies and frame-origin bodies must be non-empty.
- Finite burns require at least one thruster throttle entry.
- Finite throttles must be finite and in [0.0, 1.0].
- At least one finite-burn thruster throttle must be positive; an all-zero force declaration is invalid.
- Built-in guidance constructors reject zero or non-finite directions and throttles outside [0.0, 1.0].
- Every guidance evaluation returns one GuidanceCommand or an error. Missing, zero, or non-finite velocity is never replaced by a zero direction.
- Orbital events use one `PreparedOrbitalEventFrame` that binds body identity,
  ephemeris origin, and gravitational parameter at preparation. That frame is
  immutable for the complete coarse search and root refinement; entry into a
  different SOI cannot switch geometry or GM mid-search.
- Bare orbital events and `OrbitalEventFrameRef::CentralBody` require the
  environment's explicitly declared central-body identity. A sole registered
  body is never inferred as central; `Body(name)` remains the explicit way to
  bind any prepared body.
- Apsis, node, anomaly, radius, plane, closest-approach, and SOI evaluation
  rejects undefined relative radius, angular momentum, GM, or coincident
  geometry. Undefined geometry is an error and can never be a zero-valued root.
- Event frame-origin, closest-approach, sphere-of-influence, and eclipse evaluation propagates ephemeris coverage and velocity-support errors through both coarse search and root refinement. It never substitutes a fallback body, clamped endpoint, or zero velocity.
- Prepared maneuver events preserve the canonical typed `CrossingDirection`
  through coarse crossing detection. They convert to the integrator's numeric
  wire code only when constructing validated `EventOptions`; no catch-all
  negative-direction fallback remains.
- Mass-bearing thrust evaluates force and mass flow from the same GuidanceCommand. Guidance, propulsion, force, and mass-flow failures escape the composed dynamics and integrator without a successful trajectory result.
- Fixed durations must be positive and finite.
- Fixed, until-event, and until-depletion execution never advances beyond the
  request deadline. Deadline-truncated burns are `Incomplete`; provider or
  numeric failure remains an error.
- Command epochs must be monotonically non-decreasing.
- Deterministic finite segments must not overlap later fixed-epoch commands.
- `ObjectiveConstraints::max_burns` is in `1..=32`. Element targeting checks
  burn count, target count, decision dimension, and strategy-specific solver
  work before constructing vectors, dynamics models, or solvers.
- Validation is implemented in `native/core/src/dynamics/maneuvers/types.rs:450`.

## Cross-References

- [propagation.md](propagation.md) -- PropagationRequest, PropagationResponse
- [scenario.md](../scenario.md) -- ScenarioSpec consumed by PlanningRequest
- [spacecraft.md](../spacecraft.md) -- Spacecraft, SpacecraftState
- [context.md](../context.md) -- Context passed to PlanningService::prepare
- [environment.md](../environment.md) -- ResolvedEnvironment used during preparation
- [dynamics.md](../dynamics.md) -- DynamicsModel used by segment propagation
