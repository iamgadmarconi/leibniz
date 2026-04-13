# Maneuver — Current State

## Overview

ManeuverPlan is a validated command list consumed by both planning and propagation.
Planning decomposes declarative objectives into concrete burns via recipes.
Propagation executes the plan and returns a ManeuverExecutionReport.

## Native Core

### Source Files

- `native/core/src/dynamics/maneuvers/mod.rs`
- `native/core/src/dynamics/maneuvers/types.rs`
- `native/core/src/dynamics/maneuvers/impulsive.rs`
- `native/core/src/dynamics/maneuvers/guidance.rs`
- `native/core/src/dynamics/maneuvers/primer.rs`
- `native/core/src/dynamics/maneuvers/event_conditions.rs`
- `native/core/src/dynamics/maneuvers/segment.rs`
- `native/core/src/dynamics/maneuvers/event_search.rs`
- `native/core/src/dynamics/maneuvers/optimizer.rs`
- `native/core/src/mission/objectives/mod.rs`
- `native/core/src/mission/objectives/types.rs`
- `native/core/src/mission/objectives/request.rs`
- `native/core/src/mission/objectives/service.rs`
- `native/core/src/mission/objectives/planner.rs`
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
| GuidanceLaw | native/core/src/dynamics/maneuvers/guidance.rs:5 | Trait: thrust direction and throttle |
| SharedGuidanceLaw | native/core/src/dynamics/maneuvers/guidance.rs:13 | Arc\<dyn GuidanceLaw\> |
| FixedGuidance | native/core/src/dynamics/maneuvers/guidance.rs:16 | Constant direction and throttle |
| VelocityAlignedGuidance | native/core/src/dynamics/maneuvers/guidance.rs:32 | Thrust along velocity vector |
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
| hohmann_transfer | native/core/src/dynamics/maneuvers/impulsive.rs:36 | Two-burn coplanar circular transfer |
| bielliptic_transfer | native/core/src/dynamics/maneuvers/impulsive.rs:82 | Three-burn via intermediate radius |
| plane_change | native/core/src/dynamics/maneuvers/impulsive.rs:135 | Inclination change at ascending node |
| general_two_impulse | native/core/src/dynamics/maneuvers/impulsive.rs:160 | Lambert-based two-impulse transfer |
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
| SegmentResult | native/core/src/dynamics/maneuvers/segment.rs:14 | Propagation segment output |
| PreparedFrameResolver | native/core/src/dynamics/maneuvers/event_conditions.rs:106 | Fixed, Body, or Dominant origin |
| PreparedEventCondition | native/core/src/dynamics/maneuvers/event_conditions.rs:123 | Resolved event condition for runtime |
| PreparedBodyStateSource | native/core/src/dynamics/maneuvers/event_conditions.rs:16 | Ephemeris-backed body state provider |
| BuiltEventFn | native/core/src/dynamics/maneuvers/event_conditions.rs:10 | Callable event function + direction |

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
- Fixed durations must be positive and finite.
- Command epochs must be monotonically non-decreasing.
- Deterministic finite segments must not overlap later fixed-epoch commands.
- Validation is implemented in `native/core/src/dynamics/maneuvers/types.rs:450`.

## Cross-References

- [propagation.md](propagation.md) -- PropagationRequest, PropagationResponse
- [scenario.md](../scenario.md) -- ScenarioSpec consumed by PlanningRequest
- [spacecraft.md](../spacecraft.md) -- Spacecraft, SpacecraftState
- [context.md](../context.md) -- Context passed to PlanningService::prepare
- [environment.md](../environment.md) -- ResolvedEnvironment used during preparation
- [dynamics.md](../dynamics.md) -- DynamicsModel used by segment propagation
