# Session 01R - Remove Legacy Maneuver Runtime

## Goal

Land the strict end-state architecture for maneuver execution by deleting both:

1. the separate maneuver runtime / sequencer execution path
2. `EventContext` as a distinct runtime carrier

After this session:

- maneuver execution is owned entirely by the canonical prepared propagation
  pipeline
- impulsive maneuvers execute through the same event pipeline used by the
  integrator
- finite maneuvers execute through prepared force models already attached to the
  main dynamics runtime
- runtime body/frame/event data is owned by `ResolvedEnvironment`,
  `PreparedDynamics`, and prepared event/runtime objects only
- there is no `EventContext` type, field, or builder left in native core

This session is a remediation session for the original target architecture. It
strengthens and supersedes the transitional allowances from:

- [01-canonical-maneuver-lowering.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/01-canonical-maneuver-lowering.md)
- [01-maneuver-event-environment-unification.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/01-maneuver-event-environment-unification.md)

## Preconditions

- Sessions 00 are complete.
- Preferably, the work from:
  - [01-canonical-maneuver-lowering.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/01-canonical-maneuver-lowering.md)
  - [01-maneuver-event-environment-unification.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/01-maneuver-event-environment-unification.md)
  has landed first.
- `cargo test -p native-core` passes on the current branch.
- `cargo test -p native-python` passes on the current branch.

## Current-Branch State

- `PropagationService::run()` still branches maneuvered requests into a
  separate runtime path via `run_with_maneuvers(...)`.
- Prepared maneuver commands are still executed through
  `maneuvers::sequence::propagate_prepared_plan_ctx(...)` rather than entirely
  through the main propagation event/runtime path.
- `PreparedPropagation` still stores an `event_context` field.
- `EventContext` is still built in `build_event_context(...)` and consumed by
  maneuver event and frame-origin logic.

This means the code is still short of the original architecture target even if
the public boundaries are cleaner than before.

## Scope

### 1. Delete the separate maneuver execution path

- Remove `PropagationService::run_with_maneuvers(...)`.
- Remove `PropagationService::execute_prepared_maneuvers(...)`.
- Remove any propagation branch whose only purpose is to hand maneuvered runs to
  the sequence subsystem after `prepare()`.
- Delete `maneuvers::sequence::propagate_prepared_plan_ctx(...)` and any
  equivalent top-level execution helper if it is only there to run maneuvered
  propagation outside the canonical dispatch path.

The target is one runtime path:

```text
PropagationService::prepare(...)
  -> PreparedPropagation
  -> PropagationService::run(prepared)
     -> integrator dispatch + prepared event pipeline + prepared force models
```

### 2. Delete `EventContext` entirely

- Remove the `EventContext` type from
  `native/core/src/maneuvers/event_conditions.rs`.
- Remove `event_context` from `PreparedPropagation`.
- Remove `build_event_context(...)` from `native/core/src/propagation/service.rs`.
- Remove helper APIs whose stable contract is `&EventContext`.

No private or public replacement runtime bag is allowed if it plays the same
role under a different name.

### 3. Re-home event and frame-origin data on prepared runtime objects

- Event functions and frame-origin resolution must consume prepared runtime
  dependencies directly.
- The allowed owners are:
  - `ResolvedEnvironment`
  - `PreparedDynamics`
  - prepared event detector/action structs
  - prepared body/frame resolver helpers that are private to the propagation
    runtime and are derived directly from `ResolvedEnvironment`

The required runtime facts include:

- central-body/target-body gravitational parameters
- body-name resolution
- body position/velocity providers
- body radii and SOI radii
- frame-origin body state lookup

Those facts must be owned by the prepared event/runtime objects that actually
use them, not by a shared generic context bag.

### 4. Integrate impulsive execution into the main event pipeline

- Prepared impulsive commands must become prepared event detectors plus state
  reset actions attached to the main event pipeline.
- Event-triggered and epoch-triggered impulsive commands must both be handled
  through that same event machinery.
- There must be no post-prepare maneuver scheduler that interprets the plan
  independently from the propagation runtime.

### 5. Keep finite execution on prepared dynamics only

- Prepared finite commands must compile into force/mass-flow contributors on the
  main dynamics runtime.
- If any finite-burn segmenting helper survives, it must be purely preparatory
  and must not create a second execution subsystem.

### 6. Update reporting to consume canonical runtime outcomes only

- `ManeuverExecutionReport` must be built from canonical runtime event/force
  outcomes produced by the main propagation pipeline.
- No report-building step may depend on the deleted sequence runtime path or on
  `EventContext`.

### 7. Tests

- Add or update tests proving:
  - maneuvered and non-maneuvered runs share the same propagation runtime path
  - impulsive epoch and event-triggered commands execute without
    `run_with_maneuvers(...)`
  - named-body/SOI/eclipse/frame-origin behavior works without `EventContext`
  - finite commands still apply through the prepared dynamics force path
  - maneuver reporting still works after the deletion

## Constraints

- Do not preserve the old design under renamed private or public helpers.
- Do not introduce a replacement "prepared event context" bag that merely
  recreates `EventContext` with a new name.
- Do not move runtime event/body data back onto `PropagationRequest`.
- Do not split the runtime into "normal propagation" and "maneuver propagation"
  again under different service methods.

## Acceptance criteria

- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `pytest python/tests/` passes.
- `git grep -n "EventContext" -- native/core/src` returns no matches.
- `git grep -n "event_context" -- native/core/src` returns no matches.
- `git grep -n "run_with_maneuvers" -- native/core/src/propagation/service.rs`
  returns no matches.
- `git grep -n "execute_prepared_maneuvers" -- native/core/src/propagation/service.rs`
  returns no matches.
- `git grep -n "propagate_prepared_plan_ctx" -- native/core/src` returns no
  matches.
- Maneuvered requests execute through the same `PropagationService::run(...)`
  runtime path as non-maneuvered requests, with prepared event/force components
  attached to that path.

## Out of scope

- Transfer ephemeris/custom-target boundary remediation.
- High-level Python facade cleanup unrelated to the deleted runtime seams.
- Broad refactors outside maneuver runtime ownership and event/body runtime
  ownership.
