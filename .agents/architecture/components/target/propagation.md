# Target: Propagation Service Decomposition

Addresses the monolithic `PropagationService` (3,976 LOC in `service.rs`,
`run_prepared()` starting at line 670).

The public boundary (`prepare_with_context -> PreparedPropagation -> run`)
is correct and unchanged. This target decomposes the internal implementation
behind that boundary.

## Industry Precedent

- **Orekit `AbstractIntegratedPropagator`**: Uses Template Method. The
  propagator owns the integrator, force models, and event detectors.
  Subclasses override `createMapper()` and equation setup. Finite burns are
  `ForceModel` instances (not inlined in the propagator). Events are separate
  `EventDetector` objects with independent `EventHandler` strategies. This
  separation is the model for our FiniteBurnExecutor/EventDispatcher
  extraction.
- **Nyx `Propagator<D>` / `PropInstance<'a, D>`**: Immutable configuration
  template vs. mutable execution instance. Setup is frozen at construction;
  execution owns the stepping state. Our `PreparedPropagation` / `run()`
  split already follows this, but the internals of `run()` need the same
  separation.
- **GMAT `RungeKutta`**: Template Method where concrete integrators only
  override `SetCoefficients()`. Dynamics injected via
  `SetPhysicalModel(PhysicalModel*)`. Clean Strategy injection.
- **Basilisk**: Pluggable `StateVecIntegrator` trait with RK4/RK45
  implementations. Dynamics and integration fully decoupled.

Cross-references:
- [../current/propagation.md](../current/propagation.md) — public boundary
- [../current/dynamics.md](../current/dynamics.md) — dynamics preparation
- [../current/maneuver.md](../current/maneuver.md) — maneuver lowering
- [trait-contracts.md](trait-contracts.md) — EnvironmentQuery adoption

---

## Types Referenced

These types are used by the extracted structs below. Existing types are
annotated with their current location. New types are defined here.

**Existing types (no changes):**
- `PropagationDynamics` — trait alias for `DynamicsModel + AccelDiagnosticsProvider`, defined in `native/core/src/dynamics/dynamics/mod.rs:63`
- `EventLocator` — enum (`PlaneCrossing`, `SphereCrossing`), defined in `native/core/src/dynamics/propagation/events.rs:84`
- `EventOptions` — struct (`direction`, `terminal`, `xtol`, `gtol`), defined in `native/core/src/dynamics/propagation/events.rs:206`
- `IntegrationResult` — struct, defined in `native/core/src/dynamics/integrators/mod.rs:51`
- `PreparedFiniteRuntime`, `PreparedFiniteGuidance`, `PreparedRuntimeCommand`, `PreparedImpulsiveRuntime` — internal types in `service.rs`, stay as-is but move to their respective extracted files

**New types (defined in this refactoring):**

```rust
// native/core/src/dynamics/propagation/finite_burn.rs

/// Result of a single finite burn execution.
pub(crate) struct FiniteBurnSegment {
    pub result: IntegrationResult,  // reuses existing IntegrationResult
    pub fuel_consumed_kg: f64,
    pub completed: bool,
    pub end_epoch: f64,
}
```

```rust
// native/core/src/dynamics/propagation/event_dispatch.rs

/// A detected but unrefined event crossing between two steps.
pub(crate) struct EventCrossing {
    pub event_index: usize,
    pub t_prev: f64,
    pub t_curr: f64,
    pub g_prev: f64,
    pub g_curr: f64,
}

/// A crossing refined to the event tolerance.
pub(crate) struct RefinedEvent {
    pub event_index: usize,
    pub t_event: f64,
    pub state: Vec<f64>,
    pub direction: i32,
}

/// What the propagator should do after an event.
pub(crate) enum EventAction {
    Continue,
    Stop,
    ResetState(Vec<f64>),
}
```

```rust
// native/core/src/dynamics/propagation/response.rs

/// An accumulated integration segment for response assembly.
/// Wraps IntegrationResult with segment metadata.
pub(crate) struct IntegrationSegment {
    pub result: IntegrationResult,
    pub segment_index: usize,
    pub is_burn_segment: bool,
}

/// Internal event record accumulated during the integration loop.
/// This is NOT the same as `EventOutcome` (service.rs:37), which is the
/// public response type. `build()` converts the last terminal
/// `EventRecord` into `Option<EventOutcome>` for the response.
pub(crate) struct EventRecord {
    /// Index into the EventDispatcher's locator list.
    pub event_index: usize,
    /// Epoch (ET seconds) at the refined event crossing.
    pub epoch_et: f64,
    /// Full state vector at the event epoch (owned, not sliced).
    pub state: Vec<f64>,
    /// Zero-crossing direction: +1 rising, -1 falling.
    pub direction: i32,
    /// What the propagator did after detecting this event.
    pub action_taken: EventAction,
}
```

---

## 1. FiniteBurnExecutor Extraction

### Current

Finite-burn lifecycle (thrust guidance, fuel tracking, burn duration management,
depletion detection, `find_depletion_time()`) is inlined in
`run_prepared()` in
`native/core/src/dynamics/propagation/service.rs`.

### Target

New struct in `native/core/src/dynamics/propagation/finite_burn.rs`:

```rust
pub(crate) struct FiniteBurnExecutor<'a> {
    command: &'a PreparedFiniteRuntime,
    guidance: &'a PreparedFiniteGuidance,
    integrator: &'a IntegratorConfig,
}

impl<'a> FiniteBurnExecutor<'a> {
    pub(crate) fn new(
        command: &'a PreparedFiniteRuntime,
        guidance: &'a PreparedFiniteGuidance,
        integrator: &'a IntegratorConfig,
    ) -> Self { ... }

    /// Execute a finite burn segment starting from the given state.
    /// `dynamics` is passed per-call (not stored on the executor) because
    /// the dynamics model may be recomposed between burn segments when
    /// thrust perturbations change the force model.
    ///
    /// Uses `&dyn DynamicsModel` (not `PropagationDynamics`) because the
    /// executor only calls `rhs()` via the integrator and event helpers.
    /// `AccelDiagnosticsProvider` is not needed at this level — diagnostics
    /// are collected by the outer `run_prepared()` loop.
    pub(crate) fn execute(
        &self,
        state: &[f64],
        t_start: f64,
        dynamics: &dyn DynamicsModel,
    ) -> LeibnizResult<FiniteBurnSegment>;

    /// Find the time at which fuel is depleted during this burn.
    pub(crate) fn find_depletion_time(
        &self,
        state: &[f64],
        t_start: f64,
        fuel_mass_kg: f64,
    ) -> LeibnizResult<Option<f64>>;
}
```

### Migration

1. Create `native/core/src/dynamics/propagation/finite_burn.rs`.
2. Move `execute_finite_burn()` and `find_depletion_time()` logic from
   `service.rs` into `FiniteBurnExecutor`.
3. `run_prepared()` creates `FiniteBurnExecutor` instances and
   calls their methods.
4. Add `mod finite_burn;` to
   `native/core/src/dynamics/propagation/mod.rs`.

### Error Conditions

`FiniteBurnExecutor::execute()` returns `Err` when:
- Integration step fails (divergence, NaN state — propagated from integrator)
- Fuel depleted mid-step (detected via mass state going negative)

`FiniteBurnExecutor::find_depletion_time()` returns `Err` when:
- Root-finding for depletion time fails to converge

### Acceptance

- `service.rs` does not contain finite-burn integration logic.
- `FiniteBurnExecutor` is independently unit-testable with a mock
  `DynamicsModel`.
- All finite-burn propagation tests pass.

---

## 2. EventDispatcher Extraction

### Current

Event detection, location (Brent refinement), and characterization during
propagation are mixed into the main integration loop in `service.rs`.

### Target

New struct in `native/core/src/dynamics/propagation/event_dispatch.rs`:

```rust
pub(crate) struct EventDispatcher {
    locators: Vec<EventLocator>,
    options: EventOptions,
}

impl EventDispatcher {
    pub(crate) fn new(
        locators: Vec<EventLocator>,
        options: EventOptions,
    ) -> Self { ... }

    /// Check for event crossings between two integration steps.
    /// Returns crossings into a caller-provided buffer to avoid
    /// per-step allocation in the integration hot path.
    pub(crate) fn check_crossings(
        &self,
        t_prev: f64,
        y_prev: &[f64],
        t_curr: f64,
        y_curr: &[f64],
        out: &mut Vec<EventCrossing>,
    );

    /// Refine a detected crossing to the specified tolerance.
    /// Times come from the crossing; state vectors are passed separately
    /// because EventCrossing is lightweight (no state allocation).
    pub(crate) fn refine(
        &self,
        crossing: &EventCrossing,
        dynamics: &dyn PropagationDynamics,
        y_prev: &[f64],
        y_curr: &[f64],
    ) -> LeibnizResult<RefinedEvent>;

    /// Characterize a refined event (terminal, logging, maneuver trigger).
    pub(crate) fn characterize(
        &self,
        event: &RefinedEvent,
    ) -> EventAction;
}
```

### Error Conditions

`EventDispatcher::refine()` returns `Err` when:
- Brent refinement fails to converge within tolerance
- Dynamics RHS evaluation fails during refinement sub-steps

`EventDispatcher::characterize()` is infallible (returns `EventAction`).
`EventDispatcher::check_crossings()` is infallible (populates output buffer).

### Migration

1. Create `native/core/src/dynamics/propagation/event_dispatch.rs`.
2. Move crossing detection, Brent refinement, and characterization logic
   from `service.rs` into `EventDispatcher`.
3. The main integration loop in `service.rs` creates `EventDispatcher` and
   calls `check_crossings` / `refine` / `characterize`.
4. Add `mod event_dispatch;` to `propagation/mod.rs`.

### Acceptance

- `service.rs` does not contain Brent refinement or crossing detection logic.
- `EventDispatcher` is unit-testable with synthetic event functions.
- All event detection tests pass.

---

## 3. ResponseBuilder Extraction

### Current

Response construction (assembling `PropagationResponse` from raw integration
results, maneuver outcomes, trajectory segments, and diagnostics) is inlined
at the end of `run_prepared()` in `service.rs`.

### Target

New struct in `native/core/src/dynamics/propagation/response.rs`:

```rust
pub(crate) struct ResponseBuilder {
    segments: Vec<IntegrationSegment>,
    maneuver_outcomes: Vec<ManeuverOutcome>,
    /// AccelDiagnostics is the concrete diagnostics data struct (defined
    /// in perturbations/mod.rs), not the AccelDiagnosticsProvider trait.
    accel_diagnostics: Option<AccelDiagnostics>,
    /// Internal event log. Defined in the Types Referenced section above.
    /// `build()` converts the last terminal EventRecord into
    /// `Option<EventOutcome>` (the public response type at service.rs:37).
    event_log: Vec<EventRecord>,
}

impl ResponseBuilder {
    pub(crate) fn new() -> Self { ... }

    pub(crate) fn push_segment(&mut self, segment: IntegrationSegment);
    pub(crate) fn push_maneuver_outcome(&mut self, outcome: ManeuverOutcome);
    pub(crate) fn set_diagnostics(&mut self, diag: AccelDiagnostics);
    pub(crate) fn push_event(&mut self, event: EventRecord);

    /// Assemble the final PropagationResponse from accumulated segments.
    /// `metadata`, `frame`, and `units` are constructed by `run_prepared()`
    /// from the `PreparedPropagation`'s internal fields (all private).
    /// `run_prepared()` already derives these values today — the extraction
    /// does not require new accessors on `PreparedPropagation`.
    pub(crate) fn build(
        self,
        metadata: TrajectoryMetadata,
        frame: Frame,
        units: UnitSystem,
    ) -> LeibnizResult<PropagationResponse>;
}
```

### Error Conditions

`ResponseBuilder::build()` returns `Err` when:
- No segments were pushed (empty propagation)
- Trajectory stitching finds dimension mismatches between segments
- Time ordering violation across segments

Push methods are infallible (just appending to vectors).

### Migration

1. Create `native/core/src/dynamics/propagation/response.rs`.
2. Move trajectory stitching, maneuver report assembly, and diagnostics
   collection from `service.rs` into `ResponseBuilder`.
3. `run_prepared()` creates a `ResponseBuilder`, accumulates
   results, and calls `build()`.
4. Add `mod response;` to `propagation/mod.rs`.

### Acceptance

- `service.rs` does not contain trajectory stitching or report assembly.
- `ResponseBuilder` can assemble a response from synthetic segment data.
- All propagation result tests pass.

---

## 4. LOC Target

After all 3 extractions, `service.rs` should contain:

- `PropagationService::propagate()`
- `PropagationService::prepare_with_context()`
- `PropagationService::run()`
- `run_prepared()` as a coordination loop (queue processing,
  delegating to `FiniteBurnExecutor`, `EventDispatcher`, `ResponseBuilder`)

Hard constraint: `service.rs` under 1,500 LOC.
`run_prepared()` under 200 LOC. These are upper bounds, not
aspirational targets — exceeding them means the extraction is incomplete.

### Acceptance

- `wc -l native/core/src/dynamics/propagation/service.rs` < 1500.
- `run_prepared()` function body < 200 lines.
- The 3 new files exist and are covered by unit tests.

---

## 5. Batch Propagation

`batch::BatchPropagationService` delegates individual propagations to
`run_prepared()`. It does not duplicate integration logic. When the
decomposition in sections 1–3 is complete, batch propagation automatically
benefits — no separate migration is needed for `batch.rs`.

---

## 6. Facet Adoption in Dynamics Composition

`compose_dynamics()` and related dynamics preparation functions in
`dynamics/dynamics/service.rs` and `dynamics/dynamics/request.rs` must
adopt `&impl DynamicsQuery` per [trait-contracts.md section 3](trait-contracts.md).
This is part of Phase 3 step 9 (dynamics preparation migration).
