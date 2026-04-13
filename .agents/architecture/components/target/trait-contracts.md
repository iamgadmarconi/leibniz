# Target: Trait Contracts

Introduces trait boundaries at 4 internal seams where consumers depend on
concrete types. Enforces existing `DynamicsModel` trait where bypassed.

## Industry Precedent

Each trait below follows patterns validated in production astrodynamics
frameworks:

- **DynamicsModel self-description** follows Orekit's `ForceModel` which
  exposes `getParameterDrivers()` for introspection, and GMAT's
  `PhysicalModel::GetType()`. Eliminates runtime downcasting.
- **EnvironmentQuery abstraction** follows Orekit's `DataContext` interface
  (provides `getFrames()`, `getCelestialBodies()`, `getGravityFields()`) and
  Nyx's `Arc<Almanac>` single-injection-point DI. Both decouple consumers
  from the concrete resolution backend.
- **FrameEngine dispatch** follows Orekit's `TransformProvider` Strategy
  (each `Frame` node holds its own provider), replacing GMAT's hub-and-spoke
  MJ2000Eq dispatch. Per-engine traits eliminate central match maintenance.
- **TimeReversal<M> composition** follows Nyx's generic `Dynamics` trait
  approach where wrappers compose over any `Dynamics` implementor rather
  than duplicating concrete types.

Cross-references:
- [../current/dynamics.md](../current/dynamics.md)
- [../current/environment.md](../current/environment.md)
- [../current/context.md](../current/context.md)
- [frames.md](frames.md) — builds on FrameEngine (section 4)

## Implementation Phases

These targets have implicit dependencies. Execute in this order:

**Phase 1 — Trait definitions (no consumers change yet):**
1. Add `model_spec()` to `DynamicsModel` trait (section 1)
2. Add `TimeReversal<M>` to dynamics mod (section 2)
3. Define the 4 facet traits + supertrait (section 3)
4. Define `FrameEngine` trait + `FrameEngineRegistry` (section 4)

**Phase 2 — Implement traits on existing types:**
5. `ResolvedEnvironment` implements all 5 environment traits
6. Each concrete dynamics model implements `model_spec()`
7. Each frame engine module implements `FrameEngine`

**Phase 3 — Migrate consumers (one module at a time):**

Steps 8–14 are listed in suggested order but are **independent** — they
can be executed in parallel across groups. Each group touches disjoint
files and depends only on Phase 2 (trait impls on existing types), not
on other Phase 3 groups.

8. Perturbation files (6) → `&impl ProviderQuery`
9. Dynamics preparation (2) → `&impl DynamicsQuery`
10. Analysis (2) → `&(impl BodyQuery + ProviderQuery)`
11. Event conditions (1) → `&(impl BodyQuery + ProviderQuery)`
12. Planning types (1) → `Arc<dyn EnvironmentQuery>` field
13. Transfer/planning services (5) → `&impl EnvironmentQuery`
14. Propagation (2) → `&impl EnvironmentQuery`

**Phase 4 — Cleanup:**
15. Replace `TimeReversedCr3bp` with `TimeReversal<Cr3bp>`
16. Replace `registered_model_spec()` downcast chain
17. Replace `transform_frame_data()` match with registry

**Rollback rule:** Each phase is independently revertible. If Phase 3
breaks tests for a consumer group, revert that group only and re-examine.
Phase 1-2 are additive (no existing code changes) and cannot break tests.

Cross-references:

---

## 1. DynamicsModel: Eliminate Downcast Chain

### Current

`registered_model_spec()` in `native/core/src/dynamics/dynamics/mod.rs` uses
`as_any().downcast_ref()` to try each concrete model type:

```rust
pub(crate) fn registered_model_spec(model: &dyn DynamicsModel) -> Option<ModelSpec> {
    if let Some(two_body) = model.as_any().downcast_ref::<two_body::TwoBody>() {
        return Some(two_body.model_spec());
    }
    if let Some(cr3bp) = model.as_any().downcast_ref::<cr3bp::Cr3bp>() {
        return Some(cr3bp.model_spec());
    }
    // ... 5 arms total
}
```

Adding a model family requires editing this function. Violates Open/Closed.

### Target

Add `model_spec()` as a provided method:

```rust
// native/core/src/dynamics/dynamics/mod.rs

pub trait DynamicsModel: Send {
    fn as_any(&self) -> &dyn Any;
    fn name(&self) -> &'static str;
    fn dim(&self) -> usize;
    fn rhs(&self, t: f64, y: &[f64], dy: &mut [f64]) -> LeibnizResult<()>;
    fn context(&self) -> DynamicsContext;
    fn model_spec(&self) -> Option<ModelSpec> { None }
}
```

Each concrete model overrides `model_spec()`:
- `TwoBody` returns `Some(ModelSpec::TwoBody { mu })`
- `Cr3bp` returns `Some(ModelSpec::Cr3bp { .. })`
- `Cr3bpVariational` delegates to its inner `Cr3bp`
- `NBody` returns `Some(ModelSpec::NBody { .. })`
- `HamiltonianModel` returns `Some(ModelSpec::Hamiltonian { .. })`

Replace function body:

```rust
pub(crate) fn registered_model_spec(model: &dyn DynamicsModel) -> Option<ModelSpec> {
    model.model_spec()
}
```

### Migration

1. Add `model_spec()` with default `None` to trait.
2. Implement on all 5 concrete model types using their existing
   `model_spec()` inherent methods.
3. Replace `registered_model_spec()` body.
4. `as_any()` stays on the trait. It is used in CR3BP correctors and
   variational propagation for legitimate model-specific dispatch.

### Acceptance

- `registered_model_spec()` contains zero `downcast_ref` calls.
- Adding a 6th model family requires zero edits to `mod.rs`.
- All tests pass.

---

## 2. TimeReversal<M>: Generic Dynamics Wrapper

### Current

`native/core/src/dynamics/cr3bp/manifolds.rs` defines `TimeReversedCr3bp` as
a delegation wrapper that holds only `mu: f64`, re-instantiates a `Cr3bp`
on every `rhs()` call, and negates the output velocities. It is not a code
duplicate, but the per-call construction and the lack of genericity (only
works with Cr3bp, not Cr3bpVariational or other models) create copy-paste
risk when time-reversal is needed for different dynamics.

### Target

Generic wrapper in `native/core/src/dynamics/dynamics/mod.rs`:

```rust
pub struct TimeReversal<M: DynamicsModel> {
    inner: M,
}

impl<M: DynamicsModel> TimeReversal<M> {
    pub fn new(inner: M) -> Self { Self { inner } }
    pub fn inner(&self) -> &M { &self.inner }
}

impl<M: DynamicsModel + 'static> DynamicsModel for TimeReversal<M> {
    fn as_any(&self) -> &dyn Any { self }
    fn name(&self) -> &'static str { self.inner.name() }
    fn dim(&self) -> usize { self.inner.dim() }
    fn context(&self) -> DynamicsContext { self.inner.context() }
    fn model_spec(&self) -> Option<ModelSpec> { self.inner.model_spec() }

    fn rhs(&self, t: f64, y: &[f64], dy: &mut [f64]) -> LeibnizResult<()> {
        self.inner.rhs(t, y, dy)?;
        for d in dy.iter_mut() {
            *d = -*d;
        }
        Ok(())
    }
}
```

### Migration

1. Add `TimeReversal<M>` to `native/core/src/dynamics/dynamics/mod.rs`.
2. Replace all `TimeReversedCr3bp` usage in `cr3bp/manifolds.rs` with
   `TimeReversal<Cr3bp>` or `TimeReversal<Cr3bpVariational>`.
3. Delete `TimeReversedCr3bp` struct and its `DynamicsModel` impl.

### Safety Contract

`TimeReversal<M>` negates ALL derivatives unconditionally. This is
mathematically correct ONLY for conservative, time-independent,
non-dissipative dynamics (e.g., CR3BP, two-body, N-body without drag
or thrust). For time-dependent, dissipative, or thrust models, blanket
negation produces incorrect results.

The generic bound is `M: DynamicsModel` (not a narrower
`ConservativeDynamics` trait) because no such marker trait exists and
creating one would be premature abstraction. Instead, the safety contract
is enforced by documentation and review:

- The type's doc comment must state: "Only correct for autonomous
  conservative systems."
- Current usage sites: `cr3bp/manifolds.rs` only (CR3BP is autonomous
  and conservative).
- If future usage applies `TimeReversal` to thrust or drag models, the
  reviewer must reject or add a model-specific override.

### Acceptance

- `TimeReversedCr3bp` does not exist anywhere in the codebase.
- Manifold generation tests pass with `TimeReversal<_>`.
- `TimeReversal` compiles with any `DynamicsModel + 'static` implementor.
- `TimeReversal` doc comment includes the conservative-only safety note.

---

## 3. Environment Facet Traits: ISP-Compliant Decomposition

### Current

`ResolvedEnvironment` in
`native/core/src/dynamics/dynamics/providers/resolution.rs` is a concrete
`pub(crate)` struct with 20 non-test methods spanning dynamics, bodies,
providers, perturbations, and diagnostics. 22 consumer files depend on it
across 15 distinct module groups:

**Propagation/orchestration** (need full surface):
- `dynamics/propagation/service.rs`
- `dynamics/propagation/shared_context.rs`

**Maneuvers** (need bodies + providers):
- `dynamics/maneuvers/event_conditions.rs`

**Transfers** (need dynamics + bodies + providers):
- `dynamics/transfers/service.rs`
- `dynamics/transfers/scan.rs`

**Planning** (need dynamics + bodies + providers):
- `mission/objectives/service.rs`
- `mission/objectives/planner.rs`
- `mission/objectives/types.rs`
- `mission/objectives/problems/transfer/mod.rs`

**Analysis** (need bodies + providers):
- `analysis/coverage/service.rs`
- `analysis/access/service.rs`

**Dynamics preparation** (need dynamics):
- `dynamics/dynamics/request.rs`
- `dynamics/dynamics/service.rs`

**Perturbations** (need providers only):
- `dynamics/dynamics/perturbations/build.rs`
- `dynamics/dynamics/perturbations/registry.rs`
- `dynamics/dynamics/perturbations/drag.rs`
- `dynamics/dynamics/perturbations/gravity.rs`
- `dynamics/dynamics/perturbations/gravity_egm2008.rs`
- `dynamics/dynamics/perturbations/srp.rs`

**Exempt** (construction/resolution sites):
- `dynamics/dynamics/providers/resolution.rs`
- `dynamics/dynamics/providers/mod.rs`
- `runtime/context.rs`

A single mega-trait wrapping all 20 methods violates Interface Segregation.
Perturbation builders only need providers; dynamics preparation only needs
dynamics data.

**File count breakdown:** 22 total files reference `ResolvedEnvironment`:
- 18 consumer files that take it in function signatures (Phase 3 table)
- 3 exempt construction sites (resolution.rs, providers/mod.rs, context.rs)
- 1 re-export (providers/mod.rs, counted above as exempt)

### Target

Four facet traits + one supertrait, all in
`native/core/src/dynamics/dynamics/providers/mod.rs`:

```rust
/// Resolved dynamics model data.
pub(crate) trait DynamicsQuery {
    fn dynamics(&self) -> &ResolvedDynamicsData;
    fn nbody_ephemeris(&self) -> Option<&NBodyEphemerisData>;
}

/// Resolved body metadata and SOI data.
pub(crate) trait BodyQuery {
    fn central_body(&self) -> Option<&CelestialBody>;
    fn central_body_id(&self) -> Option<&BodyId>;
    fn body_order(&self) -> &[BodyId];
    fn resolved_body(&self, id: &BodyId) -> Option<&CelestialBody>;
    fn resolved_body_by_name(&self, name: &str) -> Option<&CelestialBody>;
    fn body_id_by_name(&self, name: &str) -> Option<&BodyId>;
    fn soi_radius_km(&self, id: &BodyId) -> Option<f64>;
    fn soi_radius_km_by_name(&self, name: &str) -> Option<f64>;
}

/// Resolved ephemeris and rotation providers.
///
/// `EphemerisProvider` and `RotationProvider` are concrete structs
/// (defined in `perturbations/ephemeris.rs:21` and
/// `perturbations/rotation.rs:31`), not traits. They are caching
/// interpolation proxies with a single implementation each — no
/// Strategy indirection is needed. All `Arc` references are to the
/// concrete type, not `dyn`.
///
/// **Cache contract:** `PerturbationStepContext` (mod.rs:101) caches
/// sampled values keyed by provider pointer identity
/// (`provider as *const EphemerisProvider as usize`). This hot-path
/// optimization depends on provider identity being stable within a
/// single integration step. The facet migration does not change
/// provider construction or lifetime — only how consumers obtain
/// the `&Arc<EphemerisProvider>` reference.
pub(crate) trait ProviderQuery {
    fn body_provider(&self, id: &BodyId) -> Option<&Arc<EphemerisProvider>>;
    fn body_provider_by_name(&self, name: &str) -> Option<&Arc<EphemerisProvider>>;
    fn rotation_provider(&self, id: &BodyId) -> Option<&Arc<RotationProvider>>;
    fn rotation_provider_by_name(&self, name: &str) -> Option<&Arc<RotationProvider>>;
    fn sun_provider(&self) -> Option<&Arc<EphemerisProvider>>;
    fn central_body_provider(&self) -> Option<&Arc<EphemerisProvider>>;
    fn central_body_rotation(&self) -> Option<&Arc<RotationProvider>>;
}

/// Resolved perturbation configuration.
pub(crate) trait PerturbationQuery {
    fn perturbation_configs(&self, spacecraft: &Spacecraft) -> Vec<PerturbationConfig>;
}

/// Full environment surface. Use the narrowest facet possible.
///
/// **Object safety:** All 5 traits in this hierarchy must be object-safe
/// because `planning.md` stores `Arc<dyn EnvironmentQuery>`. All method
/// signatures use only `&self`, concrete return types, and sized parameters
/// — no generics, no `Self: Sized` bounds, no associated types. The
/// `Vec<PerturbationConfig>` return in `PerturbationQuery` is owned and
/// object-safe. The `&impl FacetTrait` bounds in consumer functions are
/// for static dispatch only and do not affect object safety.
pub(crate) trait EnvironmentQuery:
    DynamicsQuery + BodyQuery + ProviderQuery + PerturbationQuery + Send + Sync
{
    fn cache_stats(&self) -> ProviderCacheStats;
}
```

`ResolvedEnvironment` implements all five traits.

### Consumer migration rule

Each consumer adopts the **narrowest** facet that covers its needs:

| Consumer group | Facet(s) |
|----------------|----------|
| Perturbation builders (6 files) | `&impl ProviderQuery` |
| Dynamics preparation (2 files) | `&impl DynamicsQuery` |
| Event conditions (1 file) | `&(impl BodyQuery + ProviderQuery)` |
| Analysis services (2 files) | `&(impl BodyQuery + ProviderQuery)` |
| Transfer/planning (5 files) | `&impl EnvironmentQuery` (full) |
| Propagation service (2 files) | `&impl EnvironmentQuery` (full) |

`Context::resolve_environment(...)` still returns `ResolvedEnvironment` by
value (not `Arc`). `ResolvedEnvironment` wraps
`Arc<ResolvedEnvironmentData>` internally, so clone is cheap. The concrete
type is erased at the consumer boundary.

### Stored-field migration

Three files store `ResolvedEnvironment` as a struct/enum field, not just
as a function parameter. These require field-type changes in addition to
signature migration:

| File | Current field | Target field |
|------|--------------|--------------|
| `propagation/shared_context.rs` | `SharedPropagationContext::ScenarioResolved { environment: ResolvedEnvironment }` | `environment: Arc<dyn EnvironmentQuery>` |
| `transfers/scan.rs` | `PlanningBodyTransferScanRequest { environment: ResolvedEnvironment }` | `environment: Arc<dyn EnvironmentQuery>` |
| `transfers/service.rs` | `PreparedMgaSolutionPropagation { environment: ResolvedEnvironment }` | `environment: Arc<dyn EnvironmentQuery>` |
| `mission/objectives/types.rs` | `PreparedPlanningContext { environment: ResolvedEnvironment }` (line 377) | `environment: Arc<dyn EnvironmentQuery>` |

At each storage site, the caller wraps the returned value:
```rust
let resolved = ctx.resolve_environment(scenario, &t_eval)?;
let env: Arc<dyn EnvironmentQuery> = Arc::new(resolved);
```

`SharedPropagationContext::ModelOnly` has no environment field and is
unchanged. Code that pattern-matches on `ScenarioResolved` continues to
do so — only the field type changes.

### Acceptance

- All 18 consumer files (per Phase 3 table) have zero direct
  `ResolvedEnvironment` in function signatures or stored fields.
  3 construction sites (resolution.rs, providers/mod.rs, context.rs)
  are exempt.
- Perturbation files (6) use `&impl ProviderQuery`, not the full supertrait.
- A test constructs a mock implementing only `ProviderQuery` to verify the
  perturbation builder path.
- All existing integration tests pass.

---

## 4. FrameEngine: Trait-Dispatched Frame Transforms

### Current

`transform_frame_data()` in
`native/core/src/environment/frames/engines/mod.rs` is a monolithic match
dispatching on `(FrameOrigin, FrameAxes)` pairs to 6 private engine modules.
Adding a frame type requires editing this function.

The match arms and their priority (specific before general):

| Priority | Match pattern | Module |
|----------|--------------|--------|
| 1 | `(Sun, Inertial(J2000))` | `sun_inertial` |
| 2 | `(_, Inertial(_))` | `body_inertial` |
| 3 | `(SystemBarycenter, Synodic)` | `cr3bp_rotating` |
| 4 | `(_, Synodic)` | `body_orbital_rotating` |
| 5 | `(_, BodyFixed)` | `body_fixed_rotating` |
| 6 | `(_, LocalOrbital(Lvlh/Rtn/Qsw))` | `local_orbital` with `rsw_basis_from_rv` |
| 7 | `(_, LocalOrbital(Vnb/Tnw))` | `local_orbital` with `vnb_basis_from_rv` |
| 8 | `(_, Unknown)` | error |

### Target

New trait and registry in
`native/core/src/environment/frames/engines/mod.rs`:

```rust
pub(crate) trait FrameEngine: Send + Sync {
    /// Return true if this engine handles the given frame.
    fn accepts(&self, frame: &Frame) -> bool;

    fn transform(
        &self,
        ctx: &Context<'_>,
        frame: &Frame,
        frame_ctx: &FrameContext<'_>,
    ) -> LeibnizResult<FrameTransformResult>;
}

pub(crate) struct FrameEngineRegistry {
    engines: Vec<Box<dyn FrameEngine>>,
}

impl FrameEngineRegistry {
    pub(crate) fn new() -> Self {
        let mut reg = Self { engines: Vec::new() };
        // Registration order = match priority. Specific before general.
        reg.engines.push(Box::new(sun_inertial::SunInertialEngine));
        reg.engines.push(Box::new(body_inertial::BodyInertialEngine));
        reg.engines.push(Box::new(cr3bp_rotating::Cr3bpRotatingEngine));
        reg.engines.push(Box::new(body_orbital_rotating::BodyOrbitalRotatingEngine));
        reg.engines.push(Box::new(body_fixed_rotating::BodyFixedRotatingEngine));
        reg.engines.push(Box::new(local_orbital::LocalOrbitalEngine));
        reg
    }

    pub(crate) fn transform(
        &self,
        ctx: &Context<'_>,
        frame: &Frame,
        frame_ctx: &FrameContext<'_>,
    ) -> LeibnizResult<FrameTransformResult> {
        for engine in &self.engines {
            if engine.accepts(frame) {
                return engine.transform(ctx, frame, frame_ctx);
            }
        }
        Err(LeibnizError::validation(
            format!("no frame engine accepts frame axes {:?}", frame.axes),
        ))
    }
}
```

Each existing private module wraps its `transform()` function in a unit
struct implementing `FrameEngine`. Example for `sun_inertial`:

```rust
// native/core/src/environment/frames/engines/sun_inertial.rs

pub(super) struct SunInertialEngine;

impl FrameEngine for SunInertialEngine {
    fn accepts(&self, frame: &Frame) -> bool {
        matches!(
            (&frame.origin, &frame.axes),
            (FrameOrigin::Sun, FrameAxes::Inertial(InertialAxes::J2000))
        )
    }

    fn transform(
        &self,
        ctx: &Context<'_>,
        frame: &Frame,
        frame_ctx: &FrameContext<'_>,
    ) -> LeibnizResult<FrameTransformResult> {
        transform(ctx, frame, frame_ctx) // existing function
    }
}
```

`LocalOrbitalEngine` handles both Lvlh/Rtn/Qsw and Vnb/Tnw by selecting
the basis function inside its `transform()` impl, matching the current
inline match on `LocalOrbitalType`.

### Replacement

`transform_frame_data()` becomes:

```rust
pub(crate) fn transform_frame_data(
    ctx: &Context<'_>,
    frame: &Frame,
    frame_ctx: &FrameContext<'_>,
) -> LeibnizResult<FrameTransformResult> {
    FrameEngineRegistry::new().transform(ctx, frame, frame_ctx)
}
```

Use `LazyLock` to cache the registry. Constructing 6 `Box` allocations
per frame transform call is wasteful in batch propagation hot paths:

```rust
use std::sync::LazyLock;

static FRAME_ENGINES: LazyLock<FrameEngineRegistry> = LazyLock::new(FrameEngineRegistry::new);

pub(crate) fn transform_frame_data(
    ctx: &Context<'_>,
    frame: &Frame,
    frame_ctx: &FrameContext<'_>,
) -> LeibnizResult<FrameTransformResult> {
    FRAME_ENGINES.transform(ctx, frame, frame_ctx)
}
```

### Acceptance

- `transform_frame_data()` has zero match arms.
- Each engine module contains a unit struct implementing `FrameEngine`.
- Adding a new frame type requires: (1) new module, (2) one `push` line.
- All frame transformation tests pass.
