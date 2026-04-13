# Target: Environment Decomposition

Addresses the `ResolvedEnvironment` God Object (20 non-test methods, 5 mixed concerns)
and its monolithic validation function.

## Industry Precedent

- **Orekit `DataContext`**: The interface providing `getTimeScales()`,
  `getFrames()`, `getCelestialBodies()`, `getGravityFields()` is the same
  query-facet pattern we apply via `EnvironmentQuery`. Orekit's lesson: a
  global `DataContext.getDefault()` existed first; the DI escape hatch
  (`@DefaultDataContext` annotation) was added later. We start with DI.
- **Nyx `Arc<Almanac>`**: Single shared dependency threaded through every
  `eom()` call. Lightweight, clone-cheap. Our `Arc<dyn EnvironmentQuery>`
  follows the same injection shape.
- **GMAT `SolarSystem`**: Registry with `AddBody()`/`GetBody()`. Passed
  through `Sandbox`. No interface abstraction — a cautionary example of
  what happens without a query trait (consumers tightly coupled to the
  concrete registry).

Cross-references:
- [../current/environment.md](../current/environment.md) — current surface
- [trait-contracts.md](trait-contracts.md) — EnvironmentQuery trait definition

---

## 1. Environment Facet Trait Adoption

See [trait-contracts.md section 3](trait-contracts.md). All 22 consumer
files switch from `&ResolvedEnvironment` to the narrowest applicable facet
trait (`&impl ProviderQuery`, `&impl DynamicsQuery`,
`&(impl BodyQuery + ProviderQuery)`, or `&impl EnvironmentQuery`).

`ResolvedEnvironment` struct stays unchanged internally. It implements all
five traits. The facets are the consumer-facing boundary; the struct is
the resolution-facing implementation.

### Canonical Contract (single source of truth)

The injection boundary works as follows — no other variant is valid:

1. `Context::resolve_environment(...)` returns `ResolvedEnvironment` by
   value. `ResolvedEnvironment` wraps `Arc<ResolvedEnvironmentData>`
   internally, so clone is cheap. This is the ONLY site that constructs
   the concrete type.
2. The caller wraps for storage via
   `let env: Arc<dyn EnvironmentQuery> = Arc::new(resolved);`
   or passes `&resolved` to a function taking `&impl SomeFacet`.
3. No function outside `resolution.rs`, `providers/mod.rs`, and
   `context.rs` has `ResolvedEnvironment` in its signature — not as
   `&`, not as `Arc<>`, not as a field type. (`providers/mod.rs` is
   exempt because it re-exports the concrete type for these 2 sites.)
4. Each consumer function takes the narrowest facet trait per the table in
   [trait-contracts.md section 3](trait-contracts.md).
5. `PerturbationProviders::from_providers()` takes `&impl ProviderQuery`,
   NOT `&impl EnvironmentQuery`. See [perturbations.md](perturbations.md).
6. `mission/objectives/types.rs` currently stores `ResolvedEnvironment` as
   a field. Target: store `Arc<dyn EnvironmentQuery>` instead.

**Test exemption:** `#[cfg(test)]` code may construct
`ResolvedEnvironment::new()` directly (e.g., `planner.rs:733`). Tests
need concrete types for setup. The facet migration applies only to
production code paths.

This contract is the authoritative reference. If context.md,
perturbations.md, or any other doc conflicts with this list, this list
wins.

---

## 2. Validation Extraction

### Current

`validate_complete_for_scenario()` in
`native/core/src/dynamics/dynamics/providers/resolution.rs` is a single
function mixing 5 distinct validation concerns in nested loops:

1. Body-order validation (all scenario bodies resolved)
2. Scenario body-set validation (required bodies present)
3. Environment requirements validation (vector/rotation handles present)
4. Perturbation spec validation (perturbation bodies have providers)
5. Dynamics-specific validation (e.g., CR3BP mass-ratio present)

### Target

Extract into composable validators in a new file
`native/core/src/dynamics/dynamics/providers/validation.rs`:

Validators run at construction time against the concrete struct. Facet
adoption does not apply here — these functions execute before the trait
boundary exists.

```rust
pub(crate) fn validate_body_order(
    scenario: &ScenarioSpec,
    env: &ResolvedEnvironment,
) -> LeibnizResult<()>;

pub(crate) fn validate_scenario_bodies(
    scenario: &ScenarioSpec,
    env: &ResolvedEnvironment,
) -> LeibnizResult<()>;

pub(crate) fn validate_requirements(
    requirements: &EnvironmentResolutionRequirements,
    env: &ResolvedEnvironment,
) -> LeibnizResult<()>;

pub(crate) fn validate_perturbations(
    perturbations: &[ResolvedPerturbationSpec],
    env: &ResolvedEnvironment,
) -> LeibnizResult<()>;

pub(crate) fn validate_dynamics(
    dynamics: &ResolvedDynamicsData,
    scenario: &ScenarioSpec,
) -> LeibnizResult<()>;
```

`validate_complete_for_scenario()` becomes a compositor:

```rust
pub(crate) fn validate_complete_for_scenario(
    scenario: &ScenarioSpec,
    env: &ResolvedEnvironment,
    requirements: &EnvironmentResolutionRequirements,
) -> LeibnizResult<()> {
    validate_body_order(scenario, env)?;
    validate_scenario_bodies(scenario, env)?;
    validate_requirements(requirements, env)?;
    validate_perturbations(&env.perturbations, env)?;
    if let Some(dynamics) = &env.dynamics {
        validate_dynamics(dynamics, scenario)?;
    }
    Ok(())
}
```

### Migration

1. Create `native/core/src/dynamics/dynamics/providers/validation.rs`.
2. Move each validation concern from `validate_complete_for_scenario()` into
   its own function.
3. Replace original function body with sequential calls.
4. Add `mod validation;` to `providers/mod.rs`.
5. Each extracted validator is independently unit-testable.

### Acceptance

- `validate_complete_for_scenario()` body is < 10 lines (sequential calls).
- Each extracted validator has at least one unit test.
- No behavior change: all existing validation tests pass.

---

## 3. EGM Path Resolution

### Current

`resolve_default_egm_coeff_path()` in `resolution.rs` reads
`LEIBNIZ_DATA` environment variable with a hardcoded `EGM_COEFF_FILES` array.
This is hidden global state. Not injectable. Hard to test.

### Target

Inject the path resolver at construction time:

```rust
pub(crate) trait EgmPathResolver: Send + Sync {
    fn resolve(&self, body_name: &str) -> LeibnizResult<String>;
}

pub(crate) struct EnvVarEgmPathResolver;

impl EgmPathResolver for EnvVarEgmPathResolver {
    fn resolve(&self, body_name: &str) -> LeibnizResult<String> {
        // current logic: read LEIBNIZ_DATA env, search EGM_COEFF_FILES
    }
}
```

`EnvironmentResolutionRequirements` (defined at
`native/core/src/dynamics/dynamics/providers/resolution.rs:327`; a struct
with builder methods like `with_rotation_body()`, `default()`) gains an
optional `egm_path_resolver: Option<Arc<dyn EgmPathResolver>>` field.
When `None`, `EnvVarEgmPathResolver` is used. Tests pass a mock.

Builder method (follows existing builder pattern on the struct):

```rust
impl EnvironmentResolutionRequirements {
    pub(crate) fn with_egm_resolver(
        mut self,
        resolver: Arc<dyn EgmPathResolver>,
    ) -> Self {
        self.egm_path_resolver = Some(resolver);
        self
    }
}
```

Production code does not call this method — it uses the `None` default
which falls back to `EnvVarEgmPathResolver`. Tests use it to inject
a mock resolver without requiring `LEIBNIZ_DATA` to be set.

### Migration

1. Create trait + default impl in a new file
   `native/core/src/dynamics/dynamics/providers/egm.rs`.
2. Add `mod egm;` to `providers/mod.rs`.
3. Move env-var reading logic from `resolution.rs` into
   `EnvVarEgmPathResolver`.
4. Wire the resolver into the EGM2008 perturbation resolution path.

### Acceptance

- `resolution.rs` does not read any environment variable directly.
- A test constructs a mock `EgmPathResolver` and resolves an EGM2008
  perturbation without `LEIBNIZ_DATA` set.
- Production path is unchanged (env-var resolver is the default).
