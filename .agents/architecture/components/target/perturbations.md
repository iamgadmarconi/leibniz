# Target: Perturbation Composition Cleanup

Addresses code duplication in drag perturbations, scattered `Option<Arc<T>>`
provider parameters, and runtime `unreachable!()` guards.

## Industry Precedent

- **Orekit `ForceModel`**: Flat list composition via
  `propagator.addForceModel(fm)`. Each model implements
  `addContribution(SpacecraftState, TimeDerivativesEquations)`, pushing
  acceleration into a shared accumulator. No decorator chain. Forces are
  peer strategies. Our `Perturbation` trait follows this pattern.
- **Nyx `AccelModel` / `ForceModel` split**: Separates orbit-only
  accelerations (gravity harmonics, point masses) from spacecraft-dependent
  forces (SRP, drag). `OrbitalDynamics` holds `Vec<Arc<dyn AccelModel>>`;
  `SpacecraftDynamics` adds `Vec<Arc<dyn ForceModel>>`. This two-tier split
  informs our `PerturbationProviders` bundling.
- **Basilisk `DynamicEffector` / `StateEffector`**: Stateless force providers
  vs. stateful ODE components. Both accumulate into `sumForceExternal_N`.
  The separation is clean and maps to our existing perturbation vs.
  mass-augmented dynamics split.
- **GMAT `ODEModel`**: Classic Composite. Holds `std::vector<PhysicalModel*>`,
  iterates and sums `GetDerivatives()`. Simple but no ordering guarantee.

Cross-references:
- [../current/dynamics.md](../current/dynamics.md) — dynamics preparation and composition
- [../current/environment.md](../current/environment.md) — provider resolution

---

## 1. Drag Duplication Elimination

### Current

`native/core/src/dynamics/dynamics/perturbations/drag.rs` implements two
methods on `DragWithAtmosphereModel`:

- `add_acceleration(&self, t, r, v, a_out)` — uses `position_at`,
  `velocity_at`, `rotation_at` on the stored providers
- `add_acceleration_in_step(&self, t, r, v, step, a_out)` — uses
  `position_at_in_step`, `velocity_at_in_step`, `rotation_at_in_step`

The two method bodies are ~100% identical except for the 3 provider method
names called. This is the largest single instance of code duplication
flagged by the audit.

### Target

Unify into a single generic implementation:

```rust
// native/core/src/dynamics/dynamics/perturbations/drag.rs

impl DragWithAtmosphereModel {
    fn add_acceleration_impl(
        &self,
        t: f64,
        r: &[f64; 3],
        v: &[f64; 3],
        step: Option<&mut PerturbationStepContext>,
        a_out: &mut [f64; 3],
    ) {
        // single implementation using step.is_some() to choose provider path
        let body_pos = match &step {
            Some(s) => self.ephemeris.position_at_in_step(t, s),
            None => self.ephemeris.position_at(t),
        };
        // ... rest of shared logic
    }
}
```

The `Perturbation` trait methods `acceleration()` and
`acceleration_with_context()` both delegate to `add_acceleration_impl()`.

### Migration

1. Create `add_acceleration_impl()` with `step: Option<&mut PerturbationStepContext>`.
2. `acceleration()` calls `add_acceleration_impl(t, r, v, None, a_out)`.
3. `acceleration_with_context()` calls
   `add_acceleration_impl(t, r, v, Some(step), a_out)`.
4. Delete the duplicated method body.

### Acceptance

- `drag.rs` contains exactly one drag-force computation loop.
- No behavior change: all drag perturbation tests pass.
### 1b. Gravity Duplication Elimination

Same duplication pattern as drag, but implemented as **Perturbation trait
methods** (not inherent methods). `gravity.rs` has `acceleration()` (line
162) and `acceleration_with_context()` (line 191) with duplicated body
position lookup logic. Apply the same `_impl(step: Option<...>)`
unification. Because these are trait methods, the `_impl` helper is an
inherent method on `GravityModelPerturbation` that both trait methods call:

`gravity_spherical_harmonic.rs` owns the validated coefficient-backed model
and is outside this point/zonal-gravity duplication fix.

**Acceptance:** `gravity.rs` contains exactly one gravity-force computation
loop. Both trait methods delegate to the shared `_impl`. All gravity tests
pass.

---

## 2. PerturbationContext Struct

### Current

Perturbation constructors (`GravityModelPerturbation::new()`,
`DragWithAtmosphereModel::new()`, `SolarRadiationPressure::new()`) accept
individual `Option<Arc<EphemerisProvider>>` and
`Option<Arc<RotationProvider>>` parameters. This creates:

- 3-5 parameter constructors
- Repeated `None` checking in hot paths
- No shared type for the provider bundle

### Target

Bundle providers into a context struct in
`native/core/src/dynamics/dynamics/perturbations/mod.rs`:

```rust
/// `EphemerisProvider` and `RotationProvider` are concrete structs
/// (not traits). See trait-contracts.md ProviderQuery for rationale.
pub(crate) struct PerturbationProviders {
    pub ephemeris: Option<Arc<EphemerisProvider>>,
    pub rotation: Option<Arc<RotationProvider>>,
    pub sun: Option<Arc<EphemerisProvider>>,
    pub central_body_rotation: Option<Arc<RotationProvider>>,
}

impl PerturbationProviders {
    pub fn from_providers(env: &impl ProviderQuery, body_id: &BodyId) -> Self {
        Self {
            ephemeris: env.body_provider(body_id).cloned(),
            rotation: env.rotation_provider(body_id).cloned(),
            sun: env.sun_provider().cloned(),
            central_body_rotation: env.central_body_rotation().cloned(),
        }
    }
}
```

The builder calls `from_providers()` **once per perturbation body** —
creating one `PerturbationProviders` per `PerturbationConfig` entry.
Each perturbation constructor receives the providers for its specific
body. This is NOT "once per environment resolution."

Perturbation constructors change from individual `Option<Arc<_>>` params
to a single `providers: &PerturbationProviders`.

### Migration

1. Define `PerturbationProviders` in `perturbations/mod.rs`.
2. Add `from_providers()` constructor.
3. Update `GravityModelPerturbation`, `DragWithAtmosphereModel`, and
   `SolarRadiationPressure` constructors to accept `&PerturbationProviders`.
4. Update `build.rs` (perturbation builder) to construct
   `PerturbationProviders` once and pass to each perturbation.

### Acceptance

- No perturbation constructor accepts more than 2 `Option<Arc<_>>` params.
- `PerturbationProviders` is constructed once per perturbation body (not
  once per environment resolution).
- All perturbation tests pass.

---

## 3. Config Unreachable Elimination

### Current

The old config-enum downcast guards in gravity, drag, and spherical-harmonic
construction are gone. The builder now passes variant-specific validated
configuration, so the compiler enforces the branch instead of relying on an
`unreachable!()` assertion.

### Target

Change the builder to pass the variant-specific config directly:

```rust
// Instead of:
fn build_gravity(config: PerturbationConfig) -> Box<dyn Perturbation> {
    match config {
        PerturbationConfig::Gravity(g) => GravityModelPerturbation::new(g),
        _ => unreachable!(),
    }
}

// Target:
fn build_gravity(config: GravityConfig) -> Box<dyn Perturbation> {
    GravityModelPerturbation::new(config)
}
```

Each perturbation's constructor accepts its concrete config type, not the
wrapper enum. The match-and-unwrap happens once in the builder dispatch,
not inside each perturbation.

### Migration

1. Change each perturbation constructor to accept its concrete config type:
   - `GravityModelPerturbation::new(config: GravityConfig, ...)`
   - `DragWithAtmosphereModel::new(config: DragConfig, ...)`
   - `SolarRadiationPressure::new(config: SrpConfig, ...)`
   - `Egm2008Perturbation::new(config: Egm2008Config, ...)`
2. The builder in `build.rs` matches `PerturbationConfig` once and passes
   the inner value.
3. Remove all `unreachable!()` guards from perturbation constructors.

### Acceptance

- Zero `unreachable!()` calls in any perturbation source file.
- Each perturbation constructor takes its concrete config, not the enum.
- All tests pass.
