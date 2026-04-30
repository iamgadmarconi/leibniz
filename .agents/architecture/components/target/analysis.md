# Target: Analysis Components (Access + Coverage)

Owns the facet-trait migration and grid-computation boundaries for
`analysis/access/` and `analysis/coverage/`.

Cross-references:
- [../current/analysis.md](../current/analysis.md) - current analysis surface
- [../current/environment.md](../current/environment.md) — current environment surface
- [trait-contracts.md](trait-contracts.md) — facet trait definitions
- [environment.md](environment.md) — canonical contract (section 1)
- [spacecraft.md](spacecraft.md) — StateProvider wrapper cleanup

---

## 1. Access Service: Facet Adoption

### Current

`native/core/src/analysis/access/service.rs` line 151:
```rust
fn resolve_endpoint(
    spec: &AccessEndpointSpec,
    scenario: &ScenarioSpec,
    environment: &ResolvedEnvironment,
    time_origin_epoch: f64,
) -> LeibnizResult<Box<dyn StateProvider>>
```

### Target

```rust
fn resolve_endpoint(
    spec: &AccessEndpointSpec,
    scenario: &ScenarioSpec,
    environment: &(impl BodyQuery + ProviderQuery),
    time_origin_epoch: f64,
) -> LeibnizResult<Box<dyn StateProvider>>
```

`resolve_endpoint()` uses body lookups (`resolved_body_by_name`,
`body_provider_by_name`) and provider queries. It does not need dynamics
data or perturbation configs. The `BodyQuery + ProviderQuery` facet is
the narrowest fit.

`AccessService::compute()` is the only public method. It does NOT take
`&ResolvedEnvironment` directly — it calls `Context::resolve_environment()`
internally and passes the result to the private `resolve_endpoint()`.
After migration, `resolve_endpoint()` takes `&(impl BodyQuery + ProviderQuery)`
and `compute()` needs no signature change.

### Acceptance

- Zero `ResolvedEnvironment` in `analysis/access/service.rs` signatures
  (both public and private).
- All access analysis tests pass.

---

## 2. Coverage Service: Facet Adoption

### Current

`native/core/src/analysis/coverage/service.rs` line 138:
```rust
fn trajectory_body_fixed_states(
    trajectory: &Trajectory,
    reference_body: &str,
    environment: &ResolvedEnvironment,
    scenario_epoch: f64,
    trajectory_epoch: f64,
) -> LeibnizResult<Vec<Vec<f64>>>
```

### Target

```rust
fn trajectory_body_fixed_states(
    trajectory: &Trajectory,
    reference_body: &str,
    environment: &(impl BodyQuery + ProviderQuery),
    scenario_epoch: f64,
    trajectory_epoch: f64,
) -> LeibnizResult<Vec<Vec<f64>>>
```

Coverage service uses body lookups and rotation providers for frame
transforms. Same `BodyQuery + ProviderQuery` facet as access.

### Acceptance

- Zero `ResolvedEnvironment` in `analysis/coverage/service.rs` signatures.
- All coverage analysis tests pass.

---

## 3. StateProvider Wrapper Cleanup

**Authoritative doc:** [spacecraft.md](spacecraft.md) owns this
target. This section is a cross-reference only.

Delete `ResolvedBodyStateProvider` and `ResolvedSurfacePointStateProvider`
from `analysis/access/service.rs`. Replace with direct use of existing
`StateProvider` impls defined in `analysis/access/provider.rs` (on
`CelestialBody`, `SurfacePoint`, `Trajectory`, `GroundStationSpec`),
plus one `EphemerisStateAdapter` for raw provider wrapping.

`analysis/access/provider.rs` is not modified — it already contains
the canonical `StateProvider` trait (line 36) and all necessary impls.

### Ordering with Facet Adoption

`analysis/access/service.rs` is touched by both §1 (facet adoption) and
§3 (wrapper cleanup). Order: complete §1 first (change function
signatures to facet traits), then §3 (delete wrapper types). The wrapper
cleanup depends on the facet adoption because the new `EphemerisStateAdapter`
takes `Arc<EphemerisProvider>` (obtained via `ProviderQuery`), not
`&ResolvedEnvironment`.

---

## 4. Coverage Grid Frame Contract And Hot Path

### Current

Coverage grid has two native computation paths:

- `analysis/coverage/grid.rs` computes coverage from explicit body-fixed
  position/velocity arrays.
- `analysis/access/grid.rs` computes coverage from access primitives and
  `StateProvider` assets. This is the scenario-backed path used by
  `CoverageService::coverage_grid()`.

The access-grid path samples observer states, body-fixed-to-J2000 rotations,
cell geometry, and sensor constraints in a hot loop. It assumes the observer
state returned by each asset and the generated surface target are expressed in
the same reference-body-centered J2000 coordinate origin.

### Target

`CoverageService::coverage_grid()` owns the service-level frame normalization:

1. Resolve the reference body's rotation provider.
2. Resolve the trajectory origin body's vector provider when the trajectory
   origin differs from the reference body.
3. Reject opaque and barycentric trajectory origins for coverage grid until
   those origins have an explicit resolved-provider contract.
4. Build one normalized `Trajectory` in `Frame::body_j2000(reference_body)`
   before calling `analysis/access/grid.rs`.

`analysis/access/grid.rs` owns the optimized access-primitive grid scan:

- It may depend on `StateProvider`, `SensorSpec`, `CoverageGridSpec`, access
  constraints, and `Context`.
- It must not depend on `ResolvedEnvironment` or any environment facet trait.
- It may precompute sample times, body rotations, observer states,
  sub-satellite spatial cull data, and cell trig caches outside the per-cell
  loop.
- It must preserve access-constraint semantics, including FOV handling and
  window-edge refinement.

`analysis/coverage/scan.rs` owns shared grid-scan primitives used by both
coverage grid implementations:

- Row-major cell center generation.
- Empty-result and summary aggregation helpers.
- Spherical cap spatial culling.
- Structure-of-arrays cell trigonometry cache.

`math/numerics/math.rs` may host primitive vector/matrix helpers needed by the
analysis hot path, but those helpers must stay domain-free. Coverage-specific
geometry stays in `analysis/coverage/scan.rs` or `analysis/coverage/grid.rs`.

Non-goals for this target:

- Do not move environment resolution into grid kernels.
- Do not make `analysis/coverage/scan.rs` part of the public coverage API.
- Do not add coverage-specific semantics to generic math helpers.

### Acceptance

- `CoverageService::coverage_grid()` passes only reference-body-centered J2000
  trajectories into `analysis/access/grid.rs`.
- `analysis/access/grid.rs` contains no `ResolvedEnvironment` references and no
  environment facet trait bounds.
- Circular and rectangular FOV tests cover sub-satellite visibility and
  antipodal rejection.
- A service-level regression covers a trajectory whose origin differs from the
  coverage reference body.
- All access and coverage analysis tests pass.
