# Target: Analysis Components (Access + Coverage)

Owns the facet-trait migration for `analysis/access/` and
`analysis/coverage/`.

Cross-references:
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
