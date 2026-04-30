# Spacecraft Architecture — Target State

Cross-doc refs:
- [../current/spacecraft.md](../current/spacecraft.md) — current surface

## Current Assessment

The spacecraft model (`Spacecraft`, `SpacecraftState`, `PhysicalProperties`,
`PropulsionSystem`) is well-structured with explicit construction, validation,
and typed state layouts. No changes to the public surface.

## Industry Precedent

- **Orekit `SpacecraftState`**: Immutable value object composing `Orbit` +
  `Attitude` + mass + `DataDictionary`. Domain methods live on the type.
  Frame is carried inside `Orbit`, not separately.
- **Nyx `Spacecraft`**: Concrete struct composing `Orbit` + `Mass` +
  `SRPData` + `DragData` + `Thruster` + `GuidanceMode`. Implements the
  `State` trait for generic access. No wrapper structs — implementations
  live on the concrete types that naturally carry the data.
- **Basilisk**: Hub-and-spoke model where `HubEffector` maintains core
  states (r, v, sigma, omega). Physical properties on the hub. Separate
  `StateEffector`s add ODE state, not wrapper types.

## New Targets

### StateProvider Wrapper Cleanup

`native/core/src/analysis/access/service.rs` defines two single-use wrapper
structs:
- `ResolvedBodyStateProvider` (wraps `Arc<EphemerisProvider>`)
- `ResolvedSurfacePointStateProvider` (wraps `Arc<EphemerisProvider>`)

Both exist only to implement `StateProvider`. Since `CelestialBody` and
`SurfacePoint` already implement `StateProvider` directly (in
`native/core/src/analysis/access/provider.rs`), the wrapper structs are
redundant.

Target: Delete the wrapper structs. Have `resolve_endpoint()` return
`Box<dyn StateProvider>` by using the existing `CelestialBody` and
`SurfacePoint` implementations directly.

`CelestialBody`, `SurfacePoint`, and `Trajectory` already implement
`StateProvider` directly in `analysis/access/provider.rs`. Delete the
wrapper structs and return the existing impls from `resolve_endpoint()`.

If `resolve_endpoint()` also wraps a raw `Arc<EphemerisProvider>`
(verified: it does for body-provider lookups), create ONE adapter:

```rust
/// EphemerisProvider is a concrete struct, not a trait. No `dyn` needed.
pub(crate) struct EphemerisStateAdapter {
    provider: Arc<EphemerisProvider>,
    body_name: String,
}

impl StateProvider for EphemerisStateAdapter {
    fn state_at(&self, epoch_et: f64, ctx: &Context<'_>) -> LeibnizResult<[f64; 6]> {
        self.provider.state_at(epoch_et)
    }
    fn time_bounds(&self) -> (f64, f64) {
        // Ephemeris providers are typically unbounded (SPICE kernels cover
        // large time ranges). If EphemerisProvider gains a time_bounds()
        // method in the future, delegate to it here. For now, unbounded
        // is correct for the access analysis use case.
        (f64::NEG_INFINITY, f64::INFINITY)
    }
}
```

### Acceptance

- `ResolvedBodyStateProvider` and `ResolvedSurfacePointStateProvider` do
  not exist.
- `EphemerisStateAdapter` exists in `analysis/access/service.rs` (wraps
  raw `Arc<EphemerisProvider>` for body-provider lookups).
- All access analysis tests pass.
