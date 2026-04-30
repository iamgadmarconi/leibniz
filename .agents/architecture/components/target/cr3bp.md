# CR3BP Architecture — Target State

## Purpose

Design rules and constraints for the CR3BP surface: the native CR3BP domain
in `native/core/src/dynamics/cr3bp/**`, the shared
continuation/corrector/center-manifold/transfer code it composes with, and
the Python/PyO3 facade.

## Cross-Doc References

- [../current/dynamics.md](../current/dynamics.md)
- [../current/propagation.md](../current/propagation.md)
- [../current/transfers.md](../current/transfers.md)
- [trait-contracts.md](trait-contracts.md) — TimeReversal<M> definition
- [cleanup.md](cleanup.md) — CenterSectionCoord match extraction

## Industry Precedent

- **Nyx**: CR3BP is not a first-class module; the three-body problem is set
  up by adding point-mass `AccelModel` entries. Manifold generation and
  periodic orbit continuation are not built in. Leibniz's dedicated
  `Cr3bpService` with typed request/result boundaries is a superset.
- **Orekit**: CR3BP support via `CR3BPSystem` (since v10.0) with
  `getLibrationPoints()`, `getRealAPCoefficients()`. Initial conditions and
  families come from pre-computed data, not built-in continuation. Our
  continuation/corrector composition is more capable.
- **GMAT**: No native CR3BP module. Users construct three-body scenarios via
  N-body propagation. No libration point analysis, no manifold generation.

## Composition Rules

- Keep the Python facade thin: convert ergonomic Python values into native
  typed requests and delegate to PyO3 functions. Do not add computation in
  the Python layer.
- Reuse shared propagation (`dynamics::propagation::PropagationService`) for
  orbit-family histories. Do not duplicate propagation logic inside CR3BP.
- Route transfer and heteroclinic connection searches through
  `dynamics::transfers::TransferService`. Do not implement transfer logic
  directly in CR3BP code.
- Keep center-manifold preparation inside native core. Python and bindings
  must not perform center-manifold computation.
- Manifold generation uses native integrator dispatch directly on the CR3BP
  variational system. This is intentional — do not reroute manifold
  generation through `PropagationService`.
- Corrected initial conditions must come from `dynamics::correctors`.
- Orbit-family continuation must come from `dynamics::continuation`.
- Binding-side types remain thin wrappers. No business logic in bindings.
- All CR3BP service boundaries use typed request/result pairs.
- `state_geometry` retrieves body radii from `Context`, not global
  singletons. Registries come from Context.

## New Targets

### TimeReversal<M> Replaces TimeReversedCr3bp

`native/core/src/dynamics/cr3bp/manifolds.rs` must use
`TimeReversal<Cr3bp>` and `TimeReversal<Cr3bpVariational>` instead of the
dedicated `TimeReversedCr3bp` struct.

See [trait-contracts.md section 2](trait-contracts.md) for the generic
wrapper definition.

### CenterSectionCoord Match Extraction

`native/core/src/dynamics/center_manifold/types.rs` has 8 match blocks
on `CenterSectionCoord` repeating the same structural pattern. Extract
into `impl CenterSectionCoord` methods.

See [cleanup.md section 2](cleanup.md).

### Center Manifold Parameter Bundling

Functions `solve_energy_constraint()` (10 params) and
`lift_plane_to_center_manifold()` (10 params) in
`native/core/src/dynamics/center_manifold/map.rs` must bundle parameters
into context structs:

```rust
pub(crate) struct EnergySolveContext<'a> {
    pub variable_index: usize,
    pub fixed_values: &'a [f64],
    pub h0: f64,
    pub poly_h: &'a Poly,
    pub tables: &'a IndexTables,
    pub initial_guess: f64,
    pub expand_factor: f64,
    pub max_expand: usize,
    pub symmetric: bool,
    pub xtol: f64,
}
```

Same bundling for `lift_plane_to_center_manifold()` (same 10 params):

```rust
pub(crate) struct LiftContext<'a> {
    pub plane: &'a [f64],
    pub section_coord: CenterSectionCoord,
    pub h0: f64,
    pub poly_h: &'a Poly,
    pub tables: &'a IndexTables,
    pub initial_guess: f64,
    pub expand_factor: f64,
    pub max_expand: usize,
    pub symmetric: bool,
    pub xtol: f64,
}
```

### Acceptance

- `TimeReversedCr3bp` does not exist.
- `CenterSectionCoord` has `index()` and `extract()` methods; no external
  match blocks on it.
- No function in `center_manifold/` has more than 6 parameters.
