# Transfers Architecture — Target State

Cross-doc refs:
- [../current/transfers.md](../current/transfers.md) — current surface
- [../current/context.md](../current/context.md) — Context

Note: `scan.rs` adopts facet traits per
[trait-contracts.md section 3](trait-contracts.md). This includes changing
the stored `environment: ResolvedEnvironment` field in
`PlanningBodyTransferScanRequest` to `environment: Arc<dyn EnvironmentQuery>`
(see trait-contracts.md stored-field migration table). No algorithmic
changes to the scan logic are prescribed here.
- [../current/scenario.md](../current/scenario.md) — ScenarioSpec
- [../current/trajectory.md](../current/trajectory.md) — Trajectory
- [trait-contracts.md](trait-contracts.md) — EnvironmentQuery
- [cleanup.md](cleanup.md) — Kepler magic constants, Tisserand constants

## Current Assessment

The two-lane architecture (direct utilities vs service-backed workflows) is
sound. No changes to the public boundary.

## New Targets

### Kepler Module Type Safety

`native/core/src/dynamics/transfers/kepler/`:

1. Replace `[f64; 6]` Keplerian elements with a named struct:
   ```rust
   /// Classical orbital elements.
   /// All angles in radians. Semi-major axis in km.
   pub struct OrbitalElements {
       pub sma: f64,       // semi-major axis [km]
       pub ecc: f64,       // eccentricity [-]
       pub inc: f64,       // inclination [rad]
       pub raan: f64,      // right ascension of ascending node [rad]
       pub aop: f64,       // argument of periapsis [rad]
       pub anomaly: f64,   // true anomaly [rad]
   }

   impl OrbitalElements {
       pub fn from_array(a: [f64; 6]) -> Self {
           Self { sma: a[0], ecc: a[1], inc: a[2], raan: a[3], aop: a[4], anomaly: a[5] }
       }
       pub fn to_array(&self) -> [f64; 6] {
           [self.sma, self.ecc, self.inc, self.raan, self.aop, self.anomaly]
       }
       pub fn is_circular(&self, tol: f64) -> bool { self.ecc < tol }
       pub fn is_hyperbolic(&self) -> bool { self.ecc >= 1.0 }
   }
   ```
2. Extract magic constants (see [cleanup.md section 3](cleanup.md)):
   `ECCENTRICITY_THRESHOLD`, `NEAR_CIRCULAR_TOL`, `CONVERGENCE_TOL`.

**Precedent**: Orekit `KeplerianOrbit` stores named fields (a, e, i, pa,
raan, anomaly) with typed accessors and conversion methods. GMAT
`Spacecraft` uses `enum MultipleReps` with six coordinate representations.
Both avoid raw `double[6]` for orbital elements.

### Lambert Solver Trait

`native/core/src/dynamics/transfers/lambert/service.rs` hard-codes calls
to `izzo::solve()` and `lancaster_blanchard::solve()`.

Existing types (already defined, no changes):
- `LambertRequest` in `lambert/request.rs:9` — holds `r1`, `r2`, `tof`, `mu`, etc.
- `LambertSolution` in `lambert/types.rs:77` — holds transfer paths
- `LambertSolveError` in `lambert/types.rs:85` — `pub(crate)` enum

New trait in `native/core/src/dynamics/transfers/lambert/types.rs`:

```rust
pub(crate) trait LambertSolver: Send + Sync {
    fn solve(&self, request: &LambertRequest) -> Result<LambertSolution, LambertSolveError>;
}
```

Unit structs in their existing modules:

```rust
// lambert/izzo.rs
pub(crate) struct IzzoSolver;
impl LambertSolver for IzzoSolver {
    fn solve(&self, request: &LambertRequest) -> Result<LambertSolution, LambertSolveError> {
        solve(request) // existing function
    }
}

// lambert/lancaster_blanchard.rs
pub(crate) struct LancasterBlanchardSolver;
impl LambertSolver for LancasterBlanchardSolver { ... }
```

`LambertService::solve()` changes from hard-coded dispatch to trait-based
dispatch. The existing tri-state error semantics are preserved:
`DegenerateGeometry` (collinear/zero-magnitude endpoints) fails
immediately without fallback, because the geometry is fundamentally
invalid for any solver. Only `NoSolution` / `NumericalFailure` trigger
fallback to the next solver.

```rust
pub fn solve(request: LambertRequest) -> LeibnizResult<LambertSolution> {
    request.validate()?;
    let solvers: &[&dyn LambertSolver] = &[&IzzoSolver, &LancasterBlanchardSolver];
    let mut last_err = None;
    for solver in solvers {
        match solver.solve(&request) {
            Ok(solution) => return Ok(solution),
            Err(LambertSolveError::DegenerateGeometry(msg)) => {
                return Err(LeibnizError::validation(msg));
            }
            Err(e) => last_err = Some(e),
        }
    }
    Err(map_solve_error(last_err.unwrap()))
}
```

### MgaStateProvider Trait (Existing)

`MgaStateProvider` is an existing trait at
`native/core/src/dynamics/transfers/mga/provider.rs:9`:

```rust
pub trait MgaStateProvider: Send + Sync {
    fn body(&self, idx: usize) -> LeibnizResult<&BodyEphemerisTable>;
    fn state_at(&self, idx: usize, et: f64) -> LeibnizResult<[f64; 6]>;
}

pub type SharedStateProvider = Arc<dyn MgaStateProvider>;
```

This trait is retained through `TableStateProvider`. The optional custom-target
provider seam was removed; current MGA construction accepts one exact table
set and `create_state_provider` returns that table-backed implementation.

### Historical Rejected Proposal: Custom-Target Provider Split

The following split was proposed before the custom-target seam was deleted. It
is preserved only as historical design evidence and is not a current source
map or implementation instruction.

`native/core/src/dynamics/transfers/mga/provider.rs` line 40:

Current struct:
```rust
pub(crate) struct ExactStateProvider {
    bodies: Vec<BodyEphemerisTable>,
    custom_target: Option<CustomTargetState>,
}
```

Split into:

```rust
// mga/provider.rs — standard ephemeris only
pub(crate) struct ExactStateProvider {
    bodies: Vec<BodyEphemerisTable>,
}

impl MgaStateProvider for ExactStateProvider {
    fn body(&self, idx: usize) -> LeibnizResult<&BodyEphemerisTable> {
        self.bodies.get(idx).ok_or_else(|| ...)
    }
}

// mga/custom_target.rs — new file
/// Adapter for MGA sequences that include a custom propagated target.
/// Holds both standard body ephemeris tables (for non-custom legs)
/// AND the custom target state (for the custom-target leg). This is
/// necessary because a single MGA sequence may mix standard gravity-
/// assist legs with a custom-target arrival.
pub(crate) struct CustomTargetStateAdapter {
    bodies: Vec<BodyEphemerisTable>,
    custom: CustomTargetState,
}

impl MgaStateProvider for CustomTargetStateAdapter {
    fn body(&self, idx: usize) -> LeibnizResult<&BodyEphemerisTable> {
        // Return custom target's table for the target index,
        // standard body tables for all other indices.
        if idx == self.custom.target_index {
            Ok(&self.custom.ephemeris_table)
        } else {
            self.bodies.get(idx).ok_or_else(|| ...)
        }
    }
}
```

The factory function replaces the current `ExactStateProvider::new()`
(provider.rs:72) which takes `Option<MgaCustomTargetSpec>`. After the
split, the factory moves to `mga/provider.rs`:

```rust
/// Creates the appropriate MgaStateProvider based on whether a custom
/// target is specified. Called from MgaProblemDefinition::from_explicit_ephemeris
/// (problem.rs:106).
pub(crate) fn create_state_provider(
    bodies: Vec<BodyEphemerisTable>,
    custom_target: Option<MgaCustomTargetSpec>,
) -> SharedStateProvider {
    match custom_target {
        Some(spec) => Arc::new(CustomTargetStateAdapter::new(bodies, spec)),
        None => Arc::new(ExactStateProvider::new(bodies)),
    }
}
```

### Tisserand Newton Solver Abstraction

`native/core/src/dynamics/transfers/tisserand/mod.rs`:
`solve_ra_from_tisserand()` embeds Newton iteration with hardcoded
tolerances. Extract to named constants:

```rust
const NEWTON_MAX_ITER: usize = 50;
const NEWTON_CONVERGENCE_TOL: f64 = 1e-6;
const NEWTON_STEP_TOL: f64 = 1e-3;
```

Do NOT parameterize via function arguments. These are algorithm internals,
not user-facing tuning knobs.

### OrbitalElements Cross-Layer Scope

`OrbitalElements` replaces `[f64; 6]` ONLY within `native/core/src/dynamics/transfers/kepler/`.

Other layers that use `[f64; 6]` for orbital element data:
- `native/core/src/mission/recipes/element.rs` (line ~25)
- `native/core/src/mission/recipes/body.rs` (line ~19)
- `native/bindings/src/modules/dynamics/transfers.rs`

These stay as `[f64; 6]` for now. The kepler module provides
`OrbitalElements::from_array()` and `to_array()` for boundary conversion.
Do NOT propagate the value type through recipe or binding layers in this
refactoring round — that is a separate, larger migration.

Python already has typed representations (`KeplerianElements` dataclass in
`python/src/leibniz/api/dynamics/elements.py`). The Python types stay
unchanged. Binding-layer conversion between Python and native uses array
form at the FFI boundary.

### Acceptance

- `ExactStateProvider` handles only ephemeris; custom target logic is in
  `CustomTargetStateAdapter`.
- `OrbitalElements` struct replaces `[f64; 6]` in the kepler module's
  public and internal interfaces.
- `[f64; 6]` in recipe and binding layers is unchanged (boundary conversion
  via `from_array`/`to_array`).
- `LambertSolver` trait exists; `LambertService` dispatches through it.
- Zero bare numeric tolerance literals in kepler and tisserand modules.
- All transfer tests pass.

### Lambert Arc Rendering Strategy

`LambertPropagationBodyLookup` is a transfer strategy that solves a
named-body Lambert AND renders the resulting two-body arc plus body
ephemeris over the transfer window. It mirrors the
`MgaSolutionPropagation` pattern for the single-leg case so the
solve-then-render workflow is consistent across both lanes.

Implementation reuses existing native primitives:

- `LambertService::solve()` for the boundary-value solve.
- `sample_two_body_segment()` from `mga/propagation.rs` for the Kepler
  arc samples (`(state0 = [r0; v1], dt = tof, mu, samples_per_arc)`).
- `materialize_body_ephemeris()` from `service.rs` for body trajectories
  in the central-body frame.

Surface (additive only — does not change `LambertBodyLookup`):

- `TransferSpec::lambert_propagation_body_lookup(...)` in `types.rs`.
- `TransferStrategySpec::LambertPropagationBodyLookup { …, samples_per_arc }`
  variant.
- `LambertPropagationBodyLookupTransferResult` with `solution`,
  `central_body`, `mu`, `departure_body`, `arrival_body`, `*_epoch`,
  `*_state`, `trajectory: Trajectory`, `body_ephemeris: Vec<NamedTrajectory>`.
- `TransferOutcome::LambertPropagationBodyLookup(...)` variant.
- `TransferStrategyId::LambertPropagationBodyLookup` registry entry.
- `LambertPropagationBodyLookupRequest` (request layer) with
  `samples_per_arc: usize` and the same scenario-backed normalization as
  `LambertBodyLookupRequest`.
- Bindings: `LambertTransferPropagationResult` pyclass and
  `solve_lambert_propagation_transfer` pyfunction.
- Python: `Transfer.propagate_lambert(*, ctx, samples_per_arc=400)`.

The "solve only" `LambertBodyLookup` variant remains the canonical
direct-numeric utility for callers that don't need arc rendering (e.g.
porkchop sweeps that already evaluate many Lambert solves and only need
the scalar fields).

### Porkchop Result Enrichment

`LambertPorkchopSolution` and the `PorkchopResult` binding carry the
`departures`/`arrivals` ET arrays (from the request) plus
`best_departure_epoch`/`best_arrival_epoch` derived from the best-cell
indices. This eliminates a class of consumer-side bugs where the
porkchop axes had to be reconstructed from the request via the same
`linspace` formula `Transfer.porkchop` already uses internally.
