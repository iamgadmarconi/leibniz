# Leibniz v2: Composable API + Rust Domain Migration

## Context

The previous plan (Phases 1-5) is **complete**: we have a `Leibniz` class, result types, thread safety, typed request models, and the server partially rewired. But the current state has critical architectural problems:

1. **Monolithic `Leibniz` class** (747 lines, 20+ methods) — God object mixing propagation, transfers, MGA, CR3BP, maneuvers, ephemeris
2. **~350 lines of domain math in Python** that Rust already implements but doesn't expose (flyby, Tisserand, COE conversion)
3. **~450 lines of data marshalling** building ephemeris tables/perturbation configs in Python loops before passing to Rust
4. **3 duplicate ephemeris table builders** doing the same body×time loop
5. **Service functions doing 5-6 jobs each** (`simulate_request` 200 lines, `build_perturbation_args` 224 lines)
6. **No composable API** — perturbations and maneuvers are raw dicts, no builder pattern

This plan addresses all of it in 6 phases.

---

## Phase 1: Expose Rust Domain Functions via PyO3

Move domain math from Python to Rust by exposing functions that already exist in `native/core` but aren't bound to Python.

### 1A. Flyby Bindings

**File:** `native/python/src/bindings/transfers.rs` (add to existing)

New `#[pyfunction]`s:

| Function | Signature | Calls | Replaces |
|----------|-----------|-------|----------|
| `compute_flyby` | `(v_inf_in: [f64;3], r_p: f64, beta: f64, mu: f64) → PyDict` | `native_core::transfers::flyby::unpowered_flyby()` | `transfers/flyby.py:16-86` (70 lines) |
| `compute_departure_delta_v` | `(v_inf: f64, orbit_radius: f64, mu: f64) → PyDict` | `flyby::departure_delta_v()` | `transfers/flyby.py:89-104` |
| `compute_arrival_delta_v` | `(v_inf: f64, orbit_radius: f64, mu: f64) → PyDict` | `flyby::arrival_delta_v()` | `transfers/flyby.py:107-122` |

Import: `use native_core::transfers::flyby::{...};`
Register: in existing `transfers::register()`

### 1B. Tisserand Bindings

**File:** `native/python/src/bindings/transfers.rs`

| Function | Signature | Calls | Replaces |
|----------|-----------|-------|----------|
| `compute_tisserand_grids` | `(bodies: Vec<PyDict>, v_inf_range: [f64;2], n_vinf: usize, n_points: usize) → PyList` | `tisserand::compute_multi_body_grids()` | `transfers/tisserand.py:43-135` (90 lines) |

Each body dict: `{body_id, semi_major_axis_km, mu_body, color}`. Returns list of `{body_id, color, contours: [{v_inf, r_p_au, r_a_au}]}`.

### 1C. Kepler / COE Bindings

**File:** `native/python/src/bindings/transfers.rs`

| Function | Signature | Calls | Replaces |
|----------|-----------|-------|----------|
| `coe_to_cartesian_ta_deg` | `(a, e, i_deg, raan_deg, aop_deg, ta_deg, mu) → [f64;6]` | Wrapper over `kepler::par2ic()` with deg→rad + TA→EA | `dynamics/state.py:17-51` (35 lines) |
| `cartesian_to_coe` | `(r: [f64;3], v: [f64;3], mu) → [f64;6]` | `kepler::ic2par()` | N/A (new capability) |

### 1D. Trajectory Resampling

**New core function:** `native/core/src/interpolation.rs`

```rust
pub fn resample_matrix(source_times: &[f64], source_flat: &[f64], dim: usize, target_times: &[f64]) -> Vec<f64>
```

**New binding:** `native/python/src/bindings/propagation.rs`

| Function | Signature | Replaces |
|----------|-----------|----------|
| `resample_trajectory` | `(source_times: Array1, source_states: Array2, target_times: Array1) → Array2` | `dynamics/service.py:109-116, 216-223` |

### 1E. NativeBackend Wrappers

**File:** `python/leibniz/native.py` — add methods:

```python
def compute_flyby(self, v_inf_in, r_p, beta, mu): return self._call("compute_flyby", ...)
def compute_departure_delta_v(self, v_inf, orbit_radius, mu): ...
def compute_arrival_delta_v(self, v_inf, orbit_radius, mu): ...
def compute_tisserand_grids(self, bodies, v_inf_range, n_vinf, n_points): ...
def coe_to_cartesian_ta_deg(self, a, e, i_deg, raan_deg, aop_deg, ta_deg, mu): ...
def cartesian_to_coe(self, r, v, mu): ...
def resample_trajectory(self, source_times, source_states, target_times): ...
```

### 1F. Rewrite Python Consumers

After Rust bindings exist, rewrite:

| File | Change |
|------|--------|
| `transfers/flyby.py` | `compute_flyby()` body → catalog lookup + `native.compute_flyby(v_inf_in, r_p, beta, mu)`. Shrinks from 86→20 lines |
| `transfers/flyby.py` | `compute_departure_dv()`, `compute_arrival_dv()` → one-liner native calls |
| `transfers/tisserand.py` | `compute_tisserand_graph()` → catalog lookup + `native.compute_tisserand_grids(...)`. Shrinks from 135→25 lines |
| `dynamics/state.py` | `coe_to_cartesian()` → `native.coe_to_cartesian_ta_deg(...)`. Shrinks from 35→5 lines |
| `dynamics/service.py` | Resampling blocks (2 locations) → `native.resample_trajectory(...)` |

### Verify
```bash
maturin develop --release
python -c "from leibniz.native import NativeBackend; n = NativeBackend.get(); print(n.compute_flyby([5,0,0], 6578, 0.0, 398600.4418))"
```

---

## Phase 2: Typed Perturbation & Maneuver Objects

### 2A. Perturbation Factories

**New file:** `python/leibniz/perturbation.py` (~120 lines)

```python
class Perturbation:
    """Base for all perturbation specs."""
    def _to_config(self) -> PerturbationConfig: ...

class J2Perturbation(Perturbation):
    def __init__(self, *, degree: int = 2): ...
class EGM2008Perturbation(Perturbation):
    def __init__(self, *, degree: int = 20, order: int | None = None): ...
class DragPerturbation(Perturbation):
    def __init__(self, *, cd: float = 2.2, area_m2: float = 10.0, mass_kg: float = 1000.0, atmosphere: str = "exponential"): ...
class SRPPerturbation(Perturbation):
    def __init__(self, *, cr: float = 1.2, area_m2: float = 10.0, mass_kg: float = 1000.0): ...

# Factory functions
def j2(*, degree: int = 2) -> J2Perturbation: ...
def egm2008(*, degree: int = 20, **kwargs) -> EGM2008Perturbation: ...
def drag(*, cd: float = 2.2, **kwargs) -> DragPerturbation: ...
def srp(*, cr: float = 1.2, **kwargs) -> SRPPerturbation: ...
```

Each `_to_config()` produces the existing `PerturbationConfig` Pydantic model, so the downstream service layer is unchanged.

### 2B. Trigger Factories

**New file:** `python/leibniz/maneuver.py` (~180 lines)

```python
class Trigger:
    def _to_spec(self) -> EventTriggerSpec: ...

class AtPeriapsis(Trigger): ...
class AtApoapsis(Trigger): ...
class AtEpoch(Trigger):     # desugars to epoch-based burn
    def __init__(self, epoch: float): ...
class AtTrueAnomaly(Trigger): ...
class AtAscendingNode(Trigger): ...
class AtDescendingNode(Trigger): ...
class OnSoiEntry(Trigger):
    def __init__(self, body: str, *, soi_radius_km: float | None = None): ...
class OnSoiExit(Trigger): ...
class OnEclipseEntry(Trigger): ...
class OnEclipseExit(Trigger): ...
class AtClosestApproach(Trigger):
    def __init__(self, body: str): ...

class Burn:
    def __init__(self, *, epoch=None, trigger=None, dv=(0,0,0), frame="inertial"): ...
    def _to_spec(self) -> ImpulsiveBurnSpec: ...

# Factory functions
def burn(**kwargs) -> Burn: ...
def at_periapsis(*, occurrence=1) -> AtPeriapsis: ...
def at_apoapsis(*, occurrence=1) -> AtApoapsis: ...
def at_epoch(epoch: float) -> AtEpoch: ...
def on_soi_entry(body: str, **kw) -> OnSoiEntry: ...
# ... etc
```

### Verify
```python
from leibniz import burn, at_periapsis, j2
b = burn(trigger=at_periapsis(), dv=[0.1, 0, 0], frame="vnb")
spec = b._to_spec()
assert spec.trigger.condition == "periapsis"
p = j2()
cfg = p._to_config()
assert cfg.gravity.enabled and cfg.gravity.model == "zonal"
```

---

## Phase 3: Simulation Builder + Domain Sub-Objects

### 3A. Simulation Builder

**New file:** `python/leibniz/simulation.py` (~200 lines)

```python
class Simulation:
    """Builder for two-body propagation. Created via lz.simulation("earth")."""
    def __init__(self, body, *, _native, _ephemeris, _resolve_mu): ...
    def set_state(self, state, *, state_type="cartesian") -> Simulation: ...
    def set_epoch(self, epoch: str) -> Simulation: ...
    def set_integrator(self, **kwargs) -> Simulation: ...
    def set_num_points(self, n: int) -> Simulation: ...
    def add_perturbation(self, pert: Perturbation) -> Simulation: ...
    def add_maneuver(self, maneuver: Burn) -> Simulation: ...
    def propagate(self, tspan: tuple[float, float]) -> Trajectory: ...
    # Internally: merges perturbations → PerturbationConfig, converts burns → [ImpulsiveBurnSpec],
    # builds SimulationRequest, calls simulate_request(), wraps in Trajectory
```

```python
class NBodySimulation:
    """Builder for n-body propagation. Created via lz.nbody(bodies, epoch)."""
    def __init__(self, bodies, epoch, *, central_body="earth", _native, _ephemeris): ...
    def set_state(self, state) -> NBodySimulation: ...
    def add_perturbation(self, pert) -> NBodySimulation: ...
    def add_maneuver(self, maneuver) -> NBodySimulation: ...
    def propagate(self, tspan=(0, 86400)) -> Trajectory: ...
```

All setters return `self` for fluent chaining.

### 3B. Transfer Sub-Object

**New file:** `python/leibniz/transfer_api.py` (~100 lines)

```python
class TransferAPI:
    """Accessed via lz.transfers.lambert(...) or leibniz.transfers.lambert(...)"""
    def lambert(self, departure_body, arrival_body, departure_epoch, arrival_epoch, **kw) -> LambertResult: ...
    def porkchop(self, departure_body, arrival_body, departure_epoch, arrival_epoch, **kw) -> PorkchopResult: ...
    def flyby(self, body, v_inf_in, **kw) -> FlybyResult: ...
    def tisserand(self, bodies=None, **kw) -> TisserandResult: ...
```

Stateless — service functions get deps from singletons. Can be used at module level without a `Leibniz` instance.

### 3C. MGA Sub-Object

**New file:** `python/leibniz/mga_api.py` (~80 lines)

```python
class MGAAPI:
    """Accessed via lz.mga.enumerate(...) or leibniz.mga.enumerate(...)"""
    def enumerate(self, departure_body="earth", arrival_body="jupiter", **kw) -> MGAEnumerateResult: ...
    def optimize(self, sequence, launch_window, **kw) -> MGAOptimizeResult: ...
    def propagate(self, solution, **kw) -> Trajectory: ...
```

### 3D. Refactor `api.py` — Slim Composition Root

**File:** `python/leibniz/api.py` — shrink from 747 → ~200 lines

```python
class Leibniz:
    def __init__(self, *, kernels_dir=None, load_kernels=True): ...

    # Sub-object accessors
    @property
    def transfers(self) -> TransferAPI: ...
    @property
    def mga(self) -> MGAAPI: ...

    # Builder factories
    def simulation(self, body: str) -> Simulation: ...
    def nbody(self, bodies, epoch, *, central_body="earth") -> NBodySimulation: ...
    def cr3bp(self, system="earth_moon") -> Cr3bpSystem: ...

    # Kept directly (small surface)
    def plan_maneuver(self, objective, *, state, mu, **kw) -> ManeuverPlan: ...
    def body_state(self, body, epoch, *, observer="sun") -> list[float]: ...
    def body(self, name) -> BodyEntry: ...
    def bodies(self) -> dict: ...
    def propagate_custom(self, equations, state, tspan, **kw) -> Trajectory: ...

    # Backward compat delegation (deprecated)
    def propagate(self, body, state, tspan, **kw) -> Trajectory: ...  # → simulation builder
    def lambert(self, *a, **kw): return self.transfers.lambert(*a, **kw)
    def flyby(self, *a, **kw): return self.transfers.flyby(*a, **kw)
    # ... etc for porkchop, tisserand, mga_enumerate, mga_optimize, mga_propagate
```

### 3E. Update `__init__.py`

Add new exports to `__all__` and `__getattr__`:
- `Simulation`, `NBodySimulation`, `TransferAPI`, `MGAAPI`
- `burn`, `at_periapsis`, `at_apoapsis`, `at_epoch`, `at_true_anomaly`, `at_ascending_node`, `at_descending_node`, `on_soi_entry`, `on_soi_exit`, `on_eclipse_entry`, `on_eclipse_exit`, `at_closest_approach`
- `j2`, `egm2008`, `drag`, `srp`
- `simulation`, `nbody`, `transfers`, `mga` (module-level convenience via lazy singleton)

### Verify
```python
import leibniz
from leibniz import j2, burn, at_periapsis

sim = leibniz.simulation("earth")
sim.set_state([7000, 0, 0, 0, 7.5, 0])
sim.add_perturbation(j2())
sim.add_maneuver(burn(trigger=at_periapsis(), dv=[0.05, 0, 0], frame="vnb"))
traj = sim.propagate((0, 86400))
assert traj.positions.shape[1] == 3

# Fluent chaining
traj = (leibniz.simulation("earth")
    .set_state([7000, 0, 0, 0, 7.5, 0])
    .add_perturbation(j2())
    .propagate((0, 86400)))

# Sub-objects
result = leibniz.transfers.lambert("earth", "mars", "2026-01-01", "2026-09-01")
seqs = leibniz.mga.enumerate("earth", "jupiter")
```

---

## Phase 4: Consolidate Ephemeris + Body Resolution

### 4A. Unified Ephemeris Table Builder

**File:** `python/leibniz/ephemeris.py` — add to `EphemerisService`:

```python
def build_ephemeris_tables(self, body_names, sample_times_et, *, observer="sun",
                           include_velocities=True, include_metadata=False) -> list[dict]: ...
def compute_sample_times_et(self, start_et, end_et, *, min_samples=256,
                            max_samples=8192, samples_per_day=1.0) -> list[float]: ...
```

**File:** `python/leibniz/astro/ephemeris.py` — add delegation wrappers

**Rewrite consumers:**

| File | Function | Change |
|------|----------|--------|
| `transfers/mga.py` | `_build_ephemeris_tables()` | Call `EphemerisService.build_ephemeris_tables(...)`, keep `custom_target` handling. -35 lines |
| `transfers/mga.py` | `_sample_body_positions_at_offsets()` | Delete entirely — use `get_body_positions_at_times()` |
| `objectives/service.py` | `_build_body_ephemeris_tables()` | Call `EphemerisService.build_ephemeris_tables(observer=central_body)`. -40 lines |

### 4B. Unified Body Resolution

Make `EphemerisService.resolve_body()` the single source. Expose via `astro/ephemeris.py`:

```python
def resolve_body(name: str) -> BodyEntry:
    return _get_service().resolve_body(name)
```

**Rewrite consumers:**

| File | Function | Change |
|------|----------|--------|
| `transfers/mga.py` | `_body_entry()` | Use `resolve_body()`, keep `custom_target` sentinel |
| `dynamics/models.py` | `_resolve_body_mu()` | Use `resolve_body(name).mu` |

### 4C. Strip `astro/ephemeris.py` Delegation Layer

Reduce from 257 → ~60 lines:
- Delete duplicate constants (`CORE_KERNEL_FILES`, `KERNELS_DIR`, etc.) — re-import from `ephemeris.py`
- Delete internal helpers (`_loaded_spk_kernel_files`, `_get_spk_coverage_intervals`, `_sample_coverage_bounds`, `_coverage_summary`, `_has_spk_coverage`, `_assert_has_spk_coverage`, `_raise_spice_lookup_error`, `_resolve_body_entry`)
- Keep public delegation functions as one-liners
- Move `EphemerisUnavailableError` to `errors.py` as subclass of `EphemerisError`

**Constraint:** `from leibniz.astro import load_kernels, get_body_state` path must keep working.

### 4D. Delete Dead Code

| File | Item |
|------|------|
| `transfers/mga.py:346-348` | `optimize_mga_sequence()` alias — delete |

### Verify
```python
from leibniz.astro import load_kernels, get_body_state, resolve_body
load_kernels()
state = get_body_state("earth", 0.0)
entry = resolve_body("earth")
assert entry.mu > 0
```

---

## Phase 5: Decompose Bloated Service Functions

### 5A. `simulate_request()` — `dynamics/service.py`

Extract from 200 → ~40 line router:

```python
def _simulate_builtin_with_maneuvers(req, dynamics, y0, t_eval, cfg, maneuvers) -> SimulationResult: ...
def _simulate_nbody_with_maneuvers(req, dynamics, y0, t_eval, cfg, maneuvers) -> SimulationResult: ...
def _resample_raw_result(raw, t_eval) -> tuple: ...  # shared by both maneuver paths

def simulate_request(req):
    # ~40 lines: setup, route to handler, return result
```

### 5B. `build_perturbation_args()` — `dynamics/perturbations.py`

Extract from 224 → ~30 line orchestrator:

```python
def _build_gravity_perturbation(gravity, body, cb, epoch_et, time_span, n_samp, result) -> dict: ...
def _build_drag_perturbation(drag, body, cb, epoch_str, epoch_et, time_span, n_samp, result) -> dict: ...
def _build_srp_perturbation(srp, body, epoch_et, time_span, n_samp, result) -> dict: ...

def build_perturbation_args(req, cb, time_span):
    # ~30 lines: guard clauses, body lookup, delegate to builders
```

### 5C. `optimize_mgadsm_sequence()` — `transfers/mga.py`

Extract from 140 → ~40 lines:

```python
def _extract_decision_bounds(req, sequence) -> dict: ...       # ~50 lines
def _extract_algorithm_params(req) -> dict: ...                # ~15 lines
def _extract_constraints(req) -> tuple: ...                    # ~15 lines

def optimize_mgadsm_sequence(req):
    # ~40 lines: validate, extract, build ephem, call solver
```

### 5D. `to_simulation_result()` — `dynamics/postprocess.py`

The 5 body-ephemeris branches (CR3BP, n-body, render_bodies, non-sun central, asteroids) are hard to simplify further without Rust-side changes. Leave as-is for now — the decomposition in 5A already removes the biggest complexity from the call chain.

### Verify
- `POST /api/simulate` with two-body + maneuvers → same output
- `POST /api/simulate` with n-body + maneuvers → same output
- `POST /api/transfers/mgadsm/optimize` → same output

---

## Phase 6: Server as Full Consumer

### 6A. Remaining Endpoint Migration

Update remaining endpoints that still use direct service imports to use `lz.*`:

| Endpoint | Current | After |
|----------|---------|-------|
| `/api/simulate` | `from leibniz.dynamics import simulate_request` | `lz.simulation()` or `lz.nbody()` builder |
| `/api/transfers/lambert` | `from leibniz.transfers.service import solve_lambert_transfer` | `lz.transfers.lambert()` |
| `/api/transfers/lambert/porkchop` | `from leibniz.transfers.service import solve_lambert_porkchop` | `lz.transfers.porkchop()` |
| `/api/transfers/mgadsm/optimize` | `from leibniz.transfers.mga import optimize_mgadsm_sequence` | `lz.mga.optimize()` |
| `/api/transfers/mga/propagate` | `from leibniz.transfers.mga import propagate_mga_solution` | `lz.mga.propagate()` |
| `/api/objective/plan` | `from leibniz.objectives.service import plan_objective` | `lz.plan_maneuver()` |
| CR3BP endpoints (8) | `from leibniz.dynamics import generate_cr3bp_*` | `lz.cr3bp(system).*` |

**Note:** The simulation endpoint is special — it needs to cache results in `SimulationState` for `/api/reframe`. The server handler will use the builder to get a `Trajectory`, then call `state.cache_result(traj)`.

### 6B. Add `from_trajectory()` helpers on response models

**File:** `python/leibniz/types.py` — add classmethods:

```python
class SimulationResponse(BaseModel):
    @classmethod
    def from_trajectory(cls, traj: Trajectory, wall_ms: float) -> SimulationResponse: ...
```

### Verify
- All 25 API endpoints return identical JSON
- Frontend works end-to-end
- `server/app.py` has zero direct imports from `leibniz.dynamics`, `leibniz.transfers`, `leibniz.objectives`

---

## Execution Order

```
Phase 1 (Rust FFI)          ← independent, needs maturin build
    │
Phase 2 (Typed objects)     ← independent, pure Python
    │
    v
Phase 3 (Builders + sub-objects) ← depends on Phase 2
    │
Phase 4 (Ephemeris consolidation) ← independent
    │
Phase 5 (Service decomposition)  ← independent
    │
    v
Phase 6 (Server migration)       ← depends on Phases 3-5
```

Phases 1, 2, and 4 can run in parallel. Phase 3 depends on Phase 2. Phase 6 comes last.

---

## File Summary

| File | Phase | Action |
|------|-------|--------|
| **Rust** | | |
| `native/python/src/bindings/transfers.rs` | 1 | Add flyby, tisserand, kepler bindings |
| `native/python/src/bindings/propagation.rs` | 1 | Add `resample_trajectory` |
| `native/core/src/interpolation.rs` | 1 | Add `resample_matrix()` |
| **New Python** | | |
| `python/leibniz/perturbation.py` | 2 | Create — `j2()`, `drag()`, `srp()`, `egm2008()` |
| `python/leibniz/maneuver.py` | 2 | Create — `burn()`, `at_periapsis()`, triggers |
| `python/leibniz/simulation.py` | 3 | Create — `Simulation`, `NBodySimulation` builders |
| `python/leibniz/transfer_api.py` | 3 | Create — `TransferAPI` sub-object |
| `python/leibniz/mga_api.py` | 3 | Create — `MGAAPI` sub-object |
| **Modified Python** | | |
| `python/leibniz/native.py` | 1 | Add wrapper methods for new Rust functions |
| `python/leibniz/transfers/flyby.py` | 1 | Rewrite to call native — 86→20 lines |
| `python/leibniz/transfers/tisserand.py` | 1 | Rewrite to call native — 135→25 lines |
| `python/leibniz/dynamics/state.py` | 1 | `coe_to_cartesian()` → native call — 35→5 lines |
| `python/leibniz/dynamics/service.py` | 1,5 | Resampling→native; decompose `simulate_request()` |
| `python/leibniz/api.py` | 3 | Slim from 747→200 lines, add sub-objects |
| `python/leibniz/__init__.py` | 2,3 | Export new factories, builders, sub-objects |
| `python/leibniz/ephemeris.py` | 4 | Add `build_ephemeris_tables()`, `compute_sample_times_et()` |
| `python/leibniz/astro/ephemeris.py` | 4 | Strip to ~60 lines of re-exports |
| `python/leibniz/errors.py` | 4 | Add `EphemerisUnavailableError` subclass |
| `python/leibniz/transfers/mga.py` | 4,5 | Consolidate ephemeris builders, decompose optimizer |
| `python/leibniz/objectives/service.py` | 4 | Replace ephemeris builder with shared method |
| `python/leibniz/dynamics/perturbations.py` | 5 | Decompose into gravity/drag/srp builders |
| `server/app.py` | 6 | All endpoints use `lz.*` |
| `python/leibniz/types.py` | 6 | Add `from_trajectory()` helpers |

## Metrics (Goal)

| Metric | Before | After |
|--------|--------|-------|
| Domain math in Python | ~350 lines | ~0 |
| Data marshalling in Python | ~450 lines | ~100 |
| `Leibniz` class size | 747 lines | ~200 lines |
| Ephemeris table builder locations | 3 | 1 |
| Body resolution functions | 2 | 1 |
| `simulate_request()` | 200 lines | ~40 lines |
| `build_perturbation_args()` | 224 lines | ~30 lines |
| `optimize_mgadsm_sequence()` | 140 lines | ~40 lines |
