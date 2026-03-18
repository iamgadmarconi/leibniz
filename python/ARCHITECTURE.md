# Python Layer Architecture

This document defines the architecture of the `python/leibniz/` package. It is both descriptive (what we have) and prescriptive (what we enforce going forward). Code that violates these rules is technical debt.

## Purpose

The Python layer sits between the Rust numerical engine (`native/core`) and consumers (users, the FastAPI server). Its jobs are:

1. **Public API** — Give users a clean `import leibniz` experience with discoverable methods, fluent builders, and rich result types.
2. **Validation & marshalling** — Convert Python types to Rust-compatible dicts/arrays and back.
3. **Workflow orchestration** — Coordinate multi-step operations (load kernels, fetch ephemeris, integrate, postprocess) that the Rust side doesn't own.
4. **HTTP backend** — Serve the FastAPI endpoints in `server/`.

It does **not** own domain math. If a computation can be expressed in Rust, it belongs in `native/core`. Python orchestrates; Rust computes.

---

## Layers

Four layers, strict downward dependency only.

```
┌─────────────────────────────────────────────────────────┐
│  PUBLIC API                                             │
│  api.py, simulation.py, transfer_api.py, mga_api.py    │
│  __init__.py, perturbation.py, maneuver.py, results.py  │
├─────────────────────────────────────────────────────────┤
│  SERVICES                                               │
│  dynamics/service.py, dynamics/models.py,               │
│  dynamics/perturbations.py, dynamics/postprocess.py,    │
│  dynamics/state.py, dynamics/cr3bp.py,                  │
│  transfers/service.py, transfers/mga.py,                │
│  transfers/flyby.py, transfers/tisserand.py,            │
│  objectives/service.py                                  │
├─────────────────────────────────────────────────────────┤
│  INFRASTRUCTURE                                         │
│  native.py (NativeBackend), ephemeris.py (EphemerisService) │
│  frames/transforms.py, frames/vectors.py                │
│  integrators/rk.py, integrators/symplectic.py           │
├─────────────────────────────────────────────────────────┤
│  DOMAIN                                                 │
│  types.py, errors.py, cache.py                          │
│  astro/catalog.py, astro/asteroids.py,                  │
│  astro/comets.py, astro/ground_stations.py              │
│  dynamics/types.py, dynamics/diagnostics.py             │
│  integrators/base.py, integrators/types.py              │
└─────────────────────────────────────────────────────────┘
```

### Dependency Rules

| Layer | May import from | Must NOT import from |
|-------|----------------|---------------------|
| Public API | Services, Infrastructure, Domain | — |
| Services | Infrastructure, Domain, other Services in same package | Public API |
| Infrastructure | Domain | Public API, Services |
| Domain | Nothing in leibniz (except `errors.py`) | Everything above |

**`server/`** is an external consumer at the same level as Public API. It may import from any layer, but should prefer the Public API (`lz.*`) for operations that have a public method, and import Services directly only when the public API doesn't expose the needed control (e.g., raw Pydantic request passthrough, caching hooks).

### What each layer owns

**Public API** — User-facing classes and factory functions. Converts between rich result types and internal representations. Defines the builder pattern. Exposes module-level convenience functions. **Does not** contain business logic or orchestration.

**Services** — Stateless functions that coordinate a workflow. Each function takes a typed request (usually a Pydantic model or explicit args), calls Infrastructure, and returns a dict or internal result type. **Does not** hold state. **Does not** know about HTTP.

**Infrastructure** — Thread-safe singletons that manage expensive external resources: the Rust extension module (`NativeBackend`) and SPICE kernels (`EphemerisService`). Frame transformations and integrator wrappers also live here because they are thin adapters over the Rust FFI. **Does not** contain orchestration logic.

**Domain** — Pure data. Pydantic models, dataclasses, error classes, body catalogs, constants. No side effects, no I/O, no imports from upper layers.

---

## Module Inventory

### Public API (`python/leibniz/`)

| Module | Owns | Notes |
|--------|------|-------|
| `__init__.py` | Module-level lazy singletons, re-exports, convenience functions | Entry point for `import leibniz`. Lazy-loads `Leibniz`, result types, integrators. |
| `api.py` | `Leibniz` (composition root), `Cr3bpSystem` (CR3BP helper) | `Leibniz` owns `NativeBackend` + `EphemerisService` refs. Sub-object accessors: `.transfers`, `.mga`. Builder factories: `.simulation()`, `.nbody()`, `.cr3bp()`. |
| `simulation.py` | `Simulation`, `NBodySimulation` builders | Fluent builder → `SimulationRequest` → `simulate_request()`. |
| `transfer_api.py` | `TransferAPI` | Stateless grouping of transfer methods. Delegates to `transfers/` services. |
| `mga_api.py` | `MGAAPI` | Stateless grouping of MGA methods. Delegates to `transfers/mga`. |
| `perturbation.py` | `Perturbation` hierarchy, factory functions (`j2()`, `drag()`, `srp()`, `egm2008()`) | Each class produces a config dict consumed by `PerturbationConfig`. |
| `maneuver.py` | `Trigger` hierarchy, `Burn`, factory functions (`burn()`, `at_periapsis()`, etc.) | Each class produces a spec dict consumed by `ImpulsiveBurnSpec`. |
| `results.py` | Result dataclasses: `Trajectory`, `LambertResult`, `PorkchopResult`, `FlybyResult`, `TisserandResult`, `MGAEnumerateResult`, `MGAOptimizeResult`, `ManeuverPlan`, `Cr3bpOrbit`, `LibrationPointSet`, `OrbitFamily`, `ManifoldSet`, `CenterManifold`, `PoincareMap`, `HeteroclinicResult` | User-facing. numpy arrays, convenience properties. NOT Pydantic — these are for users, not HTTP. Each has `_from_raw(dict)` and `to_dict()`. |

### Services

| Module | Owns | Entry points |
|--------|------|-------------|
| `dynamics/service.py` | Simulation router | `simulate_request(SimulationRequest) → SimulationResult` — routes to builtin, nbody, or custom paths; handles maneuvers. Also re-exports CR3BP generators for `dynamics/__init__.py`. |
| `dynamics/models.py` | Model execution dispatch | `execute_model()` — routes to `_simulate_builtin()`, `_simulate_nbody()`, `_simulate_custom()`. Calls `NativeBackend.integrate_*()`. |
| `dynamics/perturbations.py` | Perturbation arg construction | `build_perturbation_args(req, cb, time_span) → dict` — builds gravity, drag, SRP kwargs for native integration. |
| `dynamics/postprocess.py` | Result postprocessing | `to_simulation_result()` — converts raw native output + body ephemeris into `SimulationResult`. |
| `dynamics/state.py` | Initial state preparation | `prepare_initial_state(req) → ndarray` — Keplerian→Cartesian conversion, CB offset for n-body. |
| `dynamics/cr3bp.py` | CR3BP artifact generation | `generate_cr3bp_*()` functions with `ThreadSafeCache`. All cached by normalized request parameters. |
| `transfers/service.py` | Lambert solver orchestration | `solve_lambert_transfer()`, `solve_lambert_porkchop()` — validate, fetch ephemeris, call native solver, inject body positions. |
| `transfers/mga.py` | MGA/MGADSM orchestration | `enumerate_mgadsm_sequences()`, `optimize_mgadsm_sequence()`, `propagate_mga_solution()` — validate sequence, build ephemeris tables, call native solver. |
| `transfers/flyby.py` | Flyby computation | `compute_flyby()`, `compute_departure_dv()`, `compute_arrival_dv()` — thin wrappers: validate body → call native. |
| `transfers/tisserand.py` | Tisserand diagram | `compute_tisserand_graph()` — validate → call native. |
| `objectives/service.py` | Maneuver planning | `plan_objective()`, `list_recipes()` — resolve bodies, build context/constraints, call native planner. |

### Infrastructure

| Module | Owns | Pattern |
|--------|------|---------|
| `native.py` | `NativeBackend` | Lazy singleton. Facade over `leibniz._native` Rust module. ~50 methods. Thread-safe via `RLock`. Error wrapping: Rust panics → `NativeError`. |
| `ephemeris.py` | `EphemerisService` | Lazy singleton. SPICE kernel loading, body state queries, time conversion, SPK coverage, ephemeris table building. Thread-safe via `RLock`. |
| `frames/transforms.py` | Frame transformation | `apply_frame()`, `create_native_frame_bundle()` — adapts Python data structures for the Rust frame engine. |
| `frames/vectors.py` | Frame vector computation | `compute_frame_vectors()`, `frame_xyz_basis()` — delegates to `NativeBackend` for actual math. |
| `integrators/rk.py` | `RungeKutta`, `AdaptiveRK` | Python-friendly wrappers over `NativeBackend.integrate_*()`. |
| `integrators/symplectic.py` | `ExtendedSymplectic` | Same pattern as rk.py for symplectic integration. |

### Domain

| Module | Owns | Notes |
|--------|------|-------|
| `types.py` | All Pydantic request/response models (~50 classes) | The schema authority. Every `*Request` and `*Response` model. Also domain sub-types: `IntegratorConfig`, `PerturbationConfig`, `ImpulsiveBurnSpec`, `EventTriggerSpec`. |
| `errors.py` | Exception hierarchy | `LeibnizError` → `NativeError`, `EphemerisError` → `EphemerisUnavailableError`, `ValidationError`. |
| `cache.py` | `ThreadSafeCache` | Generic LRU + TTL, thread-safe. Used only by `dynamics/cr3bp.py`. |
| `astro/catalog.py` | `BodyEntry`, `BODY_CATALOG`, CR3BP system definitions, `resolve_soi_km()` | ~130 bodies. Static data + pure utility functions. |
| `astro/asteroids.py` | `ASTEROID_BODY_CATALOG`, physics/render body lists | 300 asteroid entries. |
| `astro/comets.py` | `COMET_BODY_CATALOG`, physics/render body lists | Comet entries. |
| `astro/ground_stations.py` | `GROUND_STATION_CATALOG`, `GroundStationEntry` | ~40 DSN stations. |
| `dynamics/types.py` | `SimulationResult` dataclass | Internal result type between services and public API. |
| `dynamics/diagnostics.py` | Acceleration diagnostics helpers | Pure data extraction and normalization. |
| `integrators/base.py` | Abstract `_Integrator` interface | Base class + input validation. |
| `integrators/types.py` | `EventConfig`, `EventOptions`, `_Solution` | Integration-specific data structures. |

### Package Re-exports

| Module | Purpose |
|--------|---------|
| `dynamics/__init__.py` | Re-exports `simulate_request`, CR3BP generators for `from leibniz.dynamics import X`. |
| `transfers/__init__.py` | Re-exports service functions for `from leibniz.transfers import X`. |

---

## Singletons

Three singletons, all thread-safe, all lazy:

| Singleton | Module | Init | Thread Safety | State |
|-----------|--------|------|--------------|-------|
| `NativeBackend` | `native.py` | `NativeBackend.get()` | `RLock` on all FFI calls | Stateless (facade only) |
| `EphemerisService` | `ephemeris.py` | `EphemerisService.get()` | `RLock` on all ops | Loaded kernel set, SPK coverage cache |
| `ThreadSafeCache` | `dynamics/cr3bp.py` | Module-level `_artifact_cache` | Internal `Lock` | CR3BP artifacts (256 items, 1hr TTL) |

Additionally, `__init__.py` holds lazy module-level singletons:
- `_default: Leibniz` — for `leibniz.propagate()` etc.
- `_transfers_singleton: TransferAPI` — for `leibniz.transfers.lambert()` etc.
- `_mga_singleton: MGAAPI` — for `leibniz.mga.enumerate()` etc.

**Rule:** No new singletons. If you need shared state, add it to `EphemerisService` (for SPICE/ephemeris) or pass it explicitly.

---

## Data Flow

### User → Trajectory

```
leibniz.simulation("earth")          # Public API: creates Simulation builder
    .set_state([7000, 0, 0, 0, 7.5, 0])
    .add_perturbation(j2())          # perturbation.py: creates J2Perturbation
    .propagate((0, 86400))           # Builder: merges → SimulationRequest
        ↓
    simulate_request(req)            # Service: dynamics/service.py
        ↓
    prepare_initial_state(req)       # Service: dynamics/state.py
    build_perturbation_args(req)     # Service: dynamics/perturbations.py
    execute_model(req, ...)          # Service: dynamics/models.py
        ↓
    native.integrate_native(...)     # Infrastructure: NativeBackend → Rust
        ↓
    to_simulation_result(...)        # Service: dynamics/postprocess.py
        ↓
    Trajectory._from_sim_result()    # Public API: results.py
```

### Server → HTTP Response

```
POST /api/simulate                   # server/app.py handler
    ↓
    simulate_request(req)            # Service: same as above
    SimulationResponse(...)          # types.py: Pydantic response model
    state.cache_result(...)          # server/state.py: for /api/reframe
```

### Key Principle

The **service layer** is the canonical entry point for all computation. Both the Public API and the server call the same service functions. The Public API wraps results in rich types (`Trajectory`). The server wraps results in Pydantic response models (`SimulationResponse`). Neither contains computation logic.

---

## Conventions

### Naming

| Pattern | Meaning | Example |
|---------|---------|---------|
| `*Request` | Pydantic model for service input (from `types.py`) | `SimulationRequest`, `LambertTransferRequest` |
| `*Response` | Pydantic model for HTTP output (from `types.py`) | `SimulationResponse`, `LambertTransferResponse` |
| `*Result` | User-facing dataclass (from `results.py`) | `Trajectory`, `LambertResult` |
| `*Config` | Nested Pydantic config (from `types.py`) | `IntegratorConfig`, `PerturbationConfig` |
| `*Spec` | Typed domain input (from `types.py`) | `ImpulsiveBurnSpec`, `EventTriggerSpec` |
| `*Entry` | Catalog record (frozen dataclass) | `BodyEntry`, `GroundStationEntry` |
| `*Service` | Thread-safe singleton managing a resource | `EphemerisService` |
| `*Backend` | FFI facade singleton | `NativeBackend` |
| `*API` | Stateless sub-object grouping public methods | `TransferAPI`, `MGAAPI` |

### Imports

- **Domain types** (`types.py`, `errors.py`, `astro/catalog.py`): import at module top.
- **Service functions**: import at module top or inside function body (for late binding / optional deps).
- **NativeBackend / EphemerisService**: access via `.get()` singleton, never pass as constructor arg except in `Leibniz.__init__`.
- **Cross-package service imports** (e.g., `transfers/mga.py` importing from `astro`): allowed but keep minimal.

### Error Handling

| Error | When | Raised by |
|-------|------|-----------|
| `ValidationError` | Bad user input (wrong types, out of range) | Public API, Services |
| `EphemerisError` | SPICE kernel missing, coverage gap | `EphemerisService` |
| `EphemerisUnavailableError` | Specific body has no data at requested time | `EphemerisService` |
| `NativeError` | Rust panic or FFI failure | `NativeBackend._call()` |
| `ValueError` | Domain constraint violation | Services |
| `HTTPException` | HTTP-specific errors | `server/app.py` only |

**Rule:** Services raise `ValueError` or domain-specific errors. The server catches and converts to `HTTPException`. The Public API lets errors propagate (users handle them).

### Threading

All infrastructure singletons are thread-safe. Service functions are stateless and can be called from any thread. The only mutable shared state is:
- `EphemerisService._loaded_kernels` / `._coverage_cache` (protected by `RLock`)
- `_artifact_cache` in `dynamics/cr3bp.py` (protected by `Lock`)
- `server/state.py::SimulationState` (protected by `RLock`, server-only)

**Rule:** Service functions must not store state. If caching is needed, use `ThreadSafeCache` with a domain-specific instance.

---

## Known Architectural Debt

### 1. `types.py` is a 1,100-line monolith
All Pydantic models — requests, responses, domain sub-types, CR3BP types, objective types — live in one file. Should be split by domain (e.g., `types/simulation.py`, `types/transfers.py`, `types/cr3bp.py`). Blocked by circular import risk since many models cross-reference each other.

### 2. `dynamics/` mixes two unrelated domains
`dynamics/cr3bp.py` (390 lines) is a self-contained CR3BP system with its own cache. It shares nothing with the two-body/n-body simulation pipeline except the `dynamics/__init__.py` re-export. Could be its own top-level package (`cr3bp/`).

### 3. Dual result type systems
Service layer returns dicts or `SimulationResult` (internal dataclass). Public API wraps these in rich `results.py` types. Server wraps them in Pydantic `*Response` models. Every result goes through two conversion steps. The `SimulationResponse.from_trajectory()` classmethod helps but doesn't solve the root cause.

---

## File Size Targets

These are guidelines, not hard limits. A file that exceeds its target deserves scrutiny.

| File | Current | Target | Notes |
|------|---------|--------|-------|
| `types.py` | 1,101 | <400 per sub-module | Split into domain-specific files |
| `api.py` | 399 | 399 | Acceptable after removing backward-compat methods |
| `__init__.py` | 261 | <200 | Still has boilerplate; consider code generation |
| `results.py` | 519 | 519 | Acceptable — one dataclass per result type |
| `native.py` | 385 | 385 | Acceptable — facade, grows with Rust surface |
| `ephemeris.py` | 530 | 530 | Acceptable — singleton + module-level convenience functions |
| Service modules | 270–390 | <300 | Extract helpers when >300 |
