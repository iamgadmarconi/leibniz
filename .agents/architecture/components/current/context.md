# Context — Current State

## Overview

`Context` is the explicit runtime dependency carrier for domain operations that need SPICE ephemeris queries and body registry lookups. It is constructed once and passed by shared reference through native computations, wrapped by PyO3 for Python access.

## Native Core

### Source Files

- `native/core/src/runtime/context.rs` — core `Context<'a>` struct and methods
- `native/core/src/dynamics/propagation/shared_context.rs` — `SharedPropagationContext` enum consuming `Context`
- `native/core/src/dynamics/dynamics/providers/resolution.rs` — environment resolution functions delegated to by `Context`

### Public Types

| Type | Location | Description |
|------|----------|-------------|
| `Context<'a>` | `native/core/src/runtime/context.rs:31` | Shared immutable context; holds `&dyn SpiceBackend` + `&BodyRegistry` |

### Public API

| Function / Method | Location | Description |
|--------------------|----------|-------------|
| `Context::new(spice, bodies)` | `native/core/src/runtime/context.rs:38` | Construct from SPICE backend and body registry refs |
| `Context::spice(&self)` | `native/core/src/runtime/context.rs:43` | Returns the SPICE ephemeris backend |
| `Context::bodies(&self)` | `native/core/src/runtime/context.rs:48` | Returns the celestial body registry |

### Internal Types

| Type | Location | Description |
|------|----------|-------------|
| `SharedPropagationContext` | `native/core/src/dynamics/propagation/shared_context.rs:15` | Enum: `ScenarioResolved` or `ModelOnly` propagation seam |
| `ResolvedEnvironment` | `native/core/src/dynamics/dynamics/providers/resolution.rs:306` | Arc-wrapped resolved runtime world state |
| `EnvironmentResolutionRequirements` | `native/core/src/dynamics/dynamics/providers/resolution.rs:327` | Extra body/rotation demands for resolution |

### Internal API

| Function / Method | Location | Description |
|--------------------|----------|-------------|
| `Context::resolve_environment(scenario, t_eval)` | `native/core/src/runtime/context.rs:53` | Delegates to `resolve_environment` with default requirements |
| `Context::resolve_environment_with_requirements(...)` | `native/core/src/runtime/context.rs:61` | Delegates to `resolve_environment_with_requirements` |
| `resolve_environment(scenario, t_eval, ctx)` | `native/core/src/dynamics/dynamics/providers/resolution.rs:733` | Resolve environment with default requirements |
| `resolve_environment_with_requirements(...)` | `native/core/src/dynamics/dynamics/providers/resolution.rs:746` | Full environment resolution from scenario + context |
| `SharedPropagationContext::from_scenario(...)` | `native/core/src/dynamics/propagation/shared_context.rs:42` | Build scenario-resolved variant from context |
| `SharedPropagationContext::from_scenario_with_requirements(...)` | `native/core/src/dynamics/propagation/shared_context.rs:55` | Build scenario-resolved variant with extra requirements |
| `SharedPropagationContext::from_resolved(env, spec)` | `native/core/src/dynamics/propagation/shared_context.rs:26` | Wrap pre-resolved environment |
| `SharedPropagationContext::from_registered_model(model)` | `native/core/src/dynamics/propagation/shared_context.rs:33` | Build model-only variant (no environment) |
| `SharedPropagationContext::environment(&self)` | `native/core/src/dynamics/propagation/shared_context.rs:81` | Optional access to resolved environment |
| `SharedPropagationContext::require_environment(reason)` | `native/core/src/dynamics/propagation/shared_context.rs:88` | Gated environment access; errors on `ModelOnly` |
| `SharedPropagationContext::model_spec(&self)` | `native/core/src/dynamics/propagation/shared_context.rs:73` | Returns the `ModelSpec` for either variant |

## Bindings (PyO3)

### Source Files

- `native/bindings/src/types/runtime/context.rs` — `PyContext` wrapper over `Context<'static>`
- `native/bindings/src/types/mod.rs` — class registration into the Python module

### Types

| Binding Type | Location | Maps To |
|--------------|----------|---------|
| `PyContext` | `native/bindings/src/types/runtime/context.rs:20` | `Context<'static>` (line 21) |

### Exports

| Function | Location | Description |
|----------|----------|-------------|
| `PyContext::new()` | `native/bindings/src/types/runtime/context.rs:27` | Constructs from global SPICE + global body registry |
| `PyContext::load_kernel(path)` | `native/bindings/src/types/runtime/context.rs:36` | Load a SPICE kernel file |
| `PyContext::epoch_to_et(utc)` | `native/bindings/src/types/runtime/context.rs:41` | UTC string to ephemeris time (ET) |
| `PyContext::et_to_utc(et, fmt, prec)` | `native/bindings/src/types/runtime/context.rs:47` | ET to UTC string |
| `PyContext::body_state(name, epoch_et, ...)` | `native/bindings/src/types/runtime/context.rs:54` | Single body state `[x,y,z,vx,vy,vz]` at one epoch |
| `PyContext::body_states_batch(names, times, ...)` | `native/bindings/src/types/runtime/context.rs:77` | Batch body states; returns `SpiceBodyStates` dict |
| `PyContext::spk_coverage(body_name, kernel_paths)` | `native/bindings/src/types/runtime/context.rs:115` | SPK coverage intervals for a body |
| `PyContext::pxform_batch(from, to, times)` | `native/bindings/src/types/runtime/context.rs:132` | Batch frame rotation matrices |
| `PyContext::bodies()` | `native/bindings/src/types/runtime/context.rs:145` | Returns `PyBodyRegistry` |
| `register (add_class PyContext)` | `native/bindings/src/types/mod.rs:10` | Registers `PyContext` as Python class `Context` |

## Python API

### Source Files

- `python/src/leibniz/api/runtime/context.py` — public `Context` wrapper and `_catalog_context` singleton
- `python/src/leibniz/api/__init__.py` — re-exports `Context` (line 1)

### Classes & Methods

| Class.method | Location | Description |
|--------------|----------|-------------|
| `Context.__init__` | `python/src/leibniz/api/runtime/context.py:11` | Delegates to `_native.Context()` |
| `Context.native` | `python/src/leibniz/api/runtime/context.py:14` | Property returning the underlying `_native.Context` |
| `Context.bodies` | `python/src/leibniz/api/runtime/context.py:18` | Delegates to native `bodies()` |
| `_catalog_context()` | `python/src/leibniz/api/runtime/context.py:26` | LRU-cached singleton Context for catalog lookups |

## Validation Rules

- `Context<'a>` is `Clone + Copy + Send + Sync`; both fields are shared references to `Sync` types.
- `PyContext` wraps `Context<'static>` obtained from global singletons; it is `#[pyclass(frozen)]` (immutable from Python).
- `ResolvedEnvironment` validates: central body must be resolvable, epoch is required for perturbation-bearing scenarios, non-central perturbation bodies must fully resolve.
- `SharedPropagationContext::require_environment` returns `LeibnizError::validation` when called on the `ModelOnly` variant.
- `Cr3bpScaling` validates `l_star > 0` and `t_star > 0` (both finite).

## Cross-References

- [scenario.md](scenario.md) — `ScenarioSpec` consumed by `resolve_environment`
- [environment.md](environment.md) — `BodyRegistry` and `SpiceBackend` carried by `Context`
- [propagation.md](propagation.md) — `SharedPropagationContext` feeds into propagation preparation
- [dynamics.md](dynamics.md) — `DynamicsContext` (separate from runtime `Context`) describes model frame/units
- [transfers.md](transfers.md) — transfer services receive `&PyContext` for scenario-backed workflows
