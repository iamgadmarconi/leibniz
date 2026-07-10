# Context — Current State

## Overview

`Context` is the explicit capability-bearing dependency carrier for domain
operations that need SPICE ephemeris queries and body-registry lookups. It can
borrow or own shared handles, preserves one registry snapshot across clones,
and is retained by the unified kernel until execution-time environment
resolution. The SPICE accessor enforces declared capabilities before invoking
the backend.

## Native Core

### Source Files

- `native/core/src/runtime/context.rs` — core `Context<'a>` struct and methods
- `native/core/src/dynamics/propagation/shared_context.rs` — full scenario force-world aggregate
- `native/core/src/dynamics/dynamics/providers/resolution.rs` — environment resolution functions delegated to by `Context`
- `native/core/src/dynamics/dynamics/providers/world.rs` — force-model-free Provider World input
- `native/core/src/simulation/kernel/environment.rs` — retained Context and run-scoped resolution plan

### Public Types

| Type | Location | Description |
|------|----------|-------------|
| `Context<'a>` | `native/core/src/runtime/context.rs` | Cloneable immutable context over borrowed or `Arc`-owned SPICE and body-registry handles |

### Public API

| Function / Method | Location | Description |
|--------------------|----------|-------------|
| `Context::new(spice, bodies)` | `native/core/src/runtime/context.rs` | Construct from borrowed SPICE backend and body registry refs |
| `Context::spice(&self)` | `native/core/src/runtime/context.rs` | Returns the capability-enforcing SPICE adapter |
| `Context::bodies(&self)` | `native/core/src/runtime/context.rs` | Returns the celestial body registry snapshot |

### Internal Types

| Type | Location | Description |
|------|----------|-------------|
| `SharedPropagationContext` | `native/core/src/dynamics/propagation/shared_context.rs` | Invariant-bearing scenario model specification plus non-optional full force environment |
| `ProviderWorldSpec` | `native/core/src/dynamics/dynamics/providers/world.rs` | Force-model-free provider-resolution input derived from exact demand |
| `ResolvedEnvironment` | `native/core/src/dynamics/dynamics/providers/resolution.rs` | Arc-backed runtime query object for a full force environment or narrow Provider World |
| `EnvironmentResolutionRequirements` | `native/core/src/dynamics/dynamics/providers/resolution.rs` | Full-scenario resolution requirements, including exact provider facets |
| `SimulationEnvironmentPlan` | `native/core/src/simulation/kernel/environment.rs` | Deferred run-level demand union that retains Context until execution begins |

### Internal API

| Function / Method | Location | Description |
|--------------------|----------|-------------|
| `Context::resolve_environment(scenario, t_eval)` | `native/core/src/runtime/context.rs` | Delegates to full scenario resolution with default requirements |
| `Context::resolve_environment_with_requirements(...)` | `native/core/src/runtime/context.rs` | Delegates to full scenario resolution with exact additional requirements |
| `resolve_provider_world(spec, context)` | `native/core/src/dynamics/dynamics/providers/resolution.rs` | Resolve body facts and providers without dynamics or perturbations |
| `SharedPropagationContext::from_scenario_with_requirements(...)` | `native/core/src/dynamics/propagation/shared_context.rs` | Build the full scenario force-world aggregate |
| `SharedPropagationContext::from_resolved(environment, model_spec)` | `native/core/src/dynamics/propagation/shared_context.rs` | Bind an already-resolved full environment to its model specification |
| `SharedPropagationContext::environment_arc(&self)` | `native/core/src/dynamics/propagation/shared_context.rs` | Non-optional shared access to the full environment query object |
| `SharedPropagationContext::model_spec(&self)` | `native/core/src/dynamics/propagation/shared_context.rs` | Returns the force world's `ModelSpec` |

## Bindings (PyO3)

### Source Files

- `native/bindings/src/types/runtime/context.rs` — `PyContext` wrapper over `Context<'static>`
- `native/bindings/src/types/mod.rs` — class registration into the Python module

### Types

| Binding Type | Location | Maps To |
|--------------|----------|---------|
| `PyContext` | `native/bindings/src/types/runtime/context.rs` | `RwLock<Context<'static>>`; registry mutations replace one immutable `Arc` snapshot while in-flight operations retain the old snapshot |

### Exports

| Function | Location | Description |
|----------|----------|-------------|
| `PyContext::new()` / `analytic()` | `native/bindings/src/types/runtime/context.rs` | Build the safe SPICE-free default with zero advertised backend capabilities |
| `PyContext::spice(dll_path)` | `native/bindings/src/types/runtime/context.rs` | Explicitly select the native-SPICE backend, optionally initializing it from a library path |
| `PyContext::capabilities()` | `native/bindings/src/types/runtime/context.rs` | Return only operations genuinely advertised by the selected backend |
| `PyContext::load_kernel(path)` | `native/bindings/src/types/runtime/context.rs` | Load a kernel after the Context capability gate accepts kernel loading |
| `PyContext::body_state(...)` / `body_states_batch(...)` | `native/bindings/src/types/runtime/context.rs` | Capability-gated single or batch body states |
| `PyContext::bodies()` | `native/bindings/src/types/runtime/context.rs` | Return the current body-registry snapshot wrapper |
| `register (add_class PyContext)` | `native/bindings/src/types/mod.rs` | Register `PyContext` as Python class `Context` |

## Python API

### Source Files

- `python/src/leibniz/api/runtime/context.py` — public explicit-capability `Context` wrapper
- `python/src/leibniz/api/__init__.py` — re-exports `Context` (line 1)

### Classes & Methods

| Class.method | Location | Description |
|--------------|----------|-------------|
| `Context.__init__` | `python/src/leibniz/api/runtime/context.py` | Defaults to an analytic, SPICE-free native Context unless an explicit native Context is supplied |
| `Context.analytic` | `python/src/leibniz/api/runtime/context.py` | Explicit analytic Context constructor |
| `Context.spice` / `from_environment` | `python/src/leibniz/api/runtime/context.py` | Explicit native-SPICE constructors |
| `Context.capabilities` | `python/src/leibniz/api/runtime/context.py` | Frozen set of genuinely available runtime operations |
| `Context.native` | `python/src/leibniz/api/runtime/context.py` | Underlying `_native.Context` |
| `Context.bodies` | `python/src/leibniz/api/runtime/context.py` | Current body-registry snapshot wrapper |

## Validation Rules

- `Context<'a>` is cloneable but not `Copy`; borrowed and owned handles preserve
  the same SPICE backend and body-registry snapshot and are `Send + Sync` when
  those resources are.
- `PyContext` is `#[pyclass(frozen)]`, while its registry snapshot is replaced
  internally under an `RwLock` only after a registration operation validates
  completely.
- Full scenario resolution validates the dynamics family, perturbations,
  required body metadata, provider coverage, and rotation handles before
  returning a `SharedPropagationContext`.
- Provider World resolution validates only its declared metadata, vector, and
  rotation facets; it constructs no scenario dynamics or perturbations.
- `SharedPropagationContext` always contains a full resolved environment.
  Detached execution is represented by the absence of this force-world
  aggregate, not an environmentless variant inside it.
- `Cr3bpScaling` validates `l_star > 0` and `t_star > 0` (both finite).

## Cross-References

- [scenario.md](scenario.md) — `ScenarioSpec` consumed by `resolve_environment`
- [environment.md](environment.md) — `BodyRegistry` and `SpiceBackend` carried by `Context`
- [propagation.md](propagation.md) — `SharedPropagationContext` feeds into propagation preparation
- [dynamics.md](dynamics.md) — `DynamicsContext` (separate from runtime `Context`) describes model frame/units
- [transfers.md](transfers.md) — transfer services receive `&PyContext` for scenario-backed workflows
