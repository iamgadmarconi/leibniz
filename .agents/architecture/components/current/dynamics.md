# Dynamics — Current State

## Overview

The dynamics subsystem owns model families, state types, the typed-dynamics trait contract, perturbation composition, and the preparation pipeline that lowers a `DynamicsRequest` into a `PreparedDynamics`. Concrete model families (two-body, CR3BP, N-body, Hamiltonian) are crate-internal; the public surface is the registry, traits, and state types.

## Native Core

### Source Files

- `native/core/src/dynamics/mod.rs` — top-level module wiring
- `native/core/src/dynamics/dynamics/mod.rs` — dynamics facade, traits, `list_models()`
- `native/core/src/dynamics/dynamics/catalog.rs` — `ModelFactory`, `ModelDescriptor`, `ModelId`, `ModelSpec`
- `native/core/src/dynamics/dynamics/context.rs` — `DynamicsContext`, `Cr3bpScaling`, `PerturbationTransform`
- `native/core/src/dynamics/dynamics/state.rs` — state types, `DynamicsState` trait, `TypedDynamics`, `TypedDynamicsAdapter`
- `native/core/src/dynamics/dynamics/request.rs` — `DynamicsRequest`, `ManeuverForceSpec`, `ThrustForceConfig`
- `native/core/src/dynamics/dynamics/service.rs` — `prepare_dynamics()`, `PreparedDynamics`
- `native/core/src/dynamics/dynamics/variational.rs` — `StmPropagationOptions`, `StmPropagationResult`
- `native/core/src/dynamics/dynamics/nbody_builder.rs` — `NBodyBodySpec`, `NBodyEphemerisData`, `build_nbody_ephemeris_from_registry()`
- `native/core/src/dynamics/dynamics/perturbations/mod.rs` — `Perturbation` trait, perturbation sub-modules
- `native/core/src/dynamics/dynamics/perturbations/composition.rs` — `compose_dynamics()`
- `native/core/src/dynamics/dynamics/perturbations/config.rs` — `PerturbationConfig`, `PerturbationKind`
- `native/core/src/dynamics/dynamics/providers/resolution.rs` — `ResolvedEnvironment`, `ResolvedDynamicsData`
- `native/core/src/runtime/state_layout.rs` — `StateLayout` enum

### Public Types
| Type | Location | Description |
|------|----------|-------------|
| `ModelId` | `native/core/src/dynamics/dynamics/catalog.rs:10` | Enum of registered model family identifiers |
| `ModelDescriptor` | `native/core/src/dynamics/dynamics/catalog.rs:42` | Static metadata for a model family |
| `ModelInputKind` | `native/core/src/dynamics/dynamics/catalog.rs:53` | Classifies model input as scalar, ephemeris, or polynomial |
| `ModelFactory` | `native/core/src/dynamics/dynamics/catalog.rs:138` | Registry that builds runtime models from `ModelSpec` |
| `DynamicsContext` | `native/core/src/dynamics/dynamics/context.rs:48` | Runtime metadata: frame, units, layout, perturbation transform |
| `StateFrame` | `native/core/src/dynamics/dynamics/context.rs:5` | Enum: `InertialCartesian`, `Cr3bpRotating`, `Unknown` |
| `UnitSystem` | `native/core/src/dynamics/dynamics/context.rs:12` | Enum: `DimensionalKm`, `Nondimensional`, `Unknown` |
| `Cr3bpScaling` | `native/core/src/dynamics/dynamics/context.rs:19` | CR3BP dimensional scaling (`l_star`, `t_star`) |
| `PerturbationTransform` | `native/core/src/dynamics/dynamics/context.rs:41` | Enum describing perturbation coordinate transform |
| `StateLayout` | `native/core/src/runtime/state_layout.rs:2` | Enum of fixed state layouts plus `Arbitrary` |
| `TranslationalState6` | `native/core/src/dynamics/dynamics/state.rs:5` | 6D position+velocity state |
| `TranslationalMassState7` | `native/core/src/dynamics/dynamics/state.rs:11` | 7D translational + mass state |
| `VariationalState42` | `native/core/src/dynamics/dynamics/state.rs:17` | 42D base state + flattened STM |
| `HamiltonianState6` | `native/core/src/dynamics/dynamics/state.rs:23` | 6D canonical `[q, p]` state |
| `DynamicsState` | `native/core/src/dynamics/dynamics/state.rs:28` | Trait: `DIM`, `layout()`, `decode()`, `encode()` |
| `TypedDynamics` | `native/core/src/dynamics/dynamics/state.rs:158` | Authored contract for models with associated state type |
| `TypedDynamicsAdapter` | `native/core/src/dynamics/dynamics/state.rs:166` | Erases `TypedDynamics` into `DynamicsModel` |
| `DynamicsModel` | `native/core/src/dynamics/dynamics/mod.rs:34` | Object-safe runtime RHS trait |
| `AccelDiagnosticsProvider` | `native/core/src/dynamics/dynamics/mod.rs:43` | Trait for per-term acceleration diagnostics |
| `PropagationDynamics` | `native/core/src/dynamics/dynamics/mod.rs:63` | Marker trait: `DynamicsModel + AccelDiagnosticsProvider` |
| `StmPropagationOptions` | `native/core/src/dynamics/dynamics/variational.rs:8` | Fixed-step STM propagation options |
| `StmPropagationResult` | `native/core/src/dynamics/dynamics/variational.rs:23` | STM propagation output (state + STM) |
| `NBodyBodySpec` | `native/core/src/dynamics/dynamics/nbody_builder.rs:19` | Input descriptor for an N-body member |
| `NBodyEphemerisData` | `native/core/src/dynamics/dynamics/nbody_builder.rs:33` | Pre-sampled N-body positions (transport-neutral) |
| `PerturbationKind` | `native/core/src/dynamics/dynamics/perturbations/config.rs:10` | Enum: `ZonalHarmonics`, `Egm2008`, `Drag`, `Srp` |
| `PerturbationConfig` | `native/core/src/dynamics/dynamics/perturbations/config.rs:33` | Pure-data perturbation description |
| `Perturbation` | `native/core/src/dynamics/dynamics/perturbations/mod.rs:29` | Trait: additive inertial acceleration |
| `AccelDiagnostics` | `native/core/src/dynamics/dynamics/perturbations/diagnostics.rs:21` | Collected per-term acceleration samples |
| `AccelTermSample` | `native/core/src/dynamics/dynamics/perturbations/mod.rs:21` | Single named acceleration sample |
| `ProviderCacheStats` | `native/core/src/dynamics/dynamics/providers/runtime.rs:4` | Cache hit/miss stats for providers |

### Public API
| Function / Method | Location | Description |
|--------------------|----------|-------------|
| `list_models()` | `native/core/src/dynamics/dynamics/mod.rs:67` | Returns static slice of `ModelDescriptor` |
| `ModelFactory::descriptors()` | `native/core/src/dynamics/dynamics/catalog.rs:151` | Returns the four first-class model descriptors |
| `ModelFactory::descriptor(id)` | `native/core/src/dynamics/dynamics/catalog.rs:155` | Lookup single descriptor by `ModelId` |
| `ModelId::parse(str)` | `native/core/src/dynamics/dynamics/catalog.rs:22` | Parse string to `ModelId` |
| `DynamicsContext::inertial_translational()` | `native/core/src/dynamics/dynamics/context.rs:56` | Const constructor for inertial 6D context |
| `DynamicsContext::cr3bp_rotating(scaling)` | `native/core/src/dynamics/dynamics/context.rs:65` | Const constructor for CR3BP rotating context |
| `DynamicsContext::variational()` | `native/core/src/dynamics/dynamics/context.rs:80` | Const constructor for variational context |
| `Cr3bpScaling::validate()` | `native/core/src/dynamics/dynamics/context.rs:25` | Validates `l_star`/`t_star` are finite and positive |
| `StateLayout::expected_dim()` | `native/core/src/runtime/state_layout.rs:11` | Returns expected dimension or `None` for `Arbitrary` |
| `VariationalState42::with_identity_stm(base)` | `native/core/src/dynamics/dynamics/state.rs:145` | Constructs variational state with identity STM |
| `VariationalState42::split()` | `native/core/src/dynamics/dynamics/state.rs:153` | Splits into base state and STM references |
| `compose_dynamics(base, perturbations)` | `native/core/src/dynamics/dynamics/perturbations/composition.rs:116` | Wraps base model with perturbation accelerations |
| `build_nbody_ephemeris_from_registry(...)` | `native/core/src/dynamics/dynamics/nbody_builder.rs:99` | Samples SPICE ephemeris for N-body setup via `Context` |

### Internal Types
| Type | Location | Description |
|------|----------|-------------|
| `ModelSpec` | `native/core/src/dynamics/dynamics/catalog.rs:71` | `pub(crate)` enum of model construction parameters |
| `DynamicsRequest` | `native/core/src/dynamics/dynamics/request.rs:68` | `pub(crate)` bundle: model + environment + perturbations + layout |
| `ManeuverForceSpec` | `native/core/src/dynamics/dynamics/request.rs:64` | Enum wrapping `ThrustForceConfig` |
| `ThrustForceConfig` | `native/core/src/dynamics/dynamics/request.rs:16` | Propulsion + guidance + reference mass |
| `PreparedDynamics` | `native/core/src/dynamics/dynamics/service.rs:16` | `pub(crate)` output: composed model + resolved environment |
| `ResolvedEnvironment` | `native/core/src/dynamics/dynamics/providers/resolution.rs:306` | `pub(crate)` resolved runtime environment |
| `ResolvedDynamicsData` | `native/core/src/dynamics/dynamics/providers/resolution.rs:39` | `pub(crate)` enum: None/TwoBody/NBody/Cr3bp |
| `prepare_dynamics(validated)` | `native/core/src/dynamics/dynamics/service.rs:106` | `pub(crate)` builds, aligns layout, composes perturbations |
| `build_n_body_model_spec(...)` | `native/core/src/dynamics/dynamics/request.rs:113` | `pub(crate)` helper for N-body `ModelSpec` |
| `registered_model_spec(model)` | `native/core/src/dynamics/dynamics/mod.rs:71` | `pub(crate)` downcasts runtime model to `ModelSpec` |
| `MassAugmentedDynamics` | `native/core/src/dynamics/dynamics/service.rs:21` | Internal wrapper lifting 6-state to 7-state |

## Bindings (PyO3)

### Source Files

- `native/bindings/src/modules/dynamics/propagation.rs` — propagation and model list exports
- `native/bindings/src/modules/dynamics/mod.rs` — dynamics binding sub-module wiring
- `native/bindings/src/types/dynamics/propagation_request.rs` — `PyPropagationRequest`
- `native/bindings/src/types/runtime/result.rs` — `PropagationResponse`, `BatchPropagationResponse`, `ModelInfo`

### Types
| Binding Type | Location | Maps To |
|--------------|----------|---------|
| `PyPropagationRequest` | `native/bindings/src/types/dynamics/propagation_request.rs:18` | Core `PropagationRequest` |
| `PropagationResponse` | `native/bindings/src/types/runtime/result.rs:358` | Core propagation result |
| `BatchPropagationResponse` | `native/bindings/src/types/runtime/result.rs:774` | Core batch propagation result |
| `ModelInfo` | `native/bindings/src/types/runtime/result.rs:901` | Core `ModelDescriptor` |

### Exports
| Function | Location | Description |
|----------|----------|-------------|
| `list_models()` | `native/bindings/src/modules/dynamics/propagation.rs:30` | Returns list of `ModelInfo` to Python |
| `propagate_typed(request, ctx)` | `native/bindings/src/modules/dynamics/propagation.rs:102` | Single propagation via `PropagationService` |
| `propagate_batch_typed(requests, ctx)` | `native/bindings/src/modules/dynamics/propagation.rs:116` | Parallel batch propagation |
| `resample_trajectory(...)` | `native/bindings/src/modules/dynamics/propagation.rs:48` | Interpolate trajectory onto new time grid |
| `trajectory_derived_quantities(states)` | `native/bindings/src/modules/dynamics/propagation.rs:79` | Compute speed, energy, etc. from state array |
| `register(m)` | `native/bindings/src/modules/dynamics/propagation.rs:165` | Registers all exports on the Python module |

## Python API

### Source Files

- `python/src/leibniz/api/dynamics/__init__.py` — empty package init
- `python/src/leibniz/api/dynamics/propagator.py` — `Propagator`, `IntegratorConfig`, response wrappers
- `python/src/leibniz/api/dynamics/cr3bp.py` — `CR3BP` analysis facade
- `python/src/leibniz/api/dynamics/transfers.py` — `Transfer` analysis facade
- `python/src/leibniz/api/dynamics/elements.py` — `KeplerianElements`, `CartesianElements`, conversion functions
- `python/src/leibniz/api/__init__.py` — re-exports `Propagator`, `Transfer`, `CR3BP`, `KeplerianElements`

### Classes & Methods
| Class.method | Location | Description |
|--------------|----------|-------------|
| `Propagator.__init__` | `python/src/leibniz/api/dynamics/propagator.py:185` | Accepts `IntegratorConfig` and optional diagnostics |
| `Propagator.list_models` | `python/src/leibniz/api/dynamics/propagator.py:203` | Static method; delegates to native `list_models` |
| `Propagator.propagate` | `python/src/leibniz/api/dynamics/propagator.py:209` | Single propagation; builds request, calls native |
| `Propagator.propagate_batch` | `python/src/leibniz/api/dynamics/propagator.py:233` | Parallel batch propagation |
| `IntegratorConfig` | `python/src/leibniz/api/dynamics/propagator.py:118` | Dataclass: method, tolerances, step limits |
| `AccelerationDiagnosticsConfig` | `python/src/leibniz/api/dynamics/propagator.py:155` | Dataclass: enabled flag + max diagnostic points |
| `PropagationResponse` | `python/src/leibniz/api/dynamics/propagator.py:29` | Wraps native response; exposes trajectory, event, report |
| `BatchPropagationResponse` | `python/src/leibniz/api/dynamics/propagator.py:90` | Wraps native batch; results, wall time, counts |
| `BatchItemResult` | `python/src/leibniz/api/dynamics/propagator.py:64` | Single item in batch: response or error |
| `CR3BP.__init__` | `python/src/leibniz/api/dynamics/cr3bp.py:149` | Accepts system name or `Cr3bpSystem` |
| `CR3BP.libration_points` | `python/src/leibniz/api/dynamics/cr3bp.py:172` | Computes all five libration points |
| `CR3BP.initial_condition` | `python/src/leibniz/api/dynamics/cr3bp.py:179` | Generates periodic orbit IC |
| `CR3BP.orbit_family` | `python/src/leibniz/api/dynamics/cr3bp.py:205` | Numerical continuation of orbit family |
| `CR3BP.manifold` | `python/src/leibniz/api/dynamics/cr3bp.py:239` | Computes invariant manifold |
| `CR3BP.center_manifold` | `python/src/leibniz/api/dynamics/cr3bp.py:268` | Center manifold expansion at libration point |
| `CR3BP.center_manifold_map` | `python/src/leibniz/api/dynamics/cr3bp.py:286` | Poincare section of center manifold |
| `CR3BP.lift_point` | `python/src/leibniz/api/dynamics/cr3bp.py:331` | Lifts 2D map point to full 6D state |
| `CR3BP.heteroclinic_connections` | `python/src/leibniz/api/dynamics/cr3bp.py:351` | Searches for heteroclinic connections |
| `CR3BP.state_geometry` | `python/src/leibniz/api/dynamics/cr3bp.py:400` | Geometric properties of rotating-frame state |
| `Transfer.__init__` | `python/src/leibniz/api/dynamics/transfers.py:208` | Accepts departure/arrival body, optional central body |
| `Transfer.lambert` | `python/src/leibniz/api/dynamics/transfers.py:286` | Solves single Lambert transfer |
| `Transfer.porkchop` | `python/src/leibniz/api/dynamics/transfers.py:311` | Computes porkchop plot grid |
| `Transfer.flyby` | `python/src/leibniz/api/dynamics/transfers.py:351` | Gravity-assist flyby computation |
| `Transfer.tisserand` | `python/src/leibniz/api/dynamics/transfers.py:375` | Tisserand contour grids |
| `Transfer.enumerate_sequences` | `python/src/leibniz/api/dynamics/transfers.py:398` | Enumerates valid MGA flyby sequences |
| `Transfer.optimize_mga` | `python/src/leibniz/api/dynamics/transfers.py:430` | Optimizes MGA/MGA-DSM trajectory |
| `Transfer.propagate_mga` | `python/src/leibniz/api/dynamics/transfers.py:492` | Propagates optimized MGA solution |
| `lambert_from_trajectories` | `python/src/leibniz/api/dynamics/transfers.py:145` | Lambert solve from trajectory objects |
| `MgaOptimizeConfig` | `python/src/leibniz/api/dynamics/transfers.py:18` | Consolidated MGA optimization config |
| `KeplerianElements` | `python/src/leibniz/api/dynamics/elements.py:39` | Frozen dataclass of classical orbital elements |
| `CartesianElements` | `python/src/leibniz/api/dynamics/elements.py:13` | Frozen dataclass of Cartesian state |
| `to_keplerian` | `python/src/leibniz/api/dynamics/elements.py:79` | Cartesian to Keplerian conversion |
| `to_cartesian` | `python/src/leibniz/api/dynamics/elements.py:105` | Keplerian to Cartesian conversion |
| `to_keplerian_series` | `python/src/leibniz/api/dynamics/elements.py:133` | Batch Cartesian to Keplerian |
| `to_cartesian_series` | `python/src/leibniz/api/dynamics/elements.py:154` | Batch Keplerian to Cartesian |

## Validation Rules

- `Cr3bpScaling::validate()` rejects non-finite or non-positive `l_star`/`t_star`.
- `DynamicsRequest` validates perturbations require a `ResolvedEnvironment`; validates each `ManeuverForceSpec`.
- `ThrustForceConfig::validate()` checks throttle range `[0,1]`, positive `reference_mass_kg`, and fuel mass consistency.
- `align_state_layout()` in `service.rs:133` rejects incompatible layout combinations (e.g. variational requested on translational model).
- `compose_dynamics()` rejects perturbation wrapping on non-translational layouts (variational, Hamiltonian).
- `StateLayout::Arbitrary` is accepted as a pass-through but rejected at the Python trajectory layer.

## Cross-References

- [propagation.md](propagation.md) — `PropagationService` consumes `PreparedDynamics`
- [context.md](../context.md) — `Context` provides body registry and SPICE for environment resolution
- [environment.md](../environment.md) — `ResolvedEnvironment` bridges scenario spec to runtime providers
- [trajectory.md](../trajectory.md) — trajectory layer consumes `StateLayout` for column interpretation
- [cr3bp.md](../cr3bp.md) — CR3BP-specific analysis services
- [hamiltonian.md](../hamiltonian.md) — polynomial Hamiltonian model details
- [scenario.md](../scenario.md) — `ScenarioSpec` and `DynamicsSpec` drive environment resolution
