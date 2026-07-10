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
- `native/core/src/dynamics/dynamics/perturbations/diagnostics.rs` — shared fallible acceleration/torque diagnostic collection invariants
- `native/core/src/dynamics/dynamics/providers/resolution.rs` — `ResolvedEnvironment`, `ResolvedDynamicsData`
- `native/core/src/dynamics/dynamics/providers/world.rs` — exact provider facets and force-model-free `ProviderWorldSpec`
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
| `AccelDiagnosticsProvider` | `native/core/src/dynamics/dynamics/mod.rs` | Object-safe provider of fallible, owned acceleration term declarations and per-time term batches |
| `PropagationDynamics` | `native/core/src/dynamics/dynamics/mod.rs:63` | Marker trait: `DynamicsModel + AccelDiagnosticsProvider` |
| `StmPropagationOptions` | `native/core/src/dynamics/dynamics/variational.rs:8` | Fixed-step STM propagation options |
| `StmPropagationResult` | `native/core/src/dynamics/dynamics/variational.rs:23` | STM propagation output (state + STM) |
| `NBodyBodySpec` | `native/core/src/dynamics/dynamics/nbody_builder.rs:19` | Input descriptor for an N-body member |
| `NBodyEphemerisData` | `native/core/src/dynamics/dynamics/nbody_builder.rs:33` | Pre-sampled N-body positions (transport-neutral) |
| `PerturbationKind` | `native/core/src/dynamics/dynamics/perturbations/config.rs:10` | Enum: `ZonalHarmonics`, `Egm2008`, `Drag`, `Srp` |
| `PerturbationConfig` | `native/core/src/dynamics/dynamics/perturbations/config.rs:33` | Pure-data perturbation description |
| `Perturbation` | `native/core/src/dynamics/dynamics/perturbations/mod.rs:29` | Trait: additive inertial acceleration |
| `PerturbationStateRequirement` | `native/core/src/dynamics/dynamics/perturbations/mod.rs` | Declares whether a component consumes translational state or requires translational state plus runtime mass |
| `PerturbationSample` | `native/core/src/dynamics/dynamics/perturbations/mod.rs` | Complete finite acceleration, mass derivative, and evaluation provenance produced by one fallible component evaluation |
| `AccelDiagnostics` | `native/core/src/dynamics/dynamics/perturbations/diagnostics.rs` | Complete sample-major acceleration diagnostic result built only after every requested row succeeds |
| `AccelTermSample` | `native/core/src/dynamics/dynamics/perturbations/diagnostics.rs` | One named acceleration vector and optional density provenance within a Diagnostic Term Batch |
| `ProviderCacheStats` | `native/core/src/dynamics/dynamics/providers/runtime.rs` | Provider cache observability; access-order-dependent counters are excluded from simulation truth and transport |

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

### Perturbation Evaluation Contract

Configured perturbations are composed through one atomic authority. Each
component declares its required state layout, validates finite state and any
required positive runtime mass, and returns one fallible `PerturbationSample`
containing acceleration, mass derivative, and provenance. Composition evaluates
the base RHS and every perturbation into scratch storage, rejects provider,
geometry, or numeric failure, and commits the complete derivative only after all
components and accumulations are finite.

Construction bundles carry only providers consumed by a perturbation term:
body ephemeris, that body's rotation, and the Sun ephemeris. Central-body
rotation remains available through the resolved provider facet for consumers
that need it, but is not cloned into every perturbation bundle when no term
reads it.

A resolved provider facet does not authorize force construction. Scenario
forces are composed only from the explicit force environment selected by the
request's Environment Demand. A detached base model may still consume a
force-model-free Provider World for maneuver, torque, or actuator queries
without inheriting scenario dynamics or perturbations.

`EphemerisProvider` exposes one fallible query surface for dynamics,
maneuver events, analysis, planning, recipes, and transfers. Queries are valid
only on the provider's closed sampled interval: non-finite or out-of-coverage
time is an error, never an endpoint clamp. A single position sample can supply
position only; velocity and state require authoritative velocities or at least
two explicit position samples.

Zero is a successful result only when the physical model defines it: complete
eclipse for SRP, zero atmospheric density (vacuum), zero atmosphere-relative
flow, or an explicitly inactive thrust command. Short state, missing or invalid
mass, inside-body or singular geometry, provider failure, and non-finite output
are errors rather than fabricated zero force.

### Diagnostic Collection Contract

Acceleration and torque diagnostics share one validate-then-commit reducer.
Providers return owned fallible term batches, so a component failure cannot
leave caller-visible partial terms. Collection requires a nonzero exact model
dimension, finite times, exactly `times.len() * dim` finite state values, and
unique nonempty declared term identities. Every sampled row must emit each
declared identity exactly once with a finite vector; unknown, duplicate,
missing, ragged, or non-finite data is an error carrying sample time and term
provenance.

When acceleration or rigid-body torque diagnostics are explicitly requested
during propagation, both consume the same stitched finite history inside the
fallible response-building path. Torque requests require prepared rigid-body
dynamics with at least one declared torque source. A provider or history
failure aborts the response before either diagnostic result is attached; no
zero-prefilled, empty-provider, or partial sibling result is returned.

### Internal Types
| Type | Location | Description |
|------|----------|-------------|
| `ModelSpec` | `native/core/src/dynamics/dynamics/catalog.rs:71` | `pub(crate)` enum of model construction parameters |
| `DynamicsRequest` | `native/core/src/dynamics/dynamics/request.rs` | `pub(crate)` bundle: model, force environment, distinct rigid-body provider world, perturbations, layout, and optional commands |
| `ManeuverForceSpec` | `native/core/src/dynamics/dynamics/request.rs:64` | Enum wrapping `ThrustForceConfig` |
| `ThrustForceConfig` | `native/core/src/dynamics/dynamics/request.rs:16` | Propulsion + guidance + reference mass |
| `PreparedDynamics` | `native/core/src/dynamics/dynamics/service.rs` | `pub(crate)` output containing the fully composed executable model; environment facets are consumed during preparation rather than retained as result truth |
| `SharedPropagationContext` | `native/core/src/dynamics/propagation/shared_context.rs` | Invariant-bearing scenario model identity plus mandatory full force environment; no environmentless variant |
| `ProviderRequirements` / `ProviderWorldSpec` | `native/core/src/dynamics/dynamics/providers/world.rs` | Exact provider-only dependency declaration and force-model-free resolution input |
| `ResolvedEnvironment` | `native/core/src/dynamics/dynamics/providers/resolution.rs` | `pub(crate)` query object used by both complete force environments and narrow provider worlds |
| `ResolvedDynamicsData` | `native/core/src/dynamics/dynamics/providers/resolution.rs` | `pub(crate)` enum: None/TwoBody/NBody/Cr3bp; provider-only worlds carry None |
| `prepare_dynamics(validated)` | `native/core/src/dynamics/dynamics/service.rs:106` | `pub(crate)` builds, aligns layout, composes perturbations |
| `build_n_body_model_spec(...)` | `native/core/src/dynamics/dynamics/request.rs:113` | `pub(crate)` helper for N-body `ModelSpec` |
| `registered_model_spec(model)` | `native/core/src/dynamics/dynamics/mod.rs:71` | `pub(crate)` downcasts runtime model to `ModelSpec` |
| `MassAugmentedDynamics` | `native/core/src/dynamics/dynamics/service.rs:21` | Internal wrapper lifting 6-state to 7-state |

## Bindings (PyO3)

### Source Files

- `native/bindings/src/modules/dynamics/propagation.rs` — propagation and model list exports
- `native/bindings/src/modules/dynamics/mod.rs` — dynamics binding sub-module wiring
- `native/bindings/src/types/runtime/result.rs` — `ModelInfo` and trajectory-analysis result types

### Types
| Binding Type | Location | Maps To |
|--------------|----------|---------|
| `ModelInfo` | `native/bindings/src/types/runtime/result.rs:901` | Core `ModelDescriptor` |

### Exports
| Function | Location | Description |
|----------|----------|-------------|
| `list_models()` | `native/bindings/src/modules/dynamics/propagation.rs:30` | Returns list of `ModelInfo` to Python |
| `resample_trajectory(...)` | `native/bindings/src/modules/dynamics/propagation.rs:48` | Interpolate trajectory onto new time grid |
| `trajectory_derived_quantities(states)` | `native/bindings/src/modules/dynamics/propagation.rs:79` | Compute speed, energy, etc. from state array |
| `register(m)` | `native/bindings/src/modules/dynamics/propagation.rs` | Registers analysis-only exports and native resource-limit constants; direct propagation exports remain absent |

## Python API

### Source Files

- `python/src/leibniz/api/dynamics/__init__.py` — empty package init
- `python/src/leibniz/api/dynamics/cr3bp.py` — `CR3BP` analysis facade
- `python/src/leibniz/api/dynamics/transfers.py` — `Transfer` analysis facade
- `python/src/leibniz/api/dynamics/elements.py` — `KeplerianElements`, `CartesianElements`, conversion functions
- `python/src/leibniz/api/mission/simulation.py` — the sole Python execution facade and propagation option types
- `python/src/leibniz/api/__init__.py` — re-exports `Simulation`, `run_simulation`, `Transfer`, `CR3BP`, and `KeplerianElements`

### Classes & Methods
| Class.method | Location | Description |
|--------------|----------|-------------|
| `Simulation.run` | `python/src/leibniz/api/mission/simulation.py` | Execute the unified multi-spacecraft simulation contract |
| `run_simulation` | `python/src/leibniz/api/mission/simulation.py` | Functional wrapper over the same unified execution authority |
| `IntegratorConfig` | `python/src/leibniz/api/mission/simulation.py` | Integrator method, tolerances, and step limits for unified simulation |
| `PropagationDiagnosticsConfig` | `python/src/leibniz/api/mission/simulation.py` | Acceleration and torque diagnostic selection for unified simulation |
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
- `compose_dynamics()` rejects a mass-dependent component on `Translational6`, validates exact finite RHS state and derivative dimensions, and atomically commits only complete finite samples.
- Drag and SRP require `TranslationalMass7` with finite positive runtime mass; atmospheric-flow and gravity singularities fail explicitly.
- Every `EphemerisProvider` consumer rejects non-finite/out-of-coverage time and missing velocity support instead of endpoint clamping or fabricating zero velocity.
- Diagnostic providers and collectors require exact finite history cardinality and exact unique declared/emitted term alignment; requested collection failure aborts propagation response construction.
- `StateLayout::Arbitrary` is accepted as a pass-through but rejected at the Python trajectory layer.
- Generic callerless interpolation functions cannot form a second sampled-data
  authority: raw zero/clamp/ragged scalar/vector/matrix helpers and fallback
  matrix orthonormalization are deleted. Live trajectory, frame, Hermite, and
  sampled-rotation paths validate their own time, shape, and rotation domains.

## Cross-References

- [propagation.md](propagation.md) — `PropagationService` consumes `PreparedDynamics`
- [context.md](../context.md) — `Context` provides body registry and SPICE for environment resolution
- [environment.md](../environment.md) — `ResolvedEnvironment` bridges scenario spec to runtime providers
- [trajectory.md](../trajectory.md) — trajectory layer consumes `StateLayout` for column interpretation
- [cr3bp.md](../cr3bp.md) — CR3BP-specific analysis services
- [hamiltonian.md](../hamiltonian.md) — polynomial Hamiltonian model details
- [scenario.md](../scenario.md) — `ScenarioSpec` and `DynamicsSpec` drive environment resolution
