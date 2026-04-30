# Environment — Current State

## Overview

`ResolvedEnvironment` is the native runtime materialization of a `ScenarioSpec` for prepared execution. It is built in Rust, used internally by native services, and does not cross the Python boundary as a first-class object. Python-visible environment types are result carriers for frame, ground-track, and SPICE queries.

## Native Core

### Source Files

- `native/core/src/dynamics/dynamics/providers/resolution.rs` — resolution logic, `ResolvedEnvironment`, perturbation specs
- `native/core/src/dynamics/dynamics/providers/runtime.rs` — `ProviderCacheStats`
- `native/core/src/dynamics/dynamics/providers/mod.rs` — re-exports
- `native/core/src/runtime/context.rs` — `Context` with `resolve_environment` entry points

### Public Types
| Type | Location | Description |
|------|----------|-------------|
| `ProviderCacheStats` | `native/core/src/dynamics/dynamics/providers/runtime.rs:4` | Sun, central-body, rotation cache stats bundle |
| `Context` | `native/core/src/runtime/context.rs:31` | Immutable SPICE + body-registry context, `Send + Sync` |

### Public API
| Function / Method | Location | Description |
|--------------------|----------|-------------|
| `Context::new` | `native/core/src/runtime/context.rs:38` | Construct from SPICE backend and body registry |
| `Context::spice` | `native/core/src/runtime/context.rs:43` | Access the SPICE ephemeris backend |
| `Context::bodies` | `native/core/src/runtime/context.rs:48` | Access the celestial body registry |

### Internal Types
| Type | Location | Description |
|------|----------|-------------|
| `ResolvedEnvironment` | `native/core/src/dynamics/dynamics/providers/resolution.rs:306` | Arc-backed resolved runtime environment |
| `ResolvedDynamicsData` | `native/core/src/dynamics/dynamics/providers/resolution.rs:39` | Enum: None, TwoBody, NBody, Cr3bp |
| `EnvironmentResolutionRequirements` | `native/core/src/dynamics/dynamics/providers/resolution.rs:327` | Extra vector/rotation body handles requested |
| `ResolvedPerturbationSpec` | `native/core/src/dynamics/dynamics/providers/resolution.rs:210` | Enum: Gravity, Drag, Srp resolved specs |
| `GravityModel` | `native/core/src/dynamics/dynamics/providers/resolution.rs:94` | Enum: Zonal or Egm2008 gravity model |
| `GravityPerturbationSpec` | `native/core/src/dynamics/dynamics/providers/resolution.rs:150` | Resolved gravity perturbation parameters |
| `DragPerturbationSpec` | `native/core/src/dynamics/dynamics/providers/resolution.rs:169` | Resolved drag perturbation parameters |
| `SrpPerturbationSpec` | `native/core/src/dynamics/dynamics/providers/resolution.rs:188` | Resolved SRP perturbation parameters |
| `ResolvedEnvironmentData` | `native/core/src/dynamics/dynamics/providers/resolution.rs:294` | Inner struct behind `Arc` in `ResolvedEnvironment` |

### Internal API
| Function / Method | Location | Description |
|--------------------|----------|-------------|
| `resolve_environment` | `native/core/src/dynamics/dynamics/providers/resolution.rs:733` | Resolve environment from scenario and eval times |
| `resolve_environment_with_requirements` | `native/core/src/dynamics/dynamics/providers/resolution.rs:746` | Resolve with extra vector/rotation requirements |
| `Context::resolve_environment` | `native/core/src/runtime/context.rs:53` | Delegate to free function |
| `Context::resolve_environment_with_requirements` | `native/core/src/runtime/context.rs:61` | Delegate with extra requirements |
| `ResolvedEnvironment::dynamics` | `native/core/src/dynamics/dynamics/providers/resolution.rs:427` | Access resolved dynamics data |
| `ResolvedEnvironment::nbody_ephemeris` | `native/core/src/dynamics/dynamics/providers/resolution.rs:431` | N-body ephemeris if NBody dynamics |
| `ResolvedEnvironment::central_body` | `native/core/src/dynamics/dynamics/providers/resolution.rs:438` | Central `CelestialBody` reference |
| `ResolvedEnvironment::central_body_id` | `native/core/src/dynamics/dynamics/providers/resolution.rs:442` | Central body `BodyId` |
| `ResolvedEnvironment::body_order` | `native/core/src/dynamics/dynamics/providers/resolution.rs:446` | Ordered body IDs that were materialized |
| `ResolvedEnvironment::resolved_body` | `native/core/src/dynamics/dynamics/providers/resolution.rs:450` | Lookup body by `BodyId` |
| `ResolvedEnvironment::resolved_body_by_name` | `native/core/src/dynamics/dynamics/providers/resolution.rs:457` | Case-insensitive body name lookup |
| `ResolvedEnvironment::soi_radius_km` | `native/core/src/dynamics/dynamics/providers/resolution.rs:465` | SOI radius by `BodyId` |
| `ResolvedEnvironment::soi_radius_km_by_name` | `native/core/src/dynamics/dynamics/providers/resolution.rs:472` | SOI radius by name |
| `ResolvedEnvironment::perturbation_configs` | `native/core/src/dynamics/dynamics/providers/resolution.rs:485` | Build perturbation configs for a spacecraft |
| `ResolvedEnvironment::body_provider` | `native/core/src/dynamics/dynamics/providers/resolution.rs:496` | Ephemeris provider by `BodyId` |
| `ResolvedEnvironment::body_provider_by_name` | `native/core/src/dynamics/dynamics/providers/resolution.rs:500` | Ephemeris provider by name |
| `ResolvedEnvironment::body_id_by_name` | `native/core/src/dynamics/dynamics/providers/resolution.rs:508` | Resolve `BodyId` from name across all maps |
| `ResolvedEnvironment::rotation_provider` | `native/core/src/dynamics/dynamics/providers/resolution.rs:527` | Rotation provider by `BodyId` |
| `ResolvedEnvironment::rotation_provider_by_name` | `native/core/src/dynamics/dynamics/providers/resolution.rs:531` | Rotation provider by name |
| `ResolvedEnvironment::sun_provider` | `native/core/src/dynamics/dynamics/providers/resolution.rs:539` | Sun ephemeris provider |
| `ResolvedEnvironment::central_body_provider` | `native/core/src/dynamics/dynamics/providers/resolution.rs:543` | Central body ephemeris provider |
| `ResolvedEnvironment::central_body_rotation` | `native/core/src/dynamics/dynamics/providers/resolution.rs:550` | Central body rotation provider |
| `ResolvedEnvironment::validate_perturbations` | `native/core/src/dynamics/dynamics/providers/resolution.rs:557` | Validate providers exist for perturbation configs |
| `ResolvedEnvironment::cache_stats` | `native/core/src/dynamics/dynamics/providers/resolution.rs:600` | Collect sun/central-body/rotation cache stats |
| `ResolvedDynamicsData::to_model_spec` | `native/core/src/dynamics/dynamics/providers/resolution.rs:708` | Convert to runtime `ModelSpec` |
| `EnvironmentResolutionRequirements::with_vector_body` | `native/core/src/dynamics/dynamics/providers/resolution.rs:333` | Add a vector body requirement |
| `EnvironmentResolutionRequirements::with_rotation_body` | `native/core/src/dynamics/dynamics/providers/resolution.rs:338` | Add a rotation body requirement |
| `EnvironmentResolutionRequirements::merge_from` | `native/core/src/dynamics/dynamics/providers/resolution.rs:344` | Merge requirements from another instance |

## Bindings (PyO3)

### Source Files

- `native/bindings/src/types/environment/mod.rs` — type submodule declarations
- `native/bindings/src/types/environment/frames.rs` — `FrameType` enum
- `native/bindings/src/types/environment/frame_result.rs` — frame/ground-track/terminator result types
- `native/bindings/src/types/environment/spice_result.rs` — `SpiceBodyStates`, `SpiceSpinAngles`
- `native/bindings/src/modules/environment/mod.rs` — module registration hub
- `native/bindings/src/modules/environment/bodies.rs` — `PyCelestialBody`, `PyBodyRegistry`, `PyMultiBodyStates`
- `native/bindings/src/modules/environment/frames.rs` — frame-related exports (empty)
- `native/bindings/src/modules/environment/vectors.rs` — `compute_frame_xyz_basis`, `compute_lvlh_basis`, `compute_frame_vectors`
- `native/bindings/src/modules/environment/spice.rs` — `init_spice_backend`
- `native/bindings/src/modules/environment/frame_input.rs` — frame param extraction helpers
- `native/bindings/src/modules/environment/frame_output.rs` — core-to-binding result converters
- `native/bindings/src/modules/environment/accel_reframe.rs` — acceleration diagnostics reframing

### Types
| Binding Type | Location | Maps To |
|--------------|----------|---------|
| `FrameType` | `native/bindings/src/types/environment/frames.rs:5` | Python enum for frame types |
| `TerminatorResult` | `native/bindings/src/types/environment/frame_result.rs:31` | `native_core::analysis::coverage::terminator::Terminator` |
| `GroundTrackResult` | `native/bindings/src/types/environment/frame_result.rs:92` | `native_core::analysis::coverage::groundtrack::GroundTrack` |
| `GroundTracksResult` | `native/bindings/src/types/environment/frame_result.rs:142` | Batch wrapper over `Vec<Option<GroundTrackResult>>` |
| `FrameOutputResult` | `native/bindings/src/types/environment/frame_result.rs:177` | Single frame transform output |
| `BatchFrameOutputResult` | `native/bindings/src/types/environment/frame_result.rs:236` | Batch frame transform output |
| `FrameXyzBasisResult` | `native/bindings/src/types/environment/frame_result.rs:328` | XYZ basis (n_times, 3, 3) |
| `LvlhBasisResult` | `native/bindings/src/types/environment/frame_result.rs:386` | LVLH basis (n_times, 3, 3) |
| `FrameVectorsBundleResult` | `native/bindings/src/types/environment/frame_result.rs:433` | XYZ + optional LVLH basis bundle |
| `SpiceBodyStates` | `native/bindings/src/types/environment/spice_result.rs:14` | Dict-like body-name-to-state-array mapping |
| `SpiceSpinAngles` | `native/bindings/src/types/environment/spice_result.rs:69` | Dict-like body-name-to-spin-angle mapping |
| `PyCelestialBody` | `native/bindings/src/modules/environment/bodies.rs:18` | `native_core::environment::bodies::CelestialBody` |
| `PyMultiBodyStates` | `native/bindings/src/modules/environment/bodies.rs:177` | `native_core::environment::bodies::MultiBodyStates` |
| `PyBodyRegistry` | `native/bindings/src/modules/environment/bodies.rs:267` | `native_core::environment::bodies::BodyRegistry` |

### Exports
| Function | Location | Description |
|----------|----------|-------------|
| `compute_frame_xyz_basis` | `native/bindings/src/modules/environment/vectors.rs:24` | XYZ basis for a frame at sample times |
| `compute_lvlh_basis` | `native/bindings/src/modules/environment/vectors.rs:64` | LVLH (RSW) basis from trajectory states |
| `compute_frame_vectors` | `native/bindings/src/modules/environment/vectors.rs:142` | Frame vectors bundle (XYZ + optional LVLH) |
| `init_spice_backend` | `native/bindings/src/modules/environment/spice.rs:8` | Initialize native SPICE DLL backend |
| `reframe_accel_diagnostics` | `native/bindings/src/modules/environment/accel_reframe.rs:60` | Reframe acceleration diagnostics to target frame |
| `reframe_accel_spice_constant` | `native/bindings/src/modules/environment/accel_reframe.rs:137` | Constant-rotation accel reframe via SPICE |
| `bodies::register` | `native/bindings/src/modules/environment/bodies.rs:360` | Register CelestialBody, MultiBodyStates, BodyRegistry |
| `vectors::register` | `native/bindings/src/modules/environment/vectors.rs:177` | Register frame/LVLH/vector compute functions |
| `spice::register` | `native/bindings/src/modules/environment/spice.rs:13` | Register `init_spice_backend` |
| `accel_reframe::register` | `native/bindings/src/modules/environment/accel_reframe.rs:163` | Register accel reframe functions |

## Python API

### Source Files

- `python/src/leibniz/api/environment/frames.py` — `Frames` class, `GroundTrack` dataclass
- `python/src/leibniz/api/runtime/context.py` — `Context` wrapper

### Classes & Methods
| Class.method | Location | Description |
|--------------|----------|-------------|
| `Context.__init__` | `python/src/leibniz/api/runtime/context.py:11` | Wrap `_native.Context` |
| `Context.native` | `python/src/leibniz/api/runtime/context.py:14` | Property returning raw native context |
| `Context.bodies` | `python/src/leibniz/api/runtime/context.py:18` | Delegate to native body registry |
| `GroundTrack` | `python/src/leibniz/api/environment/frames.py:17` | Dataclass: lat, lon, alt, terminator |
| `Frames.__init__` | `python/src/leibniz/api/environment/frames.py:57` | Bind to a reference body with optional params |
| `Frames.transform` | `python/src/leibniz/api/environment/frames.py:67` | Transform trajectory to target frame |
| `Frames.basis_vectors` | `python/src/leibniz/api/environment/frames.py:85` | XYZ basis via `_native.compute_frame_xyz_basis` |
| `Frames.lvlh_basis` | `python/src/leibniz/api/environment/frames.py:114` | LVLH basis via `_native.compute_lvlh_basis` |
| `Frames.ground_track` | `python/src/leibniz/api/environment/frames.py:138` | Ground track + terminator via native helpers |
| `_catalog_context` | `python/src/leibniz/api/runtime/context.py:26` | Cached singleton `Context` factory |

## Validation Rules

- Epoch must be present when perturbation requirements need one (`validate_resolution_epoch`)
- `validate_complete_for_scenario` checks every body_order entry, scenario body, requirement body, and perturbation body has resolved metadata and providers
- Drag/EGM2008 perturbations require both ephemeris and rotation providers for their body
- SRP perturbations require a resolved sun provider and occulting-body provider
- `EnvironmentResolutionRequirements.with_rotation_body` also inserts into `vector_bodies`

## Cross-References

- Analysis current state: `current/analysis.md`
- Propagation service: `native/core/src/dynamics/propagation/service.rs`
- Maneuver event conditions: `native/core/src/dynamics/maneuvers/event_conditions.rs`
- Transfer service: `native/core/src/dynamics/transfers/service.rs`
- Mission objectives service: `native/core/src/mission/objectives/service.rs`
- Mission planner: `native/core/src/mission/objectives/planner.rs`
- Coverage service: `native/core/src/analysis/coverage/service.rs`
- Access service: `native/core/src/analysis/access/service.rs`
- Perturbation builders: `native/core/src/dynamics/dynamics/perturbations/*`
- Python scenario spec builder: `python/src/leibniz/api/mission/scenario.py`
