# Environment — Current State

## Overview

`ResolvedEnvironment` is the native runtime materialization of a `ScenarioSpec` for prepared execution. It is built in Rust, used internally by native services, and does not cross the Python boundary as a first-class object. Python-visible environment types are result carriers for frame, ground-track, and SPICE queries.

M2 adds two new environment single homes, both native-core domain code (no serde, no PyO3): the `environment/magnetics/` module (planetary magnetic-field models, consumed by the magnetic torque and, from M5 on, FSW-facing environment adapters) and the `environment/eclipse/` module (shared eclipse/shadow geometry, consumed by BOTH the SRP force perturbation and the SRP torque model). M12 extends the magnetics home with the full IGRF-14 spherical-harmonic model (`IgrfFieldModel`). See the [Magnetics Module (M2, extended M12)](#magnetics-module-m2-extended-m12) and [Eclipse Module (M2)](#eclipse-module-m2) sections below.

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

## Magnetics Module (M2, extended M12)

### Overview

`native/core/src/environment/magnetics/` is the single home for planetary
magnetic-field models (frozen plan mandate: one magnetic-field home). Fields
are tesla on J2000 inertial axes; positions are km. The magnetic torque model
(`native/core/src/dynamics/attitude/torques/magnetic.rs`) and the FSW-facing
environment adapters (M5, `native/core/src/adcs/sensors/environment.rs`)
both consume `MagneticFieldModel` from here. The M2 built-in is the IGRF-14
degree-1 tilted dipole; the full IGRF-14 spherical-harmonic model shipped in
M12 (`igrf.rs`, config variant `MagneticFieldConfig::Igrf`, `model_id
"igrf14"`), loading its coefficients via the EGM coefficient-file pattern
(embedded official table plus an optional on-disk `from_file` path with a
process-global FIFO cache).

### Source Files

- `native/core/src/environment/magnetics/mod.rs` — `MagneticFieldModel`
  trait, `MagneticFieldConfig`, `build_magnetic_field`, epoch-window
  constants
- `native/core/src/environment/magnetics/dipole.rs` — `DipoleFieldModel`
  (IGRF-14 degree-1, hardcoded coefficients, no file I/O)
- `native/core/src/environment/magnetics/igrf.rs` — `IgrfFieldModel`
  (M12; full IGRF-14 Schmidt semi-normalized spherical-harmonic field,
  degrees 1..=13, embedded coefficient table + cached file loader)
- `native/core/src/environment/magnetics/data/igrf14coeffs.txt` — vendored
  official IGRF-14 coefficient table (provenance below)

### Coefficient Provenance (M12)

The vendored coefficient file is the official NOAA/IAGA IGRF-14 table:

- File: `native/core/src/environment/magnetics/data/igrf14coeffs.txt`
  (embedded via `include_str!`, parsed once per process)
- Source URL: <https://www.ngdc.noaa.gov/IAGA/vmod/coeffs/igrf14coeffs.txt>
- SHA-256: `8f8d88403028fc4ee92c4f38d97b46e0a87e2cfc496045b43c9e26c1d6b0903c`

### Public Types

| Type | Location | Description |
|------|----------|-------------|
| `MagneticFieldModel` (trait) | `native/core/src/environment/magnetics/mod.rs:32` | Strategy: `model_id()` + `b_field_i_t(t_s, r_i_km)` → tesla on J2000 inertial axes (`t_s` seconds since the model epoch); `Send + Sync` |
| `MagneticFieldConfig` | `native/core/src/environment/magnetics/mod.rs:39` | Pure-data config; variants `Dipole { epoch_decimal_year, gmst0_rad }` and M12 `Igrf { epoch_decimal_year, gmst0_rad, n_max }` (`n_max` = truncation degree, 1..=13) |
| `DipoleFieldModel` | `native/core/src/environment/magnetics/dipole.rs:56` | IGRF-14 degree-1 tilted dipole (`model_id "dipole_igrf14_deg1"`): hardcoded epoch-2025 `g10/g11/h11` (nT) + linear secular-variation rates, frozen at the construction epoch |
| `IgrfFieldModel` | `native/core/src/environment/magnetics/igrf.rs:334` | M12 full IGRF-14 spherical-harmonic field (`model_id "igrf14"`): Schmidt semi-normalized Gauss coefficients (nT) interpolated/extrapolated to the construction epoch and frozen |

### Public API

| Function / Method | Location | Description |
|--------------------|----------|-------------|
| `MagneticFieldConfig::validate` | `native/core/src/environment/magnetics/mod.rs:54` | Epoch decimal year finite and within the inclusive per-variant window — Dipole `[2020.0, 2035.0]`, Igrf `[1900.0, 2030.0]`; `gmst0_rad` finite; Igrf `n_max` within 1..=13 |
| `build_magnetic_field` | `native/core/src/environment/magnetics/mod.rs:112` | Validated config → boxed `MagneticFieldModel` (registry entry point used by `build_torque_models` and the AOCS environment facade); both variants compile-matched |
| `DipoleFieldModel::new` | `native/core/src/environment/magnetics/dipole.rs:64` | Propagates the epoch-2025 coefficients linearly to `epoch_decimal_year` and freezes them (coefficients do NOT evolve with `t_s` during a run) |
| `DipoleFieldModel::b_field_ecef_t` | `native/core/src/environment/magnetics/dipole.rs:88` | Exact cartesian degree-1 form `B = (a/r)³ (3(m̂·r̂)r̂ − m̂)` on Earth-fixed (ECEF) axes, nT scaled to tesla (named unit-conversion point `NT_TO_TESLA`) |
| `DipoleFieldModel::b_field_i_t` (trait impl) | `native/core/src/environment/magnetics/dipole.rs:113` | J2000 evaluation via the GMST-only rotation (see caveat below) |
| `IgrfFieldModel::new` | `native/core/src/environment/magnetics/igrf.rs:348` | Build from the embedded official IGRF-14 table at `epoch_decimal_year` (validates the config, freezes the interpolated/extrapolated Gauss coefficients) |
| `IgrfFieldModel::from_file` | `native/core/src/environment/magnetics/igrf.rs:360` | Build from an on-disk IGRF coefficient file; loads through a process-global FIFO cache (max 4 entries, keyed by canonicalized path — the EGM/gravity coefficient-service loading pattern, incl. Fortran `D`-exponent support) |
| `IgrfFieldModel::b_field_ecef_t` | `native/core/src/environment/magnetics/igrf.rs:416` | Schmidt semi-normalized spherical-harmonic evaluation (`B = −∇V`, diagonal + three-term Legendre recursion, degrees 1..=`n_max`) on Earth-fixed (ECEF) axes; nT scaled to tesla at the same named `NT_TO_TESLA` conversion point |
| `IgrfFieldModel::b_field_i_t` (trait impl) | `native/core/src/environment/magnetics/igrf.rs:505` | J2000 evaluation via the same GMST-only rotation as the dipole (see caveat below); guards non-finite `t_s` |

### Validation Rules and Caveats

- **GMST-only rotation (permanent documented approximation)**: the inertial
  evaluation rotates J2000 into ECEF with a plain z-axis rotation `R3(θ)`,
  `θ = gmst0_rad + Ω_earth · t_s` — precession, nutation, and polar motion
  are deliberately ignored. The full IGRF-14 model shipped in M12 keeps this
  SAME frame chain: the GMST-only rotation is a permanent documented
  approximation shared by BOTH field models (dipole and full IGRF), adequate
  because the fixture validation is frame-free in ECEF. `t_s` is propagation
  time in seconds and `gmst0_rad` anchors the Earth orientation at `t = 0`
  (`native/core/src/environment/magnetics/dipole.rs:12`-`:19`,
  `native/core/src/environment/magnetics/igrf.rs:8`-`:15`).
- Epoch windows are per variant, validated at config time and **frozen at
  construction** (coefficients do NOT evolve with `t_s` during a run):
  Dipole `[2020.0, 2035.0]` (inclusive) is the sanctioned secular-variation
  extrapolation range for the hardcoded IGRF-14 epoch-2025 coefficients
  (`native/core/src/environment/magnetics/mod.rs:18`-`:19`); Igrf
  `[1900.0, 2030.0]` (inclusive) is the definitive IGRF-14 knot span
  1900–2025 plus the 5-year linear secular-variation extrapolation window
  (`native/core/src/environment/magnetics/mod.rs:24`-`:25`). Within the knot
  span the Igrf model interpolates the 26 five-year main-field knot epochs
  linearly (exact at the knots); in `(2025, 2030]` it extrapolates the 2025
  column with the linear SV rates
  (`native/core/src/environment/magnetics/igrf.rs:129`).
- The Igrf evaluation is Schmidt semi-normalized: associated Legendre values
  and theta-derivatives are built by the standard diagonal + three-term
  recursion, and `B = −∇V` is summed in local spherical components before
  rotation to cartesian ECEF; the `1/sin(theta)` factor in the azimuthal
  component is clamped at `1e-12` so the exact geographic pole degrades
  gracefully and stays finite
  (`native/core/src/environment/magnetics/igrf.rs:416`).
- File loading follows the EGM/gravity coefficient-service pattern:
  `IgrfFieldModel::from_file` parses the official text format
  (`#` comments, header lines, `g|h n m` data rows with 26 main-field
  values + 1 SV value, Fortran `D` exponents rewritten to `E`), enforces
  strict completeness (every `g(n,m)` for n 1..=13, `h(n,m)` for m ≥ 1,
  duplicates rejected), and caches parsed tables in a process-global FIFO
  cache (max 4 entries, keyed by canonicalized path)
  (`native/core/src/environment/magnetics/igrf.rs:145`, `:286`).
- Fail-soft: non-finite positions and radii below 1 km return `[0.0; 3]`
  (never panic) on both the ECEF and inertial paths of BOTH models
  (`native/core/src/environment/magnetics/dipole.rs:88`,
  `native/core/src/environment/magnetics/igrf.rs:416`); the inertial paths
  additionally guard non-finite `t_s` (a NaN GMST angle must not turn the
  zero ECEF field into NaN) (`dipole.rs:113`-`:120`, `igrf.rs:505`).
- Frame note: the magnetic torque hands this model positions relative to the
  propagation origin, so the field (and torque) is physical only for
  Earth-centered propagation bases; `build_torque_models` rejects Magnetic
  configs when the resolved environment names a non-Earth central body
  (`native/core/src/dynamics/attitude/torques/magnetic.rs:13`-`:20`,
  `native/core/src/dynamics/attitude/torques/build.rs:56`).

## Eclipse Module (M2)

### Overview

`native/core/src/environment/eclipse/` is the shared eclipse/shadow-geometry
single home. Both the SRP force perturbation
(`native/core/src/dynamics/dynamics/perturbations/srp.rs`) and the SRP torque
model (`native/core/src/dynamics/attitude/torques/srp.rs`) use the SAME
shadow functions defined here (frozen plan mandate). The geometry was
extracted VERBATIM — identical floating-point operation order — from the SRP
force perturbation, so the port is bit-identical and the external Orekit SRP
validation baselines are unaffected. `EclipseModel` itself now lives here;
`perturbations/srp.rs` re-exports it so every existing
`perturbations::srp::EclipseModel` path keeps compiling.

Positions are inertial J2000 km; the returned shadow fraction `ν` is the
visible-Sun fraction in `[0, 1]` (1.0 fully sunlit, 0.0 full umbra, `(0, 1)`
penumbra).

### Source Files

- `native/core/src/environment/eclipse/mod.rs` — `EclipseModel` + the three
  shared shadow functions

### Public Types

| Type | Location | Description |
|------|----------|-------------|
| `EclipseModel` | `native/core/src/environment/eclipse/mod.rs:36` | Enum `Cylindrical` (binary lit/eclipsed) / `Conical` (smooth umbra/penumbra with finite Sun/body angular radii); pure shadow-geometry selector (no spacecraft optical properties); `as_str`/`parse`/`supported_ids` string surface |

### Public API

| Function / Method | Location | Description |
|--------------------|----------|-------------|
| `cylindrical_shadow_fraction` | `native/core/src/environment/eclipse/mod.rs:65` | Binary shadow test: 1.0 sunlit / 0.0 inside the shadow cylinder behind the occulting body |
| `conical_shadow_fraction` | `native/core/src/environment/eclipse/mod.rs:143` | Visible-Sun fraction from apparent-disk overlap (umbra/penumbra/annular cases; circle-circle `overlap_area` helper at `:114`) |
| `shadow_fraction` | `native/core/src/environment/eclipse/mod.rs:214` | Dispatch on `EclipseModel` to the two functions above (bit-exact passthrough) |

### Validation Rules and Caveats

- Non-finite inputs are fail-soft: any NaN/inf position or radius returns
  exactly 1.0 (fully lit) from BOTH models — never NaN, and the two models
  agree with each other on degenerate inputs
  (`native/core/src/environment/eclipse/mod.rs:71`, `:151`).
- Zero radii legitimately disable shadowing: a non-positive occulting-body
  radius (cylindrical) or non-positive sun/body radius (conical) returns
  exactly 1.0 (`native/core/src/environment/eclipse/mod.rs:78`, `:160`).
- Degenerate geometry is fail-soft: body-to-Sun or spacecraft-to-Sun
  distances below 1 km return 1.0; a spacecraft inside the occulting body
  returns 0.0 (`native/core/src/environment/eclipse/mod.rs:85`, `:169`-`:174`).
- Bit-identity contract: the finite-path function bodies must not be
  "cleaned up" — external Orekit SRP baselines depend on the floating-point
  operation order staying identical to the pre-M2 force-path implementation;
  the leading non-finite guards cannot alter any finite-input result
  (`native/core/src/environment/eclipse/mod.rs:9`-`:13`).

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
- M2 torque models consuming the magnetics/eclipse single homes:
  `native/core/src/dynamics/attitude/torques/` — see `current/attitude.md`,
  section "Environmental Torques (M2)"
- M2 validation coverage: `validation/VALIDATION_MATRIX.md`, section
  "Environmental Torques (M2) Native Cases"
- M12 IGRF validation coverage: `validation/VALIDATION_MATRIX.md`, section
  "High-Fidelity Field and External-Comparison Baselines (M12)"; public-API
  integration tests `native/core/tests/igrf_field_m12.rs` (IAGA reference
  fixtures, dipole degree-1 agreement, knot/SV epoch handling, file loader,
  bit-identical rebuilds)
