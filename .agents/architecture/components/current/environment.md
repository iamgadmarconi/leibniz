# Environment — Current State

## Overview

`ResolvedEnvironment` is the full native force-world query object materialized
from a runtime `Context`; it carries dynamics, perturbations, body facts, and
providers. `ResolvedProviderWorld` deliberately carries only the exact body
facts and providers requested by execution. Its object-safe
`ProviderWorldQuery` contract has no dynamics or perturbation facet, while
`EnvironmentQuery` extends that narrow contract for full force worlds. These
objects are internal Rust state and do not cross the Python boundary as
first-class values.

### Run-scoped force and provider worlds

Every validated `PropagationRequest` derives one `EnvironmentDemand` before
runtime resolution. The demand states independently whether translational
truth comes from the scenario force world or a detached explicit/reference
model, and which canonical body metadata, vector, and rotation providers are
needed by maneuvers, rigid-body torques, or magnetic-field actuators. Derivation
is symbolic and performs no provider calls.

The unified-kernel compiler unions the already-validated lane demands into one
`SimulationEnvironmentPlan`. Resolution is deferred until `Simulation::run`
has begun, then completed exactly once before any component runtime is
initialized. If any lane needs scenario forces, one full scenario environment
is resolved with the unioned provider requirements. Otherwise a
`ProviderWorldSpec` resolves only the requested provider facets into a
`ResolvedProviderWorld` and constructs neither scenario dynamics nor
perturbations. When a full world supplies providers, `Arc<dyn
EnvironmentQuery>` is safely upcast to `Arc<dyn ProviderWorldQuery>` without
copying or resolving state again. All dynamics runtimes initialize
against that immutable run world before FSW runtimes or seed-time integration.
Extra provider identities requested alongside an N-body scenario are augmented
as query handles only; they do not become third-body force members.

Every resolved N-body force member carries aligned authoritative position and
velocity samples through `NBodyEphemerisData`, `ModelSpec::NBody`, canonical
replay, and recentering. `EphemerisProvider` and `NBody` evaluate those rows
with the same cubic-Hermite state interpolation: provider geometry and the
third-body force center therefore have one off-grid position authority, and
the reported velocity is the derivative of that same position curve. A
position-only provider retains its explicitly lower-fidelity linear contract;
it cannot enter the resolved N-body model.

Executable N-body force evaluation uses the same closed sample interval as its
body-state providers. Both stored endpoints are valid; a force RHS or
diagnostic query before or after coverage fails before producing any partial
derivative, and a one-state third-body table is executable only at that exact
epoch. Force evaluation never clamps to an endpoint.

Provider-work preflight runs on that same unioned plan. It includes torque and
actuator requirements and charges each shared body provider once per run; no
parallel per-lane requirement derivation may undercount a facet or reject a
valid run by multiplying one shared resolution by the lane count.

The force world and provider world are separate execution facets. A scenario
lane receives both; a detached base-model or reference-orbit lane receives no
scenario force environment and may receive a provider world for event geometry,
finite-burn guidance, aero/SRP torque, magnetic-body validation, or
magnetorquer validation. Provider access therefore cannot silently replace a
detached base model, reattach scenario perturbations, or change the selected
dynamics family.

Provider and gravity-coefficient caches remain bounded runtime optimizations.
Their hit, miss, and eviction counters depend on shared access order and are
observability data, not simulation truth. The kernel does not commit those
counters to state ports or carry them through `SpacecraftRun` or the canonical
`SimulationRun` transport.

### Environment single homes

M2 adds two new environment single homes, both native-core domain code (no serde, no PyO3): the `environment/magnetics/` module (planetary magnetic-field models, consumed by the magnetic torque and, from M5 on, FSW-facing environment adapters) and the `environment/eclipse/` module (shared eclipse/shadow geometry, consumed by BOTH the SRP force perturbation and the SRP torque model). M12 extends the magnetics home with the full IGRF-14 spherical-harmonic model (`IgrfFieldModel`). See the [Magnetics Module (M2, extended M12)](#magnetics-module-m2-extended-m12) and [Eclipse Module (M2)](#eclipse-module-m2) sections below.

Comms C0 adds a third single home: `environment/frames/topocentric.rs`
(public ENU/topocentric math with az/el/range AND rates — the production
azimuth gap fix). See the
[Topocentric Frames Module (C0)](#topocentric-frames-module-c0) section below.

Comms C3 adds a fourth single home: the `environment/rf/` module
(atmospheric RF propagation models, consumed by the C1/C2 comms link chain
through the `LinkSample` seam). See the
[RF Propagation Module (C3)](#rf-propagation-module-c3) section below.

## Native Core

### Source Files

- `native/core/src/dynamics/dynamics/providers/resolution.rs` — resolution logic, `ResolvedEnvironment`, `ResolvedProviderWorld`, perturbation specs
- `native/core/src/dynamics/dynamics/providers/world.rs` — exact provider requirements and force-model-free `ProviderWorldSpec`
- `native/core/src/dynamics/dynamics/providers/validation.rs` — full-environment and provider-world completeness gates
- `native/core/src/dynamics/dynamics/providers/mod.rs` — re-exports
- `native/core/src/dynamics/propagation/environment_demand.rs` — single derivation authority for lane environment demand
- `native/core/src/simulation/kernel/environment.rs` — run-level demand union and deferred resolution
- `native/core/src/runtime/context.rs` — `Context` with `resolve_environment` entry points

### Public Types
| Type | Location | Description |
|------|----------|-------------|
| `Context` | `native/core/src/runtime/context.rs` | Immutable SPICE + body-registry capability context, `Send + Sync` |

### Public API
| Function / Method | Location | Description |
|--------------------|----------|-------------|
| `Context::new` | `native/core/src/runtime/context.rs` | Construct from SPICE backend and body registry |
| `Context::spice` | `native/core/src/runtime/context.rs` | Access the capability-enforcing SPICE adapter |
| `Context::bodies` | `native/core/src/runtime/context.rs` | Access the celestial body registry |
| `AU_KM` | `native/core/src/environment/mod.rs` | Astronomical unit in km (`1.495978707e8`) — the single named au home (re-homed from `dynamics/dynamics/perturbations/srp.rs` in power P0, which re-exports it); shared by the SRP force/torque models and the `power/energy.rs` sun-flux math; never a second au literal in domain code |

### Internal Types
| Type | Location | Description |
|------|----------|-------------|
| `EnvironmentDemand` | `native/core/src/dynamics/propagation/environment_demand.rs` | One validated lane's force-world selection plus exact symbolic provider requirements |
| `ForceWorldDemand` | `native/core/src/dynamics/propagation/environment_demand.rs` | `Scenario` for scenario-owned translational truth or `Detached` for an explicit/reference model |
| `ProviderRequirements` | `native/core/src/dynamics/dynamics/providers/world.rs` | Deterministically ordered metadata, vector, and rotation body identities |
| `ProviderWorldSpec` | `native/core/src/dynamics/dynamics/providers/world.rs` | Force-model-free axes, epoch, body catalog, bounded grid, and provider requirements |
| `SimulationEnvironmentPlan` | `native/core/src/simulation/kernel/environment.rs` | Deferred union of validated lane demands and retained Runtime Context |
| `ResolvedSimulationEnvironment` | `native/core/src/simulation/kernel/environment.rs` | Immutable run world that supplies each lane only its demanded force/provider facets |
| `ProviderWorldQuery` | `native/core/src/dynamics/dynamics/providers/mod.rs` | Object-safe body/provider-only contract; cannot inspect force-model state |
| `EnvironmentQuery` | `native/core/src/dynamics/dynamics/providers/mod.rs` | Full force-world contract extending `ProviderWorldQuery` with dynamics and perturbations |
| `ResolvedProviderWorld` | `native/core/src/dynamics/dynamics/providers/resolution.rs` | Arc-backed provider-only query object with no dynamics or perturbation storage |
| `ResolvedEnvironment` | `native/core/src/dynamics/dynamics/providers/resolution.rs` | Arc-backed full force-world query object |
| `ResolvedDynamicsData` | `native/core/src/dynamics/dynamics/providers/resolution.rs` | Enum: TwoBody, NBody, Cr3bp, Hamiltonian |
| `EnvironmentResolutionRequirements` | `native/core/src/dynamics/dynamics/providers/resolution.rs` | Full-scenario resolution requirements, including the unioned provider facets |
| `ResolvedPerturbationSpec` | `native/core/src/dynamics/dynamics/providers/resolution.rs:210` | Enum: Gravity, Drag, Srp resolved specs |
| `GravityModel` | `native/core/src/dynamics/dynamics/providers/resolution.rs:94` | Enum: Zonal or Egm2008 gravity model |
| `GravityPerturbationSpec` | `native/core/src/dynamics/dynamics/providers/resolution.rs:150` | Resolved gravity perturbation parameters |
| `DragPerturbationSpec` | `native/core/src/dynamics/dynamics/providers/resolution.rs:169` | Resolved drag perturbation parameters |
| `SrpPerturbationSpec` | `native/core/src/dynamics/dynamics/providers/resolution.rs:188` | Resolved SRP perturbation parameters |
| `ResolvedEnvironmentData` | `native/core/src/dynamics/dynamics/providers/resolution.rs` | Inner struct behind `Arc` in `ResolvedEnvironment` |

### Internal API
| Function / Method | Location | Description |
|--------------------|----------|-------------|
| `EnvironmentDemand::derive` | `native/core/src/dynamics/propagation/environment_demand.rs` | Derive maneuver, torque, actuator, and force-world needs once from a validated request |
| `ProviderRequirements::extend` | `native/core/src/dynamics/dynamics/providers/world.rs` | Union lane requirements without provider resolution |
| `ProviderWorldSpec::from_scenario` | `native/core/src/dynamics/dynamics/providers/world.rs` | Bind provider requirements to axes, epoch, ordered catalog, and bounded grid |
| `resolve_provider_world` | `native/core/src/dynamics/dynamics/providers/resolution.rs` | Resolve exact providers without constructing dynamics or perturbations |
| `resolve_environment_with_requirements` | `native/core/src/dynamics/dynamics/providers/resolution.rs` | Resolve the complete scenario force world plus requested provider facets |
| `SimulationEnvironmentPlan::resolve` | `native/core/src/simulation/kernel/environment.rs` | Materialize one coherent run world after execution begins and before component initialization |
| `ResolvedSimulationEnvironment::context_for` | `native/core/src/simulation/kernel/environment.rs` | Project only the force/provider facets declared by one lane's Environment Demand |
| `ResolvedEnvironment::dynamics` | `native/core/src/dynamics/dynamics/providers/resolution.rs` | Access resolved dynamics data on full force worlds only |
| `ResolvedEnvironment::perturbation_configs` | `native/core/src/dynamics/dynamics/providers/mod.rs` | Build force perturbation configs from a full scenario environment |
| `ResolvedEnvironment::body_provider` | `native/core/src/dynamics/dynamics/providers/resolution.rs` | Access a prepared ephemeris provider by canonical body identity |
| `ResolvedEnvironment::rotation_provider` | `native/core/src/dynamics/dynamics/providers/resolution.rs` | Access a prepared rotation provider by canonical body identity |
| `ResolvedDynamicsData::to_model_spec` | `native/core/src/dynamics/dynamics/providers/resolution.rs` | Convert resolved scenario dynamics to the executable model specification |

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
content-identified, successful-only process cache).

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
- `native/core/src/environment/source_snapshot.rs` — bounded stable-read,
  SHA-256 content identity, and successful-only FIFO source-cache authority
  shared with external gravity coefficients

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
| `IgrfFieldModel::from_file` | `native/core/src/environment/magnetics/igrf.rs` | Build from an on-disk IGRF coefficient file; every independent construction performs a bounded stable read and content hash, then reuses only a successfully parsed snapshot with the same canonical path and SHA-256 identity |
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
  duplicates and non-finite values rejected), and admits only successful
  parses to a process-global FIFO cache (max 4 entries). The key contains the
  canonical path, byte length, and SHA-256 content digest; a same-path rewrite
  cannot match an older entry. Reads are capped at 1 MiB before allocation.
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

## Topocentric Frames Module (C0)

### Overview

`native/core/src/environment/frames/topocentric.rs` is the single home for
ENU/topocentric frame math (frozen comms-plan convention):
azimuth/elevation/range AND their time derivatives (Vallado Algorithm 27
family, spherical geodesy). It was promoted from the previously `pub(crate)`
helpers in `analysis/coverage/station.rs`, which now DELEGATES here — no
duplicate ENU math may exist anywhere (`station.rs` keeps thin
`pub(crate)` wrappers and re-exports `geodetic_to_ecef_spherical` /
`surface_normal_spherical` so existing import paths keep compiling). This
fixes the pre-C0 gap where azimuth (and az/el/range rates) were never
computed in any production path.

Conventions: infrastructure layer — raw floats and arrays only, no analysis
imports and no SPICE; positions/ranges km, angles rad, rates per second;
azimuth measured from North toward East (0 = north, π/2 = east) wrapped into
`[0, 2π)`; range-rate positive = opening (the sign C4 Doppler consumes).
Types `TopocentricFrame`, `AzElRange`, `AzElRangeRates` are re-exported at
`environment::frames` (`native/core/src/environment/frames/mod.rs:26`).

### Source Files

- `native/core/src/environment/frames/topocentric.rs` — `TopocentricFrame`,
  `AzElRange`, `AzElRangeRates`, spherical geodesy helpers

### Public Types

| Type | Location | Description |
|------|----------|-------------|
| `AzElRange` | `native/core/src/environment/frames/topocentric.rs:20` | Azimuth/elevation/range of a target seen from the frame origin (rad, rad, km) |
| `AzElRangeRates` | `native/core/src/environment/frames/topocentric.rs:28` | `AzElRange` plus time derivatives (rad/s, rad/s, km/s; range-rate positive = opening) |
| `TopocentricFrame` | `native/core/src/environment/frames/topocentric.rs:39` | Body-fixed East-North-Up frame anchored at a surface site (precomputed sin/cos, `Copy`) |

### Public API

| Function / Method | Location | Description |
|--------------------|----------|-------------|
| `TopocentricFrame::from_geodetic_spherical` | `native/core/src/environment/frames/topocentric.rs:49` | Build from geodetic lat/lon/alt on a spherical body |
| `TopocentricFrame::from_ecef_and_geodetic` | `native/core/src/environment/frames/topocentric.rs:67` | Build from a known body-fixed site position plus lat/lon (for oblate models or published worked examples) |
| `TopocentricFrame::ecef_km` | `native/core/src/environment/frames/topocentric.rs:80` | Body-fixed position of the frame origin (km) |
| `TopocentricFrame::enu_basis` | `native/core/src/environment/frames/topocentric.rs:85` | ENU basis rows `[east, north, up]` in the body-fixed frame |
| `TopocentricFrame::ecef_to_enu` | `native/core/src/environment/frames/topocentric.rs:104` | Rotate a body-fixed vector into ENU components (pure rotation; applies to relative position and velocity alike) |
| `TopocentricFrame::azelrange` | `native/core/src/environment/frames/topocentric.rs:123` | Az/el/range of a body-fixed target position; azimuth wrapped into `[0, 2π)` |
| `TopocentricFrame::azelrange_with_rates` | `native/core/src/environment/frames/topocentric.rs:153` | Az/el/range and their rates from body-fixed target position and velocity (site fixed in the body frame) |
| `geodetic_to_ecef_spherical` | `native/core/src/environment/frames/topocentric.rs:214` | Geodetic to body-fixed cartesian on a spherical body — RELOCATED here from `analysis/coverage/station.rs`, which re-exports it (`native/core/src/analysis/coverage/station.rs:14`) |
| `surface_normal_spherical` | `native/core/src/environment/frames/topocentric.rs:229` | Outward surface normal on a spherical body (also re-exported from `station.rs`) |
| `elevation_from_enu` | `native/core/src/environment/frames/topocentric.rs:237` | Elevation angle (rad, −π/2 to +π/2) of an ENU relative-position vector |

### Validation Rules and Caveats

- **Degenerate geometry is fail-soft (never panics, never NaN)**: at or
  below `DEGENERATE_RANGE_KM = 1e-12` km all output fields are exactly 0.0;
  at zenith/nadir (zero horizontal component) azimuth, azimuth rate, and
  elevation rate are 0.0
  (`native/core/src/environment/frames/topocentric.rs:16`, `:120`-`:133`,
  `:149`-`:184`) — mirroring the `environment/eclipse` fail-soft convention.
- Spherical geodesy only (`r = body_radius_km + alt_km`, no oblateness);
  oblate/WGS84 sites can still use `from_ecef_and_geodetic` with an
  externally computed site ECEF.
- **Delegation rule (frozen)**: `analysis/coverage/station.rs` must delegate
  every ENU/elevation computation here (its `StationGeometry` wraps a
  `TopocentricFrame`; `compute_elevation_series` routes through it) — no
  duplicate ENU math. Enforced by the delegation-equivalence tests in
  `station.rs` and `native/core/tests/comms_foundations_c0.rs`
  (`topocentric_matches_coverage_delegation`, 1e-14).
- Oracle anchors: Vallado Algorithm 27/28 inverse round-trip on the Ex 4-1
  worked-example values (1e-12) and analytic-vs-central-finite-difference
  rate agreement (1e-6) in the module tests.

## RF Propagation Module (C3)

### Overview

`native/core/src/environment/rf/` is the single home for atmospheric RF
propagation models (frozen comms-plan mandate: atmospheric attenuation
lives ONLY here). Inputs are Hz (carrier frequency) and rad (station-local
elevation); outputs are dB. The module mirrors the `environment/magnetics`
factory pattern exactly: a `Send + Sync` strategy trait
(`RfPropagationModel`), a pure-data closed config enum
(`RfPropagationConfig`), and a `build_rf_propagation` factory whose match
has no wildcard arm. The eval hot path is fail-soft (never panics, never
NaN, degenerate input returns exactly 0.0) while `validate` fails loudly at
build time — the magnetics eval/validate split.

Two models: `FreeSpaceOnly` (the null atmosphere — exactly 0.0 dB for
EVERY input, reproducing the C1/C2 free-space chain bit-identically; this
is the final behavior, not a placeholder) and `ItuAnalytic` (analytic
gaseous dry-air + water-vapor attenuation composed with rain attenuation).
The analytic slant-path scaling has a documented 5 degree elevation
validity floor (`ELEVATION_VALIDITY_FLOOR_RAD`): the cosecant scaling is
clamped FLAT below it (bit-exactly equal to the floor value), keeping the
attenuation continuous in elevation — which the Brent root refinement in
the access engine requires.

Sources: ITU-R P.676-3 Annex 2 analytic approximations for the gaseous
fits (also reproduced in Ippolito, *Satellite Communications Systems
Engineering*, ch. 8), the ITU-R P.838-3 embedded regression-coefficient
table (13 spot-frequency rows) for rain, and the classic ITU-R P.618
effective-path and exceedance-probability closed forms — ALL coefficients
are embedded in source with citation comments; no file I/O (plan mandate).
Consumers: `LinkAnalysisService`, `ContactService`, and
`LinkClosureConstraint` inject the per-instant attenuation through the
frozen `LinkSample.atmospheric_db` seam (see [comms.md](comms.md)).

### Source Files

- `native/core/src/environment/rf/mod.rs` — `RfPropagationModel` trait,
  `RfPropagationConfig`, `RainPolarization`, `build_rf_propagation`,
  `ELEVATION_VALIDITY_FLOOR_RAD`, validation windows
- `native/core/src/environment/rf/free_space.rs` — `FreeSpaceOnlyModel`
  (the null atmosphere)
- `native/core/src/environment/rf/gaseous.rs` — ITU-R P.676-style gaseous
  (dry air + water vapor) specific/zenith/slant attenuation (pub fns)
- `native/core/src/environment/rf/rain.rs` — ITU-R P.838-3 coefficients +
  P.618-style rain specific/path/exceedance/slant attenuation (pub fns)
- `native/core/src/environment/rf/itu.rs` — `ItuAnalyticModel`
  (gaseous + rain composite)

### Public Types

| Type | Location | Description |
|------|----------|-------------|
| `RfPropagationModel` (trait) | `native/core/src/environment/rf/mod.rs:39` | Strategy: `model_id()` + `attenuation_db(frequency_hz, elevation_rad)` → dB; pure, never panics, never returns NaN/negative/infinite; degenerate input yields exactly 0.0; continuous in elevation (Brent-refinable); `Send + Sync` |
| `RfPropagationConfig` | `native/core/src/environment/rf/mod.rs:54` | Pure-data closed config enum (`Copy`): `FreeSpaceOnly`, `ItuAnalytic {water_vapor_density_g_m3, rain_rate_mm_h, rain_exceedance_percent, rain_height_km, rain_polarization}` |
| `RainPolarization` | `native/core/src/environment/rf/mod.rs:46` | Rain coefficient-family selector: `Horizontal` / `Vertical` / `Circular` |
| `ELEVATION_VALIDITY_FLOOR_RAD` | `native/core/src/environment/rf/mod.rs:29` | 5 degrees in rad — the documented validity floor of the analytic slant-path scaling; cosecant scaling clamps FLAT (bit-exactly) below it |
| `FreeSpaceOnlyModel` | `native/core/src/environment/rf/free_space.rs:15` | The null atmosphere (`model_id "free_space_only"`): exactly 0.0 dB for EVERY input — the bit-identical C1/C2 free-space reproduction guarantee |
| `ItuAnalyticModel` | `native/core/src/environment/rf/itu.rs:22` | Analytic composite (`model_id "itu_analytic"`): total attenuation = P.676-style gaseous slant term + P.838/P.618-style rain slant term at the frozen construction parameters |

### Public API

| Function / Method | Location | Description |
|--------------------|----------|-------------|
| `RfPropagationConfig::validate` | `native/core/src/environment/rf/mod.rs:82` | Loud build-time validation: every `ItuAnalytic` numeric field finite and inside its inclusive window (see Validation Rules); rejections name the field, both bounds, and the got value |
| `build_rf_propagation` | `native/core/src/environment/rf/mod.rs:123` | Validated config → boxed `RfPropagationModel` (wildcard-free match; the factory entry point used by `LinkAnalysisService`, `ContactService`, and `LinkClosureConstraint`) |
| `FreeSpaceOnlyModel::attenuation_db` (trait impl) | `native/core/src/environment/rf/free_space.rs:24` | Exactly 0.0 for every input — including NaN/±inf (bit-identical C1 reproduction; final behavior, not a placeholder) |
| `ItuAnalyticModel::new` | `native/core/src/environment/rf/itu.rs:36` | Re-validates by constructing the `ItuAnalytic` config variant and calling `validate` (single-validation-source idiom, mirroring `DipoleFieldModel::new`) |
| `ItuAnalyticModel::attenuation_db` (trait impl) | `native/core/src/environment/rf/itu.rs:75` | Gaseous slant + rain slant sum; non-finite/non-positive frequency or non-finite elevation returns exactly 0.0; a defensive final clamp keeps the total finite and at least 0.0 (never-negative keeps atmosphere contacts a subset of free-space contacts) |
| `gaseous_specific_attenuation_dry_db_km` | `native/core/src/environment/rf/gaseous.rs:156` | Dry-air specific attenuation γ_o(f), dB/km (ITU-R P.676-3 Annex 2 fit, f below the 60 GHz oxygen complex) |
| `gaseous_specific_attenuation_water_db_km` | `native/core/src/environment/rf/gaseous.rs:171` | Water-vapor specific attenuation γ_w(f, ρ), dB/km (P.676-3 Annex 2 fit; 22.2 / 183.3 / 325.4 GHz resonance lines) |
| `gaseous_zenith_attenuation_db` | `native/core/src/environment/rf/gaseous.rs:196` | Zenith total via equivalent heights: `A = γ_o·h_o + γ_w·h_w(f)` with h_o = 6 km |
| `gaseous_slant_attenuation_db` | `native/core/src/environment/rf/gaseous.rs:216` | Cosecant (flat-slab) slant scaling `A_zenith / sin(max(el, floor))` — flat below the 5 degree floor, continuous across it |
| `rain_coefficients` | `native/core/src/environment/rf/rain.rs:130` | Power-law `(k, α)` at frequency/polarization: bit-exact at the 13 embedded P.838-3 spot rows, log-log interpolated strictly between them, flat-clamped into [1, 40] GHz; `Circular` = the P.838 τ = 45° combination of the interpolated H/V values |
| `rain_specific_attenuation_db_km` | `native/core/src/environment/rf/rain.rs:163` | `γ_R = k·R^α` (P.838-3 power law); zero rain returns exactly 0.0 |
| `rain_exceedance_scale` | `native/core/src/environment/rf/rain.rs:187` | Legacy P.618 closed form `0.12·p^−(0.546 + 0.043·log10 p)`, flat-clamped into [0.001, 5] percent; ≈1 at the 0.01 percent reference |
| `rain_effective_path_km` | `native/core/src/environment/rf/rain.rs:214` | Slant path `h_R / sin(el_eff)` times the P.618 horizontal reduction factor `r = 1/(1 + L_G/L_0)`, `L_0 = 35·exp(−0.015·min(R, 100))`; same 5 degree floor/flat clamp as the gaseous module |
| `rain_slant_attenuation_db` | `native/core/src/environment/rf/rain.rs:241` | Total rain attenuation `A = γ_R · L_s · r · scale(p)` |

### Validation Rules and Caveats

- **Parameter windows** (inclusive, enforced by `RfPropagationConfig::validate`
  and re-checked by `ItuAnalyticModel::new`;
  `native/core/src/environment/rf/mod.rs:69`-`:76`): water-vapor density
  `[0, 50]` g/m³, rain rate `[0, 500]` mm/h, exceedance `[0.001, 5]`
  percent, rain height `[0, 20]` km; every rejection names the field, both
  bounds, and the offending value.
- **Frequency clamp windows** (flat clamps — outside values bit-equal the
  edge): gaseous `[1, 57]` GHz (the P.676-3 Annex 2 fit's stated range
  below the 60 GHz oxygen complex;
  `native/core/src/environment/rf/gaseous.rs:38`-`:44`), rain `[1, 40]` GHz
  (the embedded P.838-3 table span;
  `native/core/src/environment/rf/rain.rs:27`-`:28`, `:135`-`:140`).
- **Fail-soft eval / loud validate split** (magnetics convention):
  attenuation is ALWAYS finite and at least 0.0, never NaN; degenerate
  input (non-finite/non-positive frequency, non-finite elevation,
  non-finite/negative density, zero rain) returns exactly 0.0; pathological
  guard-passing overflow saturates at `f64::MAX`
  (`native/core/src/environment/rf/gaseous.rs:69`,
  `native/core/src/environment/rf/rain.rs:66`).
- **Continuity guarantee**: outputs are continuous in elevation — the
  validity floor is a FLAT clamp, not a step — so the link-closure
  switching function `g` stays Brent-refinable in the access engine
  (`native/core/src/environment/rf/gaseous.rs:207`-`:211`,
  `native/core/src/environment/rf/rain.rs:200`-`:204`).
- **v1 simplifications** (documented, deliberate): flat-slab cosecant
  gaseous scaling (no layered/refracted atmosphere model); the rain
  polarization combination is elevation-independent (P.838 τ = 45° with the
  elevation term dropped — exact for circular polarization;
  `native/core/src/environment/rf/rain.rs:145`-`:152`); `rain_height_km` is
  the rain-layer height ABOVE the station, so station altitude never enters
  the model (`native/core/src/environment/rf/rain.rs:214`).
- Published-anchor coverage (embedded, 0.1 dB class): DSN 810-005 zenith
  gaseous classes at S/X band, the P.676 22.235 GHz water-line class, and
  the 12 GHz / 42 mm/h rain worked value — see
  `validation/VALIDATION_MATRIX.md`, section "Atmospheric RF Propagation
  (C3) Native Cases"; external ITU baselines arrive with C10.

## Element-Backed Body Ephemeris

`KeplerianElementsSource` is a valid-by-construction body ephemeris adapter.
It owns validated `MeanOrbitalElements`, a finite element epoch, and one exact
`BodyRegistryKey` for its SPICE-backed center. Its fields are private; CLI and
Python registration both lower through the same core constructors before a
prospective registry mutation.

State evaluation requires a finite query epoch and finite positive center
gravitational parameter. It delegates to the fallible Kepler propagation
kernel and propagates anomaly nonconvergence, invalid conics, numeric overflow,
and non-finite Cartesian output as typed errors. It never returns a zero state,
the input mean anomaly, or a periapsis state as a recovery value.

## Canonical Frame Transformation Authority (F01)

`FrameTransformService` is the single authority for any-to-any state and
vector transformation. It computes one transform or a batch through the frame
tree and composes origin translation, axis rotation, and rotation-rate terms in
one place. The former `BatchFrameService`, `FrameService::execute`, and
`FrameResult` execution facade are deleted.

`FrameEngineRegistry` has the narrower Strategy role of producing sampled
frame bases. Its engines select inertial, body-fixed, synodic, CR3BP, and local
orbital basis algorithms; they do not transform trajectory buffers or return a
second state-transform result. Frame-vector projections and acceleration
diagnostic reframing consume the retained basis or canonical transform
services directly. There is no duplicate request-owned frame-vector compute
method or single-sample acceleration-reframe context.

### Domain Language

| Term | Meaning |
| --- | --- |
| **Canonical frame transformation** | Any-to-any origin and axes conversion owned by `FrameTransformService`, including batch composition. |
| **Frame basis strategy** | A `FrameEngine` implementation that computes axes expressed in J2000 for one frame family without becoming an alternate state-transform executor. |

## Exact Frame-Series Epoch Authority (D10)

Frame transforms treat epochs and derivative geometry as required domain data.
`FrameRequest` and batch/frame-vector boundaries validate one explicit finite,
strictly increasing epoch axis for every nonempty ephemeris, trajectory, and
reference series, with exact cardinality before any indexed use. A reference
trajectory is selected as one state-and-epoch pair; a partial reference cannot
silently borrow the transformed trajectory's epochs.

Frame interpolation is defined only on the closed source interval. The shared
frame sampler and engine bracket builder reject empty sources, non-finite or
unordered axes, out-of-range queries, and cardinality mismatches. They never
stretch values by index, repeat a singleton at another epoch, clamp an
endpoint, synthesize a time grid, or manufacture a zero reference.

Velocity and rotation-rate consumers preserve the same authority boundary.
Reference-body velocity samples must be supplied by the ephemeris provider;
positions are not differentiated as a recovery policy. Finite-difference
rotation geometry is fallible and requires at least two exactly aligned
samples. Local-orbital and synodic basis construction rejects missing,
non-finite, coincident, or collinear defining motion instead of choosing a
zero rate or fixed axis. Frame-vector and acceleration-diagnostic reframing
use the same closed-interval rules; ground-track receives already-resolved
body-fixed states from the analysis service.

### Domain Language

| Term | Meaning |
| --- | --- |
| **Frame epoch axis** | The explicit ordered epochs attached to one frame sample series; cardinality is part of the series invariant and is never inferred from another buffer. |
| **Reference state series** | One inseparable position/velocity-and-epoch series that defines a frame origin or orientation. |
| **Closed-interval sampling** | Interpolation where both stored endpoints are valid and every query outside them is an error; it excludes clamping and extrapolation. |
| **Authoritative derivative geometry** | Provider-supplied velocity or a derivative computed from at least two explicit, finite, strictly ordered samples; missing geometry has no zero substitute. |

### Source Files

- `native/core/src/environment/frames/math.rs` — epoch validation,
  closed-interval vector sampling, and fallible derivative/basis geometry
- `native/core/src/environment/frames/request.rs` — aligned frame request
  construction
- `native/core/src/environment/frames/engines/interpolation.rs` — fallible
  closed-interval brackets used by rotating engines
- `native/core/src/analysis/coverage/service.rs` — resolved body-fixed
  ground-track sampling before geographic projection
- `native/core/src/environment/frames/accel_reframe.rs` — authoritative
  position/velocity sampling for diagnostic reframing

## Registry-Resolved CR3BP Mass Authority (D13)

A real-ephemeris CR3BP frame resolves its exact primary and secondary
`BodyRegistryKey` values through the runtime `BodyRegistry` before computing
any frame output. The registered gravitational parameters pass the same shared
canonical mass-pair derivation as `Cr3bpDynamicSystem`: both are finite and
strictly positive, the primary parameter is strictly greater than the
secondary, their sum remains finite, and `mu = gm_secondary / (gm_primary +
gm_secondary)` lies in `(0, 0.5)`.

Unknown bodies, invalid registered parameters, reversed roles, an overflowing
sum, or an invalid derived ratio return typed validation errors. The
real-ephemeris engine never substitutes an equal-mass ratio or any other
numeric default. Named idealized CR3BP systems continue to use their validated
system descriptors; this rule governs the separate registry-backed
real-ephemeris path.

### Domain Language

| Term | Meaning |
| --- | --- |
| **Registry-resolved CR3BP mass pair** | Exact primary/secondary registry identities and their validated gravitational parameters, reduced to one canonical mass ratio without fallback. |
| **Canonical CR3BP ordering** | The named primary has strictly greater gravitational parameter than the named secondary, yielding a ratio strictly between zero and one half. |

### Source Files

- `native/core/src/dynamics/cr3bp/systems.rs` — shared canonical mass-pair and
  ratio derivation
- `native/core/src/environment/frames/engines/cr3bp_rotating.rs` — exact
  registry resolution and real-ephemeris frame execution

## Sampled Rotation Authority (D11)

`RotationProvider` is the single prepared orientation authority shared by
environment analysis and force/torque evaluation. Resolved zonal gravity and
atmospheric co-rotation deterministically require a SPICE state transform for
the perturbed body; the same transform supplies both scenario-to-body-fixed
orientation and angular velocity, with no catalog-pole or catalog-spin
fallback. A sampled provider validates finite, strictly increasing epochs and
one proper SO(3) matrix per epoch during construction, converts the matrices to
a sign-continuous unit-quaternion chain, and evaluates only inside the closed
prepared interval with shortest-arc `quat_slerp`. The returned
inertial-to-fixed matrix and its transpose are derived from the same
interpolated quaternion, preserving exact inverse consistency.

Constant providers also validate a proper SO(3) matrix and are valid at every
finite epoch. Every transform is fallible: non-finite vectors or times,
out-of-coverage sampled queries, and invalid sample matrices are typed errors.
Failed samples do not enter either the provider cache or the propagation-step
memo. Gravity, atmospheric relative flow, drag, aerodynamic torque, coverage,
and terminator callers propagate those errors instead of clamping an endpoint
or substituting an identity axis.

SPICE-backed sample grids retain every midpoint of a coarser grid, limit
adjacent spacing to 7,200 seconds, and reject either an endpoint-rate phase or
an actual SO(3) orientation step above pi/2. This catches interior winding that
endpoint angular rates alone cannot observe. Legacy orientation-only sampled
providers remain usable for transforms, but angular-velocity queries fail
closed rather than manufacturing zero spin. Provider-free scenarios do not
consume rotation-sampling work, regardless of propagation span.

### Source Files

- `native/core/src/dynamics/dynamics/perturbations/rotation.rs` — validated
  sampled/constant rotation provider and SO(3) evaluation
- `native/core/src/dynamics/dynamics/perturbations/atmospheric_flow.rs` —
  shared fallible atmosphere-body flow consumed by drag and aerodynamic torque
- `native/core/src/dynamics/dynamics/perturbations/gravity.rs` — fallible
  inertial/body-fixed zonal-gravity transforms
- `native/core/src/dynamics/dynamics/providers/resolution.rs` — bounded SPICE
  state-transform sampling, angular-velocity extraction, and anti-alias gates
- `native/core/src/dynamics/dynamics/providers/validation.rs` — deterministic
  rotation-capability requirements for resolved force models
- `native/core/src/dynamics/dynamics/cache.rs` — exact-time fallible cache that
  stores successful samples only

### Validation Rules

- Sample epochs are finite, nonempty, strictly increasing, and aligned exactly
  with the flattened matrix series.
- Every input matrix must be a finite proper SO(3) rotation; scaling,
  reflection, and degenerate matrices are rejected at construction.
- Sampled queries accept both endpoints and reject every non-finite or
  out-of-interval epoch. They never clamp or extrapolate.
- Interpolation occurs in quaternion rotation space with shortest-arc slerp;
  executable paths contain no component-wise matrix interpolation,
  Gram-Schmidt repair, or fixed-axis recovery.
- Resolved zonal gravity and atmospheric co-rotation require SPICE
  frame-transform capability and a finite resolution epoch; catalog metadata
  never changes the resolved force model.
- Orientation-only sampled providers reject angular-velocity requests, while
  constant providers explicitly supply their physically zero angular velocity.
- SPICE grids retain coarse-interval midpoints and enforce both angular-rate
  and actual SO(3) step limits before interpolation.
- Scenarios with no rotation requirement do not allocate or validate a
  rotation grid, even for spans longer than the rotation work ceiling.
- Force, torque, and analysis callers preserve the provider failure and do not
  emit partial acceleration or torque output.

## Space Weather Authority (D12)

`SpaceWeather` is the sole NRLMSIS2.1 weather value. Its representation is
private and is constructed either as one finite constant sample or as a
nonempty, bounded, strictly time-ordered series with exactly aligned `f107`,
`f107a`, and seven-value `ap` histories. `Nrlmsis21Config` stores that value
privately, so callers cannot assemble partially validated parallel arrays or
mutate one projection independently.

Time-series evaluation accepts both endpoints and interpolates only inside its
declared closed interval. Non-finite and out-of-coverage epochs are typed
errors through density evaluation; malformed storage never becomes generic
`(150, 150, [4; 7])` weather and endpoint clamping never extends coverage.

### Source Files

- `native/core/src/environment/atmosphere/nrlmsis21/api.rs` — invariant-bearing
  weather constructors, closed-interval sampling, and fallible model evaluation
- `native/core/src/environment/atmosphere/models.rs` — private NRLMSIS config
  that owns one constructed `SpaceWeather` value
- `native/core/src/environment/atmosphere/nrlmsis21_ffi.rs` — backend adapter
  consuming the validated config without reconstructing raw weather arrays

### Validation Rules

- Constant flux and geomagnetic values are finite.
- A series is nonempty, bounded, strictly increasing, fully finite, and has
  exactly one `f107`, one `f107a`, and seven `ap` values per epoch.
- The NRLMSIS model epoch is finite and lies in its supported day/seconds
  domains before parameter initialization.
- Time-series queries outside the closed source interval fail without an
  endpoint or generic-weather substitute.

## Bounded Spherical-Harmonic Gravity Authority (G01)

`SphericalHarmonicTruncation` is the single degree/order authority from
scenario construction through config and Python lowering, coefficient loading,
model construction, and force evaluation. EGM2008 source data may contain
degree 2190 and order 2159, while the current propagation kernel deliberately
admits degree and order only through 360. The latter bounds each rectangular
associated-Legendre workspace to 361 by 361 values; requests above it fail at
the shared domain boundary and are never reduced silently.

The coefficient service parses the complete source stream without a
degree-based early exit. Apart from blank lines and explicit `#`/`%` comments,
every row must contain parseable degree, order, C, and S fields. Degrees and
orders must lie in the EGM2008 source domain, rows must be unique and ordered,
and both coefficients must be finite. The private compact coefficient table is
constructed only after every `(n, m)` required by the requested truncation is
present exactly once, so absence cannot become a zero coefficient.

### Source Files

- `native/core/src/environment/gravity/coefficients.rs` — validated truncation,
  checked work dimensions, and private complete compact table
- `native/core/src/environment/gravity/coefficient_service.rs` — strict
  line-numbered full-stream parsing, immutable source snapshots, truncation
  projection, and successful-table cache admission
- `native/core/src/environment/source_snapshot.rs` — shared stable-read,
  content-identity, byte-limit, and successful-only source cache
- `native/core/src/dynamics/dynamics/perturbations/gravity_spherical_harmonic.rs`
  — bounded evaluator consuming only the validated table
- `native/core/src/mission/scenario.rs`, `native/config/src/translate.rs`, and
  `native/bindings/src/types/mission/scenario_spec.rs` — shared core/config/
  Python construction boundary

### Validation Rules

- Degree is at least 2 and at most the kernel execution ceiling of 360; order
  is at most degree. EGM2008 source capability remains a distinct 2190 limit.
- Row counts, workspace dimensions, and compact coefficient counts use checked
  arithmetic before allocation.
- Malformed, non-finite, duplicate, out-of-order, source-out-of-range, or
  incomplete coefficient data returns a path-aware error before model
  construction or cache insertion; errors tied to a source row also carry its
  exact line number.
- External gravity source reads are capped at 512 MiB before allocation and
  while reading; an oversized or growing file is rejected without cache
  admission.
- Omitted order means full order. An explicit order above degree is an error;
  no builder or adapter clamps it.

## Content-Identified Coefficient Source Authority (E01)

External EGM and IGRF files resolve to a `Coefficient Source Snapshot`: one
stable, byte-bounded read, canonical source path, SHA-256 digest, byte length,
and successfully parsed immutable table. File metadata is used only to reject a
torn read; it is never accepted as source identity. Every independent path load
therefore observes and hashes current bytes, so an in-place same-length rewrite
cannot return physics from an older cache entry. Parse, size, allocation, and
stable-read failures publish no cache entry.

Gravity keeps source acquisition separate from truncation projection. A caller
retaining one explicit source snapshot may request multiple degree/order tables
without reopening or reparsing the complete EGM stream or rebuilding
source-maximum duplicate tracking. Projection cache keys combine that immutable
content identity with the validated `SphericalHarmonicTruncation`, preserving
the existing bounded gravity cache diagnostics while preventing cross-content
hits. Concurrent consumers of one snapshot receive the same published
projection `Arc`.

### Validation Rules

- Gravity and IGRF source caches admit only successful finite complete parses,
  use FIFO bounds of four source identities, and never cache an error.
- Independent path loads always re-read and hash; no canonical-path, file-size,
  timestamp, inode, or other metadata-only hit can select physics.
- Gravity source reads are capped at 512 MiB and IGRF reads at 1 MiB. Metadata
  over the cap or growth past the cap during a read fails before parsing or
  cache publication.
- A retained gravity source snapshot is the only no-I/O reuse boundary across
  truncation projections, making one run's coefficient source explicit.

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
- Zonal gravity, drag, and EGM2008 perturbations require both ephemeris and
  rotation providers for their body; resolved orientation is always SPICE-backed
- SRP perturbations require a resolved sun provider and occulting-body provider
- `EnvironmentResolutionRequirements.with_rotation_body` also inserts into `vector_bodies`
- Element-backed registration accepts only validated elliptic or hyperbolic
  mean elements and a finite element epoch; the parabolic singularity and
  inconsistent semimajor-axis/eccentricity sign regimes fail before registry
  mutation.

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
- C3 comms consumers of the RF propagation single home:
  `native/core/src/comms/link/service.rs`, `native/core/src/comms/contacts.rs`,
  `native/core/src/comms/constraints/link_closure.rs` — see
  [comms.md](comms.md)
- C3 validation coverage: `validation/VALIDATION_MATRIX.md`, section
  "Atmospheric RF Propagation (C3) Native Cases";
  `native/core/tests/comms_rf_atmosphere_c3.rs`
- M12 IGRF validation coverage: `validation/VALIDATION_MATRIX.md`, section
  "High-Fidelity Field and External-Comparison Baselines (M12)"; public-API
  integration tests `native/core/tests/igrf_field_m12.rs` (IAGA reference
  fixtures, dipole degree-1 agreement, knot/SV epoch handling, file loader,
  bit-identical rebuilds)
