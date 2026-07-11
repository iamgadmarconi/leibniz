# Analysis Components - Current State

## Overview

Analysis owns access and coverage computations that consume propagated
trajectories, scenario-backed runtime metadata, sensors, ground stations, and
grid specifications. Scenario-backed access and coverage enter through service
facades that resolve the environment from `Context`; one lower-level coverage
kernel operates on explicit providers, constraints, and numeric geometry.

## Native Core

### Source Files

- `native/core/src/analysis/access/service.rs` - scenario-backed access service
- `native/core/src/analysis/access/request.rs` - endpoint resolution and the
  authoritative endpoint output-frame contract
- `native/core/src/analysis/access/grid.rs` - access-primitive coverage grid
  implementation
- `native/core/src/analysis/access/provider.rs` - `StateProvider` trait and
  endpoint providers
- `native/core/src/analysis/access/types.rs` - invariant-bearing access results
  and cross-module access-domain regressions
- `native/core/src/analysis/access/constraint.rs` - access constraints,
  including FOV and horizon constraints
- `native/core/src/analysis/access/computation.rs` - access window sampling and
  root refinement
- `native/core/src/analysis/coverage/service.rs` - scenario-backed coverage and
  ground-track service facade
- `native/core/src/analysis/coverage/grid.rs` - coverage grid value types and
  bounded grid-specification validation
- `native/core/src/analysis/coverage/scan.rs` - canonical pass-to-cell and
  summary reducers plus grid geometry and proof-backed spatial culling
- `native/core/src/analysis/coverage/sensor.rs` - sensor and FOV model types
- `native/core/src/analysis/coverage/station.rs` - `GroundStationSpec` plus
  thin ENU/elevation delegation wrappers (see "Topocentric Delegation (C0)"
  below)
- `native/core/src/analysis/coverage/footprint.rs` - footprint geometry
- `native/core/src/analysis/coverage/groundtrack.rs` - ground-track
  body-fixed Cartesian-to-geographic projection
- `native/core/src/analysis/coverage/terminator.rs` - context-resolved
  day/night terminator geometry

### Public Types

| Type | Location | Description |
|------|----------|-------------|
| `AccessService` | `native/core/src/analysis/access/service.rs` | Scenario-backed access facade |
| `AccessEndpointSpec` | `native/core/src/analysis/access/request.rs` | Endpoint identity and authoritative output-frame derivation |
| `CoverageService` | `native/core/src/analysis/coverage/service.rs` | Scenario-backed coverage facade |
| `StateProvider` | `native/core/src/analysis/access/provider.rs` | Abstract 6D state source with exact frame and validity-interval contracts |
| `BodySurfacePoint` | `native/core/src/analysis/access/provider.rs` | Validated body-fixed surface/altitude value whose provider state has an exact body-centered J2000 frame |
| `GroundStationSpec` | `native/core/src/analysis/coverage/station.rs` | Validated station identity, body-fixed location, radius, and elevation mask |
| `GeodeticPoint` | `native/core/src/analysis/coverage/types.rs` | Finite, range-checked, canonical surface coordinates |
| `RangeConstraint`, `AngularSeparationConstraint`, `LineOfSightConstraint`, `OcclusionConstraint`, `ElevationConstraint` | `native/core/src/analysis/access/constraint.rs` | Fallible physical constraints carrying validated scalars and explicit frame authority |
| `CoverageGridRequest` | `native/core/src/analysis/coverage/request.rs` | Scenario, trajectory, sensor, grid, and sampling request |
| `CoverageGridSpec` | `native/core/src/analysis/coverage/grid.rs` | Lat/lon grid bounds and resolution |
| `CoverageResult` | `native/core/src/analysis/coverage/grid.rs` | Row-major grid cells plus summary |
| `SensorSpec` | `native/core/src/analysis/coverage/sensor.rs` | Sensor FOV and pointing specification |

### Service Boundaries

`AccessService::compute()` resolves a scenario environment and converts
symbolic endpoints into `StateProvider` implementations. Private helpers use
the narrow `BodyQuery + ProviderQuery` environment facets rather than
depending on `ResolvedEnvironment`. Resolved ephemeris adapters retain both
their sampled validity interval and the scenario provider frame; they do not
claim infinite coverage or discard origin authority.

`CoverageService::coverage_grid()` resolves the reference body's metadata and
rotation provider, resolves the trajectory origin body when needed, normalizes
the input trajectory to `Frame::body_j2000(reference_body)`, and then delegates
to `analysis/access/grid.rs`.

`CoverageService::ground_track()` retains the explicit body-fixed sample path:
it normalizes inertial axes to ECLIPJ2000 when needed, resolves body providers
and rotation providers through `BodyQuery + ProviderQuery`, builds body-fixed
position rows, and delegates to `GroundTrackService::from_body_fixed()`. The
ground-track module contains no second environment resolver, frame-bundle
executor, or batch facade.

`TerminatorService::compute_from_context()` is the sole terminator execution
path. It resolves the reference-body rotation and Sun ephemeris from the same
runtime environment, constructs body-fixed body-to-Sun directions, and then
invokes one fallible geometry implementation. A Sun reference body and every
non-finite, zero, or near-zero body-to-Sun direction fail with a typed error
before any subsolar point or curve is returned. Pre-resolved `FrameBundle`
terminator routes do not exist.

## Coverage Grid Authority

### Access-Primitive Kernel

`analysis/access/grid.rs` is the sole coverage grid kernel. It
accepts `(Box<dyn StateProvider>, SensorSpec)` assets, grid/body parameters,
global access constraints, a time span, a sampling step, and `Context`.

The path precomputes:

- sample times;
- body-fixed-to-J2000 rotations;
- per-asset observer states at sample times;
- per-asset FOV constraints and bounding half-angles;
- per-asset sub-satellite caches for spatial culling;
- structure-of-arrays cell trigonometry via `coverage/scan.rs`.

Per-cell scans run in parallel. Cells outside the satellite footprint cap are
culled before the full constraint chain. Access windows are still refined with
root finding so the performance path preserves access-window edge semantics.

The grid kernel declares `Frame::body_j2000(reference_body)` as its canonical
coordinate system. Before materializing samples or evaluating a provider it
requires the complete requested span to fit every provider validity interval,
then aligns every asset through `FrameTransformService`. Unknown/local axes or
opaque cross-origin transforms are rejected rather than guessed.

Both retained native public entrypoints converge here. The scenario surface
enters through `CoverageService::coverage_grid()` after environment resolution;
the provider surface enters directly with already-explicit state providers and
constraints. Visibility constraints, coarse timing, switching-window
refinement, multi-asset interval union, and pass construction therefore have
one implementation.

The former raw body-fixed single/multi grid scan was deleted. Raw body-fixed
arrays remain valid for geometric footprint and swath rendering, but the batch
surface rejects a `grid` request and directs callers to a context-bearing
coverage entrypoint. This keeps a Footprint Series distinct from a Coverage
Evaluation and prevents a context-free batch from becoming a second physics
engine.

### Grid Reducers And Cull Helpers

`analysis/coverage/scan.rs` is `pub(crate)` and consumed by the authoritative
kernel. It owns row-major cell centers, the only pass-to-cell reducer, the only
area-weighted summary reducer, the `CellTrigCache`, and the conservative-cap
cosine test. The obsolete raw-scan state machine, substep policy, index-window
cull, and duplicate metric reducer are absent.

## Topocentric Delegation (C0)

Since comms C0, `analysis/coverage/station.rs` no longer owns any ENU
rotation math: the single home is
`native/core/src/environment/frames/topocentric.rs` (documented in
[environment.md](environment.md), section "Topocentric Frames Module (C0)").

- `StationGeometry` (`pub(crate)`) wraps a public `TopocentricFrame`; the
  `ecef_to_enu` / `elevation_from_enu` / `compute_elevation` helpers are thin
  `pub(crate)` delegation wrappers shared with
  `access/constraint.rs::ElevationConstraint`
  (`native/core/src/analysis/coverage/station.rs:103`-`:151`).
- `compute_elevation_series` (public) routes through the same frame; the
  frozen no-duplicate-ENU rule is enforced by delegation-equivalence tests
  (`station.rs::delegation_equivalence` and
  `native/core/tests/comms_foundations_c0.rs::topocentric_matches_coverage_delegation`,
  agreement within 1e-14).
- `geodetic_to_ecef_spherical` / `surface_normal_spherical` RELOCATED to the
  topocentric module; `station.rs` re-exports them so existing import paths
  keep compiling (`native/core/src/analysis/coverage/station.rs:14`).
- Azimuth and az/el/range RATES are now available in the production path via
  `TopocentricFrame::azelrange` / `azelrange_with_rates` (the pre-C0 gap:
  elevation-only, no azimuth, no rates).

## Validated Surface Geometry And Constraints (A09)

`GroundStationSpec` and `BodySurfacePoint` delegate their shared geometry to
one private native body-fixed location value. Construction validates finite
latitude and longitude, canonicalizes positive 180 degrees to negative 180,
requires nonnegative altitude and positive radius, rejects radius-plus-altitude
overflow, and retains the exact `BodyRegistryKey`. The fixed location is
resolved into body-centered J2000 when used as a `StateProvider`, and that
exact provider frame is reported. `GroundStationSpec` additionally owns a
nonblank control-character-free id and an elevation mask in the open interval
`(-90, 90)` degrees. Its fields are private and its full constructor is the
only creation path; there are no partially valid builders.

`GeodeticPoint` follows the same construction policy for projected footprint
coordinates. Footprint projection is fallible through Cartesian-to-geodetic
conversion, so nonfinite or degenerate geometry cannot enter a footprint by
direct field construction.

Access constraints validate their physics at construction. Range is finite and
strictly positive; angular separation is in `(0, PI)`; sensor FOV and pointing
share `SensorSpec` validation; occulting radii are positive; skimming altitude
is nonnegative; and their sum must remain finite. Line-of-sight, occlusion, and
elevation carry an explicit source `Frame`. Elevation uses the full frame
transform service, including origin translation, before topocentric geometry.

Config lowering and PyO3 factories call these constructors directly and map
their typed errors. Defaults such as Earth radius, zero altitude, or the
station elevation mask exist only in serialized/Python signatures. The native
domain does not supply them. The high-level Python `GroundStation` is frozen
and invokes the native constructor in `__post_init__`; it mirrors canonical
values but does not duplicate the geometry validation rules.

## Frame And Environment Rules

- Scenario-backed analysis services resolve environments through `Context`.
- Private analysis helpers use the narrowest environment facets:
  `BodyQuery + ProviderQuery`.
- Lower-level grid kernels do not take `ResolvedEnvironment` and do not take
  environment facet traits.
- Access-grid assets must be reference-body-centered J2000 before entering the
  numeric hot path; the grid kernel enforces this through the shared aligned
  provider adapter.
- Pairwise access uses the observer provider's exact frame as its canonical
  coordinate system and aligns both endpoints through the same adapter.
- Every `StateProvider` reports exact origin and axes. Opaque origins are valid
  only when both endpoints declare the same frame; a cross-origin transform
  never maps an opaque origin to SSB.
- `OcclusionConstraint` construction requires an explicit source frame.
  Bindings and comms derive it from the canonical observer/transmit provider;
  no Earth-centered fallback exists.

## Validation Rules

- Coverage grids require finite positive resolution, body radius, and sample
  step.
- Coverage time spans must have end greater than start.
- Access-grid coverage requires at least one asset.
- Scenario-backed coverage grid requires a reference body and scenario epoch.
- Coverage grid origin normalization requires resolved body providers when the
  trajectory origin differs from the reference body.
- Pairwise access and access-grid coverage require the requested time span to
  be contained in every provider validity interval before the first state
  evaluation; trajectory endpoint clamping is not a validity policy.
- Access, coverage-origin normalization, and terminator geometry propagate
  prepared ephemeris coverage and velocity-support errors; none can obtain a
  state by endpoint clamping or by inventing velocity.
- Ground stations, body surface points, and geodetic points reject nonfinite or
  out-of-domain coordinates before geometry or registry use.
- Ground station identity, altitude, radius, radius-plus-altitude, and elevation
  mask are constructor invariants; their fields cannot be constructed directly.
- Range, angular separation, raw FOV, line-of-sight, occlusion, and elevation
  constraints are fallible domain values. Adapters must propagate their native
  errors and may not reproduce their scalar validation.

## Cross-References

- [target/analysis.md](../target/analysis.md) - target ownership and contracts
- [current/environment.md](environment.md) - resolved environment surface
- [current/trajectory.md](trajectory.md) - trajectory frame and state contract
- `native/core/src/math/numerics/math.rs` - domain-free vector/matrix helpers
