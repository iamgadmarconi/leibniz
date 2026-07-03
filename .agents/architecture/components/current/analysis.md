# Analysis Components - Current State

## Overview

Analysis owns access and coverage computations that consume propagated
trajectories, scenario-backed runtime metadata, sensors, ground stations, and
grid specifications. Scenario-backed access and coverage enter through service
facades that resolve the environment from `Context`; lower-level grid kernels
operate on explicit providers, trajectories, and numeric geometry.

## Native Core

### Source Files

- `native/core/src/analysis/access/service.rs` - scenario-backed access service
- `native/core/src/analysis/access/grid.rs` - access-primitive coverage grid
  implementation
- `native/core/src/analysis/access/provider.rs` - `StateProvider` trait and
  endpoint providers
- `native/core/src/analysis/access/constraint.rs` - access constraints,
  including FOV and horizon constraints
- `native/core/src/analysis/access/computation.rs` - access window sampling and
  root refinement
- `native/core/src/analysis/coverage/service.rs` - scenario-backed coverage and
  ground-track service facade
- `native/core/src/analysis/coverage/grid.rs` - explicit body-fixed
  trajectory coverage grid implementation
- `native/core/src/analysis/coverage/scan.rs` - shared grid geometry,
  spatial-cull, and summary helpers
- `native/core/src/analysis/coverage/sensor.rs` - sensor and FOV model types
- `native/core/src/analysis/coverage/station.rs` - `GroundStationSpec` plus
  thin ENU/elevation delegation wrappers (see "Topocentric Delegation (C0)"
  below)
- `native/core/src/analysis/coverage/footprint.rs` - footprint geometry
- `native/core/src/analysis/coverage/groundtrack.rs` - ground-track
  computation

### Public Types

| Type | Location | Description |
|------|----------|-------------|
| `AccessService` | `native/core/src/analysis/access/service.rs` | Scenario-backed access facade |
| `CoverageService` | `native/core/src/analysis/coverage/service.rs` | Scenario-backed coverage facade |
| `StateProvider` | `native/core/src/analysis/access/provider.rs` | Abstract 6D state source for access computations |
| `CoverageGridRequest` | `native/core/src/analysis/coverage/request.rs` | Scenario, trajectory, sensor, grid, and sampling request |
| `CoverageGridSpec` | `native/core/src/analysis/coverage/grid.rs` | Lat/lon grid bounds and resolution |
| `CoverageResult` | `native/core/src/analysis/coverage/grid.rs` | Row-major grid cells plus summary |
| `SensorSpec` | `native/core/src/analysis/coverage/sensor.rs` | Sensor FOV and pointing specification |

### Service Boundaries

`AccessService::compute()` resolves a scenario environment and converts
symbolic endpoints into `StateProvider` implementations. Private helpers use
the narrow `BodyQuery + ProviderQuery` environment facets rather than
depending on `ResolvedEnvironment`.

`CoverageService::coverage_grid()` resolves the reference body's metadata and
rotation provider, resolves the trajectory origin body when needed, normalizes
the input trajectory to `Frame::body_j2000(reference_body)`, and then delegates
to `analysis/access/grid.rs`.

`CoverageService::ground_track()` retains the explicit body-fixed sample path:
it normalizes inertial axes to ECLIPJ2000 when needed, resolves body providers
and rotation providers through `BodyQuery + ProviderQuery`, builds body-fixed
position rows, and delegates to `GroundTrackService`.

## Coverage Grid Computation Paths

### Access-Primitive Path

`analysis/access/grid.rs` is the scenario-backed coverage grid hot path. It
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

The path assumes all asset states and generated surface targets share the same
reference-body-centered J2000 origin. `CoverageService::coverage_grid()` is the
owner of that normalization.

This keeps provider resolution and frame-origin repair at the service boundary
while preserving the grid kernel as a numeric/access-constraint engine.

### Explicit Body-Fixed Path

`analysis/coverage/grid.rs` computes grid coverage from explicit body-fixed
positions, velocities, and times. It supports single-satellite and
multi-satellite scans, uses `coverage/scan.rs` for shared cell and summary
helpers, and includes sub-stepping for sparse trajectory inputs.

This path is numeric and does not resolve scenario environments.

### Shared Grid Helpers

`analysis/coverage/scan.rs` is `pub(crate)` and shared by both grid paths. It
owns row-major cell centers, empty result construction, area-weighted summary
aggregation, spherical-cap spatial windows, the `CellTrigCache`, and the
cosine-distance cap test.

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

## Frame And Environment Rules

- Scenario-backed analysis services resolve environments through `Context`.
- Private analysis helpers use the narrowest environment facets:
  `BodyQuery + ProviderQuery`.
- Lower-level grid kernels do not take `ResolvedEnvironment` and do not take
  environment facet traits.
- Access-grid assets must be reference-body-centered J2000 before entering the
  grid kernel.
- Opaque and barycentric trajectory origins are rejected by coverage grid until
  they have an explicit provider-resolution contract.

## Validation Rules

- Coverage grids require finite positive resolution, body radius, and sample
  step.
- Coverage time spans must have end greater than start.
- Access-grid coverage requires at least one asset.
- Scenario-backed coverage grid requires a reference body and scenario epoch.
- Coverage grid origin normalization requires resolved body providers when the
  trajectory origin differs from the reference body.

## Cross-References

- [target/analysis.md](../target/analysis.md) - target ownership and contracts
- [current/environment.md](environment.md) - resolved environment surface
- [current/trajectory.md](trajectory.md) - trajectory frame and state contract
- `native/core/src/math/numerics/math.rs` - domain-free vector/matrix helpers
