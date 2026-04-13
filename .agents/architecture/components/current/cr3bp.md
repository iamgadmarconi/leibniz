# CR3BP — Current State

## Overview

The CR3BP domain provides typed request/result boundaries for computing libration points, periodic orbit families, invariant manifolds, center-manifold expansions, and heteroclinic connections. A thin Python facade delegates to PyO3 bindings that call into the native Rust core.

## Native Core

### Source Files

- `native/core/src/dynamics/cr3bp/mod.rs` — public re-exports and integration tests
- `native/core/src/dynamics/cr3bp/systems.rs` — named/dynamic system definitions and registry
- `native/core/src/dynamics/cr3bp/service.rs` — service struct and request/result types
- `native/core/src/dynamics/cr3bp/equilibria.rs` — libration point computation
- `native/core/src/dynamics/cr3bp/families.rs` — orbit seed generation and correction
- `native/core/src/dynamics/cr3bp/manifolds.rs` — manifold propagation via variational eqs
- `native/core/src/dynamics/cr3bp/normal_form.rs` — center-manifold preparation

### Public Types

| Type | Location | Description |
|------|----------|-------------|
| `Cr3bpSystemId` | `native/core/src/dynamics/cr3bp/systems.rs:8` | Enum of 14 named CR3BP systems |
| `Cr3bpSystemDescriptor` | `native/core/src/dynamics/cr3bp/systems.rs:66` | Static system data (mu, bodies, scales) |
| `Cr3bpSystemRegistry` | `native/core/src/dynamics/cr3bp/systems.rs:280` | Lookup table for named systems |
| `Cr3bpDynamicSystem` | `native/core/src/dynamics/cr3bp/systems.rs:113` | Owned system for named and dynamic pairs |
| `Cr3bpLibrationPointId` | `native/core/src/dynamics/cr3bp/equilibria.rs:13` | Enum L1..L5 |
| `Cr3bpEquilibriumPoint` | `native/core/src/dynamics/cr3bp/equilibria.rs:57` | Position, Jacobi, energy, linear modes |
| `Cr3bpPeriodicOrbitFamily` | `native/core/src/dynamics/cr3bp/families.rs:17` | Halo / Lyapunov / Vertical |
| `Cr3bpZenith` | `native/core/src/dynamics/cr3bp/families.rs:44` | Northern / Southern |
| `OrbitFamilySeedRequest` | `native/core/src/dynamics/cr3bp/families.rs:67` | Seed parameters for orbit families |
| `Cr3bpManifoldDirection` | `native/core/src/dynamics/cr3bp/manifolds.rs:28` | Positive / Negative |
| `Cr3bpManifoldRequest` | `native/core/src/dynamics/cr3bp/manifolds.rs:50` | Full manifold generation parameters |
| `Cr3bpManifoldResult` | `native/core/src/dynamics/cr3bp/manifolds.rs:71` | Corrected orbit + manifold trajectories |
| `PreparedCr3bpCenterManifold` | `native/core/src/dynamics/cr3bp/normal_form.rs:18` | Runtime, energy poly, generating funcs |
| `Cr3bpOrbitFamilyTarget` | `native/core/src/dynamics/cr3bp/service.rs:36` | Auto / X / Y / Z / Jacobi |
| `Cr3bpInitialConditionFamily` | `native/core/src/dynamics/cr3bp/service.rs:45` | Lissajous or Periodic(family) |
| `Cr3bpLibrationPointsRequest` | `native/core/src/dynamics/cr3bp/service.rs:60` | System for libration point computation |
| `Cr3bpLibrationPointsResult` | `native/core/src/dynamics/cr3bp/service.rs:65` | Vec of equilibrium points |
| `Cr3bpInitialConditionRequest` | `native/core/src/dynamics/cr3bp/service.rs:70` | IC generation parameters |
| `Cr3bpInitialConditionResult` | `native/core/src/dynamics/cr3bp/service.rs:84` | SpacecraftState + period + Jacobi |
| `Cr3bpOrbitFamilyRequest` | `native/core/src/dynamics/cr3bp/service.rs:91` | System, seed, target, step, max members |
| `Cr3bpOrbitFamilyMember` | `native/core/src/dynamics/cr3bp/service.rs:102` | Trajectory + period + Jacobi per member |
| `Cr3bpOrbitFamilyResult` | `native/core/src/dynamics/cr3bp/service.rs:110` | ContinuationResult + Vec of members |
| `Cr3bpCenterManifoldRequest` | `native/core/src/dynamics/cr3bp/service.rs:116` | System, LP, degree, energy, section |
| `Cr3bpCenterManifoldResult` | `native/core/src/dynamics/cr3bp/service.rs:125` | Prepared manifold + seed state |
| `Cr3bpCenterManifoldMapRequest` | `native/core/src/dynamics/cr3bp/service.rs:131` | Map params with seeding strategy |
| `Cr3bpCenterManifoldMapResult` | `native/core/src/dynamics/cr3bp/service.rs:143` | Prepared manifold + map result |
| `Cr3bpCenterManifoldLiftRequest` | `native/core/src/dynamics/cr3bp/service.rs:149` | Plane point to lift to full state |
| `Cr3bpCenterManifoldLiftResult` | `native/core/src/dynamics/cr3bp/service.rs:159` | Lifted SpacecraftState |
| `Cr3bpStateGeometryRequest` | `native/core/src/dynamics/cr3bp/service.rs:164` | System + 6D state |
| `Cr3bpStateGeometryResult` | `native/core/src/dynamics/cr3bp/service.rs:170` | x,y,z,r1,r2,mu + surface flags |
| `Cr3bpHeteroclinicConnectionsRequest` | `native/core/src/dynamics/cr3bp/service.rs:184` | Two manifold requests + section config |
| `Cr3bpService` | `native/core/src/dynamics/cr3bp/service.rs:197` | Unit struct; all methods are associated |

### Public API

| Function / Method | Location | Description |
|--------------------|----------|-------------|
| `Cr3bpService::generate_libration_points` | `native/core/src/dynamics/cr3bp/service.rs:200` | All 5 libration points for a system |
| `Cr3bpService::generate_initial_condition` | `native/core/src/dynamics/cr3bp/service.rs:208` | Lissajous or corrected periodic IC |
| `Cr3bpService::generate_orbit_family` | `native/core/src/dynamics/cr3bp/service.rs:258` | Continuation + propagated members |
| `Cr3bpService::run_manifold` | `native/core/src/dynamics/cr3bp/service.rs:325` | Stable/unstable manifold branches |
| `Cr3bpService::generate_center_manifold` | `native/core/src/dynamics/cr3bp/service.rs:329` | Center-manifold expansion + seed |
| `Cr3bpService::generate_center_manifold_map` | `native/core/src/dynamics/cr3bp/service.rs:362` | Poincare map of center manifold |
| `Cr3bpService::lift_center_manifold_point` | `native/core/src/dynamics/cr3bp/service.rs:390` | Lift 2D map point to 6D state |
| `Cr3bpService::state_geometry` | `native/core/src/dynamics/cr3bp/service.rs:424` | Distances + surface crossing flags |
| `Cr3bpService::generate_heteroclinic_connections` | `native/core/src/dynamics/cr3bp/service.rs:461` | Manifold connection search via transfers |
| `list_named_systems` | `native/core/src/dynamics/cr3bp/systems.rs:439` | All 14 named system descriptors |
| `named_system` | `native/core/src/dynamics/cr3bp/systems.rs:443` | Lookup one named system by string |
| `Cr3bpDynamicSystem::named` | `native/core/src/dynamics/cr3bp/systems.rs:124` | Build from system name string |
| `Cr3bpDynamicSystem::new` | `native/core/src/dynamics/cr3bp/systems.rs:128` | Build from explicit body parameters |
| `Cr3bpDynamicSystem::from_static` | `native/core/src/dynamics/cr3bp/systems.rs:175` | Build from static descriptor |
| `Cr3bpDynamicSystem::from_bodies` | `native/core/src/dynamics/cr3bp/systems.rs:187` | Build from CelestialBody references |
| `Cr3bpDynamicSystem::from_registry` | `native/core/src/dynamics/cr3bp/systems.rs:202` | Build from body names + Context |

### Internal Types

| Type | Location | Description |
|------|----------|-------------|
| `CorrectedInitialCondition` | `native/core/src/dynamics/cr3bp/families.rs:79` | Corrected state, period, Jacobi |
| `CollinearThirdOrderCoefficients` | `native/core/src/dynamics/cr3bp/families.rs:488` | Richardson 3rd-order coefficients |
| `TimeReversedCr3bp` | `native/core/src/dynamics/cr3bp/manifolds.rs:381` | Negated RHS for stable manifolds |

## Bindings (PyO3)

### Source Files

- `native/bindings/src/modules/dynamics/cr3bp.rs` — exported functions and module registration
- `native/bindings/src/types/dynamics/cr3bp.rs` — input binding types
- `native/bindings/src/types/dynamics/cr3bp_results.rs` — result binding types

### Types

| Binding Type | Location | Maps To |
|--------------|----------|---------|
| `PyCr3bpSystem` | `native/bindings/src/types/dynamics/cr3bp.rs:9` | `Cr3bpDynamicSystem` |
| `PyCr3bpSystemInput` | `native/bindings/src/types/dynamics/cr3bp.rs:105` | Named string or typed system |
| `OrbitFamily` | `native/bindings/src/types/dynamics/cr3bp.rs:122` | `Cr3bpPeriodicOrbitFamily` |
| `Zenith` | `native/bindings/src/types/dynamics/cr3bp.rs:139` | `Cr3bpZenith` |
| `OrbitSeed` | `native/bindings/src/types/dynamics/cr3bp.rs:155` | `OrbitFamilySeedRequest` |
| `ManifoldConfig` | `native/bindings/src/types/dynamics/cr3bp.rs:249` | `Cr3bpManifoldRequest` fields |
| `HeteroclinicSectionConfig` | `native/bindings/src/types/dynamics/cr3bp.rs:322` | Section + tolerance params |
| `Cr3bpSystemInfo` | `native/bindings/src/types/dynamics/cr3bp_results.rs:15` | System metadata result |
| `Cr3bpStateGeometry` | `native/bindings/src/types/dynamics/cr3bp_results.rs:97` | `Cr3bpStateGeometryResult` |
| `Cr3bpLibrationPoint` | `native/bindings/src/types/dynamics/cr3bp_results.rs:194` | `Cr3bpEquilibriumPoint` |
| `Cr3bpLibrationPointSet` | `native/bindings/src/types/dynamics/cr3bp_results.rs:246` | Vec of libration points |
| `Cr3bpInitialConditionResult` | `native/bindings/src/types/dynamics/cr3bp_results.rs:307` | IC state + period + Jacobi |
| `Cr3bpOrbitFamilyResult` | `native/bindings/src/types/dynamics/cr3bp_results.rs:379` | Continuation stats + trajectories |
| `Cr3bpManifoldResult` | `native/bindings/src/types/dynamics/cr3bp_results.rs:462` | Manifold branch trajectories |
| `Cr3bpCoefficientTerm` | `native/bindings/src/types/dynamics/cr3bp_results.rs:540` | Normal-form coefficient entry |
| `Cr3bpCenterManifoldResult` | `native/bindings/src/types/dynamics/cr3bp_results.rs:577` | Seed state + coefficients |
| `Cr3bpCenterManifoldMapResult` | `native/bindings/src/types/dynamics/cr3bp_results.rs:654` | Map points + coefficients |
| `Cr3bpLiftPointResult` | `native/bindings/src/types/dynamics/cr3bp_results.rs:745` | Lifted seed state |

### Exports

| Function | Location | Description |
|----------|----------|-------------|
| `cr3bp_mu_for_system` | `native/bindings/src/modules/dynamics/cr3bp.rs:34` | Returns mu for a system |
| `cr3bp_system_info` | `native/bindings/src/modules/dynamics/cr3bp.rs:39` | Full system metadata |
| `cr3bp_state_geometry` | `native/bindings/src/modules/dynamics/cr3bp.rs:57` | State geometry with surface flags |
| `generate_cr3bp_libration_points` | `native/bindings/src/modules/dynamics/cr3bp.rs:96` | All 5 libration points |
| `generate_cr3bp_initial_condition` | `native/bindings/src/modules/dynamics/cr3bp.rs:133` | IC for periodic or lissajous orbit |
| `generate_cr3bp_orbit_family` | `native/bindings/src/modules/dynamics/cr3bp.rs:179` | Orbit family via continuation |
| `generate_cr3bp_manifold` | `native/bindings/src/modules/dynamics/cr3bp.rs:225` | Stable/unstable manifold |
| `generate_cr3bp_center_manifold` | `native/bindings/src/modules/dynamics/cr3bp.rs:279` | Center-manifold expansion |
| `generate_cr3bp_center_manifold_map` | `native/bindings/src/modules/dynamics/cr3bp.rs:317` | Poincare section map |
| `lift_cr3bp_center_manifold_map_point` | `native/bindings/src/modules/dynamics/cr3bp.rs:390` | Lift 2D point to full state |
| `generate_cr3bp_heteroclinic_connections` | `native/bindings/src/modules/dynamics/cr3bp.rs:431` | Heteroclinic connection search |
| `register` | `native/bindings/src/modules/dynamics/cr3bp.rs:657` | Registers all functions on module |

## Python API

### Source Files

- `python/src/leibniz/api/dynamics/cr3bp.py` — facade class and helper dataclasses

### Classes & Methods

| Class.method | Location | Description |
|--------------|----------|-------------|
| `CR3BP.__init__` | `python/src/leibniz/api/dynamics/cr3bp.py:149` | Accepts system name or Cr3bpSystem |
| `CR3BP.system` | `python/src/leibniz/api/dynamics/cr3bp.py:155` | System key property |
| `CR3BP.mu` | `python/src/leibniz/api/dynamics/cr3bp.py:159` | Mass ratio property |
| `CR3BP.system_info` | `python/src/leibniz/api/dynamics/cr3bp.py:167` | Full system metadata property |
| `CR3BP.libration_points` | `python/src/leibniz/api/dynamics/cr3bp.py:172` | All 5 libration points |
| `CR3BP.initial_condition` | `python/src/leibniz/api/dynamics/cr3bp.py:179` | Periodic or lissajous IC |
| `CR3BP.orbit_family` | `python/src/leibniz/api/dynamics/cr3bp.py:205` | Family via continuation |
| `CR3BP.manifold` | `python/src/leibniz/api/dynamics/cr3bp.py:239` | Stable/unstable manifold |
| `CR3BP.center_manifold` | `python/src/leibniz/api/dynamics/cr3bp.py:268` | Center-manifold expansion |
| `CR3BP.center_manifold_map` | `python/src/leibniz/api/dynamics/cr3bp.py:286` | Poincare section map |
| `CR3BP.lift_point` | `python/src/leibniz/api/dynamics/cr3bp.py:331` | Lift map point to full state |
| `CR3BP.heteroclinic_connections` | `python/src/leibniz/api/dynamics/cr3bp.py:351` | Connection search between manifolds |
| `CR3BP.state_geometry` | `python/src/leibniz/api/dynamics/cr3bp.py:400` | Position distances + surface flags |
| `CR3BPManifoldConfig` | `python/src/leibniz/api/dynamics/cr3bp.py:56` | Manifold integration parameters |
| `CR3BPConnectionSeed` | `python/src/leibniz/api/dynamics/cr3bp.py:71` | Seed orbit for connection searches |
| `CR3BPSectionConfig` | `python/src/leibniz/api/dynamics/cr3bp.py:82` | Poincare section parameters |
| `CR3BPSearchConfig` | `python/src/leibniz/api/dynamics/cr3bp.py:91` | Connection search tolerances |

## Validation Rules

- `mu` must be finite and in the open interval (0, 0.5) -- enforced in `equilibria.rs:211`
- `Cr3bpDynamicSystem::new` rejects equal bodies, non-positive or non-finite mu/distance values -- `systems.rs:128`
- `Cr3bpManifoldRequest` validates step in (0,1], positive integration_fraction, eigenvector_index >= 1, positive displacement/dt -- `manifolds.rs:147`
- `propagation_steps` must be > 0 for orbit families and manifolds
- `target_jacobi` is not supported for lissajous seeds -- `service.rs:213`
- Libration point index must be 1..5 -- `equilibria.rs:42`

## Cross-References

- [propagation.md](propagation.md) — orbit-family members propagated via `PropagationService`
- Continuation: `Cr3bpService::generate_orbit_family` composes with `dynamics::continuation`
- Correctors: `families::corrected_initial_condition` delegates to `dynamics::correctors::CorrectionService`
- Transfers: `generate_heteroclinic_connections` routes through `dynamics::transfers::TransferService`
- Center manifold: `generate_center_manifold_map` composes with `dynamics::center_manifold::CenterManifoldService`
