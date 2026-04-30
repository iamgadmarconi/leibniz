# Transfers — Current State

## Overview

Transfer analysis is split into two lanes: direct numeric utilities (Lambert, flyby, Tisserand, Kepler) and service-backed workflows (`TransferService`) for named-body, context-backed, and MGA problems. Python and PyO3 are thin adapters over the native service boundary.

## Native Core

### Source Files

- `native/core/src/dynamics/transfers/mod.rs` — module root, re-exports
- `native/core/src/dynamics/transfers/types.rs` — spec, result, outcome types
- `native/core/src/dynamics/transfers/service.rs` — `TransferService`, `PreparedTransfer`
- `native/core/src/dynamics/transfers/request.rs` — `TransferRequest`, prepared request types
- `native/core/src/dynamics/transfers/registry.rs` — strategy IDs and descriptors
- `native/core/src/dynamics/transfers/scan.rs` — body-to-body porkchop scan helper
- `native/core/src/dynamics/transfers/lambert/` — Lambert solvers, porkchop, request/types
- `native/core/src/dynamics/transfers/flyby/` — flyby geometry, departure, arrival
- `native/core/src/dynamics/transfers/tisserand/` — Tisserand contour grids
- `native/core/src/dynamics/transfers/manifold/` — CR3BP manifold connections
- `native/core/src/dynamics/transfers/mga/` — MGA enumeration, optimization, propagation
- `native/core/src/dynamics/transfers/kepler/mod.rs` — Keplerian element conversions

### Public Types
| Type | Location | Description |
|------|----------|-------------|
| `TransferSpec` | `native/core/src/dynamics/transfers/types.rs:14` | Top-level transfer specification |
| `TransferStrategySpec` | `native/core/src/dynamics/transfers/types.rs:167` | Enum of all strategy variants |
| `TransferKind` | `native/core/src/dynamics/transfers/types.rs:254` | Ballistic or Impulsive |
| `TransferArcSummary` | `native/core/src/dynamics/transfers/types.rs:260` | State + trajectory/sample indices |
| `TransferCandidate` | `native/core/src/dynamics/transfers/types.rs:267` | Delta-v candidate with source/target arcs |
| `TransferDiagnostics` | `native/core/src/dynamics/transfers/types.rs:276` | Metadata counters for a transfer run |
| `TransferOutcome` | `native/core/src/dynamics/transfers/types.rs:434` | Enum wrapping all result payloads |
| `TransferResult` | `native/core/src/dynamics/transfers/types.rs:447` | Unified result with candidates and outcome |
| `LambertBodyLookupTransferResult` | `native/core/src/dynamics/transfers/types.rs:281` | Named-body Lambert solution + states |
| `LambertTrajectoryLookupTransferResult` | `native/core/src/dynamics/transfers/types.rs:290` | Trajectory-backed Lambert solution |
| `LambertPorkchopBodyLookupTransferResult` | `native/core/src/dynamics/transfers/types.rs:298` | Named-body porkchop solution |
| `LambertPropagationBodyLookupTransferResult` | `native/core/src/dynamics/transfers/types.rs` | Named-body Lambert solve + rendered arc + body ephemeris |
| `FlybyBodyLookupTransferResult` | `native/core/src/dynamics/transfers/types.rs:305` | Flyby result + body radius |
| `MgaSequenceEnumerationTransferResult` | `native/core/src/dynamics/transfers/types.rs:311` | Enumerated flyby sequences |
| `MgaNamedSequenceTransferResult` | `native/core/src/dynamics/transfers/types.rs:402` | Optimized MGA solutions |
| `MgaSolutionPropagationTransferResult` | `native/core/src/dynamics/transfers/types.rs:423` | Propagated MGA trajectory + ephemeris |
| `MgaTransferSolution` | `native/core/src/dynamics/transfers/types.rs:375` | Complete MGA solution record |
| `MgaTransferDecision` | `native/core/src/dynamics/transfers/types.rs:322` | Decision vector for an MGA solution |
| `MgaTransferLeg` | `native/core/src/dynamics/transfers/types.rs:334` | Single leg of an MGA trajectory |
| `MgaTransferFlyby` | `native/core/src/dynamics/transfers/types.rs:357` | Flyby encounter details |
| `NamedTrajectory` | `native/core/src/dynamics/transfers/types.rs:417` | Body-identified trajectory |
| `TransferStrategyId` | `native/core/src/dynamics/transfers/registry.rs:1` | Enum identifying each strategy |
| `TransferStrategyDescriptor` | `native/core/src/dynamics/transfers/registry.rs:31` | Display name + description for a strategy |
| `TransferRequest` | `native/core/src/dynamics/transfers/request.rs:21` | Validated, prepared transfer request |
| `TransferService` | `native/core/src/dynamics/transfers/service.rs:40` | Service boundary for transfer execution |
| `PreparedTransfer` | `native/core/src/dynamics/transfers/service.rs:99` | Ready-to-run prepared transfer |
| `LambertSpec` | `native/core/src/dynamics/transfers/lambert/types.rs:65` | Input spec for a Lambert solve |
| `LambertSolution` | `native/core/src/dynamics/transfers/lambert/types.rs:77` | Velocity solution from Lambert solver |
| `LambertSolverKind` | `native/core/src/dynamics/transfers/lambert/types.rs:50` | Izzo or LancasterBlanchard |
| `LambertRequest` | `native/core/src/dynamics/transfers/lambert/request.rs:9` | Validated Lambert solver request |
| `LambertService` | `native/core/src/dynamics/transfers/lambert/service.rs:8` | Lambert solver with automatic fallback |
| `LambertPorkchopRequest` | `native/core/src/dynamics/transfers/lambert/porkchop.rs:24` | Grid-scan porkchop request |
| `LambertPorkchopSolution` | `native/core/src/dynamics/transfers/lambert/porkchop.rs:82` | C3/v-inf grid results |
| `BestCell` | `native/core/src/dynamics/transfers/lambert/porkchop.rs:262` | Index of best porkchop grid cell |
| `TransferPath` | `native/core/src/dynamics/transfers/lambert/types.rs:4` | ShortWay or LongWay |
| `MultiRevBranch` | `native/core/src/dynamics/transfers/lambert/types.rs:27` | Right or Left multi-rev branch |
| `FlybyResult` | `native/core/src/dynamics/transfers/flyby/types.rs:5` | Unpowered flyby outcome |
| `PoweredFlybyResult` | `native/core/src/dynamics/transfers/flyby/types.rs:22` | Powered flyby with periapsis dv |
| `PoweredSwingbyInverseResult` | `native/core/src/dynamics/transfers/flyby/types.rs:40` | Inverse powered swingby |
| `DepartureResult` | `native/core/src/dynamics/transfers/flyby/types.rs:55` | Departure burn from parking orbit |
| `ArrivalResult` | `native/core/src/dynamics/transfers/flyby/types.rs:72` | Capture burn into circular orbit |
| `BPlane` | `native/core/src/dynamics/transfers/flyby/types.rs:87` | B-plane coordinates for a flyby |
| `TisserandBodySpec` | `native/core/src/dynamics/transfers/tisserand/types.rs:5` | Input spec for a single body |
| `TisserandGrid` | `native/core/src/dynamics/transfers/tisserand/types.rs:18` | Grid of contours for one body |
| `TisserandContour` | `native/core/src/dynamics/transfers/tisserand/types.rs:30` | Single v-inf contour line |
| `ManifoldConnectionsSpec` | `native/core/src/dynamics/transfers/manifold/types.rs:147` | CR3BP manifold connection spec |
| `ManifoldConnectionsBranchSpec` | `native/core/src/dynamics/transfers/manifold/types.rs:22` | Source/target branch trajectories |
| `ManifoldConnectionsSectionSpec` | `native/core/src/dynamics/transfers/manifold/types.rs:86` | Poincare section definition |
| `ManifoldConnectionsOptions` | `native/core/src/dynamics/transfers/manifold/types.rs:105` | Tolerances and worker count |
| `TrajectoryTimeDirection` | `native/core/src/dynamics/transfers/manifold/types.rs:16` | Forward or Backward |
| `MgaMissionMode` | `native/core/src/dynamics/transfers/mga/domain.rs:5` | Total-dv or onboard-dv objective |
| `MgaTrajectoryModel` | `native/core/src/dynamics/transfers/mga/domain.rs:45` | MGA or MGADSM model selection |
| `MgaOptimizeOptions` | `native/core/src/dynamics/transfers/mga/domain.rs:69` | Algorithm + solver configuration |
| `MgaProblemDefinition` | `native/core/src/dynamics/transfers/mga/problem.rs:87` | Full MGA problem definition |
| `MgaCustomTargetSpec` | `native/core/src/dynamics/transfers/mga/problem.rs:20` | Custom target body override |
| `MgaAlgorithmOptions` | `native/core/src/dynamics/transfers/mga/optimize.rs:150` | Algorithm kind + tuning params |
| `SequenceSpec` | `native/core/src/dynamics/transfers/mga/sequence.rs:9` | Body-index flyby sequence |
| `EnumerationConfig` | `native/core/src/dynamics/transfers/mga/sequence.rs:35` | Enumeration bounds and candidates |

### Public API
| Function / Method | Location | Description |
|--------------------|----------|-------------|
| `TransferService::prepare_with_context` | `native/core/src/dynamics/transfers/service.rs:43` | Prepare a transfer request with Context |
| `TransferService::run` | `native/core/src/dynamics/transfers/service.rs:94` | Execute a prepared transfer |
| `TransferRequest::from_spec` | `native/core/src/dynamics/transfers/request.rs:434` | Build request without Context |
| `TransferRequest::from_spec_with_context` | `native/core/src/dynamics/transfers/request.rs:438` | Build request with Context normalization |
| `TransferResult::outcome` | `native/core/src/dynamics/transfers/types.rs:615` | Access the inner TransferOutcome |
| `TransferStrategyRegistry::descriptors` | `native/core/src/dynamics/transfers/registry.rs:88` | List all strategy descriptors |
| `TransferStrategyRegistry::descriptor` | `native/core/src/dynamics/transfers/registry.rs:92` | Lookup descriptor by strategy ID |
| `TransferSpec::lambert_body_lookup` | `native/core/src/dynamics/transfers/types.rs:26` | Build named-body Lambert spec |
| `TransferSpec::lambert_trajectory_lookup` | `native/core/src/dynamics/transfers/types.rs:53` | Build trajectory-backed Lambert spec |
| `TransferSpec::lambert_porkchop_body_lookup` | `native/core/src/dynamics/transfers/types.rs:80` | Build porkchop spec |
| `TransferSpec::lambert_propagation_body_lookup` | `native/core/src/dynamics/transfers/types.rs` | Build named-body Lambert solve+render spec |
| `TransferSpec::flyby_body_lookup` | `native/core/src/dynamics/transfers/types.rs:106` | Build flyby spec |
| `TransferSpec::tisserand_body_lookup` | `native/core/src/dynamics/transfers/types.rs:122` | Build Tisserand spec |
| `TransferSpec::mga_sequence_enumeration` | `native/core/src/dynamics/transfers/types.rs:138` | Build MGA enumeration spec |
| `TransferSpec::mga_solution_propagation` | `native/core/src/dynamics/transfers/types.rs:156` | Build MGA propagation spec |
| `LambertService::solve` | `native/core/src/dynamics/transfers/lambert/service.rs:11` | Solve Lambert with Izzo/LB fallback |
| `LambertRequest::from_spec` | `native/core/src/dynamics/transfers/lambert/request.rs:21` | Validate and build Lambert request |
| `solve_porkchop` | `native/core/src/dynamics/transfers/lambert/porkchop.rs:102` | Evaluate full porkchop grid |
| `build_departure_grid` | `native/core/src/dynamics/transfers/lambert/porkchop.rs:208` | Rodrigues-based departure state grid |
| `find_best_cell` | `native/core/src/dynamics/transfers/lambert/porkchop.rs:273` | Best (dep, arr) cell in porkchop |
| `unpowered_flyby` | `native/core/src/dynamics/transfers/flyby/geometry.rs:209` | Rotate v-inf through gravity assist |
| `unpowered_flyby_gtop` | `native/core/src/dynamics/transfers/flyby/geometry.rs:253` | GTOP-frame unpowered flyby |
| `powered_flyby` | `native/core/src/dynamics/transfers/flyby/geometry.rs:304` | Powered flyby with periapsis dv |
| `powered_swingby_inverse` | `native/core/src/dynamics/transfers/flyby/geometry.rs:363` | Invert powered swingby geometry |
| `turning_angle` | `native/core/src/dynamics/transfers/flyby/geometry.rs:19` | Flyby turning angle from v-inf and r_p |
| `flyby_eccentricity` | `native/core/src/dynamics/transfers/flyby/geometry.rs:42` | Flyby hyperbola eccentricity |
| `flyby_semi_major_axis` | `native/core/src/dynamics/transfers/flyby/geometry.rs:48` | Flyby hyperbola semi-major axis |
| `impact_parameter` | `native/core/src/dynamics/transfers/flyby/geometry.rs:57` | Impact parameter B |
| `bplane_frame` | `native/core/src/dynamics/transfers/flyby/geometry.rs:79` | Build (S, T, R) B-plane frame |
| `gtop_flyby_frame` | `native/core/src/dynamics/transfers/flyby/geometry.rs:124` | GTOP-style flyby frame |
| `bplane_from_rp_beta` | `native/core/src/dynamics/transfers/flyby/geometry.rs:147` | B-plane from periapsis + beta |
| `rp_beta_from_bplane` | `native/core/src/dynamics/transfers/flyby/geometry.rs:168` | Recover (r_p, beta) from B-plane |
| `soi_radius` | `native/core/src/dynamics/transfers/flyby/geometry.rs:445` | Laplace sphere of influence |
| `departure_delta_v` | `native/core/src/dynamics/transfers/flyby/departure.rs:12` | Departure burn from parking orbit |
| `departure_delta_v_from_altitude` | `native/core/src/dynamics/transfers/flyby/departure.rs:52` | Departure burn from altitude |
| `arrival_delta_v` | `native/core/src/dynamics/transfers/flyby/arrival.rs:12` | Capture burn into circular orbit |
| `arrival_delta_v_from_altitude` | `native/core/src/dynamics/transfers/flyby/arrival.rs:49` | Capture burn from altitude |
| `compute_tisserand_grid` | `native/core/src/dynamics/transfers/tisserand/contours.rs:30` | Single-body Tisserand grid |
| `compute_multi_body_grids` | `native/core/src/dynamics/transfers/tisserand/contours.rs:182` | Multi-body Tisserand grids |
| `enumerate_sequences` | `native/core/src/dynamics/transfers/mga/sequence.rs:51` | Enumerate valid flyby sequences |
| `optimize_problem_with_provider` | `native/core/src/dynamics/transfers/mga/optimize.rs:150` | MGA optimization with state provider |
| `optimize_problem` | `native/core/src/dynamics/transfers/mga/optimize.rs:216` | MGA optimization with ephemeris table |
| `sample_two_body_segment` | `native/core/src/dynamics/transfers/mga/propagation.rs:35` | Sample a two-body transfer leg |
| `ic2par` | `native/core/src/dynamics/transfers/kepler/mod.rs:164` | State vector to Keplerian elements |
| `ic2par_ta` | `native/core/src/dynamics/transfers/kepler/mod.rs:251` | State vector to elements (true anomaly) |
| `par2ic` | `native/core/src/dynamics/transfers/kepler/mod.rs:276` | Keplerian elements to state vector |
| `propagate_kep` | `native/core/src/dynamics/transfers/kepler/mod.rs:363` | Analytical Keplerian propagation |
| `propagate_keplerian_elements` | `native/core/src/dynamics/transfers/kepler/mod.rs:29` | Propagate elements by dt |
| `true_anomaly_to_eccentric_anomaly` | `native/core/src/dynamics/transfers/kepler/mod.rs:54` | True anomaly to eccentric anomaly |
| `time_to_periapsis` | `native/core/src/dynamics/transfers/kepler/mod.rs:73` | Forward coast time to periapsis |
| `signed_time_to_periapsis` | `native/core/src/dynamics/transfers/kepler/mod.rs:106` | Signed coast time to periapsis |

### Internal Types
| Type | Location | Description |
|------|----------|-------------|
| `PreparedTransferRequest` | `native/core/src/dynamics/transfers/request.rs:26` | Enum of all prepared request variants |
| `LambertBodyLookupRequest` | `native/core/src/dynamics/transfers/request.rs:39` | Scenario-backed Lambert request |
| `LambertTrajectoryLookupRequest` | `native/core/src/dynamics/transfers/request.rs:52` | Trajectory-backed Lambert request |
| `LambertPorkchopBodyLookupRequest` | `native/core/src/dynamics/transfers/request.rs:65` | Scenario-backed porkchop request |
| `FlybyBodyLookupRequest` | `native/core/src/dynamics/transfers/request.rs:78` | Scenario-backed flyby request |
| `TisserandBodyLookupRequest` | `native/core/src/dynamics/transfers/request.rs:87` | Scenario-backed Tisserand request |
| `MgaNamedSequenceRequest` | `native/core/src/dynamics/transfers/request.rs:96` | Scenario-backed MGA optimization request |
| `MgaSequenceEnumerationRequest` | `native/core/src/dynamics/transfers/request.rs:124` | Body-name MGA enumeration request |
| `MgaSolutionPropagationRequest` | `native/core/src/dynamics/transfers/request.rs:133` | Scenario-backed propagation request |
| `PreparedTransferStrategy` | `native/core/src/dynamics/transfers/service.rs:103` | Enum of prepared strategy payloads |
| `ManifoldConnectionsRequest` | `native/core/src/dynamics/transfers/manifold/types.rs:165` | Validated manifold connections request |
| `LambertSolveError` | `native/core/src/dynamics/transfers/lambert/types.rs:85` | Solver-level error variants |
| `PlanningBodyTransferScanRequest` | `native/core/src/dynamics/transfers/scan.rs:16` | Mission-planning porkchop scan input |
| `BodyTransferScan` | `native/core/src/dynamics/transfers/scan.rs:28` | Scan result with best dep/tof |
| `TransferStrategyRegistry` | `native/core/src/dynamics/transfers/registry.rs:37` | Static descriptor table |

## Bindings (PyO3)

### Source Files

- `native/bindings/src/modules/dynamics/transfers.rs` — exported `#[pyfunction]` bindings
- `native/bindings/src/types/dynamics/transfer.rs` — PyO3 result/DTO classes

### Types
| Binding Type | Location | Maps To |
|--------------|----------|---------|
| `LambertPath` | `native/bindings/src/types/dynamics/transfer.rs:14` | `TransferPath` |
| `LambertBranch` | `native/bindings/src/types/dynamics/transfer.rs:21` | `MultiRevBranch` |
| `LambertSolution` | `native/bindings/src/types/dynamics/transfer.rs:32` | Lambert solver output DTO |
| `LambertTransferSolution` | `native/bindings/src/types/dynamics/transfer.rs:106` | Named-body Lambert result DTO |
| `LambertTrajectoryTransferSolution` | `native/bindings/src/types/dynamics/transfer.rs:240` | Trajectory Lambert result DTO |
| `FlybyResult` | `native/bindings/src/types/dynamics/transfer.rs:364` | Flyby computation DTO |
| `TransferArcSummary` | `native/bindings/src/types/dynamics/transfer.rs:457` | Arc summary DTO |
| `TransferCandidate` | `native/bindings/src/types/dynamics/transfer.rs:492` | Candidate DTO |
| `TransferDiagnostics` | `native/bindings/src/types/dynamics/transfer.rs:540` | Diagnostics DTO |
| `PyTransferResult` | `native/bindings/src/types/dynamics/transfer.rs:560` | `TransferResult` wrapper |
| `DeltaVResult` | `native/bindings/src/types/dynamics/transfer.rs:683` | Departure/arrival dv DTO |
| `PorkchopResult` | `native/bindings/src/types/dynamics/transfer.rs:750` | Porkchop grid DTO |
| `MgaSequenceEnumResult` | `native/bindings/src/types/dynamics/transfer.rs:862` | MGA enumeration DTO |
| `MgaTransferPropagationResult` | `native/bindings/src/types/dynamics/transfer.rs:922` | MGA propagation DTO |
| `LambertTransferPropagationResult` | `native/bindings/src/types/dynamics/transfer.rs` | Lambert solve + rendered arc + body ephemeris DTO |
| `TisserandContour` | `native/bindings/src/types/dynamics/transfer.rs:994` | Single contour DTO |
| `TisserandBodyGrid` | `native/bindings/src/types/dynamics/transfer.rs:1034` | Per-body grid DTO |
| `MgaDecisionVector` | `native/bindings/src/types/dynamics/transfer.rs:1082` | Decision vector DTO |
| `MgaLeg` | `native/bindings/src/types/dynamics/transfer.rs:1152` | MGA leg DTO |
| `MgaSolutionFlyby` | `native/bindings/src/types/dynamics/transfer.rs:1303` | MGA flyby DTO |
| `MgaSolution` | `native/bindings/src/types/dynamics/transfer.rs:1436` | Complete MGA solution DTO |
| `MgaOptimizeResult` | `native/bindings/src/types/dynamics/transfer.rs:1602` | MGA optimization result DTO |
| `MgaGlobalResult` | `native/bindings/src/types/dynamics/transfer.rs:1703` | MGA global result DTO |

### Exports
| Function | Location | Description |
|----------|----------|-------------|
| `solve_lambert` | `native/bindings/src/modules/dynamics/transfers.rs:86` | Direct Lambert solver (r1, r2, tof, mu) |
| `solve_lambert_transfer` | `native/bindings/src/modules/dynamics/transfers.rs:142` | Named-body Lambert via TransferService |
| `solve_lambert_propagation_transfer` | `native/bindings/src/modules/dynamics/transfers.rs` | Named-body Lambert + arc + body ephemeris via TransferService |
| `solve_lambert_trajectory_transfer` | `native/bindings/src/modules/dynamics/transfers.rs:223` | Trajectory-backed Lambert via service |
| `solve_porkchop_transfer` | `native/bindings/src/modules/dynamics/transfers.rs:298` | Named-body porkchop via service |
| `solve_lambert_porkchop` | `native/bindings/src/modules/dynamics/transfers.rs:479` | Direct porkchop grid evaluation |
| `compute_flyby_transfer` | `native/bindings/src/modules/dynamics/transfers.rs:365` | Named-body flyby via service |
| `compute_flyby` | `native/bindings/src/modules/dynamics/transfers.rs:823` | Direct unpowered flyby computation |
| `compute_tisserand_grids_transfer` | `native/bindings/src/modules/dynamics/transfers.rs:412` | Named-body Tisserand via service |
| `compute_tisserand_grids` | `native/bindings/src/modules/dynamics/transfers.rs:1029` | Direct Tisserand grid computation |
| `enumerate_mga_sequences_native` | `native/bindings/src/modules/dynamics/transfers.rs:536` | MGA sequence enumeration |
| `solve_mga_transfer` | `native/bindings/src/modules/dynamics/transfers.rs:624` | Named-body MGA optimization |
| `propagate_mga_transfer_solution` | `native/bindings/src/modules/dynamics/transfers.rs:781` | MGA solution propagation |
| `compute_departure_delta_v` | `native/bindings/src/modules/dynamics/transfers.rs:851` | Departure dv from parking orbit |
| `compute_arrival_delta_v` | `native/bindings/src/modules/dynamics/transfers.rs:867` | Arrival/capture dv |
| `coe_to_cartesian_ta_deg` | `native/bindings/src/modules/dynamics/transfers.rs:883` | COE to Cartesian (ta in degrees) |
| `cartesian_to_coe` | `native/bindings/src/modules/dynamics/transfers.rs:905` | Cartesian to COE |
| `batch_cartesian_to_coe` | `native/bindings/src/modules/dynamics/transfers.rs:921` | Batch Cartesian to COE |
| `batch_coe_to_cartesian` | `native/bindings/src/modules/dynamics/transfers.rs:956` | Batch COE to Cartesian |
| `register` | `native/bindings/src/modules/dynamics/transfers.rs:1072` | Register all exports on PyModule |

## Python API

### Source Files

- `python/src/leibniz/api/dynamics/transfers.py` — `Transfer` class and helpers

### Classes & Methods
| Class.method | Location | Description |
|--------------|----------|-------------|
| `MgaOptimizeConfig` | `python/src/leibniz/api/dynamics/transfers.py:17` | Consolidated MGA optimization config |
| `MgaOptimizeConfig.tof_upper_seconds` | `python/src/leibniz/api/dynamics/transfers.py:74` | Max TOF in seconds for ephemeris |
| `MgaOptimizeConfig.to_native_kwargs` | `python/src/leibniz/api/dynamics/transfers.py:82` | Build kwargs dict for native binding |
| `MGASequenceEnumeration` | `python/src/leibniz/api/dynamics/transfers.py:134` | Enumeration result dataclass |
| `lambert_from_trajectories` | `python/src/leibniz/api/dynamics/transfers.py:145` | Trajectory-backed Lambert via native |
| `Transfer.__init__` | `python/src/leibniz/api/dynamics/transfers.py:208` | Init with from/to body and central body |
| `Transfer.depart_at` | `python/src/leibniz/api/dynamics/transfers.py:254` | Set departure epoch |
| `Transfer.arrive_at` | `python/src/leibniz/api/dynamics/transfers.py:259` | Set arrival epoch |
| `Transfer.set_direction` | `python/src/leibniz/api/dynamics/transfers.py:264` | Set prograde/retrograde |
| `Transfer.set_path` | `python/src/leibniz/api/dynamics/transfers.py:269` | Set short/long way |
| `Transfer.set_branch` | `python/src/leibniz/api/dynamics/transfers.py:274` | Set right/left multi-rev branch |
| `Transfer.set_revolutions` | `python/src/leibniz/api/dynamics/transfers.py:279` | Set revolution count |
| `Transfer.lambert` | `python/src/leibniz/api/dynamics/transfers.py:286` | Solve Lambert -> `solve_lambert_transfer` |
| `Transfer.propagate_lambert` | `python/src/leibniz/api/dynamics/transfers.py` | Solve Lambert + render arc + body ephemeris -> `solve_lambert_propagation_transfer` |
| `Transfer.porkchop` | `python/src/leibniz/api/dynamics/transfers.py:311` | Porkchop plot -> `solve_porkchop_transfer` |
| `Transfer.flyby` | `python/src/leibniz/api/dynamics/transfers.py:351` | Flyby -> `compute_flyby_transfer` |
| `Transfer.tisserand` | `python/src/leibniz/api/dynamics/transfers.py:375` | Tisserand -> `compute_tisserand_grids_transfer` |
| `Transfer.enumerate_sequences` | `python/src/leibniz/api/dynamics/transfers.py:398` | MGA enum -> `enumerate_mga_sequences_native` |
| `Transfer.optimize_mga` | `python/src/leibniz/api/dynamics/transfers.py:430` | MGA opt -> `solve_mga_transfer` |
| `Transfer.propagate_mga` | `python/src/leibniz/api/dynamics/transfers.py:492` | MGA prop -> `propagate_mga_transfer_solution` |
| `Transfer.departure_dv` | `python/src/leibniz/api/dynamics/transfers.py:509` | Departure dv via lambert + helper |
| `Transfer.arrival_dv` | `python/src/leibniz/api/dynamics/transfers.py:518` | Arrival dv via lambert + helper |

## Validation Rules

- `TransferRequest::from_spec_with_context` requires `Context` for named-body Lambert, Lambert porkchop, Tisserand, and MGA named-sequence strategies; errors if Context is missing.
- `TransferRequest::from_spec` works without Context for trajectory-backed Lambert, flyby, MGA enumeration, MGA propagation, and manifold connections.
- Body identifiers are normalized to trimmed lowercase via `normalize_body_id` (`native/core/src/dynamics/transfers/request.rs:139`).
- Central body is resolved from the registry or inferred via `resolve_central_body` (`native/core/src/dynamics/transfers/request.rs:149`).
- Each prepared request type has its own `validate()` method enforcing finiteness, positivity, and ordering constraints.
- Lambert trajectory lookup validates both trajectories share the same frame, are inertial, dimensional-km, and have typed layout.
- MGA propagation validates leg continuity (arrival body matches next departure body) and DSM epoch within leg interval.

## Cross-References

- [context.md](../context.md)
- [scenario.md](../scenario.md)
- [trajectory.md](../trajectory.md)
- [propagation.md](propagation.md)
