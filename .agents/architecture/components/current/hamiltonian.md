# Hamiltonian — Current State

## Overview

Hamiltonian support spans two code paths: domain math (polynomial construction, coordinate transforms, Lie series, center-manifold normalization) in `native/core/src/dynamics/hamiltonian/`, and runtime dynamics (executable canonical model for propagation) in `native/core/src/dynamics/dynamics/hamiltonian.rs`. State is canonical `[q1, q2, q3, p1, p2, p3]`, not translational `[x, y, z, vx, vy, vz]`.

## Native Core

### Source Files

- `native/core/src/dynamics/hamiltonian/mod.rs` — module root, re-exports submodules
- `native/core/src/dynamics/hamiltonian/point.rs` — libration point data types
- `native/core/src/dynamics/hamiltonian/construction.rs` — polynomial Hamiltonian construction
- `native/core/src/dynamics/hamiltonian/transforms.rs` — coordinate transforms (complexification, local/modal/synodic)
- `native/core/src/dynamics/hamiltonian/lie.rs` — Lie series operations (homological equation, exp(L_G))
- `native/core/src/dynamics/hamiltonian/center.rs` — center-manifold partial normalization
- `native/core/src/dynamics/hamiltonian/normal.rs` — full normal-form reduction
- `native/core/src/dynamics/dynamics/hamiltonian.rs` — runtime dynamics model
- `native/core/src/dynamics/dynamics/state.rs` — HamiltonianState6 typed state
- `native/core/src/dynamics/dynamics/catalog.rs` — model registration and factory

### Public Types
| Type | Location | Description |
|------|----------|-------------|
| `CollinearPointData` | `native/core/src/dynamics/hamiltonian/point.rs:9` | Geometric/spectral data for L1/L2/L3 |
| `TriangularPointData` | `native/core/src/dynamics/hamiltonian/point.rs:43` | Geometric/spectral data for L4/L5 |
| `LibrationPoint` | `native/core/src/dynamics/hamiltonian/point.rs:57` | Enum dispatching collinear vs triangular |
| `HamiltonianState6` | `native/core/src/dynamics/dynamics/state.rs:23` | Typed canonical state with `q` and `p` fields |
| `ModelId::Hamiltonian` | `native/core/src/dynamics/dynamics/catalog.rs:14` | Enum variant for model identification |
| `ModelInputKind::HamiltonianPolynomial` | `native/core/src/dynamics/dynamics/catalog.rs:57` | Input kind marker for polynomial data |
| `ModelSpec::Hamiltonian` | `native/core/src/dynamics/dynamics/catalog.rs:88` | Spec variant carrying `jac_h` and `clmo` |
| `PolynomialSystem` | `native/core/src/math/polynomial/mod.rs:41` | Runtime polynomial gradient storage |
| `PreparedCenterManifold` | `native/core/src/dynamics/center_manifold/runtime.rs:9` | Prepared center-manifold runtime state |

### Public API
| Function / Method | Location | Description |
|--------------------|----------|-------------|
| `build_t_polynomials` | `native/core/src/dynamics/hamiltonian/construction.rs:22` | Chebyshev T_n recurrence for collinear expansions |
| `build_r_polynomials` | `native/core/src/dynamics/hamiltonian/construction.rs:84` | Auxiliary R_n for Lindstedt-Poincare |
| `build_potential_u` | `native/core/src/dynamics/hamiltonian/construction.rs:149` | Gravitational potential U from T_n and c_n |
| `build_kinetic_energy` | `native/core/src/dynamics/hamiltonian/construction.rs:170` | Kinetic energy T = (1/2)(px^2+py^2+pz^2) |
| `build_rotational_terms` | `native/core/src/dynamics/hamiltonian/construction.rs:189` | Coriolis C = y*px - x*py |
| `build_hamiltonian_collinear` | `native/core/src/dynamics/hamiltonian/construction.rs:211` | Full H = T + U + C for collinear point |
| `build_a_polynomials` | `native/core/src/dynamics/hamiltonian/construction.rs:247` | Legendre-type A_n for triangular expansions |
| `build_hamiltonian_triangular` | `native/core/src/dynamics/hamiltonian/construction.rs:328` | Full H for triangular point (L4/L5) |
| `build_lindstedt_poincare_rhs` | `native/core/src/dynamics/hamiltonian/construction.rs:396` | LP right-hand side polynomials (rhs_x, rhs_y, rhs_z) |
| `complexification_matrix` | `native/core/src/dynamics/hamiltonian/transforms.rs:24` | 6x6 complexification matrix M for given pairs |
| `m_matrix` | `native/core/src/dynamics/hamiltonian/transforms.rs:52` | M matrix for specified mix pairs |
| `m_inv_matrix` | `native/core/src/dynamics/hamiltonian/transforms.rs:57` | Inverse M via conjugate transpose |
| `substitute_complex` | `native/core/src/dynamics/hamiltonian/transforms.rs:73` | Polynomial real-to-complex via M |
| `substitute_real` | `native/core/src/dynamics/hamiltonian/transforms.rs:85` | Polynomial complex-to-real via M^{-1} |
| `poly_local_to_real_modal` | `native/core/src/dynamics/hamiltonian/transforms.rs:101` | Polynomial local -> real-modal via C |
| `poly_real_modal_to_local` | `native/core/src/dynamics/hamiltonian/transforms.rs:112` | Polynomial real-modal -> local via C^{-1} |
| `coords_to_complex` | `native/core/src/dynamics/hamiltonian/transforms.rs:148` | 6-vector real -> complex coordinates |
| `coords_to_real` | `native/core/src/dynamics/hamiltonian/transforms.rs:156` | 6-vector complex -> real coordinates |
| `coords_modal_to_local` | `native/core/src/dynamics/hamiltonian/transforms.rs:164` | 6-vector modal -> local via C |
| `coords_local_to_modal` | `native/core/src/dynamics/hamiltonian/transforms.rs:175` | 6-vector local -> modal via C^{-1} |
| `local_to_synodic_collinear` | `native/core/src/dynamics/hamiltonian/transforms.rs:194` | Local -> synodic frame for collinear points |
| `synodic_to_local_collinear` | `native/core/src/dynamics/hamiltonian/transforms.rs:215` | Synodic -> local frame for collinear points |
| `local_to_synodic_triangular` | `native/core/src/dynamics/hamiltonian/transforms.rs:234` | Local -> synodic frame for triangular points |
| `synodic_to_local_triangular` | `native/core/src/dynamics/hamiltonian/transforms.rs:253` | Synodic -> local frame for triangular points |
| `restrict_to_center_manifold` | `native/core/src/dynamics/hamiltonian/transforms.rs:277` | Zero hyperbolic (q1/p1) terms in polynomial |
| `solve_homological_equation` | `native/core/src/dynamics/hamiltonian/lie.rs:25` | Generating-function coefficients from homological eq |
| `apply_poly_transform` | `native/core/src/dynamics/hamiltonian/lie.rs:60` | exp(L_G) via iterated Poisson brackets |
| `select_terms_for_elimination` | `native/core/src/dynamics/hamiltonian/center.rs:29` | Non-resonant terms (k[0]!=k[3]) for center normalization |
| `get_homogeneous_terms` | `native/core/src/dynamics/hamiltonian/center.rs:44` | Extract degree-n homogeneous part |
| `lie_transform_center` | `native/core/src/dynamics/hamiltonian/center.rs:60` | Partial normal-form reduction for center manifold |
| `apply_coord_transform` | `native/core/src/dynamics/hamiltonian/center.rs:124` | exp(L_G) applied to single coordinate polynomial |
| `lie_expansion` | `native/core/src/dynamics/hamiltonian/center.rs:184` | 6 coordinate-expansion polynomials via Lie transforms |
| `evaluate_transform` | `native/core/src/dynamics/hamiltonian/center.rs:238` | Evaluate polynomial coordinate expansions at a point |
| `zero_q1p1` | `native/core/src/dynamics/hamiltonian/center.rs:255` | Zero all terms depending on q1 or p1 |
| `select_nonresonant_terms` | `native/core/src/dynamics/hamiltonian/normal.rs:32` | Non-resonant terms via full frequency vector |
| `lie_transform_normal` | `native/core/src/dynamics/hamiltonian/normal.rs:68` | Full normal-form reduction degree by degree |
| `CollinearPointData::cn` | `native/core/src/dynamics/hamiltonian/point.rs:33` | Potential expansion coefficient c_n |
| `LibrationPoint::linear_modes` | `native/core/src/dynamics/hamiltonian/point.rs:64` | Returns (lambda, omega_1, omega_2) |
| `LibrationPoint::nf_transform` | `native/core/src/dynamics/hamiltonian/point.rs:72` | Symplectic transform C (local -> real-modal) |
| `LibrationPoint::nf_transform_inv` | `native/core/src/dynamics/hamiltonian/point.rs:80` | Inverse symplectic transform C^{-1} |
| `LibrationPoint::mix_pairs` | `native/core/src/dynamics/hamiltonian/point.rs:99` | Elliptic pair indices for complexification |
| `LibrationPoint::is_triangular` | `native/core/src/dynamics/hamiltonian/point.rs:107` | True for L4/L5 |
| `SpacecraftState::hamiltonian` | `native/core/src/mission/spacecraft.rs:500` | Construct Hamiltonian6 spacecraft state |
| `SpacecraftState::hamiltonian_coordinates` | `native/core/src/mission/spacecraft.rs:761` | Expose canonical (q, p) coordinates |
| `SpacecraftState::translational_components` | `native/core/src/mission/spacecraft.rs:747` | Rejects Hamiltonian6 layout |

### Internal Types
| Type | Location | Description |
|------|----------|-------------|
| `HamiltonianModel` | `native/core/src/dynamics/dynamics/hamiltonian.rs:53` | Runtime dynamics model wrapping PolynomialSystem |
| `HamiltonianModel::canonical_rhs` | `native/core/src/dynamics/dynamics/hamiltonian.rs:137` | Compute [dH/dp, -dH/dq] from state |
| `HamiltonianModel::eval_gradient` | `native/core/src/dynamics/dynamics/hamiltonian.rs:122` | Evaluate (dH/dq, dH/dp) at a state |
| `HamiltonianModel::from_poly` | `native/core/src/dynamics/dynamics/hamiltonian.rs:90` | Build from polynomial Hamiltonian and index tables |
| `HamiltonianModel::from_runtime_parts` | `native/core/src/dynamics/dynamics/hamiltonian.rs:74` | Build from raw jac_h and clmo vectors |
| `descriptor()` | `native/core/src/dynamics/dynamics/hamiltonian.rs:17` | ModelDescriptor for Hamiltonian registration |
| `build_spec()` | `native/core/src/dynamics/dynamics/hamiltonian.rs:29` | Validate and wrap jac_h/clmo into ModelSpec |
| `from_spec()` | `native/core/src/dynamics/dynamics/hamiltonian.rs:37` | Build HamiltonianModel from ModelSpec |
| `impl TypedDynamics for HamiltonianModel` | `native/core/src/dynamics/dynamics/hamiltonian.rs:145` | Typed dynamics with HamiltonianState6 |
| `impl DynamicsModel for HamiltonianModel` | `native/core/src/dynamics/dynamics/hamiltonian.rs:172` | Untyped dynamics trait impl |
| `impl DynamicsState for HamiltonianState6` | `native/core/src/dynamics/dynamics/state.rs:122` | Encode/decode for canonical 6D state |
| `ModelFactory` | `native/core/src/dynamics/dynamics/catalog.rs:138` | Registers Hamiltonian descriptor at index 3 |

## Bindings (PyO3)

### Source Files

- `native/bindings/src/types/mission/scenario_spec.rs` — PyDynamicsSpec with Hamiltonian variant
- `native/bindings/src/types/mission/spacecraft.rs` — PySpacecraftState with q/p accessors
- `native/bindings/src/types/dynamics/trajectory.rs` — PyTrajectory with hamiltonian6 layout
- `native/bindings/src/modules/dynamics/propagation.rs` — propagate_typed / propagate_batch_typed

### Types
| Binding Type | Location | Maps To |
|--------------|----------|---------|
| `PyDynamicsSpec` | `native/bindings/src/types/mission/scenario_spec.rs:177` | Wraps `PyDynamicsPayload` enum |
| `PyDynamicsPayload::Hamiltonian` | `native/bindings/src/types/mission/scenario_spec.rs:169` | Carries `jac_h` and `clmo` |
| `PySpacecraftState` | `native/bindings/src/types/mission/spacecraft.rs:339` | Wraps `CoreSpacecraftState` |

### Exports
| Function | Location | Description |
|----------|----------|-------------|
| `PyDynamicsSpec::hamiltonian()` | `native/bindings/src/types/mission/scenario_spec.rs:363` | Constructor for Hamiltonian dynamics spec |
| `PyDynamicsSpec::py_hamiltonian()` | `native/bindings/src/types/mission/scenario_spec.rs:206` | Python-facing `@staticmethod` wrapper |
| `PySpacecraftState::q_coordinates()` | `native/bindings/src/types/mission/spacecraft.rs:525` | Canonical q via `hamiltonian_coordinates()` |
| `PySpacecraftState::p_coordinates()` | `native/bindings/src/types/mission/spacecraft.rs:532` | Canonical p via `hamiltonian_coordinates()` |
| `PyTrajectory::state_at()` | `native/bindings/src/types/dynamics/trajectory.rs:380` | Materializes Hamiltonian state as PySpacecraftState |
| `propagate_typed()` | `native/bindings/src/modules/dynamics/propagation.rs:102` | Single propagation entry point |
| `propagate_batch_typed()` | `native/bindings/src/modules/dynamics/propagation.rs:116` | Batch propagation entry point |
| `parse_state_layout` (trajectory) | `native/bindings/src/types/dynamics/trajectory.rs:24` | Accepts `"hamiltonian6"` layout string |
| `parse_state_layout` (spacecraft) | `native/bindings/src/types/mission/spacecraft.rs:24` | Accepts `"hamiltonian6"` layout string |
| `velocity_column_range` | `native/bindings/src/types/dynamics/trajectory.rs:70` | Rejects Hamiltonian6 for position/velocity projection |

## Python API

### Source Files

- `python/src/leibniz/api/mission/scenario.py` — Scenario.set_hamiltonian, HamiltonianDynamics
- `python/src/leibniz/api/mission/spacecraft.py` — SpacecraftState.q, SpacecraftState.p
- `python/src/leibniz/api/dynamics/propagator.py` — Propagator.propagate, Propagator.propagate_batch

### Classes & Methods
| Class.method | Location | Description |
|--------------|----------|-------------|
| `HamiltonianDynamics` | `python/src/leibniz/api/mission/scenario.py:35` | Dataclass holding jac_h and clmo |
| `Scenario.set_hamiltonian` | `python/src/leibniz/api/mission/scenario.py:188` | Store Hamiltonian polynomial data on scenario |
| `Scenario.to_native_spec` (Hamiltonian branch) | `python/src/leibniz/api/mission/scenario.py:107` | Lowers to `PyDynamicsSpec.hamiltonian(jac_h, clmo)` |
| `SpacecraftState` | `python/src/leibniz/api/mission/spacecraft.py:56` | Public typed state wrapper |
| `SpacecraftState.q` | `python/src/leibniz/api/mission/spacecraft.py:178` | Canonical generalized coordinates |
| `SpacecraftState.p` | `python/src/leibniz/api/mission/spacecraft.py:182` | Canonical generalized momenta |
| `Propagator` | `python/src/leibniz/api/dynamics/propagator.py:172` | Stateless propagation engine |
| `Propagator.propagate` | `python/src/leibniz/api/dynamics/propagator.py:209` | Single propagation request |
| `Propagator.propagate_batch` | `python/src/leibniz/api/dynamics/propagator.py:233` | Batch propagation requests |

## Validation Rules

- `PolynomialSystem::validate_runtime_data` is called in `build_spec` (`native/core/src/dynamics/dynamics/hamiltonian.rs:33`) before constructing `ModelSpec::Hamiltonian`.
- `SpacecraftState::translational_components` (`native/core/src/mission/spacecraft.rs:747`) rejects `Hamiltonian6` layout.
- Trajectory position/velocity projections reject `Hamiltonian6` (`native/bindings/src/types/dynamics/trajectory.rs:70`).
- `DynamicsContext` reports `StateFrame::Unknown`, `UnitSystem::Unknown`, and `PerturbationTransform::Unsupported` (`native/core/src/dynamics/dynamics/hamiltonian.rs:160`).

## Cross-References

- **Scenario** — `python/src/leibniz/api/mission/scenario.py` owns declarative Hamiltonian setup
- **Dynamics** — `native/core/src/dynamics/dynamics/catalog.rs` registers `ModelId::Hamiltonian` in the factory
- **Propagation** — `native/bindings/src/modules/dynamics/propagation.rs` exports typed propagation
- **Spacecraft** — `native/core/src/mission/spacecraft.rs:500` constructs `StateLayout::Hamiltonian6`
- **Center Manifold** — `native/core/src/dynamics/center_manifold/` consumes domain artifacts
- **Polynomial Math** — `native/core/src/math/polynomial/mod.rs:41` owns `PolynomialSystem`
