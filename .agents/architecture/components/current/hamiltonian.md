# Hamiltonian — Current State

## Overview

Hamiltonian support spans two code paths: domain math (polynomial construction, coordinate transforms, Lie series, center-manifold normalization) in `native/core/src/dynamics/hamiltonian/`, and runtime dynamics (executable canonical model for propagation) in `native/core/src/dynamics/dynamics/hamiltonian.rs`. State is canonical `[q1, q2, q3, p1, p2, p3]`, not translational `[x, y, z, vx, vy, vz]`.

## Native Core

### Source Files

- `native/core/src/dynamics/hamiltonian/mod.rs` — module root, re-exports submodules
- `native/core/src/dynamics/hamiltonian/point.rs` — libration point data types
- `native/core/src/dynamics/hamiltonian/recurrences.rs` — T_n / R_n / A_n polynomial recurrences
- `native/core/src/dynamics/hamiltonian/assembly.rs` — polynomial Hamiltonian assembly (kinetic, potential, rotational, LP RHS)
- `native/core/src/dynamics/hamiltonian/shared.rs` — shared term-selection helpers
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
| `ModelId::Hamiltonian` | `native/core/src/dynamics/dynamics/catalog.rs:15` | Enum variant for model identification |
| `ModelInputKind::HamiltonianPolynomial` | `native/core/src/dynamics/dynamics/catalog.rs:58` | Input kind marker for polynomial data |
| `ModelSpec::Hamiltonian` | `native/core/src/dynamics/dynamics/catalog.rs:89` | Spec variant carrying `jac_h` and `clmo` |
| `PolynomialSystem` | `native/core/src/math/polynomial/mod.rs:39` | Runtime polynomial gradient storage |
| `PreparedCenterManifold` | `native/core/src/dynamics/center_manifold/runtime.rs:9` | Prepared center-manifold runtime state |

### Public API
| Function / Method | Location | Description |
|--------------------|----------|-------------|
| `assemble_cr3bp_hamiltonian` | `native/core/src/dynamics/hamiltonian/assembly.rs:148` | Full H = T + U + C for any libration point |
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
| `solve_homological_equation` | `native/core/src/dynamics/hamiltonian/lie.rs:26` | Generating-function coefficients from homological eq |
| `apply_poly_transform` | `native/core/src/dynamics/hamiltonian/lie.rs:61` | exp(L_G) via iterated Poisson brackets |
| `select_terms_for_elimination` | `native/core/src/dynamics/hamiltonian/center.rs:28` | Non-resonant terms (k[0]!=k[3]) for center normalization |
| `get_homogeneous_terms` | `native/core/src/dynamics/hamiltonian/center.rs:33` | Extract degree-n homogeneous part |
| `lie_transform_center` | `native/core/src/dynamics/hamiltonian/center.rs:49` | Partial normal-form reduction for center manifold |
| `apply_coord_transform` | `native/core/src/dynamics/hamiltonian/center.rs:112` | exp(L_G) applied to single coordinate polynomial |
| `lie_expansion` | `native/core/src/dynamics/hamiltonian/center.rs:172` | 6 coordinate-expansion polynomials via Lie transforms |
| `evaluate_transform` | `native/core/src/dynamics/hamiltonian/center.rs:226` | Evaluate polynomial coordinate expansions at a point |
| `zero_q1p1` | `native/core/src/dynamics/hamiltonian/center.rs:243` | Zero all terms depending on q1 or p1 |
| `select_nonresonant_terms` | `native/core/src/dynamics/hamiltonian/normal.rs:36` | Non-resonant terms via full frequency vector |
| `lie_transform_normal` | `native/core/src/dynamics/hamiltonian/normal.rs:68` | Full normal-form reduction degree by degree |
| `CollinearPointData::cn` | `native/core/src/dynamics/hamiltonian/point.rs:33` | Potential expansion coefficient c_n |
| `LibrationPoint::linear_modes` | `native/core/src/dynamics/hamiltonian/point.rs:64` | Returns (lambda, omega_1, omega_2) |
| `LibrationPoint::nf_transform` | `native/core/src/dynamics/hamiltonian/point.rs:72` | Symplectic transform C (local -> real-modal) |
| `LibrationPoint::nf_transform_inv` | `native/core/src/dynamics/hamiltonian/point.rs:80` | Inverse symplectic transform C^{-1} |
| `LibrationPoint::mix_pairs` | `native/core/src/dynamics/hamiltonian/point.rs:99` | Elliptic pair indices for complexification |
| `LibrationPoint::is_triangular` | `native/core/src/dynamics/hamiltonian/point.rs:107` | True for L4/L5 |
| `SpacecraftState::hamiltonian` | `native/core/src/mission/spacecraft.rs:965` | Construct Hamiltonian6 spacecraft state |
| `SpacecraftState::hamiltonian_coordinates` | `native/core/src/mission/spacecraft.rs:1267` | Expose canonical (q, p) coordinates |
| `SpacecraftState::translational_components` | `native/core/src/mission/spacecraft.rs:1244` | Rejects Hamiltonian6 layout |

### Internal Types
| Type | Location | Description |
|------|----------|-------------|
| `HamiltonianModel` | `native/core/src/dynamics/dynamics/hamiltonian.rs:58` | Runtime dynamics model wrapping PolynomialSystem |
| `HamiltonianModel::canonical_rhs` | `native/core/src/dynamics/dynamics/hamiltonian.rs:142` | Compute [dH/dp, -dH/dq] from state |
| `HamiltonianModel::eval_gradient` | `native/core/src/dynamics/dynamics/hamiltonian.rs:127` | Evaluate (dH/dq, dH/dp) at a state |
| `HamiltonianModel::from_poly` | `native/core/src/dynamics/dynamics/hamiltonian.rs:95` | Build from polynomial Hamiltonian and index tables |
| `HamiltonianModel::from_runtime_parts` | `native/core/src/dynamics/dynamics/hamiltonian.rs:79` | Build from raw jac_h and clmo vectors |
| `descriptor()` | `native/core/src/dynamics/dynamics/hamiltonian.rs:19` | ModelDescriptor for Hamiltonian registration |
| `build_spec()` | `native/core/src/dynamics/dynamics/hamiltonian.rs:31` | Validate and wrap jac_h/clmo into ModelSpec |
| `from_spec()` | `native/core/src/dynamics/dynamics/hamiltonian.rs:39` | Build HamiltonianModel from ModelSpec |
| `impl TypedDynamics for HamiltonianModel` | `native/core/src/dynamics/dynamics/hamiltonian.rs:150` | Typed dynamics with HamiltonianState6 |
| `impl DynamicsModel for HamiltonianModel` | `native/core/src/dynamics/dynamics/hamiltonian.rs:177` | Untyped dynamics trait impl |
| `impl DynamicsState for HamiltonianState6` | `native/core/src/dynamics/dynamics/state.rs:122` | Encode/decode for canonical 6D state |
| `ModelFactory` | `native/core/src/dynamics/dynamics/catalog.rs:139` | Registers Hamiltonian descriptor at index 3 |

## Bindings (PyO3)

### Source Files

- `native/bindings/src/types/mission/scenario_spec.rs` — PyDynamicsSpec with Hamiltonian variant
- `native/bindings/src/types/mission/spacecraft.rs` — PySpacecraftState with q/p accessors
- `native/bindings/src/types/dynamics/trajectory.rs` — PyTrajectory with hamiltonian6 layout
- `native/bindings/src/modules/dynamics/propagation.rs` — propagate_typed / propagate_batch_typed

### Types
| Binding Type | Location | Maps To |
|--------------|----------|---------|
| `PyDynamicsSpec` | `native/bindings/src/types/mission/scenario_spec.rs:179` | Wraps `PyDynamicsPayload` enum |
| `PyDynamicsPayload::Hamiltonian` | `native/bindings/src/types/mission/scenario_spec.rs:171` | Carries `jac_h` and `clmo` |
| `PySpacecraftState` | `native/bindings/src/types/mission/spacecraft.rs:356` | Wraps `CoreSpacecraftState` |

### Exports
| Function | Location | Description |
|----------|----------|-------------|
| `PyDynamicsSpec::hamiltonian()` | `native/bindings/src/types/mission/scenario_spec.rs:361` | Constructor for Hamiltonian dynamics spec |
| `PyDynamicsSpec::py_hamiltonian()` | `native/bindings/src/types/mission/scenario_spec.rs:208` | Python-facing `@staticmethod` wrapper |
| `PySpacecraftState::q_coordinates()` | `native/bindings/src/types/mission/spacecraft.rs:570` | Canonical q via `hamiltonian_coordinates()` |
| `PySpacecraftState::p_coordinates()` | `native/bindings/src/types/mission/spacecraft.rs:577` | Canonical p via `hamiltonian_coordinates()` |
| `PyTrajectory::state_at()` | `native/bindings/src/types/dynamics/trajectory.rs:428` | Materializes Hamiltonian state as PySpacecraftState |
| `propagate_typed()` | `native/bindings/src/modules/dynamics/propagation.rs:88` | Single propagation entry point |
| `propagate_batch_typed()` | `native/bindings/src/modules/dynamics/propagation.rs:102` | Batch propagation entry point |
| `PublicStateLayout::parse` (trajectory) | `native/bindings/src/types/dynamics/trajectory.rs:46` | Accepts `"hamiltonian6"` layout string |
| `parse_state_layout_name` (spacecraft) | `native/bindings/src/types/mission/spacecraft.rs:28` | Accepts `"hamiltonian6"` layout string |
| `PublicStateLayout::translational_offsets` | `native/bindings/src/types/dynamics/trajectory.rs:122` | Rejects Hamiltonian6 for position/velocity projection |

## Python API

### Source Files

- `python/src/leibniz/api/mission/scenario.py` — Scenario.set_hamiltonian, HamiltonianDynamics
- `python/src/leibniz/api/mission/spacecraft.py` — SpacecraftState.q, SpacecraftState.p
- `python/src/leibniz/api/dynamics/propagator.py` — Propagator.propagate, Propagator.propagate_batch

### Classes & Methods
| Class.method | Location | Description |
|--------------|----------|-------------|
| `HamiltonianDynamics` | `python/src/leibniz/api/mission/scenario.py:35` | Dataclass holding jac_h and clmo |
| `Scenario.set_hamiltonian` | `python/src/leibniz/api/mission/scenario.py:176` | Store Hamiltonian polynomial data on scenario |
| `Scenario.to_native_spec` (Hamiltonian branch) | `python/src/leibniz/api/mission/scenario.py:107` | Lowers to `PyDynamicsSpec.hamiltonian(jac_h, clmo)` |
| `SpacecraftState` | `python/src/leibniz/api/mission/spacecraft.py:56` | Public typed state wrapper |
| `SpacecraftState.q` | `python/src/leibniz/api/mission/spacecraft.py:178` | Canonical generalized coordinates |
| `SpacecraftState.p` | `python/src/leibniz/api/mission/spacecraft.py:182` | Canonical generalized momenta |
| `Propagator` | `python/src/leibniz/api/dynamics/propagator.py:215` | Stateless propagation engine |
| `Propagator.propagate` | `python/src/leibniz/api/dynamics/propagator.py:252` | Single propagation request |
| `Propagator.propagate_batch` | `python/src/leibniz/api/dynamics/propagator.py:278` | Batch propagation requests |

## Validation Rules

- `PolynomialSystem::validate_runtime_data` is called in `build_spec` (`native/core/src/dynamics/dynamics/hamiltonian.rs:35`) before constructing `ModelSpec::Hamiltonian`.
- `SpacecraftState::translational_components` (`native/core/src/mission/spacecraft.rs:1244`) rejects `Hamiltonian6` layout.
- Trajectory position/velocity projections reject `Hamiltonian6` (`native/bindings/src/types/dynamics/trajectory.rs:122`).
- `DynamicsContext` reports `StateFrame::Unknown`, `UnitSystem::Unknown`, and `PerturbationTransform::Unsupported` (`native/core/src/dynamics/dynamics/hamiltonian.rs:165`).

## Cross-References

- **Scenario** — `python/src/leibniz/api/mission/scenario.py` owns declarative Hamiltonian setup
- **Dynamics** — `native/core/src/dynamics/dynamics/catalog.rs` registers `ModelId::Hamiltonian` in the factory
- **Propagation** — `native/bindings/src/modules/dynamics/propagation.rs` exports typed propagation
- **Spacecraft** — `native/core/src/mission/spacecraft.rs:965` constructs `StateLayout::Hamiltonian6`
- **Center Manifold** — `native/core/src/dynamics/center_manifold/` consumes domain artifacts
- **Polynomial Math** — `native/core/src/math/polynomial/mod.rs:41` owns `PolynomialSystem`
