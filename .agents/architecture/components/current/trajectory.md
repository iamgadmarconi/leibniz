# Trajectory — Current State

## Overview

`Trajectory` stores a time-ordered sequence of propagation states with frame metadata. It supports typed point queries, Hermite/linear interpolation, frame conversion, and dimensionalization. Downstream consumers (access/coverage analysis, MGA results) delegate state queries to it.

## Native Core

### Source Files

- `native/core/src/dynamics/trajectory/mod.rs` — main type, interpolation, frame conversion
- `native/core/src/dynamics/trajectory/quantities.rs` — batch orbital quantity computation

### Public Types
| Type | Location | Description |
|------|----------|-------------|
| `Trajectory` | `native/core/src/dynamics/trajectory/mod.rs:54` | Time-ordered state sequence with frame metadata |
| `TrajectoryMetadata` | `native/core/src/dynamics/trajectory/mod.rs:31` | Epoch, state layout, step counts |
| `TrajectoryQuantities` | `native/core/src/dynamics/trajectory/quantities.rs:6` | Batch-computed radius, speed, energy, angular momentum |

### Public API
| Function / Method | Location | Description |
|--------------------|----------|-------------|
| `Trajectory::new()` | `native/core/src/dynamics/trajectory/mod.rs:73` | Construct with validation; rejects `Arbitrary` layout |
| `Trajectory::times()` | `native/core/src/dynamics/trajectory/mod.rs:145` | Borrow propagation-relative time values |
| `Trajectory::states_flat()` | `native/core/src/dynamics/trajectory/mod.rs:150` | Flat state buffer, row-major `[n * dim]` |
| `Trajectory::derivatives_flat()` | `native/core/src/dynamics/trajectory/mod.rs:155` | Optional flat derivative buffer |
| `Trajectory::has_derivatives()` | `native/core/src/dynamics/trajectory/mod.rs:160` | Whether derivative data is present |
| `Trajectory::dim()` | `native/core/src/dynamics/trajectory/mod.rs:165` | State dimension per point |
| `Trajectory::frame()` | `native/core/src/dynamics/trajectory/mod.rs:170` | Frame (origin + axes) reference |
| `Trajectory::units()` | `native/core/src/dynamics/trajectory/mod.rs:175` | Unit system for trajectory data |
| `Trajectory::metadata()` | `native/core/src/dynamics/trajectory/mod.rs:180` | Propagation metadata reference |
| `Trajectory::n_points()` | `native/core/src/dynamics/trajectory/mod.rs:185` | Number of time/state points |
| `Trajectory::state_at_index()` | `native/core/src/dynamics/trajectory/mod.rs:194` | Borrow raw state slice at knot index |
| `Trajectory::typed_state_at_index()` | `native/core/src/dynamics/trajectory/mod.rs:212` | Materialize `SpacecraftState` at knot index |
| `Trajectory::state_at()` | `native/core/src/dynamics/trajectory/mod.rs:228` | Interpolated typed state; rejects out-of-bounds |
| `Trajectory::initial_state()` | `native/core/src/dynamics/trajectory/mod.rs:234` | First knot as `SpacecraftState` |
| `Trajectory::final_state()` | `native/core/src/dynamics/trajectory/mod.rs:239` | Last knot as `SpacecraftState` |
| `Trajectory::window()` | `native/core/src/dynamics/trajectory/mod.rs:251` | Inclusive knot sub-window; preserves derivatives |
| `Trajectory::into_parts()` | `native/core/src/dynamics/trajectory/mod.rs:304` | Consume and return owned parts |
| `Trajectory::with_epoch_et()` | `native/core/src/dynamics/trajectory/mod.rs:325` | Copy with updated epoch ET |
| `Trajectory::with_origin()` | `native/core/src/dynamics/trajectory/mod.rs:331` | Copy with replaced frame origin |
| `Trajectory::with_frame()` | `native/core/src/dynamics/trajectory/mod.rs:337` | Copy with new frame and unit system |
| `Trajectory::with_states()` | `native/core/src/dynamics/trajectory/mod.rs:356` | Copy with replaced states; drops derivatives |
| `Trajectory::with_derivatives()` | `native/core/src/dynamics/trajectory/mod.rs:382` | Attach or replace derivative data |
| `Trajectory::dimensionalize()` | `native/core/src/dynamics/trajectory/mod.rs:415` | CR3BP nondim to dimensional km/s J2000 |
| `Trajectory::transform_frame()` | `native/core/src/dynamics/trajectory/mod.rs:497` | Convert to target frame via `FrameTransformService` |
| `Trajectory::to_target_frame()` | `native/core/src/dynamics/trajectory/mod.rs:726` | Optionally dimensionalize, then frame-convert |
| `Trajectory::sample_at()` | `native/core/src/dynamics/trajectory/mod.rs:780` | Interpolate at target times; clamps out-of-bounds |
| `compute_trajectory_quantities()` | `native/core/src/dynamics/trajectory/quantities.rs:23` | Batch radius, speed, energy, angular momentum |

### Internal Types
| Type | Location | Description |
|------|----------|-------------|
| `Trajectory::new_internal()` | `native/core/src/dynamics/trajectory/mod.rs:94` | `pub(crate)` constructor; allows `Arbitrary` layout |
| `Trajectory::validate_construction()` | `native/core/src/dynamics/trajectory/mod.rs:814` | Shape/layout invariant validation |
| `Trajectory::interpolate_state_vector_at()` | `native/core/src/dynamics/trajectory/mod.rs:887` | Single-point interpolation; rejects out-of-bounds |
| `Trajectory::decode_spacecraft_state()` | `native/core/src/dynamics/trajectory/mod.rs:925` | Decode flat state to `SpacecraftState` by layout |
| `Trajectory::transform_to_local_orbital()` | `native/core/src/dynamics/trajectory/mod.rs:593` | Local orbital frame conversion (LVLH, VNB, RTN) |
| `Trajectory::time_span()` | `native/core/src/dynamics/trajectory/mod.rs:1022` | First/last time as `(f64, f64)` |

## Bindings (PyO3)

### Source Files

- `native/bindings/src/types/dynamics/trajectory.rs` — `Trajectory` and `PyFrame` wrappers

### Types
| Binding Type | Location | Maps To |
|--------------|----------|---------|
| `Trajectory` | `native/bindings/src/types/dynamics/trajectory.rs:19` | `native_core::dynamics::trajectory::Trajectory` |
| `PyFrame` | `native/bindings/src/types/dynamics/trajectory.rs:688` | `native_core::environment::frames::Frame` |

### Exports
| Function | Location | Description |
|----------|----------|-------------|
| `Trajectory::new()` | `native/bindings/src/types/dynamics/trajectory.rs:135` | Construct from numpy arrays |
| `Trajectory.times` (getter) | `native/bindings/src/types/dynamics/trajectory.rs:208` | 1-D numpy time array |
| `Trajectory.states` (getter) | `native/bindings/src/types/dynamics/trajectory.rs:213` | `(n, dim)` numpy state matrix |
| `Trajectory.positions` (getter) | `native/bindings/src/types/dynamics/trajectory.rs:226` | `(n, 3)` position projection |
| `Trajectory.velocities` (getter) | `native/bindings/src/types/dynamics/trajectory.rs:252` | `(n, 3)` velocity projection |
| `Trajectory.derivatives` (getter) | `native/bindings/src/types/dynamics/trajectory.rs:275` | Optional `(n, dim)` derivative matrix |
| `Trajectory.has_derivatives` (getter) | `native/bindings/src/types/dynamics/trajectory.rs:283` | Whether derivatives are present |
| `Trajectory.accepted_steps` (getter) | `native/bindings/src/types/dynamics/trajectory.rs:288` | Accepted integrator steps |
| `Trajectory.rejected_steps` (getter) | `native/bindings/src/types/dynamics/trajectory.rs:293` | Rejected integrator steps |
| `Trajectory.frame` (getter) | `native/bindings/src/types/dynamics/trajectory.rs:298` | Frame as string |
| `Trajectory.frame_info` (getter) | `native/bindings/src/types/dynamics/trajectory.rs:304` | Structured `PyFrame` object |
| `Trajectory.epoch_et` (getter) | `native/bindings/src/types/dynamics/trajectory.rs:311` | Epoch ET or `None` |
| `Trajectory.state_layout` (getter) | `native/bindings/src/types/dynamics/trajectory.rs:316` | Layout name string |
| `Trajectory.central_body` (getter) | `native/bindings/src/types/dynamics/trajectory.rs:321` | Central body name or `None` |
| `Trajectory.units` (getter) | `native/bindings/src/types/dynamics/trajectory.rs:326` | Unit system as string |
| `Trajectory.dim` (getter) | `native/bindings/src/types/dynamics/trajectory.rs:335` | State dimension |
| `Trajectory.n_points` (getter) | `native/bindings/src/types/dynamics/trajectory.rs:340` | Number of points |
| `Trajectory.duration` (getter) | `native/bindings/src/types/dynamics/trajectory.rs:346` | Total time span in seconds |
| `Trajectory.initial_state_vector` (getter) | `native/bindings/src/types/dynamics/trajectory.rs:357` | First state as flat list |
| `Trajectory.final_state_vector` (getter) | `native/bindings/src/types/dynamics/trajectory.rs:366` | Last state as flat list |
| `Trajectory.state_at()` | `native/bindings/src/types/dynamics/trajectory.rs:380` | Interpolated typed state at time `t` |
| `Trajectory.position_at()` | `native/bindings/src/types/dynamics/trajectory.rs:386` | Position projection at time `t` |
| `Trajectory.velocity_at()` | `native/bindings/src/types/dynamics/trajectory.rs:393` | Velocity projection at time `t` |
| `Trajectory.initial_state()` | `native/bindings/src/types/dynamics/trajectory.rs:400` | First knot as `PySpacecraftState` |
| `Trajectory.typed_state_at_index()` | `native/bindings/src/types/dynamics/trajectory.rs:406` | Typed state at knot index |
| `Trajectory.final_state()` | `native/bindings/src/types/dynamics/trajectory.rs:412` | Last knot as `PySpacecraftState` |
| `Trajectory.radius()` | `native/bindings/src/types/dynamics/trajectory.rs:418` | Radius magnitude array |
| `Trajectory.speed()` | `native/bindings/src/types/dynamics/trajectory.rs:429` | Speed magnitude array |
| `Trajectory.specific_energy()` | `native/bindings/src/types/dynamics/trajectory.rs:440` | Specific energy array (requires `mu`) |
| `Trajectory.angular_momentum()` | `native/bindings/src/types/dynamics/trajectory.rs:460` | `(n, 3)` angular momentum vectors |
| `Trajectory.angular_momentum_magnitude()` | `native/bindings/src/types/dynamics/trajectory.rs:476` | Angular momentum magnitude array |
| `Trajectory.with_epoch()` | `native/bindings/src/types/dynamics/trajectory.rs:498` | New trajectory with updated epoch |
| `Trajectory.with_central_body()` | `native/bindings/src/types/dynamics/trajectory.rs:505` | New trajectory with updated origin |
| `Trajectory.with_cr3bp_bodies()` | `native/bindings/src/types/dynamics/trajectory.rs:514` | Set CR3BP system bodies on frame origin |
| `Trajectory.to_frame()` | `native/bindings/src/types/dynamics/trajectory.rs:539` | Convert to target frame with optional scaling |
| `Trajectory.dimensionalize()` | `native/bindings/src/types/dynamics/trajectory.rs:568` | CR3BP nondim to dimensional |
| `Trajectory.to_heliocentric()` | `native/bindings/src/types/dynamics/trajectory.rs:575` | Shift origin to Sun |
| `Trajectory.sample_at()` | `native/bindings/src/types/dynamics/trajectory.rs:592` | Interpolate at target times |
| `Trajectory.resample_at()` | `native/bindings/src/types/dynamics/trajectory.rs:606` | Alias for `sample_at` |
| `Trajectory.resample()` | `native/bindings/src/types/dynamics/trajectory.rs:613` | Uniform resample to `num_points` |
| `Trajectory.window()` | `native/bindings/src/types/dynamics/trajectory.rs:632` | Extract inclusive knot window |
| `Trajectory.slice()` | `native/bindings/src/types/dynamics/trajectory.rs:638` | Alias for `window` |
| `PyFrame.body_j2000()` | `native/bindings/src/types/dynamics/trajectory.rs:696` | Body-centered J2000 frame |
| `PyFrame.sun_eclipj2000()` | `native/bindings/src/types/dynamics/trajectory.rs:704` | Sun-centered ecliptic J2000 frame |
| `PyFrame.cr3bp_synodic()` | `native/bindings/src/types/dynamics/trajectory.rs:712` | CR3BP synodic rotating frame |
| `PyFrame.body_fixed()` | `native/bindings/src/types/dynamics/trajectory.rs:720` | Body-centered body-fixed frame |
| `PyFrame.sun_j2000()` | `native/bindings/src/types/dynamics/trajectory.rs:728` | Sun-centered J2000 frame |
| `PyFrame.body_orbital_rotating()` | `native/bindings/src/types/dynamics/trajectory.rs:736` | Body-Sun synodic rotating frame |
| `PyFrame.lvlh()` | `native/bindings/src/types/dynamics/trajectory.rs:744` | LVLH local orbital frame |
| `PyFrame.vnb()` | `native/bindings/src/types/dynamics/trajectory.rs:752` | VNB local orbital frame |
| `PyFrame.rtn()` | `native/bindings/src/types/dynamics/trajectory.rs:760` | RTN local orbital frame |

## Python API

### Source Files

- `python/src/leibniz/api/analysis/results.py` — higher-level result wrappers

### Classes & Methods
| Class.method | Location | Description |
|--------------|----------|-------------|
| `MGAPropagation.__init__()` | `python/src/leibniz/api/analysis/results.py:634` | Wraps native MGA propagation result |
| `MGAPropagation.trajectory` | `python/src/leibniz/api/analysis/results.py:638` | Forwards nested `Trajectory` payload |
| `MGAPropagation.body_ephemeris` | `python/src/leibniz/api/analysis/results.py:642` | Dict of body name to `Trajectory` |
| `MGAPropagation.sequence` | `python/src/leibniz/api/analysis/results.py:646` | Flyby body sequence |
| `MGAPropagation.launch_epoch` | `python/src/leibniz/api/analysis/results.py:650` | Launch epoch ET |
| `MGAPropagation.total_tof_days` | `python/src/leibniz/api/analysis/results.py:654` | Total time of flight in days |
| `MGAPropagation.model_dump()` | `python/src/leibniz/api/analysis/results.py:657` | Serialize to dict via native `to_dict()` |

## Validation Rules

- Times must be strictly increasing and non-empty.
- `states_flat` length must equal `n_points * dim`.
- `derivatives_flat` (if present) must match `states_flat` length.
- Fixed layouts (`Translational6`, `TranslationalMass7`, `Variational42`, `Hamiltonian6`) must agree with `dim`.
- `Arbitrary` layout is rejected by the public constructor (`new`); only `new_internal` permits it.
- Public Python constructor requires explicit `state_layout` for 6D states (ambiguous between `translational6` and `hamiltonian6`).
- `state_at()` rejects out-of-bounds times; `sample_at()` clamps to boundary state.
- Frame conversion rejects `Variational42`, `Hamiltonian6`, and `Arbitrary` layouts.
- `dimensionalize()` requires nondimensional units and synodic frame.

## Cross-References

- `current/analysis.md` - access and coverage consumers of trajectory state

- `native/core/src/analysis/access/provider.rs:36` — `StateProvider` trait definition
- `native/core/src/analysis/access/provider.rs:189` — `impl StateProvider for Trajectory`; normalizes to J2000 6-element translational state
- `native/core/src/dynamics/dynamics/context.rs` — `StateLayout`, `UnitSystem`, `Cr3bpScaling` definitions
- `native/core/src/environment/frames/mod.rs` — `Frame`, `FrameOrigin`, `FrameAxes` types
- `native/core/src/mission/spacecraft.rs` — `SpacecraftState`, `FrameSpec`, `TimeTag`
- `native/core/src/math/numerics/interpolation.rs` — `hermite_resample_matrix`, `resample_matrix`
