# Attitude — Current State

## Overview

The attitude component provides the M0 ADCS foundations: the canonical
quaternion module (the single frozen convention home for the whole codebase),
the deterministic seeded RNG for future sensor-noise substreams, and the
validated hardware/sensor specification types (`AttitudeSubsystem` and its
actuator/sensor specs) attached to `Spacecraft` via `Spacecraft::with_attitude`.
Everything here is native-core domain code: no serde, no PyO3, no bindings.

Consumers: M1 rigid-body dynamics (documented in the
[Rigid-Body Attitude Dynamics (M1)](#rigid-body-attitude-dynamics-m1) section
below) consume `MassProperties` and the quaternion kinematics; M5 sensor
models will consume the sensor specs and `SeededRng::substream` per-sensor
noise streams.

## FROZEN Conventions

These conventions are frozen for the ADCS/RPO program; violations are defects.

- **Quaternion**: scalar-first Hamilton `q = [qw, qx, qy, qz]`, representing
  the BODY -> INERTIAL rotation: `v_I = C_BI(q) v_B`.
- **Kinematics**: `q̇ = ½ q ⊗ (0, ω_B)` with `ω_B` the body angular rate in
  rad/s (`quat_kinematics`).
- **Single quaternion home**: `native/core/src/math/numerics/quaternion.rs` is
  the one quaternion implementation for the entire codebase. Do not introduce
  parallel quaternion types or alternate sign/ordering conventions. `nalgebra`
  is used only as a test oracle, never in the implementation.
- **Units**: rotational quantities are SI throughout — kg·m² (inertia), N·m
  (torque), N·m·s (momentum), A·m² (magnetic dipole), T (magnetic field), rad
  and rad/s (angles and rates), meters (body-frame lever arms / offsets). The
  one deliberate exception is `OrbitKnowledgeSpec`, whose sigmas are
  translational and follow the frozen program convention of km and km/s.
- **Determinism**: `SeededRng` output streams are part of the public contract
  and are bit-frozen by regression tests (seed whitening via splitmix64,
  substream naming via FNV-1a — no platform-dependent hashing). The
  optimization RNG at `native/core/src/math/optimization/rng.rs` is a separate
  bit-frozen xorshift64 instance and must never be merged with this one.

## Native Core

### Source Files

- `native/core/src/math/numerics/quaternion.rs` — canonical quaternion module
- `native/core/src/math/rng.rs` — deterministic seeded RNG with named substreams
- `native/core/src/mission/attitude.rs` — hardware/sensor spec home
  (`AttitudeSubsystem` and component specs)

### Public Types
| Type | Location | Description |
|------|----------|-------------|
| `Quat` | `native/core/src/math/numerics/quaternion.rs:28` | Type alias `[f64; 4]`: scalar-first Hamilton `[qw, qx, qy, qz]`, body-to-inertial |
| `QUAT_IDENTITY` | `native/core/src/math/numerics/quaternion.rs:31` | Identity quaternion constant `[1, 0, 0, 0]` |
| `SeededRng` | `native/core/src/math/rng.rs:40` | splitmix64-whitened xorshift64 RNG with Box–Muller Gaussian and pair caching |
| `MassProperties` | `native/core/src/mission/attitude.rs:135` | Body-frame inertia tensor (kg·m²) + CoM offset (m); SPD + triangle-inequality validated |
| `ReactionWheelSpec` | `native/core/src/mission/attitude.rs:227` | Reaction wheel: unit spin axis, max torque (N·m), max momentum (N·m·s), rotor inertia (kg·m²) |
| `CmgSpec` | `native/core/src/mission/attitude.rs:293` | Single-gimbal CMG: orthogonal gimbal/wheel axes, rotor momentum (N·m·s), gimbal rate/limits (rad/s, rad) |
| `MagnetorquerSpec` | `native/core/src/mission/attitude.rs:380` | Magnetorquer: unit dipole axis, max dipole (A·m²) |
| `GyroSpec` | `native/core/src/mission/attitude.rs:428` | Rate gyro: sample rate (Hz), ARW (rad/√s), RRW ((rad/s)/√s), bias sigma (rad/s), optional misalignment matrix |
| `StarTrackerSpec` | `native/core/src/mission/attitude.rs:510` | Star tracker: mounting quaternion `q_bs` (sensor-to-body, scalar-first), cross/roll sigmas (rad), sun/earth exclusion (rad), max rate (rad/s) |
| `MagnetometerSpec` | `native/core/src/mission/attitude.rs:611` | Magnetometer: noise sigma (T), body-frame bias (T), optional misalignment matrix |
| `SunSensorSpec` | `native/core/src/mission/attitude.rs:675` | Sun sensor: unit boresight, FOV half-angle in (0, π] rad, noise sigma (rad) |
| `OrbitKnowledgeSpec` | `native/core/src/mission/attitude.rs:744` | Enum: `Truth` or `GpsNoise { position_sigma_km, velocity_sigma_km_s }` (km, km/s) |
| `AttitudeSubsystem` | `native/core/src/mission/attitude.rs:779` | Full attitude config: mass properties, actuators, disturbance params (residual dipole A·m², CP offsets m), sensors, orbit knowledge |

### Public API
| Function / Method | Location | Description |
|--------------------|----------|-------------|
| `quat_mul` | `native/core/src/math/numerics/quaternion.rs:38` | Hamilton product `a ⊗ b` (F2->F1 composed with F1->F0 gives F2->F0) |
| `quat_conj` | `native/core/src/math/numerics/quaternion.rs:51` | Conjugate (inverse for unit quaternions) |
| `quat_norm` | `native/core/src/math/numerics/quaternion.rs:57` | Euclidean 4-norm |
| `quat_normalize` | `native/core/src/math/numerics/quaternion.rs:64` | Unit-normalize; `None` if norm ≤ 1e-15 or non-finite |
| `quat_canonicalize` | `native/core/src/math/numerics/quaternion.rs:77` | Flip sign so `qw >= 0` (`q` and `-q` encode the same rotation) |
| `quat_to_dcm` | `native/core/src/math/numerics/quaternion.rs:90` | `C_BI(q)` such that `v_I = C_BI(q) v_B` |
| `quat_from_dcm` | `native/core/src/math/numerics/quaternion.rs:130` | Shepperd's method; validates orthonormality and det = +1 within 1e-9 |
| `quat_rotate` | `native/core/src/math/numerics/quaternion.rs:214` | Body -> inertial: `v_I = C_BI(q) v_B` |
| `quat_rotate_inv` | `native/core/src/math/numerics/quaternion.rs:220` | Inertial -> body: `v_B = C_BI(q)ᵀ v_I` |
| `quat_kinematics` | `native/core/src/math/numerics/quaternion.rs:230` | `q̇ = ½ q ⊗ (0, ω_B)`; does not normalize |
| `quat_from_axis_angle` | `native/core/src/math/numerics/quaternion.rs:240` | `[cos(a/2), sin(a/2)·axis]`; axis normalized internally |
| `quat_error` | `native/core/src/math/numerics/quaternion.rs:262` | Attitude error `dq = q_ref⁻¹ ⊗ q`, canonicalized (used by pointing metrics and later the MEKF) |
| `quat_angle` | `native/core/src/math/numerics/quaternion.rs:272` | Rotation angle in [0, π] via `2 atan2(‖vec‖, abs(qw))` (robust near identity) |
| `quat_rotation_vector` | `native/core/src/math/numerics/quaternion.rs:282` | Rotation vector `φ = θ·axis` (rad); small-angle branch below `sin(θ/2) < 1e-12` |
| `splitmix64` | `native/core/src/math/rng.rs:18` | One splitmix64 mixing step (seed whitening) |
| `fnv1a64` | `native/core/src/math/rng.rs:29` | FNV-1a 64-bit hash over UTF-8 bytes (stable substream naming) |
| `SeededRng::new` | `native/core/src/math/rng.rs:51` | Construct from explicit seed (splitmix64-whitened; zero state remapped) |
| `SeededRng::substream` | `native/core/src/math/rng.rs:68` | Named substream: `new(master_seed ^ fnv1a64(name))` — per-sensor streams from M5 on |
| `SeededRng::next_u64` | `native/core/src/math/rng.rs:73` | Raw xorshift64 step (bit-frozen stream) |
| `SeededRng::uniform` | `native/core/src/math/rng.rs:83` | Uniform in [0, 1) (53-bit mantissa) |
| `SeededRng::uniform_range` | `native/core/src/math/rng.rs:88` | Uniform in [lo, hi) |
| `SeededRng::gaussian` | `native/core/src/math/rng.rs:98` | Box–Muller standard normal; frozen draw order (2 uniforms per pair, sin cached) |
| `SeededRng::gaussian_scaled` | `native/core/src/math/rng.rs:111` | `sigma * gaussian()` |
| `MassProperties::new` | `native/core/src/mission/attitude.rs:141` | Construct and validate mass properties |
| `MassProperties::validate` | `native/core/src/mission/attitude.rs:166` | Finite, symmetric, SPD, triangle inequality; finite CoM offset |
| `MassProperties::inertia_b_kg_m2` | `native/core/src/mission/attitude.rs:210` | Getter: body-frame inertia tensor, kg·m² |
| `MassProperties::com_offset_b_m` | `native/core/src/mission/attitude.rs:215` | Getter: CoM offset from body origin, m |
| `MassProperties::principal_moments_kg_m2` | `native/core/src/mission/attitude.rs:220` | Sorted principal moments (symmetrized eigen-decomposition), kg·m² |
| `ReactionWheelSpec::new` / `validate` | `native/core/src/mission/attitude.rs:236` / `:254` | Construct/validate wheel (unit axis; positive torque/momentum/inertia) |
| `ReactionWheelSpec` getters | `native/core/src/mission/attitude.rs:266`-`:283` | `name`, `spin_axis_b`, `max_torque_nm`, `max_momentum_nms`, `rotor_inertia_kg_m2` |
| `CmgSpec::new` / `validate` | `native/core/src/mission/attitude.rs:303` / `:323` | Construct/validate CMG (unit axes, orthogonality, positive momentum/rate, ordered limits) |
| `CmgSpec` getters | `native/core/src/mission/attitude.rs:350`-`:373` | `name`, `gimbal_axis_b`, `wheel_axis_b_at_zero`, `rotor_momentum_nms`, `max_gimbal_rate_rad_s`, `gimbal_limits_rad` |
| `MagnetorquerSpec::new` / `validate` | `native/core/src/mission/attitude.rs:387` / `:401` | Construct/validate torquer (unit axis, positive dipole) |
| `MagnetorquerSpec` getters | `native/core/src/mission/attitude.rs:408`-`:417` | `name`, `axis_b`, `max_dipole_a_m2` |
| `GyroSpec::new` / `validate` | `native/core/src/mission/attitude.rs:438` / `:458` | Construct/validate gyro (positive rate, non-negative densities, nonsingular misalignment) |
| `GyroSpec` getters | `native/core/src/mission/attitude.rs:476`-`:499` | `name`, `sample_rate_hz`, `arw_rad_per_sqrt_s`, `rrw_rad_per_s_per_sqrt_s`, `initial_bias_sigma_rad_s`, `misalignment` |
| `StarTrackerSpec::new` / `validate` | `native/core/src/mission/attitude.rs:523` / `:547` | Construct/validate tracker (unit `q_bs`, non-negative sigmas, exclusion angles in [0, π], positive max rate) |
| `StarTrackerSpec` getters | `native/core/src/mission/attitude.rs:574`-`:604` | `name`, `sample_rate_hz`, `q_bs`, `sigma_cross_rad`, `sigma_roll_rad`, `sun_exclusion_rad`, `earth_exclusion_rad`, `max_rate_rad_s` |
| `MagnetometerSpec::new` / `validate` | `native/core/src/mission/attitude.rs:620` / `:638` | Construct/validate magnetometer (non-negative sigma, finite bias, nonsingular misalignment) |
| `MagnetometerSpec` getters | `native/core/src/mission/attitude.rs:649`-`:668` | `name`, `sample_rate_hz`, `sigma_t`, `bias_b_t`, `misalignment` |
| `SunSensorSpec::new` / `validate` | `native/core/src/mission/attitude.rs:684` / `:702` | Construct/validate sun sensor (unit boresight, FOV in (0, π], non-negative sigma) |
| `SunSensorSpec` getters | `native/core/src/mission/attitude.rs:718`-`:735` | `name`, `sample_rate_hz`, `boresight_b`, `fov_half_angle_rad`, `sigma_rad` |
| `OrbitKnowledgeSpec::validate` | `native/core/src/mission/attitude.rs:755` | `Truth` always valid; `GpsNoise` sigmas finite non-negative |
| `AttitudeSubsystem::new` | `native/core/src/mission/attitude.rs:795` | Construct from `MassProperties` with empty actuator/sensor sets |
| `AttitudeSubsystem::with_reaction_wheels` | `native/core/src/mission/attitude.rs:812` | Builder: attach reaction wheels; revalidates |
| `AttitudeSubsystem::with_cmgs` | `native/core/src/mission/attitude.rs:821` | Builder: attach CMGs; revalidates |
| `AttitudeSubsystem::with_magnetorquers` | `native/core/src/mission/attitude.rs:827` | Builder: attach magnetorquers; revalidates |
| `AttitudeSubsystem::with_residual_dipole` | `native/core/src/mission/attitude.rs:837` | Builder: residual body dipole, A·m² |
| `AttitudeSubsystem::with_cp_offsets` | `native/core/src/mission/attitude.rs:844` | Builder: aero and SRP center-of-pressure offsets, m |
| `AttitudeSubsystem::with_gyros` | `native/core/src/mission/attitude.rs:851` | Builder: attach gyros; revalidates |
| `AttitudeSubsystem::with_star_trackers` | `native/core/src/mission/attitude.rs:857` | Builder: attach star trackers; revalidates |
| `AttitudeSubsystem::with_magnetometers` | `native/core/src/mission/attitude.rs:866` | Builder: attach magnetometers; revalidates |
| `AttitudeSubsystem::with_sun_sensors` | `native/core/src/mission/attitude.rs:875` | Builder: attach sun sensors; revalidates |
| `AttitudeSubsystem::with_orbit_knowledge` | `native/core/src/mission/attitude.rs:881` | Builder: set orbit knowledge model |
| `AttitudeSubsystem::validate` | `native/core/src/mission/attitude.rs:890` | Delegates to every child spec; per-category unique names; finite disturbance vectors |
| `AttitudeSubsystem` getters | `native/core/src/mission/attitude.rs:942`-`:989` | `mass_properties`, `reaction_wheels`, `cmgs`, `magnetorquers`, `residual_dipole_b_a_m2`, `cp_offset_aero_b_m`, `cp_offset_srp_b_m`, `gyros`, `star_trackers`, `magnetometers`, `sun_sensors`, `orbit_knowledge` |

## Validation Rules

- `quat_from_dcm`: matrix must be finite, orthonormal within `1e-9`, and a
  proper rotation (`det = +1` within `1e-9`); result canonicalized and
  normalized (`native/core/src/math/numerics/quaternion.rs:130`)
- `quat_normalize`: `None` for norm ≤ `1e-15` or non-finite
  (`native/core/src/math/numerics/quaternion.rs:64`)
- `quat_from_axis_angle`: rejects zero/non-finite axis and non-finite angle
  (`native/core/src/math/numerics/quaternion.rs:240`)
- `SeededRng` streams are bit-frozen: any change to constants or draw order is
  a breaking change to replay determinism, enforced by bit-exact regression
  tests (`native/core/src/math/rng.rs:156`-`:189`)
- `MassProperties`: inertia entries finite; symmetric within `1e-9` relative;
  positive-definite principal moments; triangle inequality
  `I1 + I2 >= I3 (1 - 1e-9)`; finite CoM offset
  (`native/core/src/mission/attitude.rs:166`)
- Axis vectors (`spin_axis_b`, `gimbal_axis_b`, `wheel_axis_b_at_zero`,
  `axis_b`, `boresight_b`): finite unit vectors within `1e-9`
  (`native/core/src/mission/attitude.rs:41`)
- CMG gimbal axis ⟂ wheel axis within `1e-9`; gimbal limits finite with
  `min < max` (`native/core/src/mission/attitude.rs:327`, `:335`)
- Star tracker `q_bs`: finite unit quaternion within `1e-9`
  (`native/core/src/mission/attitude.rs:550`); exclusion angles in `[0, π]`
  (`native/core/src/mission/attitude.rs:107`)
- Sun sensor `fov_half_angle_rad` in `(0, π]`
  (`native/core/src/mission/attitude.rs:706`)
- Misalignment matrices: finite with `|det| > 1e-12` (nonsingular); `None`
  means identity (`native/core/src/mission/attitude.rs:91`)
- Names: non-empty (`native/core/src/mission/attitude.rs:32`) and unique per
  category within `AttitudeSubsystem` (`native/core/src/mission/attitude.rs:116`);
  duplicates across categories are allowed
- Sample rates finite positive; noise sigmas/densities finite non-negative;
  torque/momentum/inertia/dipole capacities finite positive
- `OrbitKnowledgeSpec::GpsNoise`: sigmas finite non-negative (km, km/s)
  (`native/core/src/mission/attitude.rs:755`)

## Rigid-Body Attitude Dynamics (M1)

### Overview

M1 adds rigid-body attitude propagation at the dynamics layer: the
`StateLayout::RigidBody(RigidBodyLayout)` flat-state layout, the
`dynamics/attitude/` module (state codec, `RigidBodyDynamics` decorator with
quaternion kinematics + Euler EOM, composition entry points, reference orbits,
and the `TorqueModel` architecture with the gravity-gradient built-in), the
public `SpacecraftState::rigid_body` constructor over the previously dead
`attitude`/`angular_rate` fields, and torque diagnostics mirroring the accel
diagnostics channel. `prepare_dynamics` composes rigid-body requests;
`PropagationService` does NOT accept them yet (see Policies). Consumes the M0
types above (`MassProperties`, `quat_kinematics`).

### FROZEN M1 Policies

- **Canonical block order**: `[r(3 km), v(3 km/s)] [m kg] [q(4), ω(3 rad/s)]
  [h_wheels(N, N·m·s)] [δ_gimbals(M, rad)]`. Translational-first keeps
  `state[0..6|7]` byte-identical to the existing translational layouts, so all
  existing perturbations work unchanged on the delegated sub-slice. The
  attitude-only variant (`coupled == false`) drops the translational and mass
  blocks (`[q(4), ω(3)] [h] [δ]`, dim 7 with frozen zero counts); a
  `ReferenceOrbit` then supplies r, v to torque models.
- **Project-on-read quaternion normalization**: the RHS integrates
  `q̇ = ½ q ⊗ (0, ω_B)` on the RAW stored quaternion (norm drift is not
  amplified: `d(q·q)/dt = 0`) and projects a unit quaternion only where a DCM
  is consumed (torque-model snapshots via `normalized_quat`,
  `native/core/src/dynamics/attitude/rigid_body.rs:258`-`:277`). The RHS never
  renormalizes the stored state; segment-boundary renormalization arrives with
  tick segmentation in M3.
- **Composition order — perturbations inside, rigid body outside**:
  translational perturbations compose on the base stack first
  (`compose_dynamics`), then the rigid-body decorator wraps the composed stack
  (`compose_rigid_body`); the decorator itself reports
  `PerturbationTransform::Unsupported`
  (`native/core/src/dynamics/attitude/rigid_body.rs:109`,
  `native/core/src/dynamics/dynamics/service.rs:179`-`:194`).
- **Gravity-gradient units — named no-conversion point**: `mu/r³` with `mu` in
  km³/s² and `r` in km is exactly s⁻², so multiplying the inertia tensor
  (kg·m²) yields N·m directly; there is deliberately NO km/m conversion
  (`native/core/src/dynamics/attitude/torques/gravity_gradient.rs:16`).
- **PropagationService rejects RigidBody**: `PropagationRequest::validate`
  rejects rigid-body initial states early with a clear error
  (`native/core/src/dynamics/propagation/request.rs:356`-`:363`); M1 provides
  rigid-body composition at the dynamics layer only. Tick-driven AOCS
  propagation arrives with the AOCS service milestone. Batch propagation is
  covered transitively (it validates each request). Trajectory frame
  conversion stays closed: `supports_frame_conversion()` is intentionally
  false for RigidBody (`native/core/src/dynamics/trajectory/mod.rs:58`), and
  Lambert transfer trajectory inputs reject rigid-body layouts
  (`native/core/src/dynamics/transfers/request.rs:249`).
- **Wheel/gimbal counts frozen at 0 until M3**: `RigidBodyLayout` reserves the
  blocks, but `RigidBodySpec::validate` and the `RigidBodyDynamics`
  constructors reject `wheel_count > 0 || gimbal_count > 0`
  (`native/core/src/dynamics/attitude/composition.rs:53`,
  `native/core/src/dynamics/attitude/rigid_body.rs:96`).

### Source Files

- `native/core/src/runtime/rigid_body_layout.rs` — `RigidBodyLayout` block
  offsets (the only offset authority besides the state codec)
- `native/core/src/runtime/state_layout.rs` — `StateLayout::RigidBody` variant
- `native/core/src/dynamics/attitude/mod.rs` — module home + frozen-convention
  doc header
- `native/core/src/dynamics/attitude/state.rs` — flat-state codec
  (`RigidBodyState`, zero-copy block readers)
- `native/core/src/dynamics/attitude/rigid_body.rs` — `RigidBodyDynamics`
  decorator (quaternion kinematics + Euler EOM + torque summation)
- `native/core/src/dynamics/attitude/composition.rs` — `RigidBodySpec` +
  composition entry points
- `native/core/src/dynamics/attitude/reference_orbit.rs` — r, v source for
  attitude-only propagation
- `native/core/src/dynamics/attitude/torques/` — `TorqueModel` strategy
  (mirror of `Perturbation`): `mod.rs` (trait + snapshot), `config.rs`,
  `build.rs`, `gravity_gradient.rs`, `diagnostics.rs`
- `native/core/src/mission/spacecraft.rs` — `SpacecraftState::rigid_body`
  constructor + state-vector arms + layout-field validation
- `native/core/src/dynamics/dynamics/request.rs` /
  `native/core/src/dynamics/dynamics/service.rs` — `DynamicsRequest.rigid_body`
  plumbing and `prepare_dynamics` composition
- `native/core/tests/rigid_body_layout_audit.rs` — public-API wildcard-audit
  integration tests (exact accept/reject seams)

### Public Types

| Type | Location | Description |
|------|----------|-------------|
| `StateLayout::RigidBody(RigidBodyLayout)` | `native/core/src/runtime/state_layout.rs:9` | Rigid-body flat-state layout variant; `expected_dim()` delegates to `RigidBodyLayout::dim()` |
| `RigidBodyLayout` | `native/core/src/runtime/rigid_body_layout.rs:8` | `Copy + Eq` block layout `{coupled, has_mass, wheel_count: u8, gimbal_count: u8}` with computed offsets |
| `RigidBodySpec` | `native/core/src/dynamics/attitude/composition.rs:19` | Validated composition input: `MassProperties`, layout, `Vec<TorqueModelConfig>`, optional `ReferenceOrbit` (`*Spec` naming per rules.md) |
| `ReferenceOrbit` | `native/core/src/dynamics/attitude/reference_orbit.rs:17` | Enum `Kepler {mu_km3_s2, r0_km, v0_km_s}` (analytic universal-variable) or `Sampled(Arc<Trajectory>)` — r, v source for attitude-only mode |
| `BodyAttitudeSnapshot` | `native/core/src/dynamics/attitude/torques/mod.rs:25` | Per-RHS truth snapshot for torque models: inertial r (km), v (km/s), unit `q_bi`, body ω (rad/s) |
| `TorqueModel` (trait) | `native/core/src/dynamics/attitude/torques/mod.rs:34` | Strategy for additive body-frame torques (N·m): stable `term_id()` + `torque_b_nm(t, &snapshot, &mut step)`; never panics, `[0.0; 3]` on degenerate inputs |
| `TorqueModelConfig` | `native/core/src/dynamics/attitude/torques/config.rs:5` | Pure-data torque config; M1 variant: `GravityGradient { mu_km3_s2 }` (M2 adds Magnetic/Aero/Srp) |
| `TorqueTermSample` | `native/core/src/dynamics/attitude/torques/diagnostics.rs:8` | One `(term_id, torque_nm)` diagnostics sample; channel names `torque.{term_id}.{index}` |
| `TorqueDiagnostics` | `native/core/src/dynamics/attitude/torques/diagnostics.rs:23` | SoA torque diagnostics (sample-major `values_flat`, decimation policy mirroring accel diagnostics) |

### Public API

| Function / Method | Location | Description |
|--------------------|----------|-------------|
| `RigidBodyLayout::new` | `native/core/src/runtime/rigid_body_layout.rs:19` | Build a layout; rejects `has_mass && !coupled` |
| `RigidBodyLayout` block queries | `native/core/src/runtime/rigid_body_layout.rs:38`-`:97` | `coupled`, `has_mass`, `wheel_count`, `gimbal_count`, `translational_dim`, `dim`, `mass_index`, `quat_offset`, `omega_offset`, `wheel_offset`, `gimbal_offset` |
| `RigidBodySpec::validate` | `native/core/src/dynamics/attitude/composition.rs:35` | Shape checks: children validate; `coupled == reference_orbit.is_none()`; M1 zero wheel/gimbal counts |
| `ReferenceOrbit::validate` | `native/core/src/dynamics/attitude/reference_orbit.rs:31` | Kepler: finite positive mu, finite r0/v0, nonzero `abs(r0)`; Sampled: translational trajectory layout |
| `ReferenceOrbit::state_at` | `native/core/src/dynamics/attitude/reference_orbit.rs:78` | Inertial (r km, v km/s) at propagation time `t` (shared relative-seconds time base) |
| `TorqueModelConfig::validate` | `native/core/src/dynamics/attitude/torques/config.rs:10` | GravityGradient: mu finite and positive |
| `SpacecraftState::rigid_body` | `native/core/src/mission/spacecraft.rs:642` | Public constructor: layout + optional (r, v) km + optional mass + unit `q_bi` + ω + wheel/gimbal vectors; populates the formerly dead `attitude`/`angular_rate` fields |
| `SpacecraftState::from_state_vector` (RigidBody arm) | `native/core/src/mission/spacecraft.rs:757` | Decodes rigid-body flat vectors through the state codec, then full construction validation |
| `SpacecraftState::to_state_vector` (RigidBody arm) | `native/core/src/mission/spacecraft.rs:810` | Encodes the canonical block order bit-exactly (roundtrip invariant) |
| `SpacecraftState::translational_components` (RigidBody arm) | `native/core/src/mission/spacecraft.rs:904` | (r, v) for coupled layouts; clear error for attitude-only states |
| `Trajectory::state_at` / `typed_state_at_index` (RigidBody arm) | `native/core/src/dynamics/trajectory/mod.rs:1185` | Materializes rigid-body `SpacecraftState`s by delegating to `from_state_vector`; element-wise interpolation does NOT renormalize the quaternion block (`:981`) |

### Internal API (crate-private)

| Item | Location | Description |
|------|----------|-------------|
| `RigidBodyState` | `native/core/src/dynamics/attitude/state.rs:17` | Decoded owned view of a rigid-body flat state (the only offset-aware module besides `rigid_body_layout.rs`) |
| `RigidBodyState::decode` / `encode` / `encode_into` | `native/core/src/dynamics/attitude/state.rs:32` / `:63` / `:70` | Structural codec; decode does NOT require unit quaternions (RHS operates on drifting norms) |
| `read_quat` / `read_omega` / `read_wheel_momenta` / `translational_block` / `normalized_quat` | `native/core/src/dynamics/attitude/state.rs:123`-`:158` | Zero-copy hot-path block readers; `normalized_quat` projects on read and errors on degenerate norms |
| `RigidBodyDynamics` | `native/core/src/dynamics/attitude/rigid_body.rs:81` | Decorator over the translational stack: delegates the translational prefix, adds `q̇ = ½ q ⊗ (0, ω)` and `ω̇ = J⁻¹(τ − ω×Jω)` (M1: no internal momentum) |
| `RigidBodyDynamics::coupled` / `attitude_only` | `native/core/src/dynamics/attitude/rigid_body.rs:127` / `:183` | Mode constructors; enforce base layout/frame/units and M1 actuator-free layouts |
| `RigidBodyDynamics::rhs` | `native/core/src/dynamics/attitude/rigid_body.rs:240` | RHS: delegate translational block, quaternion kinematics on raw q, additive torques, Euler equations |
| `TorqueDiagnosticsProvider` impl | `native/core/src/dynamics/attitude/rigid_body.rs:328` | Declares/samples `torque.{term_id}.{index}` channels; fail-soft like accel diagnostics |
| `compose_rigid_body` | `native/core/src/dynamics/attitude/composition.rs:70` | Wraps a composed translational stack in coupled rigid-body dynamics (frozen inside/outside ordering) |
| `build_attitude_only` | `native/core/src/dynamics/attitude/composition.rs:92` | Builds attitude-only dynamics from spec + reference orbit (no translational base) |
| `build_torque_models` | `native/core/src/dynamics/attitude/torques/build.rs:7` | Configs + `MassProperties` → boxed torque models; duplicates allowed (index-disambiguated channels) |
| `GravityGradientTorque` | `native/core/src/dynamics/attitude/torques/gravity_gradient.rs:36` | `τ = 3μ/r³ (û_B × J û_B)` evaluated in the unnormalized `3μ/r⁵ (r_B × J r_B)` form (preserves exact cancellation) |
| `TorqueDiagnosticsProvider` / `collect_torque_diagnostics` | `native/core/src/dynamics/attitude/torques/diagnostics.rs:29` / `:42` | Trajectory-sampled torque diagnostics: deduplicated term ids, even decimation with endpoints, additive duplicate samples |
| `DynamicsRequest.rigid_body` / `with_rigid_body` / `validate_rigid_body` | `native/core/src/dynamics/dynamics/request.rs:78` / `:100` / `:108` | Request plumbing: layout must match spec; no maneuver forces; attitude-only forbids perturbations; coupled requires inertial dimensional bases |
| `prepare_dynamics` (rigid-body arms) | `native/core/src/dynamics/dynamics/service.rs:167`-`:194` | Attitude-only short-circuits to `build_attitude_only`; coupled builds base at `Translational6/Mass7`, composes perturbations inside, wraps rigid body outside |

### Validation Rules (M1 additions)

- `RigidBodyLayout::new`: `has_mass && !coupled` rejected
  (`native/core/src/runtime/rigid_body_layout.rs:19`)
- `SpacecraftState` rigid-body construction: coupled layouts require (and
  attitude-only layouts forbid) `translational_km`; mass presence must match
  the layout mass block; wheel/gimbal vector lengths must match layout counts
  (`native/core/src/mission/spacecraft.rs:642`); attitude quaternion must be
  finite and unit-norm within `1e-9`
  (`RIGID_BODY_QUAT_NORM_TOL`, `native/core/src/mission/spacecraft.rs:28`,
  `:991`); angular rate finite; `FrameSemantics::PhysicalCartesian` required;
  attitude-only states store zero position/velocity
- `RigidBodyState::decode`: vector length must equal `layout.dim()`; unit norm
  NOT required (structural codec)
  (`native/core/src/dynamics/attitude/state.rs:32`)
- `RigidBodySpec::validate`: `layout.coupled()` must equal
  `reference_orbit.is_none()`; wheel/gimbal counts must be 0 in M1; children
  (mass properties, torque configs, reference orbit) validate
  (`native/core/src/dynamics/attitude/composition.rs:35`)
- `RigidBodyDynamics::coupled`: base state layout must be exactly
  `Translational6`/`TranslationalMass7` matching `layout.has_mass()`; base dim
  must equal `layout.translational_dim()`; base frame/units must be inertial
  Cartesian dimensional-km (CR3BP bases rejected)
  (`native/core/src/dynamics/attitude/rigid_body.rs:127`)
- `PropagationRequest::validate`: rigid-body initial states rejected with a
  clear "rigid-body" error before dimension checks
  (`native/core/src/dynamics/propagation/request.rs:356`)
- Lambert transfer trajectory inputs: rigid-body trajectory layouts rejected
  (`native/core/src/dynamics/transfers/request.rs:249`)
- Trajectory: `supports_frame_conversion()` false for RigidBody, so
  `transform_frame` / `to_target_frame` / dimensionalization reject it
  (`native/core/src/dynamics/trajectory/mod.rs:59`)

## Cross-References

- `Spacecraft::with_attitude` / `Spacecraft::attitude` attach this subsystem to
  the spacecraft config: `native/core/src/mission/spacecraft.rs:450`, `:482` —
  see [spacecraft.md](spacecraft.md)
- ADCS analysis metrics consume the frozen quaternion convention:
  [adcs-analysis.md](adcs-analysis.md)
- 3-vector helpers (`dot3`, `norm3`, `normalize3`, `mul_mat3_vec3`,
  `transpose_mul_mat3_vec3`): `native/core/src/math/numerics/math.rs`
- Separate frozen optimization RNG (never merge):
  `native/core/src/math/optimization/rng.rs`
- Dynamics architecture the M1 decorator composes into (`DynamicsModel`,
  `Perturbation`, `compose_dynamics`, `prepare_dynamics`,
  `AccelDiagnosticsProvider` — `TorqueModel`/`TorqueDiagnosticsProvider` are
  their rotational mirrors): [dynamics.md](dynamics.md)
- Trajectory storage/materialization of rigid-body states and the
  frame-conversion policy: [trajectory.md](trajectory.md); propagation
  request/service boundary that rejects RigidBody in M1:
  [propagation.md](propagation.md)
- Validation coverage: `validation/VALIDATION_MATRIX.md`, sections
  "ADCS Foundations (M0) Native Cases" and
  "Rigid-Body Attitude Dynamics (M1) Native Cases"; public-API audit tests:
  `native/core/tests/rigid_body_layout_audit.rs`
- Forward references: M2 environmental torques (Magnetic/Aero/Srp
  `TorqueModelConfig` variants); M3 actuator dynamics (wheel/gimbal state
  blocks unfrozen, ZOH tick segmentation + boundary quaternion
  renormalization); AOCS service milestone lifts the `PropagationService`
  rigid-body rejection; M5 sensor models (consume sensor specs and
  `SeededRng::substream`); M12 external attitude baselines
