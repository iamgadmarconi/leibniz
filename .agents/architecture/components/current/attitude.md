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
below) consume `MassProperties` and the quaternion kinematics; the M4–M6
closed-loop ADCS stack (`native/core/src/adcs`, documented in
[adcs.md](adcs.md)) consumes the hardware specs, the quaternion home, and
the [M4 closed-loop command seams](#closed-loop-command-seams-m4) below; the
M5 sensor models consume the sensor specs and `SeededRng::substream`
per-sensor noise streams; the M6 truth-side additions (live CMG gimbal
states, coupled RCS force/mass coupling) are documented in the
[CMG, Coupled RCS, and Live Gimbal States (M6)](#cmg-coupled-rcs-and-live-gimbal-states-m6)
section below.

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
| `MassProperties` | `native/core/src/mission/attitude.rs:135` | Body-frame inertia tensor (kg·m²) + CoM offset (m); SPD + triangle-inequality validated. FROZEN (M3): the inertia is the TOTAL spacecraft inertia including wheel rotors — the EOM subtracts the rotor axial dyads to form `J_eff` |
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
| `quat_slerp` | `native/core/src/math/numerics/quaternion.rs:309` | Shortest-arc spherical linear interpolation (M8 addition): `b` negated when `dot(a, b) < 0` so the arc never crosses the antipode; `u` finite in [0, 1]; inputs normalized (validation error on degenerate input), output unit-norm; nlerp limit when `dot > 1 − 1e-12` |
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
diagnostics channel. `prepare_dynamics` composes rigid-body requests; since
M3 `PropagationService` accepts COUPLED rigid-body requests carrying a
`RigidBodySpec` (see the updated Policies bullet and
[propagation.md](propagation.md)). Consumes the M0 types above
(`MassProperties`, `quat_kinematics`).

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
  is consumed (torque-model/actuator snapshots via `normalized_quat`,
  `native/core/src/dynamics/attitude/rigid_body.rs:396`, `:432`). The RHS
  never renormalizes the stored state; the M3 propagation service
  renormalizes the flat handoff state between ZOH command segments (see the
  [Actuators and ZOH Commands (M3)](#actuators-and-zoh-commands-m3) section
  and [propagation.md](propagation.md)).
- **Composition order — perturbations inside, rigid body outside**:
  translational perturbations compose on the base stack first
  (`compose_dynamics`), then the rigid-body decorator wraps the composed stack
  (`compose_rigid_body`); the decorator itself reports
  `PerturbationTransform::Unsupported`
  (`native/core/src/dynamics/attitude/rigid_body.rs:156`,
  `native/core/src/dynamics/dynamics/service.rs:155`-`:207`).
- **Gravity-gradient units — named no-conversion point**: `mu/r³` with `mu` in
  km³/s² and `r` in km is exactly s⁻², so multiplying the inertia tensor
  (kg·m²) yields N·m directly; there is deliberately NO km/m conversion
  (`native/core/src/dynamics/attitude/torques/gravity_gradient.rs:16`).
- **PropagationService rigid-body policy (M1 rejection lifted by M3)**: M3
  opens `PropagationService` to COUPLED rigid-body requests carrying a
  `RigidBodySpec` (attached via `PropagationRequest::with_rigid_body`); a
  rigid-body initial state WITHOUT an attached spec is still rejected with a
  clear error, attitude-only layouts still propagate at the dynamics layer
  only, and rigid-body requests must be maneuver-free
  (`native/core/src/dynamics/propagation/request.rs:567`-`:640` — see
  [propagation.md](propagation.md)). Batch propagation is covered
  transitively (it validates each request). Trajectory frame conversion
  stays closed: `supports_frame_conversion()` is intentionally false for
  RigidBody (`native/core/src/dynamics/trajectory/mod.rs:63`), and Lambert
  transfer trajectory inputs reject rigid-body layouts
  (`native/core/src/dynamics/transfers/request.rs:254`).
- **Wheel counts unfrozen by M3; gimbal counts unfrozen by M6**:
  `RigidBodyLayout` wheel blocks are live dynamic states when the spec's
  actuator suite declares the same number of reaction wheels
  (`native/core/src/dynamics/attitude/composition.rs:72`-`:83`,
  `native/core/src/dynamics/attitude/rigid_body.rs:136`); since M6 the
  gimbal blocks are live too, under the same count-agreement rule — the
  layout `gimbal_count` must equal the actuator suite's CMG count (0
  without a suite), both counts named on mismatch
  (`native/core/src/dynamics/attitude/composition.rs:63`-`:71`,
  `native/core/src/dynamics/attitude/rigid_body.rs:128`). The canonical
  flat block order is unchanged (gimbal angles were always the last block).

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
  `build.rs`, `gravity_gradient.rs`, `diagnostics.rs` (M2 adds `magnetic.rs`,
  `aero.rs`, `srp.rs`, `tests_m2.rs` — see the
  [Environmental Torques (M2)](#environmental-torques-m2) section)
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
| `RigidBodySpec` | `native/core/src/dynamics/attitude/composition.rs:23` | Validated composition input: `MassProperties`, layout, `Vec<TorqueModelConfig>`, optional `ReferenceOrbit`, optional M3 `ActuatorSuiteSpec` (`*Spec` naming per rules.md) |
| `ReferenceOrbit` | `native/core/src/dynamics/attitude/reference_orbit.rs:30` | Enum `Kepler {mu_km3_s2, r0_km, v0_km_s}` (analytic universal-variable) or `Sampled(Arc<Trajectory>)` — r, v source for attitude-only mode |
| `BodyAttitudeSnapshot` | `native/core/src/dynamics/attitude/torques/mod.rs:34` | Per-RHS truth snapshot for torque models: inertial r (km), v (km/s), unit `q_bi`, body ω (rad/s) |
| `TorqueModel` (trait) | `native/core/src/dynamics/attitude/torques/mod.rs:43` | Strategy for additive body-frame torques (N·m): stable `term_id()` + `torque_b_nm(t, &snapshot, &mut step)`; never panics, `[0.0; 3]` on degenerate inputs |
| `TorqueModelConfig` | `native/core/src/dynamics/attitude/torques/config.rs:17` | Pure-data torque config; variants `GravityGradient { mu_km3_s2 }` (M1) plus `Magnetic`/`Aero`/`Srp` (M2 — see the [Environmental Torques (M2)](#environmental-torques-m2) section) |
| `TorqueTermSample` | `native/core/src/dynamics/attitude/torques/diagnostics.rs:8` | One `(term_id, torque_nm)` diagnostics sample; channel names `torque.{term_id}.{index}` |
| `TorqueDiagnostics` | `native/core/src/dynamics/attitude/torques/diagnostics.rs:23` | SoA torque diagnostics (sample-major `values_flat`, decimation policy mirroring accel diagnostics) |

### Public API

| Function / Method | Location | Description |
|--------------------|----------|-------------|
| `RigidBodyLayout::new` | `native/core/src/runtime/rigid_body_layout.rs:19` | Build a layout; rejects `has_mass && !coupled` |
| `RigidBodyLayout` block queries | `native/core/src/runtime/rigid_body_layout.rs:38`-`:97` | `coupled`, `has_mass`, `wheel_count`, `gimbal_count`, `translational_dim`, `dim`, `mass_index`, `quat_offset`, `omega_offset`, `wheel_offset`, `gimbal_offset` |
| `RigidBodySpec::validate` | `native/core/src/dynamics/attitude/composition.rs:75` | Shape checks: children validate; `coupled == reference_orbit.is_none()`; M3: layout/suite wheel-count agreement; M6: layout gimbal count must equal the suite's CMG count (both counts named) |
| `ReferenceOrbit::validate` | `native/core/src/dynamics/attitude/reference_orbit.rs:54` | Kepler: finite positive mu, finite r0/v0, nonzero `abs(r0)`; Sampled: translational trajectory layout |
| `ReferenceOrbit::state_at` | `native/core/src/dynamics/attitude/reference_orbit.rs:159` | Inertial (r km, v km/s) at propagation time `t` (shared relative-seconds time base) |
| `TorqueModelConfig::validate` | `native/core/src/dynamics/attitude/torques/config.rs:50` | GravityGradient: mu finite and positive (M2 arms documented in the M2 section) |
| `SpacecraftState::rigid_body` | `native/core/src/mission/spacecraft.rs:1022` | Public constructor: layout + optional (r, v) km + optional mass + unit `q_bi` + ω + wheel/gimbal vectors; populates the formerly dead `attitude`/`angular_rate` fields |
| `SpacecraftState::from_state_vector` (RigidBody arm) | `native/core/src/mission/spacecraft.rs:1096` | Decodes rigid-body flat vectors through the state codec, then full construction validation |
| `SpacecraftState::to_state_vector` (RigidBody arm) | `native/core/src/mission/spacecraft.rs:1160` | Encodes the canonical block order bit-exactly (roundtrip invariant) |
| `SpacecraftState::translational_components` (RigidBody arm) | `native/core/src/mission/spacecraft.rs:1279` | (r, v) for coupled layouts; clear error for attitude-only states |
| `Trajectory::state_at` / `typed_state_at_index` (RigidBody arm) | `native/core/src/dynamics/trajectory/mod.rs:253` / `:237` | Materializes rigid-body `SpacecraftState`s by delegating to `from_state_vector`; since M3, point queries and `sample_at` renormalize interpolated rigid-body quaternion blocks (`native/core/src/dynamics/trajectory/mod.rs:1024`, `:1210`, `:1232`) |

### Internal API (crate-private)

| Item | Location | Description |
|------|----------|-------------|
| `RigidBodyState` | `native/core/src/dynamics/attitude/state.rs:17` | Decoded owned view of a rigid-body flat state (the only offset-aware module besides `rigid_body_layout.rs`) |
| `RigidBodyState::decode` / `encode` / `encode_into` | `native/core/src/dynamics/attitude/state.rs:32` / `:63` / `:70` | Structural codec; decode does NOT require unit quaternions (RHS operates on drifting norms) |
| `read_quat` / `read_omega` / `read_wheel_momenta` / `read_gimbal_angles` / `translational_block` / `normalized_quat` | `native/core/src/dynamics/attitude/state.rs:123`-`:171` | Zero-copy hot-path block readers (`read_gimbal_angles` `:146` is the M6 gimbal-block reader); `normalized_quat` projects on read and errors on degenerate norms |
| `RigidBodyDynamics` | `native/core/src/dynamics/attitude/rigid_body.rs:88` | Decorator over the translational stack: delegates the translational prefix, adds `q̇ = ½ q ⊗ (0, ω)` and the Euler equations; the actuator-free path is the bit-exact M1 EOM `ω̇ = J⁻¹(τ − ω×Jω)`, the M3 actuated path adds internal wheel momentum, the M6 path adds CMG gimbal states and coupled RCS (see the M3/M6 sections) |
| `RigidBodyDynamics::coupled` / `attitude_only` | `native/core/src/dynamics/attitude/rigid_body.rs:203` / `:265` | Mode constructors; enforce base layout/frame/units and layout/suite wheel- and CMG-count agreement; M3 adds `actuators` and `commands` parameters; M6 `coupled` adds the coupled-RCS-requires-`has_mass` rule |
| `RigidBodyDynamics::rhs` | `native/core/src/dynamics/attitude/rigid_body.rs:346` | RHS: delegate translational block, quaternion kinematics on raw q, additive torques, Euler equations (M1 path `:382`-`:416`, M3/M6 actuated path `:418`-`:524` incl. the M6 RCS coupling block `:476`-`:501`) |
| `TorqueDiagnosticsProvider` impl | `native/core/src/dynamics/attitude/rigid_body.rs` | Returns fallible owned `torque.{term_id}.{index}` term batches; any state, orbit, environment, or component failure aborts the batch |
| `compose_rigid_body` | `native/core/src/dynamics/attitude/composition.rs:142` | Wraps a composed translational stack in coupled rigid-body dynamics (frozen inside/outside ordering); M2 threads an `Option<&dyn ProviderWorldQuery>` through to the torque registry; M3 adds the optional `Arc<dyn ActuatorCommandSource>`; since M6 a thin boxing wrapper over `build_coupled_rigid_body` |
| `build_attitude_only` | `native/core/src/dynamics/attitude/composition.rs:192` | Builds attitude-only dynamics from spec + reference orbit (no translational base); M2 threads the same optional environment; M3 adds the optional command source |
| `build_torque_models` | `native/core/src/dynamics/attitude/torques/build.rs` | Configs + `MassProperties` + the resolved provider-world facet → boxed torque models; duplicates allowed (index-disambiguated channels). Unified execution supplies exact providers for Aero, Magnetic, and Srp; only direct internal fallback construction may omit them |
| `GravityGradientTorque` | `native/core/src/dynamics/attitude/torques/gravity_gradient.rs:36` | `τ = 3μ/r³ (û_B × J û_B)` evaluated in the unnormalized `3μ/r⁵ (r_B × J r_B)` form (preserves exact cancellation) |
| `TorqueDiagnosticsProvider` / `collect_torque_diagnostics` | `native/core/src/dynamics/attitude/torques/diagnostics.rs` | Fallible atomic torque diagnostics with even endpoint-preserving decimation and exact unique declared/emitted term alignment; an explicit propagation request carries the result through the typed Simulation Run diagnostics channel |
| `DynamicsRequest.rigid_body` / `with_rigid_body` / `validate_rigid_body` | `native/core/src/dynamics/dynamics/request.rs:75` / `:106` / `:121` | Request plumbing: layout must match spec; no maneuver forces; attitude-only forbids perturbations; coupled requires inertial dimensional bases; M3 adds `attitude_commands` (`:84`, `with_attitude_commands` `:113`) requiring a spec with an actuator suite |
| `prepare_dynamics` (rigid-body arms) | `native/core/src/dynamics/dynamics/service.rs:159`-`:207` | Attitude-only short-circuits to `build_attitude_only`; coupled builds base at `Translational6/Mass7`, composes perturbations inside, wraps rigid body outside; M2 passes `environment.as_deref()` into both composition entry points; M3 forwards `attitude_commands` into both |

### Validation Rules (M1 additions)

- `RigidBodyLayout::new`: `has_mass && !coupled` rejected
  (`native/core/src/runtime/rigid_body_layout.rs:19`)
- `SpacecraftState` rigid-body construction: coupled layouts require (and
  attitude-only layouts forbid) `translational_km`; mass presence must match
  the layout mass block; wheel/gimbal vector lengths must match layout counts
  (`native/core/src/mission/spacecraft.rs:987`); attitude quaternion must be
  finite and unit-norm within `1e-9`
  (`RIGID_BODY_QUAT_NORM_TOL`, `native/core/src/mission/spacecraft.rs:36`,
  `:1347`); angular rate finite; `FrameSemantics::PhysicalCartesian` required;
  attitude-only states store zero position/velocity
- `RigidBodyState::decode`: vector length must equal `layout.dim()`; unit norm
  NOT required (structural codec)
  (`native/core/src/dynamics/attitude/state.rs:32`)
- `RigidBodySpec::validate`: `layout.coupled()` must equal
  `reference_orbit.is_none()`; layout wheel count must equal the actuator
  suite's wheel count and layout gimbal count the suite's CMG count (both 0
  without a suite, both counts named on mismatch — the M6 rule that replaced
  the M3 gimbal freeze); children (mass properties, torque configs, actuator
  suite, reference orbit) validate
  (`native/core/src/dynamics/attitude/composition.rs:45`)
- `RigidBodyDynamics::coupled`: base state layout must be exactly
  `Translational6`/`TranslationalMass7` matching `layout.has_mass()`; base dim
  must equal `layout.translational_dim()`; base frame/units must be inertial
  Cartesian dimensional-km (CR3BP bases rejected); M6: a suite with an RCS
  requires `layout.has_mass()`
  (`native/core/src/dynamics/attitude/rigid_body.rs:203`)
- `PropagationRequest::validate`: rigid-body initial states WITHOUT an
  attached `RigidBodySpec` rejected with a clear "rigid-body" error before
  dimension checks; the M3 coupled path is documented in
  [propagation.md](propagation.md)
  (`native/core/src/dynamics/propagation/request.rs:567`)
- Lambert transfer trajectory inputs: rigid-body trajectory layouts rejected
  (`native/core/src/dynamics/transfers/request.rs:254`)
- Trajectory: `supports_frame_conversion()` false for RigidBody, so
  `transform_frame` / `to_target_frame` / dimensionalization reject it
  (`native/core/src/dynamics/trajectory/mod.rs:63`)

## Environmental Torques (M2)

### Overview

M2 fills the M1 `TorqueModel` registry with the three environmental torque
models: magnetic residual-dipole (`term_id "magnetic"`), aerodynamic
cannonball (`"aero"`), and solar-radiation-pressure cannonball (`"srp"`),
alongside the M1 gravity-gradient (`"gravity_gradient"`). The magnetic field
evaluates through the new `environment/magnetics/` single home and SRP
shadowing through the new `environment/eclipse/` single home (both documented
in [environment.md](environment.md)). `build_torque_models` gains a third
parameter — `Option<&dyn ProviderWorldQuery>` — threaded from `prepare_dynamics`
through `compose_rigid_body` / `build_attitude_only`. In unified execution this
is the Provider World derived from the complete rigid-body Environment Demand:
Magnetic consumes central-body metadata, Aero consumes its named body's vector
and rotation providers, and Srp consumes Sun and occulting-body vectors. Srp
hard-fails without its providers; the optional Rust parameter exists for
provider-free specs and explicit direct-construction fallbacks, not to make
runtime provider demand optional.

### FROZEN Conventions Touched

- **Quaternion**: every model maps the inertial force/field into body axes
  with `quat_rotate_inv` on the unit-normalized snapshot `q_bi` (frozen
  scalar-first Hamilton body-to-inertial: `v_B = C_BI(q)ᵀ v_I`).
- **Units**: residual dipole A·m², magnetic field T, CP offsets m, areas m²,
  radii km, atmospheric density kg/m³, torque N·m. Two NAMED unit-conversion
  points:
  1. **km/s → m/s in the aero torque**
     (`native/core/src/dynamics/attitude/torques/aero.rs:136`-`:138`): the
     corotating relative velocity is scaled by `1e3` so the cannonball force
     `-½ρ·c_d·A·|v_rel|·v_rel` comes out in newtons
     (kg/m³ · m² · (m/s)² = N), and meters × newtons is N·m directly.
  2. **SI solar-pressure constant in the SRP torque**
     (`P_SR_N_M2 = 4.56e-6 N/m²`,
     `native/core/src/dynamics/attitude/torques/srp.rs:35`): the SAME physical
     constant as the force path's `P_SR_KM = 4.56e-9 kg/(km·s²)`
     (`native/core/src/dynamics/dynamics/perturbations/srp.rs`), expressed in
     SI because the torque path works in newtons.
  The magnetic torque is a named NO-conversion point: A·m² × T = N·m exactly
  (`native/core/src/dynamics/attitude/torques/magnetic.rs:8`).
- **Registry**: the `build_torque_models` match has NO wildcard arm (a new
  `TorqueModelConfig` variant forces a new arm at compile time); duplicate
  configs are allowed; diagnostics channels stay `torque.{term_id}.{index}`.
- **Aerodynamic evaluation contract**: aero torque consumes the same fallible
  `AtmosphericRelativeFlow` sample as translational drag. Non-finite state,
  provider failure, sub-surface altitude, and singular radius are errors;
  physical vacuum, zero relative flow, and zero CP lever arm remain exact zero
  torque. Other torque models retain their own documented zero/error policy.
- **Single homes**: magnetic field in `environment/magnetics/`, eclipse
  geometry in `environment/eclipse/` (shared bit-identically with the SRP
  force perturbation — the plan M2 mandate that force and torque paths use
  the SAME shadow functions).

### Source Files

- `native/core/src/dynamics/attitude/torques/magnetic.rs` — residual-dipole
  torque `τ = m_res × B_B`
- `native/core/src/dynamics/attitude/torques/aero.rs` — cannonball drag force
  × CP offset (numerically mirrors `perturbations/drag.rs` in SI force units)
- `native/core/src/dynamics/attitude/torques/srp.rs` — cannonball SRP force ×
  CP offset (mirrors `perturbations/srp.rs`, shares `environment/eclipse`)
- `native/core/src/dynamics/attitude/torques/config.rs` — M2
  `TorqueModelConfig` variants + validation
- `native/core/src/dynamics/attitude/torques/build.rs` — registry with the
  environment parameter
- `native/core/src/dynamics/attitude/torques/tests_m2.rs` — cross-model
  integration tests (`#[cfg(test)]`)
- `native/core/src/environment/magnetics/`,
  `native/core/src/environment/eclipse/` — field/shadow single homes
  (documented in [environment.md](environment.md))

### Public Types

| Type | Location | Description |
|------|----------|-------------|
| `TorqueModelConfig::Magnetic` | `native/core/src/dynamics/attitude/torques/config.rs:21` | `residual_dipole_b_a_m2` (A·m², body axes) + `MagneticFieldConfig` (delegated validation) |
| `TorqueModelConfig::Aero` | `native/core/src/dynamics/attitude/torques/config.rs` | atmosphere-bearing `BodyRegistryKey` (names the ephemeris/rotation providers shared with the drag force path), `cd`, `area_m2` (m²), `cp_offset_b_m` (m, body axes, from the body-frame origin), `body_radius_km` (km), `omega_rad_s` (rad/s, atmosphere corotation), `AtmosphereConfig` |
| `TorqueModelConfig::Srp` | `native/core/src/dynamics/attitude/torques/config.rs` | occulting `BodyRegistryKey`, `cr`, `area_m2` (m²), `cp_offset_b_m` (m, from the body-frame origin), occulting-body/sun radii (km, zero disables shadowing), `EclipseModel` |

### Public API

| Function / Method | Location | Description |
|--------------------|----------|-------------|
| `TorqueModelConfig::validate` (M2 arms) | `native/core/src/dynamics/attitude/torques/config.rs:50`-`:164` | Magnetic: finite dipole + delegated `MagneticFieldConfig::validate`; Aero: positive `cd`/area, finite CP offset/omega, non-negative radius; Srp: positive `cr`/area, finite CP offset, non-negative radii |

### Internal API (crate-private)

| Item | Location | Description |
|------|----------|-------------|
| `build_torque_models` (M2 signature) | `native/core/src/dynamics/attitude/torques/build.rs` | `(configs, mass_properties, environment: Option<&dyn ProviderWorldQuery>)`; unified runtime supplies the derived Provider World for `Aero`, `Magnetic`, and `Srp`; `Srp` rejects absence, `Aero` consumes its body's ephemeris/rotation providers, and `Magnetic` rejects a known non-Earth central body; converts Aero/SRP CP offsets to COM-relative lever arms (`cp_offset_b_m − com_offset_b_m`, named conversion point); NO wildcard match arm |
| `MagneticTorque` | `native/core/src/dynamics/attitude/torques/magnetic.rs:33` | `τ_B = m_res × B_B` with `B_B = quat_rotate_inv(q_bi, B_I)`; field model boxed from `environment/magnetics`; final finite guard fail-softs a non-finite quaternion to zeros |
| `AeroTorque` | `native/core/src/dynamics/attitude/torques/aero.rs` | `τ_B = lever × C_BIᵀ F_I` (lever arm about the COM) with the cannonball drag force on the corotating relative wind (`v − ω × r_rel`); unified execution supplies the same named-body ephemeris and rotation providers as drag, while direct local construction retains the same explicit provider-free fallback as drag |
| `SrpTorque` | `native/core/src/dynamics/attitude/torques/srp.rs:46` | `τ_B = lever × C_BIᵀ F_I` (lever arm about the COM), anti-sunward inverse-square cannonball force scaled by the shared `environment/eclipse` shadow fraction; sun (and optional occulting-body) positions from prepare-time `EphemerisProvider`s |
| `compose_rigid_body` / `build_attitude_only` (environment threading) | `native/core/src/dynamics/attitude/composition.rs:142` / `:192` | Third parameter `Option<&dyn ProviderWorldQuery>` forwarded to `build_torque_models` |
| `prepare_dynamics` (environment threading) | `native/core/src/dynamics/dynamics/service.rs:159`-`:207` | Passes `environment.as_deref()` into both composition entry points (attitude-only and coupled arms) |

### Validation Rules (M2 additions)

- `TorqueModelConfig::Magnetic`: residual dipole finite; field config
  delegated to `MagneticFieldConfig::validate` (epoch window `[2020, 2035]`,
  finite `gmst0_rad`)
  (`native/core/src/dynamics/attitude/torques/config.rs:61`)
- `TorqueModelConfig::Aero`: `cd` finite positive; `area_m2` finite positive;
  `cp_offset_b_m` finite; `body_radius_km` finite non-negative; `omega_rad_s`
  finite; the atmosphere config is validated by `build_atmosphere` at build
  time (`native/core/src/dynamics/attitude/torques/config.rs:73`); the
  `AeroTorque` constructor re-checks defensively
  (`native/core/src/dynamics/attitude/torques/aero.rs:73`)
- `TorqueModelConfig::Srp`: `cr` finite positive; `area_m2` finite positive;
  `cp_offset_b_m` finite; both radii finite non-negative (zero radii
  legitimately disable shadowing)
  (`native/core/src/dynamics/attitude/torques/config.rs:117`)
- `Srp` build requires a resolved environment carrying a sun ephemeris:
  `build_torque_models` errors with "resolved environment" when `environment`
  is `None` (`native/core/src/dynamics/attitude/torques/build.rs:111`);
  `SrpTorque::new` errors when the providers lack a sun handle
  (`native/core/src/dynamics/attitude/torques/srp.rs:58`)
- `Magnetic` build rejects a known non-Earth propagation central body: the
  in-tree field models are Earth-hardcoded, so `build_torque_models` errors
  when the resolved environment's `central_body_id()` differs from `earth`
  (`native/core/src/dynamics/attitude/torques/build.rs`). Unified execution
  derives the central-body metadata requirement and supplies it through the
  Provider World; only direct internal fallback construction can omit the
  check (documented frame note in `magnetic.rs`)
- Reference-point conversion (named): Aero/SRP CP offsets are defined from
  the body-frame origin in the mission home, while the Euler equations are
  written about the COM; `build_torque_models` hands the models the lever arm
  `cp_offset_b_m − com_offset_b_m`
  (`native/core/src/dynamics/attitude/torques/build.rs:95`, `:122`)

### Cross-References (M2)

- Magnetic-field and eclipse single homes: [environment.md](environment.md)
  (magnetics + eclipse module sections)
- Force-path SRP perturbation sharing the shadow functions and `AU_KM`:
  `native/core/src/dynamics/dynamics/perturbations/srp.rs` —
  [dynamics.md](dynamics.md)
- Validation coverage: `validation/VALIDATION_MATRIX.md`, section
  "Environmental Torques (M2) Native Cases"

## Actuators and ZOH Commands (M3)

### Overview

M3 adds actuator physics and the truth↔FSW command seam to the rigid-body
dynamics: the single shared `ActuatorCommands` struct and the replayable
right-continuous `ZohCommandSchedule` (`attitude/commands.rs`), runtime
actuator suites — reaction wheels, magnetorquers against the
`environment/magnetics` field home, and RCS reusing
`mission/spacecraft.rs` thrusters (`attitude/actuators/`) — live wheel
momentum states in the flat layout, and the wheel-momentum Euler equations
in `RigidBodyDynamics`. `PropagationService` gains the coupled rigid-body
path (spec + schedule builders, ZOH tick segmentation, handoff quaternion
renormalization — service surface documented in
[propagation.md](propagation.md)). The
[M6 section](#cmg-coupled-rcs-and-live-gimbal-states-m6) below lifts the
M3 gimbal freeze (single-gimbal CMG runtime, live gimbal states) and closes
the M3 reported-only RCS seam (coupled force/mass coupling).

### FROZEN M3 Conventions

- **Right-continuous ZOH**: command `k` is held on the half-open interval
  `[tick_k, tick_{k+1})`; `commands_at(t)` returns `None` strictly before
  the first tick (zero actuation) and holds the last command indefinitely;
  integration segments split at tick times so adaptive integrators never
  step across a command discontinuity. Exact segment semantics via the
  per-segment hold: the propagation service brackets every split segment
  with `begin_segment_hold(segment_start)` / `end_segment_hold`
  (interior-mutable on the `Arc`-shared schedule), so all stage
  evaluations inside a segment — including final stages evaluated exactly
  at the segment's closed right endpoint — resolve the segment's OWN
  command; a raw right-continuous lookup at a segment end would return
  the NEXT command and leave an error-control-bounded ~1e-7 N·m·s
  wheel-momentum artifact per interior boundary
  (`native/core/src/dynamics/attitude/commands.rs`). `ZohCommandSchedule::new`
  caps tick counts at `MAX_ZOH_COMMAND_TICKS = 250_000` (every tick
  becomes an integration segment).
- **One shared `ActuatorCommands` struct**: per-device `Vec`s (wheel torques
  N·m, MTQ dipoles A·m², RCS throttles in [0, 1], and since M6 CMG gimbal
  rates rad/s) consumed by dynamics and FSW alike; no parallel command types
  (`native/core/src/dynamics/attitude/commands.rs:55`).
- **`MassProperties` inertia is TOTAL**: the declared inertia includes wheel
  rotors; the EOM uses the effective inertia
  `J_eff = J_total − Σ_i I_ws,i s_i s_iᵀ` (Schaub & Junkins absolute axial
  wheel momenta) (`native/core/src/dynamics/attitude/rigid_body.rs:167`-`:201`).
- **RCS torque about the COM — named conversion point**: thruster positions
  are body-origin-referenced, the Euler equations are COM-referenced, so the
  applied torque is `τ_origin − com × F` (mirrors the CP−COM lever arm in
  `torques/build.rs`) (`native/core/src/dynamics/attitude/actuators/mod.rs:470`-`:492`).
- **RCS force and mass flow (M3: reported only; M6: coupled)**:
  `ActuatorSuite::evaluate` computes `rcs_force_b_n` / `rcs_mass_flow_kg_s`;
  in M3 they were reporting-only, and since M6 the COUPLED rigid-body RHS
  integrates them into the translational and mass states while attitude-only
  suites stay torque-only, exactly as M3 (see the
  [M6 section](#cmg-coupled-rcs-and-live-gimbal-states-m6);
  `native/core/src/dynamics/attitude/actuators/mod.rs:479`-`:492`).
- **Gimbal states (frozen at 0 in M3, live since M6)**: the M3 gimbal
  rejection was replaced by the M6 layout/suite CMG-count agreement rule
  (`native/core/src/dynamics/attitude/composition.rs:63`,
  `native/core/src/dynamics/attitude/rigid_body.rs:128`).
- **MTQ units — named no-conversion point**: A·m² (dipole) × T (field) is
  exactly N·m (`native/core/src/dynamics/attitude/actuators/mod.rs:463`-`:466`);
  the field is sampled at the inertial position and rotated into body axes
  with `quat_rotate_inv` on the unit snapshot quaternion (frozen
  scalar-first Hamilton body-to-inertial convention).

### M3 EOM

The actuated RHS (`native/core/src/dynamics/attitude/rigid_body.rs:418`-`:524`)
integrates, per wheel, the absolute axial momentum state
`ḣ_i = u_i` (the realized clamp/saturation-aware motor torque, filling the
wheel block of `dy`), and the platform Euler equation with internal
momentum:

`ω̇ = J_eff⁻¹ (τ_env + τ_act − ω × (J_eff ω + Σ_i s_i h_i))`

where `J_eff = J_total − Σ_i I_ws,i s_i s_iᵀ` and the wheel reaction
`−Σ_i s_i u_i` is already inside `τ_act`
(`native/core/src/dynamics/attitude/actuators/mod.rs:394`-`:417`). Wheel
torques are internal, so the total inertial angular momentum
`H_I = C_BI(q)(J_eff ω + Σ_i s_i h_i)` is conserved through wheel actuation
(1e-10 test invariant), while MTQ and RCS torques are external and change
it. M6 adds the CMG internal momentum `h_cmg` to the gyroscopic term and
the gimbal-rate block (see the
[M6 section](#cmg-coupled-rcs-and-live-gimbal-states-m6)). The
actuator-free path remains the bit-exact M1 EOM
(`native/core/src/dynamics/attitude/rigid_body.rs:382`-`:416`).

### Source Files

- `native/core/src/dynamics/attitude/commands.rs` — `ActuatorCommands`,
  `ActuatorCommandSource`, `ZohCommandSchedule` (the frozen truth↔FSW seam)
- `native/core/src/dynamics/attitude/actuators/mod.rs` — `ActuatorSuiteSpec`
  + runtime `ActuatorSuite` (RW clamp/saturation, MTQ field torque, RCS
  about-COM evaluation)
- `native/core/src/dynamics/attitude/rigid_body.rs` — M3 actuated EOM,
  effective inertia, actuator gating
- `native/core/src/dynamics/attitude/composition.rs` — `actuators` spec
  field, suite building, command threading
- `native/core/src/dynamics/dynamics/request.rs` /
  `native/core/src/dynamics/dynamics/service.rs` — `attitude_commands`
  plumbing into `prepare_dynamics`
- `native/core/src/dynamics/propagation/request.rs` /
  `native/core/src/dynamics/propagation/service.rs` — service surface
  (documented in [propagation.md](propagation.md))
- `native/core/src/dynamics/propagation/tests_actuators_m3.rs` — in-module
  B-dot chain-vs-replay + ZOH contract tests;
  `native/core/tests/rigid_body_layout_audit.rs` — public-API accept/reject
  audit incl. the wheel-schedule round trip

### Public Types

| Type | Location | Description |
|------|----------|-------------|
| `ActuatorCommands` | `native/core/src/dynamics/attitude/commands.rs:55` | THE single per-device command set: `wheel_torques_nm`, `mtq_dipoles_a_m2`, `rcs_throttles`, M6 `cmg_gimbal_rates_rad_s` (`:62`) (public fields, `Default`/`PartialEq`) |
| `ActuatorCommandSource` (trait) | `native/core/src/dynamics/attitude/commands.rs:123` | `Send + Sync` source of ZOH-held commands: `commands_at(t)` (frozen right-continuous lookup) + `discontinuity_times()` (segmentation seam) |
| `ZohCommandSchedule` | `native/core/src/dynamics/attitude/commands.rs:137` | Validated replayable schedule: parallel strictly-increasing tick times + uniform-shape commands; implements `ActuatorCommandSource` via binary search (`:325`) |
| `ActuatorSuiteSpec` | `native/core/src/dynamics/attitude/actuators/mod.rs:64` | Validated suite composition input (`*Spec` per rules.md): `Vec<ReactionWheelSpec>`, `Vec<MagnetorquerSpec>` + required-iff-present `MagneticFieldConfig`, M6 `cmgs: Vec<CmgSpec>` (`:75`), optional `PropulsionSystem` RCS |

### Public API

| Function / Method | Location | Description |
|--------------------|----------|-------------|
| `ActuatorCommands::zeros` | `native/core/src/dynamics/attitude/commands.rs:69` | All-zero commands sized for `(wheel, mtq, cmg, rcs)` device counts (M6 adds the `cmg_count` parameter — the 4-count zeros signature) |
| `ActuatorCommands::validate` | `native/core/src/dynamics/attitude/commands.rs:80` | Every entry finite (incl. gimbal rates); throttles within `[0.0, 1.0]` inclusive; errors name field and index |
| `ZohCommandSchedule::new` | `native/core/src/dynamics/attitude/commands.rs` | Non-empty equal-length vectors; tick count capped at `MAX_ZOH_COMMAND_TICKS = 250_000`; finite strictly increasing ticks; every command validates; uniform per-device counts across ticks |
| `ZohCommandSchedule::tick_times_s` / `commands` | `native/core/src/dynamics/attitude/commands.rs:266` / `:276` | Accessors for the parallel tick/command vectors |
| `ZohCommandSchedule::wheel_count` / `mtq_count` / `cmg_count` / `rcs_count` | `native/core/src/dynamics/attitude/commands.rs:276`-`:297` | Per-device counts from the first command (uniform by construction; `cmg_count` `:290` is the M6 addition) |
| `ZohCommandSchedule::commands_at` / `discontinuity_times` | `native/core/src/dynamics/attitude/commands.rs` | Frozen right-continuous lookup (allocation-free `partition_point`), resolved at the held segment start while a per-segment hold is active; tick times for segment splitting |
| `ZohCommandSchedule::begin_segment_hold` / `end_segment_hold` (crate-private) | `native/core/src/dynamics/attitude/commands.rs` | Per-segment ZOH hold set by the propagation service around each split integration segment: `commands_at` resolves at the segment start so endpoint stages never see the NEXT command; interior-mutable (atomic) on the `Arc`-shared schedule; clones never inherit a transient hold |
| `ActuatorSuiteSpec::validate` | `native/core/src/dynamics/attitude/actuators/mod.rs:88` | Children re-validate (incl. M6 `CmgSpec`s); `magnetic_field` must be `Some` exactly when magnetorquers are declared |
| `ActuatorSuiteSpec::wheel_count` / `mtq_count` / `cmg_count` / `rcs_thruster_count` | `native/core/src/dynamics/attitude/actuators/mod.rs:117`-`:132` | Declared device counts (used by request-level schedule/suite agreement checks; `cmg_count` `:127` is the M6 addition) |

### Internal API (crate-private)

| Item | Location | Description |
|------|----------|-------------|
| `ActuatorSuite` | `native/core/src/dynamics/attitude/actuators/mod.rs:167` | Runtime suite owned by `RigidBodyDynamics`: precomputed wheel/MTQ/CMG runtimes, built field model, RCS clone, `Σ I_ws s sᵀ`, COM offset |
| `ActuatorSuite::build` | `native/core/src/dynamics/attitude/actuators/mod.rs:199` | Spec → runtime; builds the field model and enforces the Earth-only central-body guard (`:209`-`:224`) |
| `ActuatorSuite::validate_commands` | `native/core/src/dynamics/attitude/actuators/mod.rs:304` | Per-device command lengths must match suite counts (errors name field and both lengths; M6 adds the `cmg_gimbal_rates_rad_s` check `:321`) |
| `ActuatorSuite::evaluate` | `native/core/src/dynamics/attitude/actuators/mod.rs:360` | Allocation-free hot path, FROZEN order: (1) wheels — clamp, momentum-saturation rule (torque into saturation zeroed, desaturation allowed), reaction `−s_i u_i`, internal momentum `s_i h_i` (contributes even with `None` commands), `ḣ_i = u_i` into the dy wheel block; (2) M6 CMGs — realized gimbal rates into the dy gimbal block, internal torque and momentum (see the M6 section); (3) MTQs — clamped total dipole × body-frame field, fail-soft on non-finite field; (4) RCS — torque about the COM, force/mass flow reported (coupled by the M6 coupled RHS) |
| `ActuatorSuite::requires_position` / `delta_inertia_b_kg_m2` | `native/core/src/dynamics/attitude/actuators/mod.rs:290` / `:296` | MTQs need the inertial position (torque-free wheel-only propagation never samples the reference orbit); rotor axial dyad sum for `J_eff` (M6: CMG rotors deliberately excluded) |
| `ActuatorEvaluation` | `native/core/src/dynamics/attitude/actuators/mod.rs:504` | One evaluation result: platform torque about the COM, internal wheel + CMG momentum, RCS force/mass flow (reported in M3; integrated by the M6 coupled RHS) |
| `RigidBodyDynamics::validate_actuator_support` | `native/core/src/dynamics/attitude/rigid_body.rs:122` | Actuator gating: layout/suite wheel counts AND layout-gimbal/suite-CMG counts must agree (M6 replaced the gimbal freeze); commands require a suite |
| `RigidBodyDynamics::effective_inertia_pair` | `native/core/src/dynamics/attitude/rigid_body.rs:161` | `J_eff = J_total − Σ I_ws s sᵀ` + inverse; Sylvester positive-definiteness check on the three leading principal minors |
| `build_actuator_suite` | `native/core/src/dynamics/attitude/composition.rs:115` | Spec → optional runtime suite for both composition entry points; commands without a suite rejected |
| `DynamicsRequest.attitude_commands` / `with_attitude_commands` | `native/core/src/dynamics/dynamics/request.rs:84` / `:113` | `Arc<dyn ActuatorCommandSource>` threading; `validate_rigid_body` (`:121`) requires a rigid-body spec with an actuator suite |
| `prepare_dynamics` (command threading) | `native/core/src/dynamics/dynamics/service.rs:159`-`:207` | Forwards `attitude_commands` into `build_attitude_only` and `compose_rigid_body` |

### Validation Rules (M3 additions)

- Wheel-count agreement: layout `wheel_count` must equal the actuator
  suite's wheel count (0 without a suite); both counts named
  (`native/core/src/dynamics/attitude/composition.rs:72`-`:83`,
  `native/core/src/dynamics/attitude/rigid_body.rs:136`); the
  request-level schedule/suite per-device agreement is documented in
  [propagation.md](propagation.md)
- Gimbal-count agreement (M6, replacing the M3 gimbal freeze): layout
  `gimbal_count` must equal the suite's CMG count, identical message in
  spec and dynamics, both counts named
  (`native/core/src/dynamics/attitude/composition.rs:63`-`:71`,
  `native/core/src/dynamics/attitude/rigid_body.rs:128`)
- `J_eff` positive definiteness: subtracting the rotor axial dyads must
  leave a symmetric positive-definite effective inertia (three leading
  principal minors > 0; error names the offending minors)
  (`native/core/src/dynamics/attitude/rigid_body.rs:188`-`:198`)
- Earth-only MTQ field guard: `ActuatorSuite::build` rejects a known
  non-Earth propagation central body (the in-tree field models are
  Earth-hardcoded). Unified execution includes magnetic-field actuation in its
  Environment Demand and supplies central-body metadata through the Provider
  World; only direct internal fallback construction can omit the check
  (`native/core/src/dynamics/attitude/actuators/mod.rs`)
- Command length validation: `ActuatorCommands::validate` (finite entries,
  throttles in `[0, 1]`, `native/core/src/dynamics/attitude/commands.rs:85`),
  uniform per-device counts across schedule ticks
  (`native/core/src/dynamics/attitude/commands.rs:200`-`:236`), and
  suite-count agreement at evaluation time
  (`native/core/src/dynamics/attitude/actuators/mod.rs:304`)
- Magnetorquers and `magnetic_field` are paired: MTQs without a field and a
  field without MTQs are both rejected
  (`native/core/src/dynamics/attitude/actuators/mod.rs:98`-`:109`)
- Commands require an actuator suite, enforced at three layers:
  composition (`native/core/src/dynamics/attitude/composition.rs:109`),
  dynamics constructors
  (`native/core/src/dynamics/attitude/rigid_body.rs:145`), and the dynamics
  request (`native/core/src/dynamics/dynamics/request.rs:125`)

### Cross-References (M3)

- `PropagationService` rigid-body surface (builders, request validation,
  ZOH tick segmentation, handoff/resampling quaternion renormalization):
  [propagation.md](propagation.md)
- Hardware spec single home (`ReactionWheelSpec`, `MagnetorquerSpec`,
  `MassProperties`): `native/core/src/mission/attitude.rs` (M0 tables above)
- Magnetic-field single home consumed by MTQ actuation:
  [environment.md](environment.md) (`environment/magnetics/`)
- RCS reuses `PropulsionSystem` / `ThrusterSpec`:
  [spacecraft.md](spacecraft.md)
- Validation coverage: `validation/VALIDATION_MATRIX.md`, section
  "Actuators and ZOH Command Segmentation (M3) Native Cases"; in-module
  propagation tests `native/core/src/dynamics/propagation/tests_actuators_m3.rs`
  and public-API integration tests `native/core/tests/rigid_body_layout_audit.rs`

## Closed-Loop Command Seams (M4)

M4 adds two crate-private seams to `dynamics/attitude` so the closed-loop
AOCS simulation service ([adcs.md](adcs.md)) can drive the M3 rigid-body
truth dynamics one control tick at a time. No dynamics or conventions
change; the M3 EOM, ZOH semantics, and composition entry points above are
untouched.

| Item | Location | Description |
|------|----------|-------------|
| `RigidBodyDynamics::set_command_source` | `native/core/src/dynamics/attitude/rigid_body.rs:301` | Closed-loop command swap BETWEEN integration segments — never during an active segment: the exclusive `&mut self` borrow statically forbids a swap while a `propagate_segment` call on the model is in flight. Re-enforces the same commands-require-a-suite invariant as the constructors. |
| `build_attitude_only_rigid_body` | `native/core/src/dynamics/attitude/composition.rs:208` | Concrete-typed attitude-only constructor (returns `RigidBodyDynamics`, not the boxed trait object) consumed by the adcs simulation service, which needs `set_command_source` between segments; the boxed `build_attitude_only` wrapper (`native/core/src/dynamics/attitude/composition.rs:175`) remains the propagation-service entry. M6 adds the coupled twin `build_coupled_rigid_body` (see the M6 section). |

The service holds each tick's allocated `ActuatorCommands` in a constant
per-segment source (a constant source per segment IS the exact
right-continuous ZOH, so the M3 endpoint-leakage hazard cannot occur) and
renormalizes the quaternion block at every segment handoff — see
[adcs.md](adcs.md) for the simulation surface and
`validation/VALIDATION_MATRIX.md`, section "Closed-Loop ADCS with Perfect
Navigation (M4) Native Cases", for the coverage.

## CMG, Coupled RCS, and Live Gimbal States (M6)

### Overview

M6 completes the truth-side actuator set: the single-gimbal CMG runtime
(`attitude/actuators/cmg.rs`) makes the `RigidBodyLayout` gimbal block a
live dynamic state (the M3 freeze is lifted; the canonical flat block order
is unchanged), `ActuatorCommands` gains the `cmg_gimbal_rates_rad_s`
channel, `ActuatorSuiteSpec` gains `cmgs: Vec<CmgSpec>`, and the M3
reported-only RCS seam is closed — on coupled mass-carrying layouts the RHS
integrates the RCS force into the velocity states and the mass flow into
the mass state. `build_coupled_rigid_body` is the new concrete-typed
coupled constructor consumed by the M6 coupled AOCS simulation service
([adcs.md](adcs.md)).

### FROZEN M6 Conventions

- **CMG kinematics** (single home `native/core/src/dynamics/attitude/actuators/cmg.rs`,
  shared by truth dynamics AND the FSW steering allocator): for CMG `j`
  with unit gimbal axis `g_j`, unit rotor axis at zero gimbal angle `w_j`
  (validated unit and mutually orthogonal by `CmgSpec`,
  `native/core/src/mission/attitude.rs:293`), and gimbal angle `δ_j`:
  - spin direction `s_j(δ) = w_j cos δ + (g_j × w_j) sin δ`
    (`native/core/src/dynamics/attitude/actuators/cmg.rs:80`)
  - transverse direction `t_j(δ) = ds_j/dδ = −w_j sin δ + (g_j × w_j) cos δ`
    (`native/core/src/dynamics/attitude/actuators/cmg.rs:91`)
  - CMG internal momentum `h_cmg = Σ_j h_rj s_j(δ_j)` (N·m·s, body axes)
- **FROZEN internal-torque sign contract**: the platform torque from gimbal
  motion is `τ_cmg = −Σ_j h_rj δ̇_j t_j(δ_j)` — an INTERNAL torque
  (`d h_cmg/dt = Σ_j h_rj δ̇_j t_j = −τ_cmg`), so total inertial angular
  momentum is conserved through gimbal motion (relative 1e-10 test
  invariant). The FSW SR steering allocator
  (`native/core/src/adcs/allocation/cmg.rs`, [adcs.md](adcs.md))
  cross-references this contract: realizing a commanded platform torque `τ`
  solves `A δ̇ = −τ` with column `j` of `A` equal to `h_rj t_j(δ_j)`
  (`native/core/src/dynamics/attitude/actuators/cmg.rs:16`-`:23`).
- **Gimbal rate clamps and stops**: the realized gimbal rate is the
  commanded rate (zero with `None` commands) clamped symmetrically to
  `± max_gimbal_rate_rad_s`; with configured `gimbal_limits_rad` stops, a
  rate INTO a stop is zeroed when `δ_j` is at or beyond it (`>=`/`<=`,
  exactly the M3 wheel momentum-saturation rule, absorbing within-segment
  integration overshoot) while motion away stays allowed
  (`CmgRuntime::realized_gimbal_rate`,
  `native/core/src/dynamics/attitude/actuators/cmg.rs:108` — shared with
  the FSW allocator, never reimplemented).
- **CMG rotors do NOT change `J_eff`**: only wheel rotor axial inertia is
  decremented; the CMG rotor transverse inertia is neglected (documented
  approximation — rotor momenta dominate the gimbal-frame inertia terms)
  (`native/core/src/dynamics/attitude/actuators/mod.rs:12`-`:17`).
- **Coupled RCS force/mass coupling — NAMED CONVERSION POINT**: the
  body-frame thruster force (N) rotates to inertial with the snapshot's
  normalized body-to-inertial quaternion; newton per kg is exactly m/s²,
  and the `1e-3` factor converts m/s² to the translational km/s² unit
  system: `dv̇ += quat_rotate(q_bi, F_B) / m · 1e-3`, `ṁ += −ṁ_rcs`
  (`native/core/src/dynamics/attitude/rigid_body.rs:491`-`:500`).
- **Coupled RCS requires `has_mass`**: a coupled layout whose suite carries
  an RCS must declare a live mass state (it divides the force and
  integrates the mass flow); attitude-only RCS stays torque-only exactly as
  M3 (force and mass flow reported, never coupled)
  (`native/core/src/dynamics/attitude/rigid_body.rs:218`-`:232`). A
  depleted or invalid mass state (`m <= 0` or non-finite) is a hard error,
  never a silently zeroed thruster
  (`native/core/src/dynamics/attitude/rigid_body.rs:484`-`:490`).
- **Evaluation order extended, not reordered**: `ActuatorSuite::evaluate`
  runs (1) wheels, (2) CMGs, (3) magnetorquers, (4) RCS; CMG internal
  momentum contributes even with `None` commands, exactly like wheel
  momenta (`native/core/src/dynamics/attitude/actuators/mod.rs:360`).

### M6 EOM

The actuated Euler equation gains the CMG internal momentum
(`native/core/src/dynamics/attitude/rigid_body.rs:503`-`:523`):

`ω̇ = J_eff⁻¹ (τ_env + τ_act − ω × (J_eff ω + Σ_i s_i h_i + h_cmg))`

with `τ_act` already containing the wheel reaction `−Σ_i s_i u_i`, the CMG
gimbal torque `−Σ_j h_rj δ̇_j t_j`, the MTQ torque, and the RCS torque
about the COM. The RHS fills the gimbal block of `dy` with the realized
gimbal rates `δ̇_j` (adjacent to the wheel block; one split yields both,
`native/core/src/dynamics/attitude/rigid_body.rs:456`-`:469`). On coupled
RCS-carrying layouts step 6 (`:471`-`:501`) adds the force/mass coupling
above. Wheel and CMG torques are internal (H_I conserved); MTQ and RCS
torques are external and change it.

### Source Files

- `native/core/src/dynamics/attitude/actuators/cmg.rs` — `CmgRuntime`
  (frozen kinematics, sign contract, rate/stop realization; single home
  shared with `adcs/allocation/cmg.rs`)
- `native/core/src/dynamics/attitude/actuators/mod.rs` — `cmgs` suite
  field, CMG evaluation stage, RCS force/mass reporting
- `native/core/src/dynamics/attitude/commands.rs` —
  `cmg_gimbal_rates_rad_s` command channel + 4-count `zeros`
- `native/core/src/dynamics/attitude/rigid_body.rs` — gimbal-rate RHS
  block, CMG momentum in the Euler equation, coupled RCS coupling,
  count-agreement gating
- `native/core/src/dynamics/attitude/composition.rs` —
  `build_coupled_rigid_body`, CMG-count spec validation
- `native/core/src/dynamics/attitude/state.rs` — `read_gimbal_angles`
  hot-path reader
- `native/core/tests/attitude_cmg_rcs_m6.rs` — public-API CMG/RCS
  integration tests (frozen spec surface, count gating, coupled service
  smoke)

### Public Types

| Type | Location | Description |
|------|----------|-------------|
| `ActuatorCommands.cmg_gimbal_rates_rad_s` | `native/core/src/dynamics/attitude/commands.rs:55` | Commanded CMG gimbal rates, rad/s, one per CMG (public field on the single shared command struct) |
| `ActuatorSuiteSpec.cmgs` | `native/core/src/dynamics/attitude/actuators/mod.rs:64` | Declared single-gimbal CMGs (`Vec<CmgSpec>`, hardware single home `native/core/src/mission/attitude.rs:293`) |

### Public API

| Function / Method | Location | Description |
|--------------------|----------|-------------|
| `ActuatorCommands::zeros` (4-count signature) | `native/core/src/dynamics/attitude/commands.rs:69` | All-zero commands sized for `(wheel_count, mtq_count, cmg_count, rcs_count)` |
| `ZohCommandSchedule::cmg_count` | `native/core/src/dynamics/attitude/commands.rs:290` | Per-schedule CMG command count (uniform across ticks by construction) |
| `ActuatorSuiteSpec::cmg_count` | `native/core/src/dynamics/attitude/actuators/mod.rs:130` | Declared CMG count (drives the layout gimbal-count agreement rule) |

### Internal API (crate-private)

| Item | Location | Description |
|------|----------|-------------|
| `CmgRuntime` | `native/core/src/dynamics/attitude/actuators/cmg.rs:48` | Precomputed per-CMG runtime (`w_j`, cached `g_j × w_j`, `h_rj`, rate limit, stops) built from a validated `CmgSpec` |
| `CmgRuntime::from_spec` | `native/core/src/dynamics/attitude/actuators/cmg.rs:63` | Spec → runtime (caches the transverse direction at zero gimbal angle) |
| `CmgRuntime::spin_direction_b` / `transverse_direction_b` | `native/core/src/dynamics/attitude/actuators/cmg.rs:80` / `:91` | Frozen kinematics `s(δ)` and `t(δ) = ds/dδ` (one sin/cos pair + scaled adds) |
| `CmgRuntime::realized_gimbal_rate` | `native/core/src/dynamics/attitude/actuators/cmg.rs:108` | Symmetric rate clamp + at-or-beyond stop zeroing (shared truth/FSW realization rule) |
| `ActuatorSuite::cmg_count` | `native/core/src/dynamics/attitude/actuators/mod.rs:284` | Built-suite CMG count (drives `validate_actuator_support`) |
| `ActuatorSuite::evaluate` (CMG stage) | `native/core/src/dynamics/attitude/actuators/mod.rs:357`-`:442` | Per CMG: realized rate into the dy gimbal block, torque `−h_rj δ̇_j t_j(δ_j)`, internal momentum `h_rj s_j(δ_j)` (contributes even with `None` commands) |
| `ActuatorSuite::has_rcs` | `native/core/src/dynamics/attitude/actuators/mod.rs:279` | Whether the suite carries an RCS (drives the coupled-RCS-requires-`has_mass` rule and the RHS coupling arm) |
| `RigidBodyDynamics::rhs` (M6 arms) | `native/core/src/dynamics/attitude/rigid_body.rs:346`-`:469` / `:471`-`:501` | Wheel/gimbal `dy` split + actuator evaluation; coupled RCS force/mass coupling (named conversion point `:491`) |
| `build_coupled_rigid_body` | `native/core/src/dynamics/attitude/composition.rs:160` | Concrete-typed coupled constructor (returns `RigidBodyDynamics`) consumed by the M6 coupled AOCS simulation service, which needs `set_command_source`; `compose_rigid_body` (`:125`) is now a thin boxing wrapper over it |
| `read_gimbal_angles` | `native/core/src/dynamics/attitude/state.rs:146` | Zero-copy hot-path reader for the gimbal angle block (rad) |

### Validation Rules (M6 additions)

- Layout gimbal count must equal the actuator suite's CMG count (0 without
  a suite; both counts named), identical message in spec and dynamics —
  this rule REPLACED the M3 "CMG support (M6)" rejection
  (`native/core/src/dynamics/attitude/composition.rs:63`-`:71`,
  `native/core/src/dynamics/attitude/rigid_body.rs:122`-`:135`)
- Coupled layouts whose suite carries an RCS require `has_mass == true`
  (`native/core/src/dynamics/attitude/rigid_body.rs:218`-`:232`); the
  coupled AOCS request surfaces the same rule at its boundary
  ([adcs.md](adcs.md))
- RCS coupling rejects a depleted/invalid mass state (`m` non-finite or
  `<= 0`) as a hard error
  (`native/core/src/dynamics/attitude/rigid_body.rs:484`-`:490`)
- `ActuatorCommands::validate` requires finite gimbal rates
  (`native/core/src/dynamics/attitude/commands.rs:100`); schedule
  construction enforces a uniform `cmg_gimbal_rates_rad_s` length across
  ticks (`native/core/src/dynamics/attitude/commands.rs:224`-`:228`);
  evaluation-time suite agreement names the field and both lengths
  (`native/core/src/dynamics/attitude/actuators/mod.rs:321`-`:328`)
- `CmgSpec` validation (M0 home): unit gimbal/wheel axes, mutual
  orthogonality within `1e-9`, positive rotor momentum and rate limit,
  ordered finite gimbal limits
  (`native/core/src/mission/attitude.rs:323`)

### Cross-References (M6)

- FSW consumers — SR steering allocator (`cmg_sr_steering`), composite
  allocation, momentum manager, coupled AOCS service: [adcs.md](adcs.md)
- CMG hardware spec single home (`CmgSpec`):
  `native/core/src/mission/attitude.rs` (M0 tables above)
- RCS reuses `PropulsionSystem` / `ThrusterSpec`:
  [spacecraft.md](spacecraft.md)
- Validation coverage: `validation/VALIDATION_MATRIX.md`, section
  "Full ADCS + CMG + Coupled 6DOF (M6) Native Cases"; public-API
  integration tests `native/core/tests/attitude_cmg_rcs_m6.rs` and
  `native/core/tests/adcs_closed_loop_m6.rs`

## Cross-References

- `Spacecraft::with_attitude` / `Spacecraft::attitude` attach this subsystem to
  the spacecraft config: `native/core/src/mission/spacecraft.rs:775`, `:823` —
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
  "ADCS Foundations (M0) Native Cases",
  "Rigid-Body Attitude Dynamics (M1) Native Cases",
  "Environmental Torques (M2) Native Cases",
  "Actuators and ZOH Command Segmentation (M3) Native Cases",
  "Closed-Loop ADCS with Perfect Navigation (M4) Native Cases", and
  "Full ADCS + CMG + Coupled 6DOF (M6) Native Cases"; public-API
  audit/integration tests: `native/core/tests/rigid_body_layout_audit.rs`,
  `native/core/src/dynamics/propagation/tests_actuators_m3.rs`,
  `native/core/tests/adcs_closed_loop_m4.rs`,
  `native/core/tests/attitude_cmg_rcs_m6.rs`,
  `native/core/tests/adcs_closed_loop_m6.rs`
- M4–M6 closed-loop FSW drives `ActuatorCommands` per tick through the
  [M4 command seams](#closed-loop-command-seams-m4) (attitude-only) and
  `build_coupled_rigid_body` (M6 coupled truth) instead of a
  pre-recorded `ZohCommandSchedule`: [adcs.md](adcs.md)
- M7 transport plumbing (DTO/bindings/Python surface) shipped: see the
  "M7 — ADCS User Surface" section of [adcs.md](adcs.md)
- M12 shipped the full IGRF-14 spherical-harmonic field model
  (`native/core/src/environment/magnetics/igrf.rs`, `MagneticFieldConfig::Igrf`
  — see [environment.md](environment.md)); the GMST-only Earth-rotation
  chain remains a permanent documented approximation shared by both field
  models. External attitude baselines are now stored Leibniz-side as
  pending-external-comparison artifacts:
  `validation/baselines/leibniz_adcs/detumble_bdot.csv` and
  `validation/baselines/leibniz_adcs/gg_capture_libration.csv` (frozen
  reproduction configs in `validation/baselines/leibniz_adcs/README.md`,
  guarded by `native/core/tests/validation_baselines_adcs_m12.rs`) — see
  `validation/VALIDATION_MATRIX.md`, section "High-Fidelity Field and
  External-Comparison Baselines (M12)" for the pending Basilisk / NASA-42
  acceptance targets
- Forward references (still deferred): the RCS allocator `min_duty` DTO
  (frozen at 0.0 in the service), aero/SRP torque DTOs
