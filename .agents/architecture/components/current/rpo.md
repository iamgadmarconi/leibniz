# RPO Foundations — Current State

## Overview

M8 adds the rendezvous-and-proximity-operations (RPO) foundations at the
dynamics layer: the `native/core/src/dynamics/rpo/` module with the
Clohessy–Wiltshire linearized relative-motion model behind the
`RelativeMotionModel` trait (`cw.rs`), exact target-LVLH relative-state and
docking-port-to-docking-port computations (`relative.rs`), and the
`TargetEphemeris` abstraction with a trajectory-backed implementation,
scripted target attitude modes, and recorded attitude histories
(`target_ephemeris.rs`). Supporting mission-layer additions — `DockingPort`,
the `PayloadSpec` extension (boresight/reference/FOV/pointing requirement),
`PointingRequirement` / `PointingStabilityRequirement`, and the `FovGeometry`
relocation to its `mission/fov.rs` single home — are documented in
[spacecraft.md](spacecraft.md). The quaternion home gains `quat_slerp`
(shortest-arc spherical linear interpolation), documented in
[attitude.md](attitude.md).

Everything here is native-core domain code: no serde, no PyO3. Consumers:
the plan milestone M9 (RPO guidance, glideslope/profiles/sequencer, the
`simulate-rpo` operation, impulsive burns) plans transfers with `CwModel`
and reads `RelativeState` / `TargetEphemeris` every tick; M10 (safety
events, corridor/KOZ envelopes, capture detection, `RcsFinite` burns)
consumes `PortRelativeState` and `DockingPort` for capture-box evaluation.

## FROZEN Conventions

These conventions are frozen for the ADCS/RPO program; violations are defects.

- **Quaternion**: scalar-first Hamilton `q = [qw, qx, qy, qz]`,
  body-to-inertial (`v_I = C_BI(q) v_B`); single home
  `native/core/src/math/numerics/quaternion.rs`. No parallel quaternion
  implementations; `nalgebra` appears only as a test oracle.
- **Relative frame**: the target-centered RSW/LVLH frame is built from
  `rsw_basis_from_rv` (`native/core/src/environment/frames/math.rs:189`),
  whose ROWS are R (radial), S (along-track), W (cross-track) expressed in
  inertial coordinates, so `v_lvlh = C_LI v_inertial`. Relative translational
  state order is `[x, y, z, vx, vy, vz]` in km and km/s.
- **CW axis convention**: x radial, y along-track, z cross-track — identical
  to the RSW rows above; `CwModel` state vectors and `RelativeState::lvlh_state6`
  share this ordering bit-for-bit.
- **Exact transport rate**: the LVLH relative velocity uses the exact RSW
  frame rate for two-body motion, `omega_I = cross3(r, v) / |r|²`
  (transport theorem), never a finite-differenced rotation rate
  (`native/core/src/dynamics/rpo/relative.rs:178`).
- **Docking scale — named km-to-meters conversion point**: all
  `PortRelativeState` quantities are SI meters. `DockingPort::position_b_m`
  lever arms are meters in the body frame; they are converted to km via
  `1e-3` for the orbital geometry and offsets/rates are reported in meters
  via `1e3` inside `PortRelativeState::compute`
  (`native/core/src/dynamics/rpo/relative.rs:276`). This is the single
  documented km-to-meters conversion point for M8.
- **Guidance model vs truth**: CW (and any future `RelativeMotionModel`) is
  a guidance/planning model ONLY; truth is always full nonlinear propagation
  through the existing dynamics stack. The Yamanaka–Ankersen elliptical-orbit
  STM is the documented v2 drop-in replacement behind the same trait (same
  LVLH frame and state ordering).
- **Target time base**: `TargetEphemeris` times are trajectory-relative
  propagation seconds (the same axis as `Trajectory::times`); epoch
  bookkeeping stays in the trajectory metadata.

## Native Core

### Source Files

- `native/core/src/dynamics/rpo/mod.rs` — module home + frozen-convention
  doc header + re-exports
- `native/core/src/dynamics/rpo/cw.rs` — `RelativeMotionModel` trait,
  `CwModel` (closed-form CW/HCW STM, propagation, two-impulse targeting)
- `native/core/src/dynamics/rpo/relative.rs` — `RelativeState` (target LVLH)
  and `PortRelativeState` (port-to-port, SI meters)
- `native/core/src/dynamics/rpo/target_ephemeris.rs` — `TargetEphemeris`
  trait, scripted/recorded attitude sources, `TrajectoryTargetEphemeris`
- `native/core/src/math/numerics/quaternion.rs` — `quat_slerp` addition
  (documented in [attitude.md](attitude.md))
- `native/core/src/mission/spacecraft.rs` — `DockingPort`, `PayloadSpec`
  extension, pointing requirements (documented in
  [spacecraft.md](spacecraft.md))
- `native/core/tests/rpo_cw_m8.rs`, `native/core/tests/rpo_relative_m8.rs`,
  `native/core/tests/rpo_target_ephemeris_m8.rs` — public-API integration
  tests (STM vs RK4, nonlinear-truth scaling, LVLH engine cross-validation,
  scripted/recorded attitude behavior, determinism)

### Public Types

| Type | Location | Description |
|------|----------|-------------|
| `RelativeMotionModel` (trait) | `native/core/src/dynamics/rpo/cw.rs:32` | Linearized relative-motion strategy over the target LVLH frame: `name()`, `stm(dt_s)`, `propagate(state, dt_s)`; Yamanaka–Ankersen is the named v2 drop-in behind this trait |
| `CwModel` | `native/core/src/dynamics/rpo/cw.rs:45` | Clohessy–Wiltshire model parameterized by the target mean motion (rad/s); `Copy` value type |
| `CwTwoImpulseSolution` | `native/core/src/dynamics/rpo/cw.rs:265` | Two-impulse transfer solution (LVLH, km/s): `dv1_lvlh_km_s`, `dv2_lvlh_km_s`, transfer departure/arrival velocities, `total_dv_km_s` (all fields public, output style) |
| `RelativeState` | `native/core/src/dynamics/rpo/relative.rs:118` | Chaser relative to target: LVLH position (km) / velocity (km/s), range (km), range rate (km/s, positive opening), `q_rel` (chaser-body → target-body, canonicalized), `omega_rel_b_rad_s` (chaser body frame); pure computed-output struct, all fields public |
| `PortRelativeState` | `native/core/src/dynamics/rpo/relative.rs:248` | Port-to-port relative state in SI meters: axial/lateral offset (m), closing rate (m/s, positive closing), boresight misalignment (rad, zero when docking-facing anti-parallel), signed roll error (rad), relative body rate (rad/s) |
| `TargetEphemeris` (trait) | `native/core/src/dynamics/rpo/target_ephemeris.rs:48` | Time-parameterized target source: `state_at` (km, km/s), `attitude_at` (unit `q_bi`), `angular_rate_at` (rad/s body), `docking_port()`, `time_bounds()`; a co-propagating implementation behind this trait is the documented v2 extension point |
| `ScriptedAttitudeMode` | `native/core/src/dynamics/rpo/target_ephemeris.rs:70` | Scripted target attitude profiles: `LvlhHold`, `InertialHold { q_bi }`, `Spin { q0_bi, axis_b, rate_rad_s, t0_s }`, `SunPoint { boresight_b, reference_b, sun_position_km }` (four variants; manual `Debug` prints variant names only) |
| `TargetAttitudeSource` | `native/core/src/dynamics/rpo/target_ephemeris.rs:162` | Attitude source enum: `Scripted(ScriptedAttitudeMode)` or `Recorded(RecordedAttitudeSource)` |
| `RecordedAttitudeSource` | `native/core/src/dynamics/rpo/target_ephemeris.rs:189` | Recorded attitude history: strictly increasing knots, unit quaternions, finite rates; shortest-arc `quat_slerp` between knots, componentwise-linear rates; the constructor pre-canonicalizes the quaternion sign chain so interpolation never crosses the antipode |
| `TrajectoryTargetEphemeris` | `native/core/src/dynamics/rpo/target_ephemeris.rs:316` | `TargetEphemeris` backed by an `Arc<Trajectory>` plus an attitude source and optional `DockingPort`; validation mirrors `ReferenceOrbit::Sampled` (translational layout, dimensional km, J2000-equivalent inertial axes) |
| `SunPositionFn` | `native/core/src/dynamics/rpo/target_ephemeris.rs:25` | Type alias `Arc<dyn Fn(f64) -> LeibnizResult<[f64; 3]> + Send + Sync>`: time (s) → inertial sun position (km) |
| `DockingPort` | `native/core/src/mission/spacecraft.rs:444` | Body-fixed docking port (meters lever arm, unit orthogonal boresight/reference) — single home in the mission layer, documented in [spacecraft.md](spacecraft.md) |

### Public API

| Function / Method | Location | Description |
|--------------------|----------|-------------|
| `CwModel::new` | `native/core/src/dynamics/rpo/cw.rs:51` | Build from the target mean motion (rad/s); rejects non-finite / non-positive |
| `CwModel::from_mu_and_radius` | `native/core/src/dynamics/rpo/cw.rs:59` | Build from mu (km³/s²) and circular reference radius (km): `n = sqrt(mu/a³)` |
| `CwModel::mean_motion_rad_s` | `native/core/src/dynamics/rpo/cw.rs:84` | Getter: target mean motion (rad/s) |
| `CwModel::solve_two_impulse` | `native/core/src/dynamics/rpo/cw.rs:93` | Two-impulse CW rendezvous over a fixed TOF: partitions the STM into `[M N; S T]` blocks, guards `abs(det(n·N))` (nondimensionalized) above `1e-9` against the `n·tof = k·π` singularities, solves `N v_req = rf − M r0`, returns dv1/dv2/transfer velocities/total dv |
| `CwModel::stm` (`RelativeMotionModel`) | `native/core/src/dynamics/rpo/cw.rs:225` | Closed-form 6×6 CW STM over `dt_s` (negative dt allowed: backwards mapping); rejects non-finite dt |
| `CwModel::propagate` (`RelativeMotionModel`) | `native/core/src/dynamics/rpo/cw.rs:252` | `phi(dt) · state` for `[x, y, z, vx, vy, vz]` in km, km/s; rejects non-finite states |
| `CwModel::name` (`RelativeMotionModel`) | `native/core/src/dynamics/rpo/cw.rs:221` | Stable model identifier `"cw"` |
| `RelativeState::compute` | `native/core/src/dynamics/rpo/relative.rs:147` | Full relative state from inertial target/chaser states: LVLH position/velocity via the exact transport rate `cross3(r, v)/r²`, range/range-rate, `q_rel = canonicalize(conj(q_t) ⊗ q_c)`, relative body rate |
| `RelativeState::compute_translational` | `native/core/src/dynamics/rpo/relative.rs:208` | Translational-only variant (identity quaternions, zero rates) |
| `RelativeState::lvlh_state6` | `native/core/src/dynamics/rpo/relative.rs:230` | Pack `[x, y, z, vx, vy, vz]` (km, km/s) in the frozen RSW ordering consumed by `CwModel::propagate` |
| `PortRelativeState::compute` | `native/core/src/dynamics/rpo/relative.rs:276` | Port-to-port state: port inertial positions `r + C_BI(q)(p_b·1e-3)` and rigid-body point velocities `v + C_BI(q)(ω_b × p_b)·1e-3`, then axial/lateral offsets, closing rate, misalignment and signed roll error about the target approach axis — reported in SI meters via the named `1e3` conversion |
| `RecordedAttitudeSource::new` | `native/core/src/dynamics/rpo/target_ephemeris.rs:200` | Build from parallel arrays; validates lengths/knots/times/quaternions/rates and pre-canonicalizes the sign chain |
| `RecordedAttitudeSource::time_span` | `native/core/src/dynamics/rpo/target_ephemeris.rs:263` | Inclusive recorded span `(first, last)` (s) |
| `RecordedAttitudeSource::attitude_at` | `native/core/src/dynamics/rpo/target_ephemeris.rs:286` | Stored (sign-fixed) quaternion at exact knots, shortest-arc `quat_slerp` between knots; rejects out-of-span times |
| `RecordedAttitudeSource::angular_rate_at` | `native/core/src/dynamics/rpo/target_ephemeris.rs:297` | Componentwise-linear rate interpolation; rejects out-of-span times |
| `TrajectoryTargetEphemeris::new` | `native/core/src/dynamics/rpo/target_ephemeris.rs:330` | Build from `Arc<Trajectory>` + attitude source + optional port; validation mirrors `ReferenceOrbit::Sampled` and enforces the recorded-span coverage rule |
| `TrajectoryTargetEphemeris::state_at` (`TargetEphemeris`) | `native/core/src/dynamics/rpo/target_ephemeris.rs:552` | Trajectory `state_at` (Hermite when derivative rows exist) → `(r, v)`; the trajectory itself rejects out-of-span times |
| `TrajectoryTargetEphemeris::attitude_at` (`TargetEphemeris`) | `native/core/src/dynamics/rpo/target_ephemeris.rs:558` | Scripted-mode evaluation or recorded interpolation (unit `q_bi`) |
| `TrajectoryTargetEphemeris::angular_rate_at` (`TargetEphemeris`) | `native/core/src/dynamics/rpo/target_ephemeris.rs:565` | Scripted-mode rate (exact for LVLH/InertialHold/Spin; finite-difference for SunPoint) or recorded interpolation |
| `TrajectoryTargetEphemeris::docking_port` (`TargetEphemeris`) | `native/core/src/dynamics/rpo/target_ephemeris.rs:572` | Optional target `DockingPort` |
| `TrajectoryTargetEphemeris::time_bounds` (`TargetEphemeris`) | `native/core/src/dynamics/rpo/target_ephemeris.rs:576` | Inclusive trajectory span `(t_min, t_max)` (s) |
| `quat_slerp` | `native/core/src/math/numerics/quaternion.rs:309` | Shortest-arc slerp addition to the quaternion home (unit-norm output, nlerp limit near identity) — full row in [attitude.md](attitude.md) |

### Internal API

| Item | Location | Description |
|------|----------|-------------|
| `det3` / `invert3` | `native/core/src/dynamics/rpo/cw.rs:178` / `:189` | Cofactor determinant and adjugate 3×3 inverse, private to `cw.rs` (mirrors `invert3` in `dynamics/attitude/rigid_body.rs`); `invert3` is defensive only (`abs(det)` floor `1e-300` plus an explicit NaN arm) — the caller's nondimensional guard already rejects near-singular systems |
| `CW_TWO_IMPULSE_MIN_ABS_DET` / `CW_SOLVE_MIN_ABS_DET` | `native/core/src/dynamics/rpo/cw.rs:19` / `:23` | Rejection threshold `1e-9` on `abs(det(n·N))` (dimensionless) and the `1e-300` defensive solve floor |
| `validate_inputs` | `native/core/src/dynamics/rpo/relative.rs:38` | Shared translational/quaternion validation for `RelativeState::compute` and `PortRelativeState::compute`; pre-checks the target orbit geometry because `rsw_basis_from_rv` silently falls back to identity rows on degenerate input |
| `relative_body_rate` | `native/core/src/dynamics/rpo/relative.rs:102` | `ω_rel = ω_c − quat_rotate_inv(q_rel, ω_t)` in the chaser body frame |
| `MIN_TARGET_RADIUS_KM` / `MIN_TARGET_ANGULAR_MOMENTUM` / `MIN_RANGE_KM` / `MIN_ROLL_PROJECTION` | `native/core/src/dynamics/rpo/relative.rs:24`-`:32` | Degeneracy floors: `1e-6` km target radius, `1e-12` km²/s angular momentum, `1e-12` km range (below which range rate reports zero), `1e-9` roll-reference projection |
| `ScriptedAttitudeMode::validate` | `native/core/src/dynamics/rpo/target_ephemeris.rs:105` | Construction-time parameter validation per variant (run by `TrajectoryTargetEphemeris::new`) |
| `RecordedAttitudeSource::bracket` | `native/core/src/dynamics/rpo/target_ephemeris.rs:270` | Bracketing knot lookup via `partition_point`; rejects out-of-span / non-finite times |
| `TrajectoryTargetEphemeris::lvlh_basis_at` | `native/core/src/dynamics/rpo/target_ephemeris.rs:404` | `(r, v, C_LI)` with explicit degeneracy errors (`abs(r) <= 1e-6` km, `abs(r × v) <= 1e-12`) instead of the silent `rsw_basis_from_rv` fallback |
| `TrajectoryTargetEphemeris::sun_point_attitude_at` | `native/core/src/dynamics/rpo/target_ephemeris.rs:424` | TRIAD construction: boresight onto the sun line, roll reference from inertial Z (inertial X fallback when nearly parallel), `C_BI = A_I A_Bᵀ` via `quat_from_dcm` |
| `TrajectoryTargetEphemeris::scripted_attitude_at` / `scripted_angular_rate_at` | `native/core/src/dynamics/rpo/target_ephemeris.rs:476` / `:505` | Per-mode attitude/rate evaluation; LVLH rate is the exact `cross3(r, v)/r²` mapped into body axes; SunPoint rate is a central finite difference with half-step `0.5` s clamped one-sided at the trajectory bounds |
| `SUN_POINT_RATE_HALF_STEP_S` / `TRIAD_PARALLEL_COS_MAX` / `UNIT_TOL` | `native/core/src/dynamics/rpo/target_ephemeris.rs:35` / `:32` / `:28` | Finite-difference half-step (0.5 s), TRIAD parallelism bound (`abs(cos) > 0.99` rejected/fallback), and the `1e-9` unit tolerance for validated quaternions/axes |
| `columns_matrix` / `require_unit_vec3` / `require_unit_quat` | `native/core/src/dynamics/rpo/target_ephemeris.rs:583` / `:592` / `:603` | Column-vector matrix assembly and unit-vector/quaternion validation helpers |

## Validation Rules

Every constructor rejection in the M8 RPO surface:

- `CwModel::new`: mean motion must be finite and strictly positive
  (`native/core/src/dynamics/rpo/cw.rs:73`)
- `CwModel::from_mu_and_radius`: mu and radius each finite and strictly
  positive (`native/core/src/dynamics/rpo/cw.rs:59`)
- `CwModel::stm`: `dt_s` must be finite (negative allowed — backwards
  mapping) (`native/core/src/dynamics/rpo/cw.rs:225`)
- `CwModel::propagate`: every state component finite
  (`native/core/src/dynamics/rpo/cw.rs:252`)
- `CwModel::solve_two_impulse`: TOF finite and strictly positive; all four
  input vectors finite; near-singular TOF rejected when
  `abs(det(n·N)) <= 1e-9` (catches `n·tof = k·π`, i.e. multiples of half the
  orbit period), with a defensive `1e-300` floor + NaN arm inside `invert3`
  (`native/core/src/dynamics/rpo/cw.rs:93`, `:189`)
- `RelativeState::compute` / `PortRelativeState::compute` (shared
  `validate_inputs`): all six 3-vectors finite; target position norm above
  `1e-6` km; target angular momentum norm above `1e-12` km²/s (r parallel to
  v rejected — the RSW/LVLH frame would be undefined); target and chaser
  quaternions normalizable (degenerate/zero-norm rejected)
  (`native/core/src/dynamics/rpo/relative.rs:38`)
- `PortRelativeState::compute`: each roll-reference vector must project onto
  the plane perpendicular to the target approach axis with norm at least
  `1e-9` (parallel roll references rejected)
  (`native/core/src/dynamics/rpo/relative.rs:370`)
- `ScriptedAttitudeMode` (validated by `TrajectoryTargetEphemeris::new`):
  `InertialHold.q_bi` unit within `1e-9`; `Spin.q0_bi` unit, `Spin.axis_b`
  unit, `rate_rad_s`/`t0_s` finite; `SunPoint.boresight_b`/`reference_b` unit
  and not nearly parallel (`abs(cos) > 0.99` rejected — degenerate TRIAD roll
  reference) (`native/core/src/dynamics/rpo/target_ephemeris.rs:105`)
- `RecordedAttitudeSource::new`: equal-length sample arrays; at least one
  knot; strictly increasing finite times; unit quaternions within `1e-9`;
  finite angular rates (`native/core/src/dynamics/rpo/target_ephemeris.rs:200`);
  `attitude_at`/`angular_rate_at` reject out-of-span or non-finite times
  (`native/core/src/dynamics/rpo/target_ephemeris.rs:270`)
- `TrajectoryTargetEphemeris::new` (mirrors `ReferenceOrbit::Sampled`):
  trajectory layout must be `Translational6` or `TranslationalMass7`; units
  must be `DimensionalKm` (nondimensional/CR3BP rejected); frame axes must be
  J2000-equivalent inertial (J2000 or ICRF); a `Recorded` attitude span must
  COVER the trajectory span (error names both spans); a supplied docking port
  re-validates (`native/core/src/dynamics/rpo/target_ephemeris.rs:330`)
- LVLH-hold queries: per-time degeneracy errors when `abs(r) <= 1e-6` km or
  `abs(r × v) <= 1e-12` (rectilinear motion)
  (`native/core/src/dynamics/rpo/target_ephemeris.rs:404`); sun-point queries
  reject a zero/non-finite sun line, a roll reference parallel to the sun
  line, and a degenerate time bracket at the trajectory edge
  (`native/core/src/dynamics/rpo/target_ephemeris.rs:424`, `:526`)
- `quat_slerp`: `u` finite and in `[0, 1]`; both quaternions normalizable;
  degenerate interpolants rejected
  (`native/core/src/math/numerics/quaternion.rs:309`)
- `DockingPort`, `PointingRequirement`, `PointingStabilityRequirement`, and
  the `PayloadSpec` extension rules (unit/orthogonality/name/FOV-range
  checks) are listed in [spacecraft.md](spacecraft.md)

## Cross-References

- Quaternion home and `quat_slerp`: [attitude.md](attitude.md)
  (`native/core/src/math/numerics/quaternion.rs`)
- `DockingPort`, `PayloadSpec` extension, pointing requirements, and the
  `FovGeometry` single home: [spacecraft.md](spacecraft.md)
  (`native/core/src/mission/spacecraft.rs`, `native/core/src/mission/fov.rs`)
- Trajectory sampling, Hermite interpolation, and the local-orbital
  (finite-difference) frame engine cross-validated against
  `RelativeState::compute`: [trajectory.md](trajectory.md)
  (`native/core/src/dynamics/trajectory/mod.rs`,
  `native/core/src/environment/frames/engines/local_orbital.rs`)
- `rsw_basis_from_rv` (frozen RSW rows):
  `native/core/src/environment/frames/math.rs:189`
- `ReferenceOrbit::Sampled` (the validation contract
  `TrajectoryTargetEphemeris` mirrors):
  `native/core/src/dynamics/attitude/reference_orbit.rs` —
  [attitude.md](attitude.md)
- Consumers: plan milestones M9 (RPO guidance + `simulate-rpo` operation)
  and M10 (safety + docking + 6DOF burns) build directly on `CwModel`,
  `RelativeState`, `PortRelativeState`, and `TargetEphemeris`
- Validation coverage: `validation/VALIDATION_MATRIX.md`, section
  "RPO Foundations (M8) Native Cases"
