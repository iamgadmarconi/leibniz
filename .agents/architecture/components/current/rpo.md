# RPO — Current State

## Overview

M8 adds the rendezvous-and-proximity-operations (RPO) foundations at the
dynamics layer: the `native/core/src/dynamics/rpo/` module with the
Clohessy–Wiltshire linearized relative-motion model behind the
`RelativeMotionModel` trait (`cw.rs`), exact target-LVLH relative-state and
docking-port-to-docking-port computations (`relative.rs`), and the
`TargetEphemeris` abstraction with a trajectory-backed implementation that
reads authoritative rigid-body attitude/rate by default, plus explicit
scripted target-attitude overrides and recorded attitude histories
(`target_ephemeris.rs`). Supporting mission-layer additions — `DockingPort`,
the `PayloadSpec` extension (boresight/reference/FOV/pointing requirement),
`PointingRequirement` / `PointingStabilityRequirement`, and the `FovGeometry`
relocation to its `mission/fov.rs` single home — are documented in
[spacecraft.md](spacecraft.md). The quaternion home gains `quat_slerp`
(shortest-arc spherical linear interpolation), documented in
[attitude.md](attitude.md).

M9 (documented in its own section below) builds the closed-loop RPO
guidance and operation layer on those foundations: the
`TranslationalGuidance` mode set (hold point, CW transfer, Hablani
glideslope — impulsive and continuous — profiled corridor approach,
football fly-around, retreat) in `guidance.rs` / `glideslope.rs` /
`profiles.rs`; the RPO attitude modes (`TargetPointing`, `PortAlignment`)
implementing the ADCS `AttitudeGuidance` seam (implementations live in
`adcs/guidance/rpo_modes.rs` — the adcs layer owns them because
`GuidanceModeConfig` / `GuidanceModeRegistry` carry and construct them,
keeping the dependency direction rpo → adcs; `attitude_modes.rs`
re-exports them on the rpo-facing path); the
declarative phase sequencer with exit rules and abort policy
(`sequencer.rs`); the relative-navigation seam with the truth-passthrough
baseline (`navigation.rs`); the impulsive burn executor plus delta-v
ledger (`burns.rs`); and the closed-loop RPO run layer (`simulation/`)
driving target ephemeris, navigation, sequencer, translational guidance,
burns, and the chaser `FswPipeline` per control tick. K4 HISTORY: the
standalone `RpoSimulationService` (validate/prepare/run,
`run_observed("rpo.simulate", ...)`) was deleted at the K4 cutover — the
layer survives as the pure-FSW `RpoComponentCompiler` +
`RpoFswRuntime` pair driven by the unified simulation kernel
(`RpoComponent`, `native/core/src/simulation/rpo.rs`).

Everything here is native-core domain code: no serde, no PyO3. Consumers:
M10 (safety events, corridor/KOZ envelopes, capture detection, `RcsFinite`
burns) consumes `PortRelativeState` and `DockingPort` for capture-box
evaluation, and extends `RelativeNavConfig` with noisy range/bearing
navigation behind the `RelativeNavigation` seam.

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
- **Authoritative-state echoes (response surface DELETED by K6)**: pre-K6
  the response's `final_chaser_state_flat` repeated the full terminal
  chaser object state, and `RpoComponent::tick` re-published the per-tick
  authoritative object state as a component-state sample on
  `StateChannel::RelativeMotion`. K6 deleted both (frozen convention 7 —
  the trace is the only consumer surface): `RpoComponentRunResponse`
  carries no authoritative absolute state, and
  `StateChannel::RelativeMotion` carries FSW-derived relative-nav
  telemetry only. The `RpoTelemetry` LVLH and target/chaser inertial
  series are KEPT (DECIDED) as DERIVED NAV TELEMETRY — reconstructed from
  truth for analysis, never an authoritative channel. Authoritative
  absolute state is read from the kernel trace instead:
  `SpacecraftRun::object_state_samples()` (Python
  `SpacecraftSimulationResult.object_state_samples` plus the
  `object_state_array` / `object_state_layout` views). Pinned by
  `native/core/tests/unified_engine_refactor.rs` (terminal kernel-trace
  pins + `RelativeMotion` emptiness + the trace-only contract test).

### FROZEN Conventions added by M9

- **`TranslationalCommand` contract**
  (`native/core/src/dynamics/rpo/guidance.rs:39`): every per-tick
  translational guidance command is `Coast`, `Impulse { dv_lvlh_km_s }`,
  or `VelocitySetpoint { v_lvlh_km_s }` — all quantities in the target
  LVLH frame, km and km/s. A `VelocitySetpoint` is realized by the run
  loop as a per-tick corrective `VelocityMatch` impulse
  `dv = v_setpoint − v_rel` (skipped below `MIN_COMMAND_DV_KM_S = 1e-15`
  km/s — the K4 rename of `MIN_SETPOINT_DV_KM_S`, now also the impulse
  coast floor; a numerically-zero correction coasts instead of erroring
  at the executor's null-burn gate,
  `native/core/src/dynamics/rpo/simulation/service.rs:209`).
- **First-tick-at-or-after impulse timing**: a scheduled impulse fires at
  the FIRST `command` call whose `phase_elapsed_s` is at or after the
  scheduled epoch (right-continuous). The impulsive glideslope quantizes
  each leg's arrival onto the control-tick grid —
  `quantize_to_tick(epoch, dt) = ceil(epoch/dt)·dt`
  (`native/core/src/dynamics/rpo/glideslope.rs:178`) — so waypoints are
  reached exactly at command ticks.
- **Hablani exponential glideslope profile** (Hablani/Tapper/Dabney, JGCD
  25(3) 2002; `native/core/src/dynamics/rpo/glideslope.rs:1`-`:35`): with
  arrival point `pT`, activation position `p0`, line unit
  `u = (p0 − pT)/|p0 − pT|`, and distance-to-go `rho = (p − pT)·u`, the
  commanded range rate is affine in range,
  `rho_dot(rho) = a·rho + rho_dot_T` with
  `a = (rho_dot_0 − rho_dot_T)/rho0`; closed forms
  `rho(t) = rho0·e^(a·t) + (rho_dot_T/a)(e^(a·t) − 1)` and total duration
  `T = ln(rho_dot_T/rho_dot_0)/a`. FROZEN sign convention: rates are
  NEGATIVE closing, `rho_dot_0 < rho_dot_T < 0` (the approach
  decelerates), so `a < 0`. The impulsive law schedules `N` glide
  impulses at `t_k = k·T/N` plus a terminal null impulse at `T`; each leg
  re-targets from the CURRENT estimated state to the next closed-form
  waypoint `pT + rho(t_(k+1))·u`.
- **THE named delta-v conversion point**: `BurnExecutor::execute`
  (`native/core/src/dynamics/rpo/burns.rs:129`) is the ONLY
  LVLH-to-inertial delta-v conversion:
  `c_li = rsw_basis_from_rv(target_r, target_v)` has ROWS R, S, W in
  inertial axes, so `dv_inertial = transpose(c_li) · dv_lvlh`. The
  impulse mutates the inertial-velocity block (indices 3..6 of the frozen
  coupled canonical layout, `COUPLED_VELOCITY_INDICES`,
  `native/core/src/dynamics/rpo/burns.rs:39`) at the tick boundary,
  right-continuously — BEFORE the tick's truth segment.
- **Burns plan from PRE-burn relative-navigation estimates**: the
  navigation estimate feeding the sequencer and the translational
  guidance is computed from the boundary truth BEFORE the burn is applied
  (`native/core/src/dynamics/rpo/simulation/service.rs:19`-`:23`, `:528`).
- **Sequencer step order** (`RpoSequencer::step`,
  `native/core/src/dynamics/rpo/sequencer.rs:358`): (1) the
  delta-v-budget abort check runs FIRST and is ONE-SHOT — once it has
  routed into the abort phase, the monotone total staying above the
  budget does not re-trigger (the abort/retreat response may spend
  delta-v); a breach FIRST detected inside the abort phase still
  terminates; (2) the active phase's exit rules evaluate with OR
  semantics — the first satisfied rule BY INDEX wins; (3) the phase
  timeout. Budget and timeout share one abort routing (`route_abort`):
  a breach OUTSIDE the declared abort phase transitions into it; a
  breach inside it — or with no abort phase — terminates the run
  (latched `aborted` state, trigger named on `SequencerStep
  .abort_trigger`). The `HoldBox` rule requires CONTINUOUS containment:
  the single dwell timer starts on the first contained step and RESETS
  on any non-contained step (position outside the box OR speed above
  the ceiling); a phase declares AT MOST ONE `HoldBox` rule
  (`RpoPhaseSpec::validate` rejects more — they would corrupt the
  single shared dwell timer).
- **Terminal-record convention**: when the LAST phase's exit rule fires,
  the sequencer emits a `PhaseTransitionRecord` whose `to_phase` equals
  `from_phase` (`complete`, phase index unchanged) — the sequence
  completed, no phase was entered
  (`native/core/src/dynamics/rpo/sequencer.rs:182`-`:187`, `:427`).
- **One-tick-late budget enforcement**: budget checking is NOT in the
  burn executor — the sequencer polls `BurnExecutor::total_dv_km_s` at
  its NEXT step, so a breaching burn is caught one tick after it
  executed (`native/core/src/dynamics/rpo/burns.rs:12`-`:14`, `:95`).
- **`RpoFswRuntime` frozen per-tick order** (K4 successor of the M9
  `RpoSimulationService` order; the labeled list lives in the module doc,
  `native/core/src/dynamics/rpo/simulation/service.rs:37`-`:121`): for
  tick `k` at the multiplicative `t_k = t_start + k·dt` — (a) PRE-burn
  boundary truth from the authoritative chaser `ObjectState` (pending
  pipeline truths from the latest `[t_(k-1), t_k]` dense interval), (b)
  target ephemeris sample, (B2) TRUTH relative state, (B3) capture step,
  (B4) safety boundary step, (c) PRE-burn relative navigation estimate,
  (C2) passive-abort screen, (d) sequencer step (or forced abort;
  completion/abort end the run; a phase change rebuilds the translational
  guidance anchored at `t_k`, cancels any active finite burn, and swaps a
  fresh single-entry `ModeManager` plus a controller reset), (e)
  translational guidance command then burn resolution against a SCRATCH
  copy — the kernel realizes the staged resolved delta-v in the lane
  dynamics component, (f) the guidance-target slot set from the target
  sample then one pipeline tick on the PRE-burn pending truths, (F2)
  active finite-burn throttle overwrite, (g) recorders (adcs row, nav row
  + events, raw sensor rows via the SAME `SensorTelemetryRecorder` seam as
  the ADCS component runtime, RPO row). K4 HISTORY: the old step (h) —
  held-command swap +
  FSW-side truth segment — is GONE; truth stepping belongs to the lane
  dynamics component.
- **Per-tick target ephemeris and target identity (K4/K06)**: the M9
  "target-first" prepare-time whole-span target propagation is DELETED.
  Every RPO component has one mandatory target object id; missing targets fail
  simulation compilation, and no targetless runtime branch exists. At each
  tick the component reads that lane's authoritative `ObjectState` and
  `TrajectoryInterval`. Translation, attitude, and body rate come from that
  target truth by default. A configured `RpoTargetAttitudeConfig` is an
  explicit scripted replacement for attitude/rate only, and the response
  records `authoritative_object_state` or `scripted_override` provenance
  (`RpoComponent::target_ephemeris_from_context` →
  `RpoFswRuntime::set_target_ephemeris`,
  `native/core/src/dynamics/rpo/simulation/service.rs:609`); a tick or
  finish without one is a hard runtime error.
- **Single-mu decision**: the request carries ONE central-body
  gravitational parameter, `target.mu_km3_s2`; it drives the CW guidance
  model's mean motion (vis-viva semi-major axis,
  `native/core/src/dynamics/rpo/simulation/service.rs:354`-`:363`) and
  must agree with the lane truth models.
- **v1 posture (documented, frozen)**: cross-phase attitude transitions
  are NOT slew-wrapped — each phase gets a fresh single-entry
  `ModeManager`, and a manager's first activation never slews (slew
  shaping applies only WITHIN one manager's timeline,
  `build_phase_mode_manager`,
  `native/core/src/dynamics/rpo/simulation/service.rs:1476`-`:1489`);
  impulsive burns plus the M10 `RcsFinite` finite-burn extension
  (`burns.rs:10`); CW assumes a near-circular target — closed-loop
  re-targeting (every burn re-plans from the current navigation
  estimate) absorbs the model error.

## Native Core

### Source Files

- `native/core/src/dynamics/rpo/mod.rs` — module home + frozen-convention
  doc header + re-exports
- `native/core/src/dynamics/rpo/cw.rs` — `RelativeMotionModel` trait,
  `CwModel` (closed-form CW/HCW STM, propagation, two-impulse targeting)
- `native/core/src/dynamics/rpo/relative.rs` — `RelativeState` (target LVLH)
  and `PortRelativeState` (port-to-port, SI meters)
- `native/core/src/dynamics/rpo/target_ephemeris.rs` — `TargetEphemeris`
  trait, authoritative/scripted/recorded attitude sources,
  `TrajectoryTargetEphemeris`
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
| `RelativeMotionModel` (trait) | `native/core/src/dynamics/rpo/cw.rs:43` | Linearized relative-motion strategy over the target LVLH frame: `name()`, `stm(dt_s)`, `propagate(state, dt_s)`; Yamanaka–Ankersen is the named v2 drop-in behind this trait |
| `CwModel` | `native/core/src/dynamics/rpo/cw.rs:56` | Clohessy–Wiltshire model parameterized by the target mean motion (rad/s); `Copy` value type |
| `CwTwoImpulseSolution` | `native/core/src/dynamics/rpo/cw.rs:273` | Two-impulse transfer solution (LVLH, km/s): `dv1_lvlh_km_s`, `dv2_lvlh_km_s`, transfer departure/arrival velocities, `total_dv_km_s` (all fields public, output style) |
| `RelativeState` | `native/core/src/dynamics/rpo/relative.rs:122` | Chaser relative to target: LVLH position (km) / velocity (km/s), range (km), range rate (km/s, positive opening), `q_rel` (chaser-body → target-body, canonicalized), `omega_rel_b_rad_s` (chaser body frame); pure computed-output struct, all fields public |
| `PortRelativeState` | `native/core/src/dynamics/rpo/relative.rs:248` | Port-to-port relative state in SI meters: axial/lateral offset (m), closing rate (m/s, positive closing), boresight misalignment (rad, zero when docking-facing anti-parallel), signed roll error (rad), relative body rate (rad/s) |
| `TargetEphemeris` (trait) | `native/core/src/dynamics/rpo/target_ephemeris.rs:61` | Time-parameterized target source: `state_at` (km, km/s), `attitude_at` (unit `q_bi`), `angular_rate_at` (rad/s body), `docking_port()`, `time_bounds()`; a co-propagating implementation behind this trait is the documented v2 extension point |
| `ScriptedAttitudeMode` | `native/core/src/dynamics/rpo/target_ephemeris.rs:83` | Scripted target attitude profiles: `LvlhHold`, `InertialHold { q_bi }`, `Spin { q0_bi, axis_b, rate_rad_s, t0_s }`, `SunPoint { boresight_b, reference_b, sun_position_km }` (four variants; manual `Debug` prints variant names only) |
| `TargetAttitudeSource` | `native/core/src/dynamics/rpo/target_ephemeris.rs:175` | Attitude source enum: `AuthoritativeState` reads pose/rate from a coupled rigid-body trajectory; `Scripted(...)` is an explicit override; `Recorded(...)` supplies an external history |
| `RecordedAttitudeSource` | `native/core/src/dynamics/rpo/target_ephemeris.rs:202` | Recorded attitude history: strictly increasing knots, unit quaternions, finite rates; shortest-arc `quat_slerp` between knots, componentwise-linear rates; the constructor pre-canonicalizes the quaternion sign chain so interpolation never crosses the antipode |
| `TrajectoryTargetEphemeris` | `native/core/src/dynamics/rpo/target_ephemeris.rs:329` | `TargetEphemeris` backed by an `Arc<Trajectory>` plus an attitude source and optional `DockingPort`; authoritative attitude requires a coupled rigid-body layout, while every source requires dimensional km and J2000-equivalent inertial axes |
| `SunPositionFn` | `native/core/src/dynamics/rpo/target_ephemeris.rs:33` | Type alias `Arc<dyn Fn(f64) -> LeibnizResult<[f64; 3]> + Send + Sync>`: time (s) → inertial sun position (km) |
| `DockingPort` | `native/core/src/mission/spacecraft.rs:444` | Body-fixed docking port (meters lever arm, unit orthogonal boresight/reference) — single home in the mission layer, documented in [spacecraft.md](spacecraft.md) |

### Public API

| Function / Method | Location | Description |
|--------------------|----------|-------------|
| `CwModel::new` | `native/core/src/dynamics/rpo/cw.rs:62` | Build from the target mean motion (rad/s); rejects non-finite / non-positive |
| `CwModel::from_mu_and_radius` | `native/core/src/dynamics/rpo/cw.rs:70` | Build from mu (km³/s²) and circular reference radius (km): `n = sqrt(mu/a³)` |
| `CwModel::mean_motion_rad_s` | `native/core/src/dynamics/rpo/cw.rs:95` | Getter: target mean motion (rad/s) |
| `CwModel::solve_two_impulse` | `native/core/src/dynamics/rpo/cw.rs:104` | Two-impulse CW rendezvous over a fixed TOF: partitions the STM into `[M N; S T]` blocks, guards `abs(det(n·N))` (nondimensionalized) above `1e-9` against the `n·tof = k·π` singularities, solves `N v_req = rf − M r0`, returns dv1/dv2/transfer velocities/total dv |
| `CwModel::stm` (`RelativeMotionModel`) | `native/core/src/dynamics/rpo/cw.rs:233` | Closed-form 6×6 CW STM over `dt_s` (negative dt allowed: backwards mapping); rejects non-finite dt |
| `CwModel::propagate` (`RelativeMotionModel`) | `native/core/src/dynamics/rpo/cw.rs:252` | `phi(dt) · state` for `[x, y, z, vx, vy, vz]` in km, km/s; rejects non-finite states |
| `CwModel::name` (`RelativeMotionModel`) | `native/core/src/dynamics/rpo/cw.rs:229` | Stable model identifier `"cw"` |
| `RelativeState::compute` | `native/core/src/dynamics/rpo/relative.rs:151` | Full relative state from inertial target/chaser states: LVLH position/velocity via the exact transport rate `cross3(r, v)/r²`, range/range-rate, `q_rel = canonicalize(conj(q_t) ⊗ q_c)`, relative body rate |
| `RelativeState::compute_translational` | `native/core/src/dynamics/rpo/relative.rs:212` | Translational-only variant (identity quaternions, zero rates) |
| `RelativeState::lvlh_state6` | `native/core/src/dynamics/rpo/relative.rs:234` | Pack `[x, y, z, vx, vy, vz]` (km, km/s) in the frozen RSW ordering consumed by `CwModel::propagate` |
| `PortRelativeState::compute` | `native/core/src/dynamics/rpo/relative.rs:280` | Port-to-port state: port inertial positions `r + C_BI(q)(p_b·1e-3)` and rigid-body point velocities `v + C_BI(q)(ω_b × p_b)·1e-3`, then axial/lateral offsets, closing rate, misalignment and signed roll error about the target approach axis — reported in SI meters via the named `1e3` conversion |
| `RecordedAttitudeSource::new` | `native/core/src/dynamics/rpo/target_ephemeris.rs:213` | Build from parallel arrays; validates lengths/knots/times/quaternions/rates and pre-canonicalizes the sign chain |
| `RecordedAttitudeSource::time_span` | `native/core/src/dynamics/rpo/target_ephemeris.rs:276` | Inclusive recorded span `(first, last)` (s) |
| `RecordedAttitudeSource::attitude_at` | `native/core/src/dynamics/rpo/target_ephemeris.rs:299` | Stored (sign-fixed) quaternion at exact knots, shortest-arc `quat_slerp` between knots; rejects out-of-span times |
| `RecordedAttitudeSource::angular_rate_at` | `native/core/src/dynamics/rpo/target_ephemeris.rs:310` | Componentwise-linear rate interpolation; rejects out-of-span times |
| `TrajectoryTargetEphemeris::new` | `native/core/src/dynamics/rpo/target_ephemeris.rs:349` | Build from `Arc<Trajectory>` + attitude source + optional port; validation mirrors `ReferenceOrbit::Sampled` and enforces the recorded-span coverage rule |
| `TrajectoryTargetEphemeris::state_at` (`TargetEphemeris`) | `native/core/src/dynamics/rpo/target_ephemeris.rs:650` | Trajectory `state_at` (Hermite when derivative rows exist) → `(r, v)`; the trajectory itself rejects out-of-span times |
| `TrajectoryTargetEphemeris::attitude_at` (`TargetEphemeris`) | `native/core/src/dynamics/rpo/target_ephemeris.rs:656` | Authoritative trajectory attitude, scripted-mode evaluation, or recorded interpolation (unit `q_bi`) |
| `TrajectoryTargetEphemeris::angular_rate_at` (`TargetEphemeris`) | `native/core/src/dynamics/rpo/target_ephemeris.rs:664` | Authoritative trajectory body rate, scripted-mode rate (exact for LVLH/InertialHold/Spin; finite-difference for SunPoint), or recorded interpolation |
| `TrajectoryTargetEphemeris::docking_port` (`TargetEphemeris`) | `native/core/src/dynamics/rpo/target_ephemeris.rs:672` | Optional target `DockingPort` |
| `TrajectoryTargetEphemeris::time_bounds` (`TargetEphemeris`) | `native/core/src/dynamics/rpo/target_ephemeris.rs:676` | Inclusive trajectory span `(t_min, t_max)` (s) |
| `quat_slerp` | `native/core/src/math/numerics/quaternion.rs:309` | Shortest-arc slerp addition to the quaternion home (unit-norm output, nlerp limit near identity) — full row in [attitude.md](attitude.md) |

### Internal API

| Item | Location | Description |
|------|----------|-------------|
| `det3` / `invert3` | `native/core/src/dynamics/rpo/cw.rs:186` / `:197` | Cofactor determinant and adjugate 3×3 inverse, private to `cw.rs` (mirrors `invert3` in `dynamics/attitude/rigid_body.rs`); `invert3` is defensive only (`abs(det)` floor `1e-300` plus an explicit NaN arm) — the caller's nondimensional guard already rejects near-singular systems |
| `CW_TWO_IMPULSE_MIN_ABS_DET` / `CW_SOLVE_MIN_ABS_DET` | `native/core/src/dynamics/rpo/cw.rs:30` / `:34` | Rejection threshold `1e-9` on `abs(det(n·N))` (dimensionless) and the `1e-300` defensive solve floor |
| `validate_inputs` | `native/core/src/dynamics/rpo/relative.rs:42` | Shared translational/quaternion validation for `RelativeState::compute` and `PortRelativeState::compute`; pre-checks the target orbit geometry because `rsw_basis_from_rv` silently falls back to identity rows on degenerate input |
| `relative_body_rate` | `native/core/src/dynamics/rpo/relative.rs:106` | `ω_rel = ω_c − quat_rotate_inv(q_rel, ω_t)` in the chaser body frame |
| `MIN_TARGET_RADIUS_KM` / `MIN_TARGET_ANGULAR_MOMENTUM` / `MIN_RANGE_KM` / `MIN_ROLL_PROJECTION` | `native/core/src/dynamics/rpo/relative.rs:28`-`:36` | Degeneracy floors: `1e-6` km target radius, `1e-12` km²/s angular momentum, `1e-12` km range (below which range rate reports zero), `1e-9` roll-reference projection |
| `ScriptedAttitudeMode::validate` | `native/core/src/dynamics/rpo/target_ephemeris.rs:118` | Construction-time parameter validation per variant (run by `TrajectoryTargetEphemeris::new`) |
| `RecordedAttitudeSource::bracket` | `native/core/src/dynamics/rpo/target_ephemeris.rs:283` | Bracketing knot lookup via `partition_point`; rejects out-of-span / non-finite times |
| `TrajectoryTargetEphemeris::lvlh_basis_at` | `native/core/src/dynamics/rpo/target_ephemeris.rs:436` | `(r, v, C_LI)` with explicit degeneracy errors (`abs(r) <= 1e-6` km, `abs(r × v) <= 1e-12`) instead of the silent `rsw_basis_from_rv` fallback |
| `TrajectoryTargetEphemeris::sun_point_attitude_at` | `native/core/src/dynamics/rpo/target_ephemeris.rs:456` | TRIAD construction: boresight onto the sun line, roll reference from inertial Z (inertial X fallback when nearly parallel), `C_BI = A_I A_Bᵀ` via `quat_from_dcm` |
| `TrajectoryTargetEphemeris::scripted_attitude_at` / `scripted_angular_rate_at` | `native/core/src/dynamics/rpo/target_ephemeris.rs:517` / `:546` | Per-mode attitude/rate evaluation; LVLH rate is the exact `cross3(r, v)/r²` mapped into body axes; SunPoint rate is a central finite difference with half-step `0.5` s clamped one-sided at the trajectory bounds |
| `SUN_POINT_RATE_HALF_STEP_S` / `TRIAD_PARALLEL_COS_MAX` | `native/core/src/dynamics/rpo/target_ephemeris.rs:48` / `:37` | Finite-difference half-step (0.5 s) and the TRIAD parallelism bound (`abs(cos) > 0.99` rejected/fallback) |
| `columns_matrix` | `native/core/src/dynamics/rpo/target_ephemeris.rs:683` | Column-vector matrix assembly helper |
| `require_unit_vec3` / `require_unit_quat` | `native/core/src/runtime/validation.rs:156` / `:176` | Unit-vector/quaternion validation helpers (with the shared `1e-9` unit tolerance) — hoisted out of `target_ephemeris.rs` into the shared runtime validation home |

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
  trajectory layout must be `Translational6`, `TranslationalMass7`, or a
  coupled `RigidBody`; `AuthoritativeState` specifically requires the coupled
  rigid-body layout with attitude/rate; units must be `DimensionalKm`
  (nondimensional/CR3BP rejected); frame axes must be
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

## M9 — RPO Guidance and Operation

### Overview

M9 closes the RPO loop on the M8 foundations: per-tick translational
guidance commands in the target LVLH frame behind the
`TranslationalGuidance` seam, the Hablani glideslope (impulsive and
continuous), corridor approach profiles, the RPO attitude modes on the
ADCS `AttitudeGuidance` seam, the declarative phase sequencer, the
truth-passthrough relative-navigation seam, the impulsive burn executor
with its delta-v ledger, and the closed-loop RPO run layer (since K4:
`RpoComponentCompiler` + `RpoFswRuntime`) that drives all of
it against the chaser `FswPipeline` — one truth segment per control tick,
exactly like the ADCS run loop. The ADCS-side seams M9 added (the
`GuidanceContext` target slot, the pipeline's
`set_guidance_target`/`replace_mode_manager`/`reset_controller`, the
`GuidanceModeConfig::TargetPointing`/`PortAlignment` variants, and the
crate-internal visibility raises) are documented in [adcs.md](adcs.md),
section "M9 — RPO Seams".

### Native Core

#### Source Files

- `native/core/src/dynamics/rpo/guidance.rs` — `TranslationalCommand`,
  `TranslationalGuidanceContext`, the `TranslationalGuidance` trait,
  `PhaseActivation`, `TranslationalGuidanceConfig`, the closed-set
  `TranslationalGuidanceRegistry`, and the coast / hold-point /
  transfer-to-hold / fly-around / retreat / profiled-approach laws
- `native/core/src/dynamics/rpo/glideslope.rs` — Hablani closed-form
  profile (`glideslope_range_at`, `glideslope_duration`) plus the
  impulsive and continuous glideslope guidance laws
- `native/core/src/dynamics/rpo/profiles.rs` — `ApproachProfile`
  (piecewise-linear closing-rate-vs-range corridor profile)
- `native/core/src/adcs/guidance/rpo_modes.rs` — `TargetPointing` and
  `PortAlignment` (ADCS `AttitudeGuidance` implementations reading the
  per-tick RPO guidance-target slot; owned by the adcs guidance layer so
  adcs never depends on `dynamics/rpo`), re-exported by
  `native/core/src/dynamics/rpo/attitude_modes.rs`
- `native/core/src/dynamics/rpo/sequencer.rs` — `RpoExitRule`,
  `RpoPhaseSpec`, `RpoAbortPolicy`, `ExitReason`,
  `PhaseTransitionRecord`, `SequencerStep`, `RpoSequencer`
- `native/core/src/dynamics/rpo/navigation.rs` — `RelativeNavigation`
  seam, `TruthRelativeNavigation`, `RelativeNavConfig`,
  `build_relative_navigation`
- `native/core/src/dynamics/rpo/burns.rs` — `BurnKind`, `BurnRecord`,
  `BurnExecutor` (THE LVLH-to-inertial delta-v conversion point)
- `native/core/src/dynamics/rpo/simulation/request.rs` —
  `RpoTargetAttitudeConfig`, `RpoTargetConfig`, `RpoChaserConfig`,
  `RpoComponentRunRequest` (validated executable input; K4 rename of
  `RpoSimulationRequest`)
- `native/core/src/dynamics/rpo/simulation/service.rs` —
  `PreparedRpoComponentRun`, `RpoComponentCompiler`, `RpoFswRuntime`
  (K4 pure-FSW strategy; replaced the deleted `PreparedRpoSimulation` /
  `RpoSimulationService` prepare/run split and its
  `run_observed("rpo.simulate", ...)` span)
- `native/core/src/dynamics/rpo/simulation/telemetry.rs` — `RpoTelemetry`
  SoA (derived nav telemetry since K6), crate-private
  `RpoTelemetryRecorder`, `RpoRunOutcome`, `RpoComponentRunResponse`
  (K4 rename of `RpoSimulationResponse`; K6 deleted its
  `final_chaser_state_flat` field)
- `native/core/tests/rpo_guidance_m9.rs`,
  `native/core/tests/rpo_attitude_modes_m9.rs`,
  `native/core/tests/rpo_sequencer_m9.rs`,
  `native/core/tests/rpo_simulation_m9.rs` — public-API integration tests
  (milestone key tests; see `validation/VALIDATION_MATRIX.md`)

#### Public Types

| Type | Location | Description |
|------|----------|-------------|
| `TranslationalCommand` | `native/core/src/dynamics/rpo/guidance.rs:39` | Per-tick translational command: `Coast`, `Impulse { dv_lvlh_km_s }`, `VelocitySetpoint { v_lvlh_km_s }` (target LVLH, km/s — frozen contract) |
| `TranslationalGuidanceContext` | `native/core/src/dynamics/rpo/guidance.rs:60` | Per-tick evaluation context: `t_s`, `phase_elapsed_s`, `control_dt_s`, and the PRE-burn `RelativeState` estimate |
| `TranslationalGuidance` (trait) | `native/core/src/dynamics/rpo/guidance.rs:75` | Translational guidance mode seam (Strategy, mirrors the ADCS `AttitudeGuidance`): stable `mode_id` + `command(ctx)`; fails explicitly on degenerate input, never silently coasts |
| `PhaseActivation` | `native/core/src/dynamics/rpo/guidance.rs:92` | Snapshot captured when a phase activates (`t_activation_s` + LVLH state) — glideslope/transfer laws anchor their plans to it |
| `TranslationalGuidanceConfig` | `native/core/src/dynamics/rpo/guidance.rs:107` | Declarative mode config: `Coast`, `HoldPoint`, `TransferToHold`, `GlideslopeImpulsive`, `GlideslopeContinuous`, `ProfiledApproach`, `FlyAround`, `Retreat` |
| `TranslationalGuidanceRegistry` | `native/core/src/dynamics/rpo/guidance.rs:271` | Closed-set registry: config + CW model + activation snapshot in, boxed mode out; compile-checked match with NO wildcard arm |
| `CoastGuidance` | `native/core/src/dynamics/rpo/guidance.rs:355` | Always `Coast` (frozen id `coast`) |
| `HoldPointGuidance` | `native/core/src/dynamics/rpo/guidance.rs:377` | Station-keeping (frozen id `hold_point`): every `correction_period_s` (first-tick-at-or-after), solve a CW two-impulse return to the hold point at rest over one period and fire `dv1`; an exactly-zero correction (CW equilibrium, on station) coasts — equilibrium holds spend no delta-v |
| `TransferToHoldGuidance` | `native/core/src/dynamics/rpo/guidance.rs:472` | CW two-impulse transfer (frozen id `transfer_to_hold`): departure impulse at the first tick, optional mid-course re-target at half TOF, arrival null impulse at TOF; each burn re-plans from the CURRENT pre-burn estimate over the remaining TOF |
| `GlideslopeImpulsiveGuidance` | `native/core/src/dynamics/rpo/glideslope.rs:184` | Hablani multi-impulse glideslope (frozen id `glideslope_impulsive`): `N` glide impulses at `k·T/N` plus the terminal null; legs re-target to closed-form waypoints quantized onto the tick grid |
| `GlideslopeContinuousGuidance` | `native/core/src/dynamics/rpo/glideslope.rs:382` | Continuous glideslope (frozen id `glideslope_continuous`): velocity setpoint `a·rho + rho_dot_T` along the line plus lateral damping `−0.01/s · lateral` (internal `LATERAL_GAIN_PER_S`); distance-to-go clamps at zero past the arrival plane |
| `ProfiledApproachGuidance` | `native/core/src/dynamics/rpo/guidance.rs:816` | Corridor approach (frozen id `profiled_approach`): pure pursuit toward the aim point at the profiled closing rate; zero setpoint below `MIN_PURSUIT_RANGE_KM = 1e-9` km |
| `FlyAroundGuidance` | `native/core/src/dynamics/rpo/guidance.rs:648` | Football fly-around (frozen id `fly_around`): one injection impulse onto the drift-free 2x1 CW ellipse (`vy+ = −2·n·x0`, `vx+ = n·sqrt(Ax² − x0²)`, positive root), then coast |
| `RetreatGuidance` | `native/core/src/dynamics/rpo/guidance.rs:770` | Open-loop retreat (frozen id `retreat`): constant velocity setpoint `direction · rate` every tick |
| `ApproachProfile` | `native/core/src/dynamics/rpo/profiles.rs:17` | Piecewise-linear closing-rate-vs-range profile (ISS/Gates-style): knots `(range_km, closing_rate_km_s)` strictly decreasing in range; linear interpolation between brackets, clamped to end knots outside the span; non-finite/non-positive ranges clamp to the last (slowest) knot rate |
| `TargetPointing` | `native/core/src/adcs/guidance/rpo_modes.rs:105` | RPO attitude mode (frozen id `target_pointing`): TRIAD-style construction pointing `boresight_b` at the target's center of mass, `secondary_b` resolving roll toward the target orbit normal; `omega_ref` from the LOS rate `(d × dv)/|d|²` (a named NO-conversion point) mapped into reference axes |
| `PortAlignment` | `native/core/src/adcs/guidance/rpo_modes.rs:204` | RPO attitude mode (frozen id `port_alignment`): chaser docking boresight anti-parallel to the target port boresight, chaser reference resolving roll against the port reference; `q_ri = canonicalize(q_target ⊗ q_align)`, exact rigid-chase rate `omega_ref = Aᵀ·omega_target` |
| `RpoExitRule` | `native/core/src/dynamics/rpo/sequencer.rs:28` | Phase exit rule: `RangeBelow` / `RangeAbove` (strict compares), `ElapsedInPhase` (fires at or above the dwell), `HoldBox` (continuous containment inside an LVLH box below a speed ceiling for `hold_s`) |
| `RpoPhaseSpec` | `native/core/src/dynamics/rpo/sequencer.rs:107` | One declarative phase: name + translational config + attitude config + exit rules (OR semantics; empty means never self-exits) + optional `max_duration_s` timeout |
| `RpoAbortPolicy` | `native/core/src/dynamics/rpo/sequencer.rs:168` | Run-level abort policy: optional delta-v budget (km/s) + optional abort-phase index (`None` means abort triggers terminate the run) |
| `ExitReason` | `native/core/src/dynamics/rpo/sequencer.rs:188` | Why a phase exited: `RuleSatisfied { rule_index }`, `PhaseTimeout`, `DvBudgetExceeded` |
| `PhaseTransitionRecord` | `native/core/src/dynamics/rpo/sequencer.rs:214` | One transition: time, `from_phase`, `to_phase` (equal on the terminal completion record — frozen), reason |
| `SequencerStep` | `native/core/src/dynamics/rpo/sequencer.rs:228` | One step's result: active phase index, `phase_changed`, optional transition record, `complete`, `aborted` (latched) |
| `RpoSequencer` | `native/core/src/dynamics/rpo/sequencer.rs:253` | Tick-driven phase sequencer — deterministic pure logic, no RNG; the frozen step order lives in `step` (see FROZEN conventions) |
| `RelativeNavigation` (trait) | `native/core/src/dynamics/rpo/navigation.rs:44` | Relative-navigation seam: `nav_id` + `estimate(chaser truth, target r/v/q/omega)` returning a `RelativeState`; noisy range/bearing and a CW relative EKF are the M10+ extension points |
| `TruthRelativeNavigation` | `native/core/src/dynamics/rpo/navigation.rs:69` | Truth passthrough (frozen id `truth`): `estimate` is exactly `RelativeState::compute` on the truth inputs — zero noise, zero state |
| `RelativeNavConfig` | `native/core/src/dynamics/rpo/navigation.rs:169` | Declarative navigation config (closed set; M9 has only `Truth`) |
| `BurnKind` | `native/core/src/dynamics/rpo/burns.rs:43` | How a burn was computed: `Impulse` (planned delta-v) or `VelocityMatch` (setpoint-correction / arrival null) — applied identically |
| `BurnRecord` | `native/core/src/dynamics/rpo/burns.rs:54` | One ledger entry: time, phase index/name, kind, `dv_lvlh_km_s`, `dv_inertial_km_s`, `dv_mag_km_s` |
| `BurnExecutor` | `native/core/src/dynamics/rpo/burns.rs:82` | Applies impulses to the chaser flat truth state and keeps the cumulative delta-v ledger; `execute` is THE LVLH-to-inertial conversion point (see FROZEN conventions) |
| `RpoTargetAttitudeConfig` | `native/core/src/dynamics/rpo/simulation/request.rs:76` | Explicit target attitude/rate override (`Scripted(ScriptedAttitudeMode)`); absence means authoritative target-lane truth |
| `RpoTargetAttitudeProvenance` | `native/core/src/dynamics/rpo/simulation/request.rs:85` | Run-visible source identity: `AuthoritativeObjectState { object_id }` or `ScriptedOverride { object_id, mode }` |
| `RpoTargetConfig` | `native/core/src/dynamics/rpo/simulation/request.rs:149` | Mandatory target object identity, the single-mu and initial orbit used as a-priori FSW knowledge, optional explicit attitude override, and optional `DockingPort` |
| `RpoChaserConfig` | `native/core/src/dynamics/rpo/simulation/request.rs:195` | Chaser vehicle, FSW-ONLY: coupled `RigidBodySpec` plant knowledge (allocator/estimator geometry), the FSW's A-PRIORI relative-state anchor in target LVLH (`r0_lvlh_km`, `v0_lvlh_km_s` — consumed by the compiler's phase activation, NOT authoritative truth; truth is the kernel-seeded lane `ObjectState`), and the full ADCS FSW surface (estimator, sensors, environment, controller, allocator, slew, CMG allocator, momentum manager). K5 deleted the truth seeds `q0_bi`/`omega0_b_rad_s`/`wheel_momenta0_nms`/`mass0_kg` — the initial rigid-body truth state lives on the parent `SpacecraftState` |
| `RpoComponentRunRequest` | `native/core/src/dynamics/rpo/simulation/request.rs:433` | Validated FSW-only executable input (K4 rename of `RpoSimulationRequest`): target + chaser + phases + abort policy + navigation config + safety + docking + burn model + tick grid + master seed. K5 deleted the truth-segment integrator (and `default_integrator`) — truth integration is a lane property (simulation-level `PropagationOptions`) |
| `PreparedRpoComponentRun` | `native/core/src/dynamics/rpo/simulation/service.rs:217` | Prepared (compiled) RPO component run — K4 pure FSW: assembled chaser `FswPipeline` + the RPO guidance stack (sequencer, burn executor, navigation, CW model, safety/capture/finite-burn configs), tick grid, seed (fields crate-internal). Replaced the K4-deleted `PreparedRpoSimulation`, which still owned target ephemeris + concrete chaser `RigidBodyDynamics` truth |
| `RpoFswRuntime` | `native/core/src/dynamics/rpo/simulation/service.rs:273` | Kernel-owned execution state for one prepared RPO component (K4 pure-FSW strategy): reads kernel truth + the per-tick cross-object target ephemeris, runs the frozen per-tick order, stages actuator/translational commands + telemetry. Replaced the K4-deleted `RpoSimulationService` orchestration boundary (the unified kernel drives it through `RpoComponent`) |
| `RpoComponentCompiler` | `native/core/src/dynamics/rpo/simulation/service.rs:335` | Compile boundary (unit struct): `prepare(Validated<RpoComponentRunRequest>)` in the frozen order — CW mean motion first, then pipeline, sequencer/executor/nav/guidance, M10 seams |
| `RpoTelemetry` | `native/core/src/dynamics/rpo/simulation/telemetry.rs:52` | RPO SoA telemetry (one row per executed tick plus the terminal sample): times, LVLH relative position/velocity, range, range rate, active phase index, target/chaser inertial series — ALL relative/inertial series are DERIVED NAV TELEMETRY (K6, DECIDED: kept, reconstructed from truth for analysis; never an authoritative state channel) |
| `RpoRunOutcome` | `native/core/src/dynamics/rpo/simulation/telemetry.rs:366` | How the run ended: `SequenceComplete`, `SpanComplete`, `Aborted { reason }` |
| `RpoComponentRunResponse` | `native/core/src/dynamics/rpo/simulation/telemetry.rs:408` | Response: target-attitude provenance + RPO derived nav telemetry + chaser `AdcsTelemetryView` + `NavTelemetry` + `sensors` (`Vec<SensorTelemetry>` — the RPO mirror of the ADCS component's raw per-sensor measurement export, recorded at the same `SensorTelemetryRecorder` seam with identical due-tick/`valid`/hold semantics; empty = no chaser sensors) + burn ledger + phase transitions + safety events + optional capture summary + outcome + `total_dv_km_s` + `t_final_s` + seed. K6 deleted `final_chaser_state_flat` — the response carries NO authoritative absolute state (frozen convention 7); terminal truth is read from the run's `object_state_samples` trace |

All are re-exported from `native/core/src/dynamics/rpo/mod.rs:35`-`:59`
(the simulation types via
`native/core/src/dynamics/rpo/simulation/mod.rs:13`-`:17`).

#### Public API

| Function / Method | Location | Description |
|--------------------|----------|-------------|
| `TranslationalGuidanceConfig::validate` | `native/core/src/dynamics/rpo/guidance.rs:199` | Structural validation (finiteness, positivity, rate ordering, knot structure); the registry re-runs it and adds the CW-dependent checks (singular-TOF probes, activation geometry) |
| `TranslationalGuidanceRegistry::build` | `native/core/src/dynamics/rpo/guidance.rs:284` | Config + `CwModel` + `PhaseActivation` into a boxed `TranslationalGuidance`; NO wildcard arm |
| `TranslationalGuidance::command` | `native/core/src/dynamics/rpo/guidance.rs:83` | Evaluate the tick's translational command (see the per-law rows above) |
| `HoldPointGuidance::new` / `TransferToHoldGuidance::new` | `native/core/src/dynamics/rpo/guidance.rs:394` / `:497` | Constructors probe a unit-offset CW two-impulse solve over the correction period / TOF (and half TOF with mid-course) so singular periods are rejected at construction, not on the first tick |
| `FlyAroundGuidance::new` / `RetreatGuidance::new` / `ProfiledApproachGuidance::new` | `native/core/src/dynamics/rpo/guidance.rs:707` / `:778` / `:825` | Per-law constructors (amplitude/offset feasibility, unit retreat direction within `1e-6`, finite destination) |
| `glideslope_range_at` | `native/core/src/dynamics/rpo/glideslope.rs:134` | Closed-form Hablani range `rho(t)`; the equal-rates limit `a == 0` degrades to the linear profile; assumes inputs pre-validated (degenerate inputs propagate NaN) |
| `glideslope_duration` | `native/core/src/dynamics/rpo/glideslope.rs:154` | Closed-form total duration `T = ln(rho_dot_T/rho_dot_0)/a`; rejects non-positive `rho0` and non-closing/degenerate rate pairs |
| `GlideslopeImpulsiveGuidance::new` / `GlideslopeContinuousGuidance::new` | `native/core/src/dynamics/rpo/glideslope.rs:228` / `:403` | Constructors: geometry from the activation snapshot (rejects activation within `1e-9` km of the arrival point), rate-pair validation, and (impulsive) a leg-time singular-TOF probe |
| `ApproachProfile::new` / `closing_rate_at` / `knots` | `native/core/src/dynamics/rpo/profiles.rs:29` / `:73` / `:98` | Validated knot list; interpolated/clamped rate lookup; knot accessor |
| `TargetPointing::new` / `PortAlignment::new` | `native/core/src/adcs/guidance/rpo_modes.rs:121` / `:220` | Axis validation: finite, unit within `1e-9`, not nearly parallel (`abs(cos)` at most `0.999999`) |
| `TargetPointing::reference` / `PortAlignment::reference` (`AttitudeGuidance`) | `native/core/src/adcs/guidance/rpo_modes.rs:142` / `:241` | Evaluate the RPO attitude reference from the `GuidanceContext` target slot; both fail explicitly when the slot is absent (an ADCS-only lane never populates it) |
| `RpoExitRule::validate` / `RpoPhaseSpec::validate` / `RpoAbortPolicy::validate` | `native/core/src/dynamics/rpo/sequencer.rs:69` / `:129` / `:181` | Structural validation (finite/positive thresholds, non-empty trimmed name, nested config validation, positive-finite budget/timeout) |
| `RpoSequencer::new` | `native/core/src/dynamics/rpo/sequencer.rs:284` | The single home for the phase-list rules: non-empty phases, per-phase validation, abort policy, abort-phase index strictly below `phases.len()` (the request validation probes it) |
| `RpoSequencer::initialize` | `native/core/src/dynamics/rpo/sequencer.rs:326` | Reset to phase 0 at the run start time; clears the hold-dwell timer and the latched abort state |
| `RpoSequencer::step` | `native/core/src/dynamics/rpo/sequencer.rs:438` | One control tick in the FROZEN order (budget abort, exit rules OR by index, timeout — see FROZEN conventions) |
| `RpoSequencer::phases` / `active_phase` | `native/core/src/dynamics/rpo/sequencer.rs:314` / `:319` | Accessors |
| `RelativeNavConfig::validate` / `build_relative_navigation` | `native/core/src/dynamics/rpo/navigation.rs:178` / `:340` | Config validation; config into boxed navigation (compile-checked match, no wildcard arm) |
| `BurnExecutor::new` / `total_dv_km_s` / `records` / `into_records` | `native/core/src/dynamics/rpo/burns.rs:92` / `:102` / `:107` / `:112` | Empty-ledger constructor; cumulative delta-v (polled by the sequencer — one tick late, frozen); chronological ledger accessors |
| `BurnExecutor::execute` | `native/core/src/dynamics/rpo/burns.rs:136` | THE frozen LVLH-to-inertial conversion + right-continuous velocity-block mutation + ledger append (see FROZEN conventions and Validation Rules) |
| `RpoTargetAttitudeConfig::validate` / `RpoTargetConfig::validate` / `RpoChaserConfig::validate` | `native/core/src/dynamics/rpo/simulation/request.rs:91` / `:157` / `:238` | Request-boundary validation (see Validation Rules added by M9) |
| `RpoComponentRunRequest::validate` (`Validatable`) | `native/core/src/dynamics/rpo/simulation/request.rs:464` | Full request validation (see Validation Rules added by M9). K5 deleted `default_integrator` along with the request's truth-segment integrator field — the frozen DOP853 defaults live with the assess/simulation truth-integration options, not on FSW requests |
| `RpoComponentCompiler::prepare` | `native/core/src/dynamics/rpo/simulation/service.rs:347` | Compile a `Validated` request in the frozen order: CW mean motion first (vis-viva about the single mu), then FSW pipeline, sequencer/executor/navigation, initial-phase guidance, M10 seams (safety monitor, capture detector, finite-burn planner, noisy nav). K4 deleted the prepare-time target-ephemeris propagation and the chaser truth construction (LVLH-offset inversion) — truth is the kernel-seeded lane `ObjectState`; the `r0_lvlh_km`/`v0_lvlh_km_s` anchor feeds only the FSW phase activation |
| `RpoFswRuntime::new` | `native/core/src/dynamics/rpo/simulation/service.rs:531` | Build the runtime from a prepared run; precomputes per-condition safety ids via `condition.condition_id(index)` |
| `RpoFswRuntime::set_target_ephemeris` | `native/core/src/dynamics/rpo/simulation/service.rs:609` | Install the per-tick cross-object target ephemeris (`RpoComponent::target_ephemeris_from_context`); a tick or finish without one is a hard runtime error |
| `RpoFswRuntime::observe_located_safety_events` / `armed_safety_condition_indices` | `native/core/src/dynamics/rpo/simulation/service.rs:623` / `:701` | Consume dynamics-located armed-event hits at the next tick boundary (Terminate latches the early `KozViolation` + terminal override state; Abort latches the forced abort); publish the per-tick armed condition indices (advanced ticks only) |
| `RpoFswRuntime::advance_next_tick` | `native/core/src/dynamics/rpo/simulation/service.rs:718` | One tick of the FROZEN per-tick order against kernel truth; returns `false` on an early latch or when the span is exhausted |
| `RpoFswRuntime::finish` | `native/core/src/dynamics/rpo/simulation/service.rs:1142` | Terminal sample + validated `RpoComponentRunResponse`; an early outcome ignores the terminal args and uses the latched override/boundary state (tick-0 latches use `initial_terminal_reference` + `record_terminal_without_ticks`) |
| `RpoTelemetry::validate` / `len` / `is_empty` | `native/core/src/dynamics/rpo/simulation/telemetry.rs:108` / `:243` / `:248` | Parallel channel lengths, finite values, strictly increasing times |

#### Internal API (crate-private or module-private)

| Item | Location | Description |
|------|----------|-------------|
| `validate_glideslope_rates` | `native/core/src/dynamics/rpo/glideslope.rs:61` | `pub(crate)` shared rate-pair gate: both rates finite and strictly negative with `rho_dot_0 < rho_dot_T` (reused by `TranslationalGuidanceConfig::validate`) |
| `glideslope_geometry` | `native/core/src/dynamics/rpo/glideslope.rs:90` | Shared line geometry: unit vector `u`, initial distance-to-go `rho0` (rejected below `MIN_GLIDESLOPE_RANGE_KM = 1e-9` km), profile coefficient `a` |
| `quantize_to_tick` | `native/core/src/dynamics/rpo/glideslope.rs:178` | `ceil(epoch/dt)·dt` — the frozen first-tick-at-or-after quantization |
| `MIN_GLIDESLOPE_RANGE_KM` / `LATERAL_GAIN_PER_S` | `native/core/src/dynamics/rpo/glideslope.rs:50` / `:56` | Degenerate-activation floor (`1e-9` km) and the fixed continuous-law lateral damping gain (`0.01` 1/s — documented internal constant; the frozen M9 config carries no lateral-gain field) |
| `MIN_PURSUIT_RANGE_KM` / `UNIT_DIRECTION_TOL` | `native/core/src/dynamics/rpo/guidance.rs:32` / `:35` | Profiled-approach zero-setpoint floor (`1e-9` km) and the retreat-direction unit tolerance (`1e-6`) |
| `require_target` / `triad_columns` / `require_non_parallel` | `native/core/src/adcs/guidance/rpo_modes.rs:296` / `:86` / `:54` | Target-slot gate (errors name the mode and that only the RPO component lane populates the slot); frozen TRIAD column construction; near-parallel axis rejection (`PARALLEL_COS_MAX = 0.999999`, `rpo_modes.rs:41`; `require_unit_vec3` and its `1e-9` unit tolerance moved to the shared `runtime/validation.rs` home) |
| `RpoSequencer::route_abort` | `native/core/src/dynamics/rpo/sequencer.rs:340` | The shared budget/timeout abort routing (transition into the declared abort phase, or latch `aborted`) |
| `MIN_BURN_DV_KM_S` / `MIN_TARGET_RADIUS_KM` / `MIN_TARGET_ANGULAR_MOMENTUM` / `COUPLED_VELOCITY_INDICES` | `native/core/src/dynamics/rpo/burns.rs:26` / `:30` / `:33` / `:39` | Null-burn floor (`1e-15` km/s), LVLH degeneracy floors mirroring `rpo/relative.rs` (`1e-6` km, `1e-12` km²/s), and the frozen velocity-block indices `[3, 4, 5]` |
| `MIN_COMMAND_DV_KM_S` | `native/core/src/dynamics/rpo/simulation/service.rs:209` | Command coast floor (`1e-15` km/s; K4 rename of `MIN_SETPOINT_DV_KM_S`, now covering impulses AND setpoint corrections) — a numerically-zero delta-v coasts instead of erroring at the executor's null-burn gate |
| `build_phase_mode_manager` | `native/core/src/dynamics/rpo/simulation/service.rs:1476` | Single-entry `ModeTimeline` + `ModeManager` for one phase's attitude mode anchored at its entry time (a fresh manager's first activation never slews — the v1 cross-phase posture) |
| `guidance_target` | `native/core/src/dynamics/rpo/simulation/service.rs:1491` | Assemble the per-tick `RpoGuidanceTarget` from an ephemeris sample plus the docking port mapped onto the FSW-side `TargetPortGeometry` |
| `RpoTelemetryRecorder` | `native/core/src/dynamics/rpo/simulation/telemetry.rs:275` | Crate-private recorder mirroring `AocsTelemetryRecorder`: one row per tick plus the terminal row; `finish` validates — never emits an invalid view (`new`/`record`/`finish`, `:283`/`:315`/`:357`) |

### Validation Rules added by M9

Guidance and profile constructors:

- `TranslationalGuidanceConfig::validate`
  (`native/core/src/dynamics/rpo/guidance.rs:199`): finite hold/transfer/
  arrival points; strictly positive correction periods, TOFs, fly-around
  amplitudes, retreat rates; retreat direction unit within `1e-6`;
  glideslope rate pairs via `validate_glideslope_rates` (both strictly
  negative, `rho_dot_0 < rho_dot_T`); impulsive glideslope
  `impulse_count` at least 2; profiled-approach knots validate as an
  `ApproachProfile`
- `TranslationalGuidanceRegistry::build` re-runs the structural checks
  and adds the CW-dependent ones: `HoldPointGuidance` /
  `TransferToHoldGuidance` / `GlideslopeImpulsiveGuidance` probe a
  unit-offset CW two-impulse solve over the correction period / TOF (and
  half TOF with mid-course) / leg time `T/N`, surfacing the CW
  singular-TOF rejection at construction; glideslope laws reject an
  activation position within `1e-9` km of the arrival point; fly-around
  rejects `abs(x0)` above `amplitude/2` at activation (no real drift-free
  injection) (`guidance.rs:280`, `:386`, `:484`, `:622`,
  `glideslope.rs:219`, `:356`)
- `ApproachProfile::new`
  (`native/core/src/dynamics/rpo/profiles.rs:29`): at least 2 knots;
  ranges finite, positive, strictly decreasing (largest first); closing
  rates finite and strictly negative
- `glideslope_duration`
  (`native/core/src/dynamics/rpo/glideslope.rs:154`): `rho0` finite
  positive; rate pair valid; profile coefficient strictly negative finite

Attitude modes:

- `TargetPointing::new` / `PortAlignment::new`
  (`native/core/src/adcs/guidance/rpo_modes.rs:134`, `:233`): axes
  finite, unit within `1e-9`, not nearly parallel (`abs(cos)` at most
  `0.999999`)
- Reference evaluation rejects: a missing target slot (both modes, error
  names the mode); a missing port on the slot (`PortAlignment`);
  chaser-to-target range below `1e-9` km; target orbit normal `abs(r × v)`
  below `1e-12` km²/s (`rpo_modes.rs:142`, `:241`, `:296`)

Sequencer, navigation, burns:

- `RpoExitRule::validate`
  (`native/core/src/dynamics/rpo/sequencer.rs:65`): positive finite
  ranges/durations/speeds/dwells; finite hold-box center; positive finite
  half extents per axis
- `RpoPhaseSpec::validate` (`sequencer.rs:124`): non-empty trimmed name;
  translational and attitude configs validate; every exit rule validates
  (errors name the phase and rule index); positive-finite timeout when
  present
- `RpoSequencer::new` (`sequencer.rs:248`): non-empty phase list;
  `abort_phase_index` strictly below `phases.len()`;
  `RpoAbortPolicy::validate` requires a positive-finite budget when
  present
- `RpoSequencer::step` / `initialize` reject non-finite times and
  delta-v totals (`sequencer.rs:289`, `:358`)
- `BurnExecutor::execute`
  (`native/core/src/dynamics/rpo/burns.rs:129`) rejects — with NOTHING
  recorded and the state untouched: non-finite `dv_lvlh_km_s`; a
  non-coupled layout (no translational block); a `state_flat` length
  differing from `layout.dim()`; a degenerate target state (non-finite,
  radius at or below `1e-6` km, or parallel r/v — the LVLH frame is
  undefined; `rsw_basis_from_rv` would silently fall back to identity);
  a delta-v magnitude below `1e-15` km/s (callers must not emit null
  burns)

`RpoComponentRunRequest::validate`
(`native/core/src/dynamics/rpo/simulation/request.rs:464`):

- `RpoTargetConfig::validate` (`request.rs:170`): REUSES the
  `ReferenceOrbit::Kepler` orbit-geometry guards (single home for the
  rectilinear/parabolic/degenerate rejections), then adds the CW-scale
  RSW floors — target radius above `1e-3` km, angular momentum above
  `1e-12` km²/s; the attitude config and any docking port validate
- `RpoTargetAttitudeConfig::validate` (`request.rs:84`): unit
  quaternions/axes and finite scalars per scripted variant at the request
  boundary (defense in depth — `TrajectoryTargetEphemeris::new` re-runs
  the authoritative full rule set at prepare)
- `RpoChaserConfig::validate` (`request.rs:217`), mirroring the
  `AocsComponentRunRequest` FSW pairing rules: the chaser layout
  must be COUPLED (attitude-only rejected — burns need the translational
  block); finite LVLH a-priori anchor (`r0_lvlh_km`/`v0_lvlh_km_s` — the
  FSW activation anchor, not truth); an actuator suite is required with
  the primary-actuator minimums (CMG allocator needs at least 3 gimbal
  states, else at least 3 reaction wheels); magnetorquer suites need at
  least 3 devices; an RCS suite requires `has_mass`; `Srp` torque
  rejected (environment plumbing deferred — same rule as adcs);
  estimator/sensors/environment/controller/
  allocator/slew configs validate; MEKF requires a gyro; magnetometers
  require `environment.magnetic_field`; sun sensors require
  `environment.sun`; B-dot requires the field AND a magnetorquer; the
  momentum manager needs wheels plus at least one desaturation authority
  (MTQ path or RCS path with at least 3 thrusters). K5: the truth-seed
  rules (`mass0_kg` pairing, unit `q0_bi`, finite `omega0_b_rad_s`,
  suite-shaped `wheel_momenta0_nms`) are GONE with the deleted fields —
  the initial rigid-body truth state is validated on the parent
  `SpacecraftState` at lane construction. `SpacecraftState` has no
  actuator-suite knowledge, so the within-momentum-limits rule (an
  initial wheel momentum must not exceed that wheel's
  `max_momentum_nms`) RELOCATED to
  `RpoSpacecraftConfig::compile_chaser`
  (`native/core/src/simulation/rpo.rs`), mirroring
  `AdcsSpacecraftConfig::compile_request`
- Phase + abort validation is a `RpoSequencer::new` probe (single home;
  the probe is dropped and prepare rebuilds the real one); the
  navigation config validates; `SunPointing` anywhere in the phase list
  requires `chaser.environment.sun`
- `t_start_s` finite; `control_dt_s` positive finite; `tick_count` in
  `[1, MAX_ZOH_COMMAND_TICKS = 250_000]`; the control tick must stay
  above the f64 time-grid resolution across the run (4-ulp margin, as in
  adcs); the null-space unload gain must satisfy `k·dt` below 2 (discrete
  stability); the target orbit must be elliptical (vis-viva
  `2/r − v²/mu` positive finite — the CW mean motion must be
  well-defined); the K5-deleted truth-segment integrator took its
  tolerance/step checks with it (truth integration validates where it
  lives, on the simulation-level propagation options)
- `RpoComponentCompiler::prepare` re-derives the vis-viva guard
  (`native/core/src/dynamics/rpo/simulation/service.rs:354`-`:363`);
  `RpoFswRuntime::advance_next_tick` rejects a stale or missing dense
  interval (staleness pin `interval.end_time_s == t_k` within `1e-9` s)
  and a missing target ephemeris (K4: the whole-span target-grid and
  FSW-side truth-segment gates went with the deleted prepare/run split)
- `RpoTelemetry::validate`
  (`native/core/src/dynamics/rpo/simulation/telemetry.rs:108`): every
  channel matches the `times_s` length; finite values; strictly
  increasing times

## M10 — RPO Safety, Docking, and 6DOF Burns

### Overview

M10 adds the safety, docking-capture, finite-burn, and noisy-navigation
layer on the M9 closed loop. Safety conditions are declarative
POSITIVE-SAFE margin functions (`native/core/src/dynamics/rpo/safety.rs`):
keep-out zones (sphere / axis-aligned LVLH ellipsoid), approach-corridor
cone containment inside an activation range, closing-rate envelopes
(piecewise-linear maximum closing rate vs range, internally reusing the
frozen `ApproachProfile`), and informational range crossings. The
`SafetyMonitor` evaluates every condition margin at each tick boundary on
the TRUTH relative state, records boundary-crossing
events, and reports the lowest-index unlatched Terminate/Abort violation.
Every raw, prepared, boundary, passive-screen, and in-segment margin path is
fallible and successful evaluation always returns a finite scalar. Before a
margin is evaluated, the public computed-output `RelativeState` is checked for
finite fields and scale-aware coherence between position/range,
position-velocity/range-rate, and the unit relative quaternion. A boundary
step computes all margins, crossings, and routing decisions in scratch storage
before committing previous margins or an Abort latch, so any error leaves the
monitor and service routing untouched.
Armed (Abort/Terminate) conditions are ADDITIONALLY armed INSIDE each tick's
truth segment as a terminal `EventFn::Custom` closure over the minimum armed
margin (`events.rs::build_safety_event_fn`; frozen arming: direction `-1`
falling, terminal, `xtol` 1e-9 s, `gtol` 1e-12) so a violation is refined to
the crossing epoch rather than the next boundary; when the integrator
reports no event but the armed margin still flipped sign across the
segment, the tick-boundary BISECTION FALLBACK
(`events.rs::bisect_margin_crossing`, plain bisection, 80-iteration budget)
re-propagates from the segment start to locate the crossing.

Passive-abort screening (`safety.rs::passive_abort_min_margin`) is a
per-tick CW-coast prediction: the current NAV-estimated relative state is
propagated through the frozen `CwModel` over the configured horizon
(`sample_count` evenly spaced samples) and the minimum keep-out-zone margin
over all unlatched KOZ conditions is recorded as margin telemetry; a
falling crossing to at or below zero triggers the screen's own
`ViolationPolicy`. The screen is a CW-model prediction only — truth stays
nonlinear — so it is conservative early warning, not a guarantee.
When every keep-out zone is latched, the screen returns explicit absence and
telemetry records a null row; it never manufactures an infinite always-safe
margin. Likewise, an empty armed set installs no in-segment event function.

`ViolationPolicy` routes every violation: `Log` appends a
`SafetyEventRecord` and keeps running; `Abort` forces the sequencer into
the declared abort phase through the new `RpoSequencer::force_abort` entry
(recording the transition with the new `ExitReason::SafetyViolation`
carrying the frozen condition id — a violation already inside the abort
phase, or with no abort phase declared, terminates with the M9-frozen
`Aborted` outcome naming the condition); `Terminate` ends the run with the
new `RpoRunOutcome::KozViolation { condition_id, t_violation_s }` — frozen:
`KozViolation` is the outcome for ANY Terminate-policy safety stop,
whatever the condition kind.

Docking capture (`docking.rs`) evaluates `CaptureCriteria` (axial/lateral
offset, closing-rate window, misalignment, roll error, relative rate — all
limits INCLUSIVE) on the TRUTH `PortRelativeState` each tick;
`CaptureDetector` applies the sequencer-HoldBox hold-time semantics (the
dwell timer starts on the first satisfied step, RESETS on any violated
step, capture fires when `t - entry >= hold_time_s` and LATCHES). Capture
ends the run with `RpoRunOutcome::Captured` and BEATS a same-tick sequencer
exit (frozen precedence).

`RcsFinite` burns (`rcs_burns.rs`) realize commanded delta-v through the
RCS thruster set instead of an ideal impulse: `RcsFiniteBurnPlanner`
precomputes the pseudoinverse of the 3xN full-throttle body-force columns
(the same gramian route as the adcs torque allocators, with a
normalized-column span guard), and `plan` runs the FROZEN operation order —
rotate the commanded direction inertial-to-body through the planning
attitude (the service passes the TRUE boundary attitude — frozen),
pseudoinverse throttles with negatives clamped (unidirectional thrusters),
scale so the largest throttle is exactly 1.0 (full-throttle, minimum
duration), direction-error check, the NAMED km/s-to-m/s conversion
`dv_m_s = 1e3 * dv_mag_km_s` feeding
`duration_s = mass_kg * dv_m_s / |f_achieved_n|`, then whole-tick
decomposition with a duty-scaled fractional final tick (throttles scaled by
the leftover fraction — the frozen v1 PWM posture). The run loop overwrites
the FSW RCS throttles with the burn throttles on burn ticks, a new command
PREEMPTS an active burn, and the ledger counts the COMMANDED delta-v
(`BurnExecutor::record_finite`, `BurnKind::RcsFinite`,
`BurnRecord.duration_s`).

`NoisyRangeBearingNav` (`navigation.rs`) is the M10 `RelativeNavigation`
implementation: range/bearing/range-rate gaussian noise plus constant
biases behind a maximum sensing range, drawn ONLY from the frozen
`"rpo.nav.range_bearing"` substream of the run's master seed — exactly four
gaussians per in-range estimate in the frozen order (range, bearing-1,
bearing-2, range-rate), ZERO draws above `max_range_km` (truth-passthrough
handover); relative ATTITUDE navigation stays truth passthrough (v1 scope;
a relative EKF is the deferred extension behind the same trait).

Everything defaults to the M9 behavior: empty `SafetyConfig`, `docking`
`None`, `burn_model` `Impulsive`, `navigation` `Truth` reproduce the M9 run
byte-identically (guarded by `m9_defaults_leave_every_m10_surface_empty`).

### FROZEN Conventions added by M10

- **Positive-safe margin sign**: safety margins are POSITIVE-SAFE — above
  0 is SAFE, at or below 0 is VIOLATED, 0 is exactly the boundary; event
  closures return the margin and violations are FALLING crossings
  (direction `-1`). This is deliberately the OPPOSITE sign of the analysis
  `AccessConstraint` `g` convention (where negative means satisfied)
  (`native/core/src/dynamics/rpo/safety.rs:14`-`:19`).
- **Finite, fallible, atomic safety evaluation**: every successful condition,
  prepared-condition, boundary, passive-screen, and in-segment event margin is
  finite. Malformed conditions; non-finite or incoherent `RelativeState`;
  non-finite boundary/event time or flat state; and numeric overflow are typed
  errors. `SafetyMonitor::boundary_step` evaluates the complete boundary in
  scratch storage and commits latches/previous margins only after success;
  located-event routing validates and prepares its terminal state before
  appending telemetry or changing Abort/Terminate state. `None` represents an
  empty armed/passive-screen set; infinity and NaN are never sentinels.
- **Truth vs estimate split**: safety boundary/in-segment conditions and
  capture consume the TRUTH relative state; the guidance, sequencer, and
  telemetry rel channels stay the NAV ESTIMATE (when nav is `Truth` they
  coincide). The passive-abort screen is the one deliberate exception: it
  is FSW-side prediction, so it CW-coasts the NAV estimate
  (`native/core/src/dynamics/rpo/simulation/service.rs:22`-`:45`).
- **Capture beats the sequencer**: a capture latching at tick `t_k` ends
  the run with `Captured { t_capture_s: t_k }` BEFORE the sequencer steps —
  a capture beats a same-tick phase exit (`service.rs:25`-`:30`, `:107`).
- **Inclusive capture limits**: a port value exactly AT its criterion
  limit satisfies the criterion; non-finite port fields fail safe toward
  VIOLATED (every check is written `!(satisfied)` so NaN comparisons
  reject) (`native/core/src/dynamics/rpo/docking.rs:114`-`:146`).
- **Condition-id format**: frozen ids are `koz[i]` / `corridor[i]` /
  `closing_rate[i]` / `range_crossing[i]` with `i` the condition's index in
  the `SafetyConfig::conditions` list; the passive-abort screen uses the
  fixed id `passive_abort` (`safety.rs:256`, `sequencer.rs:200`).
- **Abort-policy one-shot latching**: an Abort violation LATCHES its
  condition in the monitor (and in the armed-event snapshot) so the
  commanded retreat may exit back through the zone boundary without
  re-firing; Terminate wins over Abort within one boundary step, lowest
  index first (`safety.rs:544`-`:548`, `:595`).
- **Range crossings are informational**: `RangeCrossing` conditions are
  NEVER armed as abort/terminate events — validation forces their policy
  to `Log` (`safety.rs:154`-`:167`, `:519`).
- **In-segment event arming**: `EventFn::Custom` over the minimum armed
  margin, direction `-1`, terminal `true`, `SAFETY_EVENT_XTOL_S = 1e-9` s,
  `SAFETY_EVENT_GTOL = 1e-12`, with the tick-boundary bisection fallback
  (`SAFETY_BISECTION_MAX_ITER = 80`)
  (`native/core/src/dynamics/rpo/events.rs:18`-`:21`, `:38`-`:44`).
- **Noisy-nav determinism contract**: draws come ONLY from the frozen
  substream name `"rpo.nav.range_bearing"`
  (`RPO_NAV_RANGE_BEARING_SUBSTREAM`) of the run's master seed; each
  in-range estimate consumes EXACTLY four gaussians in the frozen order
  range, bearing-1, bearing-2, range-rate; above `max_range_km` the
  estimate is a truth passthrough consuming ZERO draws (the handover is
  part of the bit-identical replay contract)
  (`native/core/src/dynamics/rpo/navigation.rs:15`-`:23`, `:259`-`:268`).
- **Burn planner frozen operation order and THE named km-to-m conversion**:
  `RcsFiniteBurnPlanner::plan` runs (a) validation, (b) inertial-to-body
  rotation through the planning attitude, (c) pseudoinverse throttles with
  negatives clamped, (d) full-throttle scaling (max element exactly 1.0),
  (e) direction-error check, (f) the NAMED conversion point — the only
  km/s-to-m/s conversion in the module: `dv_m_s = 1e3 * dv_mag_km_s`, then
  `duration_s = mass_kg * dv_m_s / |f_achieved_n|` (kg·(m/s)/N = s), (g)
  whole-tick decomposition with the duty-scaled fractional final tick.
  Burn mass is FROZEN at burn start (depletion slightly over-delivers, of
  order `dv/(isp·g0)` relative — documented v1 posture absorbed by
  closed-loop re-targeting)
  (`native/core/src/dynamics/rpo/rcs_burns.rs:219`-`:243`).
- **Planning attitude**: RcsFinite planning uses the TRUE boundary
  attitude at the burn tick (the planner itself is attitude-agnostic — it
  burns through whatever `q_bi_plan` it is given); attitude error therefore
  rotates the realized delta-v (`rcs_burns.rs:15`-`:17`,
  `service.rs:65`-`:70`).
- **Ledger counts COMMANDED delta-v**: the budget ledger counts the
  commanded, not the realized, delta-v — same as impulses
  (`rcs_burns.rs:13`-`:14`, `burns.rs:227`-`:231`).
- **Burn preemption**: a new nonnull translational command while a finite
  burn is active REPLACES it (closed-loop re-target; each plan gets its own
  ledger entry; no retro-annotation of the curtailed burn)
  (`rcs_burns.rs:392`-`:393`, `service.rs:71`-`:74`).
- **RCS-desat suppression on burn ticks**: an active finite burn's
  per-tick throttles OVERWRITE the FSW RCS throttles (REPLACE — a
  translational burn suppresses FSW RCS desaturation for its ticks)
  (`service.rs:79`-`:82`).
- **FROZEN DECISION — budget exhaustion keeps the M9 `Aborted` outcome**:
  the plan-sketch `BudgetExhausted` outcome name was NOT adopted. M9
  shipped first and its tests froze the `Aborted { reason }` mapping for
  budget breaches; renaming the variant for M10 would have broken the
  frozen M9 telemetry/outcome contract for zero information gain
  (`native/core/src/dynamics/rpo/simulation/telemetry.rs:25`, `:363`-`:365`).
- **M9 default compatibility**: `safety` empty, `docking` `None`,
  `burn_model` `Impulsive`, `navigation` `Truth` reproduce the M9 run
  byte-identically, with every M10 telemetry channel empty
  (`native/core/src/dynamics/rpo/simulation/request.rs:16`-`:26`).

### Native Core

#### Source Files

- `native/core/src/dynamics/rpo/safety.rs` — `ViolationPolicy`,
  `KeepOutZoneShape`, `SafetyConditionSpec`, `PassiveAbortConfig`,
  `SafetyConfig`, the pure margin functions, `PreparedSafetyCondition`,
  `SafetyBoundaryStep`, `SafetyMonitor`, `passive_abort_min_margin`
- `native/core/src/dynamics/rpo/events.rs` — `SafetyEventKind`,
  `SafetyEventRecord`, the frozen arming constants,
  `build_safety_event_fn`, `bisect_margin_crossing`
- `native/core/src/dynamics/rpo/docking.rs` — `CaptureCriteria`,
  `first_violated`, `RpoDockingConfig`, `CaptureStep`, `CaptureSummary`,
  `CaptureDetector`
- `native/core/src/dynamics/rpo/rcs_burns.rs` — `RpoBurnModelConfig`,
  `RcsFiniteBurnPlan`, `RcsFiniteBurnPlanner`, `ActiveRcsBurn`
- `native/core/src/dynamics/rpo/navigation.rs` — `NoisyRangeBearingConfig`,
  `NoisyRangeBearingNav`, the `RelativeNavConfig::NoisyRangeBearing`
  variant, the frozen substream name (M9 file extended)
- `native/core/src/dynamics/rpo/sequencer.rs` —
  `ExitReason::SafetyViolation`, `RpoSequencer::force_abort` (M9 file
  extended)
- `native/core/src/dynamics/rpo/burns.rs` — `BurnKind::RcsFinite`,
  `BurnRecord.duration_s`, `BurnExecutor::record_finite` (M9 file extended)
- `native/core/src/dynamics/rpo/simulation/request.rs` — the `safety` /
  `docking` / `burn_model` request fields and the M10 cross-field pairing
  rules (M9 file extended)
- `native/core/src/dynamics/rpo/simulation/service.rs` — the CAPITALIZED
  M10 steps (B2)-(B4), (C2), (F2) and the extended (e)/(h) of the frozen
  per-tick order (M9 file extended)
- `native/core/src/dynamics/rpo/simulation/telemetry.rs` — the M10
  optional telemetry channels, `RpoSampleExtras`, the
  `RpoRunOutcome::Captured` / `KozViolation` variants, the
  `safety_events` / `capture` response fields (M9 file extended)
- `native/core/tests/rpo_safety_m10.rs`,
  `native/core/tests/rpo_docking_m10.rs`,
  `native/core/src/dynamics/propagation/tests_rpo_rcs_burns_m10.rs`,
  `native/core/tests/rpo_noisy_nav_m10.rs`,
  `native/core/tests/rpo_simulation_m10.rs` — public-API integration tests
  plus in-module propagation regressions (milestone key tests; see
  `validation/VALIDATION_MATRIX.md`)

#### Public Types

| Type | Location | Description |
|------|----------|-------------|
| `ViolationPolicy` | `native/core/src/dynamics/rpo/safety.rs:45` | What a margin zero crossing does: `Log` (record and continue), `Abort` (force the sequencer abort routing via `RpoSequencer::force_abort`), `Terminate` (end the run as `KozViolation`) |
| `KeepOutZoneShape` | `native/core/src/dynamics/rpo/safety.rs:73` | Target-centered LVLH keep-out geometry: `Sphere { radius_km }` or axis-aligned `Ellipsoid { semi_axes_km }` |
| `SafetyConditionSpec` | `native/core/src/dynamics/rpo/safety.rs:106` | One declarative condition: `KeepOutZone`, `ApproachCorridor` (unit axis, half angle, activation range), `ClosingRateEnvelope` (knots strictly increasing in range, positive rates), `RangeCrossing` (informational, Log-only) — each carrying its `ViolationPolicy` |
| `SafetyConfig` | `native/core/src/dynamics/rpo/safety.rs:298` | Run-level safety configuration: conditions in declaration order + optional passive-abort screen; `Default` is empty (the M9 behavior) |
| `PassiveAbortConfig` | `native/core/src/dynamics/rpo/safety.rs:265` | Passive-abort CW screen: horizon (s), sample count (2..=10 000), and the screen's own `ViolationPolicy` |
| `PreparedSafetyCondition` | `native/core/src/dynamics/rpo/safety.rs` | Validated spec plus prebuilt envelope `ApproachProfile`; `margin` is fallible and can return only a finite value on success. Construction is crate-internal; clones come from `SafetyMonitor::armed_snapshot`. |
| `SafetyBoundaryStep` | `native/core/src/dynamics/rpo/safety.rs` | One successfully completed atomic boundary evaluation: finite index-aligned margins, crossing records, and lowest-index unlatched Terminate/Abort decisions. No step exists on evaluation failure. |
| `SafetyMonitor` | `native/core/src/dynamics/rpo/safety.rs` | Tick-boundary monitor owning prepared conditions, per-condition latches, and previous finite margins. Boundary evaluation computes before commit; an error cannot mutate either state vector. |
| `SafetyEventKind` | `native/core/src/dynamics/rpo/events.rs:48` | How an event was produced: `BoundaryCrossing`, `ArmedEventHit` (in-segment refinement), `PassiveAbortPredicted`, `RangeCrossing` |
| `SafetyEventRecord` | `native/core/src/dynamics/rpo/events.rs:66` | One recorded event: time (refined or boundary), condition index, frozen condition id, margin at the event, policy, kind |
| `CaptureCriteria` | `native/core/src/dynamics/rpo/docking.rs:41` | Capture box (all limits INCLUSIVE — frozen): max axial/lateral offset (m), closing-rate window (m/s), max misalignment/roll error (rad), max relative rate (rad/s), required hold time (s) |
| `RpoDockingConfig` | `native/core/src/dynamics/rpo/docking.rs:157` | Docking configuration: the CHASER `DockingPort` (the target port lives on `RpoTargetConfig::port`) plus the capture criteria |
| `CaptureStep` | `native/core/src/dynamics/rpo/docking.rs:174` | One detector step: `satisfied`, first `violated` criterion id, `hold_entry_t_s`, latched `captured` |
| `CaptureSummary` | `native/core/src/dynamics/rpo/docking.rs:190` | Detector snapshot (mid-run and at finish): `captured`, `t_capture_s`, `hold_entry_t_s`, `last_violated` |
| `CaptureDetector` | `native/core/src/dynamics/rpo/docking.rs:211` | Continuous hold-time detector over the TRUTH `PortRelativeState` — deterministic pure logic, sequencer-HoldBox dwell semantics, latched capture |
| `RpoBurnModelConfig` | `native/core/src/dynamics/rpo/rcs_burns.rs:64` | Burn realization model: `Impulsive` (the M9 behavior, default at every transport surface) or `RcsFinite { max_burn_ticks, direction_tolerance_rad }` |
| `RcsFiniteBurnPlan` | `native/core/src/dynamics/rpo/rcs_burns.rs:115` | One planned burn: full-burn throttles (max element exactly 1.0), `final_tick_scale` in (0, 1], `tick_count`, `duration_s`, `direction_error_rad`, commanded `dv_inertial_km_s` / `dv_mag_km_s` |
| `RcsFiniteBurnPlanner` | `native/core/src/dynamics/rpo/rcs_burns.rs:143` | Least-squares force allocator: precomputed full-throttle body-force columns and the pseudoinverse `F^T (F F^T)^{-1}` (the adcs-allocation gramian route) |
| `ActiveRcsBurn` | `native/core/src/dynamics/rpo/rcs_burns.rs:410` | One in-progress burn tracked by the run loop (a new command PREEMPTS it — frozen): plan + realized-tick counter |
| `NoisyRangeBearingConfig` | `native/core/src/dynamics/rpo/navigation.rs:100` | Noisy-nav configuration: range / range-rate / bearing 1-sigma noise, range and range-rate biases, `max_range_km` sensing limit (bearing sigma below the 0.5 rad small-angle bound) |
| `NoisyRangeBearingNav` | `native/core/src/dynamics/rpo/navigation.rs:190` | M10 `RelativeNavigation` implementation (frozen id `noisy_range_bearing`): deterministic noise from the frozen `rpo.nav.range_bearing` substream, 4 gaussians per in-range estimate, zero draws above `max_range_km` |
| `RelativeNavConfig::NoisyRangeBearing` | `native/core/src/dynamics/rpo/navigation.rs:173` | New closed-set navigation config variant (compile-checked match, no wildcard arm) |
| `RPO_NAV_RANGE_BEARING_SUBSTREAM` | `native/core/src/dynamics/rpo/navigation.rs:40` | The FROZEN substream name `"rpo.nav.range_bearing"` fed to `SeededRng::substream(master_seed, ...)` |
| `ExitReason::SafetyViolation` | `native/core/src/dynamics/rpo/sequencer.rs:200` | New exit reason: an Abort-policy safety violation forced the abort routing; carries the frozen `condition_id` (`koz[i]` / `corridor[i]` / `closing_rate[i]` / `passive_abort`) |
| `BurnKind::RcsFinite` | `native/core/src/dynamics/rpo/burns.rs:52` | New burn kind: finite burn through the RCS thruster set and the TRUE attitude; the ledger counts the COMMANDED delta-v (frozen) |
| `BurnRecord.duration_s` | `native/core/src/dynamics/rpo/burns.rs:57` | New ledger field: `0.0` for the instantaneous kinds (`Impulse` / `VelocityMatch`); the planned whole-tick duration for `RcsFinite` entries |
| `RpoRunOutcome::Captured` | `native/core/src/dynamics/rpo/simulation/telemetry.rs:380` | New outcome: the capture criteria held for the required hold time (`t_capture_s`); beats a same-tick sequencer exit (frozen) |
| `RpoRunOutcome::KozViolation` | `native/core/src/dynamics/rpo/simulation/telemetry.rs:387` | New outcome: a Terminate-policy safety stop (`condition_id`, `t_violation_s`) — emitted for ANY Terminate-policy condition kind (frozen); budget exhaustion KEEPS the M9 `Aborted` outcome |
| `RpoComponentRunRequest.safety` / `.docking` / `.burn_model` | `native/core/src/dynamics/rpo/simulation/request.rs:446` / `:449` / `:452` | New request fields (K4 renamed the request); each defaults to the M9 behavior (empty / `None` / `Impulsive`) |
| `RpoTelemetry` M10 channels | `native/core/src/dynamics/rpo/simulation/telemetry.rs` | Optional channels (empty-Vec-equals-absent): five port channels; `passive_abort_margin` (present iff configured, with `None` for a row that has no unlatched KOZ); and `safety_condition_ids` plus sample-major `safety_margins_flat`. Every present/evaluated margin is finite. |
| `RpoComponentRunResponse.safety_events` / `.capture` | `native/core/src/dynamics/rpo/simulation/telemetry.rs:408` / `:423` | New response fields: chronological `SafetyEventRecord` list (empty when nothing fired) and the `CaptureSummary` (present iff docking was configured) |

New public types re-export from `native/core/src/dynamics/rpo/mod.rs:42`
(docking), `:43` (events), `:49` (navigation), `:54` (rcs_burns), and `:56`
(safety); `PreparedSafetyCondition` and `first_violated` stay reachable via
their module paths only.

#### Public API

| Function / Method | Location | Description |
|--------------------|----------|-------------|
| `KeepOutZoneShape::validate` | `native/core/src/dynamics/rpo/safety.rs:74` | Radius / every semi-axis positive finite |
| `SafetyConditionSpec::validate` | `native/core/src/dynamics/rpo/safety.rs:182` | Per-variant structural validation (see Validation Rules added by M10) |
| `SafetyConditionSpec::condition_id` / `policy` | `native/core/src/dynamics/rpo/safety.rs:242` / `:252` | The frozen `koz[i]` / `corridor[i]` / `closing_rate[i]` / `range_crossing[i]` id for a config-list index; the condition's policy |
| `PassiveAbortConfig::validate` / `SafetyConfig::validate` | `native/core/src/dynamics/rpo/safety.rs:277` / `:311` | Screen limits; every condition validates, and a configured screen requires at least one `KeepOutZone` condition |
| `koz_margin` | `native/core/src/dynamics/rpo/safety.rs` | Fallible finite positive-safe KOZ margin: sphere exact signed distance; ellipsoid dimensionless sign/zero-set surrogate. Invalid geometry, state, or overflow is an error. |
| `corridor_margin` | `native/core/src/dynamics/rpo/safety.rs` | Fallible finite cone margin `max(half_angle - theta, norm(p) - applies_within_range_km)` with sign-only mixed-unit semantics. |
| `closing_rate_margin` | `native/core/src/dynamics/rpo/safety.rs` | Fallible finite envelope margin `range_rate_km_s - profile.closing_rate_at(range_km)` over the prepared glideslope-convention profile. |
| `range_crossing_g` | `native/core/src/dynamics/rpo/safety.rs` | Fallible finite informational crossing function `g = range_km - threshold_km` (not a safety margin). |
| `condition_margin` | `native/core/src/dynamics/rpo/safety.rs` | Raw dispatch that validates the condition and coherent finite `RelativeState`, builds an envelope fallibly, and returns only a finite margin. |
| `PreparedSafetyCondition::margin` / `is_armed` | `native/core/src/dynamics/rpo/safety.rs` | Prebuilt-profile fallible finite margin path; armed = policy `Abort`/`Terminate` and not `RangeCrossing`. |
| `SafetyMonitor::new` | `native/core/src/dynamics/rpo/safety.rs:571` | Re-validates the config and prepares every condition (latch flags `false`, previous margins `None`) |
| `SafetyMonitor::boundary_step` | `native/core/src/dynamics/rpo/safety.rs` | Atomic fallible TRUTH-boundary evaluation: validates finite time/coherent state and computes every finite margin/crossing/routing decision before committing previous margins or an Abort latch. |
| `SafetyMonitor::latch` / `armed_indices` / `min_armed_margin` / `armed_snapshot` | `native/core/src/dynamics/rpo/safety.rs:639` / `:670` / `:660` / `:670` | Manual latch (retreat may exit back through the boundary); armed condition indices; minimum armed margin (`None` when nothing is armed); self-contained `(index, prepared)` clones for the event closure |
| `SafetyMonitor::condition_id` / `policy` | `native/core/src/dynamics/rpo/safety.rs:680` / `:692` | Frozen id lookup (`unknown[i]` fallback); policy lookup (panics out of range) |
| `passive_abort_min_margin` | `native/core/src/dynamics/rpo/safety.rs` | Fallible finite minimum KOZ margin along the configured CW coast. Returns `None` when no unlatched keep-out zone remains. |
| `build_safety_event_fn` | `native/core/src/dynamics/rpo/events.rs` | Builds a fallible in-segment finite minimum-margin closure for a nonempty armed snapshot. Empty snapshots are explicit absence at the caller; non-finite time/state, wrong state dimension, ephemeris errors, and margin failures propagate. |
| `bisect_margin_crossing` | `native/core/src/dynamics/rpo/events.rs:141` | Frozen plain bisection of a positive-safe margin between a safe `t_lo` and a violated `t_hi`; stops at `xtol_s` or `max_iter`, returns the midpoint; service defaults `SAFETY_EVENT_XTOL_S` (1e-9 s) / `SAFETY_BISECTION_MAX_ITER` (80) |
| `CaptureCriteria::validate` | `native/core/src/dynamics/rpo/docking.rs:68` | Positive finite offsets/rate/hold; finite closing window with `min` strictly below `max`; misalignment and roll limits in the open interval (0, pi) |
| `first_violated` | `native/core/src/dynamics/rpo/docking.rs:125` | Id of the FIRST violated criterion in the FROZEN order `axial`, `lateral`, `closing_rate`, `misalignment`, `roll`, `relative_rate` (`None` when all inclusively satisfied); non-finite fields fail safe VIOLATED; never panics |
| `RpoDockingConfig::validate` | `native/core/src/dynamics/rpo/docking.rs:166` | Chaser port re-validates + criteria validate |
| `CaptureDetector::new` / `step` / `summary` | `native/core/src/dynamics/rpo/docking.rs:225` / `:236` / `:277` | Validated construction; one tick on the TRUTH port state (HoldBox dwell semantics, latch, rejects non-finite `t_s`); mid-run/finish snapshot |
| `RpoBurnModelConfig::validate` | `native/core/src/dynamics/rpo/rcs_burns.rs:82` | `max_burn_ticks` in `[1, 100_000]`; `direction_tolerance_rad` finite in the open interval (0, pi/2) |
| `RcsFiniteBurnPlanner::new` | `native/core/src/dynamics/rpo/rcs_burns.rs:163` | Propulsion re-validates; at least 3 thrusters; NORMALIZED force columns must span three axes (unit-column gramian determinant above `1e-9` — pure-couple pairs and planar force sets rejected); precomputes the dimensional pseudoinverse |
| `RcsFiniteBurnPlanner::plan` | `native/core/src/dynamics/rpo/rcs_burns.rs:249` | The FROZEN (a)-(g) planning order (see FROZEN conventions), including THE named km/s-to-m/s conversion and the duty-scaled fractional final tick; rejects unreachable directions (all throttles clamp to zero), direction error above tolerance, and plans longer than `max_burn_ticks` |
| `ActiveRcsBurn::new` / `plan` / `throttles_for_next_tick` / `advance` / `active` | `native/core/src/dynamics/rpo/rcs_burns.rs:404` / `:412` / `:436` / `:449` / `:454` | Track a fresh plan; full throttles on every tick before the last, `final_tick_scale`-scaled throttles on the LAST tick; tick bookkeeping |
| `NoisyRangeBearingConfig::validate` | `native/core/src/dynamics/rpo/navigation.rs:127` | Sigmas finite non-negative; bearing sigma below the 0.5 rad small-angle bound; biases finite; `max_range_km` positive finite |
| `NoisyRangeBearingNav::new` | `native/core/src/dynamics/rpo/navigation.rs:199` | Construction over the frozen `rpo.nav.range_bearing` substream of the master seed |
| `NoisyRangeBearingNav::estimate` (`RelativeNavigation`) | `native/core/src/dynamics/rpo/navigation.rs:242` | The FROZEN measurement algorithm: exact truth via `RelativeState::compute`, the zero-draw max-range handover, the 4-gaussian frozen draw order, small-angle bearing corruption of the unit LOS (floored noisy range, `1e-9` km), noisy rate along the NOISY los with TRUE transverse velocity, attitude truth passthrough |
| `build_relative_navigation` | `native/core/src/dynamics/rpo/navigation.rs:340` | Extended M9 builder: now takes `master_seed` and builds `NoisyRangeBearing` (compile-checked match, no wildcard arm) |
| `RpoSequencer::force_abort` | `native/core/src/dynamics/rpo/sequencer.rs:386` | THE service-side entry for safety Abort policies: called INSTEAD of `step` on the tick consuming a forced abort; routes through the shared budget/timeout abort routing recording `ExitReason::SafetyViolation`; idempotent after the abort latches; rejects non-finite `t_s` |
| `BurnExecutor::record_finite` | `native/core/src/dynamics/rpo/burns.rs:232` | Append one COMMANDED-delta-v `RcsFinite` ledger entry (the state mutation happens through the truth dynamics); rejects non-finite delta-v, magnitudes below the `1e-15` null-burn floor, and non-positive-finite durations — nothing recorded |
| `RpoComponentRunRequest::validate` (`Validatable`, M10 extension) | `native/core/src/dynamics/rpo/simulation/request.rs:464` | The M9 rules unchanged, plus the M10 sub-config validations and cross-field pairing rules (see Validation Rules added by M10) |
| `RpoComponentCompiler::prepare` (M10 extension) | `native/core/src/dynamics/rpo/simulation/service.rs:347` | Additionally builds the `SafetyMonitor`, the `CaptureDetector` + chaser/target port pair, the `RcsFiniteBurnPlanner` (RcsFinite model), and the seeded noisy navigation |
| `RpoFswRuntime::advance_next_tick` (M10 extension) | `native/core/src/dynamics/rpo/simulation/service.rs:718` | The frozen per-tick order with the M10 steps (B2) truth relative state, (B3) capture, (B4) safety boundary, (C2) passive-abort screen, (d) `force_abort` consumption, (e) RcsFinite planning/preemption, (F2) burn-throttle overwrite; K4 moved in-segment armed-event refinement into the lane dynamics event dispatcher (module doc, `service.rs:37`-`:121`) |

#### Internal API (crate-private or module-private)

| Item | Location | Description |
|------|----------|-------------|
| `envelope_profile` | `native/core/src/dynamics/rpo/safety.rs:165` | Maps envelope knots (increasing ranges, positive rates) onto the frozen `ApproachProfile` glideslope convention (reversed knots, negated rates) |
| `PreparedSafetyCondition::new` | `native/core/src/dynamics/rpo/safety.rs:472` | `pub(crate)` prepare (validate + prebuild profile) |
| `MIN_CORRIDOR_POSITION_KM` / `MAX_PASSIVE_ABORT_SAMPLES` | `native/core/src/dynamics/rpo/safety.rs:39` / `:42` | Corridor degeneracy floor (`1e-12` km — at-target counts as inside) and the screen sample cap (10 000) |
| `SAFETY_EVENT_XTOL_S` / `SAFETY_EVENT_GTOL` / `SAFETY_BISECTION_MAX_ITER` | `native/core/src/dynamics/rpo/events.rs:38` / `:41` / `:44` | Frozen arming/bisection constants (pub consts): 1e-9 s, 1e-12, 80 |
| `MIN_BURN_DV_KM_S` / `MIN_UNIT_FORCE_GRAMIAN_DET` / `MAX_BURN_TICKS_CAP` / `FINAL_TICK_FRAC_EPS` | `native/core/src/dynamics/rpo/rcs_burns.rs:41` / `:48` / `:52` / `:57` | Null-burn floor mirroring `burns.rs` (`1e-15` km/s); normalized-gramian span guard (`1e-9`); `max_burn_ticks` cap (100 000); float-noise guard absorbing an exact whole-tick duration (`1e-12`) |
| `MAX_SIGMA_BEARING_RAD` / `MIN_LOS_NORM_KM` / `MIN_NOISY_RANGE_KM` | `native/core/src/dynamics/rpo/navigation.rs:121` / `:210` / `:215` | Small-angle bearing bound (0.5 rad, exclusive); degenerate-LOS convention floor (`1e-12` km, conventional los `[1, 0, 0]`); physical noisy-range floor (`1e-9` km) |
| `PassiveAbortMarginSample` / `RpoSampleExtras` | `native/core/src/dynamics/rpo/simulation/telemetry.rs` | Crate-private recorder input distinguishes an evaluated finite passive margin from `NoActiveKeepOutZone`; outer absence means the screen is not configured. |

### Validation Rules added by M10

Safety:

- `KeepOutZoneShape::validate`
  (`native/core/src/dynamics/rpo/safety.rs:88`): sphere radius positive
  finite; every ellipsoid semi-axis positive finite
- `SafetyConditionSpec::validate` (`safety.rs:196`): corridor axis unit
  within `1e-9`; corridor half angle finite in the open interval (0,
  pi/2); `applies_within_range_km` positive finite; envelope knots — at
  least 2, strictly increasing positive finite ranges, positive finite
  max closing rates (checked through the internal glideslope-convention
  profile build); range-crossing threshold positive finite; direction in
  `{-1, 0, 1}`; range-crossing policy MUST be `Log` (informational only,
  never armed)
- `PassiveAbortConfig::validate` (`safety.rs:291`): horizon positive
  finite; `sample_count` in `[2, 10_000]`
- `SafetyConfig::validate` (`safety.rs:325`): every condition validates;
  a configured passive-abort screen requires at least one `KeepOutZone`
  condition (the screen only screens keep-out zones)
- `SafetyMonitor::new` (`safety.rs:571`) re-runs the config validation and
  the per-condition prepares; `passive_abort_min_margin` (`safety.rs:731`)
  re-validates its config and propagates CW propagation errors
- raw/prepared/boundary/passive margin evaluation rejects non-finite fields,
  range/position or range-rate/velocity incoherence, non-unit `q_rel`, and
  non-finite computed outputs; successful values are always finite
- `SafetyMonitor::boundary_step` rejects non-finite time before evaluation and
  commits no latch or previous-margin mutation unless the entire step succeeds
- `bisect_margin_crossing` (`events.rs:141`): finite `t_lo < t_hi`; a safe
  lower bracket (`g_lo` above 0, non-NaN); a violated upper bracket
  (`g_hi` at or below 0, non-NaN); `xtol_s` positive finite
- `build_safety_event_fn` (`events.rs`): construction rejects an empty armed
  snapshot; evaluation rejects non-finite time/state and wrong flat-state
  dimension; ephemeris and margin errors propagate. The trajectory handler
  uses `None` after its last armed condition is disarmed

Docking:

- `CaptureCriteria::validate` (`docking.rs:68`): `max_axial_offset_m`,
  `max_lateral_offset_m`, `max_relative_rate_rad_s`, `hold_time_s`
  positive finite; closing-rate window finite with
  `min_closing_rate_m_s` strictly below `max_closing_rate_m_s` (the min
  may be zero/negative — soft-contact capture); `max_misalignment_rad`
  and `max_roll_error_rad` in the open interval (0, pi)
- `RpoDockingConfig::validate` (`docking.rs:161`): the chaser
  `DockingPort` re-validates; the criteria validate
- `CaptureDetector::new` (`docking.rs:220`) validates the criteria;
  `step` (`docking.rs:236`) rejects a non-finite `t_s` (non-finite PORT
  fields are NOT errors — they fail safe toward VIOLATED)

RCS finite burns:

- `RpoBurnModelConfig::validate` (`rcs_burns.rs:82`): `max_burn_ticks` in
  `[1, 100_000]`; `direction_tolerance_rad` finite in the open interval
  (0, pi/2)
- `RcsFiniteBurnPlanner::new` (`rcs_burns.rs:163`): the propulsion system
  re-validates; at least 3 thrusters; the NORMALIZED force columns must
  span three axes (unit-column gramian determinant above `1e-9` —
  pure-couple pairs and planar force sets rejected); a defensive
  dimensional-gramian arm mirrors the torque allocators
- `RcsFiniteBurnPlanner::plan` (`rcs_burns.rs:244`): delta-v finite with
  magnitude at or above the `1e-15` km/s null-burn floor; `mass_kg` and
  `control_dt_s` positive finite; planning quaternion normalizable; the
  config limits re-validate; an unreachable commanded direction (every
  pseudoinverse throttle clamps to zero — outside the positive force
  cone) rejected; achieved-direction error above
  `direction_tolerance_rad` rejected; non-positive-finite computed
  durations rejected; plans needing more than `max_burn_ticks` ticks
  rejected
- `BurnExecutor::record_finite` (`burns.rs:238`): non-finite LVLH or
  inertial delta-v; commanded magnitude below the `1e-15` km/s floor; a
  `duration_s` that is not positive finite — each rejected with NOTHING
  recorded

Noisy navigation:

- `NoisyRangeBearingConfig::validate` (`navigation.rs:127`):
  `sigma_range_km` / `sigma_range_rate_km_s` / `sigma_bearing_rad` finite
  and non-negative; `sigma_bearing_rad` strictly below 0.5 rad (the
  small-angle bearing model); biases finite; `max_range_km` positive
  finite
- `NoisyRangeBearingNav::estimate` (`navigation.rs:240`) propagates
  `RelativeState::compute` rejections and errors on a non-finite LOS or a
  degenerate noisy LOS

Sequencer:

- `RpoSequencer::force_abort` (`sequencer.rs:386`) rejects a non-finite
  `t_s`

`RpoComponentRunRequest::validate` — M10 additions
(`native/core/src/dynamics/rpo/simulation/request.rs:574`-`:635`):

- `safety` validates (`SafetyConfig::validate`); an Abort-policy safety
  condition — or an Abort-policy `passive_abort` — REQUIRES
  `abort.abort_phase_index` (the Abort response IS the declared abort
  phase; the rejection names the condition id)
- `docking` validates and REQUIRES `target.port` (port-to-port capture
  needs both the chaser and the target docking-port geometry)
- `burn_model` validates; `RcsFinite` REQUIRES
  `chaser.rigid_body.actuators.rcs` (the finite burn realizes through the
  RCS suite; the existing rcs-requires-mass rule already forces the live
  mass state)
- `NoisyRangeBearing` navigation validates through
  `RelativeNavConfig::validate` and needs no extra pairing
- Mid-run: a roll-reference-parallel `PortRelativeState` validation error
  during capture evaluation IS a run error
  (`service.rs:25`-`:27`); `run` also propagates armed-event closure
  errors (ephemeris span) and bisection bracket violations

## M12 — LVLH Relative-State Baseline (Pending Orekit Comparison)

M12 freezes a Leibniz-side baseline for the two-spacecraft LVLH
relative-state scenario as a pending-external-comparison artifact:

- **Artifact**: `validation/baselines/leibniz_rpo/lvlh_relative_state.csv`
  — per-grid-sample LVLH (RSW) relative state of the chaser with respect to
  the target (`t_s`, position km, velocity km/s, range, range rate; 195
  samples over just under two orbital periods), computed via
  `RelativeState::compute_translational`
  (`native/core/src/dynamics/rpo/relative.rs`) off two INDEPENDENT
  full-nonlinear two-body propagations through the public
  `PropagationService`.
- **Reproduction config**: `validation/baselines/leibniz_rpo/README.md` —
  the frozen mu (398600.4418 km³/s², custom Earth registration), initial
  states, DOP853 tolerances, output grid, and the frozen RSW/LVLH frame
  definition (exact transport-theorem frame rate, not finite-differenced).
  Regeneration: `LEIBNIZ_WRITE_BASELINES=1 cargo test -p native-core --test
  validation_baselines_rpo_m12`.
- **Guard tests** (`native/core/tests/validation_baselines_rpo_m12.rs`):
  `lvlh_relative_state_baseline_matches_stored_artifact` (regression gates
  1e-9 km / 1e-12 km/s per component against the stored artifact),
  `lvlh_baseline_is_consistent_with_cw_model` (exact t0 offsets plus CW
  closed-form sanity within 0.005 km per component at the 600 s grid
  point),
  `lvlh_baseline_artifact_is_well_formed` (header/shape/finiteness), and
  `lvlh_baseline_run_is_deterministic` (`f64::to_bits`-identical reruns).
- **Pending Orekit acceptance targets**: the external cross-check (Orekit
  Keplerian propagation, identical scenario, same LVLH definition) must
  match within relative position RSS below 1e-5 km and relative velocity
  RSS below 1e-8 km/s at every grid point. Orekit was not run in this
  environment; the comparison awaits an external execution environment and
  is registered in `validation/VALIDATION_MATRIX.md`, section
  "High-Fidelity Field and External-Comparison Baselines (M12)".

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
- ADCS-side M9 seams consumed here — the `GuidanceContext` target slot
  (`RpoGuidanceTarget` / `TargetPortGeometry`,
  `native/core/src/adcs/guidance/mod.rs:59` / `:43`), the pipeline's
  `set_guidance_target` / `replace_mode_manager` / `reset_controller`,
  the `GuidanceModeConfig::TargetPointing` / `PortAlignment` variants,
  and the crate-internal visibility raises the RPO run loop reuses
  (`decode_truth`, `build_segment_t_eval`, `renormalize_quat_block`,
  the FSW-assembly seams, the telemetry recorders — the `HeldCommands`
  ZOH seam ceased to exist at K4): [adcs.md](adcs.md), section
  "M9 — RPO Seams"
- The chaser FSW machinery the RPO runtime reuses wholesale
  (`FswPipeline`, estimators/sensors/controllers/allocators; the coupled
  rigid-body truth build and `ActuatorCommands` ZOH belong to the lane
  dynamics since K4): [adcs.md](adcs.md) and [attitude.md](attitude.md)
- Transport and user surface (unified-simulation cutover: the
  standalone `simulate-rpo` operation, its catalog/schema entries, and
  the `simulate_rpo` pyfunction are HISTORY): the embedded RPO component
  block (`EmbeddedRpoComponentDto`, `native/config/src/dto/rpo.rs:58`)
  under the unified `simulate` operation, the crate-internal fixture
  module (`native/config/src/operations/rpo.rs`), response shaping
  (`native/config/src/output/rpo.rs` — its `sensors` block reuses the
  ADCS `SensorDto` shape byte-for-byte, JSON body only, keys pinned in
  its `#[cfg(test)]`; `PyRpoResult.sensors` /
  `leibniz.api.RpoResult.sensors` reuse the shared
  `sensor_channels_to_pylist` builder so the Python dict/NumPy shape
  equals `AdcsResult.sensors`), the `PyRpoResult` binding — the
  ONLY rpo module export (`native/bindings/src/modules/rpo/mod.rs:17`,
  `native/bindings/src/types/rpo/`; its LVLH getters are KEPT as derived
  nav telemetry, DECIDED), the `leibniz.api.mission.rpo` facade
  (`python/src/leibniz/api/mission/rpo.py`), and
  `examples/python/11_rpo_vbar_approach.py`
- M10 (safety + docking + 6DOF burns, documented in its own section
  above) builds directly on `CwModel`, `RelativeState`,
  `PortRelativeState`, `TargetEphemeris`, the `RelativeNavigation` seam,
  and the sequencer
- RCS force/mass coupling the M10 finite burns realize through (the M6
  coupled RHS arm, `ActuatorSuite::evaluate` RCS force/mass reporting, and
  the named force-coupling conversion point in
  `native/core/src/dynamics/attitude/rigid_body.rs`):
  [attitude.md](attitude.md), sections "Actuators and ZOH Commands (M3)"
  and "CMG, Coupled RCS, and Live Gimbal States (M6)"
- The adcs allocation machinery the `RcsFiniteBurnPlanner` reuses —
  `gramian_det_and_inverse` / `pinv_rows`
  (`native/core/src/adcs/allocation/mtq.rs:39` / `:80`) and the
  normalized-column span-guard idiom of `RcsAllocator`
  (`native/core/src/adcs/allocation/rcs.rs`): [adcs.md](adcs.md)
- Seeded RNG substreams (`SeededRng::substream` and the bit-frozen draw
  contract behind `rpo.nav.range_bearing`):
  `native/core/src/math/rng.rs` — [adcs.md](adcs.md), FROZEN determinism
  conventions
- M10 transport surface (now embedded in the unified `simulate`
  component block): the `SafetyDto` / `SafetyConditionDto` /
  `PassiveAbortDto` / `DockingDto` / `BurnModelDto` mirrors and the
  `NoisyRangeBearing` navigation variant
  (`native/config/src/dto/rpo.rs:478` / `:417` / `:464` / `:521` / `:532`
  / `:353`), the embedded fixture example
  (`native/config/src/operations/rpo.rs`), and the safety-event / capture
  / outcome / port-channel output mirrors
  (`native/config/src/output/rpo.rs`)
- Validation coverage: `validation/VALIDATION_MATRIX.md`, sections
  "RPO Foundations (M8) Native Cases",
  "RPO Guidance and Operation (M9) Native Cases", and
  "RPO Safety, Docking, and 6DOF Burns (M10) Native Cases"; public-API
  integration tests `native/core/tests/rpo_guidance_m9.rs`,
  `rpo_attitude_modes_m9.rs`, `rpo_sequencer_m9.rs`,
  `rpo_simulation_m9.rs`, `rpo_safety_m10.rs`, `rpo_docking_m10.rs`,
  `rpo_rcs_burns_m10.rs`, `rpo_noisy_nav_m10.rs`,
  `rpo_simulation_m10.rs`; Python tests `python/tests/api/test_rpo.py`
- M12 baseline artifact and pending Orekit comparison (see the M12 section
  above): `validation/baselines/leibniz_rpo/lvlh_relative_state.csv` +
  `validation/baselines/leibniz_rpo/README.md`;
  `validation/VALIDATION_MATRIX.md`, section "High-Fidelity Field and
  External-Comparison Baselines (M12)"
