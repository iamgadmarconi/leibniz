# ADCS Closed-Loop Simulation — Current State

## Overview

The ADCS component (`native/core/src/adcs/`, milestones M4–M7) is the
closed-loop flight-software stack: a tick-driven simulation that closes the
loop between the rigid-body truth dynamics (M1–M3 + M6,
[attitude.md](attitude.md)) and an FSW pipeline, recording telemetry into
the frozen `AdcsTelemetryView` SoA contract
([adcs-analysis.md](adcs-analysis.md)) plus a per-tick `NavTelemetry`
estimator-diagnostics channel. M4 built the skeleton with the `PerfectNav`
debug estimator; M5 added the concrete sensor models, the AOCS environment
facade, the multiplicative EKF, and navigation telemetry; M6 completes the
FSW stack — five new guidance modes, eigenaxis slew shaping, PID/LQR/B-dot
controllers, the momentum manager, the CMG/MTQ/RCS allocation layer, and
the coupled 6DOF truth path — behind the same seams; M7 (documented in
its own section below) adds the user surface: the expression-scripted
controller, the batch sweep runner, the controller-override seam, the
`simulate-adcs` transport, the Python bindings, and the `leibniz.api.adcs`
facade. Module map:

- `simulation/` — validated FSW-only request (M6 added `slew`,
  `cmg_allocator`, `momentum_manager`; K5 deleted the truth seeds and the
  `coupled` block), the K3 pure-FSW pair `AocsComponentCompiler` +
  `AocsFswRuntime` (which replaced the deleted `AocsSimulationService`
  validate → prepare → run split; M6's composite allocator chain
  survives, the coupled truth path moved to the lane dynamics),
  crate-private telemetry recorder (M6 folds live desat events in), and
  `nav_telemetry.rs` (`NavTelemetry` + crate-private recorder). The
  runtime senses each control tick's kernel-committed dense interval on
  the interior gyro sub-grid and records one navigation row per tick
- `pipeline.rs` — `FswPipeline`: one control tick in the frozen order
  sense → estimate → guide → control → MOMENTUM → allocate (M6 inserts the
  momentum stage, skipped bit-identically when no momentum manager is
  configured; one pipeline drives both the attitude-only and the M6
  coupled-truth loops). M5 added the per-channel cadence classification and
  the interior gyro sub-sample sensing pass
- `estimation/` — `AttitudeEstimator` seam, the explicit `PerfectNav` debug
  estimator, the 6-state MEKF (`mekf.rs`, Lefferts/Markley), and the TRIAD
  initializer (`triad.rs`, reused by the M6 pointing modes)
- `sensors/` — `AttitudeSensor` seam + measurement types, the five concrete
  M5 sensor models (`gyro.rs`, `star_tracker.rs`, `magnetometer.rs`,
  `sun.rs`, `orbit.rs`), the `AocsEnvironment` facade (`environment.rs`),
  and the suite builder (`suite.rs`)
- `guidance/` — `AttitudeGuidance` seam, `InertialHold` / `LvlhHold` (M4)
  plus the five M6 modes (`SunPointing`, `VelocityAligned`,
  `GroundTargetTrack` in `pointing.rs`; `QuaternionProfile`, `Detumble` in
  `profile.rs`) and the C9 comms mode `AntennaAlign`
  (fixed-inertial-direction antenna pointing, in `modes.rs`), eigenaxis slew
  shaping (`slew.rs`), and the `ModeTimeline` / `ModeManager` sequencing
  (M6 wraps transitions in planned slews)
- `control/` — `AttitudeController` seam, the M4 quaternion-feedback PD,
  and the M6 controllers: PID with clamping anti-windup (`pid.rs`),
  per-axis analytic-CARE LQR (`lqr.rs`), filtered B-dot detumble
  (`bdot.rs`), plus the `MomentumManager` desaturation stage
  (`momentum.rs`)
- `allocation/` — `TorqueAllocator` seam, the M4 wheel pseudoinverse
  allocator, and the M6 allocation layer: SR-inverse CMG steering
  (`cmg.rs`), cross-product MTQ allocation (`mtq.rs`), RCS duty-cycle
  allocation (`rcs.rs`), and the `CompositeAllocator` (`composite.rs`)
  merging the per-device channels

The run loop drives ONE truth integration segment per control tick via
`propagate_segment` (`native/core/src/dynamics/maneuvers/segment.rs:30`),
holding the tick's allocated `ActuatorCommands` constant over the segment
(exact ZOH) and renormalizing the quaternion block at every segment handoff.
The segment's `t_eval` carries the interior gyro sub-samples so a high-rate
gyro (e.g. 50 Hz inside a 10 Hz control tick) never multiplies the segment
count. Truth is attitude-only (a `ReferenceOrbit` supplies r, v to
guidance, torque models, and the environment) OR — since M6 — coupled 6DOF:
a two-body translational base wrapped by the rigid-body decorator via
`build_coupled_rigid_body`, with r, v read from the leading translational
state block.

The comms C9 milestone adds the `AntennaAlign` guidance mode — hold the
attitude that points a body-frame antenna boresight along a FIXED
inertial direction (the mode ignores the orbit state) — registered
through the same closed `GuidanceModeConfig` / `GuidanceModeRegistry`
seam (wildcard-free arms in both `build` and `validate`, so each new
variant broke compilation at every match site until it gained one).
`AntennaAlign` is the ONLY guidance mode surviving from the C9 comms
work, and it needs no target-query seam. Ground-station tracking is a
self-contained ADCS M6 concern: it reuses the `GroundTargetTrack`
pointing mode (`native/core/src/adcs/guidance/pointing.rs`), a
rotating-spherical-body station model that resolves its target
internally, so `GuidanceContext` carries no guidance-env target facet.

Everything here is native-core domain code: no serde, no PyO3, no bindings.

## FROZEN Conventions

These conventions are frozen for the ADCS/RPO program; violations are defects.

- **Quaternion**: scalar-first Hamilton `q = [qw, qx, qy, qz]`, representing
  the BODY -> INERTIAL rotation (`v_I = C_BI(q) v_B`); single home
  `native/core/src/math/numerics/quaternion.rs`. No parallel quaternion
  types or alternate sign/ordering conventions.
- **Units**: rotational SI throughout (rad, rad/s, rad/s², N·m, N·m·s,
  kg·m², A·m², T); translational km, km/s. Conversions only at named,
  documented points (the LVLH rate `ω = (r × v)/(r · r)` with r in km and
  v in km/s is rad/s exactly — a named NO-conversion point,
  `native/core/src/adcs/guidance/modes.rs:163`).
- **Tick order**: sense → estimate → guide → control → MOMENTUM → allocate
  (`FswPipeline::tick`, `native/core/src/adcs/pipeline.rs:354`; the M6
  momentum stage is skipped bit-identically when no momentum manager is
  configured). On a mode transition the controller is reset — controller
  state never leaks across mode boundaries.
- **Truth/FSW seam**: the single shared `ActuatorCommands` struct
  (`native/core/src/dynamics/attitude/commands.rs:55`) with right-continuous
  ZOH actuation. The service holds each tick's commands constant over the
  tick's truth segment (a constant per-segment source IS the exact ZOH; the
  M3 endpoint-leakage hazard cannot occur) and swaps the source only
  BETWEEN segments (`native/core/src/adcs/simulation/service.rs:116`,
  `:439`).
- **PerfectNav is explicit, never a default**: `EstimatorConfig` has no
  `Default`; selecting the perfect-navigation debug estimator must be a
  deliberate configuration choice so closed-loop results are never silently
  produced with perfect knowledge. Honest estimators (including the M5 MEKF)
  keep the `ingest_truth` channel a no-op
  (`native/core/src/adcs/estimation/mod.rs:101`).
- **Allocator sign contract** (cross-referenced against
  `ActuatorSuite::evaluate`,
  `native/core/src/dynamics/attitude/actuators/mod.rs:360`): the platform
  reaction torque of the wheel set is `−Σ_i s_i u_i`, so realizing a desired
  body torque `τ` requires motor torques `u = −A_pinv τ`, where column `i`
  of the 3×N allocation matrix `A` is the unit spin axis `s_i`
  (`native/core/src/adcs/allocation/mod.rs:9`-`:13`). The M6 CMG steering
  law carries the analogous contract against the CMG truth runtime (below).
- **Determinism**: identical requests give bit-identical responses (test
  invariant, tolerance 0). Tick times are computed multiplicatively, never
  accumulated. All sensor noise comes from per-sensor seeded substreams
  `SeededRng::substream(seed, "adcs.sensors.<name>")` derived at pipeline
  assembly (`native/core/src/adcs/pipeline.rs:282`), so adding, removing,
  reordering, or dropping out one sensor never perturbs another sensor's
  stream. The bit-frozen optimization RNG is never touched.
- **LVLH attitude convention**: desired body axes coincide with the RSW
  triad — body x along R̂ (radial out), body y along Ŝ (along-track), body z
  along Ŵ (orbit normal) (`native/core/src/adcs/guidance/modes.rs:117`).
- **Layering**: `adcs` depends on `mission`, `dynamics`, `environment`, and
  `math` — never the reverse (per `.agents/architecture/rules.md`).
- **No serde / no PyO3**: transport stays in `native/config` and
  `native/bindings`.

### FROZEN conventions added by M5

- **Cadence contract**. Every gyro shares ONE rate that is an integer
  multiple `m` of the control rate, `1 ≤ m ≤ 100` (the interior
  multiplicity); all gyro rates must be bitwise-equal
  (`native/core/src/adcs/sensors/suite.rs:88`) so the service derives ONE
  interior sub-grid. Every non-gyro sensor rate DIVIDES the control rate
  with an integer divisor `d`, `1 ≤ d ≤ 1_000_000`. The interior sub-sample
  times of tick `k` are `t_k + j as f64 * (control_dt_s / m as f64)` for
  `j = 1..m-1`, with the boundary set EXACTLY to the multiplicative tick
  time `t_(k+1) = t_start + (k + 1) as f64 * control_dt_s` (never an
  accumulated sum of sub-steps), so the boundary is bit-identical to the
  next tick's `t_k` (`native/core/src/adcs/simulation/service.rs:616`).
  Due-ness is pure INDEX arithmetic, never a float time comparison: a
  gyro-cadenced channel is due at every truth sub-sample; a divisor-`d`
  channel is due only at the tick-boundary sample of ticks whose index is a
  multiple of `d` (tick 0 due for every `d`, so TRIAD can initialize at
  `t_start`) (`native/core/src/adcs/pipeline.rs:383`-`:389`;
  classification in `native/core/src/adcs/pipeline.rs:114`; request-side
  enforcement `native/core/src/adcs/simulation/request.rs:409`-`:481`).
- **Per-sensor frozen RNG draw orders + dropout-consumes-zero-draws**. Each
  sensor draws from its own substream in a bit-frozen order:
  - Gyro: EXACTLY 6 `gaussian_scaled` draws per sample, ALWAYS — first
    sample 3 initial-bias then 3 ARW; every subsequent sample 3
    rate-random-walk bias-walk then 3 ARW. The draws happen even on a
    non-finite-truth dropout, so the stream position never depends on truth
    values (`native/core/src/adcs/sensors/gyro.rs:52`-`:64`, `:126`).
  - Star tracker / magnetometer / sun sensor / orbit knowledge: ALL dropout
    checks run FIRST and consume ZERO draws; a produced sample consumes a
    fixed count — star tracker 3 (cross, cross, roll in sensor axes),
    magnetometer 3 (one per body axis), sun sensor 3 (one per body axis,
    renormalized), orbit knowledge 6 for `GpsNoise` (3 position then 3
    velocity) and 0 for `Truth`
    (`native/core/src/adcs/sensors/star_tracker.rs:8`-`:10`,
    `native/core/src/adcs/sensors/magnetometer.rs:8`-`:10`,
    `native/core/src/adcs/sensors/sun.rs:8`-`:10`,
    `native/core/src/adcs/sensors/orbit.rs:8`-`:9`).
- **Measurements carry their FSW reference vectors and noise covariances**,
  so the estimator stays environment-free: `MagnetometerField` carries
  `b_ref_i_t` and `sigma_t`, `SunVector` carries `s_ref_i` and `sigma_rad`,
  and `StarTrackerQuaternion` carries the body-frame attitude-error
  covariance `r_att_rad2` (row-major 3×3, rad²)
  (`native/core/src/adcs/sensors/mod.rs:52`, `:59`, `:67`). The MEKF reads
  these directly and never consults the `AocsEnvironment`.
- **Nominal-interval noise scaling for the gyro**: ARW and RRW are scaled by
  the NOMINAL interval `dt_nom = 1 / sample_rate_hz` (ARW `σ_v / √dt_nom`,
  RRW walk `σ_u √dt_nom`), never measured time deltas, keeping replay
  independent of float-grid jitter
  (`native/core/src/adcs/sensors/gyro.rs:26`-`:29`, `:79`-`:81`).
- **CSS eclipse dropout threshold**: a coarse sun sensor is blinded when the
  shared shadow function reports `shadow_factor` below `0.5` (penumbra
  beyond half occultation) (`native/core/src/adcs/sensors/sun.rs:28`,
  `:78`).
- **Nav channels use the empty-equals-absent convention**: the
  covariance-family channels (`bias_est_rad_s`, `cov_diag`,
  `attitude_err_rad`, `nees`) are ALL empty (estimator with no covariance,
  e.g. `PerfectNav`) or ALL times-length (e.g. the MEKF) — never mixed
  (`native/core/src/adcs/simulation/nav_telemetry.rs:8`-`:12`, `:56`).
- **MEKF error-state order attitude xyz then bias xyz** on a plain
  `[[f64; 6]; 6]`: the 6×6 covariance orders the attitude-error block first
  (xyz) then the gyro-bias-error block (xyz); nalgebra stays inside
  `mekf.rs` and the shared `NavigationState` carries the plain array
  (`native/core/src/adcs/estimation/mekf.rs:168`-`:170`,
  `native/core/src/adcs/estimation/mod.rs:60`-`:64`).

### FROZEN conventions added by M6

- **Guidance constructions**. The three pointing modes are TRIAD-style
  constructions over a primary inertial direction (mapped onto
  `boresight_b` exactly) and a secondary direction resolving the roll DOF
  (mapped onto `secondary_b` as closely as possible), REUSING the
  single-home TRIAD solver `triad_attitude` — never reimplemented
  (`native/core/src/adcs/guidance/pointing.rs:4`-`:9`). Frozen mode ids:
  `sun_pointing`, `velocity_aligned`, `ground_target_track`,
  `quaternion_profile`, `detumble`.
  - `SunPointing` / `VelocityAligned`: secondary toward the orbit normal;
    `omega_ref = alpha_ref = 0` exactly (the M5 analytic sun is a fixed
    inertial direction; the orbital-rate rotation of the velocity direction
    is absorbed by feedback — documented v1 decisions,
    `native/core/src/adcs/guidance/pointing.rs:136`-`:143`, `:204`-`:210`).
  - `GroundTargetTrack` FROZEN rate model: `omega_ref_b_rad_s` is a central
    finite difference of the full attitude construction with half step
    `h = 0.1 s` (`GROUND_TRACK_RATE_HALF_STEP_S`,
    `native/core/src/adcs/guidance/pointing.rs:36`), evaluated on the
    LINEARIZED spacecraft state `r(t ± h) = r ± h·v` (v held constant)
    with the target rotated analytically about +z by
    `θ = gmst0 + ω_body·t`; `alpha_ref = 0`
    (`native/core/src/adcs/guidance/pointing.rs:350`-`:373`).
  - `QuaternionProfile` FROZEN semantics: clamped to the first/last knot
    with zero rates outside the track; inside segment `k` a
    constant-eigenaxis rotation from knot `k` toward `k+1` (analytic slerp)
    with the constant eigenaxis rate as `omega_ref` and `alpha_ref = 0`;
    FROZEN hemisphere continuity — knot 0 is canonicalized, each subsequent
    stored knot is sign-flipped when its dot with the previous STORED knot
    is negative, so a configured `q`/`−q` pair never produces a π jump
    (`native/core/src/adcs/guidance/profile.rs:33`-`:43`).
  - `Detumble` echo semantics: the reference echoes the current attitude
    ESTIMATE (normalized, canonicalized) with zero rates — it exists so a
    timeline slot can pair with the B-dot controller, which ignores the
    reference (`native/core/src/adcs/guidance/profile.rs:180`-`:208`).
- **Eigenaxis slew shaping** (`native/core/src/adcs/guidance/slew.rs`).
  With a `SlewConfig` present, every mode transition whose attitude step
  exceeds `SLEW_SKIP_ANGLE_RAD = 1e-9` plans a trapezoidal
  (bang-coast-bang) constant-eigenaxis profile: with `w = max_rate_rad_s`,
  `a = max_accel_rad_s2`, and `θ` the eigenaxis angle, `θ >= w²/a` plans
  the trapezoid (`t_ramp = w/a`, `T = θ/w + w/a`), otherwise the triangle
  (`w_pk = sqrt(θ·a)`, `t_ramp = w_pk/a`, `T = 2·w_pk/a`)
  (`native/core/src/adcs/guidance/slew.rs:92`-`:138`). FROZEN v1 decision:
  the slew targets the incoming reference AS CAPTURED AT SLEW START — a
  rotating incoming reference accumulates a small residual during the slew
  that feedback absorbs after handoff
  (`native/core/src/adcs/guidance/timeline.rs:141`-`:145`). The transition
  record is emitted ONCE at slew start (M5 record semantics; agility
  metrics rely on it), and `active_mode_id` reports the TARGET mode's id
  while the slew runs — the slew is an internal wrapper, not a mode
  (`native/core/src/adcs/guidance/timeline.rs:203`-`:209`). With `slew`
  `None` the transition path is bit-identical to M5.
- **Controller laws** (all reject non-finite inputs BEFORE computing — the
  PD idiom; a controller must never emit NaN into the ZOH seam):
  - PID (`quaternion_feedback_pid`): steps 1–3 identical to the frozen M4
    PD law; per call the integral state advances FIRST then clamps
    (clamping anti-windup)
    `s_i = clamp(s_i + e_i·dt, ±integral_limit_rad_s[i])`, and
    `τ_i = −kp_i e_i − kd_i (ω − ω_ref)_i − ki_i s_i`; with `ki = 0` the
    output is bit-identical to the PD; `reset()` zeroes the integral
    (`native/core/src/adcs/control/pid.rs:80`-`:103`).
  - LQR (`lqr`): per-axis analytic CARE closed forms solved once at build
    time — for the double integrator `J θ̈ = u` with `Q = diag(q1, q2)`
    and scalar `R = r`, `kp = sqrt(q1/r)` and
    `kd = sqrt((q2 + 2·J·sqrt(r·q1))/r)`; the runtime law is the PD
    structure with the solved gains. FSW-side plant knowledge is a
    DELIBERATE decision: `LqrConfig.inertia_b_kg_m2_diag` is independent of
    the truth `MassProperties` so inertia knowledge-error studies can skew
    it (`native/core/src/adcs/control/lqr.rs:69`-`:97`, `:29`-`:32`).
  - B-dot (`bdot_detumble`): filtered-derivative law over the FSW-side
    body field `b = ControlInputs::b_field_b_t` — first tick primes the
    filter and emits a zero dipole; then per axis
    `raw = (b − prev_b)/dt`, `α = exp(−dt/τ_filter)`,
    `b_dot_filt = α·b_dot_filt + (1−α)·raw`,
    `dipole = −gain·b_dot_filt` (`ControllerOutput::Dipole`). Dissipation
    argument: `dB_B/dt ≈ −ω × B_B`, so
    `τ·ω = k(⟨ω,B⟩² − |B|²|ω|²) ≤ 0` (Cauchy–Schwarz) — B-dot
    monotonically dissipates rotational kinetic energy except when ω is
    parallel to the field
    (`native/core/src/adcs/control/bdot.rs:8`-`:19`, `:58`-`:81`).
- **Momentum manager** (staged between CONTROL and ALLOCATE,
  `native/core/src/adcs/control/momentum.rs`): from the body-frame stored
  wheel momentum `h_b = Σ_i s_i h_i` it runs a hysteresis window — open at
  `|h_b| >= h_trigger_nms`, close at `|h_b| <= h_target_nms` — and while a
  window is open stages (i) the MTQ cross-product unload dipole
  `m = k_mtq_per_s · (h_b × B_b) / ⟨B_b, B_b⟩` — units
  `(1/s)·(N·m·s)·T/T² = N·m/T = A·m²` exactly, a named NO-conversion point
  (`native/core/src/adcs/control/momentum.rs:179`-`:184`) — realizing the
  component of `−k·h_b` orthogonal to `B` (the parallel component is
  magnetically unrealizable), and (ii) the RCS desat torque request
  `−k_per_s · h_b` routed to the RCS allocator through
  `AllocationFeedback::rcs_torque_request_b_nm`. A window that CLOSES emits
  exactly one `DesatEventRecord` (REUSED from `analysis/adcs` — single
  home): `start_time_s` = opening tick, `end_time_s` = closing tick,
  `delta_momentum_nms` = opening `|h_b|` minus closing `|h_b|`. The staged
  dipole merges into the controller output (`BodyTorque` becomes `Both`,
  dipoles sum; exhaustive match, no wildcard arm); with no manager the
  stage is skipped bit-identically
  (`native/core/src/adcs/control/momentum.rs:191`-`:263`, `:269`).
- **Allocation layer contracts**:
  - `AllocationFeedback` is the frozen per-tick plant-feedback seam:
    `wheel_momenta_nms`, `gimbal_angles_rad`, `b_field_b_t` (FSW-side
    body field), `rcs_torque_request_b_nm`, `dt_s`
    (`native/core/src/adcs/allocation/mod.rs:88`).
  - CMG SR steering (`cmg_sr_steering`): the frozen sign contract against
    the CMG truth runtime — the cluster's platform torque is
    `τ = −A δ̇` with column `j` of `A` equal to `h_rj t_j(δ_j)` (N·m·s),
    so realizing `τ` solves `A δ̇ = −τ`:
    `δ̇ = −Aᵀ (A Aᵀ + λ I)⁻¹ τ` with
    `λ = λ0 · exp(−m / singularity_measure_scale)` ((N·m)²·s², the units of
    the `A Aᵀ` entries) and the DIMENSIONLESS singularity measure
    `m = sqrt(det(Â Âᵀ))` built from the UNIT transverse columns
    `t_j(δ_j)` (matching the wheel allocator's unit-axis gramian
    convention). Rate realization is the truth runtime's own
    `CmgRuntime::realized_gimbal_rate` (symmetric clamp + at-or-beyond stop
    zeroing — single home, never reimplemented); achieved torque
    `−A δ̇_clamped` is recomputed AFTER clamping
    (`native/core/src/adcs/allocation/cmg.rs:1`-`:27`).
  - MTQ allocation (`mtq_cross_product`): `d = A_pinv m_des` with NO sign
    flip (device dipoles add directly — unlike the wheel reaction
    contract), clamped per device; achieved torque REPORTING is
    `cross(A·d_clamped, B_body)` when a field sample exists, zeros
    otherwise (no field sample means no KNOWN torque)
    (`native/core/src/adcs/allocation/mtq.rs:1`-`:15`).
  - RCS allocation (`rcs_duty_pinv`): FROZEN v1 duty-factor semantics —
    each throttle is a duty factor realized as segment-average torque
    under the ZOH hold (a throttle `u` over one tick delivers the same
    angular impulse as a full-thrust pulse of width `u·dt`; true pulse
    trains are v2). Thrusters are UNIDIRECTIONAL: negative pseudoinverse
    components clamp to 0; throttles strictly below `min_duty` are zeroed
    EXACTLY (quantization, not saturation). Torque columns are taken about
    the COM — `τ_j = torque_b(1) − com × force_b(1)`, the same named
    COM conversion point as `ActuatorSuite::evaluate`
    (`native/core/src/adcs/allocation/rcs.rs:8`-`:20`, `:91`-`:96`).
  - `CompositeAllocator` (`composite`) dispatch (exhaustive over
    `ControllerOutput`, no wildcard arm): `BodyTorque` → primary;
    `Dipole` → MTQ allocator (primary wheel/CMG channels ZERO-FILLED to
    the declared counts, so a dipole-only tick still produces suite-shaped
    commands); `Both` splits — torque to the primary, dipole to the MTQ.
    Independently, a momentum-manager RCS request routes to the RCS
    allocator. Merged telemetry: achieved torque is the SUM primary + MTQ
    + RCS in that fixed order; `saturated` is the OR of engaged
    components; **`singularity_measure` is the PRIMARY's measure** (frozen
    telemetry contract — the wheel allocator's constant `sqrt(det(A Aᵀ))`
    or the CMG allocator's gimbal-dependent unit-column measure; a
    dipole-only tick records 0.0)
    (`native/core/src/adcs/allocation/composite.rs:1`-`:16`, `:69`-`:78`).
- **Pipeline context population**: the FSW-side environment channels are
  computed once per tick from the AOCS environment and the ESTIMATED
  attitude, never raw truth attitude — `b_field_b_t =
  quat_rotate_inv(nav.q_bi, B_I)` with `B_I` sampled at the truth position
  (consumed by CONTROL, MOMENTUM, and ALLOCATE), and `sun_direction_i` from
  `AocsEnvironment::sun_direction_i` populates `GuidanceContext`
  (`native/core/src/adcs/pipeline.rs:426`-`:443`).
- **Coupled truth (M6; request surface DELETED by K5)**: pre-K5 the request
  carried `coupled: Some(CoupledTruthConfig)` exactly when
  `rigid_body.layout` was coupled (`coupled.mass0_kg` `Some` exactly when
  the layout carried a mass state). K5 deleted `CoupledTruthConfig` with
  the truth seeds — coupled truth initial state lives on the lane's
  `SpacecraftState` and truth integration on the lane dynamics component;
  `decode_truth` reads r, v from the leading translational block instead
  of a reference orbit. Still current: an RCS suite under coupled truth
  requires `has_mass` (the truth constructor enforces the same rule), and
  FROZEN: initial CMG gimbal angles are ZEROS — the spacecraft-derived
  compile gates reject non-zero initial gimbal angles
  (`native/core/src/simulation/adcs.rs`).
- **Authoritative-state echoes (response surface DELETED by K6)**: pre-K6
  the response's `final_state_flat` repeated the FULL terminal object state
  (translational r/v, optional mass, then the attitude block) and
  `AdcsComponent::tick` re-published the per-tick authoritative object
  state as a component-state sample on `StateChannel::Attitude`. K6 deleted
  both (frozen convention 7 — the trace is the only consumer surface): the
  per-tick echo is GONE (`StateChannel::Attitude` carries FSW-derived
  telemetry only), and the terminal convenience is renamed
  `final_attitude_flat` — the attitude-only trailing
  `[q(4), omega(3), h_wheels(N), delta_gimbals(M)]` slice of the terminal
  authoritative object state (bit-identical suffix; length
  `7 + wheel_count + gimbal_count`; DECIDED). Authoritative absolute state
  is read from the kernel trace instead:
  `SpacecraftRun::object_state_samples()` (Python
  `SpacecraftSimulationResult.object_state_samples` plus the
  `object_state_array` / `object_state_times_s` / `object_state_layout`
  views). Pinned by `native/core/tests/unified_engine_refactor.rs` and
  `native/core/tests/adcs_closed_loop_m6.rs`.

## Native Core

### Source Files

- `native/core/src/adcs/mod.rs` — module home, frozen-convention doc header,
  explicit `pub use` re-export lists
- `native/core/src/adcs/simulation/request.rs` — `AocsComponentRunRequest`
  (K3 rename of `AocsSimulationRequest`) + `EstimatorConfig` — validated
  FSW-ONLY input. K5 deleted the truth seeds (`q0_bi`, `omega0_b_rad_s`,
  `wheel_momenta0_nms`), the M6 `CoupledTruthConfig`, and the
  truth-segment integrator (`default_integrator` is GONE): truth initial
  state and truth integration are lane properties
- `native/core/src/adcs/simulation/service.rs` — `AocsComponentCompiler`
  prepare + `AocsFswRuntime` (pure FSW strategy reading kernel truth),
  allocator-chain assembly, interior gyro sub-grid `t_eval`,
  per-tick navigation recording, segment-handoff renormalization
- `native/core/src/adcs/simulation/telemetry.rs` — crate-private
  `AocsTelemetryRecorder` emitting the frozen `AdcsTelemetryView` (M6 folds
  live desat events in tick order)
- `native/core/src/adcs/simulation/nav_telemetry.rs` — `NavTelemetry` SoA +
  crate-private recorder (M5)
- `native/core/src/adcs/pipeline.rs` — `FswPipeline` (frozen tick order incl.
  the M6 momentum stage), per-channel cadence classification, interior gyro
  sub-sample sensing
- `native/core/src/adcs/estimation/mod.rs` — `AttitudeTruth` (M6 adds
  `gimbal_angles_rad`), `NavigationState`, `EstimatorUpdateRecord`,
  `AttitudeEstimator` seam, `PerfectNav`
- `native/core/src/adcs/estimation/mekf.rs` — `Mekf`, `MekfConfig`,
  `InitialAttitude` (M5 MEKF)
- `native/core/src/adcs/estimation/triad.rs` — `triad_attitude` (M5 TRIAD
  initializer, reused by the M6 pointing modes)
- `native/core/src/adcs/sensors/` — `mod.rs` (measurement types +
  `AttitudeSensor` seam), `environment.rs` (`AocsEnvironment` facade),
  `gyro.rs` / `star_tracker.rs` / `magnetometer.rs` / `sun.rs` / `orbit.rs`
  (M5 models), `suite.rs` (`SensorSuiteSpec` + builder)
- `native/core/src/adcs/guidance/mod.rs` / `modes.rs` / `pointing.rs` /
  `profile.rs` / `slew.rs` / `timeline.rs` — guidance seam, M4 + M6 modes,
  registry, eigenaxis slew shaping, timeline/manager
- `native/core/src/adcs/control/mod.rs` / `pd.rs` / `pid.rs` / `lqr.rs` /
  `bdot.rs` / `momentum.rs` / `registry.rs` — control seam, the four
  compiled control laws, momentum manager, controller registry
- `native/core/src/adcs/allocation/mod.rs` / `cmg.rs` / `mtq.rs` / `rcs.rs`
  / `composite.rs` — allocator seam, wheel pseudoinverse, SR-inverse CMG
  steering, MTQ/RCS allocators, composite dispatch
- `native/core/tests/adcs_closed_loop_m4.rs`, `adcs_sensors_gyro_m5.rs`,
  `adcs_sensors_vector_m5.rs`, `adcs_mekf_m5.rs`, `adcs_closed_loop_m5.rs`,
  `adcs_closed_loop_m5_montecarlo.rs`, `adcs_closed_loop_m6.rs`,
  `attitude_cmg_rcs_m6.rs` — public-API integration tests (milestone key
  tests)

### Public Types

| Type | Location | Description |
|------|----------|-------------|
| `AocsComponentRunRequest` | `native/core/src/adcs/simulation/request.rs:54` | Validated FSW-ONLY executable input (K3 rename of `AocsSimulationRequest`): `RigidBodySpec` plant knowledge, tick grid (`t_start_s`, `control_dt_s`, `tick_count`), estimator/sensor/environment/guidance/controller/allocator configs, `slew`, `cmg_allocator`, `momentum_manager`, master seed. K5 deleted the truth seeds (`q0_bi`, `omega0_b_rad_s`, `wheel_momenta0_nms`), the M6 `CoupledTruthConfig`, and the truth-segment integrator — truth initial state lives on `SpacecraftState` and truth integration on the lane (`LaneDynamicsSpec` + simulation-level `PropagationOptions`; assess-payload exposes it at `/spec/simulate/integrator`) |
| `EstimatorConfig` | `native/core/src/adcs/simulation/request.rs:101` | Estimator selection enum (`PerfectNav`, `Mekf(MekfConfig)`) — deliberately NOT a `Default` (explicit-never-default) |
| `AocsComponentRunResponse` | `native/core/src/adcs/simulation/service.rs:97` | Recorded `AdcsTelemetryView` + `final_attitude_flat` (K6: attitude-only terminal convenience block — the trailing `[q(4), omega(3), h_wheels(N), delta_gimbals(M)]` slice of the terminal authoritative object state; the former `final_state_flat` full-truth field is deleted) + final time + seed + `NavTelemetry` (`nav` field) + `sensors` (`Vec<SensorTelemetry>`, raw per-sensor measurement telemetry, empty = no sensors). Carries NO authoritative absolute state (frozen convention 7) |
| `PreparedAocsComponentRun` | `native/core/src/adcs/simulation/service.rs:128` | Prepared (compiled) component run — K3 pure FSW: assembled `FswPipeline`, rigid-body layout, the attitude-only decode context (`reference_orbit`, `None` for coupled layouts), tick grid, interior gyro multiplicity, seed (fields crate-internal). Replaced the K3-deleted `PreparedAocsSimulation`, which still owned concrete `RigidBodyDynamics` truth |
| `AocsFswRuntime` | `native/core/src/adcs/simulation/service.rs:157` | Kernel-owned execution state for one prepared AOCS component (K3 pure-FSW strategy): reads kernel truth (`ObjectState` + latest dense `TrajectoryInterval`) per tick, runs the pipeline, stages actuator commands + telemetry. Replaced the K3-deleted `AocsSimulationService` orchestration boundary (there is no standalone ADCS run anymore — the unified kernel drives the runtime through `AdcsComponent`) |
| `AocsComponentCompiler` | `native/core/src/adcs/simulation/service.rs:384` | Compile boundary (unit struct): `prepare(Validated<AocsComponentRunRequest>)` assembles the pipeline + allocator chain into a `PreparedAocsComponentRun` |
| `FswPipeline` | `native/core/src/adcs/pipeline.rs:187` | The one FSW pipeline: sensor channels (each with its named noise substream + derived cadence), estimator, mode manager, controller, optional momentum manager (`:202`), allocator, environment, tick index |
| `FswTickOutput` | `native/core/src/adcs/pipeline.rs:48` | Everything one tick produced: nav state, reference, active mode id, commanded torque (post-momentum), commanded total body dipole `mtq_dipole_cmd_b_a_m2` (A*m^2, the dipole component of the same post-momentum output; zeros for a pure BodyTorque tick), allocation, optional transition record, dropouts, `sensor_samples` (raw per-sensor outcomes, one `SensorTickSample` per DUE channel), update records; M6 adds `desat_events` and `desat_active` |
| `AttitudeTruth` | `native/core/src/adcs/estimation/mod.rs:28` | Per-tick (or sub-sample) truth snapshot handed across the truth/FSW seam (q_bi, ω, wheel momenta, M6 gimbal angles, r/v km) — FSW never reads raw state offsets; only the CMG allocator consumes the gimbal channel (via `AllocationFeedback`), estimators never read it |
| `NavigationState` | `native/core/src/adcs/estimation/mod.rs:51` | Estimated t, q_bi, ω, optional gyro bias (`:60`) and optional row-major 6×6 error-state covariance (`:64`, attitude xyz then bias xyz); `None` for `PerfectNav` |
| `EstimatorUpdateRecord` | `native/core/src/adcs/estimation/mod.rs:71` | One measurement-update diagnostic: time, sensor, innovation, innovation-covariance diagonal, NIS, gate outcome |
| `AttitudeEstimator` (trait) | `native/core/src/adcs/estimation/mod.rs:88` | Estimator seam: `name`, `initialize`, `ingest_truth` (default no-op), `propagate_to`, `update`, `navigation_state`, `drain_update_records` (default empty) |
| `PerfectNav` | `native/core/src/adcs/estimation/mod.rs:141` | Explicit debug estimator echoing ingested truth (quaternion normalized on read); ignores measurements; no covariance |
| `Mekf` | `native/core/src/adcs/estimation/mekf.rs:162` | Multiplicative EKF (Lefferts/Markley 6-error-state): gyro-propagated reference quaternion, discrete Q from σ_v/σ_u, star-tracker and vector (sun/magnetometer) updates, Joseph-form covariance, multiplicative reset, chi-square gating, TRIAD or direct-star init |
| `MekfConfig` | `native/core/src/adcs/estimation/mekf.rs:78` | MEKF tuning: σ_v, σ_u, `initial_attitude`, initial attitude/bias sigmas, optional `gate_chi2` (independent of the truth-side `GyroSpec`) |
| `InitialAttitude` | `native/core/src/adcs/estimation/mekf.rs:143` | MEKF initial-attitude source: explicit `Quaternion([f64;4])` or `Triad` |
| `MeasurementKind` | `native/core/src/adcs/sensors/mod.rs:46` | Kind-tagged payload (`GyroRate`, `StarTrackerQuaternion`, `MagnetometerField`, `SunVector`, `OrbitState`); consumers match exhaustively — `drives_propagation` (`:85`) routes the gyro |
| `Measurement` | `native/core/src/adcs/sensors/mod.rs:98` | Time-tagged, sensor-named measurement |
| `SensorDropoutRecord` | `native/core/src/adcs/sensors/mod.rs:111` | One scheduled sample a sensor did not produce (time + sensor name), logged by the pipeline |
| `SensorKind` | `native/core/src/adcs/sensors/mod.rs` | Frozen sensor-kind id (`gyro`/`star_tracker`/`magnetometer`/`sun_sensor`/`orbit` via `as_str`) for telemetry attribution |
| `SensorTickSample` | `native/core/src/adcs/sensors/mod.rs` | One sensor's raw-measurement outcome for one control tick: name, kind, `Option<MeasurementKind>` at the sensor's LAST due truth sample (`None` = dropout) |
| `SensorTelemetry` / `SensorTelemetryData` | `native/core/src/adcs/simulation/sensor_telemetry.rs` | Per-sensor raw measurement telemetry: due-tick `times_s`, per-row `valid` (false = dropout; the row repeats the last valid value — star-tracker hold seed is the identity quaternion, zeros elsewhere), kind-specific measurement arrays (gyro rad/s, star tracker quat, magnetometer tesla, sun unit body vector, orbit km + km/s); recorder mirrors `NavTelemetryRecorder`, no terminal row |
| `AttitudeSensor` (trait) | `native/core/src/adcs/sensors/mod.rs:126` | Sensor seam: `name`, `kind` (no default — every sensor declares its `SensorKind` at compile time), `sample_rate_hz`, `sample(truth, env, rng)` returns `Option` (`None` = dropout); `true_gyro_bias_rad_s` diagnostic (gyro only) |
| `AocsEnvironment` (trait) | `native/core/src/adcs/sensors/environment.rs:31` | FSW environment facade: `sun_direction_i`, `shadow_factor` (1 = sunlit, 0 = umbra), `b_field_i_t`, all on J2000 inertial axes |
| `NullAocsEnvironment` | `native/core/src/adcs/sensors/environment.rs:51` | Inert environment (no sun, always fully sunlit, no field) — the M4-equivalent default |
| `AnalyticAocsEnvironment` | `native/core/src/adcs/sensors/environment.rs:184` | Analytic M5 environment: fixed inertial sun, shared eclipse shadow geometry (`environment/eclipse`), M2 dipole field (`environment/magnetics`), occulting body at the inertial origin |
| `SunModelSpec` | `native/core/src/adcs/sensors/environment.rs:76` | Fixed analytic sun: inertial direction + distance (km) |
| `EclipseSpec` | `native/core/src/adcs/sensors/environment.rs:110` | Eclipse geometry: `EclipseModel` + occulting-body radius + sun radius (km) |
| `AocsEnvironmentSpec` | `native/core/src/adcs/sensors/environment.rs:142` | Declarative environment spec (optional sun/field/eclipse); all-`None` `Default` builds `NullAocsEnvironment`; an eclipse model requires a sun model |
| `GyroSensor` | `native/core/src/adcs/sensors/gyro.rs:65` | Rate gyro: ARW/RRW noise, random-walk bias, optional scale/misalignment; the only sensor that drives MEKF propagation and the only one sampled at interior sub-tick times |
| `StarTrackerSensor` | `native/core/src/adcs/sensors/star_tracker.rs:39` | Star tracker: small-angle error quaternion in sensor axes, sensor-to-body mounting, sun/earth exclusion + rate-limit dropouts; precomputes the body-frame `r_att_rad2` |
| `MagnetometerSensor` | `native/core/src/adcs/sensors/magnetometer.rs:35` | Magnetometer: noise + bias + misalignment over the environment field; emits measured body field, FSW reference inertial field, and σ |
| `SunSensor` | `native/core/src/adcs/sensors/sun.rs:32` | Coarse sun sensor: eclipse-aware (shadow < 0.5 blinds), FOV-gated, angular noise |
| `OrbitKnowledgeSensor` | `native/core/src/adcs/sensors/orbit.rs:28` | Onboard orbit knowledge (`Truth` or `GpsNoise`), the only translational sensor; fixed name `orbit_knowledge` |
| `SensorSuiteSpec` | `native/core/src/adcs/sensors/suite.rs:39` | Declarative onboard sensor suite; `Default` empty suite is the M4-equivalent behavior |
| `NavTelemetry` | `native/core/src/adcs/simulation/nav_telemetry.rs:22` | Navigation telemetry SoA: one row per control tick (no terminal row); estimate + optional covariance-family channels (empty-equals-absent) + chronological update/dropout records |
| `AttitudeReference` | `native/core/src/adcs/guidance/mod.rs:25` | Commanded reference: q_ri, reference rate (rad/s), reference angular acceleration (rad/s², zero in all steady modes; populated by the M6 eigenaxis slew) |
| `GuidanceContext` | `native/core/src/adcs/guidance/mod.rs:77` | Per-tick guidance inputs: `t_s`, `nav` estimate, inertial orbit `orbit_r_i_km` (km) / `orbit_v_i_km_s` (km/s), M6 `sun_direction_i` (from the AOCS environment; `None` without a sun model), M9 `pub target` slot (`:92`; see the M9 — RPO Seams section: populated ONLY by the RPO component lane, always `None` on an ADCS-only lane) |
| `AttitudeGuidance` (trait) | `native/core/src/adcs/guidance/mod.rs:96` | Guidance mode seam: stable `mode_id` + `reference(ctx)`; fails explicitly on degenerate input, never silently holds identity |
| `InertialHold` | `native/core/src/adcs/guidance/modes.rs:74` | Fixed reference-to-inertial quaternion hold (canonicalized, normalized at construction) |
| `LvlhHold` | `native/core/src/adcs/guidance/modes.rs:117` | LVLH tracking via `rsw_basis_from_rv` (frozen body-axes-equal-RSW-triad convention) |
| `AntennaAlign` | `native/core/src/adcs/guidance/modes.rs:189` | NEW (C9). Antenna-align guidance: the FROZEN deterministic shortest rotation taking the body `boresight_b` onto the inertial `target_dir_i` (the roll about the boresight is pinned by the shortest-rotation choice — deterministic, not physically constrained); both vectors validated and stored EXACTLY unit; the orbit state is ignored (fixed inertial target); `mode_id` = `"antenna_align"` |
| `SunPointing` | `native/core/src/adcs/guidance/pointing.rs:92` | M6: TRIAD construction pointing `boresight_b` at the environment sun, `secondary_b` toward the orbit normal; zero reference rates (frozen id `sun_pointing`) |
| `VelocityAligned` | `native/core/src/adcs/guidance/pointing.rs:154` | M6: TRIAD construction aligning `boresight_b` with the inertial velocity direction, secondary toward the orbit normal; zero reference rates (frozen id `velocity_aligned`) |
| `GroundTargetTrack` | `native/core/src/adcs/guidance/pointing.rs:224` | M6: TRIAD construction pointing `boresight_b` at a fixed surface target on a rotating spherical body, secondary toward the velocity; FROZEN finite-difference rate model (h = 0.1 s, linearized state) (frozen id `ground_target_track`) |
| `QuaternionProfile` | `native/core/src/adcs/guidance/profile.rs:44` | M6: time-tagged quaternion track with constant-eigenaxis segment interpolation (analytic slerp), endpoint clamping, and frozen hemisphere continuity (frozen id `quaternion_profile`) |
| `Detumble` | `native/core/src/adcs/guidance/profile.rs:185` | M6: rate-damping reference echoing the attitude estimate with zero rates, pairing a timeline slot with the B-dot controller (frozen id `detumble`) |
| `SlewConfig` | `native/core/src/adcs/guidance/slew.rs:31` | M6: eigenaxis slew limits — `max_rate_rad_s`, `max_accel_rad_s2` (both strictly positive finite) |
| `GuidanceModeConfig` | `native/core/src/adcs/guidance/modes.rs:240` | Declarative mode config: `InertialHold`, `LvlhHold`, M6 `SunPointing`, `GroundTargetTrack`, `VelocityAligned`, `QuaternionProfile`, `Detumble`, the C9 comms variant `AntennaAlign` (`:248`), and M9 `TargetPointing` (`:285`) and `PortAlignment` (`:293`) — the RPO variants (see the M9 — RPO Seams section) |
| `GuidanceModeRegistry` | `native/core/src/adcs/guidance/modes.rs:356` | Closed-set registry, compile-checked match with NO wildcard arm; the C9 comms variant `AntennaAlign` gained its arm in BOTH `build` and `validate` |
| `ModeTimelineEntry` | `native/core/src/adcs/guidance/timeline.rs:22` | One timeline entry: activation time + mode config |
| `ModeTimeline` | `native/core/src/adcs/guidance/timeline.rs:31` | Validated chronological timeline; frozen right-continuous lookup matching the ZOH convention |
| `ModeManager` | `native/core/src/adcs/guidance/timeline.rs:81` | Stateful per-tick mode resolution; emits one `ModeTransitionRecord` per mode change (reused from `analysis/adcs` — single home); M6 optionally wraps transitions in planned eigenaxis slews |
| `ControlInputs` | `native/core/src/adcs/control/mod.rs:42` | Per-tick controller inputs: t, dt, nav, reference, wheel-momenta plant feedback (`:50`, consumed by the momentum manager), M6 `b_field_b_t` (`:55`, FSW-side body field; consumed by B-dot) |
| `ControllerOutput` | `native/core/src/adcs/control/mod.rs:66` | `BodyTorque` (PD/PID/LQR) / `Dipole` (B-dot) / `Both` (momentum-manager merge) — scaffold-frozen variant set; downstream matches have NO wildcard arm |
| `AttitudeController` (trait) | `native/core/src/adcs/control/mod.rs:85` | Controller seam — THE native extension point: `controller_id`, `control`, `reset` (called on every mode transition) |
| `PdGains` / `QuaternionFeedbackPd` | `native/core/src/adcs/control/pd.rs:18` / `:91` | M4 PD: frozen law `τ_i = −kp_i e_i − kd_i (ω − ω_ref)_i` with `e = quat_rotation_vector(quat_error(q_ri, q_bi))`; double-cover safe; memoryless |
| `PidGains` | `native/core/src/adcs/control/pid.rs:21` | M6 PID gains: per-axis kp (N·m/rad), kd (N·m·s/rad), ki (N·m/(rad·s), 0 disables the axis integral), anti-windup `integral_limit_rad_s` (rad·s, strictly positive) |
| `PidController` | `native/core/src/adcs/control/pid.rs:104` | M6 PID (frozen id `quaternion_feedback_pid`): PD law + advance-then-clamp integral (clamping anti-windup); `reset` zeroes the integral state |
| `LqrConfig` | `native/core/src/adcs/control/lqr.rs:28` | M6 LQR design config: FSW-side assumed inertia diagonal (deliberately independent of truth `MassProperties`), per-axis Q/R weights (all strictly positive) |
| `LqrController` | `native/core/src/adcs/control/lqr.rs:98` | M6 LQR (frozen id `lqr`): per-axis analytic CARE gains solved once at build (`kp = sqrt(q1/r)`, `kd = sqrt((q2 + 2 J sqrt(r q1))/r)`); memoryless PD-structure runtime law |
| `BdotConfig` | `native/core/src/adcs/control/bdot.rs:32` | M6 B-dot config: dipole gain (A·m²·s/T) + first-order filter time constant (s), both strictly positive finite |
| `BdotController` | `native/core/src/adcs/control/bdot.rs:82` | M6 B-dot detumble (frozen id `bdot_detumble`): filtered finite-difference field rate, `dipole = −gain·b_dot_filt`, first tick primes the filter; `reset` clears filter state |
| `RcsDesatConfig` / `MomentumManagerConfig` | `native/core/src/adcs/control/momentum.rs:38` / `:45` | M6 momentum-manager config: hysteresis `h_trigger_nms` / `h_target_nms`, MTQ gain `k_mtq_per_s` (0 disables), optional RCS stage gain `k_per_s`; at least one desat authority required |
| `MomentumManager` | `native/core/src/adcs/control/momentum.rs:131` | M6 stateful momentum manager: hysteresis-windowed MTQ/RCS desaturation staging between CONTROL and ALLOCATE; emits `DesatEventRecord`s on window close |
| `ControllerConfig` | `native/core/src/adcs/control/registry.rs:14` | Declarative controller config: `QuaternionFeedbackPd`, M6 `Pid`, `Lqr`, `Bdot` |
| `ControllerRegistry` | `native/core/src/adcs/control/registry.rs:46` | Closed-set registry, compile-checked match with NO wildcard arm |
| `WheelAllocatorConfig` | `native/core/src/adcs/allocation/mod.rs:44` | `null_space_unload_per_s` (1/s) — zero disables unloading EXACTLY |
| `AllocationResult` | `native/core/src/adcs/allocation/mod.rs:67` | Commands (frozen seam struct), achieved torque recomputed AFTER clamping, saturation flag, singularity measure (`:82`, the PRIMARY's measure under the composite — frozen telemetry contract) |
| `AllocationFeedback` | `native/core/src/adcs/allocation/mod.rs:88` | M6 per-tick plant feedback handed to allocators: wheel momenta, gimbal angles, FSW-side body field, momentum-manager RCS torque request, dt |
| `TorqueAllocator` (trait) | `native/core/src/adcs/allocation/mod.rs:104` | Allocator seam: `allocator_id` + `allocate(output, feedback)` |
| `WheelPseudoinverseAllocator` | `native/core/src/adcs/allocation/mod.rs:133` | Precomputed minimum-norm pseudoinverse `A_pinv = Aᵀ(A Aᵀ)⁻¹` + row-space projector; per tick `u = −A_pinv τ − k (I − P) h`, clamped per wheel |
| `CmgSteeringConfig` | `native/core/src/adcs/allocation/cmg.rs:52` | M6 SR steering config: `lambda0_n2m2s2` (≥ 0; 0 degenerates to the plain pseudoinverse) + `singularity_measure_scale` (dimensionless, > 0) |
| `CmgSteeringAllocator` | `native/core/src/adcs/allocation/cmg.rs:83` | M6 SR-inverse CMG steering (frozen id `cmg_sr_steering`): `δ̇ = −Aᵀ(A Aᵀ + λI)⁻¹ τ`, `λ = λ0 exp(−m/scale)`, dimensionless unit-column singularity measure, truth-runtime rate/stop realization |
| `MtqAllocator` | `native/core/src/adcs/allocation/mtq.rs:112` | M6 cross-product MTQ allocator (frozen id `mtq_cross_product`): `d = A_pinv m_des`, NO sign flip, per-device clamp; achieved torque reported against the FSW field sample |
| `RcsAllocatorConfig` / `RcsAllocator` | `native/core/src/adcs/allocation/rcs.rs:36` / `:75` | M6 RCS duty-cycle allocator (frozen id `rcs_duty_pinv`): pseudoinverse over COM-referenced torque columns, [0, 1] clamp (unidirectional thrusters), exact `min_duty` quantization |
| `CompositeAllocator` | `native/core/src/adcs/allocation/composite.rs:28` | M6 composite (frozen id `composite`): primary (wheel or CMG) + optional MTQ + optional RCS stages; frozen output routing and channel merge |

### Public API

| Function / Method | Location | Description |
|--------------------|----------|-------------|
| `AocsComponentCompiler::prepare` | `native/core/src/adcs/simulation/service.rs:392` | Compile a `Validated` request into a `PreparedAocsComponentRun`: assembled pipeline + M6 allocator chain (primary/MTQ/RCS + composite) + momentum manager + the attitude-only decode context. K3/K4 deleted the truth-construction half of the old `AocsSimulationService::prepare` (`build_attitude_only_rigid_body` / `build_coupled_rigid_body` are lane-dynamics concerns now) and the whole `simulate` / `run` loop (`propagate_segment` stepping, held-command swapping) — truth integration lives on the lane dynamics component |
| `AocsFswRuntime::new` | `native/core/src/adcs/simulation/service.rs:174` | Build the runtime from a prepared run; initializes the pipeline at `t_start_s` and clamps `interior_multiplicity.max(1)` |
| `AocsFswRuntime::advance_next_tick` | `native/core/src/adcs/simulation/service.rs:214` | One FSW tick against kernel truth: decode the boundary `ObjectState` (staleness-gated at `1e-9` s), resample the latest `[t_(k-1), t_k]` interval on the frozen interior sub-grid (tick `k > 0`), run `FswPipeline::tick`, record main + nav telemetry; returns `false` when all ticks are consumed |
| `AocsFswRuntime::finish` | `native/core/src/adcs/simulation/service.rs:332` | Terminal sample (re-evaluates the still-active reference) + validated `AocsComponentRunResponse`; errors unless every tick was consumed |
| `AocsComponentRunRequest::validate` (`Validatable`) | `native/core/src/adcs/simulation/request.rs:259` | Full request validation (see Validation Rules). K5 deleted `default_integrator` along with the request's truth-segment integrator field — the plan-frozen DOP853 defaults (rtol 1e-10, atol 1e-12) now live with the assess operation's `/spec/simulate/integrator` lowering (`native/config/src/dto/assess.rs`) |
| `EstimatorConfig::validate` | `native/core/src/adcs/simulation/request.rs:112` | Structural estimator-config validation (delegates to `MekfConfig::validate` for the `Mekf` variant). K5 deleted `CoupledTruthConfig` (and its `validate`) with the request truth seeds — the request carries no coupled-truth block |
| `FswPipeline::new` | `native/core/src/adcs/pipeline.rs:239` | Assemble the stages + optional momentum manager + environment + control_dt + master seed; derives one named noise substream and one cadence per sensor; rejects duplicate names, non-integer rate ratios, and more than one distinct interior multiplicity |
| `FswPipeline::initialize` | `native/core/src/adcs/pipeline.rs:320` | Reset stateful stages at `t_start` (mode manager incl. any in-progress slew, momentum-manager window — no event emitted, controller, estimator, tick index) |
| `FswPipeline::tick` | `native/core/src/adcs/pipeline.rs:354` | One tick in the FROZEN order over the truth sub-samples: interleaved sense/estimate, guide (slew-aware resolve; controller reset on transitions), control, M6 momentum stage (`:469`-`:487`), allocate (with `AllocationFeedback`) |
| `FswPipeline::terminal_reference` | `native/core/src/adcs/pipeline.rs:579` | Active guidance reference at the terminal truth time (no sensors sampled, no RNG draws, no transition) so the terminal telemetry reference is time-consistent |
| `FswPipeline::first_gyro_true_bias_rad_s` | `native/core/src/adcs/pipeline.rs:560` | Diagnostic: true simulated gyro bias of the first reporting sensor (6-dof NEES truth; telemetry only) |
| `AttitudeEstimator` methods | `native/core/src/adcs/estimation/mod.rs:90`-`:119` | `name`, `initialize`, `ingest_truth` (default no-op), `propagate_to`, `update`, `navigation_state`, `drain_update_records` (default empty) |
| `PerfectNav::new` | `native/core/src/adcs/estimation/mod.rs:149` | Infallible constructor (house precedent) |
| `Mekf::new` | `native/core/src/adcs/estimation/mekf.rs:188` | Build from a validated `MekfConfig`; seeds q_ref/bias/covariance to the configured prior |
| `Mekf` estimator methods | `native/core/src/adcs/estimation/mekf.rs:368` / `:378` / `:460` / `:553` / `:575` | `initialize`, `propagate_to` (gyro-driven reference + closed-form error-state transition + Farrenkopf Q), `update` (exhaustive kind dispatch, Joseph form, TRIAD/direct-star init), `navigation_state`, `drain_update_records` |
| `MekfConfig::validate` | `native/core/src/adcs/estimation/mekf.rs:95` | σ_v/σ_u finite non-negative, σ_att0 positive, σ_bias0 non-negative, `gate_chi2` positive when set, unit initial quaternion |
| `triad_attitude` | `native/core/src/adcs/estimation/triad.rs:35` | Deterministic two-vector attitude (`C_BI = M_i M_bᵀ`, frozen convention); rejects degenerate/near-parallel/non-finite observations; REUSED by the M6 pointing modes |
| `AttitudeSensor::sample` | `native/core/src/adcs/sensors/mod.rs:135` | Sample against truth drawing noise from the seeded substream, references from the environment; `None` = dropout |
| `GyroSensor::new` / `StarTrackerSensor::new` / `MagnetometerSensor::new` / `SunSensor::new` / `OrbitKnowledgeSensor::new` | `native/core/src/adcs/sensors/gyro.rs:91` / `star_tracker.rs:59` / `magnetometer.rs:48` / `sun.rs:44` / `orbit.rs:38` | Build the concrete M5 sensor models from the `mission/attitude.rs` hardware specs |
| `SensorSuiteSpec::validate` / `is_empty` | `native/core/src/adcs/sensors/suite.rs:67` / `:55` | All specs validate, all gyros share one bitwise-identical rate, names unique across all categories; empty-suite predicate |
| `build_sensor_suite` | `native/core/src/adcs/sensors/suite.rs:147` | Lower a suite spec into the boxed sensor list in the FROZEN build order (gyros, star trackers, magnetometers, sun sensors, orbit last) |
| `AocsEnvironmentSpec::validate` | `native/core/src/adcs/sensors/environment.rs:155` | Each configured part validates; an eclipse model requires a sun model |
| `AnalyticAocsEnvironment::new` / `build_aocs_environment` | `native/core/src/adcs/sensors/environment.rs:207` / `:289` | Build the analytic environment; all-`None` spec builds `NullAocsEnvironment` |
| `NavTelemetry::validate` | `native/core/src/adcs/simulation/nav_telemetry.rs:56` | Full channels match `times_s`; covariance-family channels all-empty or all-full; update/dropout records chronological |
| `AttitudeGuidance::reference` | `native/core/src/adcs/guidance/mod.rs:104` | Evaluate the mode's attitude reference for a tick context |
| `InertialHold::new` / `LvlhHold::new` | `native/core/src/adcs/guidance/modes.rs:85` / `:122` | M4 mode constructors (`InertialHold` validates + canonicalizes the quaternion) |
| `AntennaAlign::new` | `native/core/src/adcs/guidance/modes.rs:205` | NEW (C9). Validating constructor: `boresight_b` and `target_dir_i` each finite, non-zero, unit within `1e-9` (`UNIT_VEC_TOL`), stored NORMALIZED (exactly unit downstream — the quaternion-home style); degenerate input is rejected explicitly with the field named — guidance never silently holds identity |
| `AntennaAlign::reference` (`AttitudeGuidance` impl) | `native/core/src/adcs/guidance/modes.rs:228` | NEW (C9). The FROZEN deterministic shortest-rotation construction: with `b = boresight_b`, `t = target_dir_i`, `c = b·t`, `axis = b×t` — `‖axis‖ > 1e-12` rotates about the unit axis by `atan2(‖axis‖, c)`; parallel (`c > 0`) is the identity; ANTIPARALLEL rotates by π about the deterministic perpendicular `unit(b × e)`, `e` the standard basis vector along the smallest-magnitude component of `b` (ties broken by lowest index). The result is canonicalized (`quat_canonicalize`); `omega_ref_b_rad_s` and `alpha_ref_b_rad_s2` are exactly zero (the target is inertially fixed — the orbit state is ignored); the reference is constant and bit-stable across ticks and calls (a test asserts `to_bits` equality) |
| `SunPointing::new` / `VelocityAligned::new` | `native/core/src/adcs/guidance/pointing.rs:105` / `:168` | M6 constructors: boresight/secondary finite, unit within 1e-9, mutually orthogonal within 1e-9 |
| `GroundTargetTrack::new` | `native/core/src/adcs/guidance/pointing.rs:250` | M6 constructor: axes as above; latitude in [−π/2, π/2]; finite longitude/rotation rate/gmst0; strictly positive body radius |
| `QuaternionProfile::new` | `native/core/src/adcs/guidance/profile.rs:58` | M6 constructor: equal track lengths, at least 2 knots, finite strictly increasing times, unit knots; stores hemisphere-continuous normalized knots |
| `Detumble::new` | `native/core/src/adcs/guidance/profile.rs:190` | M6 constructor (no configuration) |
| `SlewConfig::validate` | `native/core/src/adcs/guidance/slew.rs:40` | Both slew limits strictly positive finite |
| `GuidanceModeConfig::validate` / `GuidanceModeRegistry::build` | `native/core/src/adcs/guidance/modes.rs:302` / `:364` | Per-variant structural validation (M6 variants delegate to their constructors; the C9 `AntennaAlign` arm validates by construct-and-discard through `AntennaAlign::new`, the single validation source); config → boxed mode (the C9 `AntennaAlign` arm boxes `AntennaAlign::new`), NO wildcard arm |
| `ModeTimeline::new` | `native/core/src/adcs/guidance/timeline.rs:40` | Non-empty, finite strictly increasing starts, every mode config validates |
| `ModeTimeline::entries` / `first_start_s` / `active_index_at` | `native/core/src/adcs/guidance/timeline.rs:54` / `:59` / `:71` | Accessors + frozen right-continuous active-entry lookup (`None` strictly before the first start; last entry active indefinitely) |
| `ModeManager::new` / `resolve` / `active_mode_id` / `reset` / `active_reference` | `native/core/src/adcs/guidance/timeline.rs:106` / `:150` / `:226` / `:235` / `:250` | Prebuild one mode per entry + optional `SlewConfig`; per-tick resolution with M6 slew wrapping (record emitted once at slew start; `active_mode_id` reports the TARGET id; first activation never slews); reset forgets mode and slew; terminal-reference evaluation is slew-aware |
| `AttitudeController::control` / `reset` | `native/core/src/adcs/control/mod.rs:86` / `:96` | Compute the tick command; reset internal state (pipeline calls it on every mode transition) |
| `PdGains::validate` / `QuaternionFeedbackPd::new` | `native/core/src/adcs/control/pd.rs:28` / `:97` | Every gain finite and strictly positive; PD constructor (rejects non-finite nav/reference BEFORE computing, `:112`-`:126`) |
| `PidGains::validate` / `PidController::new` | `native/core/src/adcs/control/pid.rs:38` / `:112` | kp/kd strictly positive finite, ki ≥ 0 finite, integral limits strictly positive finite; constructor zeroes the integral state |
| `LqrConfig::validate` / `LqrController::new` / `gains` | `native/core/src/adcs/control/lqr.rs:43` / `:108` / `:133` | Every design entry strictly positive finite; constructor solves the per-axis analytic CARE once; solved (kp, kd) diagonals exposed for tests/telemetry |
| `BdotConfig::validate` / `BdotController::new` | `native/core/src/adcs/control/bdot.rs:42` / `:94` | Gain and filter time constant strictly positive finite; constructor clears the filter state |
| `MomentumManagerConfig::validate` / `MomentumManager::new` | `native/core/src/adcs/control/momentum.rs:65` / `:143` | Trigger > 0, 0 ≤ target < trigger, `k_mtq_per_s` ≥ 0, RCS gain > 0 when present, at least one desat authority; the manager requires a non-empty wheel set |
| `ControllerConfig::validate` / `ControllerRegistry::build` | `native/core/src/adcs/control/registry.rs:34` / `:50` | Config validation; config → boxed controller (PD/PID/LQR/B-dot), NO wildcard arm |
| `WheelAllocatorConfig::validate` / `WheelPseudoinverseAllocator::new` | `native/core/src/adcs/allocation/mod.rs:53` / `:153` | `null_space_unload_per_s` finite non-negative; precompute pseudoinverse/projector (≥3 wheels, gramian determinant guard) |
| `TorqueAllocator::allocate` (wheel pseudoinverse impl) | `native/core/src/adcs/allocation/mod.rs:257` | `u = −A_pinv τ − k (I − P) h`, per-wheel symmetric clamp, achieved torque recomputed AFTER clamping; rejects `Dipole`/`Both` (they route through the composite, `:270`) |
| `CmgSteeringConfig::validate` / `CmgSteeringAllocator::new` / `allocate` | `native/core/src/adcs/allocation/cmg.rs:64` / `:94` / `:132` | λ0 ≥ 0 finite + scale > 0; at least 3 validated CMGs; one SR steering tick (measure, damping, adjugate solve, truth-runtime clamp/stops, achieved-after-clamp) |
| `MtqAllocator::new` / `allocate` | `native/core/src/adcs/allocation/mtq.rs:130` / `:240` | ≥3 magnetorquers with axes spanning three axes (unit-column gramian guard); trait entry accepts ONLY `Dipole` (mixed outputs route through the composite) |
| `RcsAllocatorConfig::validate` / `RcsAllocator::new` / `allocate` | `native/core/src/adcs/allocation/rcs.rs:45` / `:103` / `:246` | `min_duty` in [0, 1); ≥3 thrusters whose COM-referenced torque columns span three axes (NORMALIZED-column gramian guard, scale-safe); trait entry accepts ONLY `BodyTorque` |
| `CompositeAllocator::new` / `allocate` | `native/core/src/adcs/allocation/composite.rs:57` / `:91` | Primary + declared channel counts + optional MTQ/RCS stages; frozen dispatch/merge (see FROZEN conventions) |

### Internal API (crate-private)

| Item | Location | Description |
|------|----------|-------------|
| `AocsTelemetryRecorder` | `native/core/src/adcs/simulation/telemetry.rs:23` | Accumulates per-tick truth + FSW outputs into the frozen SoA contract; wheel channels sample-major flat; recorded wheel torque is the CLAMPED allocated command; M6: folds each tick's completed `desat_events` in tick order (`:107`) |
| `AocsTelemetryRecorder::record_tick` / `record_terminal` / `finish` | `native/core/src/adcs/simulation/telemetry.rs:71` / `:120` / `:197` | Per-tick record; authoritative terminal `Ceased` sample publishes zero command/achieved/wheel/optional-MTQ channels with fresh truth momenta and a re-evaluated reference; `finish` validates |
| `NavTelemetryRecorder` | `native/core/src/adcs/simulation/nav_telemetry.rs:142` | Per-tick navigation recorder (no terminal row); covariance-family channels are all-or-nothing; `finish` validates |
| `NavTelemetryRecorder::new` / `record_tick` / `record_events` / `finish` | `native/core/src/adcs/simulation/nav_telemetry.rs:156` / `:174` / `:217` / `:227` | Size for tick capacity; record one row; append chronological update/dropout records; produce the validated view |
| `NavCovarianceRow` | `native/core/src/adcs/simulation/nav_telemetry.rs:124` | One tick's covariance-family payload (bias estimate, covariance diagonal, true attitude error, NEES) |
| `SensorCadence` | `native/core/src/adcs/pipeline.rs:93` | Derived per-channel cadence: `EverySubSample` (gyro-style) or `EveryDTicks(d)`; due-ness is INDEX arithmetic |
| `classify_cadence` | `native/core/src/adcs/pipeline.rs:114` | Classify one channel's cadence from `sample_rate_hz * control_dt_s`; rejects non-integer ratios and out-of-range multiplicity/divisor |
| `MomentumStageOutput` | `native/core/src/adcs/control/momentum.rs:100` | One momentum-stage result: merged controller output, optional RCS torque request, completed desat events, window-open flag |
| `MomentumManager::stage` / `reset` | `native/core/src/adcs/control/momentum.rs:191` / `:162` | The FROZEN per-tick stage law (hysteresis + cross-product dipole + RCS request; `_dt_s` reserved for v2 pulse trains); reset clears an open window WITHOUT emitting an event (symmetrically, a window still open at run end emits none) |
| `merge_desat_dipole` | `native/core/src/adcs/control/momentum.rs:269` | Merge the staged dipole into the controller output (exhaustive match, no wildcard arm) |
| `MtqAllocation` / `MtqAllocator::allocate_dipole` / `device_count` | `native/core/src/adcs/allocation/mtq.rs:97` / `:176` / `:164` | Pkg-internal dipole-allocation seam the composite calls directly (clamped dipoles, field-aware achieved torque, saturation flag) |
| `RcsAllocation` / `RcsAllocator::allocate_torque` / `thruster_count` | `native/core/src/adcs/allocation/rcs.rs:60` / `:188` / `:176` | Pkg-internal torque-request seam the composite calls directly (duty factors, exact `min_duty` quantization, achieved torque from FINAL throttles) |
| `gramian_det_and_inverse` / `pinv_rows` | `native/core/src/adcs/allocation/mtq.rs:39` / `:80` | Shared 3xN gramian determinant + adjugate inverse and pseudoinverse rows (the wheel allocator's construction factored for MTQ/RCS reuse) |
| `EigenaxisSlew` | `native/core/src/adcs/guidance/slew.rs:57` | Planned eigenaxis slew: `plan` (`:92`, trapezoid/triangle closed forms), `end_time_s` (`:141`), `reference_at` (`:179`, `q_ri = q_from ⊗ exp(e, s)`, `omega = e·ṡ`, `alpha = e·s̈`; exact `q_to` with zero rates at/after end) |
| `decode_truth` | `native/core/src/adcs/simulation/service.rs:513` | Decode one `AttitudeTruth` from a flat rigid-body row (project-on-read quaternion, M6 gimbal block); r, v from the leading translational block (coupled) or the reference orbit at `t_s` (attitude-only); M9 raises it to `pub(crate)` for the RPO run loop |
| `build_segment_t_eval` | `native/core/src/adcs/simulation/service.rs:559` | Build a tick's truth-segment `t_eval` on the interior gyro sub-grid (FROZEN multiplicative formula; `m = 1` degenerates to the M4 two-point grid); M9 raises it to `pub(crate)` |
| `record_nav_tick` | `native/core/src/adcs/simulation/service.rs:588` | Record one navigation row: base channels for `PerfectNav`; covariance diagonal + bias + true attitude error + 6-dof NEES for estimators with a covariance; M9 raises it to `pub(crate)` |
| `SuiteShapedPrimary` | `native/core/src/adcs/simulation/service.rs:475` | M6 wrapper padding the primary's wheel/CMG command channels with zeros up to the layout counts (a CMG primary zero-fills an idle wheel channel and vice versa); a no-op resize for the M4/M5 wheel-only shape (bit-identical); M9 raises it to `pub(crate)` |
| `renormalize_quat_block` | `native/core/src/adcs/simulation/service.rs:660` | Segment-handoff quaternion renormalization (mirror of `renormalize_rigid_body_handoff` in `dynamics/propagation/service.rs`); M9 raises it to `pub(crate)`; consumed by the RPO terminal override. The sibling per-segment ZOH seam `HeldCommands` (and `step_event_free_segment`) ceased to exist at K4 — no FSW runtime integrates truth anymore; the lane holds commands via `PropagationHeldCommands` in `dynamics/propagation/service.rs` |
| `RigidBodyDynamics::set_command_source` | `native/core/src/dynamics/attitude/rigid_body.rs:301` | Closed-loop seam: swap the held command source BETWEEN segments; the exclusive `&mut self` borrow statically forbids a swap during an in-flight `propagate_segment`; consumed by the lane propagation runtime since K4 |
| `build_attitude_only_rigid_body` / `build_coupled_rigid_body` | `native/core/src/dynamics/attitude/composition.rs:208` / `:160` | Concrete-typed truth constructors — consumed by the lane dynamics build since K3/K4 (the FSW strategies construct no truth); the coupled twin is the M6 addition |

## Validation Rules

`AocsComponentRunRequest::validate`
(`native/core/src/adcs/simulation/request.rs:257`):

- `rigid_body.validate()` runs first (layout/suite wheel- and CMG-count
  agreement, coupled-xor-reference-orbit pairing — see
  [attitude.md](attitude.md))
- **K5**: the request is FSW-only — the M6 coupled-truth pairing rules
  (`coupled`/`mass0_kg`) are GONE with `CoupledTruthConfig`; truth initial
  state is validated where it lives, on `SpacecraftState` and the lane
  dynamics compile gates (`kernel/compile.rs`)
- an actuator suite is required; **primary-allocator rule**: a
  `cmg_allocator` config selects the CMG cluster as the PRIMARY torque
  actuator and requires at least 3 gimbal states (backed by a matching CMG
  suite; wheels become optional); otherwise the wheel pseudoinverse primary
  requires at least 3 reaction wheels
  (`native/core/src/adcs/simulation/request.rs:232`-`:263`)
- **M6 coupled RCS rule** (surfaced at the request boundary; the truth
  constructor enforces the same invariant): an RCS suite under coupled
  truth requires `has_mass == true`
  (`native/core/src/adcs/simulation/request.rs:267`-`:277`); the M4/M5
  no-MTQ/no-RCS suite gate is GONE — MTQ and RCS suites are now allowed
  under both truth modes
- `rigid_body.torques` must not contain the `Srp` variant (needs a resolved
  environment; that plumbing is deferred to a later environment-resolution
  milestone — M7 shipped without it)
  (`native/core/src/adcs/simulation/request.rs`)
- **K5**: the truth-seed rules (`q0_bi` unit norm, `omega0_b_rad_s`
  finite, `wheel_momenta0_nms` suite-shaped) are GONE with the deleted
  request fields — the initial rigid-body truth state is validated on
  `SpacecraftState` at lane construction (unit-norm quaternion, finite
  rates, wheel/gimbal `additional_state` length agreement).
  `SpacecraftState` has no actuator-suite knowledge, so the
  within-momentum-limits rule (an initial wheel momentum must not exceed
  that wheel's `max_momentum_nms`; the truth dynamics zeroes motor torque
  into a saturated wheel while telemetry records the commanded torque)
  RELOCATED to the spacecraft-derived compile gates where the initial
  state meets the actuator suite:
  `AdcsSpacecraftConfig::compile_request`
  (`native/core/src/simulation/adcs.rs`) and
  `RpoSpacecraftConfig::compile_chaser`
  (`native/core/src/simulation/rpo.rs`)
- `t_start_s` finite; `control_dt_s` positive finite;
  `tick_count` in `[1, MAX_ZOH_COMMAND_TICKS = 250_000]` (`:350`-`:362`);
  `control_dt_s` must stay above the f64 time-grid resolution across the
  whole run (4-ulp margin) (`:364`-`:393`)
- guidance timeline first start must be at or before `t_start_s` (`:395`)
- estimator, sensor-suite, and environment configs validate
  (`:405`-`:407`)
- **M5 sensor cadence** (FROZEN cadence model, mirrored by the FSW
  pipeline's `classify_cadence`): every gyro rate is an integer multiple
  `m` in `1..=100` of the control rate, and every non-gyro sensor rate
  divides the control rate with an integer divisor `d` in `1..=1_000_000`
  (`native/core/src/adcs/simulation/request.rs:409`-`:481`)
- **M5 sensor/environment pairing**: a magnetometer requires
  `environment.magnetic_field`; a sun sensor requires `environment.sun`
  (`native/core/src/adcs/simulation/request.rs:485`, `:493`)
- **M5 MEKF wiring**: `EstimatorConfig::Mekf` requires at least one gyro
  (`:502`); `InitialAttitude::Triad` requires same-tick vector sources at
  tick 0 — either a divisor-1 star tracker or BOTH a divisor-1 sun sensor
  and a divisor-1 magnetometer (with their environment references)
  (`native/core/src/adcs/simulation/request.rs:510`-`:547`)
- **M6 slew**: a present `SlewConfig` validates structurally (`:552`)
- **M6 momentum manager**: requires a non-empty wheel suite (momentum to
  manage) plus at least one desaturation AUTHORITY — the MTQ path
  (`k_mtq_per_s > 0` AND suite magnetorquers AND
  `environment.magnetic_field`) or the RCS path (an `rcs` stage config AND
  an RCS suite) (`native/core/src/adcs/simulation/request.rs:556`-`:583`)
- **M6 B-dot pairing**: `ControllerConfig::Bdot` requires
  `environment.magnetic_field` (the pipeline derives `b_field_b_t` from
  the AOCS environment) and at least one suite magnetorquer (the dipole
  must be realizable)
  (`native/core/src/adcs/simulation/request.rs:589`-`:604`)
- **M6 SunPointing pairing**: a `SunPointing` entry anywhere in the
  timeline requires `environment.sun`
  (`native/core/src/adcs/simulation/request.rs:608`-`:620`)
- controller/allocator configs validate; the null-space unload gain must
  satisfy `k · control_dt_s < 2` (discrete stability of the per-tick
  `(1 − k·dt) h` update); the K5-deleted truth-segment integrator took its
  tolerance/step checks with it — integrator validation happens where the
  integrator now lives (simulation `PropagationOptions` /
  `/spec/simulate/integrator`)

Component-level rules:

- `MekfConfig::validate`: σ_v/σ_u finite non-negative, σ_att0 finite
  positive, σ_bias0 finite non-negative, `gate_chi2` finite positive when
  set, unit initial quaternion within `1e-9`
  (`native/core/src/adcs/estimation/mekf.rs:95`)
- `triad_attitude` rejects observation norms below `1e-12`, near-parallel
  pairs (cross norm below `1e-9`), and non-finite inputs
  (`native/core/src/adcs/estimation/triad.rs:35`)
- `SensorSuiteSpec::validate`: every spec validates; all gyros share ONE
  bitwise-identical sample rate; sensor names are unique across all
  categories (`native/core/src/adcs/sensors/suite.rs:67`, `:88`, `:126`)
- `AocsEnvironmentSpec::validate`: each configured part validates and an
  eclipse model requires a sun model
  (`native/core/src/adcs/sensors/environment.rs:155`, `:164`)
- `FswPipeline::new`: sensor names must be unique; rate ratios must be
  integer multiplicities/divisors; at most ONE distinct interior
  multiplicity (`native/core/src/adcs/pipeline.rs:233`); `tick` rejects an
  empty or non-strictly-increasing truth sub-sample list
  (`native/core/src/adcs/pipeline.rs:354`)
- `NavTelemetry::validate`: full channels match `times_s`; covariance-family
  channels ALL empty or ALL times-length; chronological records
  (`native/core/src/adcs/simulation/nav_telemetry.rs:56`)
- `ModeTimeline::new`: non-empty; finite, strictly increasing start times;
  every mode config validates
  (`native/core/src/adcs/guidance/timeline.rs:40`)
- `InertialHold` / `GuidanceModeConfig::InertialHold`: finite unit
  quaternion within `1e-9` (`native/core/src/adcs/guidance/modes.rs:85`)
- LVLH guidance rejects degenerate geometry BEFORE evaluating the basis
  (non-finite r/v, `|r| <= 1e-6 km`, `|r × v| <= 1e-12 km²/s`) — guidance
  never silently holds identity attitude
  (`native/core/src/adcs/guidance/modes.rs:136`-`:155`)
- `AntennaAlign` / `GuidanceModeConfig::AntennaAlign` (C9):
  `boresight_b` and `target_dir_i` each finite, non-zero, unit within
  `1e-9` (`UNIT_VEC_TOL`), normalized on construction; the config arm
  validates by construct-and-discard through `AntennaAlign::new`
  (single validation source, mirroring the registry arm)
- M6 pointing modes: boresight/secondary axes finite, unit within `1e-9`,
  mutually orthogonal within `1e-9` (`AXIS_TOL`,
  `native/core/src/adcs/guidance/pointing.rs:32`, `:40`); `SunPointing`
  self-guards on a missing sun direction (never silently holds identity,
  `:123`); orbit-normal/velocity/range degeneracy guards mirror LVLH
  (`:68`-`:82`, `:189`-`:195`, `:313`-`:342`)
- `QuaternionProfile::new`: equal track lengths, ≥2 knots, finite strictly
  increasing times, unit knots within `1e-9`; `Detumble` rejects a
  degenerate navigation quaternion
  (`native/core/src/adcs/guidance/profile.rs:58`, `:200`)
- `EigenaxisSlew::plan` rejects non-finite angles and rotations at or below
  `SLEW_SKIP_ANGLE_RAD = 1e-9` (the manager SKIPS the slew for those
  instead) (`native/core/src/adcs/guidance/slew.rs:92`,
  `native/core/src/adcs/guidance/timeline.rs:191`-`:198`)
- `ModeManager::resolve` errors when the tick time precedes the first
  timeline start (`native/core/src/adcs/guidance/timeline.rs:118`)
- `PdGains` / `PidGains` / `LqrConfig` / `BdotConfig`: see the Public API
  rows above; every controller rejects non-finite nav/reference (and for
  PID/B-dot, `dt_s`; for B-dot, field) inputs BEFORE computing — a NaN
  command never reaches the ZOH actuator seam
  (`native/core/src/adcs/control/pd.rs:112`,
  `native/core/src/adcs/control/pid.rs:130`,
  `native/core/src/adcs/control/lqr.rs:147`,
  `native/core/src/adcs/control/bdot.rs:113`-`:145`)
- `MomentumManagerConfig::validate`: trigger strictly positive finite;
  `0 <= target < trigger`; `k_mtq_per_s >= 0` finite (0 disables the MTQ
  stage); RCS gain strictly positive finite when present; at least one
  desat authority (`native/core/src/adcs/control/momentum.rs:65`); the
  manager requires a non-empty wheel set (`:143`); a degenerate field
  sample (`|B| <= 1e-9 T`) skips the dipole for that tick but keeps the
  window open (`:34`, `:242`-`:251`)
- `WheelAllocatorConfig`: `null_space_unload_per_s` finite, `>= 0`
  (`native/core/src/adcs/allocation/mod.rs:53`)
- `WheelPseudoinverseAllocator::new`: at least 3 wheels; spin axes must span
  three axes (`det(A Aᵀ) > MIN_WHEEL_GRAMIAN_DET = 1e-10`, NaN-checked;
  `native/core/src/adcs/allocation/mod.rs:40`, `:153`)
- `CmgSteeringAllocator`: at least 3 CMGs; regularized-gramian determinant
  guard (`CMG_GRAMIAN_MIN_ABS_DET = 1e-30`, defensive with an explicit NaN
  arm — SPD whenever `λ > 0`); rejects `Dipole`/`Both` outputs and
  gimbal-angle length mismatches
  (`native/core/src/adcs/allocation/cmg.rs:47`, `:94`, `:139`-`:163`)
- `MtqAllocator::new`: at least 3 magnetorquers; unit axes spanning three
  axes (`MIN_UNIT_GRAMIAN_DET = 1e-10`); trait `allocate` rejects
  `BodyTorque`/`Both` (`native/core/src/adcs/allocation/mtq.rs:29`, `:130`,
  `:240`)
- `RcsAllocator::new`: validated propulsion system + finite COM offset; at
  least 3 thrusters; NORMALIZED torque columns spanning three axes (weak
  but well-distributed sets are not scale-rejected; zero columns — a
  thruster line through the COM — contribute no span); `min_duty` in
  [0, 1); trait `allocate` rejects `Dipole`/`Both`
  (`native/core/src/adcs/allocation/rcs.rs:45`, `:103`, `:246`)
- `CompositeAllocator::allocate`: a `Dipole`/`Both` output without an MTQ
  stage and an RCS torque request without an RCS stage are validation
  errors naming the missing allocator
  (`native/core/src/adcs/allocation/composite.rs:92`, `:111`, `:126`)
- `PerfectNav::navigation_state` errors before any truth is ingested and on
  a degenerate truth quaternion
  (`native/core/src/adcs/estimation/mod.rs:196`)
- `AocsTelemetryRecorder`: per-wheel channel lengths must match the wheel
  count; terminal recording requires at least one tick; the finished view
  must validate (incl. chronological desat events)
  (`native/core/src/adcs/simulation/telemetry.rs:58`, `:130`, `:159`)

## M7 — ADCS User Surface

> **Historical note (unified-simulation cutover + K3–K5 kernel
> unification).** Much of the M7 direct-run surface described in this
> section was deleted: the `AdcsSimulation` Python builder, the
> `simulate-adcs` operation/CLI subcommand, and the `simulate_adcs` /
> `simulate_adcs_batch` bindings are GONE — ADCS execution is embedded in
> the unified `simulate` operation as an FSW-only component
> (`{environment, fsw, run}`), truth (initial state, torques, truth
> magnetic field) travels on the parent spacecraft's lane `dynamics`
> block, and K5 removed the last truth remnants from the FSW surface
> (request truth seeds and the truth-segment integrator — see the K5
> notes below). The "retire standalone simulation kernels" cutover also
> deleted the whole batch sweep tier (`BatchAocsSimulationService`,
> `BatchAocsSimulationResponse`, `AdcsBatchItemResult`,
> `MAX_ADCS_BATCH_SIZE`, `adcs/simulation/batch.rs`, the
> `adcs_batch_m7.rs` key test) and the controller-override seam
> (`PreparedAocsSimulation::with_controller_override`,
> `FswPipeline::replace_controller`, the `PyControlInputs` /
> `PyAttitudeControllerAdapter` Python-callback tier — the bindings
> register test now pins their ABSENCE). The scripted controller and the
> DTO building blocks survive as documented; treat every
> operation/binding/facade/batch/override entry point in this section as
> milestone history.

### Overview

M7 opens the M4–M6 closed loop to users across every layer of the stack
without changing the loop itself: the expression-scripted controller tier
and the batch sweep runner in `native-core`, the controller-override seam
for injected (e.g. Python-callback) control laws, the single frozen
`simulate-adcs` JSON transport schema in `leibniz-config` plus the
`leibniz adcs` CLI subcommand, the `simulate_adcs` / `simulate_adcs_batch`
PyO3 bindings with the Python-callback controller adapter, and the
`leibniz.api.adcs` Python facade with the paired `11_adcs_pointing`
examples. Layer map:

- `native/core/src/adcs/control/scripted.rs` — `ScriptedController`
  (controller tier 1): three jit-VM expressions over a FROZEN 22-slot
  input vector, registered as `ControllerConfig::Scripted`
- HISTORY — the standalone ADCS batch module was deleted with the
  unified-simulation cutover; it formerly housed `BatchAocsSimulationService`, the rayon
  sweep runner mirroring the `BatchPropagationService` /
  `CoverageBatchService` precedents
- `PreparedAocsSimulation::with_controller_override` (DELETED with the
  standalone runner) — the post-`prepare` controller-injection seam
  (controller tier 2, consumed by `native-python`)
- `native/config/src/dto/adcs.rs` — the single FROZEN `simulate-adcs`
  transport schema (CLI, Python bindings, and golden tests all lower
  through it); `native/config/src/output/adcs.rs` — response DTO + ndjson
  rows; `native/config/src/operations/adcs.rs` + the
  `registry.rs` catalog entry
- `native/bindings/src/modules/adcs/` + `native/bindings/src/types/adcs/`
  — pyfunctions, `PyAdcsResult`, `PyControlInputs`, the Python-callback
  controller adapter
- `python/src/leibniz/api/adcs/` — user facade emitting exactly the frozen
  JSON schema; `examples/python/11_adcs_pointing.py` and
  `examples/rust/examples/11_adcs_pointing.rs`

### FROZEN Conventions added by M7

- **Scripted-controller input vector** (the user-facing expression
  contract; `SCRIPTED_INPUT_DIM = 22`,
  `native/core/src/adcs/control/scripted.rs:48`; table reproduced verbatim
  from the module doc, `scripted.rs:16`-`:26`). In every expression `t` is
  the absolute tick time `inputs.t_s` in seconds, and `y` has
  `SCRIPTED_INPUT_DIM` = 22 slots:

  | slot         | value                                                      | units   |
  |--------------|------------------------------------------------------------|---------|
  | `y[0]..y[3]` | `dq = quat_error(reference.q_ri, nav.q_bi)` — canonicalized scalar-first Hamilton error quaternion `(qw, qx, qy, qz)`, computed exactly as the native PD (`pd.rs` frozen law steps 1-3) | —       |
  | `y[4]..y[6]` | `e = quat_rotation_vector(dq)` — eigenaxis attitude-error rotation vector | rad     |
  | `y[7]..y[9]` | `omega_err = nav.omega_b_rad_s - reference.omega_ref_b_rad_s` (componentwise) | rad/s   |
  | `y[10]..y[12]` | `omega_est = nav.omega_b_rad_s`                          | rad/s   |
  | `y[13]..y[15]` | harness-owned leaky integral slots, updated BEFORE evaluation each tick (the current tick's error is included): per axis `k`, `i_new = (1 - integral_leak_per_s * dt) * i_old + e_k * dt`, clamped to `±integral_limit_rad_s` | rad*s   |
  | `y[16]..y[18]` | FSW body-frame magnetic field `inputs.b_field_b_t`, or zeros when `None` | tesla   |
  | `y[19]`      | wheel momentum RSS `sqrt(sum h_i^2)` over `inputs.wheel_momenta_nms` (axis-agnostic, mirroring `analysis/adcs` budgets) | N*m*s   |
  | `y[20]`      | `t_in_mode_s` — seconds since the last `reset()` (the `FswPipeline` resets on every guidance mode transition); `0.0` on the first control call after construction or reset | s       |
  | `y[21]`      | `dt_s = inputs.dt_s` — control tick length                 | s       |

- **Scripted `control()` order (FROZEN)**
  (`native/core/src/adcs/control/scripted.rs:287`): (1) reject non-finite
  nav/reference BEFORE computing (the PD idiom — never NaN into the ZOH
  seam); (2) `dq`/`e`/`omega_err` exactly as the PD frozen law steps 1–3;
  (3) **update-then-evaluate integral law** — the integral slots advance
  FIRST so the current tick's error is included in the value the
  expressions read this tick:
  `i_new = (1 − integral_leak_per_s·dt)·i_old + e_k·dt`, then clamp to
  `±integral_limit_rad_s` (`:315`-`:318`); (4) assemble `y` and evaluate
  the three compiled programs at `t = inputs.t_s`; (5) fail FAST on any
  non-finite axis output (division by zero producing inf lands here — a
  validation error naming the axis, `:358`); (6) clamp each axis to
  `±output_limit[axis]` (`:367`); (7) emit `BodyTorque` or `Dipole` per
  the configured `ScriptedOutputKind`; (8) accumulate `t_in_mode` at the
  END of the call, so the first call in a mode sees `y[20] = 0` (`:372`).
  The controller is fully deterministic: no RNG, the only state is the
  integral slots and the `t_in_mode` clock, both zeroed by `reset()`
  (`:387`).
- **Batch determinism contract (HISTORY — retired)** (test invariant, tolerance 0):
  `AocsSimulationService::simulate` takes no `Context` and shares no
  mutable state between items; each request carries its own master `seed`
  and every RNG substream derives from it via `math/rng.rs`. Batch results
  are therefore bit-identical regardless of thread count, thread
  scheduling, or batch composition — a sweep item is bit-identical to the
  same request run alone. Per-item results preserve input order; per-item
  failures are captured in `AdcsBatchItemResult::Err`, never propagated
  across items. There is deliberately NO scenario grouping (the
  propagation batch groups to share a resolved SPICE environment; AOCS
  requests are fully self-contained, `batch.rs:21`-`:28`).
- **Controller-override seam**: the declared `ControllerConfig` in the
  request still governs ALL request-pairing validation
  (output-kind/actuator compatibility etc.) even when
  `with_controller_override` swaps the built law afterwards, and the
  pipeline still calls `reset()` on the replacement at every guidance mode
  transition (`native/core/src/adcs/simulation/service.rs:164`-`:171`,
  `native/core/src/adcs/pipeline.rs:330`-`:336`).
- **One transport schema**: every JSON ADCS spec — CLI, Python
  bindings, and golden tests alike — lowers through
  `native/config/src/dto/adcs.rs` and nowhere else (module doc, `:1`-`:8`;
  since the unified-simulation cutover the spec is the embedded component
  block, lowered by `adcs_component_config_from_json` instead of the
  deleted `adcs_request_from_json`); `native-python` depends on
  `leibniz-config` and never builds a parallel typed-wrapper tree
  (`native/bindings/src/modules/adcs/mod.rs:1`-`:4`). The Python facade
  emits exactly this schema
  (`python/src/leibniz/api/adcs/__init__.py:1`-`:10`).
- **Bindings GIL invariant (HISTORY — retired)** (formerly enforced by a
  source-scan test): the
  controller-free `simulate_adcs` path and the batch path are pure Rust
  and MUST run inside `py.detach` (GIL released); the Python-controller
  path MUST NOT detach — the callback re-enters Python every control tick
  and needs the GIL held. Python-callback controllers are BANNED in rayon
  sweeps (`simulate_adcs_batch` has no `controller` parameter; a Python
  law would serialize the sweep on the GIL, `simulate.rs:96`-`:99`).
- **v1 deferrals (HISTORY — retired direct binding)**: the transport exposed only the
  `gravity_gradient` and `magnetic` torque configs — the core `Aero` and
  `Srp` variants are deferred (SRP torque needs a resolved environment;
  aero needs the atmosphere-provider plumbing;
  `native/config/src/dto/adcs.rs:12`-`:17`). Python control laws return
  body torque ONLY — there is deliberately no way to return
  `Dipole`/`Both` from Python yet
  (the callback-controller binding type was deleted with the direct runner).

### Native Core

#### Source Files

- `native/core/src/adcs/control/scripted.rs` — `ScriptedController` +
  `ScriptedControllerConfig` + `ScriptedOutputKind` + `SCRIPTED_INPUT_DIM`
  (jit-VM expression controller; frozen input-vector table in the module
  doc)
- `native/core/src/adcs/control/registry.rs` — `ControllerConfig::Scripted`
  variant (`:28`), validate arm (`:34`), build arm (`:55`; the
  compile-checked match keeps NO wildcard arm)
- HISTORY — deleted standalone ADCS batch module (batch tier:
  `BatchAocsSimulationService` + `BatchAocsSimulationResponse` +
  `AdcsBatchItemResult` + `MAX_ADCS_BATCH_SIZE`)
- `PreparedAocsSimulation` + `with_controller_override` and
  `FswPipeline::replace_controller` — DELETED (the override seam and its
  crate-private half)
- `native/core/tests/adcs_scripted_controller_m7.rs`,
  the retired `adcs_batch_m7` public-API integration tests
  (milestone key tests)

#### Public Types

| Type | Location | Description |
|------|----------|-------------|
| `SCRIPTED_INPUT_DIM` | `native/core/src/adcs/control/scripted.rs:53` | `pub const usize = 22` — dimension of the frozen scripted input vector |
| `ScriptedOutputKind` | `native/core/src/adcs/control/scripted.rs:61` | Output interpretation: `BodyTorque` (N·m) or `Dipole` (A·m²) |
| `ScriptedControllerConfig` | `native/core/src/adcs/control/scripted.rs:72` | Declarative config (frozen inter-package contract, lowered from JSON by `leibniz-config`): `tau_x`/`tau_y`/`tau_z` expression sources, `params` (ordered name/value pairs resolved at compile time), `output`, `integral_leak_per_s` (1/s), `integral_limit_rad_s` (rad·s), per-axis `output_limit` |
| `ScriptedController` | `native/core/src/adcs/control/scripted.rs:266` | Compiled controller (frozen id `scripted`): one jit-VM bytecode program per axis over the frozen 22-slot input vector; state = integral slots + `t_in_mode` clock |
| `ControllerConfig::Scripted` | `native/core/src/adcs/control/registry.rs:28` | Registry variant `Scripted { config: ScriptedControllerConfig }` — the closed-set match gains a fifth compiled arm (still NO wildcard) |
| `MAX_ADCS_BATCH_SIZE` | HISTORY — `adcs/simulation/batch.rs` deleted | Was `pub const usize = 10_000`; deleted with the batch tier by the "retire standalone simulation kernels" cutover |
| `AdcsBatchItemResult` | HISTORY — `adcs/simulation/batch.rs` deleted | Was the per-item `Ok`/`Err` enum of the deleted batch tier |
| `BatchAocsSimulationResponse` | HISTORY — `adcs/simulation/batch.rs` deleted | Was `results` in input order + `wall_time_ms`; deleted with the batch tier |
| `BatchAocsSimulationService` | HISTORY — `adcs/simulation/batch.rs` deleted | Was the rayon sweep service (`run_observed("adcs.batch", ...)`); sweeps now run as ordinary unified-simulation runs driven from Python/Rust callers |

The scripted-controller types are re-exported from
`native/core/src/adcs/mod.rs` (control re-export list) and consumed via
`ControllerConfig::Scripted`; the batch re-exports vanished with
`adcs/simulation/batch.rs`.

#### Public API

| Function / Method | Location | Description |
|--------------------|----------|-------------|
| `ScriptedControllerConfig::validate` | `native/core/src/adcs/control/scripted.rs:201` | Params unique after trim + finite; each axis expression parses, references only `y[0]..y[21]` (an out-of-range `y[index]` is rejected naming the axis, the index, and the 22-slot limit), and compiles against the params map (unknown identifiers surface as compile errors naming the axis); `integral_leak_per_s` finite ≥ 0; `integral_limit_rad_s` strictly positive finite; every `output_limit` component strictly positive finite |
| `ScriptedController::new` | `native/core/src/adcs/control/scripted.rs:285` | Re-runs `validate`, compiles the three axis programs once; integral slots and `t_in_mode` start at zero |
| `ScriptedController::control` / `reset` | `native/core/src/adcs/control/scripted.rs:310` / `:410` | The FROZEN 8-step control law (see FROZEN conventions); `reset` zeroes the integral slots and the `t_in_mode` clock (pipeline calls it on every mode transition) |
| `ControllerConfig::validate` / `ControllerRegistry::build` (Scripted arms) | `native/core/src/adcs/control/registry.rs:40` / `:55` | Delegate to `ScriptedControllerConfig::validate` / `ScriptedController::new` |
| `BatchAocsSimulationService::run` / `run_with_parallelism` | HISTORY — `adcs/simulation/batch.rs` deleted | The rayon sweep entry points (thread-cap semantics, per-item failure isolation) went with the batch tier; the unified `SimulationKernel::run` `parallelism` argument carries the same `Some(0)`-rejected / `Some(1)`-sequential / `None`-global-pool contract |
| `PreparedAocsSimulation::with_controller_override` | HISTORY — deleted | The post-`prepare` controller-injection seam (Python-callback controllers) was deleted with the standalone runner; `PreparedAocsComponentRun` has no override seam |
| `FswPipeline::replace_controller` | HISTORY — deleted | Crate-private half of the deleted override seam; `native/core/src/adcs/pipeline.rs` keeps only the M9 RPO seams (`set_guidance_target`, `replace_mode_manager`, `reset_controller`) |

### Transport (`leibniz-config` + CLI)

- **Catalog entry (HISTORY)**: the standalone `simulate-adcs` operation,
  its `OperationInfo` catalog row, schema registration, and the `leibniz
  adcs` CLI subcommand were deleted with the unified-simulation cutover.
  ADCS transport survives as an EMBEDDED component block under the
  unified `simulate` operation (`native/config/src/registry.rs:139`) and
  inside `assess-payload` (`registry.rs:152`);
  `native/config/src/operations/adcs.rs` is now a crate-internal fixture
  module carrying only the canonical embedded component spec (`example`,
  `:18`) and hardware block (`example_spacecraft`, `:47`) used by DTO and
  unified-simulation tests.
- **Frozen JSON spec** (`EmbeddedAdcsComponentDto`,
  `native/config/src/dto/adcs.rs:56`; every DTO derives `Deserialize` with
  `deny_unknown_fields` and delegates structural validation to core
  constructors; lowering failures carry JSON-pointer paths via
  `CliError::at`). The component block is FSW-ONLY with exactly three
  top-level fields: `environment` (optional `sun` / `magnetic_field` /
  `eclipse`, `EnvironmentDto` `:187`), `fsw` (`FswConfigDto` `:230` —
  `control_dt_s`, `estimator`, `guidance`, `controller`, optional `slew`
  / `allocator` / `cmg_steering` / `momentum_manager`), and `run`
  (`ComponentRunDto` `:71` — `tick_count` + `seed` ONLY; the parent
  simulation clock owns the start time, and K5's `deny_unknown_fields`
  contract rejects a stale `run.integrator` key loudly — the truth
  integrator lives at `/spec/simulate/integrator` on the assess operation
  or on the simulation-level propagation options). The pre-K3 top-level
  `spacecraft`, `initial_state`, `truth`, `torques`, and
  `truth_magnetic_field` keys are likewise rejected loudly (module doc
  `:47`-`:52`; the guard test pins them at `:1472`-`:1479`): hardware
  comes from the parent object, and truth is a LANE property on the
  parent's `dynamics` block (`native/config/src/dto/lane_dynamics.rs`,
  whose `truth_magnetic_field` field is at `:71`). K3/K5 HISTORY: the
  `TruthDto` tagged enum (`attitude_only` / `coupled`, whose `coupled`
  mass-carry flag set the layout's mass state) was deleted with the
  standalone spec — a coupled-vs-attitude-only layout is now selected by
  the presence of the optional translational block on the assess
  operation's `InitialStateDto` (`:89`: `q0_bi`, `omega0_b_rad_s`,
  optional `wheel_momenta0_nms`, optional both-or-neither `position_km` /
  `velocity_km_s`, optional `mass_kg` seeding a live mass state). The
  tagged enums that EXIST in this module (all `tag = "type"`,
  `snake_case`):
  - `ReferenceOrbitDto` (`:116`): `kepler`
  - `TorqueConfigDto` (`:133`): `gravity_gradient`, `magnetic`
  - `MagneticFieldDto` (`:153`): `dipole`, `igrf` (M12; `n_max` defaults
    to the full degree 13 via `default_igrf_n_max`, `:179`)
  - `EstimatorDto` (`:259`): `perfect_nav`, `mekf`
  - `InitialAttitudeDto` (`:284`): `quaternion`, `triad`
  - `GuidanceModeDto` (`:309`): `inertial_hold`, `lvlh_hold`,
    `sun_pointing`, `ground_target_track`, `velocity_aligned`,
    `quaternion_profile`, `detumble`, plus the M9 RPO variants
    `target_pointing` (`:360`) and `port_alignment` (`:370`) — the ONE
    guidance DTO is shared by the embedded ADCS and RPO component blocks,
    but the RPO variants are meaningful only under an RPO component: an
    ADCS component configuring one deserializes and validates
    structurally, then fails at guidance resolve because the target slot
    is never populated there (see the M9 — RPO Seams section)
  - `ControllerDto` (`:393`): `pd`, `pid`, `lqr`, `bdot`, `scripted`
    (scripted `output` is the string `"body_torque"` or `"dipole"`;
    `params` is a `BTreeMap` so the lowering to the core's ordered pair
    list is deterministic, `:442`; defaults `integral_limit_rad_s = 1.0`,
    `output_limit = [1e3; 3]`)
  - `OrbitKnowledgeDto` (`:696`): `truth`, `gps_noise`
- **`SpacecraftDto.attitude`**: the shared spacecraft DTO carries an
  OPTIONAL `attitude: Option<AttitudeSubsystemDto>` field
  (`native/config/src/dto/spacecraft.rs:28`) — additive, so
  attitude-free specs are untouched; `AttitudeSubsystemDto`
  (`native/config/src/dto/adcs.rs:520`) mirrors
  `mission/attitude.rs::AttitudeSubsystem` (mass properties + wheel / CMG
  / MTQ / gyro / star-tracker / magnetometer / sun-sensor / orbit-knowledge
  / RCS specs) and lowers through `attitude_subsystem_into_core` (`:932`).
  A lane carrying an ADCS component REQUIRES the block (enforced by the
  spacecraft-derived compile gates in `native/core/src/simulation/adcs.rs`).
- **Lowering entry points** (FROZEN signatures — `native-python` compiles
  against them): `adcs_spacecraft_config_from_dto`
  (`native/config/src/dto/adcs.rs:1382`), `adcs_component_config_from_dto`
  (`:1415`), `adcs_component_config_from_value` (`:1425`),
  `adcs_component_config_from_json` (`:1433`). The K3-deleted
  `adcs_request_from_dto` / `adcs_request_from_value` /
  `adcs_request_from_json` family lowered the whole standalone spec.
- **Response shaping** (`build_adcs_output`,
  `native/config/src/output/adcs.rs:118`, consumed by the unified
  per-component output shaping in `native/config/src/output/mod.rs:345`):
  the JSON body (`AdcsResponseDto`, `:88`) carries `ok`, `operation`,
  `seed`, `t_final_s`, `final_attitude_flat` (K6: the attitude-only
  `[q(4), omega(3), h_wheels(N), delta_gimbals(M)]` terminal block — the
  former `final_state_flat` full-truth key is deleted), `tick_count`, the
  full telemetry SoA (now including `mtq_dipole_cmd_b_a_m2`, the commanded
  total body dipole in A*m^2, empty = no magnetorquers), `mode_transitions`,
  `desat_events`, `nav`, and `sensors` — the raw per-sensor measurement
  telemetry (`SensorDto`, one entry per configured sensor: `id`, `kind`
  in `gyro`/`star_tracker`/`magnetometer`/`sun_sensor`/`orbit`, `times_s`
  on the sensor's DUE control ticks, per-row `valid` where false = the due
  sample dropped out and the measurement row repeats the last valid value,
  plus exactly one kind-specific measurement family: gyro
  `omega_meas_b_rad_s` rad/s, star tracker `q_meas_bi` scalar-first
  Hamilton, magnetometer `b_meas_b_t` tesla, sun sensor `sun_meas_b` unit
  body direction, orbit `r_meas_i_km`/`v_meas_i_km_s` km, km/s; `sensors`
  lives in the JSON body ONLY, since sensor rows sit on per-sensor due-tick
  grids, not the telemetry sample grid). The ndjson rows carry one
  object per telemetry sample: `i`, `t`, `q_true`, `omega_true`, `q_ref`
  ALWAYS, plus `omega_ref` / `torque_cmd` / `torque_achieved` /
  `mtq_dipole_cmd` / `wheel_momentum` / `wheel_torque` ONLY when the
  channel is present — the
  frozen empty-equals-absent convention crosses the transport intact (an
  empty channel serializes as an empty array in the JSON body and is
  OMITTED from the rows). Per-wheel row values slice `wheel_count` entries
  from the sample-major flat channels. The JSON keys (body, telemetry,
  sensors block, and rows) are PINNED in `output/adcs.rs` `#[cfg(test)]` —
  additive fields update those pins deliberately. RPO MIRROR: the RPO
  component exports the chaser's raw sensor telemetry through this same
  machinery end to end — `RpoComponentRunResponse.sensors` records at the
  same `SensorTelemetryRecorder` seam, `output/rpo.rs` serializes through
  the SHARED `SensorDto` (`pub(super)`), and `PyRpoResult.sensors` reuses
  the shared `sensor_channels_to_pylist` builder
  (`native/bindings/src/types/adcs/result.rs`) — see [rpo.md](rpo.md).
- **CLI (HISTORY)**: the dedicated `leibniz adcs` subcommand went with
  the `simulate-adcs` operation; ADCS runs flow through `leibniz run`
  with a unified `simulate` spec whose spacecraft carries an embedded
  ADCS component.

### Bindings (`native-python`)

- `native-python` depends on `leibniz-config` and marshals ADCS payloads
  as JSON through the single frozen transport schema
  (`leibniz_config::dto::adcs`) — never a parallel typed-wrapper tree;
  unified simulation owns ADCS execution
  (`native/bindings/src/modules/adcs/mod.rs:1`-`:4`).
- **Deleted binding tier (HISTORY, unified-simulation cutover)**: the
  `simulate_adcs(spec_json, controller=None)` and
  `simulate_adcs_batch(specs_json, max_threads=None)` pyfunctions, the
  `PyAdcsBatchItem` DTO, and the whole Python-callback controller tier
  (`PyAttitudeControllerAdapter`, `PyControlInputs`, the GIL
  attach/detach split, the sweep callback ban) are GONE. The module
  register test now pins their ABSENCE
  (`native/bindings/src/modules/adcs/mod.rs:53`-`:65`: `simulate_adcs`,
  `simulate_adcs_batch`, and `PyControlInputs` "must stay retired").
  ADCS execution flows through the unified `run_simulation`
  (`native/bindings/src/modules/simulation.rs`).
- Current exports (`EXPECTED_EXPORTS`,
  `native/bindings/src/modules/adcs/mod.rs:21`): exactly
  `assess_payload` (the M11 payload-assessment pyfunction,
  `native/bindings/src/modules/adcs/assess.rs:90`) and `PyAdcsResult`.
- `PyAdcsResult` (`native/bindings/src/types/adcs/result.rs:85`): NumPy
  getters `times_s`, `q_true`, `q_ref`, `omega_true`, `omega_ref`,
  `torque_cmd`, `torque_achieved`, `mtq_dipole_cmd` (`n x 3` A*m^2,
  `None` when no magnetorquers), `wheel_momentum`, `wheel_torque`,
  `wheel_count`, `sensors` (dict-list: raw per-sensor measurement
  telemetry — `id`, `kind`, `times_s`, `valid`, kind-specific measurement
  arrays; empty list = no sensors), `final_state` (K6: attitude-only —
  `[q(4), omega(3), h_wheels(N), delta_gimbals(M)]` from
  `final_attitude_flat`; the translational r/v prefix is deleted, read
  positions from the run's `object_state_samples` trace), `t_final_s`,
  `seed`, `nav_times_s`,
  `q_est`, `omega_est`, `bias_est`, `cov_diag`, `attitude_err`, `nees`,
  plus dict-list getters `mode_transitions`, `desat_events`, `dropouts`.
  Optional channels follow empty-equals-absent: an empty underlying `Vec`
  surfaces as Python `None`, never a zero-length array; per-wheel
  channels reshape the sample-major flat vectors into
  `n x wheel_count` matrices.
- Module registration (`native/bindings/src/modules/adcs/mod.rs:14`)
  adds exactly `assess_payload` and `PyAdcsResult` (guarded by the
  `EXPECTED_EXPORTS` test plus the retired-surface absence pins).

### Python Facade and Examples

- `python/src/leibniz/api/adcs/` (re-exported from `leibniz.api`,
  `python/src/leibniz/api/__init__.py:1`): the facade emits EXACTLY the
  frozen JSON schema owned by `native/config/src/dto/adcs.rs` and wraps
  the `simulate_adcs` / `simulate_adcs_batch` bindings.
  - `hardware.py` — spec dataclasses mirroring the attitude-subsystem DTO:
    `MassProperties` (`:35`), `ReactionWheel` (`:51`), `Cmg` (`:76`),
    `Magnetorquer` (`:110`), `Gyro` (`:129`), `StarTracker` (`:159`),
    `Magnetometer` (`:193`), `SunSensor` (`:220`), `OrbitKnowledge`
    (`:245`), `FuelTank` (`:274`), `RcsThruster` (`:287`), `Rcs` (`:312`),
    `AttitudeSubsystem` (`:331`)
  - `fsw.py` — guidance modes (`InertialHold` `:22` … `Detumble` `:124`,
    `TimelineEntry` `:132`), `Slew` (`:145`), controllers (`Pd` `:164`,
    `Pid` `:181`, `Lqr` `:204`, `Bdot` `:227`, `Scripted` `:244`),
    estimators (`PerfectNav` `:317`, `Mekf` `:325`), `Allocator` (`:365`),
    `CmgSteering` (`:376`), `MomentumManager` (`:393`)
  - `simulation.py` — the `AdcsComponentSpec` builder (K3 replaced the
    deleted `AdcsSimulation` builder and its truth/hardware setters
    `spacecraft`, `initial_state`, `truth_attitude_only`, the coupled
    truth kwarg, `torques`, `truth_magnetic_field` — absence pinned by
    `python/tests/api/test_adcs.py`): FSW-only setters `environment`,
    `fsw`, `run_options(tick_count, seed, t_start_s)` plus the assemblers
    `to_spec_dict()` / `to_component_spec_dict()`. K5: `run_options` and
    the assemblers no longer accept an `integrator` kwarg (a `TypeError`,
    test-pinned) and the emitted `run` block carries exactly
    `t_start_s`/`tick_count`/`seed` (`tick_count`/`seed` in the embedded
    component form) — truth integration is a lane property, configured on
    the simulation-level propagation options (or
    `/spec/simulate/integrator` for the assess payload). Direct `run` /
    `run_sweep` entry points are GONE; execution flows through
    `Simulation.add_spacecraft(..., components=[...], dynamics=...)` and
    `Simulation.run()`
  - `results.py` — `AdcsResult` (`:15`) wrapping `PyAdcsResult` (including
    the `mtq_dipole_cmd` optional channel and the `sensors` dict-list of
    raw per-sensor measurement telemetry) and adding derived series such
    as `pointing_error_rad`
- Examples (paired, identical numbers): `examples/python/11_adcs_pointing.py`
  (subsystem build, LVLH-hold PD run, pointing/momentum inspection,
  scripted-PD bit parity, seeded `run_sweep`) and
  `examples/rust/examples/11_adcs_pointing.rs` (the same scenario through
  the native core API + `analysis::adcs` assessment). Both deliberately
  differ from the canonical `simulate-adcs` config example / golden
  fixture (identity inertial-hold, `tick_count` 60 there vs LVLH hold,
  `tick_count` 600 here).

### Validation Rules added by M7

- `ScriptedControllerConfig::validate`
  (`native/core/src/adcs/control/scripted.rs`): see the Public API
  row — every rejection names the failing axis, param, index, or field.
  Params named after the reserved jit identifiers `t`/`y`/`pi`/`e` are
  rejected (the parser resolves built-ins before params, so such a param
  would be silently shadowed), and fractional `y` indices (e.g.
  `y[10.9]`) are jit parse errors — never a silent floor truncation
  (`native/core/src/math/jit/parser.rs`)
- **Scripted integral-leak discrete stability** (request boundary,
  `native/core/src/adcs/simulation/request.rs`):
  `integral_leak_per_s * control_dt_s` at or above 2 is rejected exactly
  like the allocator's `null_space_unload_per_s * control_dt_s` — the
  identical per-tick update `(1 - leak*dt) i + e*dt` stops bleeding there
- **Spacecraft physical gate** (transport): `spacecraft.mass_kg/area_m2/
  cd/cr` lower through the core `PhysicalProperties::new` constructor on
  the unified simulate spec's per-object spacecraft block (the standalone
  `adcs_request_from_dto` gate at `/spec/spacecraft` went with the
  `simulate-adcs` operation)
- **M7 scripted-dipole pairing** (request boundary): a
  `ControllerConfig::Scripted` with `output == Dipole` requires at least
  one suite magnetorquer (the composite allocator hard-errors mid-run on
  a dipole without an MTQ allocator); unlike B-dot, the ENVIRONMENT
  magnetic field is NOT required — the scripted controller legally reads
  `y[16..19]` as zeros when `environment.magnetic_field` is `None`
  (`native/core/src/adcs/simulation/request.rs`)
- Batch guards (HISTORY): the `adcs/simulation/batch.rs` guards
  (empty-input fast return, `MAX_ADCS_BATCH_SIZE`, `max_threads ==
  Some(0)` rejection) went with the batch tier; the unified
  `SimulationKernel::run` keeps the `Some(0)`-rejected parallelism
  contract
- Transport lowering (`native/config/src/dto/adcs.rs`): every nested
  lowering validates in place and pins JSON-pointer paths (per-entry
  guidance paths `{path}/N`); unknown scripted `output` strings rejected
  naming the supported ids; unknown JSON keys rejected at every level by
  `deny_unknown_fields` (including the removed pre-K3 top-level truth and
  hardware keys — see the Transport section). The old standalone-spec
  gates (missing `spacecraft.attitude`, wheel/CMG `u8::MAX` counts,
  magnetorquer/`truth_magnetic_field` pairing) live with the
  spacecraft-derived compile gates (`native/core/src/simulation/adcs.rs`)
  and the lane-dynamics lowering now
- Bindings (HISTORY): the Python-callback validation tier (non-callable
  `controller` `PyTypeError`, 3-finite-floats return contract) was
  deleted with `simulate_adcs`

## M9 — RPO Seams

M9 (RPO guidance and operation, [rpo.md](rpo.md)) threads a small set of
seams through the ADCS stack so the RPO component lane (`RpoFswRuntime`)
can drive the SAME `FswPipeline` the ADCS loop uses. FROZEN invariant:
ADCS behavior is bit-identical when the seams are unused — the target
slot is pure field threading, the mode-manager/controller seams are never
called by any ADCS component path, and no existing channel changed
shape.

### The `GuidanceContext` target slot

- `GuidanceContext` gained `pub target: Option<&RpoGuidanceTarget>`
  (`native/core/src/adcs/guidance/mod.rs:92`): the per-tick RPO target
  slot the M9 attitude modes read. ALWAYS `None` on an ADCS-only lane —
  only the RPO component lane populates it.
- `RpoGuidanceTarget` (`native/core/src/adcs/guidance/mod.rs:61`): target
  inertial position (km) / velocity (km/s), target `q_bi` (scalar-first
  Hamilton, body-to-inertial), target body rate (rad/s), and an optional
  `TargetPortGeometry`.
- `TargetPortGeometry` (`native/core/src/adcs/guidance/mod.rs:45`): the
  target docking-port geometry in the TARGET body frame — `position_b_m`
  (SI meters lever arm), unit `boresight_b` (outward approach axis) and
  `reference_b` (roll reference). It is the FSW-side mirror of the
  mission-layer `DockingPort` ([spacecraft.md](spacecraft.md)); the RPO
  runtime maps one onto the other per tick (`guidance_target`,
  `native/core/src/dynamics/rpo/simulation/service.rs:1491`).
- The pipeline stores the slot (`FswPipeline.guidance_target`,
  `native/core/src/adcs/pipeline.rs:214`) and threads it into every
  guidance context as `target: self.guidance_target.as_ref()` — in
  `tick` (`:472`, `:592`) and in `terminal_reference` (`:623`).
- Both types are re-exported from `native/core/src/adcs/mod.rs:50`-`:51`.

### `FswPipeline` seams (pub(crate))

| Seam | Location | Caller and contract |
|------|----------|---------------------|
| `FswPipeline::set_guidance_target` | `native/core/src/adcs/pipeline.rs:334` | Set (or clear) the per-tick RPO target slot. Called ONLY by the RPO component lane before each tick (and before the terminal reference); ADCS-only lanes never call it, so the slot stays `None` there |
| `FswPipeline::replace_mode_manager` | `native/core/src/adcs/pipeline.rs:341` | The RPO phase-switch seam: the RPO run loop swaps in a fresh single-entry `ModeManager` on every phase transition (a fresh manager's first activation never slews — the documented v1 cross-phase posture, [rpo.md](rpo.md)). `adcs` never calls it |
| `FswPipeline::reset_controller` | `native/core/src/adcs/pipeline.rs:348` | RPO phase-switch companion: resets the controller so state never leaks across PHASE boundaries, mirroring the pipeline's own reset on guidance MODE transitions. `adcs` never calls it |

(The M7 `replace_controller` override seam was DELETED with the
Python-callback controller tier — see the M7 historical note; the three
seams above are the only pub(crate) pipeline seams left.)

### `GuidanceModeConfig` RPO variants

- `GuidanceModeConfig::TargetPointing { boresight_b, secondary_b }`
  (`native/core/src/adcs/guidance/modes.rs:187`) and
  `GuidanceModeConfig::PortAlignment { chaser_boresight_b,
  chaser_reference_b }` (`:195`). The registry stays a compile-checked
  closed set with NO wildcard arm: the validate arms (`:240`, `:248`) and
  build arms (`:302`, `:311`) delegate to the RPO constructors
  `crate::dynamics::rpo::attitude_modes::TargetPointing::new` /
  `PortAlignment::new` — the mode implementations live in the rpo module
  ([rpo.md](rpo.md)); adcs only registers them.
- **ADCS-lane runtime rejection**: both modes require the
  `GuidanceContext` target slot. An ADCS component configuring one
  validates structurally (the axes are checked) but fails at guidance
  resolve with a validation error naming the mode and stating that only
  the RPO component lane populates the slot
  (`native/core/src/adcs/guidance/rpo_modes.rs:303`, re-exported through
  `native/core/src/dynamics/rpo/attitude_modes.rs`) — the modes never
  silently hold identity.

### Visibility raises reused by the RPO run loop

M9 raised these previously private ADCS simulation internals to
`pub(crate)` so the RPO FSW runtime reuses them instead of
re-implementing them (re-export list slimmed by K4,
`native/core/src/adcs/simulation/mod.rs:32`-`:39`):

| Item | Location | Reused for |
|------|----------|------------|
| `decode_truth` | `native/core/src/adcs/simulation/service.rs:513` | Decoding `AttitudeTruth` samples from flat rigid-body rows (coupled arm: r, v from the leading translational block) |
| `build_segment_t_eval` | `native/core/src/adcs/simulation/service.rs:559` | The FROZEN multiplicative interior-gyro sub-grid per truth segment |
| `renormalize_quat_block` | `native/core/src/adcs/simulation/service.rs:660` | Quaternion-block renormalization; consumed by the RPO terminal override since K4 |
| `record_nav_tick` | `native/core/src/adcs/simulation/service.rs:588` | One navigation-telemetry row per control tick |
| `build_allocator_chain` / `build_fsw_pipeline` | `native/core/src/adcs/simulation/service.rs:703` / `:766` | FSW assembly (allocator chain + pipeline) shared by both component compilers |
| `SuiteShapedPrimary` | `native/core/src/adcs/simulation/service.rs:475` | Padding the primary allocator's wheel/CMG channels to the layout counts |
| `AocsTelemetryRecorder` | `native/core/src/adcs/simulation/telemetry.rs:23` | The chaser's frozen `AdcsTelemetryView` rows (already crate-private; now consumed from the rpo module) |
| `NavTelemetryRecorder` | `native/core/src/adcs/simulation/nav_telemetry.rs:142` | The chaser's per-tick navigation rows + chronological events |

(K4 HISTORY: the M9-raised `HeldCommands` per-segment ZOH seam was
deleted with the FSW-side truth stepping — no FSW runtime integrates
truth anymore.)

None of these raises changes behavior: they are visibility-only, and the
RPO run loop calls them in exactly the ADCS loop's order (step (h) of the
frozen RPO per-tick order, [rpo.md](rpo.md)).

## M12 — High-Fidelity Field and Baseline Artifacts

### IGRF availability across the ADCS surface

M12 makes the full IGRF-14 spherical-harmonic field
(`MagneticFieldConfig::Igrf`, home
`native/core/src/environment/magnetics/igrf.rs` — see
[environment.md](environment.md)) available everywhere a
`MagneticFieldConfig` is consumed, with no new seams:

| Consumer | Location | Notes |
|----------|----------|-------|
| `ActuatorSuiteSpec.magnetic_field` | `native/core/src/dynamics/attitude/actuators/mod.rs:64` | Truth-side field the magnetorquers physically actuate against; `Option<MagneticFieldConfig>` — both `Dipole` and `Igrf` variants build through the single `build_magnetic_field` registry entry point |
| `AocsEnvironmentSpec.magnetic_field` | `native/core/src/adcs/sensors/environment.rs:142` | FSW-side field model (what the flight software believes); same `Option<MagneticFieldConfig>`, same builder |
| `truth_magnetic_field` DTO field | `native/config/src/dto/lane_dynamics.rs:71` | `Option<MagneticFieldDto>` on the lane `dynamics` block (K3 moved it off the deleted standalone ADCS spec — truth is a lane property); `MagneticFieldDto` (`native/config/src/dto/adcs.rs:153`) is internally tagged (`type`) with the M12 `igrf` variant (`:163`) carrying `epoch_decimal_year`, `gmst0_rad`, and `n_max` defaulting to the full degree 13 (`default_igrf_n_max`, `:179`); the same DTO also feeds `environment.magnetic_field` (`:193`) and the residual-dipole torque config (`:144`) |
| Python `truth_magnetic_field` | `python/src/leibniz/api/mission/simulation.py:496` | Truth-side field travels as a top-level `"truth_magnetic_field"` key on the spacecraft `dynamics` dict (lifted into the lane block); the FSW-side field is the raw dict passed through `AdcsComponentSpec.environment(magnetic_field=...)` (`python/src/leibniz/api/adcs/simulation.py:103`, `"igrf"` documented at `:112`) |

Epoch windows differ per variant and are enforced by the single core
`MagneticFieldConfig::validate` (Dipole `[2020, 2035]`, Igrf `[1900, 2030]`);
the DTO layer does no numeric validation of its own beyond the serde shape
(the `deny_unknown_fields` + tagged-enum contract). Covered by the
`leibniz-config` DTO tests (`igrf_field_dto_deserializes_and_lowers_to_the_core_variant`,
`igrf_field_dto_defaults_n_max_to_the_full_degree_13`,
`igrf_field_dto_rejects_unknown_keys`,
`igrf_truth_field_spec_passes_registry_validation`,
`igrf_truth_field_with_n_max_zero_fails_naming_n_max`,
`igrf_truth_field_epoch_outside_the_sanctioned_window_is_rejected` in
`native/config/src/dto/adcs.rs`) and the Python end-to-end run
(`test_igrf_bdot_detumble_runs_end_to_end` plus the
`truth_magnetic_field` keyword tests in `python/tests/api/test_adcs.py`).

### Detumble baseline artifact (pending external comparison)

`validation/baselines/leibniz_adcs/detumble_bdot.csv` freezes the
closed-loop B-dot magnetic detumble baseline (the M6 milestone scenario
plus a gravity-gradient truth torque), driven through the public
unified simulation surface (an ADCS FSW component on a lane whose
dynamics supply truth) with master seed 42; its sibling
`validation/baselines/leibniz_adcs/gg_capture_libration.csv` freezes the
open-loop gravity-gradient capture/libration scenario. The exact frozen
reproduction configuration (inertia, wheels, magnetorquers, dipole field,
controller gains, lane truth-integration options, sampling) lives in
`validation/baselines/leibniz_adcs/README.md`; regeneration is
`LEIBNIZ_WRITE_BASELINES=1 cargo test -p native-core --test
validation_baselines_adcs_m12`. The external Basilisk / NASA-42 halves of
the comparison are pending an external execution environment — acceptance
targets and test registration live in `validation/VALIDATION_MATRIX.md`,
section "High-Fidelity Field and External-Comparison Baselines (M12)".

## Cross-References

- Rigid-body truth dynamics, actuator suites (M6 CMG runtime, coupled RCS
  coupling), `ActuatorCommands` / right-continuous ZOH, and the command
  seams (`RigidBodyDynamics::set_command_source`,
  `build_attitude_only_rigid_body`, `build_coupled_rigid_body`):
  [attitude.md](attitude.md)
- The frozen CMG kinematics and internal-torque sign contract the SR
  steering allocator solves against:
  `native/core/src/dynamics/attitude/actuators/cmg.rs`
  ([attitude.md](attitude.md), M6 section)
- Frozen telemetry contract (`AdcsTelemetryView`, `ModeTransitionRecord`,
  `DesatEventRecord`) and the pointing/agility/budget metrics consuming it:
  [adcs-analysis.md](adcs-analysis.md) — the M6 momentum manager makes
  `desat_events` a live closed-loop channel
- Quaternion home (`math/numerics/quaternion.rs`) and seeded RNG substreams
  (`math/rng.rs`, per-sensor `adcs.sensors.<name>` streams): the M0 tables
  in [attitude.md](attitude.md); hardware + sensor specs (incl. `CmgSpec`):
  `native/core/src/mission/attitude.rs`
- AOCS environment facade inputs: the M2 tilted dipole magnetic field
  (`native/core/src/environment/magnetics/`) and the shared eclipse shadow
  functions (`native/core/src/environment/eclipse/`):
  [environment.md](environment.md)
- Truth integration is a lane property (K5): the lane `TrajectoryComponent`
  drives `PropagationLaneRuntime` and the integrator stack — the ADCS FSW
  strategy only reads kernel truth; the coupled truth base builds through
  `ModelFactory` + `align_state_layout`
  (`native/core/src/dynamics/dynamics/service.rs:214`):
  [dynamics.md](dynamics.md), [propagation.md](propagation.md)
- Surviving M7 user-surface homes: the single frozen embedded-component
  transport schema (`native/config/src/dto/adcs.rs`) + response shaping
  (`native/config/src/output/adcs.rs`) + the crate-internal fixture
  module (`native/config/src/operations/adcs.rs`); the Python bindings
  (`native/bindings/src/modules/adcs/`, `native/bindings/src/types/adcs/`)
  and the `leibniz.api.adcs` spec-builder facade
  (`python/src/leibniz/api/adcs/`); examples
  `examples/python/11_adcs_pointing.py` and
  `examples/rust/examples/11_adcs_pointing.rs`. The `simulate-adcs`
  operation, its catalog entry, and the `leibniz adcs` CLI subcommand are
  milestone history (see the M7 historical note)
- Comms C9 coupling: the closed-loop ground-station-tracking deliverable
  is the ADCS M6 mode `GroundTargetTrack` (a self-contained
  rotating-spherical-body station model that resolves its target
  internally; key oracle: the closed-loop pass tracks a rotating-Earth
  station within the controller settle bounds —
  `adcs_ground_station_track_c9.rs`, which drives `GroundTargetTrack`),
  with `AntennaAlign` as the fixed-inertial-direction sibling
  ([comms.md](comms.md)); the post-hoc side (the `AttitudeSource` seam over
  `AdcsTelemetryView.q_true_bi`) is documented in
  [adcs-analysis.md](adcs-analysis.md)
- Plan: ADCS/RPO master plan milestones M4 (closed loop with perfect
  navigation), M5 (sensor models + MEKF), M6 (full controller set,
  guidance modes + slew shaping, CMG/MTQ/RCS allocation, momentum
  management, coupled 6DOF truth), and M7 (ADCS user surface:
  `simulate-adcs` op + DTOs + CLI + schema + ndjson, bindings, Python
  facade, expression-scripted + Python-callback controllers, batch
  sweeps, examples 11). M8 (RPO foundations) and M9 (RPO guidance and
  operation — the consumer of the "M9 — RPO Seams" section above) are
  documented in [rpo.md](rpo.md). Still deferred from the
  M6/M7 seam: the RCS allocator `min_duty` DTO (frozen at 0.0 inside the
  service), aero/SRP torque DTOs, dipole-emitting Python controllers
- Validation coverage: `validation/VALIDATION_MATRIX.md`, sections
  "Closed-Loop ADCS with Perfect Navigation (M4) Native Cases",
  "Sensors + MEKF (M5) Native Cases",
  "Full ADCS + CMG + Coupled 6DOF (M6) Native Cases",
  "ADCS User Surface (M7) Cases", and
  "ADCS Attitude Coupling (C9) Native Cases" (the M9 seams are covered by
  "RPO Guidance and Operation (M9) Native Cases" — notably
  `rpo_attitude_modes_m9.rs` and `rpo_simulation_m9.rs`); public-API
  integration tests `native/core/tests/adcs_closed_loop_m4.rs`,
  `adcs_sensors_gyro_m5.rs`, `adcs_sensors_vector_m5.rs`,
  `adcs_mekf_m5.rs`, `adcs_closed_loop_m5.rs`,
  `adcs_closed_loop_m5_montecarlo.rs`, `adcs_closed_loop_m6.rs`,
  `attitude_cmg_rcs_m6.rs`, `adcs_scripted_controller_m7.rs`,
  `adcs_antenna_align_c9.rs` (the `adcs_batch_m7.rs` key test was deleted
  with the batch tier); transport coverage lives in the `leibniz-config`
  DTO tests (`native/config/src/dto/adcs.rs` in-module tests) and the
  unified-simulation golden tests; Python tests
  `python/tests/api/test_adcs.py`
- M12 validation coverage: `validation/VALIDATION_MATRIX.md`, section
  "High-Fidelity Field and External-Comparison Baselines (M12)"; baseline
  artifacts `validation/baselines/leibniz_adcs/` (see the M12 section above)
- Implemented-operation catalog index (`native/config/src/registry.rs` OPS
  array; guarded by
  `python/tests/validation/test_component_docs.py::test_every_implemented_operation_is_documented`).
  This component owns `assess-payload` and the embedded ADCS component
  block of the unified `simulate` operation (the standalone
  `simulate-adcs` and `simulate-rpo` operations were retired, and
  `propagate` folded into `simulate`, by the unified-simulation cutover);
  the sibling implemented operations and their owning component pages
  are: `simulate` (this page + [rpo.md](rpo.md) +
  [propagation.md](propagation.md) + [scenario.md](scenario.md));
  `transfer-lambert`, `transfer-porkchop`, `transfer-mga-enumeration`,
  `transfer-flyby`, `transfer-tisserand` ([transfers.md](transfers.md));
  `cr3bp-libration-points`, `cr3bp-initial-condition`, `cr3bp-orbit-family`,
  `cr3bp-manifold`, `cr3bp-center-manifold`, `cr3bp-center-manifold-map`,
  `cr3bp-center-manifold-lift`, `cr3bp-state-geometry`,
  `cr3bp-heteroclinic` ([cr3bp.md](cr3bp.md)); `continuation` and `correct`
  ([cr3bp.md](cr3bp.md), [hamiltonian.md](hamiltonian.md)); `access`,
  `coverage-grid`, `ground-track` ([analysis.md](analysis.md)); `plan` and
  `list-recipes` ([maneuver.md](maneuver.md), recipes registry)
