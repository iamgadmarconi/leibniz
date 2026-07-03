# ADCS Closed-Loop Simulation — Current State

## Overview

The ADCS component (`native/core/src/adcs/`, milestones M4–M6) is the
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
the coupled 6DOF truth path — behind the same seams. Module map:

- `simulation/` — validated request (M6 adds `slew`, `cmg_allocator`,
  `momentum_manager`, and `coupled` fields), `AocsSimulationService`
  (validate → prepare → run, mirroring `PropagationService`; M6 adds the
  coupled truth path and the composite allocator chain), crate-private
  telemetry recorder (M6 folds live desat events in), and
  `nav_telemetry.rs` (`NavTelemetry` + crate-private recorder). The run
  loop evaluates each control tick's truth segment on the interior gyro
  sub-grid and records one navigation row per tick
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
  `profile.rs`), eigenaxis slew shaping (`slew.rs`), and the
  `ModeTimeline` / `ModeManager` sequencing (M6 wraps transitions in
  planned slews)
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
  `native/core/src/adcs/guidance/modes.rs:130`).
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
  along Ŵ (orbit normal) (`native/core/src/adcs/guidance/modes.rs:84`).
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
- **Coupled truth (M6)**: `request.coupled` is `Some(CoupledTruthConfig)`
  exactly when `rigid_body.layout` is coupled; `coupled.mass0_kg` is `Some`
  exactly when the layout carries a mass state; an RCS suite under coupled
  truth requires `has_mass` (the truth constructor enforces the same rule).
  The service wraps a two-body `ModelFactory` base — promoted through the
  single `align_state_layout` seam for mass-carrying layouts — with
  `build_coupled_rigid_body`, and `decode_truth` reads r, v from the
  leading translational block instead of a reference orbit. FROZEN: initial
  CMG gimbal angles are ZEROS — the request deliberately carries no
  initial-gimbal field
  (`native/core/src/adcs/simulation/service.rs:195`-`:208`, `:318`-`:336`,
  `:570`).

## Native Core

### Source Files

- `native/core/src/adcs/mod.rs` — module home, frozen-convention doc header,
  explicit `pub use` re-export lists
- `native/core/src/adcs/simulation/request.rs` — `AocsSimulationRequest` +
  `EstimatorConfig` + M6 `CoupledTruthConfig` (validated executable input)
- `native/core/src/adcs/simulation/service.rs` — `AocsSimulationService`
  prepare/run split, coupled/attitude-only truth builds, allocator-chain
  assembly, `HeldCommands` source, interior gyro sub-grid `t_eval`,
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
| `AocsSimulationRequest` | `native/core/src/adcs/simulation/request.rs:50` | Validated executable input: `RigidBodySpec`, initial q/ω/wheel momenta, tick grid, estimator/sensor/environment/guidance/controller/allocator configs, integrator, master seed; M6 adds `slew` (`:84`), `cmg_allocator` (`:89`), `momentum_manager` (`:94`), `coupled` (`:99`) |
| `CoupledTruthConfig` | `native/core/src/adcs/simulation/request.rs:110` | M6 coupled truth: two-body `mu_km3_s2`, initial `r0_km`/`v0_km_s`, optional `mass0_kg` (Some exactly when the layout carries a mass state) |
| `EstimatorConfig` | `native/core/src/adcs/simulation/request.rs:175` | Estimator selection enum (`PerfectNav`, `Mekf(MekfConfig)`) — deliberately NOT a `Default` (explicit-never-default) |
| `AocsSimulationResponse` | `native/core/src/adcs/simulation/service.rs:90` | Recorded `AdcsTelemetryView` + final flat truth state + final time + seed + `NavTelemetry` (`nav` field, `:103`) |
| `PreparedAocsSimulation` | `native/core/src/adcs/simulation/service.rs:130` | Compiled simulation: concrete `RigidBodyDynamics` truth (attitude-only or coupled) + assembled `FswPipeline` + interior gyro multiplicity (fields crate-internal) |
| `AocsSimulationService` | `native/core/src/adcs/simulation/service.rs:163` | Orchestration boundary (unit struct, `run_observed("adcs.simulate", ...)`) |
| `FswPipeline` | `native/core/src/adcs/pipeline.rs:187` | The one FSW pipeline: sensor channels (each with its named noise substream + derived cadence), estimator, mode manager, controller, optional momentum manager (`:202`), allocator, environment, tick index |
| `FswTickOutput` | `native/core/src/adcs/pipeline.rs:48` | Everything one tick produced: nav state, reference, active mode id, commanded torque (post-momentum), allocation, optional transition record, dropouts, update records; M6 adds `desat_events` (`:69`) and `desat_active` (`:72`) |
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
| `AttitudeSensor` (trait) | `native/core/src/adcs/sensors/mod.rs:126` | Sensor seam: `name`, `sample_rate_hz`, `sample(truth, env, rng)` returns `Option` (`None` = dropout); `true_gyro_bias_rad_s` diagnostic (`:146`, gyro only) |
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
| `GuidanceContext` | `native/core/src/adcs/guidance/mod.rs:39` | Per-tick guidance inputs: time, nav estimate, inertial orbit r (km) / v (km/s), M6 `sun_direction_i` (`:51`, from the AOCS environment; `None` without a sun model) |
| `AttitudeGuidance` (trait) | `native/core/src/adcs/guidance/mod.rs:55` | Guidance mode seam: stable `mode_id` + `reference(ctx)`; fails explicitly on degenerate input, never silently holds identity |
| `InertialHold` | `native/core/src/adcs/guidance/modes.rs:41` | Fixed reference-to-inertial quaternion hold (canonicalized, normalized at construction) |
| `LvlhHold` | `native/core/src/adcs/guidance/modes.rs:84` | LVLH tracking via `rsw_basis_from_rv` (frozen body-axes-equal-RSW-triad convention) |
| `SunPointing` | `native/core/src/adcs/guidance/pointing.rs:92` | M6: TRIAD construction pointing `boresight_b` at the environment sun, `secondary_b` toward the orbit normal; zero reference rates (frozen id `sun_pointing`) |
| `VelocityAligned` | `native/core/src/adcs/guidance/pointing.rs:154` | M6: TRIAD construction aligning `boresight_b` with the inertial velocity direction, secondary toward the orbit normal; zero reference rates (frozen id `velocity_aligned`) |
| `GroundTargetTrack` | `native/core/src/adcs/guidance/pointing.rs:224` | M6: TRIAD construction pointing `boresight_b` at a fixed surface target on a rotating spherical body, secondary toward the velocity; FROZEN finite-difference rate model (h = 0.1 s, linearized state) (frozen id `ground_target_track`) |
| `QuaternionProfile` | `native/core/src/adcs/guidance/profile.rs:44` | M6: time-tagged quaternion track with constant-eigenaxis segment interpolation (analytic slerp), endpoint clamping, and frozen hemisphere continuity (frozen id `quaternion_profile`) |
| `Detumble` | `native/core/src/adcs/guidance/profile.rs:185` | M6: rate-damping reference echoing the attitude estimate with zero rates, pairing a timeline slot with the B-dot controller (frozen id `detumble`) |
| `SlewConfig` | `native/core/src/adcs/guidance/slew.rs:31` | M6: eigenaxis slew limits — `max_rate_rad_s`, `max_accel_rad_s2` (both strictly positive finite) |
| `GuidanceModeConfig` | `native/core/src/adcs/guidance/modes.rs:149` | Declarative mode config: `InertialHold`, `LvlhHold`, M6 `SunPointing`, `GroundTargetTrack`, `VelocityAligned`, `QuaternionProfile`, `Detumble` |
| `GuidanceModeRegistry` | `native/core/src/adcs/guidance/modes.rs:229` | Closed-set registry, compile-checked match with NO wildcard arm |
| `ModeTimelineEntry` | `native/core/src/adcs/guidance/timeline.rs:22` | One timeline entry: activation time + mode config |
| `ModeTimeline` | `native/core/src/adcs/guidance/timeline.rs:31` | Validated chronological timeline; frozen right-continuous lookup matching the ZOH convention |
| `ModeManager` | `native/core/src/adcs/guidance/timeline.rs:81` | Stateful per-tick mode resolution; emits one `ModeTransitionRecord` per mode change (reused from `analysis/adcs` — single home); M6 optionally wraps transitions in planned eigenaxis slews |
| `ControlInputs` | `native/core/src/adcs/control/mod.rs:38` | Per-tick controller inputs: t, dt, nav, reference, wheel-momenta plant feedback (`:50`, consumed by the momentum manager), M6 `b_field_b_t` (`:55`, FSW-side body field; consumed by B-dot) |
| `ControllerOutput` | `native/core/src/adcs/control/mod.rs:66` | `BodyTorque` (PD/PID/LQR) / `Dipole` (B-dot) / `Both` (momentum-manager merge) — scaffold-frozen variant set; downstream matches have NO wildcard arm |
| `AttitudeController` (trait) | `native/core/src/adcs/control/mod.rs:81` | Controller seam — THE native extension point: `controller_id`, `control`, `reset` (called on every mode transition) |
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
| `ControllerRegistry` | `native/core/src/adcs/control/registry.rs:41` | Closed-set registry, compile-checked match with NO wildcard arm |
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
| `AocsSimulationService::simulate` | `native/core/src/adcs/simulation/service.rs:167` | Validate + prepare + run in `run_observed("adcs.simulate", ...)` |
| `AocsSimulationService::prepare` | `native/core/src/adcs/simulation/service.rs:176` | Compile a `Validated` request: attitude-only truth (`build_attitude_only_rigid_body`) or M6 coupled truth (two-body `ModelFactory` base, `align_state_layout` mass promotion, `build_coupled_rigid_body`), assembled pipeline + M6 allocator chain (primary/MTQ/RCS + composite) + momentum manager, encoded initial flat state (gimbal angles ZEROS) |
| `AocsSimulationService::run` | `native/core/src/adcs/simulation/service.rs:369` | Run loop: per tick decode truth sub-samples → `FswPipeline::tick` → record main + nav telemetry → swap held command source → `propagate_segment` over the interior sub-grid → renormalize quaternion; terminal sample re-evaluates the still-active reference |
| `AocsSimulationRequest::default_integrator` | `native/core/src/adcs/simulation/request.rs:158` | Plan-frozen DOP853 defaults (rtol 1e-10, atol 1e-12) mirrored from the M3 tests |
| `AocsSimulationRequest::validate` (`Validatable`) | `native/core/src/adcs/simulation/request.rs:193` | Full request validation (see Validation Rules) |
| `CoupledTruthConfig::validate` | `native/core/src/adcs/simulation/request.rs:128` | Finite mu/state, positive-finite mass when present, plus the orbit-geometry guards REUSED from `ReferenceOrbit::Kepler` validation (single home for rectilinear/parabolic/degenerate rejections) |
| `EstimatorConfig::validate` | `native/core/src/adcs/simulation/request.rs:184` | Structural estimator-config validation (delegates to `MekfConfig::validate` for the `Mekf` variant) |
| `FswPipeline::new` | `native/core/src/adcs/pipeline.rs:233` | Assemble the stages + optional momentum manager + environment + control_dt + master seed; derives one named noise substream and one cadence per sensor; rejects duplicate names, non-integer rate ratios, and more than one distinct interior multiplicity |
| `FswPipeline::initialize` | `native/core/src/adcs/pipeline.rs:313` | Reset stateful stages at `t_start` (mode manager incl. any in-progress slew, momentum-manager window — no event emitted, controller, estimator, tick index) |
| `FswPipeline::tick` | `native/core/src/adcs/pipeline.rs:354` | One tick in the FROZEN order over the truth sub-samples: interleaved sense/estimate, guide (slew-aware resolve; controller reset on transitions), control, M6 momentum stage (`:469`-`:487`), allocate (with `AllocationFeedback`) |
| `FswPipeline::terminal_reference` | `native/core/src/adcs/pipeline.rs:549` | Active guidance reference at the terminal truth time (no sensors sampled, no RNG draws, no transition) so the terminal telemetry reference is time-consistent |
| `FswPipeline::first_gyro_true_bias_rad_s` | `native/core/src/adcs/pipeline.rs:530` | Diagnostic: true simulated gyro bias of the first reporting sensor (6-dof NEES truth; telemetry only) |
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
| `AttitudeGuidance::reference` | `native/core/src/adcs/guidance/mod.rs:63` | Evaluate the mode's attitude reference for a tick context |
| `InertialHold::new` / `LvlhHold::new` | `native/core/src/adcs/guidance/modes.rs:52` / `:89` | M4 mode constructors (`InertialHold` validates + canonicalizes the quaternion) |
| `SunPointing::new` / `VelocityAligned::new` | `native/core/src/adcs/guidance/pointing.rs:105` / `:168` | M6 constructors: boresight/secondary finite, unit within 1e-9, mutually orthogonal within 1e-9 |
| `GroundTargetTrack::new` | `native/core/src/adcs/guidance/pointing.rs:250` | M6 constructor: axes as above; latitude in [−π/2, π/2]; finite longitude/rotation rate/gmst0; strictly positive body radius |
| `QuaternionProfile::new` | `native/core/src/adcs/guidance/profile.rs:58` | M6 constructor: equal track lengths, at least 2 knots, finite strictly increasing times, unit knots; stores hemisphere-continuous normalized knots |
| `Detumble::new` | `native/core/src/adcs/guidance/profile.rs:190` | M6 constructor (no configuration) |
| `SlewConfig::validate` | `native/core/src/adcs/guidance/slew.rs:40` | Both slew limits strictly positive finite |
| `GuidanceModeConfig::validate` / `GuidanceModeRegistry::build` | `native/core/src/adcs/guidance/modes.rs:188` / `:237` | Per-variant structural validation (M6 variants delegate to their constructors); config → boxed mode, NO wildcard arm |
| `ModeTimeline::new` | `native/core/src/adcs/guidance/timeline.rs:40` | Non-empty, finite strictly increasing starts, every mode config validates |
| `ModeManager::new` / `resolve` / `active_mode_id` / `reset` / `active_reference` | `native/core/src/adcs/guidance/timeline.rs:106` / `:146` / `:207` / `:216` / `:231` | Prebuild one mode per entry + optional `SlewConfig`; per-tick resolution with M6 slew wrapping (record emitted once at slew start; `active_mode_id` reports the TARGET id; first activation never slews); reset forgets mode and slew; terminal-reference evaluation is slew-aware |
| `AttitudeController::control` / `reset` | `native/core/src/adcs/control/mod.rs:86` / `:92` | Compute the tick command; reset internal state (pipeline calls it on every mode transition) |
| `PdGains::validate` / `QuaternionFeedbackPd::new` | `native/core/src/adcs/control/pd.rs:28` / `:97` | Every gain finite and strictly positive; PD constructor (rejects non-finite nav/reference BEFORE computing, `:112`-`:126`) |
| `PidGains::validate` / `PidController::new` | `native/core/src/adcs/control/pid.rs:38` / `:112` | kp/kd strictly positive finite, ki ≥ 0 finite, integral limits strictly positive finite; constructor zeroes the integral state |
| `LqrConfig::validate` / `LqrController::new` / `gains` | `native/core/src/adcs/control/lqr.rs:43` / `:108` / `:133` | Every design entry strictly positive finite; constructor solves the per-axis analytic CARE once; solved (kp, kd) diagonals exposed for tests/telemetry |
| `BdotConfig::validate` / `BdotController::new` | `native/core/src/adcs/control/bdot.rs:42` / `:94` | Gain and filter time constant strictly positive finite; constructor clears the filter state |
| `MomentumManagerConfig::validate` / `MomentumManager::new` | `native/core/src/adcs/control/momentum.rs:65` / `:143` | Trigger > 0, 0 ≤ target < trigger, `k_mtq_per_s` ≥ 0, RCS gain > 0 when present, at least one desat authority; the manager requires a non-empty wheel set |
| `ControllerConfig::validate` / `ControllerRegistry::build` | `native/core/src/adcs/control/registry.rs:30` / `:50` | Config validation; config → boxed controller (PD/PID/LQR/B-dot), NO wildcard arm |
| `WheelAllocatorConfig::validate` / `WheelPseudoinverseAllocator::new` | `native/core/src/adcs/allocation/mod.rs:53` / `:153` | `null_space_unload_per_s` finite non-negative; precompute pseudoinverse/projector (≥3 wheels, gramian determinant guard) |
| `TorqueAllocator::allocate` (wheel pseudoinverse impl) | `native/core/src/adcs/allocation/mod.rs:257` | `u = −A_pinv τ − k (I − P) h`, per-wheel symmetric clamp, achieved torque recomputed AFTER clamping; rejects `Dipole`/`Both` (they route through the composite, `:270`) |
| `CmgSteeringConfig::validate` / `CmgSteeringAllocator::new` / `allocate` | `native/core/src/adcs/allocation/cmg.rs:64` / `:94` / `:132` | λ0 ≥ 0 finite + scale > 0; at least 3 validated CMGs; one SR steering tick (measure, damping, adjugate solve, truth-runtime clamp/stops, achieved-after-clamp) |
| `MtqAllocator::new` / `allocate` | `native/core/src/adcs/allocation/mtq.rs:130` / `:240` | ≥3 magnetorquers with axes spanning three axes (unit-column gramian guard); trait entry accepts ONLY `Dipole` (mixed outputs route through the composite) |
| `RcsAllocatorConfig::validate` / `RcsAllocator::new` / `allocate` | `native/core/src/adcs/allocation/rcs.rs:45` / `:103` / `:246` | `min_duty` in [0, 1); ≥3 thrusters whose COM-referenced torque columns span three axes (NORMALIZED-column gramian guard, scale-safe); trait entry accepts ONLY `BodyTorque` |
| `CompositeAllocator::new` / `allocate` | `native/core/src/adcs/allocation/composite.rs:47` / `:79` | Primary + declared channel counts + optional MTQ/RCS stages; frozen dispatch/merge (see FROZEN conventions) |

### Internal API (crate-private)

| Item | Location | Description |
|------|----------|-------------|
| `AocsTelemetryRecorder` | `native/core/src/adcs/simulation/telemetry.rs:23` | Accumulates per-tick truth + FSW outputs into the frozen SoA contract; wheel channels sample-major flat; recorded wheel torque is the CLAMPED allocated command; M6: folds each tick's completed `desat_events` in tick order (`:107`) |
| `AocsTelemetryRecorder::record_tick` / `record_terminal` / `finish` | `native/core/src/adcs/simulation/telemetry.rs:71` / `:120` / `:159` | Per-tick record; terminal sample repeats the held command channels (fresh truth momenta) with a re-evaluated reference; `finish` validates |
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
| `decode_truth` | `native/core/src/adcs/simulation/service.rs:570` | Decode one `AttitudeTruth` from a flat rigid-body row (project-on-read quaternion, M6 gimbal block); r, v from the leading translational block (coupled) or the reference orbit at `t_s` (attitude-only) |
| `build_segment_t_eval` | `native/core/src/adcs/simulation/service.rs:616` | Build a tick's truth-segment `t_eval` on the interior gyro sub-grid (FROZEN multiplicative formula; `m = 1` degenerates to the M4 two-point grid) |
| `record_nav_tick` | `native/core/src/adcs/simulation/service.rs:645` | Record one navigation row: base channels for `PerfectNav`; covariance diagonal + bias + true attitude error + 6-dof NEES for estimators with a covariance |
| `HeldCommands` | `native/core/src/adcs/simulation/service.rs:116` | Constant per-segment `ActuatorCommandSource` (one command set for ALL t, no discontinuities) — the exact ZOH; swapped only BETWEEN segments |
| `SuiteShapedPrimary` | `native/core/src/adcs/simulation/service.rs:532` | M6 wrapper padding the primary's wheel/CMG command channels with zeros up to the layout counts (a CMG primary zero-fills an idle wheel channel and vice versa); a no-op resize for the M4/M5 wheel-only shape (bit-identical) |
| `renormalize_quat_block` | `native/core/src/adcs/simulation/service.rs:717` | Segment-handoff quaternion renormalization (mirror of `renormalize_rigid_body_handoff` in `dynamics/propagation/service.rs`) |
| `RigidBodyDynamics::set_command_source` | `native/core/src/dynamics/attitude/rigid_body.rs:315` | Closed-loop seam: swap the held command source BETWEEN segments; the exclusive `&mut self` borrow statically forbids a swap during an in-flight `propagate_segment` |
| `build_attitude_only_rigid_body` / `build_coupled_rigid_body` | `native/core/src/dynamics/attitude/composition.rs:191` / `:143` | Concrete-typed truth constructors consumed by the simulation service (which needs `set_command_source`); the coupled twin is the M6 addition |

## Validation Rules

`AocsSimulationRequest::validate`
(`native/core/src/adcs/simulation/request.rs:193`):

- `rigid_body.validate()` runs first (layout/suite wheel- and CMG-count
  agreement, coupled-xor-reference-orbit pairing — see
  [attitude.md](attitude.md))
- **M6 coupled-truth pairing**: `coupled` must be `Some` exactly when
  `rigid_body.layout` is coupled, and `coupled.mass0_kg` must be `Some`
  exactly when the layout carries a mass state (both directions named)
  (`native/core/src/adcs/simulation/request.rs:202`-`:230`); the M4/M5
  attitude-only-layouts-only gate is GONE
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
  environment; environment plumbing arrives with the M7 transport
  milestone) (`native/core/src/adcs/simulation/request.rs:279`-`:289`)
- `q0_bi` finite and unit-norm within `1e-9` (`UNIT_QUAT_TOL`,
  `native/core/src/adcs/simulation/request.rs:33`, `:291`-`:302`);
  `omega0_b_rad_s` finite (`:303`)
- `wheel_momenta0_nms` length equals the layout wheel count; entries finite;
  each entry within its wheel's `max_momentum_nms`
  (`native/core/src/adcs/simulation/request.rs:309`-`:345`)
- `t_start_s` finite; `control_dt_s` positive finite (`:347`, `:348`);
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
  `(1 − k·dt) h` update); integrator tolerances/steps validate
  (`native/core/src/adcs/simulation/request.rs:622`-`:649`)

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
  quaternion within `1e-9` (`native/core/src/adcs/guidance/modes.rs:21`)
- LVLH guidance rejects degenerate geometry BEFORE evaluating the basis
  (non-finite r/v, `|r| <= 1e-6 km`, `|r × v| <= 1e-12 km²/s`)
  (`native/core/src/adcs/guidance/modes.rs:104`-`:121`)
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
- `PdGains` / `PidGains` / `LqrConfig` / `BdotConfig`: see the Public API
  rows above; every controller rejects non-finite nav/reference (and for
  PID/B-dot, `dt_s`; for B-dot, field) inputs BEFORE computing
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
- Truth segments run through `propagate_segment` and the integrator stack;
  the coupled truth base builds through `ModelFactory` +
  `align_state_layout` (`native/core/src/dynamics/dynamics/service.rs:214`):
  [dynamics.md](dynamics.md), [propagation.md](propagation.md)
- Plan: ADCS/RPO master plan milestones M4 (closed loop with perfect
  navigation), M5 (sensor models + MEKF), and M6 (full controller set,
  guidance modes + slew shaping, CMG/MTQ/RCS allocation, momentum
  management, coupled 6DOF truth). Next: M7 transport plumbing (DTO /
  bindings surface, incl. the RCS `min_duty` DTO — frozen at 0.0 inside
  the M6 service)
- Validation coverage: `validation/VALIDATION_MATRIX.md`, sections
  "Closed-Loop ADCS with Perfect Navigation (M4) Native Cases",
  "Sensors + MEKF (M5) Native Cases", and
  "Full ADCS + CMG + Coupled 6DOF (M6) Native Cases"; public-API
  integration tests `native/core/tests/adcs_closed_loop_m4.rs`,
  `adcs_sensors_gyro_m5.rs`, `adcs_sensors_vector_m5.rs`,
  `adcs_mekf_m5.rs`, `adcs_closed_loop_m5.rs`,
  `adcs_closed_loop_m5_montecarlo.rs`, `adcs_closed_loop_m6.rs`,
  `attitude_cmg_rcs_m6.rs`
