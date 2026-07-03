# ADCS Closed-Loop Simulation — Current State

## Overview

The ADCS component (`native/core/src/adcs/`, milestones M4–M5) is the
closed-loop flight-software stack: a tick-driven simulation that closes the
loop between the rigid-body truth dynamics (M1–M3, [attitude.md](attitude.md))
and an FSW pipeline, recording telemetry into the frozen `AdcsTelemetryView`
SoA contract ([adcs-analysis.md](adcs-analysis.md)) plus a per-tick
`NavTelemetry` estimator-diagnostics channel. M4 built the skeleton with the
`PerfectNav` debug estimator; M5 adds the concrete sensor models, the AOCS
environment facade, the multiplicative EKF, and navigation telemetry behind
the same seams. Module map:

- `simulation/` — validated request, `AocsSimulationService`
  (validate → prepare → run, mirroring `PropagationService`), crate-private
  telemetry recorder, and (M5) `nav_telemetry.rs` (`NavTelemetry` +
  crate-private recorder). The run loop evaluates each control tick's truth
  segment on the interior gyro sub-grid and records one navigation row per
  tick (covariance diagonal, gyro-bias estimate, true attitude error, and
  the 6-dof NEES for estimators that carry a covariance)
- `pipeline.rs` — `FswPipeline`: one control tick in the frozen order
  sense → estimate → guide → control → allocate (one pipeline; the M4/M5
  attitude-only truth loop and the future M6 coupled-truth loop are its
  drivers). M5 adds the per-channel cadence classification and the interior
  gyro sub-sample sensing pass
- `estimation/` — `AttitudeEstimator` seam, the explicit `PerfectNav` debug
  estimator, and (M5) the 6-state MEKF (`mekf.rs`, Lefferts/Markley:
  gyro-propagated reference quaternion, discrete Q from σ_v/σ_u, vector and
  star-tracker updates, Joseph-form covariance, multiplicative reset,
  chi-square gating) plus the TRIAD initializer (`triad.rs`)
- `sensors/` — `AttitudeSensor` seam + measurement types, and (M5) the five
  concrete models (`gyro.rs`, `star_tracker.rs`, `magnetometer.rs`,
  `sun.rs`, `orbit.rs`), the `AocsEnvironment` facade (`environment.rs`:
  analytic sun + shared eclipse shadow function + M2 dipole field), and the
  suite builder (`suite.rs`)
- `guidance/` — `AttitudeGuidance` seam, `InertialHold` / `LvlhHold` modes,
  `ModeTimeline` / `ModeManager` mode sequencing
- `control/` — `AttitudeController` seam + the quaternion-feedback PD
- `allocation/` — `TorqueAllocator` seam + the wheel pseudoinverse allocator
  with null-space momentum unloading

The run loop drives ONE truth integration segment per control tick via
`propagate_segment` (`native/core/src/dynamics/maneuvers/segment.rs:30`),
holding the tick's allocated `ActuatorCommands` constant over the segment
(exact ZOH) and renormalizing the quaternion block at every segment handoff.
The segment's `t_eval` carries the interior gyro sub-samples so a high-rate
gyro (e.g. 50 Hz inside a 10 Hz control tick) never multiplies the segment
count. M4/M5 truth is ATTITUDE-ONLY (a `ReferenceOrbit` supplies r, v to
guidance, torque models, and the environment); coupled 6DOF truth arrives in
M6 behind the same pipeline.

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
  `native/core/src/adcs/guidance/modes.rs:127`).
- **Tick order**: sense → estimate → guide → control → allocate
  (`FswPipeline::tick`, `native/core/src/adcs/pipeline.rs:329`). On a mode
  transition the controller is reset — controller state never leaks across
  mode boundaries.
- **Truth/FSW seam**: the single shared `ActuatorCommands` struct
  (`native/core/src/dynamics/attitude/commands.rs:54`) with right-continuous
  ZOH actuation. The service holds each tick's commands constant over the
  tick's truth segment (a constant per-segment source IS the exact ZOH; the
  M3 endpoint-leakage hazard cannot occur) and swaps the source only
  BETWEEN segments (`native/core/src/adcs/simulation/service.rs:95`,
  `:321`).
- **PerfectNav is explicit, never a default**: `EstimatorConfig` has no
  `Default`; selecting the perfect-navigation debug estimator must be a
  deliberate configuration choice so closed-loop results are never silently
  produced with perfect knowledge. Honest estimators (including the M5 MEKF)
  keep the `ingest_truth` channel a no-op
  (`native/core/src/adcs/estimation/mod.rs:95`,
  `native/core/src/adcs/estimation/mekf.rs:341`).
- **Allocator sign contract** (cross-referenced against
  `ActuatorSuite::evaluate`,
  `native/core/src/dynamics/attitude/actuators/mod.rs:304`): the platform
  reaction torque of the wheel set is `−Σ_i s_i u_i`, so realizing a desired
  body torque `τ` requires motor torques `u = −A_pinv τ`, where column `i`
  of the 3×N allocation matrix `A` is the unit spin axis `s_i`
  (`native/core/src/adcs/allocation/mod.rs:8`-`:12`, `:267`).
- **Determinism**: identical requests give bit-identical responses (test
  invariant, tolerance 0). Tick times are computed multiplicatively, never
  accumulated. All sensor noise comes from per-sensor seeded substreams
  `SeededRng::substream(seed, "adcs.sensors.<name>")` derived at pipeline
  assembly (`native/core/src/adcs/pipeline.rs:269`), so adding, removing,
  reordering, or dropping out one sensor never perturbs another sensor's
  stream. The bit-frozen optimization RNG is never touched.
- **LVLH attitude convention**: desired body axes coincide with the RSW
  triad — body x along R̂ (radial out), body y along Ŝ (along-track), body z
  along Ŵ (orbit normal) (`native/core/src/adcs/guidance/modes.rs:80`).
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
  next tick's `t_k` (`native/core/src/adcs/simulation/service.rs:439`).
  Due-ness is pure INDEX arithmetic, never a float time comparison: a
  gyro-cadenced channel is due at every truth sub-sample; a divisor-`d`
  channel is due only at the tick-boundary sample of ticks whose index is a
  multiple of `d` (tick 0 due for every `d`, so TRIAD can initialize at
  `t_start`) (`native/core/src/adcs/pipeline.rs:360`-`:365`;
  classification in `native/core/src/adcs/pipeline.rs:105`; request-side
  enforcement `native/core/src/adcs/simulation/request.rs:283`-`:355`).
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
  (`native/core/src/adcs/estimation/mekf.rs:162`-`:164`,
  `native/core/src/adcs/estimation/mod.rs:55`-`:58`).

## Native Core

### Source Files

- `native/core/src/adcs/mod.rs` — module home, frozen-convention doc header,
  explicit `pub use` re-export lists
- `native/core/src/adcs/simulation/request.rs` — `AocsSimulationRequest` +
  `EstimatorConfig` (validated executable input; M5 adds the `sensors` and
  `environment` fields and the `Mekf` estimator variant)
- `native/core/src/adcs/simulation/service.rs` — `AocsSimulationService`
  prepare/run split, `HeldCommands` source, interior gyro sub-grid `t_eval`,
  per-tick navigation recording, segment-handoff renormalization
- `native/core/src/adcs/simulation/telemetry.rs` — crate-private
  `AocsTelemetryRecorder` emitting the frozen `AdcsTelemetryView`
- `native/core/src/adcs/simulation/nav_telemetry.rs` — `NavTelemetry` SoA +
  crate-private `NavTelemetryRecorder` (M5)
- `native/core/src/adcs/pipeline.rs` — `FswPipeline` (frozen tick order),
  per-channel cadence classification, interior gyro sub-sample sensing
- `native/core/src/adcs/estimation/mod.rs` — `AttitudeTruth`,
  `NavigationState`, `EstimatorUpdateRecord`, `AttitudeEstimator` seam,
  `PerfectNav`
- `native/core/src/adcs/estimation/mekf.rs` — `Mekf`, `MekfConfig`,
  `InitialAttitude` (M5 MEKF)
- `native/core/src/adcs/estimation/triad.rs` — `triad_attitude` (M5 TRIAD
  initializer)
- `native/core/src/adcs/sensors/mod.rs` — `Measurement` /
  `MeasurementKind` / `SensorDropoutRecord` types + `AttitudeSensor` seam
- `native/core/src/adcs/sensors/environment.rs` — `AocsEnvironment` facade,
  `AnalyticAocsEnvironment`, `NullAocsEnvironment`, `AocsEnvironmentSpec` /
  `SunModelSpec` / `EclipseSpec`, `build_aocs_environment`
- `native/core/src/adcs/sensors/gyro.rs` / `star_tracker.rs` /
  `magnetometer.rs` / `sun.rs` / `orbit.rs` — the five concrete M5 sensor
  models
- `native/core/src/adcs/sensors/suite.rs` — `SensorSuiteSpec` +
  `build_sensor_suite`
- `native/core/src/adcs/guidance/mod.rs` / `modes.rs` / `timeline.rs` —
  guidance seam, modes, registry, timeline/manager
- `native/core/src/adcs/control/mod.rs` / `pd.rs` / `registry.rs` — control
  seam, quaternion-feedback PD, controller registry
- `native/core/src/adcs/allocation/mod.rs` — allocator seam + wheel
  pseudoinverse allocator
- `native/core/tests/adcs_closed_loop_m4.rs` — M4 public-API integration
  tests
- `native/core/tests/adcs_sensors_gyro_m5.rs`,
  `adcs_sensors_vector_m5.rs`, `adcs_mekf_m5.rs`,
  `adcs_closed_loop_m5.rs`, `adcs_closed_loop_m5_montecarlo.rs` — M5
  public-API integration tests (milestone key tests)

### Public Types

| Type | Location | Description |
|------|----------|-------------|
| `AocsSimulationRequest` | `native/core/src/adcs/simulation/request.rs:46` | Validated executable input: attitude-only `RigidBodySpec`, initial q/ω/wheel momenta, tick grid, estimator/sensor/environment/guidance/controller/allocator configs, integrator, master seed |
| `EstimatorConfig` | `native/core/src/adcs/simulation/request.rs:101` | Estimator selection enum (`PerfectNav`, `Mekf(MekfConfig)`) — deliberately NOT a `Default` (explicit-never-default) |
| `AocsSimulationResponse` | `native/core/src/adcs/simulation/service.rs:69` | Recorded `AdcsTelemetryView` + final flat truth state + final time + seed + `NavTelemetry` (`nav` field, `:82`) |
| `PreparedAocsSimulation` | `native/core/src/adcs/simulation/service.rs:109` | Compiled simulation: concrete `RigidBodyDynamics` truth + assembled `FswPipeline` + interior gyro multiplicity (fields crate-internal) |
| `AocsSimulationService` | `native/core/src/adcs/simulation/service.rs:138` | Orchestration boundary (unit struct, `run_observed("adcs.simulate", ...)`) |
| `FswPipeline` | `native/core/src/adcs/pipeline.rs:178` | The one FSW pipeline: sensor channels (each with its named noise substream + derived cadence), estimator, mode manager, controller, allocator, environment, tick index |
| `FswTickOutput` | `native/core/src/adcs/pipeline.rs:46` | Everything one tick produced: nav state, reference, active mode id, commanded torque, allocation, optional transition record, sensor dropouts, drained estimator update records |
| `AttitudeTruth` | `native/core/src/adcs/estimation/mod.rs:28` | Per-tick (or sub-sample) truth snapshot handed across the truth/FSW seam (q_bi, ω, wheel momenta, r/v km) — FSW never reads raw state offsets |
| `NavigationState` | `native/core/src/adcs/estimation/mod.rs:45` | Estimated t, q_bi, ω, optional gyro bias (`:54`) and optional row-major 6×6 error-state covariance (`:58`, attitude xyz then bias xyz); `None` for `PerfectNav` |
| `EstimatorUpdateRecord` | `native/core/src/adcs/estimation/mod.rs:65` | One measurement-update diagnostic: time, sensor, innovation, innovation-covariance diagonal, NIS, gate outcome |
| `AttitudeEstimator` (trait) | `native/core/src/adcs/estimation/mod.rs:82` | Estimator seam: `name`, `initialize`, `ingest_truth` (default no-op), `propagate_to`, `update`, `navigation_state`, `drain_update_records` (default empty) |
| `PerfectNav` | `native/core/src/adcs/estimation/mod.rs:135` | Explicit debug estimator echoing ingested truth (quaternion normalized on read); ignores measurements; no covariance |
| `Mekf` | `native/core/src/adcs/estimation/mekf.rs:156` | Multiplicative EKF (Lefferts/Markley 6-error-state): gyro-propagated reference quaternion, discrete Q from σ_v/σ_u, star-tracker and vector (sun/magnetometer) updates, Joseph-form covariance, multiplicative reset, chi-square gating, TRIAD or direct-star init |
| `MekfConfig` | `native/core/src/adcs/estimation/mekf.rs:72` | MEKF tuning: σ_v, σ_u, `initial_attitude`, initial attitude/bias sigmas, optional `gate_chi2` (independent of the truth-side `GyroSpec`) |
| `InitialAttitude` | `native/core/src/adcs/estimation/mekf.rs:137` | MEKF initial-attitude source: explicit `Quaternion([f64;4])` or `Triad` |
| `MeasurementKind` | `native/core/src/adcs/sensors/mod.rs:46` | Kind-tagged payload (`GyroRate`, `StarTrackerQuaternion { q_bi, r_att_rad2 }`, `MagnetometerField { b_b_t, b_ref_i_t, sigma_t }`, `SunVector { s_b, s_ref_i, sigma_rad }`, `OrbitState`); consumers match exhaustively — `drives_propagation` (`:85`) routes the gyro |
| `Measurement` | `native/core/src/adcs/sensors/mod.rs:98` | Time-tagged, sensor-named measurement |
| `SensorDropoutRecord` | `native/core/src/adcs/sensors/mod.rs:111` | One scheduled sample a sensor did not produce (time + sensor name), logged by the pipeline |
| `AttitudeSensor` (trait) | `native/core/src/adcs/sensors/mod.rs:126` | Sensor seam: `name`, `sample_rate_hz`, `sample(truth, env, rng)` returns `Option` (`None` = dropout); `true_gyro_bias_rad_s` diagnostic (`:146`, gyro only). Noise ONLY from the supplied `SeededRng`; references ONLY from the supplied `AocsEnvironment` |
| `AocsEnvironment` (trait) | `native/core/src/adcs/sensors/environment.rs:31` | FSW environment facade: `sun_direction_i`, `shadow_factor` (1 = sunlit, 0 = umbra), `b_field_i_t`, all on J2000 inertial axes |
| `NullAocsEnvironment` | `native/core/src/adcs/sensors/environment.rs:51` | Inert environment (no sun, always fully sunlit, no field) — the M4-equivalent default |
| `AnalyticAocsEnvironment` | `native/core/src/adcs/sensors/environment.rs:184` | Analytic M5 environment: fixed inertial sun, shared eclipse shadow geometry (`environment/eclipse`), M2 dipole field (`environment/magnetics`), occulting body at the inertial origin |
| `SunModelSpec` | `native/core/src/adcs/sensors/environment.rs:76` | Fixed analytic sun: inertial direction + distance (km) |
| `EclipseSpec` | `native/core/src/adcs/sensors/environment.rs:110` | Eclipse geometry: `EclipseModel` + occulting-body radius + sun radius (km) |
| `AocsEnvironmentSpec` | `native/core/src/adcs/sensors/environment.rs:142` | Declarative environment spec (optional sun/field/eclipse); all-`None` `Default` builds `NullAocsEnvironment`; an eclipse model requires a sun model |
| `GyroSensor` | `native/core/src/adcs/sensors/gyro.rs:65` | Rate gyro: ARW/RRW noise, random-walk bias, optional scale/misalignment; the only sensor that drives MEKF propagation and the only one sampled at interior sub-tick times; nominal-`dt` noise scaling; 6 draws/sample always |
| `StarTrackerSensor` | `native/core/src/adcs/sensors/star_tracker.rs:39` | Star tracker: small-angle error quaternion in sensor axes, sensor-to-body mounting, sun/earth exclusion + rate-limit dropouts; precomputes the body-frame `r_att_rad2` riding on the measurement |
| `MagnetometerSensor` | `native/core/src/adcs/sensors/magnetometer.rs:35` | Magnetometer: noise + bias + misalignment over the environment field; emits measured body field, FSW reference inertial field, and σ |
| `SunSensor` | `native/core/src/adcs/sensors/sun.rs:32` | Coarse sun sensor: eclipse-aware (shadow < 0.5 blinds), FOV-gated, angular noise; emits measured + reference unit sun direction and σ |
| `OrbitKnowledgeSensor` | `native/core/src/adcs/sensors/orbit.rs:28` | Onboard orbit knowledge (`Truth` or `GpsNoise`), the only translational sensor; fixed name `orbit_knowledge`; M5 MEKF ignores its `OrbitState` |
| `SensorSuiteSpec` | `native/core/src/adcs/sensors/suite.rs:39` | Declarative onboard sensor suite (gyros, star trackers, magnetometers, sun sensors, optional orbit channel); `Default` empty suite is the M4-equivalent behavior |
| `NavTelemetry` | `native/core/src/adcs/simulation/nav_telemetry.rs:22` | Navigation telemetry SoA: one row per control tick (no terminal row); estimate + optional covariance-family channels (empty-equals-absent) + chronological update/dropout records |
| `AttitudeReference` | `native/core/src/adcs/guidance/mod.rs:19` | Commanded reference: q_ri, reference rate (rad/s), reference angular acceleration slot (rad/s², zero in both M4 modes) |
| `GuidanceContext` | `native/core/src/adcs/guidance/mod.rs:32` | Per-tick guidance inputs: time, nav estimate, inertial orbit r (km) / v (km/s) |
| `AttitudeGuidance` (trait) | `native/core/src/adcs/guidance/mod.rs:44` | Guidance mode seam: stable `mode_id` + `reference(ctx)`; fails explicitly on degenerate input, never silently holds identity |
| `InertialHold` | `native/core/src/adcs/guidance/modes.rs:37` | Fixed reference-to-inertial quaternion hold (canonicalized, normalized at construction) |
| `LvlhHold` | `native/core/src/adcs/guidance/modes.rs:80` | LVLH tracking via `rsw_basis_from_rv` (frozen body-axes-equal-RSW-triad convention) |
| `GuidanceModeConfig` | `native/core/src/adcs/guidance/modes.rs:145` | Declarative mode config (`InertialHold { q_ri }`, `LvlhHold`) |
| `GuidanceModeRegistry` | `native/core/src/adcs/guidance/modes.rs:165` | Closed-set registry, compile-checked match with NO wildcard arm |
| `ModeTimelineEntry` | `native/core/src/adcs/guidance/timeline.rs:20` | One timeline entry: activation time + mode config |
| `ModeTimeline` | `native/core/src/adcs/guidance/timeline.rs:29` | Validated chronological timeline; frozen right-continuous lookup matching the ZOH convention |
| `ModeManager` | `native/core/src/adcs/guidance/timeline.rs:79` | Stateful per-tick mode resolution; emits one `ModeTransitionRecord` per mode change (reused from `analysis/adcs` — single home) |
| `ControlInputs` | `native/core/src/adcs/control/mod.rs:20` | Per-tick controller inputs incl. the wheel-momenta plant-feedback slot (consumed by the M6 momentum manager; PD ignores it) |
| `ControllerOutput` | `native/core/src/adcs/control/mod.rs:43` | `BodyTorque` / `Dipole` / `Both` — scaffold-frozen variant set; downstream matches have NO wildcard arm |
| `AttitudeController` (trait) | `native/core/src/adcs/control/mod.rs:58` | Controller seam — THE native extension point: `controller_id`, `control`, `reset` (called on every mode transition) |
| `PdGains` | `native/core/src/adcs/control/pd.rs:18` | Per-axis gains: kp N·m/rad, kd N·m·s/rad; finite and strictly positive |
| `QuaternionFeedbackPd` | `native/core/src/adcs/control/pd.rs:91` | FROZEN control law `τ_i = −kp_i e_i − kd_i (ω − ω_ref)_i` with `e = quat_rotation_vector(quat_error(q_ri, q_bi))`; double-cover safe; memoryless (documented no-op reset) |
| `ControllerConfig` | `native/core/src/adcs/control/registry.rs:11` | Declarative controller config; only `QuaternionFeedbackPd` in M4/M5 |
| `ControllerRegistry` | `native/core/src/adcs/control/registry.rs:27` | Closed-set registry, compile-checked match with NO wildcard arm |
| `WheelAllocatorConfig` | `native/core/src/adcs/allocation/mod.rs:33` | `null_space_unload_per_s` (1/s) — zero disables unloading EXACTLY |
| `AllocationResult` | `native/core/src/adcs/allocation/mod.rs:56` | Commands (frozen seam struct), achieved torque `−A u_clamped` recomputed AFTER clamping, saturation flag, singularity measure `sqrt(det(A Aᵀ))` |
| `TorqueAllocator` (trait) | `native/core/src/adcs/allocation/mod.rs:75` | Allocator seam: `allocator_id` + `allocate(output, wheel_momenta)` |
| `WheelPseudoinverseAllocator` | `native/core/src/adcs/allocation/mod.rs:104` | Precomputed minimum-norm pseudoinverse `A_pinv = Aᵀ(A Aᵀ)⁻¹` + row-space projector; per tick `u = −A_pinv τ − k (I − P) h`, clamped per wheel |

### Public API

| Function / Method | Location | Description |
|--------------------|----------|-------------|
| `AocsSimulationService::simulate` | `native/core/src/adcs/simulation/service.rs:142` | Validate + prepare + run in `run_observed("adcs.simulate", ...)` |
| `AocsSimulationService::prepare` | `native/core/src/adcs/simulation/service.rs:151` | Compile a `Validated` request: concrete attitude-only truth, assembled pipeline (sensor suite + environment + estimator), interior gyro multiplicity, encoded initial flat state |
| `AocsSimulationService::run` | `native/core/src/adcs/simulation/service.rs:255` | Run loop: per tick decode truth sub-samples → `FswPipeline::tick` → record main + nav telemetry → swap held command source → `propagate_segment` over the interior sub-grid → renormalize quaternion; terminal sample re-evaluates the still-active reference |
| `AocsSimulationRequest::default_integrator` | `native/core/src/adcs/simulation/request.rs:84` | Plan-frozen DOP853 defaults (rtol 1e-10, atol 1e-12) mirrored from the M3 tests |
| `AocsSimulationRequest::validate` (`Validatable`) | `native/core/src/adcs/simulation/request.rs:118` | Full request validation (see Validation Rules) |
| `EstimatorConfig::validate` | `native/core/src/adcs/simulation/request.rs:110` | Structural estimator-config validation (delegates to `MekfConfig::validate` for the `Mekf` variant) |
| `FswPipeline::new` | `native/core/src/adcs/pipeline.rs:220` | Assemble the five stages + environment + control_dt + master seed; derives one named noise substream and one cadence per sensor; rejects duplicate names, non-integer rate ratios, and more than one distinct interior multiplicity |
| `FswPipeline::initialize` | `native/core/src/adcs/pipeline.rs:298` | Reset stateful stages at `t_start` (mode manager, controller, estimator, tick index) |
| `FswPipeline::tick` | `native/core/src/adcs/pipeline.rs:329` | One tick in the FROZEN order over the truth sub-samples: interleaved sense/estimate (first gyro drives `propagate_to`, everything else queued for `update`), then guide → control → allocate; resets the controller on mode transitions |
| `FswPipeline::terminal_reference` | `native/core/src/adcs/pipeline.rs:479` | Active guidance reference at the terminal truth time (no sensors sampled, no RNG draws, no transition) so the terminal telemetry reference is time-consistent |
| `FswPipeline::first_gyro_true_bias_rad_s` | `native/core/src/adcs/pipeline.rs:460` | Diagnostic: true simulated gyro bias of the first reporting sensor (6-dof NEES truth; telemetry only) |
| `AttitudeEstimator` methods | `native/core/src/adcs/estimation/mod.rs:84`-`:113` | `name`, `initialize`, `ingest_truth` (default no-op), `propagate_to`, `update`, `navigation_state`, `drain_update_records` (default empty) |
| `PerfectNav::new` | `native/core/src/adcs/estimation/mod.rs:143` | Infallible constructor (house precedent) |
| `Mekf::new` | `native/core/src/adcs/estimation/mekf.rs:182` | Build from a validated `MekfConfig`; seeds q_ref/bias/covariance to the configured prior |
| `Mekf` estimator methods | `native/core/src/adcs/estimation/mekf.rs:344` / `:354` / `:436` / `:523` / `:545` | `initialize`, `propagate_to` (gyro-driven reference + closed-form error-state transition + Farrenkopf Q), `update` (exhaustive kind dispatch: star-tracker/sun/magnetometer with Joseph-form update, gyro/orbit no-ops, TRIAD/direct-star init), `navigation_state`, `drain_update_records` |
| `MekfConfig::validate` | `native/core/src/adcs/estimation/mekf.rs:89` | σ_v/σ_u finite non-negative, σ_att0 positive, σ_bias0 non-negative, `gate_chi2` positive when set, unit initial quaternion |
| `triad_attitude` | `native/core/src/adcs/estimation/triad.rs:35` | Deterministic two-vector attitude (`C_BI = M_i M_bᵀ`, frozen convention); rejects degenerate/near-parallel/non-finite observations |
| `AttitudeSensor::sample` | `native/core/src/adcs/sensors/mod.rs:135` | Sample against truth drawing noise from the seeded substream, references from the environment; `None` = dropout |
| `GyroSensor::new` | `native/core/src/adcs/sensors/gyro.rs:91` | Build from `GyroSpec` (`mission/attitude.rs`); `M` is the full combined scale-plus-misalignment matrix |
| `StarTrackerSensor::new` | `native/core/src/adcs/sensors/star_tracker.rs:59` | Build from `StarTrackerSpec`; precompute `r_att_rad2 = C_bs diag(σ_c², σ_c², σ_r²) C_bsᵀ` |
| `MagnetometerSensor::new` | `native/core/src/adcs/sensors/magnetometer.rs:48` | Build from `MagnetometerSpec` |
| `SunSensor::new` | `native/core/src/adcs/sensors/sun.rs:44` | Build from `SunSensorSpec` |
| `OrbitKnowledgeSensor::new` | `native/core/src/adcs/sensors/orbit.rs:38` | Build from `OrbitKnowledgeSpec` + a sample rate (the suite passes `1 / control_dt_s`) |
| `SensorSuiteSpec::validate` / `is_empty` | `native/core/src/adcs/sensors/suite.rs:67` / `:55` | All specs validate, all gyros share one bitwise-identical rate, names unique across all categories (fixed `orbit_knowledge` name participates); empty-suite predicate |
| `build_sensor_suite` | `native/core/src/adcs/sensors/suite.rs:147` | Lower a suite spec into the boxed sensor list in the FROZEN build order (gyros, star trackers, magnetometers, sun sensors, orbit last) |
| `AocsEnvironmentSpec::validate` | `native/core/src/adcs/sensors/environment.rs:155` | Each configured part validates; an eclipse model requires a sun model |
| `AnalyticAocsEnvironment::new` | `native/core/src/adcs/sensors/environment.rs:207` | Build the analytic environment (re-validates the spec; normalizes the sun direction; builds the dipole field) |
| `build_aocs_environment` | `native/core/src/adcs/sensors/environment.rs:289` | All-`None` spec → `NullAocsEnvironment`; any configured model → `AnalyticAocsEnvironment` |
| `NavTelemetry::validate` | `native/core/src/adcs/simulation/nav_telemetry.rs:56` | Full channels match `times_s`; covariance-family channels all-empty or all-full; update/dropout records chronological |
| `AttitudeGuidance::reference` | `native/core/src/adcs/guidance/mod.rs:52` | Evaluate the mode's attitude reference for a tick context |
| `InertialHold::new` / `LvlhHold::new` | `native/core/src/adcs/guidance/modes.rs:48` / `:85` | Mode constructors (`InertialHold` validates + canonicalizes the quaternion) |
| `GuidanceModeConfig::validate` / `GuidanceModeRegistry::build` | `native/core/src/adcs/guidance/modes.rs:154` / `:173` | Per-variant structural validation; config → boxed mode, NO wildcard arm |
| `ModeTimeline::new` | `native/core/src/adcs/guidance/timeline.rs:38` | Non-empty, finite strictly increasing starts, every mode config validates |
| `ModeManager::new` / `resolve` / `active_mode_id` | `native/core/src/adcs/guidance/timeline.rs:91` / `:114` / `:146` | Prebuild one mode per entry; per-tick resolution emitting a transition record (first activation emits none); errors when the tick precedes the first start (`:118`) |
| `AttitudeController::control` / `reset` | `native/core/src/adcs/control/mod.rs:63` / `:69` | Compute the tick command; reset internal state (pipeline calls it on every mode transition) |
| `PdGains::validate` / `QuaternionFeedbackPd::new` | `native/core/src/adcs/control/pd.rs:28` / `:97` | Every gain finite and strictly positive; PD constructor with validated gains (rejects non-finite nav/reference BEFORE computing, `:114`, `:120`) |
| `ControllerConfig::validate` / `ControllerRegistry::build` | `native/core/src/adcs/control/registry.rs:19` / `:37` | Config validation; config → boxed controller, NO wildcard arm |
| `WheelAllocatorConfig::validate` / `WheelPseudoinverseAllocator::new` | `native/core/src/adcs/allocation/mod.rs:42` / `:124` | `null_space_unload_per_s` finite non-negative; precompute pseudoinverse/projector (≥3 wheels, gramian determinant guard) |
| `TorqueAllocator::allocate` (pseudoinverse impl) | `native/core/src/adcs/allocation/mod.rs:228` | `u = −A_pinv τ − k (I − P) h`, per-wheel symmetric clamp, achieved torque recomputed AFTER clamping; rejects `Dipole`/`Both` until M6 (`:237`) |

### Internal API (crate-private)

| Item | Location | Description |
|------|----------|-------------|
| `AocsTelemetryRecorder` | `native/core/src/adcs/simulation/telemetry.rs:18` | Accumulates per-tick truth + FSW outputs into the frozen SoA contract; wheel channels sample-major flat; recorded wheel torque is the CLAMPED allocated command |
| `AocsTelemetryRecorder::record_tick` / `record_terminal` / `finish` | `native/core/src/adcs/simulation/telemetry.rs:64` / `:109` / `:148` | Per-tick record; terminal sample repeats the held command channels (fresh truth momenta) with a re-evaluated reference; `finish` validates |
| `NavTelemetryRecorder` | `native/core/src/adcs/simulation/nav_telemetry.rs:142` | Per-tick navigation recorder (no terminal row); covariance-family channels are all-or-nothing (first tick fixes the mode, a mixed row is rejected); `finish` validates |
| `NavTelemetryRecorder::new` / `record_tick` / `record_events` / `finish` | `native/core/src/adcs/simulation/nav_telemetry.rs:156` / `:174` / `:217` / `:227` | Size for tick capacity; record one row (optional covariance-family row); append chronological update/dropout records; produce the validated view |
| `NavCovarianceRow` | `native/core/src/adcs/simulation/nav_telemetry.rs:124` | One tick's covariance-family payload (bias estimate, covariance diagonal, true attitude error, NEES) |
| `SensorCadence` | `native/core/src/adcs/pipeline.rs:84` | Derived per-channel cadence: `EverySubSample` (gyro-style) or `EveryDTicks(d)`; due-ness is INDEX arithmetic |
| `classify_cadence` | `native/core/src/adcs/pipeline.rs:105` | Classify one channel's cadence from `sample_rate_hz * control_dt_s`; rejects non-integer ratios and out-of-range multiplicity/divisor |
| `decode_truth` | `native/core/src/adcs/simulation/service.rs:410` | Decode one `AttitudeTruth` from a flat rigid-body row (project-on-read quaternion) plus the reference orbit sampled at `t_s` |
| `build_segment_t_eval` | `native/core/src/adcs/simulation/service.rs:439` | Build a tick's truth-segment `t_eval` on the interior gyro sub-grid (FROZEN multiplicative formula; `m = 1` degenerates to the M4 two-point grid) |
| `record_nav_tick` | `native/core/src/adcs/simulation/service.rs:468` | Record one navigation row: base channels for `PerfectNav`; covariance diagonal + bias + true attitude error + 6-dof NEES (`e6ᵀ P⁻¹ e6` via Cholesky) for estimators with a covariance |
| `HeldCommands` | `native/core/src/adcs/simulation/service.rs:95` | Constant per-segment `ActuatorCommandSource` (one command set for ALL t, no discontinuities) — the exact ZOH; swapped only BETWEEN segments |
| `renormalize_quat_block` | `native/core/src/adcs/simulation/service.rs:540` | Segment-handoff quaternion renormalization (mirror of `renormalize_rigid_body_handoff` in `dynamics/propagation/service.rs`) |
| `RigidBodyDynamics::set_command_source` | `native/core/src/dynamics/attitude/rigid_body.rs:295` | Closed-loop seam: swap the held command source BETWEEN segments; the exclusive `&mut self` borrow statically forbids a swap during an in-flight `propagate_segment` |
| `build_attitude_only_rigid_body` | `native/core/src/dynamics/attitude/composition.rs:169` | Concrete-typed attitude-only constructor consumed by the simulation service (which needs `set_command_source`) |

## Validation Rules

`AocsSimulationRequest::validate`
(`native/core/src/adcs/simulation/request.rs:118`):

- `rigid_body.validate()` runs first (layout/suite wheel-count agreement,
  gimbal freeze, reference-orbit pairing — see [attitude.md](attitude.md))
- **M6 gate — coupled layout**: `rigid_body.layout` must NOT be coupled
  (`native/core/src/adcs/simulation/request.rs:124`)
- `rigid_body.actuators` must declare a reaction-wheel suite with at least
  3 wheels (three-axis control)
  (`native/core/src/adcs/simulation/request.rs:131`, `:139`)
- **M6 gate — MTQ/RCS**: the suite must carry no magnetorquers and no RCS
  (`native/core/src/adcs/simulation/request.rs:146`)
- **M6 gate — Srp torque**: `rigid_body.torques` must not contain the `Srp`
  variant (needs a resolved environment)
  (`native/core/src/adcs/simulation/request.rs:153`)
- `q0_bi` finite and unit-norm within `1e-9` (`UNIT_QUAT_TOL`,
  `native/core/src/adcs/simulation/request.rs:29`, `:165`, `:170`);
  `omega0_b_rad_s` finite (`:177`)
- `wheel_momenta0_nms` length equals the layout wheel count; entries finite;
  each entry within its wheel's `max_momentum_nms` (a wheel saturated from
  tick 0 would make telemetry diverge from truth)
  (`native/core/src/adcs/simulation/request.rs:184`, `:191`, `:208`)
- `t_start_s` finite; `control_dt_s` positive finite (`:221`, `:222`)
- `tick_count` in `[1, MAX_ZOH_COMMAND_TICKS = 250_000]`
  (`native/core/src/adcs/simulation/request.rs:224`, `:229`)
- `control_dt_s` must stay above the f64 time-grid resolution across the
  whole run (4-ulp margin; overflowing grids named explicitly)
  (`native/core/src/adcs/simulation/request.rs:247`-`:267`)
- guidance timeline first start must be at or before `t_start_s`
  (`native/core/src/adcs/simulation/request.rs:269`)
- estimator, sensor-suite, and environment configs validate
  (`native/core/src/adcs/simulation/request.rs:279`-`:281`)
- **M5 sensor cadence** (FROZEN cadence model, mirrored by the FSW pipeline's
  `classify_cadence`): every gyro rate is an integer multiple `m` in
  `1..=100` of the control rate (rejected otherwise / above the multiplicity
  cap), and every non-gyro sensor rate divides the control rate with an
  integer divisor `d` in `1..=1_000_000` (rejected otherwise / above the cap)
  (`native/core/src/adcs/simulation/request.rs:294`, `:305`, `:337`, `:347`)
- **M5 sensor/environment pairing**: a magnetometer requires
  `environment.magnetic_field`; a sun sensor requires `environment.sun`
  (`native/core/src/adcs/simulation/request.rs:359`, `:367`)
- **M5 MEKF wiring**: `EstimatorConfig::Mekf` requires at least one gyro
  (`:377`); `InitialAttitude::Triad` requires same-tick vector sources at
  tick 0 — either a divisor-1 star tracker or BOTH a divisor-1 sun sensor
  and a divisor-1 magnetometer (with their environment references)
  (`native/core/src/adcs/simulation/request.rs:384`-`:421`)
- controller/allocator configs validate; the null-space unload gain must
  satisfy `k · control_dt_s < 2` (discrete stability of the per-tick
  `(1 − k·dt) h` update); integrator tolerances/steps validate
  (`native/core/src/adcs/simulation/request.rs:424`-`:451`)

Component-level rules:

- `MekfConfig::validate`: σ_v/σ_u finite non-negative, σ_att0 finite
  positive, σ_bias0 finite non-negative, `gate_chi2` finite positive when
  set, unit initial quaternion within `1e-9`
  (`native/core/src/adcs/estimation/mekf.rs:89`)
- `Mekf::propagate_to` rejects non-finite or backward `t_s`; `update`
  dispatches exhaustively (no wildcard) and reports an SPD failure of the
  innovation covariance; `navigation_state` errors before initialization,
  naming TRIAD (`native/core/src/adcs/estimation/mekf.rs:354`, `:436`,
  `:523`)
- `triad_attitude` rejects observation norms below `1e-12`, near-parallel
  pairs (cross norm below `1e-9`), and non-finite inputs
  (`native/core/src/adcs/estimation/triad.rs:35`)
- `SensorSuiteSpec::validate`: every spec validates; all gyros share ONE
  bitwise-identical sample rate; sensor names are unique across all
  categories (the fixed `orbit_knowledge` name participates)
  (`native/core/src/adcs/sensors/suite.rs:67`, `:88`, `:126`)
- `AocsEnvironmentSpec::validate`: each configured part validates and an
  eclipse model requires a sun model
  (`native/core/src/adcs/sensors/environment.rs:155`, `:164`)
- `FswPipeline::new`: sensor names must be unique (per-sensor substreams);
  rate ratios must be integer multiplicities/divisors; at most ONE distinct
  interior multiplicity across gyro-cadenced channels
  (`native/core/src/adcs/pipeline.rs:220`); `tick` rejects an empty or
  non-strictly-increasing truth sub-sample list
  (`native/core/src/adcs/pipeline.rs:329`)
- `NavTelemetry::validate`: full channels match `times_s`; the
  covariance-family channels are ALL empty or ALL times-length; update and
  dropout records are chronological
  (`native/core/src/adcs/simulation/nav_telemetry.rs:56`)
- `ModeTimeline::new`: non-empty; finite, strictly increasing start times;
  every mode config validates
  (`native/core/src/adcs/guidance/timeline.rs:38`)
- `InertialHold` / `GuidanceModeConfig::InertialHold`: finite unit
  quaternion within `1e-9` (`native/core/src/adcs/guidance/modes.rs:17`)
- LVLH guidance rejects degenerate geometry BEFORE evaluating the basis
  (non-finite r/v, `|r| <= 1e-6 km`, `|r × v| <= 1e-12 km²/s`)
  (`native/core/src/adcs/guidance/modes.rs:99`-`:116`)
- `PdGains`: every gain finite and strictly positive
  (`native/core/src/adcs/control/pd.rs:28`); the PD rejects non-finite
  nav/reference components BEFORE computing
  (`native/core/src/adcs/control/pd.rs:114`, `:120`)
- `WheelAllocatorConfig`: `null_space_unload_per_s` finite, `>= 0`
  (`native/core/src/adcs/allocation/mod.rs:42`)
- `WheelPseudoinverseAllocator::new`: at least 3 wheels; spin axes must span
  three axes (`det(A Aᵀ) > MIN_WHEEL_GRAMIAN_DET = 1e-10`, NaN-checked;
  `native/core/src/adcs/allocation/mod.rs:29`, `:124`)
- **M6 gate — dipole allocation**: the wheel allocator rejects
  `ControllerOutput::Dipole` / `Both` (`native/core/src/adcs/allocation/mod.rs:237`);
  the pipeline's exhaustive match keeps the placeholder torque out of
  telemetry (`native/core/src/adcs/pipeline.rs:436`)
- `PerfectNav::navigation_state` errors before any truth is ingested and on
  a degenerate truth quaternion
  (`native/core/src/adcs/estimation/mod.rs:190`)
- `AocsTelemetryRecorder`: per-wheel channel lengths must match the wheel
  count; terminal recording requires at least one tick; the finished view
  must validate (`native/core/src/adcs/simulation/telemetry.rs:53`, `:120`,
  `:164`)

## Cross-References

- Rigid-body truth dynamics, actuator suites, `ActuatorCommands` /
  right-continuous ZOH, and the command seams
  (`RigidBodyDynamics::set_command_source`,
  `build_attitude_only_rigid_body`): [attitude.md](attitude.md)
- Frozen telemetry contract (`AdcsTelemetryView`, `ModeTransitionRecord`)
  and the pointing/agility/budget metrics consuming it:
  [adcs-analysis.md](adcs-analysis.md)
- Quaternion home (`math/numerics/quaternion.rs`) and seeded RNG substreams
  (`math/rng.rs`, per-sensor `adcs.sensors.<name>` streams): the M0 tables in
  [attitude.md](attitude.md); hardware + sensor specs
  (`GyroSpec`, `StarTrackerSpec`, `MagnetometerSpec`, `SunSensorSpec`,
  `OrbitKnowledgeSpec`, `ReactionWheelSpec`, `MassProperties`):
  `native/core/src/mission/attitude.rs`
- AOCS environment facade inputs: the M2 tilted dipole magnetic field
  (`native/core/src/environment/magnetics/`) and the shared eclipse shadow
  functions (`native/core/src/environment/eclipse/`): [attitude.md](attitude.md)
  (M2 tables), [environment.md](environment.md)
- Truth segments run through `propagate_segment` and the integrator stack:
  [dynamics.md](dynamics.md), [propagation.md](propagation.md)
- Plan: ADCS/RPO master plan milestones M4 (closed loop with perfect
  navigation) and M5 (sensor models + MEKF). Next: M6 adds coupled 6DOF
  truth, CMG/MTQ/RCS allocation, the momentum manager, and the remaining
  guidance modes behind the same pipeline
- Validation coverage: `validation/VALIDATION_MATRIX.md`, sections
  "Closed-Loop ADCS with Perfect Navigation (M4) Native Cases" and
  "Sensors + MEKF (M5) Native Cases"; public-API integration tests
  `native/core/tests/adcs_closed_loop_m4.rs`,
  `adcs_sensors_gyro_m5.rs`, `adcs_sensors_vector_m5.rs`,
  `adcs_mekf_m5.rs`, `adcs_closed_loop_m5.rs`,
  `adcs_closed_loop_m5_montecarlo.rs`
