# Leibniz ADCS Baselines (M12)

Frozen Leibniz-side baseline trajectories for the two documented attitude
scenarios. External comparison tools (Basilisk, NASA-42) cannot run in the
Leibniz CI environment, so these artifacts freeze the Leibniz results with
exact reproduction configs; the external cross-comparison is a **pending**
follow-up (see "Pending external comparison" below).

Guarded by `native/core/tests/validation_baselines_adcs_m12.rs`
(tests `detumble_bdot_baseline_matches_stored_artifact`,
`gg_capture_libration_baseline_matches_stored_artifact`,
`baseline_artifacts_are_well_formed`).

## Regeneration

```
LEIBNIZ_WRITE_BASELINES=1 cargo test -p native-core --test validation_baselines_adcs_m12
```

Without the env var the tests parse the stored CSVs and compare them against
a fresh run within **1e-9** absolute per quaternion component, per omega
component (rad/s), per time (s), and per pitch angle (rad).

**K8 re-freeze (kernel unification), stamp `2026-07-08`**: the scenarios
were re-derived through the unified kernel (single lane dynamics writer,
Integrate-last phase order). Acceptance evidence for the re-frozen
`detumble_bdot.csv`, in order of strength: (1) PRIMARY — before
regeneration, regression mode passed 15/15 against the pre-K0 artifacts
(stamp `2026-07-03`) at the frozen `1e-9` tolerances, and the fresh
unified-kernel data differed from the previous CSV only at ULP level —
max-abs per-column delta `3.0e-12` on the quaternion columns, `2.9e-14`
rad/s on the omega columns, exactly `0` on the time column (recorded in
`validation/VALIDATION_MATRIX.md`, "K8 re-validation"); (2) SECONDARY —
the re-frozen artifact also satisfies the stored-artifact physics gates
(`detumble_baseline_artifact_satisfies_energy_decay_physics`: unit
quaternions, ≥99.9% kinetic-energy dissipation, window-wise
non-divergence, final-rate bound), loose property checks that provide a
sanity floor, not a replay oracle. The closed-loop detumble has no
closed-form oracle, so the pre-regeneration regression pass is what
legitimizes the new freeze. `gg_capture_libration.csv` data rows were
byte-identical; only its header carries the suite's shared restamp. All
regression tolerances are unchanged.

## Conventions (frozen)

- **Quaternion**: scalar-first Hamilton `[qw, qx, qy, qz]`, body-to-inertial
  (`v_I = C_BI(q) v_B`); single home `native/core/src/math/numerics/quaternion.rs`.
- **Units**: translational km, km/s; rotational SI (rad, rad/s, N*m, N*m*s,
  kg*m^2, A*m^2, tesla). Times are seconds.
- **CSV format**: `#`-prefixed header comment lines, then comma-separated
  data rows written with Rust `{:.17e}` formatting (18 significant digits,
  exact f64 round-trip).

## Determinism / seed

Scenario A is a closed-loop ADCS component run, now executed through the
unified spacecraft simulation path, with master seed **42**; all RNG
substreams derive from it via the seeded substream scheme in
`native/core/src/math/rng.rs` (with `PerfectNav` and the default empty
sensor suite no random draws affect the trajectory). Scenario B is fully
deterministic open-loop propagation (no RNG). Same-environment reruns are
**bit-identical** (the M4/M6 replay invariant), so any regression-gate
failure signals a real behavior change, not noise.

## Cross-platform caveat

Bit-identical replay holds for same-binary/same-platform reruns. Across
platforms/toolchains, libm `sin`/`cos`/`pow` implementations may differ in
the last ulp; the 1e-9 regression tolerances absorb those differences.

## Why the dipole field, not IGRF

Scenario A deliberately uses the tilted-dipole magnetic field model
(`MagneticFieldConfig::Dipole`, 3 published Gauss coefficients), NOT full
IGRF: a 3-coefficient dipole is trivially reproducible in Basilisk and
NASA-42, whereas full-IGRF results depend on the coefficient-set revision
and interpolation details of each tool. This also makes the package
independent of the Leibniz IGRF work (`igrf_field_m12`). Scenario B uses no
magnetic field at all.

Exact dipole model (see `native/core/src/environment/magnetics/dipole.rs`):
IGRF-14 degree-1 coefficients at epoch 2025.0 — g10 = -29350.0 nT,
g11 = -1410.3 nT, h11 = 4545.5 nT (with `epoch_decimal_year = 2025.0` the
secular-variation terms are exactly zero); magnetic reference radius
a = 6371.2 km; exact cartesian degree-1 form
`B = (a/r)^3 (3 (m . r_hat) r_hat - m)` with ECEF dipole vector
`m = [g11, h11, g10]`; J2000-to-ECEF rotation is a plain z-rotation
`R3(gmst0_rad + 7.2921150e-5 * t_s)` with `gmst0_rad = 0.0` (GMST-only, no
precession/nutation/polar motion); output tesla.

---

## Scenario A — `detumble_bdot.csv`

Closed-loop B-dot magnetic detumble, driven as an ADCS component run under
the unified simulation architecture. Exactly the M6 milestone detumble
scenario (`native/core/tests/adcs_closed_loop_m6.rs`) **plus one delta**: a
gravity-gradient truth torque so the environment is physically complete for
external comparison.

| Item | Frozen value |
| --- | --- |
| Truth layout | attitude-only, `RigidBodyLayout::new(false, false, 3, 0)` — `[q(4), omega(3), h_wheels(3)]` |
| Inertia (kg*m^2) | diag `[10.0, 10.0, 8.0]`, CoM offset zero |
| Truth torques | gravity gradient, mu = 398600.4418 km^3/s^2 |
| Reference orbit | Kepler, mu = 398600.4418 km^3/s^2, r0 = [7000, 0, 0] km, v0 = [0, v cos i, v sin i] km/s with v = sqrt(mu/7000), i = 55 deg |
| Reaction wheels | 3 orthogonal (`rw-0` x, `rw-1` y, `rw-2` z), max torque 0.2 N*m, max momentum 50.0 N*m*s, rotor inertia 0.05 kg*m^2, all idle (never commanded by B-dot) |
| Magnetorquers | 3 orthogonal (`mtq-0` x, `mtq-1` y, `mtq-2` z), max dipole 30.0 A*m^2 |
| Magnetic field | dipole, epoch_decimal_year = 2025.0, gmst0_rad = 0.0 (truth suite AND FSW environment carry the same config) |
| Initial attitude | q0 = identity `[1, 0, 0, 0]` |
| Initial rate | omega0 = 0.087266/sqrt(3) rad/s on each body axis (5 deg/s total) |
| Initial wheel momenta | `[0, 0, 0]` N*m*s |
| Time base | t_start = 0 s, control_dt = 5.0 s, tick_count = 3300 (t_final = 16500 s) |
| Estimator | PerfectNav |
| Sensors | `SensorSuiteSpec::default()` (none) |
| Guidance | single timeline entry: start_s = 0.0, mode = Detumble |
| Controller | B-dot, gain = 8.0e6 A*m^2*s/T, derivative low-pass filter time constant = 20.0 s |
| Allocator | wheel allocator, null_space_unload_per_s = 0.0 |
| Integrator | `AocsComponentRunRequest::default_integrator()` (DOP853, rtol 1e-10, atol 1e-12) |
| Slew / CMG / momentum manager / coupled | all None |
| Seed | 42 |

**Columns**: `t_s, qw, qx, qy, qz, wx_rad_s, wy_rad_s, wz_rad_s`
(`q_true_bi`, `omega_true_b_rad_s`). **Sampling**: every 10th telemetry
sample plus the final sample (331 rows; the telemetry grid is 3301 samples
at 5 s).

**Native sanity gates** (asserted alongside the regression): min |omega|
over the final 400 ticks at most 2.0e-3 rad/s (the M6 0.1 deg/s bound
relaxed for the added gravity-gradient torque), and successive 200-tick
window maxima of |omega| never exceed 1.05x the previous window
(non-divergence).

## Scenario B — `gg_capture_libration.csv`

Open-loop gravity-gradient capture/libration of a GG-stable spacecraft,
driven through the public `PropagationService::propagate` API with a
rigid-body spec, no actuators, no FSW.

**Layout note (documented deviation)**: `PropagationRequest` rejects
attitude-only rigid-body layouts at the public service boundary, so this
scenario uses the coupled actuator-free layout
`RigidBodyLayout::new(true, false, 0, 0)` — `[r(3), v(3), q(4), omega(3)]`,
dim 13. The two-body base propagates the exactly circular orbit and the
gravity-gradient torque samples the live propagated position; for this
circular orbit that is physically equivalent to the attitude-only
reference-orbit formulation.

**Two gravitational parameters** (external reproducers take note): the
coupled two-body base resolves Earth's mu from the Leibniz body catalog,
**mu_orbit = 398600.435507 km^3/s^2** (initial circular speed and the LVLH
reference rate use this value bit-for-bit), while the gravity-gradient
torque coefficient stays at the frozen nominal
**mu_gg = 398600.4418 km^3/s^2**. The 1.6e-8 relative difference is orders
of magnitude below every gate here; an external tool using a single mu of
either value will match well within the acceptance target.

| Item | Frozen value |
| --- | --- |
| Truth layout | coupled actuator-free, `RigidBodyLayout::new(true, false, 0, 0)` — `[r(3), v(3), q(4), omega(3)]` |
| Inertia (kg*m^2) | diag `[120.0, 100.0, 80.0]` (body x along-track, body y negative orbit normal, body z nadir), CoM offset zero |
| Truth torques | gravity gradient, mu_gg = 398600.4418 km^3/s^2 |
| Orbit | two-body Earth (catalog mu_orbit = 398600.435507 km^3/s^2), J2000, r0 = [7000, 0, 0] km, v0 = [0, vc, 0] km/s with vc = sqrt(mu_orbit/7000) (equatorial, exactly circular; period about 5828.5 s) |
| LVLH reference rate | n = sqrt(mu_orbit/7000^3) ~ 1.0780e-3 rad/s |
| Initial attitude | q0 = quat_mul(q_lvlh, quat_from_axis_angle([0, 1, 0], 0.034906585039886591)) — LVLH-aligned composed with a 2 deg pitch offset. q_lvlh = quat_from_dcm(C_BI) with C_BI columns (images of body axes in inertial) x_b = (0, 1, 0), y_b = (0, 0, -1), z_b = (-1, 0, 0) |
| Initial rate | omega0_b = [0, -n, 0] rad/s (LVLH-tracking) |
| Epoch / frame | `TimeTag::EphemerisTime(0.0)`, `FrameSpec::physical("J2000")` |
| Sample grid | t = 0, 30, 60, ..., 17490 s (584 points, about 3 orbits) |
| Integrator | DOP853, rtol 1e-10, atol 1e-12 |
| Spacecraft physical properties | mass 500 kg, area 10 m^2, cd 2.2, cr 1.2 — inert placeholders (no drag/SRP/mass state in this run) |
| SPICE | identity mock backend (`pxform`/`sxform` identity, `spkezr` zeros); the run never consults real ephemerides |

**Columns**: `t_s, qw, qx, qy, qz, wx_rad_s, wy_rad_s, wz_rad_s, pitch_rad`
(every sample). The pitch libration angle is computed per sample as: orbit
angle ph = n t; analytic LVLH reference DCM columns
x_b = (-sin ph, cos ph, 0), y_b = (0, 0, -1), z_b = (-cos ph, -sin ph, 0);
q_ref = quat_from_dcm; dq = quat_error(q_ref, q_sample);
pitch = quat_rotation_vector(dq)[1].

**Native physics oracle** (asserted alongside the regression): the measured
pitch-libration angular frequency (linearly interpolated zero crossings,
averaged half-periods) matches the analytic
`n*sqrt(3*(120-80)/100) = n*sqrt(1.2)` within relative 1e-3; max |pitch| at
most 0.040 rad; max |pitch| within each successive libration-period window
at least 0.030 rad (undamped capture libration, no decay/divergence);
roll/yaw rotation-vector components stay below 1e-3 rad at every sample
(planar pitch decoupling).

**Independent pendulum oracle**
(`gg_baseline_pitch_matches_independent_pendulum_oracle`): the STORED pitch
column is additionally verified against a from-scratch fixed-step RK4
integration of the nonlinear planar gravity-gradient pendulum equation
`theta'' = -3 (mu_t / R^3) ((Ix - Iz) / Iy) sin(theta) cos(theta)`
(`mu_t = 398600.4418`; the catalog orbit mu never enters the LVLH-relative
dynamics, and the initial relative pitch rate is exactly zero) within 1e-9
rad per sample — sharing no code with the production attitude dynamics, so
the artifact is not self-referential even before the external comparison
runs.

**Stored-artifact physics gates**
(`detumble_baseline_artifact_satisfies_energy_decay_physics`): the frozen
scenario-A CSV itself must show unit quaternions (1e-9), at least 99.9
percent kinetic-energy dissipation end-to-end, window-wise non-divergence
(1.05x), and a final rate at most 2.0e-3 rad/s. The closed-loop detumble
has no closed-form oracle; it remains the scenario most dependent on the
pending external comparison below.

---

## Pending external comparison

The external half of the M12 validation is pending and tracked by the
master plan:

- **Basilisk** (AVS Lab): scenario A against `mtbMomentumManagement` /
  B-dot-style MTQ control with `simpleNav`, `magneticFieldCenteredDipole`,
  and `reactionWheelStateEffector` (idle); scenario B against
  `gravityGradientEffector` on a point-mass Earth orbit.
- **NASA-42**: equivalent dipole-field detumble and gravity-gradient
  libration cases.

**Acceptance target** (per the master plan): attitude divergence below
**0.5 deg per orbit** between Leibniz and the external tool under the
identical frozen configs above.
