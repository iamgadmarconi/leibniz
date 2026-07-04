# Leibniz RPO Baselines (M12)

Frozen Leibniz-side baseline for the two-spacecraft LVLH relative-state
scenario, stored with the exact reproduction configuration for a future
Orekit cross-check (Orekit cannot run in this environment; the cross-check
is a pending external step, see "Pending Orekit acceptance targets" below).

Guarded by `native/core/tests/validation_baselines_rpo_m12.rs`.

## Artifact

- `lvlh_relative_state.csv` — per-grid-sample LVLH relative state of the
  chaser with respect to the target. Hash-prefixed (`#`) header comments
  record the scenario id, generation date, column list, and frame/units
  note; data rows are comma-separated with values formatted `{:.17e}`
  (18 significant digits, exact `f64` round-trip).

Columns (in order):

| Column | Meaning | Units |
|---|---|---|
| `t_s` | Grid time, ET seconds relative to the scenario epoch | s |
| `x_km`, `y_km`, `z_km` | `position_lvlh_km` — chaser position relative to the target in target LVLH (R, S, W) | km |
| `vx_km_s`, `vy_km_s`, `vz_km_s` | `velocity_lvlh_km_s` — chaser velocity relative to the target in target LVLH (R, S, W) | km/s |
| `range_km` | Chaser–target range | km |
| `range_rate_km_s` | Range rate, positive opening | km/s |

## Frozen reproduction configuration

| Item | Value |
|---|---|
| Dynamics | Earth two-body, no perturbations |
| Gravitational parameter | mu = 398600.4418 km^3/s^2 (exact; note this deliberately differs from the default Leibniz body-catalog value 398600.435507 — the test registers a custom Earth) |
| Inertial frame | J2000 |
| Scenario epoch | ET 0.0 s (all times relative to epoch) |
| Target r0 | [7000.0, 0.0, 0.0] km |
| Target v0 | [0.0, vc, 0.0] km/s, vc = sqrt(mu / 7000.0) computed at run time (never hardcoded as a decimal) |
| Chaser r0 | [7000.1, -0.5, 0.02] km |
| Chaser v0 | [0.0002, vc, 0.00005] km/s |
| LVLH offsets at t0 | radial +0.1 km, along-track -0.5 km, cross-track +0.02 km (the t0 RSW basis is axis-aligned by construction) |
| Propagation | Both spacecraft propagated INDEPENDENTLY through the public `PropagationService` (full nonlinear two-body) |
| Integrator | DOP853, rtol = 1e-12, atol = 1e-14 |
| Output grid | t = 0, 60, 120, ..., 11640 s (195 points; step 60 s; just under two orbital periods, T = 2 pi sqrt(7000^3 / mu) ~ 5828.5 s) |
| Relative state | `RelativeState::compute_translational(target_r, target_v, chaser_r, chaser_v)` (`native_core::dynamics::rpo::RelativeState`) at every grid time |

## LVLH / RSW frame definition (frozen)

Target-centered RSW (equivalently LVLH here), built from the target's
inertial position `r` and velocity `v`:

- **R** (x): radial unit vector, `r / |r|`.
- **W** (z): orbit normal, `(r x v) / |r x v|`.
- **S** (y): along-track, `W x R`, completing the right-handed triad.

The rows of `C_LI` are R, S, W expressed in inertial coordinates, so
`u_lvlh = C_LI * u_inertial`. The relative velocity uses the exact
transport-theorem frame rate for two-body motion,
`omega_I = (r x v) / |r|^2 = h / r^2` (NOT a finite-differenced rotation
rate):

```
p_lvlh = C_LI (r_c - r_t)
v_lvlh = C_LI ((v_c - v_t) - omega_I x (r_c - r_t))
```

Units: translational km and km/s throughout; times are ET seconds relative
to the scenario epoch.

## Pending Orekit acceptance targets

The external cross-check (master plan M12 row) recreates the identical
two-spacecraft scenario in Orekit (Keplerian propagation, same mu, same
initial states, same grid, LVLH/RSW frame per the definition above) and
compares against this artifact. Acceptance targets:

- relative position RSS below 1e-5 km at every grid point, and
- relative velocity RSS below 1e-8 km/s at every grid point.

## Regeneration

```
LEIBNIZ_WRITE_BASELINES=1 cargo test -p native-core --test validation_baselines_rpo_m12
```

This rewrites `lvlh_relative_state.csv` in place (creating the directory if
needed) and passes; without the environment variable the test parses the
stored artifact and compares a fresh run against it (per row: time within
1e-9 s, LVLH position components within 1e-9 km, velocity components within
1e-12 km/s, range within 1e-9 km, range rate within 1e-12 km/s). The
`# generated:` header stamp is a FROZEN constant (matching the sibling ADCS
suite), so regeneration on unchanged physics rewrites the file
byte-identically (guarded by `artifact_header_is_frozen_and_byte_stable`).

## Independent Kepler f-and-g oracle

Until the external Orekit half runs, the stored artifact is additionally
gated by `lvlh_baseline_matches_independent_kepler_fg_oracle`: both
spacecraft are re-propagated analytically with the universal-variable
Kepler solution (Newton on the universal anomaly, Stumpff functions,
Lagrange f-and-g coefficients with the `f gdot - fdot g = 1` identity
checked), and the relative state is rebuilt with an independent RSW basis
and the exact transport rate `h / r^2`. The stored rows must agree within
1e-7 km per position component and 1e-10 km/s per velocity component at
every grid point (observed agreement is about 5e-10 km / 3e-13 km/s). The
oracle shares no code with `PropagationService` or `RelativeState`, so the
artifact is not self-referential even before the external comparison runs.

## Cross-platform tolerance caveat

The baseline is bit-deterministic within one platform/toolchain (no RNG in
the path; guarded by `lvlh_baseline_run_is_deterministic`), but adaptive
DOP853 step selection is sensitive to floating-point details, so exact bits
may differ across architectures, operating systems, or compiler versions.
The stored artifact was generated on the date recorded in the frozen header
stamp (macOS/aarch64, rust nightly); the comparison tolerances above (1e-9 km position,
1e-12 km/s velocity) absorb expected cross-platform drift for this
two-orbit, tight-tolerance scenario. If a legitimate toolchain change moves
results beyond these tolerances, regenerate the artifact with the command
above and re-run the pending Orekit cross-check before freezing the new
values.
