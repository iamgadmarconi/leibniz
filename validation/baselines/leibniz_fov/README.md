# Leibniz Payload FOV Access-Window Baseline (M12)

Frozen Leibniz-side baseline for the payload field-of-view access-window
scenario, stored with the exact reproduction configuration for a future
Orekit `FieldOfViewDetector` cross-check (Orekit cannot run in this
environment; the cross-check is a pending external step, see "Pending Orekit
acceptance targets" below). Together with
`validation/baselines/leibniz_rpo/lvlh_relative_state.csv` this completes
the master-plan M12 deliverable "Orekit two-spacecraft LVLH +
FieldOfViewDetector baselines".

Guarded by `native/core/tests/validation_baselines_fov_m12.rs`, which also
carries an INDEPENDENT closed-form oracle: every stored window edge is
verified against the analytic cone-crossing quadratic (the M11 window-edge
closed form), so the artifact is not merely self-referential.

## Artifact

- `fov_access_windows.csv` — access windows of a fixed inertial target
  inside the payload's circular FOV, for the geometric (commanded attitude)
  and achieved (true attitude) tiers of
  `analysis::adcs::compute_achieved_access`. Hash-prefixed (`#`) header
  comments record the scenario id, frozen generation stamp, column list,
  and tier semantics; data rows are comma-separated, formatted `{:.17e}`.

Columns (in order):

| Column | Meaning | Units |
|---|---|---|
| `tier` | 0 = geometric (commanded exact-nadir channel), 1 = achieved (true tilted channel) | - |
| `window_index` | Window ordinal within the tier, ordered by start time; EVEN indices are overhead passes, ODD indices are antipodal through-Earth cone crossings | - |
| `start_s` | Window opening, ET seconds relative to the scenario epoch | s |
| `end_s` | Window closing | s |
| `duration_s` | `end_s - start_s` | s |

## Frozen reproduction configuration

| Item | Value |
|---|---|
| Dynamics | Earth two-body, no perturbations |
| Gravitational parameter | mu = 398600.4418 km^3/s^2 (exact) |
| Inertial frame | J2000; scenario epoch ET 0.0 s |
| Orbit | Circular equatorial, R = 7000 km, `r(t) = R [cos(n t + phi0), sin(n t + phi0), 0]`, `n = sqrt(mu / R^3)`, `phi0 = -pi/2` (overhead pass at t = T/4) |
| Target | Fixed INERTIAL point [6378, 0, 0] km (zero velocity; a non-rotating Earth surface point — in Orekit use a static `PVCoordinatesProvider`, NOT a rotating-Earth `TopocentricFrame`) |
| Payload | Boresight body +x, circular FOV half-angle gamma = 0.35 rad |
| Commanded attitude (geometric tier) | Exact nadir: boresight image `-r_hat(t)`, body y = inertial z (orbit normal), telemetry on a uniform 1 s grid over [0, 2T] |
| True attitude (achieved tier) | Nadir composed with a CONSTANT out-of-plane tilt of beta = 5 deg (0.087266462599716474 rad) about body z, so the boresight image is `cos(beta) (-r_hat) + sin(beta) z_hat` |
| Occultation | NONE — the constraint is pure cone geometry; the boresight "sees" the target through the Earth on the antipodal arcs (odd window indices). Configure the external tool WITHOUT Earth-occultation/visibility screening. |
| Assessment | `compute_achieved_access` over span (0, 2T), coarse sample step 30 s, Brent tolerance 1e-6 s |
| Windows per tier | 4: overhead passes near t = T/4 and 5T/4 (index 0, 2), antipodal crossings near t = 3T/4 and 7T/4 (index 1, 3) |

## Closed-form oracle (frozen)

With `c = cos(n t + phi0)` the in-plane nadir-to-target angle satisfies
`cos theta = (R - p c) / sqrt(R^2 + p^2 - 2 R p c)` (p = 6378). Setting
`theta = gamma_eff` gives the quadratic
`p^2 c^2 - 2 R p (1 - K) c + R^2 (1 - K) - K p^2 = 0`, `K = cos^2 gamma_eff`.
The root near +1 bounds the overhead windows (half-width `acos(c)/n` around
the overhead epochs); the root near -1 bounds the antipodal windows
(half-width `(pi - acos(c))/n`). The geometric tier uses
`gamma_eff = gamma`; the constant out-of-plane tilt shrinks the achieved
tier to `gamma_eff = delta = acos(cos gamma / cos beta)`.

## Pending Orekit acceptance targets

The external cross-check (master plan M12 row, FieldOfViewDetector half)
recreates the identical scenario in Orekit — Keplerian propagation with the
same mu and initial state, a nadir-pointing (plus constant body tilt for the
achieved tier) attitude provider, a circular `FieldOfView` of half-angle
0.35 rad about the body +x axis, a static inertial target, and NO
visibility/occultation screening — and compares every detected
entry/exit epoch against this artifact. Acceptance target:

- every window edge agrees within 0.01 s (pure two-body cone-crossing
  geometry; both tools resolve edges to root-finder tolerance).

## Regeneration

```
LEIBNIZ_WRITE_BASELINES=1 cargo test -p native-core --test validation_baselines_fov_m12
```

This rewrites `fov_access_windows.csv` in place (byte-identically when the
physics is unchanged — the generation stamp is a frozen constant); without
the environment variable the test compares a fresh run against the stored
artifact (edges within 1e-6 s, matching the Brent tolerance) and checks the
independent closed-form oracle (edges within 1e-3 s).

**K8 re-freeze (kernel unification), stamp `2026-07-08`**: the artifact was
re-frozen with a ULP-level, oracle-verified delta — max-abs per-column delta
`1.9e-12` s on the window edge/duration columns, exactly `0` on tier/index —
accepted via the independent closed-form cone-crossing oracle
(`fov_baseline_edges_match_closed_form_oracle`), never by comparison
against the previous CSV. All regression tolerances are unchanged.

**Attribution of the K8 delta**: the delta is same-source environmental
drift, NOT an effect of the unified kernel. This scenario never executes a
lane dynamics component or any simulation-kernel code — the telemetry is
synthesized analytically inside the test, the observer is the closed-form
Kepler `ReferenceOrbitProvider`, and the whole computation chain
(`analysis::access` sampling + Brent refinement, `math`, `mission`,
`dynamics/attitude/reference_orbit.rs`) is byte-identical to the pre-K0
merge base. The plausible mechanism is a floating-`nightly` rustc codegen
change between the `2026-07-03` and `2026-07-08` generation environments:
the edges are Brent roots resolved to `1e-6` s, so `1e-12`-level codegen
sensitivity is expected and stays eight orders below the regression gate.
This does not weaken the regression doctrine below — same-environment
reruns remain bit-identical (`fov_baseline_run_is_deterministic`), and any
future tolerance failure still signals a real change to investigate.

## Cross-platform tolerance caveat

The run is bit-deterministic within one platform/toolchain (no RNG; guarded
by `fov_baseline_run_is_deterministic`). Window edges are Brent roots of a
smooth switching function, so cross-platform drift is far below the 1e-6 s
regression gate. The stored artifact was generated on macOS/aarch64.
