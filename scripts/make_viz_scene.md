# make_viz_scene.py

Builds a marengo-viz `"marengo-viz/2"` scene JSON from leibniz envelopes, by
running them through the real `leibniz` CLI binary (`target/release/leibniz`,
or `$LEIBNIZ_CLI` if set) and shaping the results per the frozen scene schema
documented in `/Users/gad/Documents/Code/Work/marengo-viz/tools/README.md`
("Frozen conventions" / "Scene format marengo-viz/2" / "ADCS telemetry
block").

**Raw `--simulate` result contract**: the CLI's `simulate` result MUST be a
`SimulationRun` at output `schema_version == "3"` — `make_viz_scene.py`
hard-rejects anything else with no legacy fallback (the *request* envelope
you author stays `schema_version: "1"`; request and output schema versions
are distinct numbers on purpose). Per lane, the script reads render truth
ONLY from `object_state_samples[*].time_s` (ascending, relative seconds
anchored at `trajectory.metadata.epoch_et`; rebased to t=0, with the epoch
anchor advanced by the same amount, if the first sample is nonzero) and
`object_state_samples[*].state.state_vector`, sliced through the lane's
stable `object_state_layout` offsets (`position_offset`/`velocity_offset`
required to render; `quat_offset`/`omega_offset` nullable — null means no
attitude/rate track, not an error). It never parses
`trajectory.metadata.state_layout` (a Debug-formatted string) and never
reads `trajectory.states`/`trajectory.times` as state; `trajectory` is kept
only for `units`, `frame` axes/origin, and `metadata.epoch_et`.

Run with the leibniz venv python (needs `numpy` + `spiceypy`, both already
present in `.venv`):

```
/Users/gad/Documents/Code/Work/leibniz/.venv/bin/python \
    scripts/make_viz_scene.py \
    --simulate scripts/examples/viz_demo_simulate.json \
    --comms scripts/examples/viz_demo_comms.json \
    --body moon \
    -o /tmp/viz_demo/scene.json \
    --name "viz-demo"
```

## Authoring the combined simulate envelope (coupled lane recipe)

A `--simulate` file is a normal `simulate` operation envelope
(`{"schema_version": "1", "operation": "simulate", "spec": {...}}`, i.e.
exactly what `leibniz example simulate` prints) or a bare `spec` object.
For a spacecraft to render both a track AND an `adcs` panel it needs a
**coupled rigid-body lane**:

1. `spacecraft[i].spacecraft.attitude` — hardware: `mass_properties`,
   `reaction_wheels` (+ optional `cmgs`/`magnetorquers`/`gyros`/
   `star_trackers`/`magnetometers`/`sun_sensors`/`orbit_knowledge`).
   Sensor `sample_rate_hz` must divide the control rate
   (`1 / (rate * control_dt_s)` must be an integer) for sensors due at
   tick boundaries; gyro-family sensors may sample FASTER than the control
   tick.
2. `spacecraft[i].initial_state.layout` — `"type": "rigid_body"`,
   `"coupled": true`, with a nested `translational_km.{position_km,
   velocity_kms}` block (the coupled lane's position/velocity), plus
   `attitude_q_bi`, `angular_rate_rad_s`, `wheel_momenta_nms`,
   `gimbal_angles_rad`.
3. `spacecraft[i].components` — one `{"type": "adcs", "id": <id>, "spec":
   {environment, fsw, run}}` entry (FSW/environment/run ONLY — never truth;
   see below).
4. `spacecraft[i].dynamics` — the LANE truth: `{"model": {"type":
   "two_body", "mu_km3_s2": ...}, "torques": [...]}` (or
   `"reference_orbit"` for an attitude-only lane with no coupled
   position). This is where two-body/gravity-gradient truth lives, NOT in
   the `adcs` component spec.
5. **Grid coincidence**: the simulation clock span
   (`options.t_eval_s` start/stop) MUST exactly equal the ADCS control span
   (`tick_count * control_dt_s`), and every `t_eval_s` sample must land on
   a control-tick multiple of `control_dt_s` — easiest fix: set
   `t_eval_s.num = tick_count + 1` so the trajectory grid IS the tick grid.

See `examples/viz_demo_simulate.json` for a full worked coupled LEO
LVLH-hold example (gravity-gradient torque, 3-wheel cluster, MEKF estimator
with a gyro + a star tracker) adapted from
`examples/python/16_adcs_coupled_orbit_attitude.py`'s scenario.

## The comms-alignment rule

`leibniz comms contacts` / `leibniz comms link-budget` specs carry a
`propagation` block (`{spacecraft, initial_state, scenario, options}`) that
is structurally IDENTICAL to a `simulate` spacecraft's own
`{spacecraft, initial_state (translational projection), scenario, options}`
— reuse the exact same values so the comms geometry and the rendered orbit
agree bit-for-bit. Two ways to do this:

* **Automatic (recommended)**: put `"_align_spacecraft_id": "<id>"` at the
  top of the comms **spec** (see `examples/viz_demo_comms.json`). The
  exporter strips this key and overwrites `propagation.{scenario,
  spacecraft, initial_state, options}` from the matching `--simulate`
  spacecraft (projecting its `rigid_body` layout down to the `translational`
  layout comms specs expect) before running the CLI. Placeholder values for
  those fields in the authored file only need to deserialize; they get
  replaced.
* **Manual**: copy `scenario`/`options` verbatim and build a `translational`
  `initial_state` from the simulate spacecraft's
  `initial_state.layout.translational_km.{position_km,velocity_kms}`.

Antenna pointing matters for RF closure: with a `"lvlh_hold"`-type
guidance the spacecraft body rarely points its antenna at the ground
station, so a narrow high-gain antenna will show a geometric pass with no
RF-feasible `"contact"` rows (only `"lost_interval"`/`"geometric_contact"`).
The worked example uses a wide-beamwidth antenna and a `0 dB` closure
threshold specifically so the demo pass closes despite the LVLH-hold
attitude; a real link budget should instead drive `spec.attitude` from the
coupled run's true quaternion history and use the real antenna.

Only `comms-contacts` windows (`kind: "contact"` ndjson rows) become scene
`links`; `comms-link-budget` runs are executed and schema-validated but
produce no window rows, so no links are extracted from them (noted on
stdout).

### Ground terminals as scene "spacecraft"

The `"links"` schema requires `from`/`to` to name **spacecraft** already in
the scene (`tools/README.md`, `MissionLoader.ParseLinks`) — there is no
ground-station scene object today. The exporter renders each ground
terminal that has at least one RF-feasible contact window as a lightweight,
quat-less "spacecraft" whose position track is its REAL SPICE ephemeris
(registered by NAIF ID, e.g. DSN dishes via the `dss-NN` -> `399000+NN`
convention baked into `data/kernels/earthstns_itrf93_201023.bsp`; use
`--station-naif "<id>:<naif_id>"` for anything else). This is genuine
telemetry-grade geometry (the station's real inertial position), not a
fabricated marker.

## Body tracks (`--body`)

`--body earth` / `--body "2024 yf4:54509165"` add SPICE-backed body tracks
over the scene span. Standard catalog bodies (planets, Sun, Moon) resolve
by name directly; anything else (small bodies, custom kernels) needs an
explicit NAIF ID (`name:naif_id`) — the exporter registers it once
(`_SpiceCtx.add_body`) and then queries it like any other body. Pole/prime-
meridian channels are attempted for every body but silently skipped (with a
printed note) for bodies with no `IAU_<NAME>` frame in the loaded PCK
(small bodies) — this is `scene_channels.pole_pm_channels`'s own frozen
gating, reused unmodified.

**Implementation note**: body/station ephemeris and pole/pm frames come
from `spiceypy` called directly (see the module docstring in
`make_viz_scene.py`) rather than via `leibniz`'s own Python bindings —
`import leibniz._native` was found to resolve to a *different*, stale
sibling checkout's compiled extension in this environment
(`leibniz._native.__file__` pointed at `leibniz-audit-remediation`, not this
repo), so depending on it here would be unsafe/nondeterministic. `spiceypy`
loads the SAME `libcspice.dylib` the leibniz CLI's `--cspice` flag uses and
the same kernels under `--kernels-dir`, so this is a Python-binding
substitution, not a physics reimplementation. The schema/validation logic
(`scene_channels.py`) IS imported directly from marengo-viz (it is plain
numpy, no marengo-viz-only or leibniz-only dependencies) and its
`validate_v2_extras` (which internally calls `validate_adcs_block`) is run
on every scene this script writes, aborting loudly before anything is
written on any violation. `tools/make_mission.py` is deliberately NOT
imported (it depends on `jpl_sbdb`, a network-calling module unrelated to
this exporter); the handful of small dict-builders it also defines
(`spacecraft_entry`, `body_entry`, the J2000->ECLIPJ2000 rotation,
`normalize_times`) are replicated locally in `make_viz_scene.py` instead,
clearly marked as such. The schema-v3 `object_state_layout`/
`object_state_samples` extraction (`extract_spacecraft_track`,
`require_schema_v3_simulate_result`) is likewise implemented locally (not
imported), since it depends only on the raw CLI result shape.

## Invocation

```
.venv/bin/python scripts/make_viz_scene.py \
    --simulate <envelope.json> \
    [--comms <envelope.json> ...] \
    [--body <name>|<name:naif_id> ...] \
    [--station-naif <station_id:naif_id> ...] \
    [--name <scene display name>] \
    [--colors "#hex1,#hex2,..."] \
    -o <scene.json> \
    [--cspice <libcspice path>] [--kernels-dir <dir>] [--data-dir <dir>] \
    [--leibniz-cli <path>] [--schema-tools-dir <marengo-viz/tools path>] \
    [--analytic]
```

`--analytic` skips `--cspice`/`--kernels-dir` on the leibniz CLI calls
(only valid when every envelope is SPICE-free); body/station tracks and
pole/pm still use `spiceypy` regardless, since kernels are always available
under `data/kernels`.

`--leibniz-cli` defaults to `$LEIBNIZ_CLI` if that environment variable is
set, else `target/release/leibniz` next to this script — set `LEIBNIZ_CLI`
to point the exporter at a different build without editing the script or
passing the flag every time.

## Capture-PNG verification

```
"${MARENGO_VIZ_ROOT:-/Users/gad/Documents/Code/Work/marengo-viz}/unity/Build/MarengoViz.app/Contents/MacOS/Marengo Viz" \
    --mission /tmp/viz_demo/scene.json \
    --capture /tmp/viz_demo/capture.png \
    --capture-delay 5 --time-fraction 0.3
```

A nonempty PNG (megabytes, not a stub) with the mission's spacecraft/body
labels visible is the gold end-to-end check; the app may briefly open a
window, which is expected. See `examples/` for the exact demo envelopes
used to produce `/tmp/viz_demo/scene.json` and its capture (verified with
schema-v3 `viz_demo_simulate.json` + `viz_demo_comms.json` via
`/tmp/viz_demo_v3/scene.json`).
