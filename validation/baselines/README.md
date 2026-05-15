# Validation Baselines

This directory stores machine-readable reference data for GMAT/Orekit/SPICE
style validation cases.

## Trajectory Manifests

`trajectory_cases.json` is the active manifest used by
`python/tests/validation/test_trajectory_baselines.py`.

Each case should define:

- `id`: stable validation case id, also listed in `validation/cases/analytic.yml`
  or `validation/cases/external.yml`.
- `source`: source key from `validation/sources.yml`.
- `expected`: CSV path relative to this directory.
- `tolerances`: `time_abs_s`, `position_rss_km`, and `velocity_rss_km_s`.
- `generator`: how Leibniz should produce the comparison trajectory.

Rows are plain CSV:

```text
time_s,x_km,y_km,z_km,vx_km_s,vy_km_s,vz_km_s
```

Comment lines beginning with `#` are ignored. Do not include a header row in
the active data files unless the reader is extended to parse it.

## Event Manifests

`event_cases.json` is the active manifest used by
`python/tests/validation/test_event_baselines.py`.

Each case defines one terminal event search and compares the event time, event
state, crossing edge, and final surface residual. Expected event files are JSON
objects with:

- `id`: stable validation case id.
- `time_s`: event time in seconds from the scenario epoch.
- `state`: six-element Cartesian state in km and km/s.
- `edge`: `rising` or `falling`.

## Adding Orekit Or GMAT Cases

1. Export the reference trajectory on a fixed epoch grid. The Orekit exporter
   supports Keplerian, zonal-gravity, EGM2008 spherical-harmonic, third-body,
   SRP, and exponential-drag trajectory cases.
2. Convert it to the seven-column CSV shape above in the same frame and units
   Leibniz will produce.
3. For event cases, export the terminal event JSON and include the event
   detector configuration in the manifest.
4. Add a manifest entry with the exact initial state, propagation times, source
   key, and tolerance.
5. Run `python -m pytest python/tests/validation -q`.

Keep raw third-party exports out of this directory if redistribution is
unclear. Store only normalized CSVs that we are allowed to keep in the repo, or
document the command that regenerates them locally.
