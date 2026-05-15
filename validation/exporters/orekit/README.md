# Orekit Baseline Exporter

This tool generates Orekit reference trajectories and event baselines consumed
by Leibniz validation tests.

The exporter creates deterministic Keplerian two-body cases plus numerical
Orekit force-model cases for zonal gravity, EGM2008 spherical harmonics,
third-body gravity, SRP, and exponential drag. SPICE-backed cases read kernels
from `data/kernels` by default; set `LEIBNIZ_REPO_ROOT`, `LEIBNIZ_KERNELS`, or
`LEIBNIZ_EGM2008_COEFFS` when running the exporter from another checkout/tool
directory.

## Setup

From this directory:

```powershell
.\setup.ps1
```

The setup script creates `.venv` and installs `orekit-jpype[jdk4py]`,
`numpy`, and `spiceypy`. `jdk4py` provides a JDK when `java` is not installed
system-wide.

## Export

```powershell
.\run_exports.ps1
```

Generated files are written to `exports/`:

- `orekit/*.csv`: reference trajectories
- `orekit_events/*.json`: terminal event timing/state references
- `trajectory_cases.orekit.generated.json`: manifest fragment ready to merge
  into `validation/baselines/trajectory_cases.json`
- `event_cases.orekit.generated.json`: manifest fragment ready to merge into
  `validation/baselines/event_cases.json`

CSV columns are:

```text
time_s,x_km,y_km,z_km,vx_km_s,vy_km_s,vz_km_s
```

Orekit uses SI internally; the exporter converts to km and km/s.
