# leibniz

Orbital mechanics and mission analysis library: a Rust numerical engine (`native-core`) exposed to Python through [PyO3](https://pyo3.rs) and [maturin](https://www.maturin.rs), with an agent-friendly JSON CLI on top of the same core.

See also: [leibniz-server](../leibniz-server) | [leibniz-web](../leibniz-web)

## Features

**Propagation & dynamics**

- Fixed and adaptive integrators: RK4/6/8, RK45, DOP853 (dense output), plus a symplectic integrator for polynomial Hamiltonian systems
- Force models: two-body, N-body, CR3BP, zonal & spherical-harmonic gravity, atmospheric drag, SRP with cylindrical/conical eclipse
- Atmosphere models: exponential and NRLMSIS-2.1; magnetic field: IGRF-14 (dipole and full harmonics)
- Event detection and location, STM/variational propagation, batch propagation, coupled orbit–attitude (6-DOF) states

**Maneuvers & transfers**

- Impulsive and finite-burn maneuver plans with event triggers; primer vector analysis
- Lambert solvers (Izzo, Lancaster–Blanchard), porkchop scans, B-plane flybys, Tisserand graphs
- MGA/MGADSM trajectory optimization (DE, SQP, and monotonic-basin-hopping solvers)
- Gauss Variational Equations (classical and modified equinoctial elements)

**CR3BP & multi-body**

- Libration points, periodic orbit families (halo, Lyapunov, vertical) with differential correction and pseudo-arclength continuation
- Invariant manifolds, heteroclinic connections, center-manifold reduction, Poincaré maps

**ADCS**

- Full sense → estimate → guide → control → allocate flight-software pipeline
- Controllers (quaternion PD/PID, LQR, B-dot detumble), MEKF estimation with TRIAD initialization, sensor models (gyro, star tracker, magnetometer, sun sensor)
- Actuator allocation for reaction wheels, CMGs, magnetorquers, and RCS; momentum management and desaturation

**Mission analysis**

- Access and coverage analysis: elevation/range/line-of-sight/FOV constraints, coverage grids, revisit metrics, ground tracks
- Constellation design (Walker, repeat ground track with J2)
- Rendezvous & proximity operations: Clohessy–Wiltshire planning, approach corridors, safety constraints, docking simulation
- Declarative maneuver planning with analytical, local (SQP), and global (DE/MBH) solver strategies

## Repository layout

| Path | Contents |
| --- | --- |
| `native/core` | The Rust engine (`native-core`): all dynamics, environment, ADCS, and analysis code |
| `native/bindings` | PyO3 bindings compiled into the `leibniz._native` extension module |
| `native/config` | Serde DTO layer that lowers JSON operation specs into the core |
| `native/cli` | `leibniz` command-line binary — JSON in, JSON out (see [its README](native/cli/README.md)) |
| `python/src/leibniz` | The Python package and high-level `leibniz.api` surface |
| `python/tests` | Python API tests and validation suite |
| `examples/python`, `examples/rust` | Numbered, runnable examples for both languages |
| `validation/` | Validation cases, baselines, and the [validation matrix](validation/VALIDATION_MATRIX.md) |
| `scripts/download_kernels.py` | Downloads SPICE kernels from NAIF into `data/kernels/` |

## Quick start

Requirements: Python ≥ 3.10 and a Rust nightly toolchain (pinned by `rust-toolchain.toml`; plain `cargo`/`rustup` picks it up automatically).

The bootstrap script does everything — creates `.venv`, installs Python requirements, downloads SPICE kernels, builds the extension with maturin, and installs the wheel:

```bash
python3 setup.py
```

The manual equivalent:

```bash
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
.venv/bin/python scripts/download_kernels.py
.venv/bin/python -m maturin build --release
.venv/bin/pip install --force-reinstall native/target/wheels/*.whl
```

For iterative development on the Python bindings, rebuild in place with:

```bash
.venv/bin/maturin develop
```

**Rebuild after pulling any change under `native/`.** The compiled extension
(`python/src/leibniz/_native.cpython-*.so`) is a gitignored local artifact —
`git pull` updates the Rust and Python sources but not the binary, and a stale
binary surfaces as confusing `TypeError`/`ValueError`s at call time rather than
a clear import error. The artifact is also ABI-tagged per interpreter
(`cpython-313` vs `cpython-314`), so switching Python versions requires its own
`maturin develop`; stale artifacts for other interpreter versions are safe to
delete.

### Python

```python
import math
from leibniz.api import Context, Scenario, Simulation, Spacecraft, SpacecraftState
from leibniz.api.mission.simulation import IntegratorConfig

ctx = Context()
earth = ctx.bodies().get("earth")

scenario = Scenario(epoch=0.0).add_body("earth", central=True).set_two_body(body="earth")
spacecraft = Spacecraft("demo-sat", mass_kg=500.0, area_m2=10.0)

r0 = earth.radius_km + 300.0
v0 = (earth.mu / r0) ** 0.5
state = SpacecraftState.translational([r0, 0, 0, 0, v0, 0], frame="J2000", epoch=0.0)

period = 2 * math.pi * math.sqrt(r0**3 / earth.mu)
simulation = Simulation(
    scenario,
    ctx=ctx,
    config=IntegratorConfig(method="dop853", rtol=1e-12, atol=1e-12),
)
simulation.add_spacecraft(spacecraft, state)
run = simulation.run(time_span=(0, period), num_points=500)
print(run["demo-sat"].trajectory.n_points)
```

The numbered scripts in `examples/python/` cover propagation, maneuvers, interplanetary transfers, CR3BP, constellations, coverage, ADCS, and RPO. Run them from that directory (they share a `_init_spice.py` helper):

```bash
cd examples/python
../../.venv/bin/python 01_getting_started.py
```

### Rust

The engine is usable directly from Rust via the `native-core` crate. Examples run against an analytic SPICE stub, so they need no kernels:

```bash
cargo run -p leibniz-examples --example 01_getting_started
```

### CLI

The `leibniz` binary wraps the same engine with machine-first JSON I/O, designed for agents and scripting. A typical loop is discover → example → validate → run:

```bash
cargo build -p leibniz-cli --bin leibniz

./target/debug/leibniz operations                # list the operation catalog
./target/debug/leibniz example simulate > sim.json
./target/debug/leibniz run sim.json              # {"ok":true,"operation":"simulate",...}
```

See [`native/cli/README.md`](native/cli/README.md) for the envelope format, backends, and the full operation catalog.

## SPICE kernels and data

Operations that need real ephemerides or Earth-orientation frames use CSPICE. Kernels live in `data/kernels/` (gitignored; fetched by `scripts/download_kernels.py`, with `--all` adding asteroid and comet kernels). The Python side loads the CSPICE library shipped with `spiceypy` from the venv; examples and tests load kernels from `data/kernels/` automatically.

The runtime resolves data through environment variables when not configured explicitly:

| Variable | Purpose |
| --- | --- |
| `LEIBNIZ_KERNELS` | SPICE kernel directory (falls back to `$LEIBNIZ_DATA/kernels`) |
| `LEIBNIZ_DATA` | Data root; gravity coefficients under `$LEIBNIZ_DATA/gravity` |
| `LEIBNIZ_NRLMSIS_PARAM` | Path to the NRLMSIS-2.1 parameter file |

Without kernels, the CLI and Rust examples fall back to an analytic `NullSpice` backend (identity frames, zero ephemeris). Anything that genuinely needs real ephemerides is rejected with a structured error rather than producing wrong results.

## Testing

```bash
# Fast Python suite (skips slow/external validation cases)
.venv/bin/python -m pytest -m 'not slow and not external'

# Validation suite (GMAT/Orekit-style correctness cases)
.venv/bin/python -m pytest python/tests/validation -q

# Rust: core engine, config layer, and CLI
cargo test -p native-core
cargo test -p leibniz-config -p leibniz-cli
```

Python tests skip themselves if the CSPICE library isn't present in `.venv`. Validation cases compare against analytic truth, published references, and Orekit/GMAT baselines; the acceptance criteria and latest results are catalogued in [`validation/VALIDATION_MATRIX.md`](validation/VALIDATION_MATRIX.md), with process documented in [`validation/README.md`](validation/README.md).
