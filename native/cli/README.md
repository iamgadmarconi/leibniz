# leibniz CLI

`leibniz` is the agent-native command-line interface to the leibniz
orbital-mechanics engine (`native-core`). It is a thin, honest wrapper around
`leibniz-config`, which owns every serde mirror DTO and lowers JSON specs into
`native-core` through the core's public *validated* constructors. The CLI adds
no orbital-mechanics logic of its own: it reads JSON, dispatches to a config
operation, and emits JSON.

The design contract is **machine-first I/O**:

- **stdout** carries pure machine output — a single JSON object (or, for
  streaming operations, newline-delimited JSON rows). Nothing else is ever
  written to stdout.
- **stderr** carries a short human summary and logs. Suppress it with
  `--quiet`.
- On **any** error, a structured error envelope is written to stdout and the
  process exits with a mapped non-zero code.

## Build

The workspace pins a nightly toolchain via `rust-toolchain.toml`, so plain
`cargo` selects the correct compiler.

```sh
# Build the CLI binary (named `leibniz`).
cargo build -p leibniz-cli --bin leibniz

# Run it.
./target/debug/leibniz operations

# Build with JSON Schema support (needed for the `schema` subcommand).
cargo build -p leibniz-cli --bin leibniz --features leibniz-config/schema
```

The `schema` subcommand is feature-gated: without `--features
leibniz-config/schema` it returns a `config` error explaining how to enable it.
Every other subcommand works in the default build.

### Tests

```sh
cargo test -p leibniz-config -p leibniz-cli
```

This includes a round-trip integration test
(`native/config/tests/roundtrip_examples.rs`) that asserts, for **every**
operation the catalog marks `availability = "available"`, that its `example` envelope
deserializes into an `OperationEnvelope` and its `spec` passes explicitly
structural validation. The CLI's `validate` command defaults to executable
validation: it builds the same runtime, applies the envelope environment, and
runs deterministic request preparation/compilation without integration,
solving, or optimization. Each catalog row declares
`executable_validation = "supported" | "unsupported"`; the supported handler
is owned by that same row rather than inferred from its operation name.
Executable validation is currently supported for `simulate` and the
implemented transfer operations. Use `validate --level structural` for the
context-free shape/domain check of other operations. A companion test asserts
that operations marked `availability = "unavailable"` report `unsupported`
rather than silently succeeding, keeping the catalog flags honest.

## The operation envelope

Every run — whether via `run` or a domain subcommand — is an
`OperationEnvelope`:

```json
{
  "schema_version": "1",
  "operation": "simulate",
  "spec": { "...operation-specific..." },
  "output": { "include": null, "trajectory_format": null },
  "environment": { "kernels": [], "custom_bodies": [] }
}
```

- `schema_version` — strict envelope version; only `"1"` is supported and
  unknown versions are rejected during parsing.
- `operation` — one of the names in `leibniz operations`.
- `spec` — the operation-specific payload; deserialized into that operation's
  mirror DTO only when the operation runs.
- `output` — optional output shaping (`include` field allow-list;
  `trajectory_format` hint). Defaults to no shaping.
- `environment` — optional environment setup applied before dispatch: extra
  SPICE kernels to load and custom bodies to register (see below). Defaults
  to empty.

The domain subcommands (`simulate`, `transfer`, `cr3bp`, …) read a bare
**spec** file and construct the envelope for you with the right `operation`
name. The `run` subcommand reads a **full envelope**. A top-level
`environment` key inside a bare spec file is lifted onto the envelope.
Unknown fields on the top-level envelope and its `output` object are rejected.

### Custom bodies and extra kernels

`environment` lets any operation reference bodies that are not in the
built-in catalog. Registered bodies are addressed by their lowercased,
underscored name (`"2024 YF4"` → `2024_yf4`) in `scenario.body_ids`,
transfer sequences, perturbation declarations, etc.

```json
"environment": {
  "kernels": ["data/kernels/2024_yf4.bsp"],
  "custom_bodies": [
    { "name": "2024 YF4 kernel", "naif_id": 54509165, "radius_km": 0.05,
      "ephemeris": { "type": "spice" } },
    { "name": "2024 YF4", "radius_km": 0.05,
      "ephemeris": { "type": "keplerian",
        "sma_au": 1.9597, "ecc": 0.5098, "inc_deg": 8.323,
        "raan_deg": 94.265, "aop_deg": 335.814, "mean_anomaly_deg": 197.233,
        "epoch_et_s": 834235200.0, "center": "sun" } },
    { "name": "testsat",
      "ephemeris": { "type": "tle",
        "line1": "1 25544U 98067A   ...", "line2": "2 25544  51.6392 ..." } }
  ]
}
```

Three ephemeris source types are supported:

- `spice` — states come from SPICE kernels; requires `naif_id`, and the BSP
  should be listed under `kernels` (coverage of the NAIF ID is validated at
  load time when possible).
- `keplerian` — analytic two-body propagation of mean Keplerian elements
  about `center` (default `"sun"`), in the ecliptic-J2000 convention used by
  JPL SBDB / MPC small-body element sets. Provide exactly one of `sma_km` /
  `sma_au`; angles are degrees; `epoch_et_s` is TDB seconds past J2000. No
  kernel is required — useful for target asteroids that have no published
  SPK.
- `tle` — SGP4 propagation of a two-line element set (Earth-orbiting
  objects); states are rotated TEME → J2000 internally.

`mu_km3_s2` and `radius_km` default to 0 (massless point target); set them
when the body should gravitate or when flyby radii matter.

### Success output

Successful results carry `"ok": true` plus the result payload, e.g.:

```json
{ "ok": true, "operation": "simulate", "spacecraft": [{ "...": "..." }] }
```

Streaming operations (porkchop grids, ground tracks, family continuation, …)
emit newline-delimited JSON rows when `--format ndjson` is selected.

Continuation JSON and every continuation NDJSON row use the stable termination
tags `target_reached`, `member_budget_exhausted`, or `corrector_failure`.
Accepted continuation members use `convergence: "corrector_converged"`; the
reported correction delta and residual norm are telemetry, not another
convergence test. A successful `correct` result uses that same convergence
tag, and `cr3bp-orbit-family` preserves the continuation contract. Its native
Python result exposes `member_convergence` aligned one-for-one with the returned
trajectories.

### Error output

Any failure prints this envelope to stdout and exits with `exit_code`:

```json
{
  "ok": false,
  "error": {
    "kind": "validation",
    "message": "physical mass must be positive",
    "path": "/spec/spacecraft/mass_kg",
    "exit_code": 2
  }
}
```

`kind` is one of `validation`, `parse`, `config`, `runtime`, `unsupported`.
`path` is an optional JSON-pointer-ish locator into the offending input.

## Subcommands

### Discovery commands

These let an agent explore the surface with no prior knowledge:

| Command | Purpose |
| --- | --- |
| `leibniz operations` | Print the full operation catalog (array of `{operation, domain, summary, availability, backend_requirement, output_policy, executable_validation}`). |
| `leibniz example <operation>` | Print a canonical, runnable envelope for an operation. |
| `leibniz validate <file\|->` | Run the catalog-declared executable preparation chain on an envelope **without** invoking the solver; prints `{"ok":true,"valid":true}` on success. Use `--level structural` when the row declares executable validation unsupported. |
| `leibniz schema [operation]` | Print the JSON Schema (draft 2020-12) for an operation spec, or the envelope schema if omitted. Requires the `schema` feature. |

A typical agent loop is: `operations` → `example <op>` → edit the spec →
`validate` → `run`.

### Domain run commands

Each reads a spec file path, or `-` for stdin.

| Command | Operation(s) |
| --- | --- |
| `leibniz run <file\|->` | Any operation (reads a full envelope). |
| `leibniz simulate <file>` | `simulate` |
| `leibniz transfer <file>` | `transfer-*`, selected by the spec's `type` field (`lambert`, `porkchop`, `flyby`, `tisserand`, `mga_enumeration`, `mga_named`, `mga_propagation`, `manifold`). |
| `leibniz cr3bp <sub> <file>` | `cr3bp-<sub>` (e.g. `cr3bp libration-points`, `cr3bp manifold`). |
| `leibniz access <file>` | `access` |
| `leibniz coverage <sub> <file>` | `coverage-<sub>` (`grid`) or `ground-track`. |
| `leibniz plan <file> [--list-recipes]` | `plan`, or `list-recipes` with the flag. |
| `leibniz correct <file>` | `correct` |
| `leibniz continuation <file>` | `continuation` |

### Global flags

Available on every subcommand:

| Flag | Effect |
| --- | --- |
| `--format <json\|json-pretty\|ndjson>` | Output format. Default `json`. |
| `--out <path>` | Write machine output to a file instead of stdout. |
| `--quiet` | Suppress the human summary on stderr. |
| `--cspice <dll>` | Path to the CSPICE shared library. Selects the real native SPICE backend (`Backend::Full`) instead of the analytic `NullSpice`. |
| `--kernels-dir <dir>` | Sets `LEIBNIZ_KERNELS` before backend init. |
| `--data-dir <dir>` | Sets `LEIBNIZ_DATA` (gravity coefficients under `$LEIBNIZ_DATA/gravity`). |
| `--nrlmsis-param-file <file>` | Sets `LEIBNIZ_NRLMSIS_PARAM`. |

### Backends

- **Analytic (`NullSpice`, default).** Identity frames and zero ephemeris.
  Sufficient for two-body, CR3BP, Hamiltonian dynamics, and anything needing
  only body physical constants from the registry. Operations that genuinely
  require real ephemerides/frames (`backend_requirement = "full_spice"`) are rejected with a
  `validation`/`config` error under this backend rather than producing wrong
  results.
- **Full native SPICE.** Enabled with `--cspice <dll>`. Kernels resolve from
  `LEIBNIZ_KERNELS` (then `LEIBNIZ_DATA/kernels`); gravity coefficients from
  `$LEIBNIZ_DATA/gravity`. Environment variables are set from the flags
  **before** the process-global backend is constructed.

## Exit codes

Mirrors `native/bindings/src/support/py_errors.rs`:

| Kind | Exit code | Meaning |
| --- | --- | --- |
| `validation` | 2 | Domain/value validation failed (bad physical values, inconsistent state). |
| `parse` | 2 | Malformed JSON or bad enum string. |
| `unsupported` | 2 | Known operation not implemented in this build, or unknown operation. |
| `config` | 1 | Setup failure (missing kernels, missing feature, bad options). |
| `runtime` | 1 | Failure during computation/integration. |
| (success) | 0 | — |

## Operations implemented in v1

`leibniz operations` is the authoritative source. `availability` is enforced
before handlers run; `backend_requirement` distinguishes `analytic_or_full`,
`full_spice`, and `input_dependent`; `output_policy` is `canonical_only` for v1.

**Available (`availability = "available"`):**

| Operation | Domain | Backend requirement |
| --- | --- | --- |
| `simulate` | simulation | input-dependent |
| `transfer-lambert` | transfer | analytic or full |
| `transfer-porkchop` | transfer | full SPICE |
| `transfer-mga-enumeration` | transfer | analytic or full |
| `transfer-flyby` | transfer | full SPICE |
| `transfer-tisserand` | transfer | full SPICE |
| `cr3bp-libration-points` | cr3bp | analytic or full |
| `cr3bp-initial-condition` | cr3bp | analytic or full |
| `cr3bp-orbit-family` | cr3bp | analytic or full |
| `cr3bp-manifold` | cr3bp | analytic or full |
| `cr3bp-center-manifold` | cr3bp | analytic or full |
| `cr3bp-center-manifold-map` | cr3bp | analytic or full |
| `cr3bp-center-manifold-lift` | cr3bp | analytic or full |
| `cr3bp-state-geometry` | cr3bp | analytic or full |
| `cr3bp-heteroclinic` | cr3bp | analytic or full |
| `continuation` | continuation | analytic or full |
| `correct` | correction | analytic or full |
| `access` | access | full SPICE |
| `coverage-grid` | coverage | full SPICE |
| `ground-track` | coverage | full SPICE |
| `plan` | planning | input-dependent |
| `list-recipes` | planning | input-dependent |

**Unavailable in v1 (`availability = "unavailable"`)** — these are enumerable in
the catalog and return a structured `unsupported` error from `run`/`validate`:

| Operation | Domain | Reason |
| --- | --- | --- |
| `transfer-mga-named` | transfer | MGA-along-named-sequence request not yet mirrored. |
| `transfer-mga-propagation` | transfer | Propagated-MGA trajectory request not yet mirrored. |
| `transfer-manifold` | transfer | Manifold-connection transfers belong to the CR3BP domain and are not wired yet. |

### Notes on partially-modeled inputs

- **Finite burns.** Maneuver plans support **impulsive** burns as plain data.
  Finite burns carry an `Arc<dyn GuidanceLaw>` that is not serializable; the
  unified `simulate` transport rejects finite-burn specs as `unsupported` in
  v1. Impulsive burns are always supported.

## Examples

```sh
# Discover, then run a two-body LEO simulation on the analytic backend.
leibniz example simulate > sim.json
leibniz validate sim.json           # {"ok":true,"valid":true}
leibniz run sim.json                # {"ok":true,"operation":"simulate","spacecraft":[...]}

# Solve a Lambert transfer from a bare spec via the domain subcommand.
leibniz example transfer-lambert | jq .spec > lambert.json
leibniz transfer lambert.json

# CR3BP libration points, pretty-printed.
leibniz example cr3bp-libration-points | jq .spec > lp.json
leibniz cr3bp libration-points lp.json --format json-pretty

# Run something that needs real ephemerides against native SPICE.
leibniz access access.json --cspice /path/to/libcspice.so --kernels-dir /path/to/kernels
```
