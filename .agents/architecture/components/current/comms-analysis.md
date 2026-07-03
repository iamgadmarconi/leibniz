# Comms Analysis — Current State

## Overview

The comms analysis component computes data-flow performance metrics —
recorder backlog statistics, oldest-onboard-data latency, per-pass
downlinked volume, and overflow events — as pure, deterministic
post-processing over the frozen `CommsTelemetry` structure-of-arrays
contract (C6).

Layering rule: analysis is post-processing over the telemetry view and
never imports from the comms domain (comms depends on analysis, never the
reverse). Whatever produces the telemetry (the C6
`CommsSimulationService` in `comms/simulation/service.rs`) lowers its run
into `CommsTelemetry`; the metric functions here depend only on that view
plus `AccessWindow` lists and plain numbers. All metrics are pure and
deterministic (no RNG, no `Context`); every public function validates the
view first and propagates the validation error.

Units follow the comms freeze: bit volumes are bits carried as `f64`
(exact for integer counts up to 2^53), rates bit/s, margins dB
(`margin_db = achieved − required`), times seconds with absolute epochs
in TDB `et` seconds past J2000.

## Frozen Telemetry Contract (C6)

The `pub` fields of `CommsTelemetry`
(`native/core/src/analysis/comms/telemetry.rs:85`) are the frozen C6 data
contract consumed by the metrics below and by the `simulate-comms`
transport rows:

| Field | Type | Description |
|-------|------|-------------|
| `times_s` | `Vec<f64>` | Sample times, **absolute TDB `et` seconds past J2000** (strictly increasing, non-empty, finite) |
| `capacity_bits` | `f64` | Recorder capacity, bits — a **scalar run-context field** (finite, strictly positive) |
| `recorder_fill_bits` | `Vec<f64>` | Recorder fill at each sample, bits, within `[0, capacity_bits]` |
| `generation_rate_bps` | `Vec<f64>` | Generation rate at each sample, bit/s (finite, ≥ 0) |
| `downlink_rate_bps` | `Vec<f64>` | Downlink (drain) rate at each sample, bit/s (finite, ≥ 0) |
| `margin_db` | `Vec<f64>` | Link margin at each sample, dB (FROZEN sign: `margin_db = achieved − required`); finite — producers record the finite achieved-minus-required value, never a `−inf` fail-safe sentinel |
| `link_closed` | `Vec<bool>` | Link-closed flag at each sample |
| `cumulative_generated_bits` | `Vec<f64>` | Running total of generated volume, bits (finite, ≥ 0, non-decreasing) |
| `cumulative_downlinked_bits` | `Vec<f64>` | Running total of downlinked volume, bits (finite, ≥ 0, non-decreasing) |
| `cumulative_dropped_bits` | `Vec<f64>` | Running total of dropped (overflow) volume, bits (finite, ≥ 0, non-decreasing) |

Deliberate contrasts with `AdcsTelemetryView`
([adcs-analysis.md](adcs-analysis.md)):

- Times are **absolute TDB `et` seconds past J2000**, not
  simulation-relative seconds.
- There are **NO optional channels in v1**: every channel (including
  `link_closed`) is required and must have exactly `times_s.len()`
  entries — the empty-Vec-means-absent convention does NOT apply here.
- The scalar run-context field is `capacity_bits` (vs `wheel_count`),
  and no flat multi-column channels exist.

Deliberately NOT enforced by `validate`: the conservation identity
`fill = fill₀ + generated − downlinked − dropped`. That is a PRODUCER
invariant tested at the data-flow simulation level
(`comms/simulation/flow.rs`, 1e-12 relative), not a shape invariant of
the telemetry contract.

## Native Core

### Source Files

- `native/core/src/analysis/comms/mod.rs` — module wiring and curated
  re-exports (`CommsTelemetry` + the four metric entry points and their
  record types)
- `native/core/src/analysis/comms/telemetry.rs` — frozen SoA telemetry
  contract
- `native/core/src/analysis/comms/metrics.rs` — backlog / latency /
  per-pass volume / overflow metrics

### Public Types
| Type | Location | Description |
|------|----------|-------------|
| `CommsTelemetry` | `native/core/src/analysis/comms/telemetry.rs:85` | SoA view of one comms data-flow run (frozen C6 contract; derives `Debug`/`Clone`/`Default`/`PartialEq`) |
| `BacklogStats` | `native/core/src/analysis/comms/metrics.rs:20` | Recorder backlog statistics: `peak_fill_bits`, `peak_fill_time_s` (FIRST attainment), `min_fill_bits`, `mean_fill_bits` (time-weighted trapezoidal), `final_fill_bits`, `peak_capacity_fraction` |
| `DataLatencySample` | `native/core/src/analysis/comms/metrics.rs:38` | One sample of the oldest-onboard-data age series: `time_s`, `age_s` |
| `PassVolume` | `native/core/src/analysis/comms/metrics.rs:47` | Downlinked volume attributed to one contact window: `start_epoch_et` / `end_epoch_et` (echoed UNCLAMPED from the input window), `downlinked_bits` |
| `OverflowEvent` | `native/core/src/analysis/comms/metrics.rs:60` | One contiguous recorder-overflow (drop-new) interval: `start_time_s`, `end_time_s`, `dropped_bits` |

### Public API
| Function / Method | Location | Description |
|--------------------|----------|-------------|
| `CommsTelemetry::validate` | `native/core/src/analysis/comms/telemetry.rs:134` | Enforce every contract invariant listed above (lengths, monotonic times, finite/bounded values); see Validation Rules |
| `CommsTelemetry::len` / `is_empty` | `native/core/src/analysis/comms/telemetry.rs:205` / `:210` | Number of samples / emptiness |
| `backlog_stats` | `native/core/src/analysis/comms/metrics.rs:78` | Backlog statistics over a validated run (see semantics below) |
| `data_latency_series` | `native/core/src/analysis/comms/metrics.rs:171` | Oldest-onboard-data age series — the FIFO sample-resolution approximation (see semantics below); one output sample per telemetry sample, in order |
| `per_pass_volume` | `native/core/src/analysis/comms/metrics.rs:224` | Downlinked volume attributed to each `AccessWindow`, in INPUT order (see semantics below) |
| `overflow_events` | `native/core/src/analysis/comms/metrics.rs:264` | Maximal runs of consecutive dropping steps as chronological `OverflowEvent`s (see semantics below) |

### Metric Semantics

Backlog (`backlog_stats`, `metrics.rs:78`):

- `peak_fill_bits` / `peak_fill_time_s`: strict-inequality scan keeps the
  **FIRST sample attaining the peak** (frozen tie-break).
- `mean_fill_bits` is the **TIME-WEIGHTED trapezoidal mean**: the sum
  over consecutive samples of `0.5·(fill_i + fill_{i+1})·(t_{i+1} − t_i)`
  divided by `t_last − t_first`; a single-sample view degenerates to that
  sample's fill (no time span to weight over).
- `peak_capacity_fraction = peak_fill_bits / capacity_bits`.

Oldest-data latency (`data_latency_series`, `metrics.rs:171`) — a FIFO
sample-resolution **APPROXIMATION** with these frozen modeling choices:

- (a) the store drains first-in-first-out;
- (b) dropped bits are NEW bits (drop-new), so the ACCEPTED stream
  `accepted_i = cumulative_generated_bits[i] − cumulative_dropped_bits[i]`
  is non-decreasing and orders the stored bits;
- (c) the **initial fill is treated as accepted exactly at `times_s[0]`**
  (the true generation epochs of pre-run data are unknown).
- Per sample: an exactly-empty recorder (`fill == 0.0`) has age 0.0;
  else with `oldest_coord = cumulative_downlinked_bits[i] − fill₀`, a
  strictly negative coordinate means the oldest stored bit is initial
  stock (`age = t_i − t_0`); else the acceptance epoch is found by
  piecewise-linear interpolation on the sampled `(times, accepted)`
  curve — the FIRST segment reaching the coordinate, which on flat
  (no-acceptance) segments yields the **LEFTMOST time attaining the
  value** (frozen: conservative, oldest age). Coordinates at or below
  `accepted[0]` map to `times[0]`; a coordinate beyond `accepted[last]`
  is only reachable for non-conserving producers and fail-soft clamps to
  the final sample time.

Per-pass volume (`per_pass_volume`, `metrics.rs:224`):

- For each window IN INPUT ORDER, `[start_epoch_et, end_epoch_et]` is
  **clamped to the sampled span**; an empty clamped interval gives 0.0
  bits; otherwise `downlinked_bits = D(end) − D(start)` where `D` is the
  **piecewise-linear interpolation of `cumulative_downlinked_bits`**
  between samples (exact at sample instants). The window epochs are
  echoed UNCLAMPED in the output record.

Overflow events (`overflow_events`, `metrics.rs:264`):

- Step `i` (sample `i` to `i+1`) drops iff
  `cumulative_dropped_bits[i+1] > cumulative_dropped_bits[i]`; **MAXIMAL
  runs of consecutive dropping steps** group into one event with
  `start_time_s` = the first dropping step's start-sample time,
  `end_time_s` = the last dropping step's END-sample time, and
  `dropped_bits` = the cumulative difference across the run. Events are
  chronologically sorted by construction; no drops gives an empty `Vec`.

### Internal API
| Function | Location | Description |
|----------|----------|-------------|
| `check_channel_len` | `native/core/src/analysis/comms/telemetry.rs:18` | Channel has exactly `n` entries (no optional channels exist in v1) |
| `check_finite_channel` | `native/core/src/analysis/comms/telemetry.rs:29` | Every entry finite (the `margin_db` rule) |
| `check_bounded_channel` | `native/core/src/analysis/comms/telemetry.rs:42` | Every entry finite, ≥ 0, and (when a max is given) ≤ max — the fill/rate rules |
| `check_cumulative_channel` | `native/core/src/analysis/comms/telemetry.rs:63` | Cumulative channel finite, non-negative, non-decreasing |
| `acceptance_epoch` | `native/core/src/analysis/comms/metrics.rs:129` | Acceptance epoch of the stored bit at a cumulative-acceptance coordinate: first segment reaching it, linear inside it, LEFTMOST time on flat segments; fail-soft clamp past the final sample |
| `interp_cumulative` | `native/core/src/analysis/comms/metrics.rs:202` | Piecewise-linear interpolation of a cumulative channel at `t` (exact at sample instants; `partition_point` floor lookup) |

## Validation Rules

- Every metric entry point calls `CommsTelemetry::validate` first
  (`native/core/src/analysis/comms/telemetry.rs:134`) and propagates the
  error; every rejection message carries the `CommsTelemetry:` prefix
  and names the channel and index. Enforced invariants:
  - `times_s` non-empty, every entry finite, strictly increasing;
  - `capacity_bits` finite and strictly positive;
  - every channel (including `link_closed`) has exactly `times_s.len()`
    entries — no optional channels in v1;
  - `recorder_fill_bits` entries finite and within `[0, capacity_bits]`;
  - `generation_rate_bps` / `downlink_rate_bps` entries finite and ≥ 0;
  - `margin_db` entries finite (never a `−inf` fail-safe sentinel);
  - the three cumulative channels finite, non-negative, non-decreasing.
- The conservation identity is deliberately NOT a shape rule here — it is
  the producer invariant of `comms/simulation/flow.rs` (1e-12 relative
  test invariant; see [comms.md](comms.md), FROZEN Conventions).

## Cross-References

- Producer and frozen data-flow conventions (conservation identity,
  drop-new overflow, never-negative fill, ZOH window-edge quantization,
  drain gate, modem-absent fallback, determinism):
  `native/core/src/comms/simulation/` — [comms.md](comms.md)
- `AccessWindow` (consumed by `per_pass_volume`; window epochs are
  absolute `et` seconds):
  `native/core/src/analysis/access/computation.rs:69` —
  [analysis.md](analysis.md)
- Transport consumer: the `simulate-comms` `pass` rows carry the
  `per_pass_volume` attribution and the `step` rows mirror the telemetry
  channels one-to-one
  (`native/config/src/operations/comms.rs:2148` / `:2174` / `:2204`) —
  [comms.md](comms.md), Cross-References
- Sibling SoA telemetry contract and the conventions this page
  deliberately contrasts with (relative times, optional channels,
  wheel-major flat channels): [adcs-analysis.md](adcs-analysis.md)
- Validation coverage: `validation/VALIDATION_MATRIX.md`, section
  "Data Volume, Recorder, and Data-Flow Simulation (C6) Native Cases";
  `native/core/tests/comms_dataflow_c6.rs`
- Forward references: C7 power gating and C9 attitude-driven pointing
  enter the PRODUCER (the simulation service), not this contract;
  external cross-validation baselines arrive with C10
