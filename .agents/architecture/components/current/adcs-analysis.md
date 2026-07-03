# ADCS Analysis — Current State

## Overview

The ADCS analysis component computes payload-performance metrics — pointing
accuracy/stability, slew agility, and wheel momentum/torque/power budgets —
as pure, deterministic post-processing over the frozen `AdcsTelemetryView`
structure-of-arrays contract.

Layering rule: analysis is post-processing over the telemetry view and never
sees FSW concrete types. Whatever produces the telemetry (M4+ FSW/control
services) lowers its state into `AdcsTelemetryView`; the metric functions here
depend only on that view plus plain-number configs. Achieved-access and
requirements reporting arrive in M11; RCS (thruster) budget metrics arrive in
M3+ when RCS channels exist in the telemetry contract.

Quaternions are scalar-first Hamilton `[qw, qx, qy, qz]`, body->inertial, per
the frozen convention in `native/core/src/math/numerics/quaternion.rs` (see
[attitude.md](attitude.md)). Rotational units are SI: rad, rad/s, N·m, N·m·s,
W, kg·m².

## Frozen Telemetry Contract (M0)

The `pub` fields of `AdcsTelemetryView` are the frozen M0 data contract shared
by all metric packages:

- `times_s`: sample times in seconds, non-empty, finite, **strictly
  increasing**.
- Required per-sample channels parallel to `times_s`: `q_true_bi`, `q_ref_bi`
  (unit quaternions within `1e-9`), `omega_true_b_rad_s`.
- Optional channels use the convention **empty `Vec` == channel absent**:
  `omega_ref_b_rad_s`, `torque_cmd_b_nm`, `torque_achieved_b_nm`,
  `wheel_momentum_nms`, `wheel_torque_nm`.
- Wheel channels are **sample-major flat** arrays with `wheel_count` columns:
  index `[sample * wheel_count + wheel]`; they must have
  `len() == n_samples * wheel_count` entries (or be empty), and must be empty
  when `wheel_count == 0`.
- `mode_transitions: Vec<ModeTransitionRecord>`: sorted by `time_s`, inside
  the sampled span, each carrying the commanded attitude before/after the
  transition (`q_from_bi`, `q_to_bi`, unit quaternions).
- `desat_events: Vec<DesatEventRecord>`: finite, `start_time_s < end_time_s`,
  with `delta_momentum_nms` the momentum removed (N·m·s).

Since M6 the `desat_events` channel is populated by the LIVE closed loop:
the momentum manager (`native/core/src/adcs/control/momentum.rs`, see
[adcs.md](adcs.md)) emits one `DesatEventRecord` per closed hysteresis
window and the simulation telemetry recorder folds them in tick order.
Before M6 the channel only ever carried synthetic test data. This changes
nothing about the `AdcsTelemetryView` contract itself — the M0 shape,
validation rules, and `DesatSummary`/budget semantics are unchanged.

## Native Core

### Source Files

- `native/core/src/analysis/adcs/mod.rs` — module wiring and re-exports
- `native/core/src/analysis/adcs/telemetry.rs` — frozen SoA telemetry contract
- `native/core/src/analysis/adcs/pointing.rs` — pointing accuracy/stability metrics
- `native/core/src/analysis/adcs/agility.rs` — slew agility metrics
- `native/core/src/analysis/adcs/budgets.rs` — wheel/desat budget metrics

### Public Types
| Type | Location | Description |
|------|----------|-------------|
| `AdcsTelemetryView` | `native/core/src/analysis/adcs/telemetry.rs:103` | SoA view of one ADCS run (frozen M0 contract) |
| `ModeTransitionRecord` | `native/core/src/analysis/adcs/telemetry.rs:72` | Mode transition: `time_s`, from/to mode names, `q_from_bi`/`q_to_bi` |
| `DesatEventRecord` | `native/core/src/analysis/adcs/telemetry.rs:87` | Desaturation event: start/end times, momentum removed (N·m·s) |
| `PointingReference` | `native/core/src/analysis/adcs/pointing.rs:28` | Enum: `CommandedAttitude` (q_ref channel) or `InertialDirection` (fixed unit vector); `ModeTarget`/`TargetBody` arrive in M11 |
| `StabilityConfig` | `native/core/src/analysis/adcs/pointing.rs:38` | Sliding window length + optional rate-RMS (rad/s) and drift (rad) requirements |
| `PointingConfig` | `native/core/src/analysis/adcs/pointing.rs:49` | Body boresight, reference, optional accuracy requirement (rad), optional stability config |
| `PointingSample` | `native/core/src/analysis/adcs/pointing.rs:66` | Per-sample error: total/cross-boresight/about-boresight (rad); `total² = cross² + about²` for the commanded reference |
| `WorstWindow` | `native/core/src/analysis/adcs/pointing.rs:75` | Worst sliding-window statistic (window start time, value) |
| `PointingReport` | `native/core/src/analysis/adcs/pointing.rs:82` | Mean/RMS/max/p95, compliance fraction + intervals, worst rate-RMS/drift windows, pass flags |
| `AgilityConfig` | `native/core/src/analysis/adcs/agility.rs:27` | Settle tolerance (rad) and settle hold duration (s) |
| `SlewRecord` | `native/core/src/analysis/adcs/agility.rs:55` | Per-transition slew metrics: commanded angle, first entry, settle time, peak rate/torque, post-entry peak error |
| `AgilityReport` | `native/core/src/analysis/adcs/agility.rs:78` | All slews + max/mean settle time over settled slews |
| `WheelPowerParams` | `native/core/src/analysis/adcs/budgets.rs:15` | Power model: efficiency in (0, 1], idle draw (W) |
| `WheelBudgetConfig` | `native/core/src/analysis/adcs/budgets.rs:29` | Per-wheel capacities/inertias (plain numbers; empty Vec == unspecified) + optional power model |
| `WheelBudgetReport` | `native/core/src/analysis/adcs/budgets.rs:95` | Per-wheel peaks, momentum fraction, torque RMS/peak, saturation time/events, mean/peak power |
| `DesatSummary` | `native/core/src/analysis/adcs/budgets.rs:111` | Desat count, mean interval between events, total momentum removed |
| `BudgetReport` | `native/core/src/analysis/adcs/budgets.rs:121` | Per-wheel reports + desat summary + peak RSS wheel momentum |

### Public API
| Function / Method | Location | Description |
|--------------------|----------|-------------|
| `AdcsTelemetryView::validate` | `native/core/src/analysis/adcs/telemetry.rs:149` | Enforce every contract invariant listed above |
| `AdcsTelemetryView::len` / `is_empty` | `native/core/src/analysis/adcs/telemetry.rs:286` / `:291` | Number of samples / emptiness |
| `AdcsTelemetryView::wheel_momentum_at` | `native/core/src/analysis/adcs/telemetry.rs:299` | Momentum of `(sample, wheel)` via sample-major flat indexing |
| `AdcsTelemetryView::wheel_torque_at` | `native/core/src/analysis/adcs/telemetry.rs:307` | Torque of `(sample, wheel)` via sample-major flat indexing |
| `pointing_error_series` | `native/core/src/analysis/adcs/pointing.rs:196` | Per-sample error decomposition (see semantics below) |
| `assess_pointing` | `native/core/src/analysis/adcs/pointing.rs:237` | Aggregate accuracy/compliance/stability report |
| `assess_agility` | `native/core/src/analysis/adcs/agility.rs:112` | One `SlewRecord` per mode transition + settle aggregates |
| `assess_budgets` | `native/core/src/analysis/adcs/budgets.rs:157` | Wheel momentum/torque/power budgets + desat summary |

### Metric Semantics

Pointing (`pointing.rs`):

- Commanded-attitude reference: error quaternion `dq = q_ref⁻¹ ⊗ q_true`
  (`quat_error`), rotation vector `φ = quat_rotation_vector(dq)` in the
  reference body frame; `total = ‖φ‖`, `about = |φ·b̂|` (roll about the
  boresight), `cross = ‖φ − (φ·b̂)b̂‖`, so `total² = cross² + about²`.
- Inertial-direction reference: `total = cross` is the angle between the true
  inertial boresight `quat_rotate(q_true, b̂)` and the target direction;
  `about = 0` (roll about the boresight is unobservable from a direction).
- Statistics: arithmetic mean, RMS, max, and **nearest-rank p95**
  (`index = ceil(0.95 n) − 1` into the ascending sort).
- Compliance: a sample is compliant iff `total <= requirement`; compliant time
  sums the gaps whose **both endpoints** are compliant
  (pairwise-compliant-time rule); the fraction divides by the total span
  (needs ≥ 2 samples). Intervals are maximal runs of consecutive compliant
  samples.
- Stability: sliding windows anchored at each sample `i` with
  `t_i + window_s <= t_last`, covering samples in `[t_i, t_i + window_s]`;
  windows with < 2 samples are skipped. Window rate RMS is
  `sqrt(mean ‖ω_true − ω_ref‖²)` (`ω_ref` treated as zero when the channel is
  absent); window drift is the angle between the inertial boresight at the
  first and last window samples. Earliest anchor wins ties.

Agility (`agility.rs`) — segment-per-transition semantics:

- Transition `k` at `T_k` owns samples with `t ∈ [T_k, T_{k+1})`; the last
  segment runs through the final sample inclusive. All metrics of a slew come
  strictly from its own segment (no leakage).
- `commanded_angle_rad = quat_angle(quat_error(q_from_bi, q_to_bi))` — exact,
  independent of sampling.
- `time_to_first_entry_s`: first segment sample with error
  `θ <= settle_tolerance_rad`, minus `T_k`.
- `settle_time_s` (settle-with-hold): earliest sample time `t_s` from which
  every remaining segment sample stays within tolerance, requiring
  `t_s + settle_hold_s <= segment end time`; re-excursions push settling
  later; `None` when the error never holds or the hold window cannot fit.
- `post_entry_peak_error_rad`: max `θ` strictly after the first-entry time
  (overshoot indicator).
- Errors are recomputed here from `q_ref_bi`/`q_true_bi` so the module stays
  independent of the pointing package.

Budgets (`budgets.rs`):

- `peak_momentum_fraction = max |h| / max_momentum_nms[w]` (momentum fraction,
  `None` when capacities were not given).
- Saturation runs: a sample is saturated iff `|h| >= cap`; `saturated_time_s`
  sums gaps with both endpoints saturated; `saturation_events` counts maximal
  saturated runs.
- `torque_rms_nm = sqrt(mean τ²)` using the **arithmetic sample mean**, which
  equals the time-average only for uniform sampling (the M0 assumption).
- Wheel power model: `ω_w = h / inertia[w]`,
  `P = |τ · ω_w| / efficiency + idle_w`; computed only when a power model,
  wheel inertias, and the torque channel are all present.
- Desat summary: count, mean interval between consecutive event start times
  (`None` for < 2 events), `Σ |delta_momentum_nms|`.
- `total_momentum_rss_peak_nms = max_i sqrt(Σ_w h²)` — an **axis-agnostic RSS
  aggregate**: the M0 telemetry carries no wheel spin axes, so it upper-bounds
  and generally over-counts the true body-frame vector momentum magnitude
  (wheels can cancel geometrically); the true vector momentum arrives with the
  M3 dynamics work.

### Internal API
| Function | Location | Description |
|----------|----------|-------------|
| `error_series` | `native/core/src/analysis/adcs/pointing.rs:143` | Error decomposition against validated inputs |
| `validate_config` | `native/core/src/analysis/adcs/pointing.rs:115` | Normalize/validate boresight, reference direction, requirements |
| `settle_time` | `native/core/src/analysis/adcs/agility.rs:202` | Settle-with-hold detection for one segment |
| `assess_wheel` | `native/core/src/analysis/adcs/budgets.rs:201` | Budget metrics for a single wheel column |
| `summarize_desat` | `native/core/src/analysis/adcs/budgets.rs:300` | Desat cadence summary over the event log |

## Validation Rules

- Every metric entry point calls `AdcsTelemetryView::validate` first
  (`telemetry.rs:146`): non-empty strictly-increasing finite `times_s`;
  required channels parallel to `times_s`; optional channels parallel or
  empty; unit quaternions within `1e-9`; wheel channel lengths
  `n * wheel_count` (empty when `wheel_count == 0`); sorted in-span mode
  transitions with unit attitudes; desat events finite with
  `start_time_s < end_time_s`
- Pointing config: boresight and inertial reference direction must be finite
  unit vectors within `1e-9`; `accuracy_requirement_rad` finite > 0;
  `window_s` finite > 0 (`native/core/src/analysis/adcs/pointing.rs:115`)
- Agility config: `settle_tolerance_rad` finite > 0; `settle_hold_s` finite
  >= 0 (`native/core/src/analysis/adcs/agility.rs:36`)
- Budget config: each limit Vec empty or exactly `wheel_count` long with
  finite positive entries; power efficiency in `(0, 1]`; idle draw finite
  non-negative (`native/core/src/analysis/adcs/budgets.rs:45`)
- `assess_budgets` requires the `wheel_momentum_nms` channel when
  `wheel_count > 0` (`native/core/src/analysis/adcs/budgets.rs:164`)

## Cross-References

- Frozen quaternion convention and helpers (`quat_error`, `quat_angle`,
  `quat_rotation_vector`, `quat_rotate`):
  `native/core/src/math/numerics/quaternion.rs` — see
  [attitude.md](attitude.md)
- Hardware specs that the M4+ service layer will map into `WheelBudgetConfig`
  (`ReactionWheelSpec` etc.): `native/core/src/mission/attitude.rs` — see
  [attitude.md](attitude.md)
- Sibling analysis components (access/coverage): [analysis.md](analysis.md)
- M6 momentum manager producing the live `desat_events` channel
  (`native/core/src/adcs/control/momentum.rs`): [adcs.md](adcs.md)
- Validation coverage: `validation/VALIDATION_MATRIX.md`, section
  "ADCS Foundations (M0) Native Cases"
- Forward references: M11 achieved-access and requirements reporting, M12
  external attitude baselines
