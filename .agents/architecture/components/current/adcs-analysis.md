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

The comms C9 milestone adds the post-hoc attitude sampling seam
(`analysis/adcs/attitude_source.rs`): the `AttitudeSource` trait — the
body-to-inertial attitude as a function of ABSOLUTE epoch (TDB `et`
seconds past J2000) — and `TelemetryAttitudeSource`, which anchors the
relative `times_s` / `q_true_bi` channels of an `AdcsTelemetryView` at
an absolute epoch and slerps between samples. The comms C9 machinery
(attitude-driven pointing loss, attitude-gated contacts, the
achieved-vs-geometric report) consumes this seam; it lives HERE because
comms depends on analysis, never the reverse. ADCS-M11 convergence
note: this seam is shared with the ADCS branch's M11 `achieved_access`
machinery — comms C9 lands it first and generalizes the boolean FOV
cone to a gain-pattern margin; keep the trait surface identical when
the branches merge, and never fork a second attitude-sampling trait.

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

## Native Core

### Source Files

- `native/core/src/analysis/adcs/mod.rs` — module wiring and re-exports
- `native/core/src/analysis/adcs/telemetry.rs` — frozen SoA telemetry contract
- `native/core/src/analysis/adcs/attitude_source.rs` — NEW (C9).
  Post-hoc attitude sampling seam (`AttitudeSource` trait +
  `TelemetryAttitudeSource`)
- `native/core/src/analysis/adcs/pointing.rs` — pointing accuracy/stability metrics
- `native/core/src/analysis/adcs/agility.rs` — slew agility metrics
- `native/core/src/analysis/adcs/budgets.rs` — wheel/desat budget metrics

### Public Types
| Type | Location | Description |
|------|----------|-------------|
| `AdcsTelemetryView` | `native/core/src/analysis/adcs/telemetry.rs:103` | SoA view of one ADCS run (frozen M0 contract) |
| `ModeTransitionRecord` | `native/core/src/analysis/adcs/telemetry.rs:72` | Mode transition: `time_s`, from/to mode names, `q_from_bi`/`q_to_bi` |
| `DesatEventRecord` | `native/core/src/analysis/adcs/telemetry.rs:87` | Desaturation event: start/end times, momentum removed (N·m·s) |
| `AttitudeSource` (trait) | `native/core/src/analysis/adcs/attitude_source.rs:52` | NEW (C9). Post-hoc attitude sampling seam (`Send + Sync + Debug`, object safe): `attitude_at(epoch_et_s)` — the body-to-inertial quaternion (scalar-first Hamilton) at an ABSOLUTE TDB `et` epoch — and inclusive `time_bounds()`. Contract: fail EXPLICITLY (`LeibnizError::validation`) for genuinely out-of-range epochs, never silently clamp; `attitude_at` must be continuous inside the bounds (the comms access engine Brent-refines switching functions built on this source) |
| `TelemetryAttitudeSource` | `native/core/src/analysis/adcs/attitude_source.rs:71` | NEW (C9). Telemetry-backed source: absolute sample epochs (`epoch_et_s + times_s[i]`, strictly increasing) + one quaternion per sample. FROZEN node-hit contract: a queried epoch exactly equal to a stored sample time returns the stored quaternion BIT-EXACTLY (no interpolation round-trip); strictly-between epochs slerp along the shortest arc; single-sample sources are legal (bounds collapse to one instant) |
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
| `TelemetryAttitudeSource::from_samples` | `native/core/src/analysis/adcs/attitude_source.rs:88` | NEW (C9). Build from raw samples — `times_s` RELATIVE to `epoch_et_s`, quaternions scalar-first Hamilton body-to-inertial. Validation: `epoch_et_s` finite; both channels non-empty, parallel (equal length); times finite and strictly increasing on BOTH the relative axis and the stored absolute axis `epoch_et_s + times_s[i]` (a large epoch can round adjacent shifted times onto one f64 value — guarded explicitly); every quaternion finite and unit within `1e-9` |
| `TelemetryAttitudeSource::new` | `native/core/src/analysis/adcs/attitude_source.rs:152` | NEW (C9). Build from the true-attitude channel (`times_s`, `q_true_bi`) of a telemetry view anchored at `epoch_et_s`: calls `AdcsTelemetryView::validate` first, then delegates to `from_samples` — the frozen M0 contract is consumed read-only, never extended |
| `TelemetryAttitudeSource::attitude_at` (`AttitudeSource` impl) | `native/core/src/analysis/adcs/attitude_source.rs:164` | NEW (C9). Node hits return the stored quaternion BIT-EXACTLY (frozen); epochs within `ATTITUDE_CONTAINMENT_TOL_S` (1e-6 s) of the bounds clamp onto the edge node; anything farther out (including NaN — negated containment form) is a loud validation error naming the epoch and bounds; strictly-between epochs slerp (`quat_slerp`) with `u` strictly inside `(0, 1)` |
| `TelemetryAttitudeSource::time_bounds` | `native/core/src/analysis/adcs/attitude_source.rs:198` | NEW (C9). Inclusive absolute-epoch bounds — the first/last stored epoch |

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

Attitude source (`attitude_source.rs`, NEW in C9):

- **Node hits are bit-exact (frozen)**: `attitude_at` at an epoch exactly
  equal to a stored sample time short-circuits to the stored quaternion —
  no interpolation arithmetic ever touches it. The property composes with
  the frozen bit-exact endpoint behavior of `quat_slerp` (`u = 0`/`u = 1`
  return the endpoints bit-exactly), so the contract holds through both
  code paths.
- **Inter-node attitude is slerp (frozen)**: strictly between samples the
  attitude is the shortest-arc spherical linear interpolation of the two
  bracketing quaternions with `u = (t − t_i)/(t_{i+1} − t_i)` strictly
  inside `(0, 1)`; the bracketing index is a `partition_point` floor
  lookup over the strictly increasing absolute epochs.
- **Epoch anchoring**: `times_s` are stored pre-shifted onto the absolute
  axis (`epoch_et_s + times_s[i]`) at construction, so `attitude_at`
  never re-derives offsets; `time_bounds` is inclusive first-to-last.
- **Containment tolerance**: epochs within `ATTITUDE_CONTAINMENT_TOL_S`
  (1e-6 s) outside the bounds clamp onto the edge node — the same value
  and rationale as the comms `TRAJECTORY_CONTAINMENT_TOL_S` (absorb f64
  epoch-offset rounding without admitting genuinely out-of-range
  epochs); farther out fails explicitly per the trait contract.

### Internal API
| Function | Location | Description |
|----------|----------|-------------|
| `error_series` | `native/core/src/analysis/adcs/pointing.rs:143` | Error decomposition against validated inputs |
| `validate_config` | `native/core/src/analysis/adcs/pointing.rs:115` | Normalize/validate boresight, reference direction, requirements |
| `settle_time` | `native/core/src/analysis/adcs/agility.rs:202` | Settle-with-hold detection for one segment |
| `assess_wheel` | `native/core/src/analysis/adcs/budgets.rs:201` | Budget metrics for a single wheel column |
| `summarize_desat` | `native/core/src/analysis/adcs/budgets.rs:300` | Desat cadence summary over the event log |
| `ATTITUDE_CONTAINMENT_TOL_S` | `native/core/src/analysis/adcs/attitude_source.rs:39` | NEW (C9), module-private. 1e-6 s epoch-containment slack — same value and rationale as the `pub(crate)` `TRAJECTORY_CONTAINMENT_TOL_S` in `comms/link/service.rs`, RE-DECLARED here because analysis must never import comms (the layering rule outranks the single-home rule across layer boundaries) |
| `UNIT_QUAT_TOL` (attitude source) | `native/core/src/analysis/adcs/attitude_source.rs:29` | NEW (C9), module-private. 1e-9 unit-norm tolerance for accepted quaternions — the same value as the frozen telemetry-contract `QUAT_UNIT_TOL` |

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
- `TelemetryAttitudeSource::from_samples` (C9): finite `epoch_et_s`;
  non-empty, equal-length parallel channels; finite strictly increasing
  times on both the relative and the stored absolute axis; every
  quaternion finite and unit within `1e-9` — every rejection names the
  field/index and bound
  (`native/core/src/analysis/adcs/attitude_source.rs:88`);
  `TelemetryAttitudeSource::new` additionally runs
  `AdcsTelemetryView::validate` first (`:152`)
- `TelemetryAttitudeSource::attitude_at` (C9): epochs beyond
  `ATTITUDE_CONTAINMENT_TOL_S` (1e-6 s) outside the inclusive bounds —
  including NaN — are validation errors naming the epoch and bounds;
  the source never silently clamps a genuinely out-of-range epoch
  (`native/core/src/analysis/adcs/attitude_source.rs:164`)

## Cross-References

- Frozen quaternion convention and helpers (`quat_error`, `quat_angle`,
  `quat_rotation_vector`, `quat_rotate`):
  `native/core/src/math/numerics/quaternion.rs` — see
  [attitude.md](attitude.md)
- Hardware specs that the M4+ service layer will map into `WheelBudgetConfig`
  (`ReactionWheelSpec` etc.): `native/core/src/mission/attitude.rs` — see
  [attitude.md](attitude.md)
- Sibling analysis components (access/coverage): [analysis.md](analysis.md)
- `quat_slerp` (C9 extension of the quaternion single home):
  `native/core/src/math/numerics/quaternion.rs:323` — shortest-path
  spherical linear interpolation over `u` in `[0, 1]` with the FROZEN
  bit-exact endpoint property (`u = 0` / `u = 1` return the
  (sign-adjusted) endpoints BIT-EXACTLY — the `TelemetryAttitudeSource`
  node-hit contract builds on it); shortest path negates `q1` when the
  4-dot is negative (SIGN NON-CONTRACT: callers rely on the rotation,
  never the sign); returns `None` (rather than panicking) on non-finite
  input or `u` outside `[0, 1]`; falls back to normalized-linear
  interpolation (nlerp) when the endpoint dot deficit is below `1e-12`
  (near-identical endpoints, where the `sin(θ)` slerp weights are
  ill-conditioned) — see [attitude.md](attitude.md) for the quaternion
  home
- Comms C9 consumers of the `AttitudeSource` seam:
  `AttitudePointing` (`comms/link/pointing.rs`) holds an
  `Arc<dyn AttitudeSource>`, `ContactRequest.attitude` drives the
  attitude-gated contact run, and the achieved-vs-geometric report
  pairs the two runs — [comms.md](comms.md) and
  [comms-analysis.md](comms-analysis.md)
- Validation coverage: `validation/VALIDATION_MATRIX.md`, sections
  "ADCS Foundations (M0) Native Cases" and
  "ADCS Attitude Coupling (C9) Native Cases";
  `native/core/tests/comms_adcs_coupling_c9.rs`,
  `native/core/tests/adcs_antenna_align_c9.rs`
- Forward references: M3 wheel/RCS dynamics (vector momentum, RCS budget
  channels), M4+ FSW services producing the telemetry view, M11
  achieved-access and requirements reporting (the `AttitudeSource` seam
  landed early via comms C9 — see the convergence note in the Overview),
  M12 external attitude baselines
