# ADCS Analysis — Current State

## Overview

The ADCS analysis component computes payload-performance metrics — pointing
accuracy/stability, slew agility, wheel momentum/torque/power budgets, and
(since M11) achieved-vs-geometric access with declared-requirement verdicts —
as pure, deterministic post-processing over the frozen `AdcsTelemetryView`
structure-of-arrays contract. M11 also adds the `PayloadAssessmentService`
orchestration boundary: one validated request bundling the flown telemetry, a
`PayloadSpec`, and optional per-metric configs, fanned out to the metric
packages and aggregated into a single `PayloadAssessmentReport`.

Layering rule: analysis is post-processing over the telemetry view and never
sees FSW concrete types. Whatever produces the telemetry (M4+ FSW/control
services) lowers its state into `AdcsTelemetryView`; the metric functions here
depend only on that view plus plain-number configs.

The post-hoc attitude sampling seam lives in
`analysis/adcs/attitude_source.rs`: the `AttitudeSource` trait — the
body-to-inertial attitude as a function of ABSOLUTE epoch (TDB `et`
seconds past J2000) — plus `TelemetryAttitudeSource`, which anchors the
relative `times_s` / `q_bi` channels of an `AdcsTelemetryView` at
an absolute epoch and slerps between samples, and the `AttitudeChannel`
enum selecting the true or commanded channel. It lives HERE because
comms depends on analysis, never the reverse. ADCS-M11 convergence:
this seam IS the single unified home. It was introduced by comms C9;
the ADCS-M11 `achieved_access` machinery originally carried its OWN
duplicate `AttitudeSource` / `TelemetryAttitudeSource` pair, and the
merge DELETED that duplicate and re-pointed `achieved_access.rs` at this
module. There is now exactly ONE attitude-sampling trait, consumed by
BOTH the comms C9 machinery (attitude-driven pointing loss, attitude-gated
contacts, the achieved-vs-geometric report) and the ADCS M11 achieved-vs-
geometric access assessment.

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

## FROZEN M11 Conventions

These decisions are frozen by M11 and violating them is a defect:

- **Three-tier access semantics** (`achieved_access.rs` module header and
  `compute_achieved_access`):
  - **geometric** = *ideal pointing*: the payload boresight flies the
    **commanded** telemetry attitude channel (`q_ref_bi`) exactly, with the
    declared FOV;
  - **achieved** = the **true** telemetry attitude channel (`q_true_bi`) with
    the declared FOV;
  - **within-budget** = the true attitude channel with the FOV **shrunk by the
    declared pointing accuracy** (`shrink_fov(fov, pointing.accuracy_rad())`);
    the tier is present only when the payload declares a
    `PointingRequirement`.
- **Access epoch axis is the telemetry epoch axis**: every window epoch is
  `epoch = epoch0_et + times_s`. The `TelemetryAttitudeSource` constructor is
  the named conversion point between relative telemetry seconds and ET. The
  `assess-payload` transport operation **freezes `epoch0_et = 0.0`**
  (`native/config/src/operations/assess.rs`), so its access epochs are
  simulation seconds.
- **`AttitudeSource` fail-safe contract**: `attitude_at` returning `Err`
  (epoch outside the source span, degenerate data, non-finite intermediates)
  is mapped by `BodyFovConstraint` to a switching-function value of
  `f64::INFINITY` — no access. This preserves the Orekit-style `g` convention
  of `analysis/access/constraint.rs` (negative = access, positive = no
  access, zero = boundary; never panic).
- **FSW-to-analysis seam stays `AdcsTelemetryView`**:
  `AocsSimulationResponse.telemetry`
  (`native/core/src/adcs/simulation/service.rs`) already IS the SoA view —
  the plan's "telemetry adapter" is that field; no conversion layer exists or
  is needed. Analysis never imports FSW concrete types; the dependency
  direction (analysis never depends on the `adcs` FSW module) is frozen, and
  `PayloadAssessmentRequest` carries the view by value.
- **Requirement verdict order and margin sign** (`evaluate_requirements`):
  verdict order is `pointing_accuracy` (always), then `stability_rate_rms`,
  then `stability_drift` (each iff declared); `margin = required − achieved`
  with **positive = compliant** (zero margin passes); `achieved == None` (no
  qualifying window) fails the verdict with an undefined margin —
  compliance must be *demonstrated*.

## Native Core

### Source Files

- `native/core/src/analysis/adcs/mod.rs` — module wiring and re-exports
- `native/core/src/analysis/adcs/telemetry.rs` — frozen SoA telemetry contract
- `native/core/src/analysis/adcs/attitude_source.rs` — the SINGLE unified
  home for the post-hoc attitude sampling seam: the `AttitudeSource` trait,
  `TelemetryAttitudeSource`, and the `AttitudeChannel` enum. Used by both
  comms C9 link pointing-loss and ADCS M11 achieved-access (introduced by
  C9; the ADCS-M11 duplicate was deleted in the merge)
- `native/core/src/analysis/adcs/pointing.rs` — pointing accuracy/stability metrics
- `native/core/src/analysis/adcs/agility.rs` — slew agility metrics
- `native/core/src/analysis/adcs/budgets.rs` — wheel/desat budget metrics
- `native/core/src/analysis/adcs/achieved_access.rs` — body-frame FOV
  constraint, the `FixedTargetProvider` / `ReferenceOrbitProvider` state
  providers, and the three-tier achieved-access assessment (M11); imports
  the attitude-sampling seam (`AttitudeSource`, `TelemetryAttitudeSource`,
  `AttitudeChannel`) from `attitude_source.rs`
- `native/core/src/analysis/adcs/requirements.rs` — declared-requirement
  verdicts with margins (M11)
- `native/core/src/analysis/adcs/service.rs` — payload assessment
  request/service orchestration boundary (M11)

### Public Types
| Type | Location | Description |
|------|----------|-------------|
| `AdcsTelemetryView` | `native/core/src/analysis/adcs/telemetry.rs:103` | SoA view of one ADCS run (frozen M0 contract; optional `mtq_dipole_cmd_b_a_m2` channel — commanded total body dipole, A*m^2, empty = no magnetorquers) |
| `ModeTransitionRecord` | `native/core/src/analysis/adcs/telemetry.rs:72` | Mode transition: `time_s`, from/to mode names, `q_from_bi`/`q_to_bi` |
| `DesatEventRecord` | `native/core/src/analysis/adcs/telemetry.rs:87` | Desaturation event: start/end times, momentum removed (N·m·s) |
| `AttitudeSource` (trait) | `native/core/src/analysis/adcs/attitude_source.rs:55` | The SINGLE unified post-hoc attitude sampling seam (`Send + Sync + core::fmt::Debug`, object safe), used by BOTH comms C9 and ADCS M11: `attitude_at(epoch_et_s) -> LeibnizResult<Quat>` — the body-to-inertial quaternion (scalar-first Hamilton) at an ABSOLUTE TDB `et` epoch — and inclusive `time_bounds() -> (f64, f64)`. Contract: fail EXPLICITLY (`LeibnizError::validation`) for genuinely out-of-range epochs, never silently clamp; `attitude_at` must be continuous inside the bounds (the comms access engine Brent-refines switching functions built on this source) |
| `TelemetryAttitudeSource` | `native/core/src/analysis/adcs/attitude_source.rs:85` | The SINGLE telemetry-backed source (one home; the old `achieved_access` copy was deleted in the merge): absolute sample epochs (`epoch_et_s + times_s[i]`, strictly increasing) + one quaternion per sample. FROZEN node-hit contract: a queried epoch exactly equal to a stored sample time returns the stored quaternion BIT-EXACTLY (no interpolation round-trip); strictly-between epochs slerp along the shortest arc; single-sample sources are legal (bounds collapse to one instant) |
| `AttitudeChannel` | `native/core/src/analysis/adcs/attitude_source.rs:69` | Enum selecting the telemetry channel a `TelemetryAttitudeSource` reads: `True` (`q_true_bi`) or `Commanded` (`q_ref_bi`). Lives in `attitude_source.rs` (moved here in the merge) |
| `PointingReference` | `native/core/src/analysis/adcs/pointing.rs:28` | Enum: `CommandedAttitude` (q_ref channel) or `InertialDirection` (fixed unit vector) |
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
| `FixedTargetProvider` | `native/core/src/analysis/adcs/achieved_access.rs:68` | `StateProvider` for a fixed inertial J2000 state (km, km/s); unbounded time span |
| `ReferenceOrbitProvider` | `native/core/src/analysis/adcs/achieved_access.rs:96` | `StateProvider` adapter over a `ReferenceOrbit` whose internal clock is seconds relative to `epoch0_et` |
| `BodyFovConstraint` | `native/core/src/analysis/adcs/achieved_access.rs:148` | `AccessConstraint` checking the target against a BODY-frame payload FOV via an `Arc<dyn AttitudeSource>` (flown/commanded attitude instead of an assumed pointing law); `attitude_at`'s out-of-span `Err` → `INFINITY` |
| `AchievedAccessReport` | `native/core/src/analysis/adcs/achieved_access.rs:439` | Three-tier windows (geometric / achieved / optional within-budget) + lost intervals, lost duration, efficiency ratio |
| `RequirementVerdict` | `native/core/src/analysis/adcs/requirements.rs:13` | One named requirement verdict: required, achieved (`Option`), margin = required − achieved (`Option`), pass flag |
| `RequirementsReport` | `native/core/src/analysis/adcs/requirements.rs:28` | Verdicts in the frozen declaration order + `all_pass` aggregate |
| `AccessAssessmentSpec` | `native/core/src/analysis/adcs/service.rs:45` | Achieved-access inputs: observer/target providers, ET time span, sample step, `AccessConfig` |
| `PayloadAssessmentRequest` | `native/core/src/analysis/adcs/service.rs:61` | `Validatable` request: telemetry view (by value), `PayloadSpec`, `epoch0_et`, optional per-metric configs (absent = metric skipped) |
| `PayloadAssessmentReport` | `native/core/src/analysis/adcs/service.rs:132` | Aggregate report: payload name + optional pointing/agility/budgets/access/requirements sections |
| `PayloadAssessmentService` | `native/core/src/analysis/adcs/service.rs:148` | Orchestration boundary (unit struct) for the M11 payload assessment |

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
| `TelemetryAttitudeSource::from_samples` | `native/core/src/analysis/adcs/attitude_source.rs:102` | Build from raw samples — `times_s` RELATIVE to `epoch_et_s`, quaternions scalar-first Hamilton body-to-inertial. Validation: `epoch_et_s` finite; both channels non-empty, parallel (equal length); times finite and strictly increasing on BOTH the relative axis and the stored absolute axis `epoch_et_s + times_s[i]` (a large epoch can round adjacent shifted times onto one f64 value — guarded explicitly); every quaternion finite and unit within `1e-9` |
| `TelemetryAttitudeSource::new` | `native/core/src/analysis/adcs/attitude_source.rs:165` | Build from the TRUE-attitude channel of a telemetry view anchored at `epoch_et_s`: delegates to `from_view_channel(view, AttitudeChannel::True, epoch_et_s)` |
| `TelemetryAttitudeSource::from_view_channel` | `native/core/src/analysis/adcs/attitude_source.rs:176` | The channel-selecting constructor: build from a telemetry view, an `AttitudeChannel::{True, Commanded}` selection (`AttitudeChannel` lives in `attitude_source.rs`), and the `epoch_et_s` anchor; calls `AdcsTelemetryView::validate` first, then delegates to `from_samples` — the frozen M0 contract is consumed read-only, never extended |
| `TelemetryAttitudeSource::attitude_at` (`AttitudeSource` impl) | `native/core/src/analysis/adcs/attitude_source.rs:196` | Node hits return the stored quaternion BIT-EXACTLY (frozen); epochs within `ATTITUDE_CONTAINMENT_TOL_S` (1e-6 s) of the bounds clamp onto the edge node; anything farther out (including NaN — negated containment form) is a loud validation error (`Err`) naming the epoch and bounds; strictly-between epochs slerp (`quat_slerp`) with `u` strictly inside `(0, 1)` |
| `TelemetryAttitudeSource::time_bounds` (`AttitudeSource` impl) | `native/core/src/analysis/adcs/attitude_source.rs:230` | Inclusive absolute-epoch bounds — the first/last stored epoch |
| `BodyFovConstraint::new` / `from_payload` | `native/core/src/analysis/adcs/achieved_access.rs:163` / `:210` | Build from explicit FOV + body axes, or from a `PayloadSpec` (boresight and FOV must be declared) |
| `shrink_fov` | `native/core/src/analysis/adcs/achieved_access.rs:365` | Shrink a `FovGeometry` by an angular margin (rad); every shrunk half-angle must stay strictly positive |
| `compute_achieved_access` | `native/core/src/analysis/adcs/achieved_access.rs:467` | Three-tier achieved-access assessment over a telemetry span (frozen tier semantics above) |
| `evaluate_requirements` | `native/core/src/analysis/adcs/requirements.rs:64` | Declared `PointingRequirement` vs assessed `PointingReport` → per-limit verdicts in the frozen order |
| `PayloadAssessmentService::assess` | `native/core/src/analysis/adcs/service.rs:158` | Validate the request, fan out to configured metric packages, aggregate the report (`run_observed("adcs.assess_payload")`) |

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

Achieved access, requirements, and service (M11):

- The unified `TelemetryAttitudeSource` (in `attitude_source.rs`) interpolates
  **geodesically** between knots: the canonical shortest-arc relative rotation
  between the bracketing samples is scaled by the fractional time and applied
  on the right of the left knot — exact for constant-rate single-axis motion
  (e.g. an ideal nadir law over a circular orbit), which the closed-form
  milestone tests rely on. Exact-knot epochs return the stored (normalized)
  sample bitwise; span endpoints are inclusive; a genuinely out-of-span epoch
  is an `Err` that `BodyFovConstraint` maps to the fail-safe `INFINITY`.
- `BodyFovConstraint::g` rotates the observer→target direction into the body
  frame with `quat_rotate_inv(q_bi, ·)` and evaluates the shared
  `fov_boundary_offset` in the canonical scan sensor frame (boresight
  `[-1, 0, 0]`); the along-track slot is the declared `reference_b` (required
  for rectangular FOVs) or a deterministic orthonormal completion (circular
  result is completion-invariant).
- Lost intervals are the chronological set difference geometric − achieved
  (`interval_difference`); `efficiency = achieved/geometric` total duration,
  `None` when the geometric duration is zero.
- `PayloadAssessmentService::assess` metric selection: pointing runs iff the
  payload declares a boresight (accuracy/stability limits are lifted from the
  payload's `PointingRequirement`); agility/budgets/access run iff their
  configs are supplied; requirements verdicts are emitted iff the payload
  declares a pointing requirement AND the pointing report was computed.

### Internal API
| Function | Location | Description |
|----------|----------|-------------|
| `error_series` | `native/core/src/analysis/adcs/pointing.rs:143` | Error decomposition against validated inputs |
| `validate_config` | `native/core/src/analysis/adcs/pointing.rs:115` | Normalize/validate boresight, reference direction, requirements |
| `settle_time` | `native/core/src/analysis/adcs/agility.rs:202` | Settle-with-hold detection for one segment |
| `assess_wheel` | `native/core/src/analysis/adcs/budgets.rs:201` | Budget metrics for a single wheel column |
| `summarize_desat` | `native/core/src/analysis/adcs/budgets.rs:300` | Desat cadence summary over the event log |
| `ATTITUDE_CONTAINMENT_TOL_S` | `native/core/src/analysis/adcs/attitude_source.rs:42` | Module-private. 1e-6 s epoch-containment slack — same value and rationale as the `pub(crate)` `TRAJECTORY_CONTAINMENT_TOL_S` in `comms/link/service.rs`, RE-DECLARED here because analysis must never import comms (the layering rule outranks the single-home rule across layer boundaries) |
| `UNIT_QUAT_TOL` | `native/core/src/analysis/adcs/attitude_source.rs:32` | Module-private. 1e-9 unit-norm tolerance for accepted quaternions — the same value as the frozen telemetry-contract `QUAT_UNIT_TOL` |
| `interval_difference` | `native/core/src/analysis/adcs/achieved_access.rs:402` | Set difference `a \ b` over chronological disjoint interval lists; segments ≤ `1e-12 s` dropped |
| `validate_unit_axis` / `require_fov_angle` | `native/core/src/analysis/adcs/achieved_access.rs:303` / `:319` | Unit-axis and FOV half-angle bounds (mirror `PayloadSpec::validate` exactly) |
| `orthonormal_completion` | `native/core/src/analysis/adcs/achieved_access.rs:331` | Deterministic unit vector orthogonal to the boresight (smallest-`|dot|` basis pick + Gram-Schmidt) |
| `limit_verdict` | `native/core/src/analysis/adcs/requirements.rs:41` | Build one verdict from a limit and an optional achieved value (`None` achieved fails) |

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
- `TelemetryAttitudeSource::from_samples`: finite `epoch_et_s`;
  non-empty, equal-length parallel channels; finite strictly increasing
  times on both the relative and the stored absolute axis; every
  quaternion finite and unit within `1e-9` — every rejection names the
  field/index and bound
  (`native/core/src/analysis/adcs/attitude_source.rs:102`);
  `TelemetryAttitudeSource::from_view_channel` (and `new`, which delegates
  to it) additionally runs `AdcsTelemetryView::validate` first (`:176`)
- `TelemetryAttitudeSource::attitude_at`: epochs beyond
  `ATTITUDE_CONTAINMENT_TOL_S` (1e-6 s) outside the inclusive bounds —
  including NaN — are `Err` validation errors naming the epoch and bounds;
  the source never silently clamps a genuinely out-of-range epoch
  (`native/core/src/analysis/adcs/attitude_source.rs:196`)
- `PayloadAssessmentRequest::validate` gates
  (`native/core/src/analysis/adcs/service.rs:80`): telemetry and payload
  re-validated; `epoch0_et` finite; a declared pointing requirement without a
  payload `boresight_b` is rejected as uncheckable (`service.rs:84`); with an
  access spec — `sample_step_s` finite and strictly positive
  (`service.rs:93`), `time_span_et` finite and strictly increasing
  (`service.rs:101`), the span must lie **inside the telemetry epoch span**
  `[epoch0_et + times_s.first, epoch0_et + times_s.last]` (`service.rs:111`),
  and the payload must declare both `boresight_b` and `fov`
  (`service.rs:117`)
- `compute_achieved_access` re-checks the same preconditions at the function
  boundary (`native/core/src/analysis/adcs/achieved_access.rs:579`):
  telemetry/payload validate, finite increasing `time_span`, finite
  `epoch0_et`, span-inside-telemetry
- `shrink_fov` requires a finite non-negative margin and every shrunk
  half-angle to stay **strictly positive** — a pointing budget that consumes
  the whole FOV is rejected
  (`native/core/src/analysis/adcs/achieved_access.rs:465`)
- `BodyFovConstraint::new`: boresight (and optional reference) must be finite
  unit vectors within `1e-9`, reference orthogonal to boresight within
  `1e-9`; FOV half-angles in the open interval `(0, π/2)` (exactly the
  `PayloadSpec::validate` bounds); rectangular FOVs require `reference_b`
  (`native/core/src/analysis/adcs/achieved_access.rs:163`)

## Cross-References

- Frozen quaternion convention and helpers (`quat_error`, `quat_angle`,
  `quat_rotation_vector`, `quat_rotate`):
  `native/core/src/math/numerics/quaternion.rs` — see
  [attitude.md](attitude.md)
- Hardware specs that the service layers map into `WheelBudgetConfig`
  (`ReactionWheelSpec` etc.): `native/core/src/mission/attitude.rs` — see
  [attitude.md](attitude.md)
- Payload declaration consumed by M11 (`PayloadSpec` with
  boresight/reference/FOV/`PointingRequirement`):
  `native/core/src/mission/spacecraft.rs`; `FovGeometry` single home:
  `native/core/src/mission/fov.rs`
- Access machinery reused by the achieved-access tiers (`AccessConstraint`
  `g` convention, `StateProvider`, `compute_access`, `AccessConfig`,
  `AccessWindow`, the shared `fov_boundary_offset`):
  `native/core/src/analysis/access/` and
  `native/core/src/analysis/coverage/scan.rs` — see
  [analysis.md](analysis.md)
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
- M6 momentum manager producing the live `desat_events` channel
  (`native/core/src/adcs/control/momentum.rs`): [adcs.md](adcs.md)
- FSW closed loop whose `AocsSimulationResponse.telemetry` field is the
  frozen seam into this component
  (`native/core/src/adcs/simulation/service.rs`): [adcs.md](adcs.md)
- Transport surface for the `assess-payload` operation: DTO schema
  `native/config/src/dto/assess.rs`, operation wiring
  `native/config/src/operations/assess.rs` (freezes `epoch0_et = 0.0`),
  output shaping `native/config/src/output/assess.rs`, registry entry in
  `native/config/src/registry.rs`, CLI subcommand `leibniz assess`
  (`native/cli/src/main.rs`)
- Python facade: `python/src/leibniz/api/analysis/adcs.py`
  (`PayloadAssessment`, `PayloadAssessmentReport`, `compare_reports` over
  `leibniz._native.assess_payload`); worked example
  `examples/python/12_payload_pointing_assessment.py`
- Validation coverage: `validation/VALIDATION_MATRIX.md`, sections
  "ADCS Foundations (M0) Native Cases",
  "ADCS Attitude Coupling (C9) Native Cases", and
  "Payload Assessment and Achieved Access (M11) Cases";
  `native/core/tests/comms_adcs_coupling_c9.rs`,
  `native/core/tests/adcs_antenna_align_c9.rs`
- M12 external-comparison baselines shipped Leibniz-side (the external
  Basilisk / NASA-42 / Orekit halves are pending an external execution
  environment): `validation/VALIDATION_MATRIX.md`, section "High-Fidelity
  Field and External-Comparison Baselines (M12)"; artifacts
  `validation/baselines/leibniz_adcs/detumble_bdot.csv`,
  `validation/baselines/leibniz_adcs/gg_capture_libration.csv`
  (`validation/baselines/leibniz_adcs/README.md`),
  `validation/baselines/leibniz_rpo/lvlh_relative_state.csv`
  (`validation/baselines/leibniz_rpo/README.md`) and
  `validation/baselines/leibniz_fov/fov_access_windows.csv`
  (`validation/baselines/leibniz_fov/README.md`, the payload FOV
  access-window half of the plan's Orekit FieldOfViewDetector deliverable,
  guarded with an independent closed-form cone-crossing oracle by
  `native/core/tests/validation_baselines_fov_m12.rs`) — see
  [adcs.md](adcs.md) and [rpo.md](rpo.md), M12 sections
- Forward references: M3 wheel/RCS dynamics (vector momentum, RCS budget
  channels), M4+ FSW services producing the telemetry view, M11
  achieved-access and requirements reporting (the `AttitudeSource` seam
  landed early via comms C9 — see the convergence note in the Overview),
  M12 external attitude baselines
