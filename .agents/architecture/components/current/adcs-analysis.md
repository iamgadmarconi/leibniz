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
- **`AttitudeSource` fail-safe contract**: `q_bi_at` returning `None` (epoch
  outside the source span, degenerate data, non-finite intermediates) maps to
  a switching-function value of `f64::INFINITY` — no access. This preserves
  the Orekit-style `g` convention of `analysis/access/constraint.rs`
  (negative = access, positive = no access, zero = boundary; never panic).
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
- `native/core/src/analysis/adcs/pointing.rs` — pointing accuracy/stability metrics
- `native/core/src/analysis/adcs/agility.rs` — slew agility metrics
- `native/core/src/analysis/adcs/budgets.rs` — wheel/desat budget metrics
- `native/core/src/analysis/adcs/achieved_access.rs` — attitude sources,
  body-frame FOV constraint, three-tier achieved-access assessment (M11)
- `native/core/src/analysis/adcs/requirements.rs` — declared-requirement
  verdicts with margins (M11)
- `native/core/src/analysis/adcs/service.rs` — payload assessment
  request/service orchestration boundary (M11)

### Public Types
| Type | Location | Description |
|------|----------|-------------|
| `AdcsTelemetryView` | `native/core/src/analysis/adcs/telemetry.rs:103` | SoA view of one ADCS run (frozen M0 contract) |
| `ModeTransitionRecord` | `native/core/src/analysis/adcs/telemetry.rs:72` | Mode transition: `time_s`, from/to mode names, `q_from_bi`/`q_to_bi` |
| `DesatEventRecord` | `native/core/src/analysis/adcs/telemetry.rs:87` | Desaturation event: start/end times, momentum removed (N·m·s) |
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
| `AttitudeSource` | `native/core/src/analysis/adcs/achieved_access.rs:79` | Trait: queryable body-to-inertial attitude history; `q_bi_at(epoch_et)` returns `Option<Quat>` (`None` = unavailable, fail-safe) |
| `AttitudeChannel` | `native/core/src/analysis/adcs/achieved_access.rs:86` | Enum selecting the telemetry channel: `True` (`q_true_bi`) or `Commanded` (`q_ref_bi`) |
| `TelemetryAttitudeSource` | `native/core/src/analysis/adcs/achieved_access.rs:105` | `AttitudeSource` over a telemetry channel, anchored at `epoch0_et`; geodesic (shortest-arc) interpolation between knots, bitwise passthrough at exact knots |
| `FixedTargetProvider` | `native/core/src/analysis/adcs/achieved_access.rs:194` | `StateProvider` for a fixed inertial J2000 state (km, km/s); unbounded time span |
| `ReferenceOrbitProvider` | `native/core/src/analysis/adcs/achieved_access.rs:222` | `StateProvider` adapter over a `ReferenceOrbit` whose internal clock is seconds relative to `epoch0_et` |
| `BodyFovConstraint` | `native/core/src/analysis/adcs/achieved_access.rs:274` | `AccessConstraint` checking the target against a BODY-frame payload FOV via an `AttitudeSource` (flown/commanded attitude instead of an assumed pointing law); missing attitude → `INFINITY` |
| `AchievedAccessReport` | `native/core/src/analysis/adcs/achieved_access.rs:539` | Three-tier windows (geometric / achieved / optional within-budget) + lost intervals, lost duration, efficiency ratio |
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
| `TelemetryAttitudeSource::new` | `native/core/src/analysis/adcs/achieved_access.rs:113` | Build from a telemetry view, channel selection, and `epoch0_et` anchor (validates the view, normalizes each sample) |
| `BodyFovConstraint::new` / `from_payload` | `native/core/src/analysis/adcs/achieved_access.rs:289` / `:336` | Build from explicit FOV + body axes, or from a `PayloadSpec` (boresight and FOV must be declared) |
| `shrink_fov` | `native/core/src/analysis/adcs/achieved_access.rs:465` | Shrink a `FovGeometry` by an angular margin (rad); every shrunk half-angle must stay strictly positive |
| `compute_achieved_access` | `native/core/src/analysis/adcs/achieved_access.rs:567` | Three-tier achieved-access assessment over a telemetry span (frozen tier semantics above) |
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

Achieved access, requirements, and service (M11):

- `TelemetryAttitudeSource` interpolates **geodesically** between knots: the
  canonical shortest-arc relative rotation between the bracketing samples is
  scaled by the fractional time and applied on the right of the left knot —
  exact for constant-rate single-axis motion (e.g. an ideal nadir law over a
  circular orbit), which the closed-form milestone tests rely on. Exact-knot
  epochs return the stored (normalized) sample bitwise; span endpoints are
  inclusive; anything outside is `None`.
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
| `interval_difference` | `native/core/src/analysis/adcs/achieved_access.rs:502` | Set difference `a \ b` over chronological disjoint interval lists; segments ≤ `1e-12 s` dropped |
| `validate_unit_axis` / `require_fov_angle` | `native/core/src/analysis/adcs/achieved_access.rs:403` / `:419` | Unit-axis and FOV half-angle bounds (mirror `PayloadSpec::validate` exactly) |
| `orthonormal_completion` | `native/core/src/analysis/adcs/achieved_access.rs:431` | Deterministic unit vector orthogonal to the boresight (smallest-`|dot|` basis pick + Gram-Schmidt) |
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
  (`native/core/src/analysis/adcs/achieved_access.rs:289`)
- `TelemetryAttitudeSource::new` rejects non-finite `epoch0_et` and any
  degenerate (zero/non-finite norm) attitude sample
  (`native/core/src/analysis/adcs/achieved_access.rs:113`)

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
  "ADCS Foundations (M0) Native Cases" and
  "Payload Assessment and Achieved Access (M11) Cases"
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
