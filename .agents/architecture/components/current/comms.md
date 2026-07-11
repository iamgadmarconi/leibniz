# Comms — Current State

## Overview

The comms component provides the C0 communications foundations, the C1
static link budget, the C2 RF-feasible contact windows, the C3
atmospheric RF propagation integration, the C4 modem layer, the C5
inter-satellite links + bent-pipe relay paths, the C6 data-volume /
recorder / data-flow simulation layer, the C7 power subsystem +
transmit gating extension, the C8 contact-scheduling layer with
station contention, the C9 ADCS attitude coupling, and the C10 user
surface plus external validation. C0: the frozen
dB/unit-convention home (`comms/link/units.rs`), the closed antenna
gain-pattern enum (`comms/link/pattern.rs`), the ground-terminal composition
(`comms/network/terminal.rs`), and the spacecraft RF hardware spec home
(`mission/comms.rs`) attached to `Spacecraft` via `Spacecraft::with_comms`.
C1 adds the static link-budget chain (`comms/link/budget.rs`: EIRP →
FSPL/atmospheric/polarization → G/T → C/N0 → Eb/N0 → margin, every step a
named `LinkBudgetBreakdown` field), the polarization-mismatch single home
(`comms/link/polarization.rs`), and the pass-evaluation application service
(`comms/link/service.rs`: `LinkAnalysisService` evaluating one
unidirectional link at every instant of a deterministic sample grid over a
propagated trajectory), surfaced as the `comms-link-budget` operation
(transport wiring in `native/config`, CLI `leibniz comms link-budget` — see
Cross-References). Everything under `native/core` is domain code: no serde,
no PyO3, no bindings.

C2 adds RF-feasible contact windows on top of C1: a contact is elevation
mask AND link closure AND any optional extra constraints, refined by the
UNCHANGED access engine (`compute_access` samples the composite max-`g`
switching function and Brent-refines the crossings — no engine changes).
`comms/constraints/link_closure.rs` contributes `LinkClosureConstraint`
(the frozen switching function `g = closure_threshold_db − margin_db`),
`comms/contacts.rs` the `ContactService` application layer producing the
windows plus a per-sample contact series (topocentric az/el/range,
range-rate with positive = opening, first-order Doppler, margin), and
`comms/modem/doppler.rs` the modem-home `doppler_shift_hz` placeholder (C4
grows Doppler rate, receiver tracking limits, and MODCOD in the same home).
Transport gains the `comms-contacts` operation (CLI `leibniz comms
contacts`) and closes the documented constraint-DTO JSON gap: the
`line_of_sight` and `occlusion` variants of `AccessConstraintDto` in
`dto/analysis.rs` with the central-body source-frame lowering rule (see
Cross-References).

C3 makes the link chain atmosphere-aware: the `LinkSample.atmospheric_db`
term is now supplied per sample by the `environment/rf` single home
(documented in [environment.md](environment.md), section "RF Propagation
Module (C3)") — elevation and frequency dependent, selected by the new
`rf_propagation: RfPropagationConfig` field on `LinkBudgetRequest` (and by
extension `ContactRequest`) and the `LinkClosureConstraint::with_rf_propagation`
builder. `FreeSpaceOnly` (the default at every surface) reproduces the
C1/C2 free-space behavior BIT-IDENTICALLY; `ItuAnalytic` composes
ITU-R P.676-style gaseous and P.838/P.618-style rain attenuation. The
contact series gains the `atmospheric_db` column, and transport gains the
optional `rf_propagation` DTO block on both comms operations. The frozen
chain order, the `LinkSample` seam shape, and the access engine are all
UNCHANGED.

C4 adds the modem layer — everything between the RF chain and the bit
stream — entirely inside the frozen `comms/modem/` single home: the
embedded MODCOD registry (`comms/modem/modcod.rs`: 10 CCSDS + 9 DVB-S2
entries with required Eb/N0, spectral efficiency, and information frame
size), BER/FER
math (`comms/modem/ber.rs`: log-domain interpolation of per-coding-scheme
reference curves with clamped extrapolation, and the numerically stable
`1 − (1 − BER)^frame_bits` frame-error conversion), ACM switching policies
(`comms/modem/acm.rs`: fixed MODCOD or threshold-with-hysteresis over a
most-robust-first ladder, strict inequalities, one rung per tick), the
request-boundary `ModemConfig` (`comms/modem/config.rs`), and the Doppler
RATE — the exact analytic time derivative of the frozen C2 shift via the
relative-acceleration projection — plus receiver `TrackingLimits`
(`comms/modem/doppler.rs`). `comms/constraints/doppler.rs` contributes
`DopplerTrackableConstraint` (tracking feasibility as an access switching
function). The two series gain new row columns: the C1 link series gains
`range_rate_km_s` / `doppler_hz` / `doppler_rate_hz_s`, the contact series
gains `doppler_rate_hz_s`, and BOTH gain the modem columns
`selected_modcod` / `achieved_info_rate_bps` (`None` when the request's
`modem` block is absent; the modem layer only READS `breakdown.cn0_dbhz`,
so every pre-C4 column is bit-identical with the modem present or absent).
The Doppler-rate spacecraft acceleration uses the analytic two-body
`central_mu_km3_s2` request field (`0.0` = force-free); the ground-side
acceleration uses the uniform-rotation model extracted per sample from the
body-fixed frame transform. Transport gains the optional `modem` /
`central_mu_km3_s2` blocks on both comms operations and `tracking_limits`
on `comms-contacts` (one `doppler_trackable` constraint per terminal, at
that terminal's resolved transmitting carrier).

C5 delivers the promised space-to-space topology on top of C1-C4, with
NO changes to the frozen chain order or the access engine. The closed
`LinkDirection` enum grows its promised `Crosslink` variant
(compile-break by design: every match site carries an explicit arm).
`comms/network/link.rs` contributes the end-agnostic link model —
`LinkEnd` (a trajectory-backed spacecraft RF chain or a ground terminal)
and `LinkSpec`, ONE unidirectional link between two ends whose direction
is DERIVED from the end kinds (ground-to-space = uplink, space-to-ground
= downlink, space-to-space = crosslink, ground-to-ground rejected), with
`to_link_budget_request` bridging ground-ended specs onto the C1 request
bit-identically. `mission/comms.rs` gains `TransponderSpec` (transparent
bent-pipe: named receive/transmit antennas, SIGNED carrier translation,
identity-only `gain_db`) carried by `CommsSubsystem.with_transponders`;
`comms/network/relay.rs` chains legs through named junction transponders
into `RelayPath` (equal junction subsystems, antenna wiring, carrier
translation consistency, one end-to-end rate/requirement pair — FROZEN
v1). `comms/link/units.rs` gains the transparent-transponder single home
`combined_cn0_dbhz` (`1/(c/n0)_total = sum of 1/(c/n0)_leg`, linear
domain — two equal legs cost exactly `10*log10(2)` dB).
`comms/crosslink.rs` computes RF-feasible ISL windows
(`OcclusionConstraint` AND `LinkClosureConstraint` through the unchanged
`compute_access`) plus a per-sample series with the C4 Doppler/modem
columns and an `occluded` flag; `comms/intervals.rs` is the
interval-intersection single home (`intersect_windows`/`intersect_all`);
`comms/relay.rs` runs every leg through its own engine (C2
`ContactService` for ground legs, C5 `CrosslinkContactService` for
crosslink legs), derives the end-to-end windows as the per-leg window
intersection gated on the Brent-refined closed intervals of the COMPOSED
end-to-end margin (the frozen closure rule applied end to end), and
composes the end-to-end series through `combined_cn0_dbhz`. Transport:
`comms-contacts` grows a mutually exclusive RELAY mode (see
Cross-References) — the station-mode surface is byte-identical.

C6 adds the data-volume layer on top of C2–C5, with NO changes to the
frozen chain order, the access engine, or the contact/relay services.
`mission/comms.rs` gains `RecorderSpec` — onboard recorder capacity /
initial fill, bits carried as `f64` (exact for integer counts up to
2^53; no integer bit type anywhere in the data-flow layer); documented
v1 deferral: the recorder is NOT attached to `CommsSubsystem`, it rides
the simulation request directly (no `with_recorder` builder in v1).
`comms/simulation/profile.rs` contributes the closed, fully
deterministic `DataGenerationProfile` enum (`ConstantRate` /
`DutyCycled` / `PiecewiseTimeline`; rates bit/s, times RELATIVE to the
simulation start with frozen boundary semantics — see FROZEN
Conventions). `comms/simulation/flow.rs` contributes the recorder
fill/drain march core `DataFlowSim` (borrowed `DataFlowInput`,
six-channel parallel `DataFlowOutput`, the `MAX_DATA_FLOW_SAMPLES` cap;
per step: min-clamp drain — never-negative fill, with pass-through
allowed within a step — then drop-new overflow applied AFTER the drain;
the conservation identity holds by construction).
`comms/simulation/service.rs` contributes the application layer
`CommsSimulationService` (`run_observed("comms.simulate", …)`) bridging
the C2 `ContactService` or the C5 `RelayContactService` (the two-variant
`ContactSource::Ground`/`Relay` source) into the march: the scheduled
drain rate is the C4 modem achieved information rate when the modem
layer is present, else the raw information bit rate (FER 0.0, ideal
coding; relay paths always use the path bit rate — no modem on relay
paths in v1), gated on response-window membership with BOTH endpoints
inclusive, and the marched channels are assembled into the
analysis-layer `CommsTelemetry` SoA (the new
[comms-analysis.md](comms-analysis.md) page documents the frozen
telemetry contract and the backlog/latency/pass-volume/overflow
metrics). The C6 v1 scope is IDEAL POINTING (the C9 attitude seam) and
— until C7 landed — no power gating. Transport gains the
`simulate-comms` operation (downlink-only v1; `pass` + `step` row kinds;
CLI `leibniz comms simulate` — a special case, the catalog name is not
comms-prefixed; see Cross-References).

C7 adds the power subsystem and transmit gating on top of C6, with NO
changes to the frozen chain order, the access engine, or the C6 march
semantics when power is absent: `mission/power.rs` is the power-spec
single home (`SolarArraySpec` with eclipse `shadow_fraction` +
incidence, `BatterySpec` with the DoD-floor home `floor_wh`, `LoadSpec`
base + named per-transmitter transmit loads, `PowerSubsystem`, and the
`Spacecraft.power`/`with_power` sibling seam);
`power/energy.rs` is the power-evaluation home (the math moved there
from `comms/simulation/power.rs` in power-plan milestone P0; the legacy
path was a pure re-export shim until power-plan milestone P7 DELETED it
as scheduled, along with the comms-root re-exports)
(`SOLAR_CONSTANT_W_M2`, `SECONDS_PER_HOUR`, `PowerFlowInput`,
`solar_input_w` through the frozen CYLINDRICAL `environment/eclipse`
shadow, `battery_delta_wh`/`battery_step_wh` with the min/max-assignment
clamp, and the frozen `transmit_gate_allows` rule); the march
(`DataFlowInput.power`), the service (`CommsSimulationRequest.power`
with the ground-downlink-only rules (f1)–(f4) and the solar-series
precompute), and the telemetry (the OPTIONAL five-field power group
plus grid-quantized `TransmitGateEvent` runs) all gain the optional
power surface — `None`/absent everywhere reproduces the C6 behavior
exactly (regression-locked). Transport: `simulate-comms` gains the
optional `power` block, four optional power `step`-row columns, and the
always-present `transmit_gate_event_count`/`transmit_gate_events`
summary keys. The full component page is [power.md](power.md); this
page carries the comms-side integration surface.

Power-plan milestone P7 upgraded the C7 power hook IN PLACE (goldens
byte-unchanged): the per-step power algorithm moved out of `flow.rs`
into the `power/simulation/transmit.rs` single home behind the
`TransmitPowerModel` trait — `DataFlowSim::run` keeps
`DataFlowInput.power: Option<PowerFlowInput>` as the ergonomic
energy-tier adapter (wrapping it in `EnergyBalanceModel`,
bit-identical to the pre-P7 inline math), and the new
`DataFlowSim::run_with_model` is the electrical-tier entry taking an
externally built model. The comms service selects the model per
fidelity tier (rule (f1') now accepts BOTH tiers of the closed
`PowerModelFidelity` enum; the `Electrical` tier precomputes a
`g_effective` series through the P7 flux single home
`evaluate_solar_flux_sample` in `power/simulation/flux.rs` — analytic
pointing only, ENFORCED by rule (f5): an Electrical-tier power block
combined with a C9 contact attitude source rejects loudly rather than
silently downgrading the array incidence to analytic pointing — and
marches the P2 EPS solve via `ElectricalModel`). The telemetry
power group gains two OPTIONAL electrical channels, `soc` and `bus_v`
(populated on the electrical tier only). The legacy
`comms/simulation/power.rs` shim and its comms-root re-exports are
DELETED; `power/energy.rs` is the only public home of the energy
math. Full P7 docs in [power.md](power.md), section "Coupled Comms
Transmit-Gate Upgrade (P7)".

C8 adds the contact-scheduling layer on top of C2–C7, with NO changes
to the frozen chain order, the access engine, or the contact/relay
services: `comms/scheduling/` is the new single home. Pairwise
spacecraft–station contact opportunities come from the rayon
`ContactBatchService` (`comms/scheduling/batch.rs`: one C2/C4 contact
search per item with per-item failure isolation, results in input
order, `MAX_CONTACT_BATCH_SIZE = 1_000`), reduced into
`ContactOpportunity` values by the frozen mean/peak achievable-rate
derivation (`opportunities_from_windows`: inclusive window membership,
the C4 `achieved_info_rate_bps` column when the modem layer is present,
else the raw information bit rate — the C6 fallback convention).
`comms/scheduling/scheduler.rs` schedules them greedily against
per-station antenna capacity: `GroundTerminalSpec` gains the C8
capacity fields (`antenna_count`, `setup_s`, `teardown_s` — never read
by the C1–C7 link chain, regression-locked), `StationCapacity` reads
them, and `GreedyPriorityScheduler` (v1 behind the `ContactScheduler`
strategy seam; a MILP/CP optimizer is the documented v2) processes
opportunities in the FROZEN total order with setup/teardown busy gaps,
per-spacecraft exclusivity (one transmit chain per spacecraft: the
placed contact intervals of one spacecraft never overlap across
stations or antennas), no preemption, and optional trimming with a
`min_contact_s` floor.
`comms/scheduling/metrics.rs` reduces a `Schedule` into
`ScheduleMetrics` (station utilization over a horizon, per-spacecraft
volumes, satisfaction/conflict counts). Transport gains the
`comms-schedule` operation (constellation propagation, row-major batch,
greedy schedule, `scheduled_contact`/`rejected_opportunity` rows; CLI
`leibniz comms schedule` via the `comms-{sub}` mapping), and
`simulate-comms` gains the optional `schedule` block —
`CommsSimulationRequest.schedule` gates the recorder drain to scheduled
INTERSECT link-closed intervals through the single-home
`intersect_windows`, realizing the frozen throughput convention
end-to-end (`comms-schedule` output feeds `simulate-comms` input);
`None`/absent reproduces the C6/C7 behavior bit-identically
(regression-locked). The scheduling layer is fully deterministic — no
RNG anywhere in C8.

C9 adds the ADCS attitude coupling on top of C2–C8, with NO changes to
the frozen chain order or the access engine: attitude-driven antenna
pointing replaces the IdealPointing zero angles through the SAME
`LinkSample` seam the chain has carried since C1.
`comms/link/pointing.rs` is the new pointing single home: `PointedEnd`
(which end of the unidirectional link carries the attitude-driven
spacecraft antenna), `AttitudePointing` (an `Arc` of the analysis-layer
`AttitudeSource` plus a unit `boresight_b` and the pointed end), and the
pub fns `off_boresight_rad` (the FROZEN atan2 angle between the
attitude-rotated body boresight and the line of sight, fallible and finite) and
`pointing_loss_db` (boresight gain minus off-axis gain through the
`GainPattern` surface). `LinkClosureConstraint` gains the optional
attitude path (`with_attitude_pointing`): `g` evaluates the C1 chain
with the attitude-driven off-boresight angle on the pointed end (the
other end stays ideal), propagating source or geometry errors, under
the FROZEN calling convention that the OBSERVER is the attitude-bearing
spacecraft; `PartialEq` compares the attitude source `Arc` by IDENTITY
(`Arc::ptr_eq`), never by value. `ContactRequest` gains the optional
`attitude` field (an `Arc` of the `AttitudeSource` trait object; `None`
= ideal pointing, the exact pre-C9 behavior, regression-locked),
validated for time-bounds containment of the request span (the
`TRAJECTORY_CONTAINMENT_TOL_S` reuse), and the contact series gains the
two pointing columns `off_boresight_rad` / `pointing_loss_db` (`None`
means ideal pointing). The attitude itself comes from the analysis
layer — the `AttitudeSource` trait + `TelemetryAttitudeSource` over the
frozen `AdcsTelemetryView` in `analysis/adcs/attitude_source.rs`
([adcs-analysis.md](adcs-analysis.md)) — and the achieved-vs-geometric
contact report is pure interval algebra in
`analysis/comms/achieved.rs` ([comms-analysis.md](comms-analysis.md));
comms depends on analysis, never the reverse. Closed-loop: the ADCS
guidance registry gains the `AntennaAlign` mode (point a body-frame
antenna boresight along a fixed inertial direction) AND the tracking
modes `GroundStationTrack` / `TargetTrack` (point the boresight at a
MOVING inertial target — link objectives drive attitude toward a
station) through the `GuidanceTargetQuery` env extension of
`GuidanceContext` ([adcs.md](adcs.md)); the closed-loop key oracle
(pass tracks a rotating-Earth station within controller settle bounds)
lives in `native/core/tests/adcs_ground_station_track_c9.rs`. Transport: `comms-contacts` and `simulate-comms`
gain the optional `attitude` block (`AttitudeTelemetryDto`: inline
`times_s` / `q_true_bi` / `epoch_et_s`); `comms-contacts` with attitude
runs the achieved-vs-geometric DOUBLE run, emitting the new
`geometric_contact` and `lost_interval` row kinds plus a per-station
efficiency summary; `simulate-comms` reports the top-level
`attitude_enabled` flag; relay mode and `comms-schedule` are explicitly
attitude-free in v1 (the crosslink series and relay legs stay
IdealPointing).

C10 adds the user surface and the external-validation baselines on top
of C0–C9, with NO changes to any core comms domain code: the surface
consumes the landed pub API as-is. The bindings crate gains the comms
DTO family (`native/bindings/src/types/comms/`: argument specs, modem,
power, and frozen result classes with numpy channels) and the four
compute entry points (`native/bindings/src/modules/comms/compute.rs`:
`compute_comms_link_budget`, `compute_comms_contacts`,
`simulate_comms`, `compute_comms_schedule` — each releasing the GIL via
`py.detach` and mapping `LeibnizError` through `to_py_err`); the python
package gains `leibniz/api/comms/` (declarative spec dataclasses in
`specs.py` lowering through `to_native()`, the `terminal_from_catalog`
DSN/ESTRACK catalog bridge, and the thin `CommsAnalyzer` orchestrator
in `analyzer.py`, exported from `leibniz.api`); examples 13/14 land in
both languages (examples 11/12 stay reserved for the in-flight ADCS
surface); and two committed golden baselines
(`validation/baselines/comms_c10_golden.json`,
`comms_c10_python_golden.json`, regenerated only via
`LEIBNIZ_REGEN_GOLDEN=1`) plus the DSN 810-005 external-validation
fixture (`native/core/tests/comms_dsn_link_budget_c10.rs`) pin the
Leibniz-side numbers pending external STK/GMAT comparison. Degrees at
the python boundary, radians in core; the full surface is documented in
the "Transport And User Surface (C10)" section below.

C12 makes executable link evaluation fallible and finite without changing the
frozen valid-input chain order or bits. `LinkSample` is now an
invariant-bearing value, pointing and gain evaluation reject invalid geometry,
and every FSPL, budget, margin, modem, switching, contact, crosslink, and relay
consumer propagates arithmetic failure before publishing windows or telemetry.
Numeric infinity is never a no-link or maximally violated sentinel in this
path; absence of a physical link remains a finite evaluated margin/window
outcome, while malformed geometry has no `Validated Link Evaluation`.

Consumers: C2, C3, C4, and C5 are now landed — `LinkClosureConstraint`
consumes `margin_db` through the frozen switching function
(atmosphere-aware since C3), the contact series consumes the topocentric
az/el/range (+ rates) single home in
`environment/frames/topocentric.rs` (documented in
[environment.md](environment.md)) and the constants in
`comms/link/units.rs`, the modem layer consumes `breakdown.cn0_dbhz`
(read-only), and the C5 crosslink/relay services consume the C1 budget,
the C2 contact engine, and the C4 Doppler home unchanged. C6 is landed —
the `achieved_info_rate_bps` column now feeds the frozen throughput
integral as the scheduled drain rate of the recorder march
(`comms/simulation/`), and `analysis/comms` consumes the resulting
`CommsTelemetry` ([comms-analysis.md](comms-analysis.md)). C7 is landed
— the transmit power gate rides the same march through
`PowerFlowInput`, consuming the `mission/power.rs` specs and the frozen
`environment/eclipse` cylindrical shadow
([power.md](power.md)); since power-plan P7 the march consumes the gate
through the `TransmitPowerModel` trait (`PowerFlowInput` stays the
ergonomic energy-tier adapter; `run_with_model` marches the electrical
tier). C9 is landed — attitude-driven off-boresight
angles inject through the same `LinkSample` seam without touching the
frozen chain order: the ground contact gate and series consume the
analysis-layer `AttitudeSource` seam, while the crosslink series and
relay legs stay IdealPointing (the documented v1 scope).
`analysis/coverage/station.rs` delegates all
ENU/elevation math to the topocentric home (see [analysis.md](analysis.md)).

## FROZEN Conventions

These conventions are frozen at C0 for the whole comms program; violations
are defects.

- **Units & dB discipline**: frequencies Hz, power W, temperatures K, rates
  bit/s; link chains are computed in dB via the named helpers `db(x)` /
  `undb(x)` in `comms/link/units.rs` (single home — no other file may
  duplicate them); range stays km everywhere with ONE named km-to-m
  conversion (`km_to_m`) inside FSPL. Time is TDB `et` seconds past J2000
  everywhere; UTC only at the SPICE boundary.
- **Link direction**: uplink = ground to space, downlink = space to ground,
  crosslink = space to space; every `LinkSpec` is unidirectional (a duplex
  link is two specs).
- **Margin sign**: `margin_db = achieved − required`; a link closes iff
  `margin_db >= closure_threshold_db`. The access switching function is
  `g = closure_threshold_db − margin_db` (g below zero = access, matching the
  existing `g < 0` = access convention). This form — not `required − achieved`
  — is the one consistent with the closure rule for any nonzero threshold:
  `g < 0` iff `margin_db > closure_threshold_db`. `LinkClosureConstraint` (C2)
  implements exactly this `g`.
- **Doppler sign**: `f_rx = f_tx · (1 − range_rate/c)` with range-rate
  positive = opening (matches the TCA/range conventions in `access` and the
  `range_rate_km_s` sign from `TopocentricFrame::azelrange_with_rates`).
- **Antenna frame**: `{position_b, boresight_b, reference_b}` body-frame
  vectors — `boresight_b` (pattern axis) and `reference_b` (polarization
  anchor) are mutually orthogonal unit vectors; `position_b` is the phase
  center in meters. Off-boresight angles feed `GainPattern`. The quaternion
  convention is inherited unchanged from the ADCS freeze: scalar-first
  Hamilton `[qw, qx, qy, qz]`, body-to-inertial, single home
  `native/core/src/math/numerics/quaternion.rs` — never add a second
  quaternion implementation.
- **Throughput**: `achieved_bits = ∫ rate(t)·(1 − FER(t)) dt` over
  scheduled ∩ link-closed intervals; framing/protocol overhead is a single
  efficiency factor (no protocol stack in v1).
- **Determinism**: the scheduler and data-flow sim are fully deterministic;
  any stochastic channel model draws from seeded substreams
  `splitmix64(seed ^ fnv1a64("comms.<model>"))` per the ADCS RNG convention
  (`math/rng.rs`). Bit-identical replay is a test invariant. The bit-frozen
  optimization RNG is never touched.
- **Single homes**: spacecraft RF hardware specs in `mission/comms.rs`;
  power specs in `mission/power.rs`; dB/link math in `comms/link/`; MODCOD
  tables in `comms/modem/`; RF propagation in `environment/rf/`; topocentric
  math in `environment/frames/topocentric.rs` (`coverage/station.rs`
  delegates — no duplicate ENU math).
- **Atmospheric term (C3)**: `atmospheric_db` in the `LinkSample` seam is
  supplied PER SAMPLE by the `environment/rf` model selected by
  `rf_propagation` — elevation and frequency dependent, always finite and
  at least 0.0, continuous in elevation (the 5 degree validity floor is a
  flat clamp). `FreeSpaceOnly` returns exactly 0.0 for every input and
  reproduces the C1/C2 free-space chain BIT-IDENTICALLY (a frozen
  regression invariant). Because the attenuation is never negative,
  contacts computed with atmosphere are always a SUBSET of the free-space
  contacts (containment + non-increasing total duration, a frozen property
  test). The seam shape and the frozen chain order are unchanged;
  since C9 the attitude-driven off-boresight angles inject through that
  same seam (ideal pointing remains the default).
- **Fallible finite link evaluation (C12)**: an executable `LinkSample`
  requires positive finite range, pointing angles in `[0, π]`, and finite
  nonnegative atmospheric loss. Gain, FSPL, pointing loss, every named budget
  term, modem output, relay composition, and link-closure switching value are
  finite on success. Invalid attitude/line-of-sight geometry and arithmetic
  overflow are typed errors propagated before any sample, access window,
  relay row, telemetry group, or transport response is published. The frozen
  C1/C3/C9/C10 chain order and all valid-input bits remain unchanged.
- **Doppler rate (C4)**: `doppler_rate_hz_s` is the EXACT time derivative
  of the frozen C2 shift — no finite differences: the range acceleration
  is the analytic relative-acceleration projection
  `rho_ddot = (|v_rel|² + r_rel·a_rel − rho_dot²)/rho`, and the rate is
  `−(f · km_to_m(rho_ddot) / c)`. The sign inherits from the shift: an
  increasingly-opening geometry (positive `rho_ddot`) gives a strictly
  negative rate. Acceleration model (documented v1): spacecraft = two-body
  point mass `−mu·r/|r|³` about the frame center (`central_mu_km3_s2 =
  0.0` = force-free), station = uniform rotation `omega × v_st` with
  `omega` extracted per sample from the body-fixed frame transform.
- **ACM hysteresis (C4)**: STRICT inequalities — step one rung up iff the
  current rung's `margin_db` is STRICTLY GREATER than `up_threshold_db`,
  one rung down iff STRICTLY LESS than `down_threshold_db`, hold otherwise
  (equality with either threshold HOLDS; a NaN margin holds fail-soft).
  ONE rung per decision tick, saturating at the ladder ends;
  `up_threshold_db` must be STRICTLY GREATER than `down_threshold_db` (an
  open hold band is the frozen no-chatter guarantee). Policies are
  stateless and pure: the caller threads `current_index` between samples.
- **Modem single home + ladder order (C4)**: MODCOD tables, BER/FER
  curves, ACM policies, and the Doppler shift/rate/tracking-limits math
  live ONLY in `comms/modem/` (the plan freeze). The MODCOD ladder is
  ordered MOST-ROBUST FIRST: strictly increasing
  `spectral_efficiency_bits_hz` along the ladder, index 0 = the most
  robust rung = the default ACM starting rung.
- **Achieved rate (C4)**: `achieved_info_rate_bps = symbol_rate ·
  spectral_efficiency · (1 − FER)` — the info rate times `(1 − FER)`,
  i.e. the per-sample integrand of the frozen throughput convention
  (C6 integrates it over scheduled ∩ link-closed intervals).
- **Crosslink direction (C5)**: crosslink = space to space. The closed
  `LinkDirection` enum delivered its promised `Crosslink` variant —
  every match site carries an explicit arm, never a wildcard, so the
  variant broke compilation at every site until each gained one (the
  registry idiom). A `LinkSpec`'s direction is DERIVED from its end
  kinds; ground-to-ground is a validation error.
- **Transparent-transponder composition (C5)**: the end-to-end C/N0 of a
  bent-pipe relay composes per-leg C/N0 in the LINEAR domain,
  `1/(c/n0)_total = sum over legs of 1/(c/n0)_leg`, through the single
  home `comms/link/units.rs::combined_cn0_dbhz` (two equal legs cost
  exactly `10·log10(2) = 3.010299956639812` dB). The reciprocal
  combination IS the transparent-with-fixed-gain model: per-leg budgets
  stay independent and `TransponderSpec.gain_db` is stored as model
  identity only (v1) — it never enters the chain.
- **Relay windows = per-leg intersection gated on the composed margin
  (C5)**: the end-to-end relay windows are the INTERSECTION of the
  per-leg closed windows (`comms/intervals.rs`, AND semantics — the
  geometry-and-per-leg-closure envelope) further intersected with the
  Brent-refined closed intervals of the COMPOSED transparent-transponder
  margin, so the frozen closure rule
  (`margin_db >= closure_threshold_db`) holds at every instant inside a
  relay window. The gate is necessary: two equal closing legs compose
  exactly `10·log10(2)` dB lower, so the per-leg intersection alone
  would report windows whose composed margin sits below the threshold at
  every sample. It is also sufficient: composed closure implies per-leg
  closure (the composed C/N0 is strictly below every leg's), so no
  genuinely closed instant is lost. The per-sample end-to-end
  `margin_db`/`closed` columns gate on the SAME composed margin and
  agree with the windows.
- **Crosslink legs are FreeSpaceOnly (v1, C5)**: a crosslink (space to
  space) `LinkSpec` MUST use `RfPropagationConfig::FreeSpaceOnly` —
  atmospheric models require a ground-anchored end to derive a
  station-local elevation (no local-up direction exists between two
  space ends). In the relay transport surface, `rf_propagation` is
  applied to ground-ended legs only and crosslink legs are forced to
  `FreeSpaceOnly`.
- **Crosslink frame-origin rules (C5)**: a crosslink request's two end
  trajectories must share ONE frame origin UNCONDITIONALLY
  (case-insensitive body comparison; validation rejection) — the series
  and constraints difference the two ends' raw states, and
  `StateProvider` normalizes AXES to J2000 while preserving each
  trajectory's own origin, so a mixed-origin pair (e.g. earth-centered
  vs moon-centered) would silently omit the body-to-body offset from
  every range/FSPL/Doppler/window value. Additionally (v1), ISL
  occlusion reuses `OcclusionConstraint`, whose default source frame is
  earth-centered J2000 — so a crosslink request with non-empty occluders
  requires BOTH end trajectories to be earth-centered (validation
  rejection); non-earth-centered ISL occlusion arrives with a later
  `with_source_frame` extension. An empty occluder list means the
  geometry is never blocked.
- **Conservation identity (C6)**: at every sample,
  `generated = downlinked + Δstored + dropped` — i.e.
  `cumulative_generated − cumulative_downlinked − cumulative_dropped −
  (fill − fill₀)` is zero up to f64 rounding. The per-step identity
  holds exactly in real arithmetic by construction of the march; the
  sampled identity is a 1e-12 RELATIVE test invariant
  (`1e-12 · max(1, cumulative_generated)`) at the flow, service, and
  integration levels.
- **Drop-new overflow (C6)**: overflow discards the NEWEST bits, applied
  AFTER the step's drain: `dropped = max(fill + generated − drained −
  capacity, 0)`. Dropped volume accrues in a dedicated running counter
  (`cumulative_dropped_bits`); a step's drop never exceeds that step's
  generated bits, so the ACCEPTED stream (`generated − dropped`) is
  non-decreasing (the latency metric relies on this).
- **Never-negative fill (C6)**: the drain is min-clamped,
  `drained = min(scheduled_rate · dt, fill + generated)`, so fill stays
  within `[0, capacity]` at every sample. Pass-through is ALLOWED within
  a step (documented v1 choice): bits generated within the step may be
  downlinked within the same step.
- **ZOH per sample with window-edge grid quantization (C6)**: rates and
  the closure gate are evaluated at each step-start sample and held
  across the step, so window edges falling between grid points quantize
  to the grid (documented v1 approximation, stated in both
  `comms/simulation/flow.rs` and the service).
- **Drain gate (C6)**: the recorder drains only while the link is
  closed, defined as membership in the C2/C5 response windows with BOTH
  endpoints inclusive (`t >= start_epoch_et && t <= end_epoch_et`).
- **Modem-absent fallback drain (C6)**: with no modem block the
  scheduled drain rate is the raw information bit rate (FER 0.0 — ideal
  coding); with a modem it is the C4 achieved information rate
  (`rate · (1 − FER)`), realizing the frozen throughput integrand.
  Relay sources ALWAYS use the path bit rate (no modem on relay paths in
  v1 — the C5 freeze).
- **Sim grid default = contact grid (C6)**: `sim_step_s = None` selects
  the source's own contact sample grid with INDEX-identical series
  lookup (`j = i`, no float math — the grids share the single-home
  `sample_count` grid-snap construction, never re-derived); an explicit
  `sim_step_s` marches its own grid with ZOH floor-index lookup into the
  source series, clamped to the series end. Grid times are always the
  PRODUCT `start + i·dt`, never repeated addition.
- **Profile time base + boundary semantics (C6)**: profile times are
  seconds RELATIVE to the simulation start (never absolute `et`; the
  service anchors the run). `DutyCycled` is anchored at `t = 0` and is
  ON iff `t.rem_euclid(period)` is STRICTLY less than
  `duty_fraction · period` — the exact ON-to-OFF edge is OFF (strict
  comparison), a period boundary is ON (remainder 0), and
  `duty_fraction = 1.0` is always ON. `PiecewiseTimeline` is a
  zero-order hold: rate 0.0 STRICTLY before the first knot, the new rate
  exactly AT a knot, the last rate held forever. Non-finite `t` is
  fail-soft 0.0 for every variant.
- **Telemetry channels all required (C6, amended by C7)**: every C6
  channel of `CommsTelemetry` is required and parallel to `times_s`;
  times are absolute TDB `et` seconds; `capacity_bits` is a scalar
  run-context field. C7 amends the original no-optional-channels
  statement with exactly ONE optional group: the five power fields
  follow the `AdcsTelemetryView` empty-Vec-means-absent convention (the
  group counts as present when ANY field is non-empty). See
  [comms-analysis.md](comms-analysis.md).
- **Determinism (C6)**: the data-flow layer is fully deterministic — NO
  RNG anywhere in C6; bit-identical replay of every f64 channel, gate
  flag, window epoch, and summary field is a test invariant at the flow,
  service, and integration levels (`to_bits` tolerance 0).
- **Transmit power gate (C7, trait-marched since P7)**: evaluated at
  step start and held across
  the whole step (ZOH — the same grid quantization as the C6 closure
  gate); transmitting is allowed iff the battery is STRICTLY above its
  depth-of-discharge floor (at exactly the floor the gate is OFF) AND
  the projected UNclamped with-transmit battery state at step end does
  not breach the floor (at-least comparison). A gated step suppresses
  the WHOLE step's drain; `transmit_gated[i] = true` means the link was
  closed and data was scheduled, power said no. The rule's single home
  is `power/energy.rs::transmit_gate_allows` (moved from the comms
  shim path in power-plan milestone P0). Since P7 the march consumes
  the gate through the `TransmitPowerModel` trait
  (`power/simulation/transmit.rs`): the `EnergyBalance` tier keeps
  this exact rule bit-identically; the `Electrical` tier preserves its
  SHAPE on SoC (step-start SoC strictly above the floor AND projected
  end-of-step SoC at least the floor) plus a no-shed/brownout arm on
  the with-transmit P2 EPS projection solve — see
  [power.md](power.md).
- **Start-full battery + exact clamp (C7)**: the battery starts FULL
  (at `capacity_wh`) at march start — the frozen v1 convention — and is
  clamped with the direct min/max ASSIGNMENT form to the closed
  interval `[floor_wh, capacity_wh]` EXACTLY by construction (the C6
  drop-new-clamp lesson); the DoD floor formula lives ONLY in
  `BatterySpec::floor_wh`.
- **Power absent means ungated (C7, regression-locked)**: with
  `power: None` on the request (or `power` absent on the JSON surface)
  the executed float operations of the march are BIT-IDENTICAL to the
  C6 march, the five telemetry power fields stay empty, the ungated
  path never queries the sun or the body registry, and the canonical
  `simulate-comms` example stays byte-locked to the C6 shape.
- **Solar input + cylindrical v1 eclipse (C7)**: `solar_input_w =
  solar_irradiance_w_m2(d) · area · cell_efficiency · incidence ·
  shadow_fraction` in exactly that factor order (bit-frozen), where
  `solar_irradiance_w_m2(d) = SOLAR_CONSTANT_W_M2 · (AU_KM / d)²` is the
  inverse-square irradiance at the spacecraft-to-sun range `d` (the
  house sun-flux convention shared with the SRP force/torque models),
  with the CYLINDRICAL binary shadow reused VERBATIM from
  `environment/eclipse` (conical is a documented future extension) —
  full conventions in [power.md](power.md).
- **Total processing order (C8)**: the greedy scheduler processes
  opportunities in the FROZEN comparator chain of
  `ContactOpportunity::total_order` — priority DESCENDING via
  `f64::total_cmp`, then `start_et_s` ascending, then `spacecraft_id`
  ascending, then `station_id` ascending, then `end_et_s`, then
  `mean_rate_bps`, then `peak_rate_bps` (each ascending). The chain
  compares EVERY field, so two opportunities that compare `Equal` are
  field-identical: any sort (stable or not) yields the same output
  sequence for any input permutation — the permutation-stability
  guarantee behind bit-identical replay. NO PREEMPTION: once placed, a
  contact is never displaced. Both `contacts` and `rejected` are
  emitted in this processing order.
- **Strict-overlap busy rule, touching allowed (C8)**: a scheduled
  contact occupies its antenna over
  `busy = [start_et_s − setup_s, end_et_s + teardown_s]`; two busy
  intervals `[s1, e1]` / `[s2, e2]` CONFLICT iff `s1 < e2 && s2 < e1` —
  TOUCHING endpoints (a teardown end exactly equal to the next setup
  start) do NOT conflict. Antennas are scanned `0..antenna_count`
  ascending and the opportunity is assigned to the FIRST conflict-free
  antenna (deterministic first-free assignment). Per-SPACECRAFT
  exclusivity (v1: one transmit chain per spacecraft): each spacecraft
  additionally keeps one occupancy list of its placed CONTACT intervals
  `[start, end]` (no spacecraft-side setup/teardown gaps — those model
  ground antenna reconfiguration), checked under the SAME
  strict-overlap rule, so one spacecraft is never double-booked across
  stations or antennas (touching allowed).
- **Trim rule with the `min_contact_s` floor (C8)**: only when built
  via `GreedyPriorityScheduler::with_trimming(min_contact_s)` (finite,
  strictly positive) may a blocked opportunity be shortened to free
  capacity: for each antenna ascending, the free gaps (complement of
  the busy intervals, ±∞ sentinels) are scanned in increasing time;
  each gap bounds the contact to `[max(start, gap_start + setup_s),
  min(end, gap_end − teardown_s)]`, further intersected with the
  spacecraft's free gaps (complement of its placed contact intervals,
  same sentinel construction, increasing time) giving the candidate
  `[cs, ce]`; the FIRST candidate (antenna ascending, then antenna gap
  time ascending, then spacecraft gap time ascending) with
  `ce − cs >= min_contact_s` is accepted (`trimmed = true`,
  rates/priority copied unchanged — mean/peak stay window-level
  statistics, a documented approximation — and
  `scheduled_volume_bits = mean_rate_bps · (ce − cs)`). Rejection
  reasons are FROZEN: `TrimBelowFloor` when trimming found at least one
  strictly positive candidate but none reached the floor; else
  `SpacecraftBusy` when the station had free capacity (a conflict-free
  antenna without trimming, or a strictly positive antenna-only trim
  candidate with trimming) that the spacecraft's own occupancy erased;
  else `NoFreeAntenna`.
- **Opportunity rate derivation (C8)**: `mean_rate_bps`/`peak_rate_bps`
  of a `ContactOpportunity` reduce the C4 contact series over the
  window with INCLUSIVE membership at both endpoints (the C6 gate
  convention): per sample the rate is `achieved_info_rate_bps` when the
  modem layer is present, else the raw information bit rate (the FROZEN
  modem-absent fallback); mean = plain arithmetic mean in series order
  CLAMPED to the peak (the one-ulp FP guard: a repeated-add sum over
  identical non-dyadic rates — the common high-margin modem case where
  every sample sits on the same BER-curve plateau — can round the mean
  one ulp above the true max, which would break the `mean <= peak`
  opportunity invariant), peak = the `f64::max` fold. A window containing NO series sample (a
  short Brent-refined window between grid samples) takes both from the
  single sample nearest the window midpoint, exact-distance ties to the
  EARLIER sample; an empty series alongside windows (unreachable
  through `ContactService`) falls back to the fallback rate —
  documented defensive path, never a panic.
- **Schedule drain gate = scheduled ∩ link-closed (C8)**: an optional
  `schedule` on `CommsSimulationRequest` (absolute `et` second
  `(start, end)` intervals) restricts the drain to scheduled INTERSECT
  link-closed intervals — the frozen throughput convention
  `achieved_bits = ∫ rate·(1 − FER)` over scheduled ∩ closed. The gate
  windows come from the single-home `intersect_windows`
  (`comms/intervals.rs`, never re-derived) applied to the RAW
  RF-feasible response windows (a-side) and the schedule intervals
  (b-side); with a schedule present the telemetry `link_closed` channel
  carries the composed DRAIN-ELIGIBILITY gate, `DataFlowSim` itself is
  unchanged, `response.windows` stays the RAW windows, and
  `summary.pass_count` counts them. Membership keeps BOTH endpoints
  inclusive at grid samples. `None` reproduces C6/C7 bit-identically
  (regression-locked); an EMPTY vec is valid and means zero scheduled
  contact time (the gate never opens); unsorted/overlapping intervals
  are defensively coalesced by the interval single home. The gate is
  SOURCE-AGNOSTIC (Ground AND Relay) and independent of the C7
  ground-only power gate.
- **Conflict/utilization arithmetic (C8)**: `satisfied_fraction =
  scheduled_count / (scheduled_count + rejected_count)`, exactly `0.0`
  (never NaN) at zero opportunities; `conflict_count = rejected.len()`
  (both v1 rejection reasons are contention outcomes — a future
  non-contention reason must revisit the line); per-station `busy_s`
  clips each contact's busy interval to the metrics horizon
  (`max(0, min(busy_end, h1) − max(busy_start, h0))`) and
  `utilization = busy_s / (antenna_count · (h1 − h0))`; station rows in
  INPUT order (zero-contact stations included), spacecraft rows over
  the UNION of scheduled and rejected ids sorted ascending
  (rejected-only spacecraft get an all-zero row).
- **`MAX_CONTACT_BATCH_SIZE` = 1_000 (C8)**: the contact-batch cap,
  per-item-cost calibrated like `MAX_BATCH_COVERAGE_SIZE` (one full
  contact search per item); empty batches return immediately with
  `wall_time_ms = 0` BEFORE `run_observed`, oversize rejects whole with
  the frozen "exceeds the supported limit" message. Item failures are
  isolated (`ContactBatchItemResult::Ok`/`Err`), results preserve input
  order, and results are bit-identical across thread counts (no
  cross-item float reduction). The `comms-schedule` transport chain
  mirrors the cap STRUCTURALLY (`spacecraft × ground_terminals` is
  exactly the batch item count), so both `validate` and `run` reject an
  oversized product before any propagation, with an anchored path. No
  RNG anywhere in the C8 scheduling layer — bit-identical replay is a
  test invariant.
- **`MAX_ANTENNA_COUNT` = 128 (C8)**: the single-home resource cap on
  the scheduling `antenna_count` (`comms/network/terminal.rs`),
  enforced by BOTH `GroundTerminalSpec::validate` and
  `StationCapacity::validate` — the scheduler allocates one occupancy
  list per antenna and scans all of them per opportunity, so the
  user-controlled cardinality is bounded like every other batch/sample
  cap (an unbounded value would OOM or hang the run instead of failing
  validation).
- **Off-boresight angle (C9/C12)**: the off-boresight angle of an
  attitude-driven spacecraft antenna is the angle between the
  attitude-rotated body boresight `quat_rotate(q_true_bi, boresight_b)`
  and the line-of-sight direction, computed in the numerically robust
  `atan2(‖u × los‖, u · los)` form — in `[0, π]`, scale-invariant in the
  line of sight. Non-finite/non-unit attitude or boresight, a degenerate or
  non-finite line of sight, and non-finite intermediate arithmetic return a
  typed error; `π` remains only a valid physical antiparallel angle and can
  therefore safely select a real tabulated back lobe. Single home
  `comms/link/pointing.rs::off_boresight_rad`; the quaternion convention
  is the frozen scalar-first Hamilton body-to-inertial single home
  (`math/numerics/quaternion.rs` — never a second implementation).
- **Attitude telemetry node hits are bit-exact; inter-node attitude is
  slerp (C9)**: a queried epoch exactly equal to a stored attitude
  sample time returns the stored quaternion BIT-EXACTLY (no
  interpolation round-trip); epochs strictly between nodes interpolate
  by spherical linear interpolation along the shortest arc (`quat_slerp`
  in the quaternion single home — its bit-exact endpoint property is
  frozen precisely so the node-hit contract can build on it). The
  `TelemetryAttitudeSource` contract lives on the analysis page
  ([adcs-analysis.md](adcs-analysis.md)); attitude sources fail
  EXPLICITLY for out-of-range epochs (never silently clamp), and the
  constraint layer propagates those errors without manufacturing a numeric
  switching value.

## Native Core

### Source Files

- `native/core/src/comms/link/units.rs` — dB math and link-budget unit
  constants (single home); C5 adds the transparent-transponder
  `combined_cn0_dbhz` combination helper here
- `native/core/src/comms/link/pattern.rs` — `GainPattern` closed enum with
  the C0 gain formulas; C12 makes executable gain evaluation fallible and
  finite while preserving valid formula bits
- `native/core/src/comms/link/pointing.rs` — NEW (C9). Attitude-driven
  pointing single home: `PointedEnd`, `AttitudePointing`, the FROZEN
  `off_boresight_rad` angle, and `pointing_loss_db`; both numeric evaluations
  are fallible and finite under C12
- `native/core/src/comms/link/budget.rs` — C1 static link-budget chain:
  `fspl_db`, `LinkDirection`, `LinkSample`, `LinkBudget`,
  `LinkBudgetBreakdown` (frozen chain order, frozen per-term test surface);
  C12 makes `LinkSample` invariant-bearing and breakdown construction
  fallible/finite
- `native/core/src/comms/link/polarization.rs` — polarization-mismatch
  single home: the frozen loss constants + `polarization_mismatch_db`
- `native/core/src/comms/link/service.rs` — `LinkAnalysisService` +
  `LinkBudgetRequest` / `LinkBudgetSamplePoint` / `LinkBudgetSeries`
  (pass evaluation over a propagated trajectory; atmosphere-aware since C3
  via the `rf_propagation` request field)
- `native/core/src/environment/rf/` — the C3 atmospheric RF propagation
  single home consumed by the chain (documented in
  [environment.md](environment.md), section "RF Propagation Module (C3)")
- `native/core/src/comms/constraints/mod.rs` — comms access-constraint home
  (C2): RF feasibility as `AccessConstraint` switching functions
- `native/core/src/comms/constraints/link_closure.rs` —
  `LinkClosureConstraint` (the RF link-closure switching function); C9
  adds the optional `AttitudePointing` attitude path
- `native/core/src/comms/constraints/doppler.rs` — C4
  `DopplerTrackableConstraint`: receiver Doppler/Doppler-rate tracking
  feasibility as an access switching function
- `native/core/src/comms/contacts.rs` — C2 contact search:
  `ContactRequest` / `ContactService` / `ContactResult` /
  `ContactSamplePoint` (windows + per-sample series; C4 Doppler-rate and
  modem columns; C9 optional `attitude` field and the two pointing
  columns)
- `native/core/src/comms/modem/mod.rs` — modem-layer home (C4 LANDED:
  MODCOD tables, BER/FER, ACM, `ModemConfig`, Doppler rate and tracking
  limits)
- `native/core/src/comms/modem/modcod.rs` — the embedded MODCOD table
  single home (`Modulation`, `CodingScheme`, `ModCod`, `ModCodRegistry`;
  10 CCSDS + 9 DVB-S2 entries)
- `native/core/src/comms/modem/ber.rs` — BER/FER single home:
  `ber_for_modcod` (log-domain curve interpolation) and
  `frame_error_rate` (stable `1 − (1 − BER)^frame_bits`)
- `native/core/src/comms/modem/acm.rs` — ACM policy seam: `AcmPolicy`
  trait, `AcmConfig` closed enum, `build_acm_policy` factory (registry
  idiom, no wildcard arm)
- `native/core/src/comms/modem/config.rs` — request-boundary
  `ModemConfig` (symbol rate + ladder ids + ACM config; single numeric
  validation source for the modem block)
- `native/core/src/comms/modem/doppler.rs` — the frozen Doppler home:
  first-order `doppler_shift_hz` (C2, bit-frozen) plus the C4
  `doppler_rate_hz_s` / `range_acceleration_km_s2` /
  `rotation_vector_j2000` extensions and `TrackingLimits`
- `native/core/src/comms/network/terminal.rs` — `GroundTerminalSpec`
  (station geometry + ground RF chain); C8 adds the scheduling-capacity
  fields `antenna_count` / `setup_s` / `teardown_s` (defaults 1 / 0.0 /
  0.0; never read by the C1–C7 link chain, regression-locked) and the
  single-home `MAX_ANTENNA_COUNT` resource cap (128)
- `native/core/src/comms/network/link.rs` — C5 end-agnostic link model:
  `LinkEnd` (spacecraft trajectory + RF chain, or ground terminal) and
  `LinkSpec` (ONE unidirectional link, direction derived from the ends,
  with the `to_link_budget_request` bridge onto the C1 request)
- `native/core/src/comms/network/relay.rs` — C5 bent-pipe `RelayPath`:
  legs chained through named junction transponders (equal junction
  subsystems, antenna wiring, carrier-translation consistency, one
  end-to-end rate/requirement pair — FROZEN v1)
- `native/core/src/comms/crosslink.rs` — C5 ISL contact search:
  `CrosslinkContactRequest` / `CrosslinkContactService` /
  `CrosslinkContactResult` / `CrosslinkSamplePoint` (occlusion AND link
  closure through the unchanged access engine; per-sample series with
  the C4 Doppler/modem columns and the `occluded` flag)
- `native/core/src/comms/intervals.rs` — C5 access-window interval
  intersection single home (`intersect_windows` / `intersect_all`; the
  relay geometry-and-per-leg-closure envelope)
- `native/core/src/comms/relay.rs` — C5 relay contact search:
  `RelayContactRequest` / `RelayContactService` / `RelayContactResult` /
  `RelayLegContact` / `RelayEndToEndSample` (per-leg engines, window
  intersection gated on the composed end-to-end margin,
  `combined_cn0_dbhz` end-to-end composition)
- `native/core/src/comms/scheduling/mod.rs` — NEW (C8). Scheduling
  module wiring: the frozen C8 conventions doc header + curated
  re-exports (everything below also re-exported at the `comms::` root)
- `native/core/src/comms/scheduling/opportunity.rs` — NEW (C8).
  `ContactOpportunity` (one schedulable spacecraft–station candidate)
  and the FROZEN total processing order (`total_order`)
- `native/core/src/comms/scheduling/scheduler.rs` — NEW (C8).
  `StationCapacity`, the `ContactScheduler` strategy seam,
  `GreedyPriorityScheduler` (the frozen greedy v1 algorithm), and the
  result types `Schedule` / `ScheduledContact` / `RejectedOpportunity`
  / `RejectionReason`
- `native/core/src/comms/scheduling/metrics.rs` — NEW (C8).
  `ScheduleMetrics` + `StationUtilization` / `SpacecraftVolume`
  (schedule-quality reduction over a metrics horizon)
- `native/core/src/comms/scheduling/batch.rs` — NEW (C8). The rayon
  contact-opportunity batch: `ContactBatchService` +
  `ContactBatchItem` / `ContactBatchItemResult` / `ContactItemResponse`
  / `ContactBatchResponse`, `MAX_CONTACT_BATCH_SIZE`, and the frozen
  mean/peak rate derivation `opportunities_from_windows`
- `native/core/src/comms/simulation/mod.rs` — C6 data-flow simulation
  module wiring + curated re-exports
- `native/core/src/comms/simulation/profile.rs` — C6 deterministic
  onboard data-generation profiles (`DataGenerationProfile` closed enum)
- `native/core/src/comms/simulation/flow.rs` — C6 recorder fill/drain
  march core (`DataFlowSim` / `DataFlowInput` / `DataFlowOutput`,
  `MAX_DATA_FLOW_SAMPLES`); since P7 the power hook marches a
  `TransmitPowerModel` (`power/simulation/transmit.rs`): `run` keeps
  the `DataFlowInput.power` `PowerFlowInput` adapter (energy tier,
  bit-identical), `run_with_model` is the electrical-tier entry, and
  `DataFlowOutput` gains the OPTIONAL `soc` / `bus_v` channels
- `native/core/src/comms/simulation/service.rs` — C6 application
  service: `CommsSimulationService` + `CommsSimulationRequest` /
  `CommsSimulationResponse` / `CommsSimulationSummary` / `ContactSource`
  (contact search → data-flow march → `CommsTelemetry` assembly); C7
  adds the optional `power` request field, the (f1)–(f4) power rules,
  and the solar-series precompute; C11 makes that precompute fallible
  through the shared solar-geometry boundary before either comms march;
  C8 adds the optional `schedule`
  request field, validation rule (g), and the scheduled-∩-closed gate
  windows (step 5-pre); C9: the embedded ground `ContactRequest.attitude`
  field flows through unchanged (attitude-gated contact windows drive
  the drain); P7 adds the per-fidelity-tier transmit-power-model
  selection (rule (f1') accepts both tiers; the `Electrical` tier
  precomputes `g_effective` and runs `run_with_model`)
- `native/core/src/comms/simulation/power.rs` — DELETED in power-plan
  milestone P7 as scheduled. The file was NEW at C7 and, since
  power-plan milestone P0, a pure re-export shim; the shim and its
  comms-root re-exports are gone. The power-evaluation home is
  `native/core/src/power/energy.rs`: `SOLAR_CONSTANT_W_M2`,
  `solar_irradiance_w_m2`, `SECONDS_PER_HOUR`, `PowerFlowInput`,
  `solar_input_w`, `battery_delta_wh` / `battery_step_wh`,
  `transmit_gate_allows` (documented in [power.md](power.md)); the
  per-step transmit power models live in
  `native/core/src/power/simulation/transmit.rs`
- `native/core/src/mission/power.rs` — NEW (C7). The spacecraft power
  hardware spec single home: `SolarArrayPointing`, `SolarArraySpec`,
  `BatterySpec` (the `floor_wh` DoD-floor home), `LoadSpec`,
  `PowerSubsystem` (documented in [power.md](power.md))
- `native/core/src/analysis/comms/` — the C6 analysis layer
  (`CommsTelemetry` frozen SoA contract + backlog/latency/pass-volume/
  overflow metrics); C9 adds the achieved-vs-geometric contact report
  (`achieved.rs`) — documented in
  [comms-analysis.md](comms-analysis.md)
- `native/core/src/mission/comms.rs` — spacecraft RF hardware spec home
  (`AntennaSpec`, `TransmitterSpec`, `ReceiverSpec`, the C5
  `TransponderSpec`, `CommsSubsystem` with its C5 transponder list, the
  C6 `RecorderSpec`) and the shared RF-chain cross-validation
- `native/core/src/mission/spacecraft.rs` — `Spacecraft.comms` field +
  `with_comms` builder, plus the C7 sibling `Spacecraft.power` field +
  `with_power` builder (documented in [spacecraft.md](spacecraft.md))

### Public Types

| Type | Location | Description |
|------|----------|-------------|
| `BOLTZMANN_J_PER_K` | `native/core/src/comms/link/units.rs:10` | Boltzmann constant, exact SI value (J/K) |
| `BOLTZMANN_DBW_PER_K_HZ` | `native/core/src/comms/link/units.rs:15` | Boltzmann constant in dBW/(K·Hz) = `10·log10(1.380649e-23)`; added in link chains as `−k` |
| `SPEED_OF_LIGHT_M_S` | `native/core/src/comms/link/units.rs:21` | Speed of light, exact SI value (m/s) — the single home for `c` in native-core; C1 FSPL and C4 Doppler must reference it |
| `GainPattern` | `native/core/src/comms/link/pattern.rs:14` | Closed antenna gain-pattern enum (Strategy; shape frozen at C0): `Isotropic`, `Gaussian {peak_gain_dbi, half_power_beamwidth_rad}`, `Parabolic {diameter_m, aperture_efficiency}`, `Tabulated {points: (off_boresight_rad, gain_dbi)}` |
| `CROSS_POLARIZATION_LOSS_DB` | `native/core/src/comms/link/polarization.rs:21` | Cross-polarized circular isolation (RHCP↔LHCP): 30.0 dB — deliberately FINITE (representative figure, not the physical infinity) so dB chains stay ordinary arithmetic; frozen at C1 |
| `CIRCULAR_LINEAR_MISMATCH_LOSS_DB` | `native/core/src/comms/link/polarization.rs:26` | Circular↔linear mismatch (either order): exactly 3.0 dB (half power by definition) |
| `LinkDirection` | `native/core/src/comms/link/budget.rs:48` | Closed direction enum (FROZEN): `Uplink` = ground to space, `Downlink` = space to ground; `Crosslink` arrives at C5 as a new variant (compile-break by design); `as_str` gives the stable lowercase transport name |
| `LinkSample` | `native/core/src/comms/link/budget.rs:81` | Invariant-bearing per-instant link inputs `{range_km, tx_off_boresight_rad, rx_off_boresight_rad, atmospheric_db}` — private fields constructed through fallible `new`/`ideal_free_space`. Range is positive finite, angles are finite in `[0, π]`, and atmospheric loss is finite nonnegative. C3 and C9 inject through this same seam without reordering the frozen chain; invalid geometry has no executable sample. |
| `LinkBudget` | `native/core/src/comms/link/budget.rs:145` | Validated, direction-agnostic static budget: one transmit chain (power W, line loss dB, `GainPattern`, `Polarization`), one receive chain (`GainPattern`, `Polarization`, `ReceiverNoise`, line loss dB), one bit-rate/required-Eb/N0 pair; private fields, construct via `new`/`from_ends` |
| `LinkBudgetBreakdown` | `native/core/src/comms/link/budget.rs:101` | Every chain term as a named field — the FROZEN per-term test surface: echoed inputs `frequency_hz`, `bit_rate_bps`, `range_km`, `tx_off_boresight_rad`, `rx_off_boresight_rad`, `required_ebn0_db`; dB terms `tx_power_dbw`, `tx_line_loss_db`, `tx_gain_dbi`, `eirp_dbw`, `fspl_db`, `atmospheric_db`, `polarization_db`, `rx_gain_dbi`, `rx_line_loss_db`, `g_over_t_db_k`, `cn0_dbhz`, `ebn0_db`, `margin_db` |
| `LinkBudgetRequest` | `native/core/src/comms/link/service.rs:91` | Validated-input request (`Validatable` → `Validated<LinkBudgetRequest>`): trajectory + terminal + spacecraft comms + `LinkDirection` + transmitter/receiver names (resolved on the direction-appropriate end) + bit rate + required Eb/N0 + absolute `et` time span + sample step + `rf_propagation` + the C4 `central_mu_km3_s2` / `modem` fields |
| `LinkBudgetRequest.rf_propagation` | `native/core/src/comms/link/service.rs:117` | C3: the `RfPropagationConfig` selecting the atmospheric model applied per sample; `FreeSpaceOnly` reproduces the C1 free-space chain bit-identically; validated at the request boundary (step 4.5) with the core `environment/rf` message |
| `LinkBudgetRequest.central_mu_km3_s2` | `native/core/src/comms/link/service.rs:122` | NEW (C4): two-body `mu` (km³/s²) about the trajectory frame center for the analytic Doppler-rate spacecraft acceleration; `0.0` = force-free (zero modeled spacecraft acceleration); validated finite and at least 0.0 (step 4.6) |
| `LinkBudgetRequest.modem` | `native/core/src/comms/link/service.rs:126` | NEW (C4): `Option<ModemConfig>` — the modem layer; `None` leaves `selected_modcod`/`achieved_info_rate_bps` absent on every sample; validated at the request boundary (step 4.7) with the core `comms/modem/config.rs` message |
| `LinkBudgetSamplePoint` | `native/core/src/comms/link/service.rs:553` | One evaluated instant: `t_et_s`, topocentric `azimuth_rad`/`elevation_rad`/`range_km`, the C4 columns `range_rate_km_s` (`:563`, positive = opening) / `doppler_hz` (`:566`) / `doppler_rate_hz_s` (`:569`) / `selected_modcod` (`:572`, `Option<&'static str>`) / `achieved_info_rate_bps` (`:575`, `Option<f64>`, rate × (1 − FER)), `above_min_elevation`, and the full `LinkBudgetBreakdown` |
| `LinkBudgetSeries` | `native/core/src/comms/link/service.rs:588` | The evaluated time series (samples in strictly increasing time order) with `len`/`is_empty`/`visible_sample_count`/`closed_sample_count` (`margin_db >= 0.0` AND above the mask, frozen margin convention) |
| `MAX_LINK_BUDGET_SAMPLES` | `native/core/src/comms/link/service.rs:71` | Per-request sample cap (1,000,000), per-row-cost calibrated like the batch-service caps |
| `Modulation` | `native/core/src/comms/modem/modcod.rs:18` | C4 closed modulation enum: `Bpsk`/`Qpsk`/`Psk8`/`Apsk16` with `as_str` (stable lowercase ids) and `bits_per_symbol` |
| `CodingScheme` | `native/core/src/comms/modem/modcod.rs:55` | C4 closed FEC enum: `Uncoded`, `ConvolutionalR12K7`, `ReedSolomonRs255223`, `ConcatenatedConvRs`, `CcsdsTurboR12`/`R16`, `CcsdsLdpcR12`/`R23`/`R45`, `Dvbs2Ldpc` — the plan-mandated CCSDS conv/RS/concat/turbo/LDPC set plus DVB-S2; each maps to one embedded BER reference curve (a new variant is a compile break in `ber.rs::curve`) |
| `ModCod` | `native/core/src/comms/modem/modcod.rs:103` | One embedded modulation-and-coding row: `id`, `modulation`, `coding`, `required_ebn0_db`, `spectral_efficiency_bits_hz`, `frame_bits` (decoded INFORMATION bits per frame, the FER unit — CCSDS transfer frame/turbo block 8920, AR4JA k 4096, DVB-S2 K_bch 32208..48408) — public fields as a documented exception (const-table value type; literals pinned bit-exactly by tests); `required_cn0_rel_db` (`:134`) = `required_ebn0_db + db(efficiency)`, the fixed-symbol-rate robustness metric ordering ladders and sizing hysteresis bands |
| `ModCodRegistry` | `native/core/src/comms/modem/modcod.rs:380` | Registry over the embedded MODCOD table (closed set, no runtime registration): 10 CCSDS + 9 DVB-S2 entries (uncoded/conv/RS/concat/turbo/LDPC + DVB-S2), the `comms/modem/` single home |
| `AcmPolicy` | `native/core/src/comms/modem/acm.rs:37` | C4 ACM policy trait (Strategy; object safe, `Send + Sync`): `policy_id`, `initial_index`, `next_index(current_index, margin_db)` — STATELESS AND PURE, the caller threads `current_index` between samples |
| `AcmConfig` | `native/core/src/comms/modem/acm.rs:51` | Declarative closed ACM config enum (registry idiom): `FixedModCod {modcod_id}` and `ThresholdHysteresis {up_threshold_db, down_threshold_db, initial_modcod_id}` |
| `ModemConfig` | `native/core/src/comms/modem/config.rs:26` | Request-boundary modem configuration: `symbol_rate_hz`, `modcod_ids` (ladder order preserved, most-robust first on BOTH axes: strictly increasing spectral efficiency AND required C/N0), `acm` |
| `TrackingLimits` | `native/core/src/comms/modem/doppler.rs:154` | Receiver tracking-loop limits: `max_abs_doppler_hz` / `max_abs_doppler_rate_hz_s`, each `Option<f64>` (`None` = that bound disabled; at least one must be present) |
| `DopplerTrackableConstraint` | `native/core/src/comms/constraints/doppler.rs:48` | C4 access constraint: trackable iff the instantaneous Doppler shift AND rate stay inside the `TrackingLimits` (`g` = max of the limit excesses, `g < 0` = access); carries the carrier frequency, the two-body `central_mu_km3_s2` (default 0.0 = force-free), and an optional `station_body` for the ground-side uniform-rotation term |
| `LinkClosureConstraint` | `native/core/src/comms/constraints/link_closure.rs:56` | C2 access constraint gating on RF link closure (atmosphere-aware since C3): a validated `LinkBudget`, finite threshold, RF model, and optional C9 `AttitudePointing`. The switching function remains `g = closure_threshold_db − margin_db` (`g < 0` = access). C12 makes it finite on success: non-finite/coincident geometry, invalid attitude or local-up geometry, budget failure, and switching arithmetic overflow return a typed error before access refinement rather than a numeric sentinel. |
| `ContactRequest` | `native/core/src/comms/contacts.rs:80` | Validated-input request (`Validatable` → `Validated<ContactRequest>`): a full C1 `LinkBudgetRequest` (trajectory, terminal, RF chains, direction, named ends, rate, requirement, span, step, the C3 `rf_propagation` model shared by the gate and the series, and the C4 `central_mu_km3_s2`/`modem` fields) plus `closure_threshold_db` and the `AccessConfig` root-finder/TCA tuning |
| `ContactSamplePoint` | `native/core/src/comms/contacts.rs:103` | One evaluated contact instant: `t_et_s` (absolute `et` s), `azimuth_rad` (North toward East, `[0, 2π)`), `elevation_rad`, `range_km`, `range_rate_km_s` (FROZEN sign: positive = opening), `doppler_hz` (first-order shift `f_rx − f_tx`), the C4 columns `doppler_rate_hz_s` (`:119`, the exact analytic time derivative of the shift) / `selected_modcod` (`:122`) / `achieved_info_rate_bps` (`:125`, both `None` when `request.link.modem` is `None`), `margin_db`, `atmospheric_db`, `above_min_elevation` (station-mask visibility flag mirroring the C1 rows: below-mask samples carry physically meaningless free-space margins) |
| `ContactSamplePoint.atmospheric_db` | `native/core/src/comms/contacts.rs:130` | C3: the per-instant atmospheric loss column, dB — elevation and frequency dependent from the request's `environment/rf` model; exactly 0.0 under `FreeSpaceOnly` (preserving the C2 series bit-identically) |
| `PointedEnd` | `native/core/src/comms/link/pointing.rs:40` | NEW (C9). Closed enum naming which end of the unidirectional link carries the attitude-driven spacecraft antenna: `Transmit` (e.g. downlink — the spacecraft transmits) / `Receive` (e.g. uplink); the other end keeps ideal pointing |
| `AttitudePointing` | `native/core/src/comms/link/pointing.rs:100` | NEW (C9). Attitude-driven spacecraft-antenna pointing: an `Arc<dyn AttitudeSource>` (the analysis-layer post-hoc attitude seam, [adcs-analysis.md](adcs-analysis.md)), the body-frame `boresight_b` (validated finite unit within 1e-9 — the frozen antenna-frame tolerance), and the `PointedEnd`; private fields, construct via `new` |
| `ContactRequest.attitude` | `native/core/src/comms/contacts.rs:97` | NEW (C9). `Option<Arc<dyn AttitudeSource>>` — attitude-driven spacecraft-antenna pointing applied to BOTH the contact gate and the series; `None` = ideal pointing (the exact pre-C9 behavior, regression-locked); when `Some`, the source `time_bounds()` must contain the request span within `TRAJECTORY_CONTAINMENT_TOL_S` (see Validation Rules) |
| `ContactSamplePoint.off_boresight_rad` / `.pointing_loss_db` | `native/core/src/comms/contacts.rs:133` / `:136` | NEW (C9). The two attitude-pointing columns: spacecraft-antenna off-boresight angle (rad, the FROZEN atan2 form) and the resulting pointing loss (dB) at each instant; BOTH `None` = ideal pointing (the pre-C9 rows are unchanged — the C4 modem-column optionality precedent) |
| `ContactResult` | `native/core/src/comms/contacts.rs:148` | Brent-refined `AccessWindow`s (elevation AND link closure AND extras) plus the full per-sample series in strictly increasing time order |
| `ContactService` | `native/core/src/comms/contacts.rs:237` | C2 application service: RF-feasible contact windows + the per-sample contact series over a propagated pass |
| `GroundTerminalSpec` | `native/core/src/comms/network/terminal.rs:20` | Ground station (`GroundStationSpec`) composed with its RF chain (antennas, transmitters, receivers); empty chain = geometry-only terminal, valid |
| `Polarization` | `native/core/src/mission/comms.rs:27` | Antenna polarization sense: `Rhcp`, `Lhcp`, `Linear` (plane anchored by `reference_b`) |
| `AntennaSpec` | `native/core/src/mission/comms.rs:45` | Body-mounted antenna: frozen antenna frame `{position_b (m), boresight_b, reference_b}`, `GainPattern`, `Polarization` |
| `TransmitterSpec` | `native/core/src/mission/comms.rs:129` | RF transmit chain: carrier frequency (Hz), RF power (W), line loss (dB, non-negative), named antenna reference |
| `ReceiverNoise` | `native/core/src/mission/comms.rs:196` | Receiver noise characterization: `SystemNoiseTemperature {temp_k}` (K, > 0) or `GOverT {g_over_t_db_k}` (dB/K, finite any sign) |
| `ReceiverSpec` | `native/core/src/mission/comms.rs:230` | RF receive chain: named antenna reference, `ReceiverNoise`, line loss (dB, non-negative) |
| `CommsSubsystem` | `native/core/src/mission/comms.rs:557` | Spacecraft communications subsystem: antennas + transmit/receive chains referencing them by name, plus the C5 transponder list; carried by `Spacecraft.comms` |
| `TransponderSpec` | `native/core/src/mission/comms.rs:304` | NEW (C5). Transparent (bent-pipe) transponder: name, `receive_antenna`/`transmit_antenna` name-refs into the owning subsystem (a single-dish transponder may name one antenna twice), SIGNED `translation_frequency_hz` (output = input + translation; zero allowed), `gain_db` (finite, any sign — stored as model identity, never enters the C5 chain: the reciprocal per-leg C/N0 combination IS the transparent-with-fixed-gain model) |
| `LinkEnd` | `native/core/src/comms/network/link.rs:44` | NEW (C5). One end of a unidirectional link: `SpacecraftAntenna {trajectory, comms}` (J2000 km/km·s trajectory + RF chain) or `GroundTerminal {terminal}`; `is_spacecraft` (`:63`) |
| `LinkSpec` | `native/core/src/comms/network/link.rs:108` | NEW (C5). ONE unidirectional link between two `LinkEnd`s (FROZEN: duplex = two specs): tx/rx ends, transmitter/receiver name-refs resolved on their own ends, `bit_rate_bps`, `required_ebn0_db`, `rf_propagation`, optional `modem` — the end-agnostic generalization of the C1 request shape |
| `RelayPath` | `native/core/src/comms/network/relay.rs:32` | NEW (C5). Ordered bent-pipe relay path: `legs[i]` feeds `legs[i+1]` through `transponders[i]` (named `TransponderSpec` on the shared junction spacecraft, so `transponders.len() == legs.len() - 1`); private fields, construct via `new` (validates) |
| `CrosslinkContactRequest` | `native/core/src/comms/crosslink.rs:122` | NEW (C5). Validated-input request (`Validatable` → `Validated<CrosslinkContactRequest>`): a space-to-space `LinkSpec`, occluder `BodyId` list (empty = never blocked), `skimming_altitude_km`, `closure_threshold_db`, absolute `et` `time_span`, `sample_step_s`, `central_mu_km3_s2` (two-body Doppler-rate acceleration at BOTH ends, `0.0` = force-free), `AccessConfig` |
| `CrosslinkSamplePoint` | `native/core/src/comms/crosslink.rs:315` | NEW (C5). One ISL series instant: `t_et_s`, `range_km`, `range_rate_km_s` (positive = opening), `doppler_hz`, `doppler_rate_hz_s`, the C4 modem columns `selected_modcod`/`achieved_info_rate_bps` (`None` when `link.modem` is `None`), `margin_db` (IdealPointing free space — attitude-free in v1 per the C9 freeze), `occluded` (self-describing-row flag: occluded rows carry physically meaningless margins) |
| `CrosslinkContactResult` | `native/core/src/comms/crosslink.rs:346` | NEW (C5). Brent-refined ISL windows (occlusion AND link closure) plus the full per-sample series in strictly increasing time order |
| `CrosslinkContactService` | `native/core/src/comms/crosslink.rs:356` | NEW (C5). Application service: RF-feasible crosslink windows + series for one space-to-space `LinkSpec` |
| `RelayContactRequest` | `native/core/src/comms/relay.rs:65` | NEW (C5). Validated-input request (`Validatable` → `Validated<RelayContactRequest>`): a `RelayPath`, occluders (applied to EVERY crosslink leg), `skimming_altitude_km`, `closure_threshold_db`, `time_span`, `sample_step_s`, `central_mu_km3_s2`, `AccessConfig`; leg-level span containment / sample caps / occluder resolution are DELEGATED to the per-leg sub-request validations inside `compute` (all validated BEFORE any leg runs) |
| `RelayLegContact` | `native/core/src/comms/relay.rs:195` | NEW (C5). One leg's contact result by engine: `Ground(ContactResult)` (C2 engine) or `Crosslink(CrosslinkContactResult)` (C5 ISL engine) |
| `RelayEndToEndSample` | `native/core/src/comms/relay.rs:205` | NEW (C5). One composed end-to-end instant: `t_et_s`, `cn0_dbhz` (via `combined_cn0_dbhz`; per-leg C/N0 recovered by the EXACT algebraic inversion of the frozen chain tail `cn0 = margin + required + db(rate)`), `ebn0_db`, `margin_db`, `closed` (`margin_db >= closure_threshold_db` — gating on the SAME composed margin as the end-to-end windows), `all_legs_feasible` (above-mask ground legs AND unoccluded crosslink legs) |
| `RelayContactResult` | `native/core/src/comms/relay.rs:238` | NEW (C5). Per-leg contact results in signal order, the end-to-end windows (per-leg intersection gated on the composed margin — every instant inside a window closes end to end), and the composed end-to-end series |
| `RelayContactService` | `native/core/src/comms/relay.rs:454` | NEW (C5). Application service: end-to-end bent-pipe relay contacts (per-leg windows/series, composed-margin-gated intersection, composed chain) |
| `RecorderSpec` | `native/core/src/mission/comms.rs:395` | NEW (C6). Onboard data recorder: `capacity_bits` / `initial_fill_bits`, bits as `f64` (exact for integer counts up to 2^53); private fields, validating constructor (`Copy`); documented v1 deferral — NOT attached to `CommsSubsystem`, it rides the simulation request (no `with_recorder` builder in v1) |
| `DataGenerationProfile` | `native/core/src/comms/simulation/profile.rs:17` | NEW (C6). Closed, fully deterministic data-generation profile enum (registry idiom, wildcard-free matches): `ConstantRate {rate_bps}`, `DutyCycled {rate_bps, period_s, duty_fraction}`, `PiecewiseTimeline {steps: (t_s, rate_bps)}` — rates bit/s, times RELATIVE to the simulation start with the frozen boundary semantics (see FROZEN Conventions) |
| `MAX_DATA_FLOW_SAMPLES` | `native/core/src/comms/simulation/flow.rs:49` | NEW (C6). Per-march sample cap (1,000,000) — per-row-cost calibrated like `MAX_LINK_BUDGET_SAMPLES` (same value); guards both `DataFlowSim::run` and the request-boundary derived-count check |
| `DataFlowInput` | `native/core/src/comms/simulation/flow.rs:53` | NEW (C6). Borrowed input to one recorder fill/drain march: `profile`, `recorder`, `step_s`, per-sample `drain_rate_bps` (already carrying the modem achieved-rate semantics `rate · (1 − FER)`), per-sample `link_closed` gate flags |
| `DataFlowOutput` | `native/core/src/comms/simulation/flow.rs:76` | NEW (C6). Six-channel per-sample output series, all channels parallel to the input grid (exactly `n` entries): `fill_bits`, `generation_rate_bps`, `downlink_rate_bps` (ACHIEVED, post-starvation-clamp; final sample 0.0 — no step follows it), `cumulative_generated_bits` / `cumulative_downlinked_bits` / `cumulative_dropped_bits` |
| `DataFlowSim` | `native/core/src/comms/simulation/flow.rs:105` | NEW (C6). Deterministic recorder fill/drain simulator — the C6 data-volume march core (no RNG; bit-identical replay is a frozen test invariant) |
| `ContactSource` | `native/core/src/comms/simulation/service.rs:87` | NEW (C6). Which contact machinery supplies windows + per-sample drain rates: `Ground(ContactRequest)` (C2) or `Relay(RelayContactRequest)` (C5). Deliberately direction-agnostic (the drain schedule abstracts which end owns the buffer); the transport layer restricts the v1 operation to downlink |
| `CommsSimulationRequest` | `native/core/src/comms/simulation/service.rs:130` | NEW (C6). Validated-input request (`Validatable` → `Validated<CommsSimulationRequest>`): `source`, `generation` profile, `recorder` spec, `sim_step_s: Option<f64>` (`None` = the FROZEN default: the march runs on the source's own contact sample grid), `overhead_efficiency` (the frozen throughput convention's framing/protocol overhead as a single efficiency factor in `(0, 1]`, scaling the scheduled drain rate; `1.0` = no overhead; the Eb/N0 chain is untouched) |
| `CommsSimulationSummary` | `native/core/src/comms/simulation/service.rs:155` | NEW (C6). Scalar run summary: `total_generated_bits` / `total_downlinked_bits` / `total_dropped_bits` (the LAST cumulative entries), `peak_fill_bits` (max fold over fill), `final_fill_bits`, `pass_count` (window count), `sample_count` |
| `CommsSimulationResponse` | `native/core/src/comms/simulation/service.rs:175` | NEW (C6). Full response: the `CommsTelemetry` SoA ([comms-analysis.md](comms-analysis.md)), the RF-feasible contact `windows` (the C5 end-to-end windows for a relay source), and the scalar `summary` |
| `CommsSimulationService` | `native/core/src/comms/simulation/service.rs:397` | NEW (C6). Application service: contact search → data-flow march → telemetry assembly (ideal pointing by default; since C9 the embedded ground `ContactRequest.attitude` flows through unchanged, making the drain windows attitude-aware; C7 adds the optional transmit power gate) |
| `SOLAR_CONSTANT_W_M2` / `solar_irradiance_w_m2` | `native/core/src/power/energy.rs` (P0 move; the legacy comms re-exports were deleted in P7) | NEW (C7). Total solar irradiance at 1 au (`1361.0` W/m²) and the inverse-square irradiance at a spacecraft-to-sun range (`SOLAR_CONSTANT_W_M2 · (AU_KM · AU_KM) / (d · d)`, the frozen op order, sharing the `environment::AU_KM` home) — the single named homes; every consumer references them, never the literals |
| `SECONDS_PER_HOUR` | `native/core/src/power/energy.rs:72` (P0 move) | NEW (C7). `3600.0` — the single named seconds-to-hours conversion for Wh math |
| `PowerFlowInput` | `native/core/src/power/energy.rs:78` (P0 move) | NEW (C7). Borrowed power-model input to one data-flow march: `battery: &BatterySpec`, scalar `base_load_w` / `transmit_load_w` (W), the P3 `initial_battery_wh`, per-sample `solar_input_w: &[f64]` parallel to the march grid; re-exported at `power::` and `power::energy::` ONLY (the `comms::` / `comms::simulation::` re-exports were deleted with the P7 shim) |
| `DataFlowInput.power` | `native/core/src/comms/simulation/flow.rs:87` | NEW (C7). `Option<PowerFlowInput>` on the march input — `None` means ungated, the exact C6 behavior (regression-locked bit-identical float ops). Since P7 this is the ergonomic ENERGY-TIER adapter: `Some(p)` wraps `p` in `EnergyBalanceModel` and marches the trait (bit-identical, goldens prove) |
| `DataFlowOutput.battery_wh` / `.load_w` / `.transmit_gated` | `native/core/src/comms/simulation/flow.rs:113` / `:116` / `:120` | NEW (C7). The OPTIONAL march power group (empty when the run had no power input): battery Wh state-at-sample (before any update, mirroring `fill_bits`), total electrical load W (the final sample records the base load, ungated), and the per-sample gate-blocked flag |
| `DataFlowOutput.soc` / `.bus_v` | `native/core/src/comms/simulation/flow.rs:124` / `:128` | NEW (P7). The OPTIONAL electrical channels, forwarded verbatim from the marched `TransmitPowerModel`: state of charge in [0, 1] over FULL capacity and bus voltage V; EMPTY for the `PowerFlowInput` path (energy tier) and for `power: None` |
| `DataFlowSim::run_with_model` | `native/core/src/comms/simulation/flow.rs:259` | NEW (P7). The electrical-tier march entry: takes an externally built `&mut dyn TransmitPowerModel` (`power/simulation/transmit.rs`); rejects `input.power: Some` as an ambiguous DOUBLE power source and a model `sample_count` disagreeing with the march grid (both loud, naming the homes/counts) |
| `CommsSimulationRequest.power` | `native/core/src/comms/simulation/service.rs:240` | NEW (C7). `Option<PowerSubsystem>` gating the transmit (drain) side; v1 gates ground downlink sources only (rules (f1)–(f4)); `None` means ungated (C6, regression-locked). Since P3, `None` on a gate-ELIGIBLE request may be filled from the `spacecraft` fallback by validation rule (a3) — after validation this field carries the EFFECTIVE subsystem. Since P7 BOTH fidelity tiers are accepted (rule (f1')) and the service builds the matching `TransmitPowerModel` per tier |
| `CommsDataFlowRequest.spacecraft` | `native/core/src/comms/simulation/service.rs:235` | NEW (P3). `Option<Spacecraft>` carrying the fallback power subsystem — the P3 precedence seam through the single home `mission::power::resolve_power_subsystem` (validation rule (a3): the explicit `power` field wins; the fallback is adopted ONLY for gate-eligible ground-downlink requests; relay/uplink requests never adopt it and simply run ungated, the exact C6 path). Full seam docs in [power.md](power.md) |
| `TransmitGateEvent` | `native/core/src/analysis/comms/telemetry.rs:87` | NEW (C7). One grid-quantized maximal run of power-gated samples: `start_et_s` / `end_et_s` absolute TDB `et` seconds (a single-sample run has `start_et_s == end_et_s`); analysis-layer home, re-exported at `analysis::comms` |
| `CommsTelemetry` power group | `native/core/src/analysis/comms/telemetry.rs:207`-`:232` | NEW (C7, extended P7). The OPTIONAL power group — the five C7 fields (`battery_wh`, `solar_input_w`, `load_w`, `transmit_gated`, `transmit_gate_events`) plus the two P7 electrical channels (`soc` in [0, 1], `bus_v` in V; each independently optional within a present group, populated on the electrical tier only) — empty-Vec-means-absent, the ONE exception to the C6 all-required rule; a non-empty electrical channel alone marks the group present; see [comms-analysis.md](comms-analysis.md) and [power.md](power.md) |
| `SolarArrayPointing` / `SolarArraySpec` / `BatterySpec` / `LoadSpec` / `PowerSubsystem` | `native/core/src/mission/power.rs:41` / `:56` / `:114` / `:194` / `:253` | NEW (C7). The power hardware spec single home consumed by `CommsSimulationRequest.power` — full rows in [power.md](power.md) |
| `ContactOpportunity` | `native/core/src/comms/scheduling/opportunity.rs:14` | NEW (C8). One schedulable spacecraft–station contact candidate (pub fields): `spacecraft_id`, `station_id`, `start_et_s`/`end_et_s` (absolute TDB `et` s), `mean_rate_bps`/`peak_rate_bps` (the C4 achievable-rate statistics, bit/s), `priority` (higher schedules first — the first key of the frozen total order) |
| `StationCapacity` | `native/core/src/comms/scheduling/scheduler.rs:23` | NEW (C8). Per-station scheduling capacity (pub fields): `station_id`, `antenna_count` (simultaneous contacts, 1..=`MAX_ANTENNA_COUNT`), `setup_s`/`teardown_s` busy gaps (s) |
| `RejectionReason` | `native/core/src/comms/scheduling/scheduler.rs:80` | NEW (C8). Closed rejection-reason enum: `NoFreeAntenna` (every antenna busy and trimming disabled or unable to free capacity) / `SpacecraftBusy` (free station capacity erased by the spacecraft's own commitments — the v1 spacecraft-exclusivity rule) / `TrimBelowFloor` (trimming found only positive-but-below-floor candidates) |
| `ScheduledContact` | `native/core/src/comms/scheduling/scheduler.rs:102` | NEW (C8). One placed contact (pub fields): ids, `antenna_index` (deterministic first-free), `start_et_s`/`end_et_s` (possibly trimmed), `busy_start_et_s`/`busy_end_et_s` (contact ± setup/teardown), `trimmed`, rates/`priority` copied from the opportunity, `scheduled_volume_bits = mean_rate_bps · (end − start)` |
| `RejectedOpportunity` | `native/core/src/comms/scheduling/scheduler.rs:132` | NEW (C8). One rejected opportunity with its `RejectionReason` |
| `Schedule` | `native/core/src/comms/scheduling/scheduler.rs:141` | NEW (C8). The scheduling result: `contacts` (frozen per-antenna AND per-spacecraft no-overlap invariants, touching allowed) + `rejected`, both emitted in the frozen processing order |
| `ContactScheduler` | `native/core/src/comms/scheduling/scheduler.rs:153` | NEW (C8). Deterministic scheduling strategy trait (Strategy; object safe, `Send + Sync`): `strategy_id()`, `schedule(opportunities, stations)`. `GreedyPriorityScheduler` is v1; a MILP/CP optimizer is the documented v2 behind this same seam |
| `GreedyPriorityScheduler` | `native/core/src/comms/scheduling/scheduler.rs:170` | NEW (C8). The FROZEN greedy v1 (`strategy_id = "greedy-priority-v1"`): total-order processing, first-free antenna, setup/teardown busy gaps, per-spacecraft exclusivity, no preemption, optional trimming (private `trim_min_contact_s`; construct via `new`/`with_trimming`) |
| `StationUtilization` | `native/core/src/comms/scheduling/metrics.rs:15` | NEW (C8). Per-station metrics row: `station_id`, `scheduled_contacts`, `busy_s` (horizon-clipped), `utilization` (`busy_s / (antenna_count · horizon)`) |
| `SpacecraftVolume` | `native/core/src/comms/scheduling/metrics.rs:29` | NEW (C8). Per-spacecraft metrics row: `spacecraft_id`, `scheduled_contacts`, `scheduled_volume_bits` |
| `ScheduleMetrics` | `native/core/src/comms/scheduling/metrics.rs:40` | NEW (C8). Scalar schedule quality: `scheduled_count`, `rejected_count`, `satisfied_fraction` (exactly 0.0 at zero opportunities, never NaN), `conflict_count`, `station_utilization` (input station order), `spacecraft_volume` (ascending id order) |
| `MAX_CONTACT_BATCH_SIZE` | `native/core/src/comms/scheduling/batch.rs:29` | NEW (C8). Contact-batch cap (1,000) — per-item cost is one full contact search (the coverage-batch calibration) |
| `ContactBatchItem` | `native/core/src/comms/scheduling/batch.rs:33` | NEW (C8). One batch item: `spacecraft_id` + `priority` (carried onto the produced opportunities) + the embedded C2 `ContactRequest` |
| `ContactBatchItemResult` | `native/core/src/comms/scheduling/batch.rs:51` | NEW (C8). Per-item isolation enum `Ok(ContactItemResponse)` / `Err(LeibnizError)` (an item failure never aborts the batch) with `is_ok`/`is_err` |
| `ContactItemResponse` | `native/core/src/comms/scheduling/batch.rs:72` | NEW (C8). One successful item: `spacecraft_id`, `station_id`, and the derived `opportunities`. Re-exported at the `comms::scheduling` and `comms::` roots (matching the coverage-batch precedent) |
| `ContactBatchResponse` | `native/core/src/comms/scheduling/batch.rs:82` | NEW (C8). Batch response: `results` in input order + `wall_time_ms`, with `success_count`/`failure_count` |
| `ContactBatchService` | `native/core/src/comms/scheduling/batch.rs:113` | NEW (C8). Rayon batch service: one contact search per item in parallel (`run_observed("comms.contacts.batch", …)`); bit-identical across thread counts |
| `GroundTerminalSpec.antenna_count` / `.setup_s` / `.teardown_s` | `native/core/src/comms/network/terminal.rs:39` / `:43` / `:47` | NEW (C8). Private scheduling-capacity fields (defaults 1 / 0.0 / 0.0 — a pre-C8 terminal is unchanged); read ONLY by `StationCapacity::from_terminal`, never by the C1–C7 link chain (regression-locked) |
| `CommsSimulationRequest.schedule` | `native/core/src/comms/simulation/service.rs:188` | NEW (C8). `Option<Vec<(f64, f64)>>` absolute-`et` schedule intervals: `Some` gates the drain to scheduled ∩ link-closed (the frozen throughput convention; intervals need not be sorted/disjoint — coalesced by the interval single home; EMPTY vec = the gate never opens); `None` = ungated by schedule, the exact C6/C7 behavior (regression-locked) |

### Public API

| Function / Method | Location | Description |
|--------------------|----------|-------------|
| `db` | `native/core/src/comms/link/units.rs:27` | Linear ratio to decibels: `10·log10(x)` (IEEE behavior: `db(0)` = −inf, negative input = NaN) |
| `undb` | `native/core/src/comms/link/units.rs:32` | Decibels to linear ratio: `10^(x/10)` |
| `km_to_m` | `native/core/src/comms/link/units.rs:40` | The ONE named km-to-m conversion used inside FSPL (frozen convention) |
| `GainPattern::validate` | `native/core/src/comms/link/pattern.rs:37` | Parameter validation; tabulated tables must start at exactly 0 rad, be strictly increasing, and cover to at least π |
| `GainPattern::gain_dbi` | `native/core/src/comms/link/pattern.rs:133` | Fallible finite gain (dBi) at an off-boresight angle in `[0, π]` and positive finite carrier frequency. Directly constructed variants are revalidated; invalid domains and non-finite formula/interpolation results are errors. Valid Gaussian, parabolic, and tabulated formulas and knot bits are unchanged. |
| `fspl_db` | `native/core/src/comms/link/budget.rs:43` | Fallible free-space path loss `20·log10(4π·d·f/c)` — the ONLY place range km becomes meters. Range/frequency must be positive finite and the computed result finite; invalid input or overflow is an error, never an infinity sentinel. |
| `polarization_mismatch_db` | `native/core/src/comms/link/polarization.rs:38` | Mismatch loss (dB, non-negative) between tx and rx polarizations; pure and total; exhaustive match with NO wildcard arm (a new `Polarization` variant is a compile break); same sense 0.0, opposite circular 30.0, circular↔linear exactly 3.0; `Linear`/`Linear` = 0.0 is the documented v1 aligned-plane assumption |
| `LinkSample::new` / `ideal_free_space` | `native/core/src/comms/link/budget.rs:94` | Fallible invariant-bearing constructors. `new` requires positive finite range, finite angles in `[0, π]`, and finite nonnegative atmosphere; `ideal_free_space` supplies exact `0.0` angles/atmosphere and preserves C1 bits for valid range. Getters expose the stable values without permitting mutation. |
| `LinkBudget::new` | `native/core/src/comms/link/budget.rs:165` | Build a validated budget from the eleven raw chain parameters (validation: see Validation Rules) |
| `LinkBudget::from_ends` | `native/core/src/comms/link/budget.rs:197` | Build from resolved link ends (`TransmitterSpec` + tx `AntennaSpec`, `ReceiverSpec` + rx `AntennaSpec`, rate, requirement); the caller resolves antenna name references |
| `LinkBudget::evaluate` | `native/core/src/comms/link/budget.rs:325` | Fallibly evaluate the unchanged FROZEN chain order at one validated `LinkSample`. Every gain, loss, EIRP, G/T, C/N0, Eb/N0, and margin term must be finite before a `LinkBudgetBreakdown` exists; invalid samples and intermediate overflow return an error. Valid C1/C3/C9/C10 arithmetic order and bits are unchanged. |
| `LinkBudget` getters | `native/core/src/comms/link/budget.rs:333`-`:343` | `frequency_hz`, `bit_rate_bps`, `required_ebn0_db` |
| `LinkAnalysisService::compute` | `native/core/src/comms/link/service.rs:687` | Validate and resolve the request, then evaluate each deterministic-grid sample through the fallible `LinkSample`/budget authority and the atomic fallible modem step. Geometry, atmosphere, arithmetic, or modem failure aborts the local series before a response is published; valid deterministic and golden bits remain unchanged. |
| `LinkBudgetSeries::closed_sample_count` | `native/core/src/comms/link/service.rs:648` | Samples with `margin_db >= 0.0` AND at/above the station mask (link closed at the default zero threshold) |
| `Modulation::as_str` / `bits_per_symbol` | `native/core/src/comms/modem/modcod.rs:31` / `:41` | Stable lowercase id (`bpsk`/`qpsk`/`8psk`/`16apsk`); bits per channel symbol (1/2/3/4) |
| `CodingScheme::as_str` | `native/core/src/comms/modem/modcod.rs:72` | Stable lowercase FEC id (e.g. `ccsds-ldpc-r1/2`, `dvbs2-ldpc`) |
| `ModCodRegistry::all` / `find` | `native/core/src/comms/modem/modcod.rs:384` / `:390` | Every embedded entry in table order; by-id lookup returning `Option<&'static ModCod>` (linear scan over the 19 embedded entries) |
| `ber_for_modcod` | `native/core/src/comms/modem/ber.rs:235` | BER at a given Eb/N0 (dB): LINEAR interpolation in `(Eb/N0 dB, log10 BER)` between the coding scheme's embedded knots, CLAMPED extrapolation to the first/last knot outside the window, BIT-EXACT short circuit at knot abscissas; `Dvbs2Ldpc` uses RELATIVE abscissas anchored to each entry's `required_ebn0_db` (one shared steep waterfall); pure, never panics, never NaN — a NaN Eb/N0 fails soft to the first (pre-waterfall, conservative) knot; all dB math through the `units.rs` helpers |
| `frame_error_rate` | `native/core/src/comms/modem/ber.rs:302` | `1 − (1 − BER)^frame_bits` in the numerically STABLE form `−expm1(frame_bits · ln_1p(−ber))` after clamping `ber` into [0, 1]; `ber` 0 → exactly 0, `ber` 1 → exactly 1; result clamped into [0, 1], monotone nondecreasing in both arguments, never NaN |
| `AcmConfig::validate` | `native/core/src/comms/modem/acm.rs:87` | Self-contained numerics: both hysteresis thresholds finite and `up_threshold_db` STRICTLY GREATER than `down_threshold_db` (the ladder-independent half of the frozen no-chatter guarantee; the ladder-dependent half — hold band at least every adjacent-rung `required_cn0_rel_db` delta — lives in `build_acm_policy`); exhaustive match, no wildcard arm |
| `build_acm_policy` | `native/core/src/comms/modem/acm.rs:226` | Build the boxed `AcmPolicy` for a config over a resolved ladder (registry idiom, exhaustive match, NO wildcard arm): validates the config, rejects an empty ladder, rejects a hysteresis hold band narrower than ANY adjacent-rung `required_cn0_rel_db` delta (the chatter regime: a constant C/N0 would alternate two rungs forever), resolves MODCOD ids to ladder indices by exact id match; hysteresis without `initial_modcod_id` starts at index 0 (most robust) |
| `ModemConfig::validate` | `native/core/src/comms/modem/config.rs:48` | The single numeric source for the modem block: `symbol_rate_hz` finite and strictly positive; ladder non-empty, unique, every id resolving against the embedded table, STRICTLY INCREASING spectral efficiency AND required C/N0 (`required_cn0_rel_db` — the actual robustness ordering; efficiency alone does not imply it across code families); `AcmConfig::validate`; plus one `build_acm_policy` dry run so fixed/initial ids absent from the LADDER and chatter-regime hold bands surface at the request boundary |
| `doppler_rate_hz_s` | `native/core/src/comms/modem/doppler.rs:110` | Doppler rate `d(f_rx − f_tx)/dt = −(f · km_to_m(rho_ddot) / c)` Hz/s — the EXACT time derivative of the frozen shift; fail-soft neutral mirroring the shift's guards exactly (0.0 on non-finite/non-positive frequency or non-finite acceleration; exactly +0.0 at zero acceleration) |
| `range_acceleration_km_s2` | `native/core/src/comms/modem/doppler.rs:78` | The frozen analytic relative-acceleration projection `rho_ddot = (‖v_rel‖² + r_rel·a_rel − rho_dot²)/rho` (NO finite differences); fail-soft exactly 0.0 on non-finite components or `rho` at most 1e-12 km |
| `rotation_vector_j2000` | `native/core/src/comms/modem/doppler.rs:139` | Instantaneous rotation vector (rad/s, J2000 axes) of a J2000-to-body-fixed `FrameTransform`: the unskew of `Omega = Rdot^T R` — the single home shared by the contact-series loops and `DopplerTrackableConstraint`; fail-soft zero vector when `rotation_rate` is `None` or any entry is non-finite |
| `TrackingLimits::validate` | `native/core/src/comms/modem/doppler.rs:166` | Every present limit finite and strictly positive; at least one limit present (otherwise the constraint would gate nothing) — every rejection names the field |
| `DopplerTrackableConstraint::new` | `native/core/src/comms/constraints/doppler.rs:69` | Build a validated constraint: `frequency_hz` finite and strictly positive, `limits` pass `TrackingLimits::validate`; defaults `central_mu_km3_s2 = 0.0` (force-free) and no `station_body` (inertially fixed target) |
| `DopplerTrackableConstraint::with_central_mu` | `native/core/src/comms/constraints/doppler.rs:88` | Consuming builder: the two-body `mu` for the analytic spacecraft acceleration in the rate term — finite and at least 0.0 (`0.0` = force-free) |
| `DopplerTrackableConstraint::with_station_body` | `native/core/src/comms/constraints/doppler.rs:101` | Consuming builder: the station parent body for the ground-side uniform-rotation contribution (`a_tgt = omega × v_tgt` with `omega` extracted per evaluation) |
| `DopplerTrackableConstraint` getters | `native/core/src/comms/constraints/doppler.rs:107`-`:124` | `frequency_hz`, `limits`, `central_mu_km3_s2`, `station_body` |
| `DopplerTrackableConstraint::g` (`AccessConstraint` impl) | `native/core/src/comms/constraints/doppler.rs:156` | Switching function `g` = the max over the configured limit excesses (`abs(shift) − max_abs_doppler_hz`, `abs(rate) − max_abs_doppler_rate_hz_s`; AND semantics), so `g < 0` = trackable = access; continuous (Brent-refinable); FROZEN calling convention: observer = the SPACECRAFT, target = the ground-anchored endpoint (the `ElevationConstraint` trap note); never panics — `f64::INFINITY` fail-safe on non-finite states, frame failure, or NaN; `name()` = `"doppler_trackable"` (`:234`) |
| `LinkClosureConstraint::new` | `native/core/src/comms/constraints/link_closure.rs:83` | Build from a validated `LinkBudget` (already validated by `new`/`from_ends`, not re-validated) plus `closure_threshold_db`, which must be finite (rejection names the field); the RF propagation model starts as `FreeSpaceOnly` (preserving the C2 semantics bit-identically); getters `budget` `:122`, `closure_threshold_db` `:128` |
| `LinkClosureConstraint::with_rf_propagation` | `native/core/src/comms/constraints/link_closure.rs:114` | NEW (C3) consuming builder: select the `RfPropagationConfig` applied per instant; validates through `build_rf_propagation` (which calls `config.validate()`), storing both the pure-data config and the built model (the config is the model's single identity — `Clone` rebuilds from it) |
| `LinkClosureConstraint::rf_propagation` | `native/core/src/comms/constraints/link_closure.rs:133` | NEW (C3) getter: the `RfPropagationConfig` applied per instant (`Copy`; round-trips the builder) |
| `LinkClosureConstraint::g` (`AccessConstraint` impl) | `native/core/src/comms/constraints/link_closure.rs:230` | The corrected FROZEN switching function `g = closure_threshold_db − margin_db` (`g < 0` = access) over the same free-space/atmospheric/attitude chain. Successful `g` is finite; invalid positions, coincident geometry, undefined local up, attitude failure, invalid pointing, budget failure, or switching overflow propagates as an error before Brent refinement. |
| `off_boresight_rad` | `native/core/src/comms/link/pointing.rs:63` | C9/C12 FROZEN angle `atan2(‖u × los‖, u · los)` in `[0, π]`, now fallible: attitude and boresight must be finite unit values, line of sight finite and nondegenerate, and intermediates finite. Invalid input is an error rather than substituted `π`. |
| `pointing_loss_db` | `native/core/src/comms/link/pointing.rs:107` | Fallible finite pointing loss `pattern.gain_dbi(0.0, f) − pattern.gain_dbi(θ, f)`. Both gain evaluations and subtraction must succeed finitely; negative finite loss remains valid for a tabulated off-axis lobe above boresight. |
| `AttitudePointing::new` | `native/core/src/comms/link/pointing.rs:117` | NEW (C9). Validating constructor: `boresight_b` finite and unit within 1e-9 (rejection names the field; the `mission/comms.rs` antenna-vector tolerance); getters `source` `:131`, `boresight_b` `:136`, `end` `:141` |
| `LinkClosureConstraint::with_attitude_pointing` | `native/core/src/comms/constraints/link_closure.rs:101` | NEW (C9) consuming builder: apply attitude-driven spacecraft-antenna pointing; without it the constraint keeps ideal pointing (zero off-boresight at both ends — the exact pre-C9 behavior, bit-identical, regression-locked). `PartialEq` compares the attitude as: both `None`, or both `Some` with equal pointed end, per-component bit-equal boresight, and `Arc::ptr_eq` source IDENTITY (a trait object has no value equality) |
| `LinkClosureConstraint::g` attitude path | `native/core/src/comms/constraints/link_closure.rs:262` | With attitude present, sample the source, evaluate the fallible off-boresight angle against observer-to-target LOS, and route it to the pointed sample slot. The observer remains the attitude-bearing spacecraft. Source/geometry errors propagate; valid continuous source intervals remain Brent-refinable. |
| `ContactRequest::validate` attitude rule (d) | `native/core/src/comms/contacts.rs:206` | When `attitude` is `Some`, source `time_bounds()` must contain `link.time_span` within `TRAJECTORY_CONTAINMENT_TOL_S`; out-of-range source evaluation is an explicit error, never a silent no-access instant. |
| `ContactService::compute` C9 pointing path | `native/core/src/comms/contacts.rs:306` | NEW (C9). With `attitude` present: the link-closure gate carries an `AttitudePointing` built from the request source, the resolved spacecraft antenna boresight, and the pointed end derived from the FROZEN link direction (downlink → `Transmit`, uplink → `Receive`), and every series sample fills `off_boresight_rad` / `pointing_loss_db` from the SAME source and boresight (the Brent-refined window edges agree with the series margins); `None` leaves the gate and every pre-C9 column bit-identical (regression-locked) |
| `doppler_shift_hz` | `native/core/src/comms/modem/doppler.rs:48` | First-order Doppler shift `f_rx − f_tx = −(f · km_to_m(range_rate_km_s) / c)` Hz — FROZEN sign `f_rx = f_tx·(1 − range_rate/c)` with positive range rate = opening; `km_to_m` and `SPEED_OF_LIGHT_M_S` from the `comms/link/units.rs` single home; fail-soft neutral: exactly `0.0` on non-finite/non-positive frequency or non-finite rate, exactly `+0.0` (not IEEE `−0.0`) at zero rate. Bit-frozen C2 code: the single home for the shift formula, inherited unchanged by the C4 rate as its exact time derivative |
| `ContactRequest::validate` (`Validatable` impl) | `native/core/src/comms/contacts.rs:156` | (a) the embedded `LinkBudgetRequest` runs the FULL C1 validation chain (including the C3 `rf_propagation` config check and the C4 `central_mu_km3_s2`/`modem` steps 4.6-4.7); (b) `closure_threshold_db` finite; (c) `AccessConfig` tuning: `brent_tol_s`/`tca_tol_s` finite and strictly positive, `brent_max_iter`/`tca_max_iter` at least 1 — every rejection names the field |
| `ContactService::compute` | `native/core/src/comms/contacts.rs:255` | Validate and resolve once; the same fallible RF/atmosphere/attitude authority drives both `compute_access` and the deterministic sample series. Failure aborts before windows/rows are returned, while valid window/series agreement and frozen bits remain unchanged. |
| `GroundTerminalSpec::new` | `native/core/src/comms/network/terminal.rs:29` | Terminal with an empty RF chain (geometry-only, valid) |
| `GroundTerminalSpec::with_antennas` / `with_transmitters` / `with_receivers` | `native/core/src/comms/network/terminal.rs:39` / `:46` / `:53` | Consuming builders replacing each list; re-validate the whole terminal |
| `GroundTerminalSpec::validate` | `native/core/src/comms/network/terminal.rs:61` | Station geometry, then the shared RF-chain rules |
| `GroundTerminalSpec` getters | `native/core/src/comms/network/terminal.rs:67`-`:99` | `station`, `antennas`, `transmitters`, `receivers` + `antenna`/`transmitter`/`receiver` name lookups |
| `AntennaSpec::new` / `validate` | `native/core/src/mission/comms.rs:56` / `:77` | Construct/validate antenna (name, finite `position_b`, unit `boresight_b`/`reference_b`, orthogonality within 1e-6, pattern validity) |
| `AntennaSpec` getters | `native/core/src/mission/comms.rs:96`-`:124` | `name`, `position_b`, `boresight_b`, `reference_b`, `pattern`, `polarization` |
| `TransmitterSpec::new` / `validate` | `native/core/src/mission/comms.rs:139` / `:158` | Construct/validate transmitter (positive frequency/power, non-negative line loss, non-empty names) |
| `TransmitterSpec` getters | `native/core/src/mission/comms.rs:168`-`:190` | `name`, `frequency_hz`, `rf_power_w`, `line_loss_db`, `antenna` |
| `ReceiverNoise::validate` | `native/core/src/mission/comms.rs:211` | Positive finite temperature or finite G/T |
| `ReceiverSpec::new` / `validate` | `native/core/src/mission/comms.rs:239` / `:256` | Construct/validate receiver (names, noise model, non-negative line loss) |
| `ReceiverSpec` getters | `native/core/src/mission/comms.rs:265`-`:282` | `name`, `antenna`, `noise`, `line_loss_db` |
| `CommsSubsystem::new` | `native/core/src/mission/comms.rs:566` | Empty subsystem (valid; populate via builders) |
| `CommsSubsystem::with_antennas` / `with_transmitters` / `with_receivers` / `with_transponders` | `native/core/src/mission/comms.rs:571` / `:578` / `:585` / `:592` | Consuming builders replacing each list (`with_transponders` NEW in C5); re-validate the whole chain |
| `CommsSubsystem::validate` | `native/core/src/mission/comms.rs:602` | Full RF-chain validation (elements, unique names, antenna cross-references — C5: transponder list included); called by `Spacecraft::validate` |
| `CommsSubsystem` getters | `native/core/src/mission/comms.rs:608`-`:648` | `antennas`, `transmitters`, `receivers`, `transponders` (C5) + `antenna`/`transmitter`/`receiver`/`transponder` (C5) name lookups |
| `Spacecraft::with_comms` | `native/core/src/mission/spacecraft.rs:458` | Builder: attach `CommsSubsystem`; revalidates the spacecraft |
| `Spacecraft::comms` | `native/core/src/mission/spacecraft.rs:497` | Getter: `Option<&CommsSubsystem>`; `None` when no comms subsystem is configured |
| `combined_cn0_dbhz` | `native/core/src/comms/link/units.rs:60` | NEW (C5). Transparent-transponder end-to-end C/N0: reciprocal per-leg combination in the LINEAR domain (`1/(c/n0)_total = Σ 1/(c/n0)_leg`, all dB math via the `db`/`undb` single homes). Two equal legs cost exactly `10·log10(2)` dB; edge semantics — empty slice or any `NEG_INFINITY` leg gives `NEG_INFINITY` (a dead leg kills the chain), an `INFINITY` leg is transparent, NaN propagates |
| `TransponderSpec::new` / `validate` | `native/core/src/mission/comms.rs:314` / `:333` | Construct/validate transponder (non-empty name and antenna refs, finite translation and gain) |
| `TransponderSpec` getters | `native/core/src/mission/comms.rs:359`-`:379` | `name`, `receive_antenna`, `transmit_antenna`, `translation_frequency_hz`, `gain_db` |
| `LinkHardwareEnd` / `LinkHardwareSpec` | `native/core/src/comms/network/link.rs` | Trajectory-free borrowed RF endpoint/link definition. It owns endpoint validation, element/antenna resolution, static budget bounds, RF propagation compatibility, and modem validation; executable `LinkSpec` delegates to it. |
| `LinkSpec::direction` | `native/core/src/comms/network/link.rs:133` | FROZEN direction derivation from the end kinds: ground→space = `Uplink`, space→ground = `Downlink`, space→space = `Crosslink`, ground→ground rejected |
| `LinkSpec::validate` | `native/core/src/comms/network/link.rs:162` | Both ends valid, direction supported, named elements resolvable (through `budget`), `rf_propagation` config + carrier-window checks, the FROZEN v1 crosslink-FreeSpaceOnly rule, optional modem validation |
| `LinkSpec::resolve` | `native/core/src/comms/network/link.rs:202` | End-agnostic element resolution: `(transmitter, tx_antenna, receiver, rx_antenna)`, each antenna resolved from the SAME end as its owning element — the generalization of the C1 `resolve_link_ends` |
| `LinkSpec::budget` | `native/core/src/comms/network/link.rs:237` | Build the direction-agnostic static `LinkBudget` from the resolved ends (FROZEN chain order; the single numeric source of truth for the spec's bounds) |
| `LinkSpec::to_link_budget_request` | `native/core/src/comms/network/link.rs:254` | Bridge a ground-ended spec onto the C1 `LinkBudgetRequest` (uplink/downlink only; crosslinks rejected — they use `CrosslinkContactRequest`); copies every field so the C1 chain reproduces bit-identically |
| `RelayPathDefinition::new` / `validate` | `native/core/src/comms/network/relay.rs` | Trajectory-free single home for deterministic relay rules: ≥ 2 legs; one junction transponder per relay node; every hardware leg validates; junction subsystems match; transponder names resolve; receive/transmit antenna wiring matches; carrier translation is consistent within rel 1e-9; rate/requirement are bit-equal. Config structural lowering calls it before propagation. |
| `RelayPath::new` / `validate` | `native/core/src/comms/network/relay.rs` | Executable trajectory-bearing path; projects each `LinkSpec` into `LinkHardwareSpec` and delegates all deterministic validation to `RelayPathDefinition`. |
| `RelayPath::legs` / `transponders` | `native/core/src/comms/network/relay.rs:219` / `:225` | The legs and junction transponder names, in signal order |
| `CrosslinkContactRequest::validate` (`Validatable` impl) | `native/core/src/comms/crosslink.rs:149` | Full `LinkSpec::validate` + the crosslink direction gate; finite threshold; `AccessConfig` tuning; skimming ≥ 0; `mu` ≥ 0; occluders resolve; BOTH end trajectories share ONE frame origin UNCONDITIONALLY (case-insensitive — a mixed-origin pair would silently omit the body-to-body offset) plus the FROZEN v1 earth-centered frame rule when occluders are non-empty; span/step/containment in BOTH trajectories; dimensional-km units; sample cap (`MAX_LINK_BUDGET_SAMPLES`) |
| `CrosslinkContactService::compute` | `native/core/src/comms/crosslink.rs:369` | Validate; resolve ends and build the budget ONCE; run `compute_access` with observer = the TRANSMIT end (FROZEN: `tca_range_km` = inter-satellite slant range; `max_elevation_rad`/ids stay `None`) over [occlusion, link closure] (AND); evaluate the series on the C1 deterministic grid (relative geometry, C4 Doppler columns via the shared doppler home with the documented v1 two-body model at BOTH ends, modem columns via `ModemSeriesState`, `occluded` from the SAME constraint instance); wrapped in `run_observed("comms.crosslink", …)`; errors loud, fully deterministic |
| `RelayContactRequest::validate` (`Validatable` impl) | `native/core/src/comms/relay.rs:92` | Path re-validation, finite threshold, `AccessConfig` tuning, skimming ≥ 0, `mu` ≥ 0, occluders resolve against the global body registry REGARDLESS of leg mix (ground-only paths never forward them, so delegation would silently discard an unknown body), span/step numeric bounds; leg-level containment/caps delegated to the per-leg sub-requests inside `compute` |
| `RelayContactService::compute` | `native/core/src/comms/relay.rs:467` | Validate; build + validate EVERY per-leg sub-request first (C2 `ContactRequest` for ground legs via `to_link_budget_request`, C5 `CrosslinkContactRequest` for crosslink legs — errors name the leg and surface before any window is computed); run each leg through its own engine in signal order; derive the end-to-end windows — the per-leg intersection (`intersect_all`) gated via `intersect_windows` on the Brent-refined closed intervals of the COMPOSED margin (module-private `LegMarginEvaluator` per leg, the SAME budget/`LinkClosureConstraint` machinery the per-leg engines refine against; `closed_windows_of` mirrors the `compute_access` phase-1/2 pattern through the shared `refine_crossing`); compose the end-to-end series through `combined_cn0_dbhz` on the shared deterministic grid (defensive bit-equal grid assertions); wrapped in `run_observed("comms.relay", …)`; fully deterministic |
| `intersect_windows` | `native/core/src/comms/intervals.rs:54` | Intersect two window lists (AND): every strictly-positive-duration pairwise overlap `[max(starts), min(ends)]`; touching endpoints DROPPED; overlapping windows WITHIN one input list are coalesced to their union first (each instant counted once), so the output is sorted/disjoint even for hand-built inputs; tca fields inherited from the a-side parent (documented as NOT meaningful), `max_elevation_rad`/ids cleared |
| `intersect_all` | `native/core/src/comms/intervals.rs:98` | Left fold of `intersect_windows` over per-leg window lists (empty outer slice = no path; single leg = cloned + sorted + coalesced) |
| `RecorderSpec::new` / `validate` | `native/core/src/mission/comms.rs:402` / `:416` | NEW (C6). Construct/validate the recorder: `capacity_bits` finite and strictly positive; `initial_fill_bits` finite, at least 0.0, and at most `capacity_bits` (equality allowed — a full recorder is valid); every rejection names the field and bound |
| `RecorderSpec::capacity_bits` / `initial_fill_bits` | `native/core/src/mission/comms.rs:439` / `:444` | NEW (C6). Per-field getters (bits) |
| `DataGenerationProfile::validate` | `native/core/src/comms/simulation/profile.rs:52` | NEW (C6). Per-variant rules (every rejection names the variant, field, value, and bound): `ConstantRate` rate finite ≥ 0; `DutyCycled` rate finite ≥ 0, period finite > 0, duty fraction finite in `(0, 1]`; `PiecewiseTimeline` non-empty, finite strictly increasing knot times (the first knot MAY be > 0), rates finite ≥ 0 |
| `DataGenerationProfile::rate_bps` | `native/core/src/comms/simulation/profile.rs:124` | NEW (C6). Generation rate at `t_s` seconds since the simulation start — pure, never panics, fail-soft 0.0 on non-finite `t_s`; FROZEN boundary semantics: `DutyCycled` ON iff `t.rem_euclid(period)` STRICTLY below `duty · period` (ON-to-OFF edge OFF, period boundary ON, duty 1.0 always ON); `PiecewiseTimeline` zero-order hold (0.0 strictly before the first knot, new rate exactly AT a knot, last rate held forever) |
| `DataFlowSim::run` | `native/core/src/comms/simulation/flow.rs:199` | NEW (C6). The FROZEN march (tests replay it bit-identically), per sample `i`: (1) record state-at-sample (fill + three cumulatives); (2) `gen_rate = profile.rate_bps(i · step_s)` — grid time as the PRODUCT, never repeated addition; (3) final sample records `downlink_rate_bps = 0.0` and stops, otherwise `generated = gen_rate · dt`; `scheduled = link_closed[i] ? drain_rate_bps[i] : 0`; `drained = min(scheduled · dt, fill + generated)` (never-negative fill; pass-through allowed); `dropped = max(fill + generated − drained − capacity, 0)` (drop-new AFTER the drain); achieved `downlink_rate_bps[i] = drained / dt`. Rejects loudly: invalid profile/recorder (defensive re-run), non-positive/non-finite `step_s`, zero samples, `link_closed` length mismatch, over `MAX_DATA_FLOW_SAMPLES`, non-finite or negative drain entries |
| `CommsSimulationRequest::validate` (`Validatable` impl) | `native/core/src/comms/simulation/service.rs:213` | NEW (C6), in check order: (a) the embedded `ContactRequest` / `RelayContactRequest` passes its OWN `Validatable` boundary (the validated inner is re-wrapped); (b) the `DataGenerationProfile` validates; (c) the `RecorderSpec` validates (defense in depth — unconstructible invalid through its public API); (d) `sim_step_s` when `Some(dt)`: finite, strictly positive, and the derived count over the source span (single-home `sample_count`) at most `MAX_DATA_FLOW_SAMPLES` |
| `CommsSimulationService::simulate` | `native/core/src/comms/simulation/service.rs:455` | NEW (C6). Wrapped in `run_observed("comms.simulate", …)`. Steps (FROZEN choices inline): validate + destructure; read source scalars BEFORE the move; run the engine (`ContactService::compute` with no extra constraints, or `RelayContactService::compute` whose `end_to_end_windows` become the response windows) — engine errors propagate loudly; build the sim grid `t_i = start + i·dt` with `dt = sim_step_s.unwrap_or(source_step)` via the single-home `sample_count` (defensive grid-contract checks: non-empty series; default-grid length equality); build per-sample margin / link-closed (window membership, BOTH endpoints inclusive) / scheduled-drain vectors (index-identical on the default grid, ZOH floor index on an explicit grid; modem achieved column else the raw-bit-rate fallback; relay always the path rate); march `DataFlowSim`; assemble `CommsTelemetry` and DEFENSIVELY re-validate it; reduce the summary; respond. Fully deterministic — bit-identical replay is a test invariant |
| `solar_input_w` / `validated_solar_input_w` | `native/core/src/power/energy.rs` (P0 move; the legacy comms re-exports were deleted in P7) | C7/C11. Solar power at one sample, W: the FROZEN factor order `solar_irradiance_w_m2(d) · area · cell_efficiency · incidence · nu` (the inverse-square irradiance at the spacecraft-to-sun range `d`) with `nu` from the frozen `environment/eclipse` `cylindrical_shadow_fraction` (never re-derived); sun-tracking incidence exactly 1.0, body-fixed LVLH through the frozen RSW triad (`LocalOrbitalBasis::rsw`) clamped at 0.0. FALLIBLE (the C11 audit hardening): invalid raw or derived geometry is a loud error, never publishable darkness; valid-input bits and op order stay frozen. Both comms services use only the crate-private fallible wrapper `validated_solar_input_w`, which rejects non-finite or degenerate raw/derived geometry and undefined LVLH before series publication or a battery march; exact zero remains valid eclipse or non-illuminated incidence — full contract in [power.md](power.md) |
| `battery_delta_wh` / `battery_step_wh` | `native/core/src/power/energy.rs:219` / `:237` (P0 move) | NEW (C7). The frozen battery integration (net · dt / `SECONDS_PER_HOUR`, then · charge_eff or / discharge_eff) and its min/max-ASSIGNMENT clamp to `[floor_wh, capacity_wh]` (exact by construction) — full rows in [power.md](power.md) |
| `transmit_gate_allows` | `native/core/src/power/energy.rs:270` (P0 move) | NEW (C7). The FROZEN transmit gate rule (step-start ZOH; STRICTLY above the floor AND the projected unclamped with-transmit state at least the floor) — full row in [power.md](power.md) |
| `DataFlowSim::run` power extension | `native/core/src/comms/simulation/flow.rs:218` | NEW (C7; trait-delegated since P7). With `power: Some`: the battery starts at `initial_battery_wh` (P3; default FULL); state-at-sample pushes `battery_wh`; per step the gate decides at step start and a gated step zeroes the WHOLE step's drain; `load_w` = base + transmit while transmitting; `battery_step_wh` update with a loud per-sample overflow guard. Since P7 these per-step ops execute inside `EnergyBalanceModel::step` (`power/simulation/transmit.rs`) — the same float operations in the same order, bit-identical (goldens prove); the five power validations moved into `EnergyBalanceModel::new` with byte-identical messages. With `power: None` the executed float ops are BIT-IDENTICAL to the C6 march (regression-locked) and the power channels stay empty |
| `CommsSimulationRequest::validate` power rules | `native/core/src/comms/simulation/service.rs:469`-`:520` | NEW (C7, amended P7). Rules (f1)–(f4) plus the P7 (f1') tier rule: subsystem validates; both fidelity tiers accepted (exhaustive match on the closed enum); ground sources only; downlink only; the loads spec must key the ground link's transmitter — see Validation Rules |
| `CommsSimulationService::simulate` power steps | `native/core/src/comms/simulation/service.rs:455` | NEW (C7, per-tier since P7). Step (2c): precompute the per-sample series on the sim grid from the request trajectory (`StateProvider::state_at`) and the SPICE-backed sun state relative to the trajectory frame's central body (the occulting body; cylindrical shadow) BEFORE the source moves into the engine — the bit-frozen C7 series through the fallible `validated_solar_input_w` boundary on the `EnergyBalance` tier; the `g_effective` + incident-W series through the P4/P7 flux single home `evaluate_solar_flux_sample` (analytic pointing only) on the `Electrical` tier; step (6): the march runs `DataFlowSim::run` with the `PowerFlowInput` bridge (`EnergyBalance` / `power: None`) or builds `ElectricalModel` and runs `run_with_model` (`Electrical`); step (7): the telemetry power fields fill from the march plus `TransmitGateEvent::from_flags` (empty when `power` is `None` — C6-identical); the `solar_input_w` channel is TIER-DEPENDENT (converted array W on the energy tier, incident-on-array W on the electrical tier) and `soc` / `bus_v` forward the electrical march channels |
| Comms service power steps (network) | `native/core/src/comms/network/service.rs` | The network service resolves each sample then calls `validated_solar_input_w` before appending it (EnergyBalance tier only — rule (i1')). Failure returns no power series, battery march, or telemetry response. Complete validated series retain the frozen C7 `NetworkPowerInput` march behavior. |
| `TransmitGateEvent::from_flags` | `native/core/src/analysis/comms/telemetry.rs:105` | NEW (C7). Collapse per-sample gate flags into grid-quantized maximal runs (deterministic, never panics; mismatched lengths truncate defensively) |
| `Spacecraft::with_power` | `native/core/src/mission/spacecraft.rs:466` | NEW (C7). Builder: attach a `PowerSubsystem`; revalidates the spacecraft (the `with_comms` pattern) |
| `Spacecraft::power` | `native/core/src/mission/spacecraft.rs:512` | NEW (C7). Getter: `Option<&PowerSubsystem>`; `None` when no power subsystem is configured |
| `ContactOpportunity::validate` | `native/core/src/comms/scheduling/opportunity.rs:36` | NEW (C8). Non-empty ids; finite times with `start_et_s` STRICTLY before `end_et_s`; rates finite and ≥ 0 with `peak_rate_bps >= mean_rate_bps`; finite priority (any sign) — every rejection names the field, value, and bound |
| `ContactOpportunity::duration_s` | `native/core/src/comms/scheduling/opportunity.rs:88` | NEW (C8). `end_et_s − start_et_s`, seconds |
| `ContactOpportunity::total_order` | `native/core/src/comms/scheduling/opportunity.rs:103` | NEW (C8). The FROZEN total processing order (see FROZEN Conventions): a comparator over EVERY field, so `Equal` implies field-identical — the permutation-stability guarantee |
| `StationCapacity::validate` | `native/core/src/comms/scheduling/scheduler.rs:40` | NEW (C8). Non-empty `station_id`; `antenna_count >= 1`; `setup_s`/`teardown_s` finite and ≥ 0 — rejections name the station and field |
| `StationCapacity::from_terminal` | `native/core/src/comms/scheduling/scheduler.rs:68` | NEW (C8). Read the capacity off a `GroundTerminalSpec` (station id + the three C8 capacity fields); infallible — the terminal builders already validated them |
| `RejectionReason::as_str` | `native/core/src/comms/scheduling/scheduler.rs:91` | NEW (C8). Stable snake_case transport ids: `no_free_antenna` / `spacecraft_busy` / `trim_below_floor` |
| `GreedyPriorityScheduler::new` / `default` | `native/core/src/comms/scheduling/scheduler.rs:179` / `:205` | NEW (C8). Scheduler WITHOUT trimming (blocked opportunities rejected whole) |
| `GreedyPriorityScheduler::with_trimming` | `native/core/src/comms/scheduling/scheduler.rs:188` | NEW (C8). Enable trimming with the `min_contact_s` floor — finite and STRICTLY positive (rejection names the field) |
| `GreedyPriorityScheduler::trim_min_contact_s` | `native/core/src/comms/scheduling/scheduler.rs:200` | NEW (C8). The floor, `None` = trimming disabled |
| `GreedyPriorityScheduler::schedule` (`ContactScheduler` impl) | `native/core/src/comms/scheduling/scheduler.rs:286` | NEW (C8). The FROZEN greedy algorithm, steps (a)–(f) documented inline: (a) loud validation — every station validates, station ids unique, every opportunity validates and resolves its `station_id` (empty opportunities Ok); (b) total-order sort; (c) per-station per-antenna busy occupancy with the strict-overlap/touching-allowed rule; (d) full fit on the first conflict-free antenna ascending; (e) optional trim to the first at-or-above-floor free-gap candidate (antenna ascending, gap time ascending); (f) reject `NoFreeAntenna`/`TrimBelowFloor`. Plain comparisons everywhere — fully deterministic, no RNG |
| `ScheduleMetrics::compute` | `native/core/src/comms/scheduling/metrics.rs:83` | NEW (C8). Reduce a `Schedule` over `(start, end)` horizon (finite, start < end): the FROZEN conflict/utilization arithmetic (see FROZEN Conventions); loud validation — stations validate, ids unique, every contact's station resolves |
| `ContactBatchService::run` / `run_with_parallelism` | `native/core/src/comms/scheduling/batch.rs:117` / `:131` | NEW (C8). One C2/C4 contact search per item over rayon (`Some(1)` sequential, `Some(n)` a sized pool, `None` the global pool); empty batch returns immediately (`wall_time_ms = 0`) BEFORE `run_observed`; oversize (> `MAX_CONTACT_BATCH_SIZE`) rejects whole ("exceeds the supported limit"); per-item failures isolated in input order; bit-identical across thread counts |
| `ContactBatchItemResult::is_ok` / `is_err` | `native/core/src/comms/scheduling/batch.rs:60` / `:65` | NEW (C8). Per-item outcome predicates |
| `ContactBatchResponse::success_count` / `failure_count` | `native/core/src/comms/scheduling/batch.rs:100` / `:105` | NEW (C8). Outcome counts over `results` |
| `opportunities_from_windows` | `native/core/src/comms/scheduling/batch.rs:247` | NEW (C8). The FROZEN mean/peak achievable-rate derivation: one `ContactOpportunity` per window (engine order) reduced from the C4 series with inclusive endpoint membership, arithmetic mean + `f64::max` peak, `achieved_info_rate_bps` else the modem-absent fallback rate, the midpoint-nearest zero-sample rule (ties to the EARLIER sample), and the defensive empty-series fallback |
| `GroundTerminalSpec::with_antenna_count` / `with_setup_teardown_s` | `native/core/src/comms/network/terminal.rs:92` / `:100` | NEW (C8). Consuming capacity builders; re-validate the whole terminal |
| `GroundTerminalSpec::antenna_count` / `setup_s` / `teardown_s` | `native/core/src/comms/network/terminal.rs:167` / `:172` / `:177` | NEW (C8). Capacity getters (defaults 1 / 0.0 / 0.0) |
| `CommsSimulationRequest::validate` schedule rule (g) | `native/core/src/comms/simulation/service.rs:365` | NEW (C8). When `schedule` is `Some`: every interval has finite endpoints and `start` STRICTLY before `end` (rejections name `schedule[i]` and the values); an EMPTY vec is VALID (zero scheduled contact time); sorting/disjointness NOT required (coalesced downstream by the interval single home) |
| `CommsSimulationService::simulate` schedule-gate step (5-pre) | `native/core/src/comms/simulation/service.rs:676` | NEW (C8). `None` leaves the step (5c) membership list as the RAW response windows (the C6/C7 code path, bit-identical); `Some` lifts the schedule intervals into `AccessWindow` values and intersects them with the raw windows through the single-home `intersect_windows` (response windows a-side, so tca fields inherit from the REAL windows; zero-length overlaps dropped, overlapping inputs coalesced); the gate enters the march ONLY through the `link_closed` flags — source-agnostic (Ground AND Relay) |

### Internal API (crate-private)

| Item | Location | Description |
|------|----------|-------------|
| `validate_rf_chain` | `native/core/src/mission/comms.rs:454` | Shared RF-chain rules (single home): every element valid, names unique within each list, every transmitter/receiver antenna reference resolvable; used by both `CommsSubsystem` and `GroundTerminalSpec` |
| `validate_transponders` | `native/core/src/mission/comms.rs:495` | NEW (C5), module-private. Transponder-list rules: every transponder valid, names unique, BOTH antenna references resolvable — deliberately separate from `validate_rf_chain` (ground terminals have no transponders); called only from `CommsSubsystem::validate` |
| `TRANSLATION_REL_TOL` | `native/core/src/comms/network/relay.rs:24` | NEW (C5), module-private. Relative tolerance (1e-9 of the outgoing carrier) of the junction carrier-translation consistency rule |
| `resolve_link_ends` | `native/core/src/comms/link/service.rs:183` | `pub(crate)` since C2. Direction-based end resolution (FROZEN convention): downlink resolves the transmitter in the spacecraft subsystem and the receiver in the terminal, uplink the reverse; antennas re-resolved defensively from the SAME end as their owning element; shared by request validation, `LinkAnalysisService::compute`, and — the C2 single-home reuse — `comms/contacts.rs` (never duplicated) |
| `sample_count` | `native/core/src/comms/link/service.rs:296` | `pub(crate)` since C2. Grid size `floor((end − start)/step) + 1` computed in f64 so pathological span/step pairs cannot overflow `usize`; reused by `comms/contacts.rs` so the contact series shares the C1 deterministic grid-snap logic (single home) |
| `TRAJECTORY_CONTAINMENT_TOL_S` | `native/core/src/comms/link/service.rs:81` | 1e-6 s slack on the time-span containment check (absorbs f64 epoch-offset rounding without admitting genuinely out-of-range spans) |
| `sample_range_acceleration` | `native/core/src/comms/link/service.rs:355` | `pub(crate)`, C4. The single home for the series Doppler-rate geometry: analytic range acceleration of one sample — station J2000 state through the inverse body-fixed transform (velocity = the transport term), station acceleration `omega × v_st` via `rotation_vector_j2000` (uniform rotation), spacecraft two-body point mass via `two_body_acceleration_km_s2` — fed to `range_acceleration_km_s2`; imported by `comms/contacts.rs` (never duplicated) |
| `two_body_acceleration_km_s2` | `native/core/src/comms/link/service.rs:323` | `pub(crate)`. The SINGLE textual home of the documented v1 two-body point-mass acceleration `−mu·r/‖r‖³` (`mu = 0.0` = force-free; degenerate norm fail-soft zero) shared by the C4 ground series (`sample_range_acceleration`) and the C5 crosslink series (`comms/crosslink.rs` imports it) — a model change lands in both `doppler_rate_hz_s` columns at once |
| `same_frame_origin` | `native/core/src/comms/crosslink.rs:72` | Module-private. Case-insensitive frame-origin equality (`CentralBody` names, `Sun`/`CentralBody("sun")` equivalence, barycenters, opaque labels; mixed kinds differ) backing the unconditional crosslink origin-equality rule |
| `LegMarginEvaluator` | `native/core/src/comms/relay.rs:283` | Module-private continuous per-leg margin evaluator over the same constraint/provider pairing as each leg engine. Provider, constraint, inversion, recovered C/N0, combined C/N0, Eb/N0, margin, and switching arithmetic are fallible and finite; failure aborts the relay result rather than entering composition as a sentinel. |
| `closed_windows_of` | `native/core/src/comms/relay.rs:413` | Module-private. Closed intervals (`g < 0`) of a continuous switching function over the span: the `compute_access` phase-1/2 coarse-grid + Brent pattern (shared `refine_crossing`) without TCA characterization; feeds the composed-margin gate of the end-to-end windows |
| `ModemSeriesState` | `native/core/src/comms/link/service.rs:401` | `pub(crate)`, C4/C12 single home for modem-column math threaded through a sample loop. `step` validates finite C/N0, indices, margins, Eb/N0, BER/FER, and achieved rate, then commits `current_index` only after every calculation succeeds; failure cannot partially advance ACM state or publish a modem row. |
| `ModemConfig::resolve` | `native/core/src/comms/modem/config.rs:101` | `pub(crate)`, C4. Resolve the ladder against the embedded table and build the ACM policy — the pair both series loops thread per sample; re-validates defensively (single validation source) |
| `validate_rate` | `native/core/src/comms/simulation/profile.rs:156` | NEW (C6), module-private. Shared profile rate rule: finite and at least 0.0, error naming the variant and field |
| `ContactSource::time_span` / `sample_step_s` / `fallback_rate_bps` | `native/core/src/comms/simulation/service.rs:97` / `:107` / `:120` | NEW (C6), module-private. Source scalars read before the engine move: the absolute `(start, end)` span; the contact step (the FROZEN default march grid); the modem-absent fallback rate — the link's `bit_rate_bps` for ground sources, `legs()[0].bit_rate_bps` for relay sources (bit-equal across legs by `RelayPath` rule 8, the C5 one-end-to-end-rate freeze) |
| `SourceSeries` | `native/core/src/comms/simulation/service.rs:328` | NEW (C6), module-private. Engine-produced per-sample series feeding the march's ZOH lookup: `Ground(Vec<ContactSamplePoint>)` / `Relay(Vec<RelayEndToEndSample>)`; both expose the margin column (`margin_db` `:347`), only ground series carry the C4 modem achieved-rate column (`scheduled_drain_rate_bps` `:362` — `achieved_info_rate_bps` else the fallback; relay always the fallback; the closure gate is NOT applied here, `DataFlowSim` gates on `link_closed`) |
| `PowerPrecompute` | `native/core/src/comms/simulation/service.rs:779` | NEW (C7, extended P7), function-local (inside `simulate`). The precomputed per-sample series (the C7 solar series, plus the P7 electrical-tier `g_effective` series) and the resolved transmit load, built at step (2c) before the source moves into the engine and consumed by the march bridge (step 6) and the telemetry assembly (step 7) |
| `busy_conflict` | `native/core/src/comms/scheduling/scheduler.rs:214` | NEW (C8), module-private. The FROZEN strict-overlap rule: `[s1, e1]` and `[s2, e2]` conflict iff `s1 < e2 && s2 < e1` (touching endpoints do NOT conflict) |
| `insert_busy_sorted` | `native/core/src/comms/scheduling/scheduler.rs:221` | NEW (C8), module-private. Keep an antenna's occupancy list sorted by busy start (starts are unique on one antenna, so the plain `<` partition is deterministic) |
| `nearest_to_midpoint` | `native/core/src/comms/scheduling/batch.rs:297` | NEW (C8), module-private. The series sample nearest a window midpoint; exact-distance ties resolve to the EARLIER sample (strict `<` over the time-ordered series); `None` only for an empty series |

## Validation Rules

- Antenna frame: `boresight_b`/`reference_b` finite unit vectors within
  `1e-9`; `|boresight_b · reference_b| <= 1e-6` (orthogonality); `position_b`
  finite (`native/core/src/mission/comms.rs:77`)
- `GainPattern::Gaussian`: finite peak; HPBW finite, strictly positive, at
  most π (`native/core/src/comms/link/pattern.rs:40`)
- `GainPattern::Parabolic`: diameter finite positive; aperture efficiency in
  `(0, 1]` (`native/core/src/comms/link/pattern.rs:60`)
- `GainPattern::Tabulated`: at least 2 finite points, first angle exactly
  0.0 rad, strictly increasing angles, coverage to at least π
  (`native/core/src/comms/link/pattern.rs:81`)
- `GainPattern::gain_dbi` (C12): every call revalidates the directly
  constructible enum, requires a finite angle in `[0, π]` and positive finite
  carrier frequency, and rejects non-finite formula/interpolation results;
  `LinkBudget::new` probes both angular endpoints at its carrier before the
  budget becomes executable (`native/core/src/comms/link/pattern.rs:133`)
- Transmitter: frequency and RF power finite positive; line loss finite
  non-negative (`native/core/src/mission/comms.rs:158`)
- Receiver noise: temperature finite positive, or G/T finite
  (`native/core/src/mission/comms.rs:211`)
- RF chain: names non-empty and unique per list; antenna references must
  resolve within the same subsystem/terminal
  (`native/core/src/mission/comms.rs:454`)
- `TransponderSpec` (C5): non-empty name and antenna references; finite
  `translation_frequency_hz` (signed, zero allowed) and `gain_db`
  (`native/core/src/mission/comms.rs:333`); subsystem cross-validation —
  unique transponder names, both antenna references resolvable in the
  owning subsystem (`native/core/src/mission/comms.rs:495`)
- `GroundTerminalSpec` re-runs `GroundStationSpec` validation (latitude in
  `[-π/2, π/2]`, finite longitude, non-negative altitude, elevation mask in
  the open `(-π/2, π/2)`) before the RF chain
  (`native/core/src/comms/network/terminal.rs:61`)
- `LinkBudget` numeric bounds: frequency, tx power, and bit rate finite
  positive; tx/rx line losses finite non-negative; required Eb/N0 finite
  (any sign); tx/rx patterns must evaluate finitely at the carrier and receiver
  noise is re-validated
  (`native/core/src/comms/link/budget.rs:215`)
- `LinkSample` / `LinkBudget::evaluate` (C12): construction requires positive
  finite range, both pointing angles finite in `[0, π]`, and finite
  nonnegative atmospheric loss. Evaluation rechecks those invariants and
  rejects every non-finite gain, loss, EIRP, G/T, C/N0, Eb/N0, or margin before
  constructing a breakdown (`native/core/src/comms/link/budget.rs:94` / `:325`)
- `ModemConfig`: `symbol_rate_hz` finite and strictly positive; ladder
  ids non-empty, unique, every id resolving against the embedded
  `ModCodRegistry` table, spectral efficiency AND required C/N0
  (`required_cn0_rel_db`, the fixed-symbol-rate robustness metric)
  STRICTLY INCREASING along the ladder (the frozen most-robust-first
  order on both axes); `AcmConfig::validate`; one `build_acm_policy` dry
  run so fixed/initial MODCOD ids absent from the LADDER and
  chatter-regime hold bands are rejected at the request boundary
  (`native/core/src/comms/modem/config.rs:48`)
- `AcmConfig::ThresholdHysteresis`: both thresholds finite and
  `up_threshold_db` STRICTLY GREATER than `down_threshold_db` (the
  ladder-independent half of the no-chatter guarantee); the
  ladder-dependent half in `build_acm_policy` requires the hold band
  `up - down` to be at least EVERY adjacent-rung `required_cn0_rel_db`
  delta, otherwise a constant C/N0 alternates two rungs on every sample;
  `FixedModCod` numerics are ladder-membership checks in
  `build_acm_policy` (`native/core/src/comms/modem/acm.rs:87`)
- `TrackingLimits`: every present limit finite and strictly positive; at
  least one of `max_abs_doppler_hz` / `max_abs_doppler_rate_hz_s`
  present (`native/core/src/comms/modem/doppler.rs:166`)
- `DopplerTrackableConstraint`: `frequency_hz` finite and strictly
  positive; `limits` pass `TrackingLimits::validate`; `with_central_mu`
  requires finite `mu` at least 0.0
  (`native/core/src/comms/constraints/doppler.rs:69` / `:88`)
- Central-mu resolution (transport, FROZEN precedence): an explicit
  `central_mu_km3_s2` DTO value must be finite and at least 0.0
  (`/spec/central_mu_km3_s2`); absent resolves the scenario central body
  from `global_body_registry()` (`mu_km3_s2`), else 0.0 force-free
  (`native/config/src/operations/comms.rs:527` / `:543`)
- `LinkBudgetRequest` (in `Validatable::validate` order,
  `native/core/src/comms/link/service.rs:426`): (1) both end specs
  self-validate (station geometry + full RF chains); (2–3) direction-based
  end resolution — the named transmitter/receiver must exist on the
  direction-appropriate end, and its antenna reference must resolve on the
  SAME end (`service.rs:435`); (4) `LinkBudget::from_ends` is the single
  source of numeric truth for the chain bounds (`service.rs:441`); (4.5,
  C3) `rf_propagation.validate()` — bad configs are rejected at the
  request boundary with the core `environment/rf` message naming the field
  (single validation source; the factory re-validates)
  (`service.rs:450`); (4.6, NEW in C4) `central_mu_km3_s2` finite and at
  least 0.0 (`0.0` = force-free) (`service.rs:462`); (4.7, NEW in C4) the
  optional `modem` block passes `ModemConfig::validate` — bad
  ladders/policies rejected at the boundary with the core
  `comms/modem/config.rs` message (`service.rs:471`); (5)
  `time_span` finite with start strictly less than end, `sample_step_s`
  finite positive (`service.rs:477`); (6) time-span containment in the
  trajectory bounds within `TRAJECTORY_CONTAINMENT_TOL_S` — out-of-range
  epochs would otherwise be silently clamped (`service.rs:524`); (7)
  geometry guard — the trajectory frame origin must be the station's
  parent body and the units dimensional km, or the topocentric differencing
  would produce silently wrong rows (`service.rs:539`); (8) sample count at
  most `MAX_LINK_BUDGET_SAMPLES` (`service.rs:569`)
- `LinkClosureConstraint::new`: `closure_threshold_db` must be finite —
  the FROZEN switching function `g = closure_threshold_db − margin_db`
  must stay meaningful for Brent refinement
  (`native/core/src/comms/constraints/link_closure.rs:83`);
  `with_rf_propagation` validates the config through
  `build_rf_propagation` (windows: water vapor `[0, 50]` g/m³, rain rate
  `[0, 500]` mm/h, exceedance `[0.001, 5]` %, rain height `[0, 20]` km —
  the `environment/rf` single source)
  (`native/core/src/comms/constraints/link_closure.rs:114`)
- Executable link consumers (C12): link analysis, contact, crosslink, closure,
  modem, and relay composition propagate `LinkSample`, pointing, gain, FSPL,
  and budget failures. Modem rung state commits only after finite
  margin/Eb/N0/BER/FER/rate computation, relay C/N0 recovery/composition is
  finite-checked, and no failed evaluation returns a partial series, window,
  telemetry group, binding value, or transport response.
- `ContactRequest` (in `Validatable::validate` order,
  `native/core/src/comms/contacts.rs:163`): (a) the embedded
  `LinkBudgetRequest` runs the FULL C1 chain above (including the C3
  `rf_propagation` step 4.5 and the C4 `central_mu_km3_s2`/`modem` steps
  4.6-4.7); (b)
  `closure_threshold_db` finite; (c) `AccessConfig` tuning —
  `brent_tol_s`/`tca_tol_s` finite and strictly positive,
  `brent_max_iter`/`tca_max_iter` at least 1; every rejection names the
  offending field
- `LinkSpec` (C5, in `validate` order,
  `native/core/src/comms/network/link.rs:162`): (1) both ends
  self-validate (station geometry + full RF chains); (2) the end pair
  implies a supported direction (ground-to-ground rejected); (3-4) the
  named transmitter/receiver resolve on their OWN ends with their
  antenna references resolving on the SAME end, and the resolved chain
  builds a `LinkBudget` (the single numeric source of truth); (5)
  `rf_propagation` config + carrier frequency-validity windows; (6) the
  FROZEN v1 crosslink rule — a crosslink MUST use `FreeSpaceOnly`
  (closed-enum match, no wildcard); (7) optional modem block
- `RelayPath` (C5, in `validate` order,
  `native/core/src/comms/network/relay.rs:75`): (1) at least 2 legs; (2)
  `transponders.len() == legs.len() - 1`; (3) every leg passes
  `LinkSpec::validate` (message names the leg index); (8, checked before
  the junction loop) `bit_rate_bps` and `required_ebn0_db` BIT-EQUAL
  across legs (FROZEN v1: one end-to-end rate/requirement pair); (4)
  each junction's incoming-rx / outgoing-tx ends are spacecraft antennas
  carrying EQUAL `CommsSubsystem` values (derived `PartialEq`;
  `Trajectory` identity is NOT checkable — callers hand the same relay
  ephemeris to both ends); (5) the named transponder resolves in the
  junction subsystem; (6) its `receive_antenna`/`transmit_antenna` equal
  the resolved leg antennas; (7) carrier translation consistent within
  `TRANSLATION_REL_TOL` (rel 1e-9 of the outgoing carrier)
- `CrosslinkContactRequest` (C5, in `Validatable::validate` order,
  `native/core/src/comms/crosslink.rs:149`): (a) full `LinkSpec`
  validation + the crosslink direction gate (naming the actual
  direction); (b) `closure_threshold_db` finite; (c) `AccessConfig`
  tuning; (d) `skimming_altitude_km` finite ≥ 0; (e)
  `central_mu_km3_s2` finite ≥ 0; (f) occluders resolve against the
  global body registry; (g) frame-origin rules — BOTH end trajectories
  share ONE frame origin UNCONDITIONALLY (case-insensitive; a
  mixed-origin pair would silently omit the body-to-body offset from
  every range/FSPL/Doppler/window value), then the FROZEN v1 rule that
  non-empty occluders require BOTH end trajectories earth-centered;
  (h) finite span with start < end, positive step, containment in BOTH
  trajectories (`TRAJECTORY_CONTAINMENT_TOL_S`), dimensional-km units;
  (i) sample count at most `MAX_LINK_BUDGET_SAMPLES`
- `RelayContactRequest` (C5, in `Validatable::validate` order,
  `native/core/src/comms/relay.rs:92`): (a) path re-validation; (b)
  `closure_threshold_db` finite; (c) `AccessConfig` tuning; (d)
  `skimming_altitude_km` finite ≥ 0; (e) `central_mu_km3_s2` finite
  ≥ 0; (f) occluders resolve against the global body registry
  REGARDLESS of leg mix (only crosslink legs forward them, so a
  ground-only bent pipe would otherwise silently discard an unknown
  body); (g) finite span with start < end, positive step. Leg-level
  span containment and sample caps are DELEGATED to the per-leg
  sub-request validations inside `RelayContactService::compute`, which
  builds and validates EVERY leg sub-request (errors naming the leg)
  before running any of them
- Relay-mode transport rejections (C5, `comms-contacts`,
  `native/config/src/operations/comms.rs`): exactly one of
  `link`/`relay` must be present (`/spec/link` when both, `/spec` when
  neither); in relay mode `modem` (`/spec/modem`), `tracking_limits`
  (`/spec/tracking_limits`), and non-empty `extra_constraints`
  (`/spec/extra_constraints`) are rejected as "not supported in relay
  mode (v1)"; at least 2 legs (`/spec/relay/legs`) and
  `legs - 1` transponders (`/spec/relay/transponders`); every `Ground`
  end's `station_id` must match a lowered terminal
  (`/spec/relay/legs/i/tx` or `/rx`, naming the id); any `user` end
  requires BOTH `user_propagation` and `user_comms`
  (`/spec/relay/user_propagation` / `/spec/relay/user_comms`); occluders
  lower via `BodyId::new` (`/spec/relay/occluders/i`) AND resolve
  against the global body registry (`/spec/relay/occluders`, the core
  `OcclusionConstraint` builder — Context-free, shared by run and
  validate); the structural end-kind junction sanity (no
  ground-to-ground leg; junction ends the same non-ground kind) runs in
  BOTH `validate` and `run` step (1) — run must reject everything
  validate rejects, and the core junction rule compares only
  `CommsSubsystem` equality, which cannot catch a mis-join between
  JSON-identical chains; structural lowering builds trajectory-free
  `LinkHardwareSpec` values and a `RelayPathDefinition`, so named endpoint
  elements, transponder resolution, antenna wiring, and carrier translation
  all fail before either relay/user propagation. Executable `RelayPath`
  delegates to that same core definition, preserving validate/run parity
- `RecorderSpec` (C6): `capacity_bits` finite and strictly positive;
  `initial_fill_bits` finite, at least 0.0, and at most `capacity_bits`
  (equality allowed — a full recorder is valid); every rejection names
  the field and bound (`native/core/src/mission/comms.rs:416`)
- `DataGenerationProfile` (C6, per variant,
  `native/core/src/comms/simulation/profile.rs:52`): `ConstantRate` —
  `rate_bps` finite and at least 0.0; `DutyCycled` — `rate_bps` finite
  ≥ 0, `period_s` finite > 0, `duty_fraction` finite, > 0, and ≤ 1;
  `PiecewiseTimeline` — non-empty, knot times finite and strictly
  increasing (the first knot MAY be > 0), rates finite ≥ 0; every
  rejection names the variant, field, value, and bound
- `DataFlowSim::run` input (C6,
  `native/core/src/comms/simulation/flow.rs:199`): profile and recorder
  re-validated defensively; `step_s` finite and strictly positive;
  `drain_rate_bps` non-empty and at most `MAX_DATA_FLOW_SAMPLES`
  entries; `link_closed` length equal to `drain_rate_bps` length; every
  drain entry finite and at least 0.0 (rejections name the sample
  index); per-step volume products that overflow f64 (validated-finite
  rate times a huge step, or the generated volume added to the fill)
  reject at the offending sample instead of poisoning the channels with
  NaN/inf
- `CommsSimulationRequest` (C6, in `Validatable::validate` order,
  `native/core/src/comms/simulation/service.rs:213`): (a) the embedded
  `ContactRequest` / `RelayContactRequest` passes its OWN `Validatable`
  boundary (validated inner re-wrapped); (b) the profile validates; (c)
  the recorder validates (defense in depth — an invalid spec is
  unconstructible through its public API); (d) `sim_step_s` when
  present: finite, strictly positive, and the derived sim sample count
  over the source span (single-home `sample_count`) at most
  `MAX_DATA_FLOW_SAMPLES`; (e) `overhead_efficiency` finite, strictly
  positive, at most 1.0
- `CommsDataFlowRequest` power-precedence rule (a3) (P3,
  `native/core/src/comms/simulation/service.rs`): after the engine
  checks and BEFORE the (f) power rules, a gate-ELIGIBLE request
  (`ContactSource::Ground` with `LinkDirection::Downlink`) whose
  `power` is `None` adopts `Spacecraft::power` from the `spacecraft`
  field via the single home `mission::power::resolve_power_subsystem`,
  so (f1)–(f4) police the RESOLVED subsystem; relay/uplink requests
  never adopt the fallback (deliberate asymmetry) — full rules in
  [power.md](power.md), Validation Rules
- `CommsSimulationRequest` power rules (C7, rule (f), in check order,
  `native/core/src/comms/simulation/service.rs:469`-`:520`), applied
  when `power` is `Some`: (f1) the `PowerSubsystem` validates (defense
  in depth — an invalid subsystem is unconstructible through its public
  API, the recorder rule (c) precedent); (f1', since P7) the fidelity
  tier is consumed with an exhaustive match on the closed
  `PowerModelFidelity` enum — BOTH tiers are accepted and select the
  transmit power model (pre-P7 the `Electrical` tier rejected here);
  (f2) the source must be
  `ContactSource::Ground` — power gating supports ground downlink
  sources only (relay-fed power gating is a documented deferral
  matching the C5 no-modem-on-relay precedent); (f3) the ground link's
  `direction` must be `LinkDirection::Downlink` (the spacecraft
  transmits; an uplink-driven power gate is meaningless); (f4)
  the loads spec must carry a transmit-load entry keyed by the ground
  link's `transmitter` name — every rejection names the field; the
  (f2)/(f3) rejections are tier-independent (P7-locked)
- Service solar-precompute resolution rules (C7/C11; per-tier since P7,
  step (2c) inside `simulate`,
  `native/core/src/comms/simulation/service.rs` and
  `native/core/src/comms/network/service.rs`): the
  trajectory frame origin must be `FrameOrigin::CentralBody`; the
  central body and `"sun"` must resolve in `ctx.bodies()`;
  provider/SPICE state failures propagate loudly. On the
  `EnergyBalance` tier the shared fallible boundary
  (`validated_solar_input_w`, `native/core/src/power/energy.rs`) then
  requires finite spacecraft, Sun, and occulting-body vectors plus
  finite radius; finite non-degenerate spacecraft-to-Sun range; defined
  finite RSW geometry for `BodyFixedLvlh`; and finite nonnegative
  computed power. Rejection occurs before the frozen helper can become
  a series sample, before either battery march, and before telemetry
  or response assembly.
- Data-flow power input rules (C7; single-homed since P7 in
  `EnergyBalanceModel::new`,
  `native/core/src/power/simulation/transmit.rs`, with the frozen
  `data-flow power` message strings VERBATIM): when `power`
  is `Some(p)` — `p.battery` re-validated defensively;
  `p.initial_battery_wh` finite and within the closed
  `[floor_wh, capacity_wh]` (P3); `p.base_load_w`
  and `p.transmit_load_w` finite and at least 0.0; `p.solar_input_w`
  length equal to the march sample count; every solar entry finite and
  at least 0.0 (rejections name the index); a battery update whose
  unclamped intermediate overflows f64 rejects loudly naming the
  sample (raised inside the model's `step` since P7). P7 adds the
  `run_with_model` guards: `input.power: Some` alongside an external
  model is the ambiguous double-power-source rejection, and a model
  `sample_count` disagreeing with the march grid rejects naming both
  counts (`native/core/src/comms/simulation/flow.rs:259`)
- Power spec validation windows (`SolarArraySpec` / `BatterySpec` /
  `LoadSpec` / `PowerSubsystem`, C7): documented on the power page —
  [power.md](power.md), Validation Rules
- `CommsTelemetry` power-group shape rules (C7, extended P7): the
  optional group's length/bounds/event rules — five C7 fields plus the
  P7 electrical channels `soc` (length `n`, within [0, 1]) and `bus_v`
  (length `n`, finite non-negative), each independently optional
  within a present group, and a non-empty electrical channel alone
  marks the group present
  (`native/core/src/analysis/comms/telemetry.rs:286`) — see
  [power.md](power.md) and [comms-analysis.md](comms-analysis.md)
- `CommsTelemetry` shape validation (C6): the service DEFENSIVELY
  re-validates the assembled telemetry
  (`native/core/src/comms/simulation/service.rs:1162`); the rules
  themselves live on the analysis page —
  [comms-analysis.md](comms-analysis.md), Validation Rules
- `simulate-comms` transport rejections (C6,
  `native/config/src/operations/comms.rs`): the FROZEN downlink-only v1
  scope gate FIRST — `link.direction` must be `downlink`
  (`/spec/link/direction`, `validate_simulate_comms_direction` `:2434`);
  generation profiles bubble the core message at `/spec/generation`
  (`generation_into_core` `:2356`); recorder bounds bubble the core
  message at `/spec/recorder` (`recorder_into_core` `:2389`);
  `sim_step_s` finite and strictly positive at `/spec/sim_step_s`
  (`validate_sim_step` `:2448`); `overhead_efficiency` finite, strictly
  positive, at most 1.0 at `/spec/overhead_efficiency`
  (`validate_overhead_efficiency`; serde default 1.0 = no overhead); the
  shared link-number / closure-threshold / sampling checks and
  single-terminal link-end resolution (reusing
  `validate_contact_link_ends` with a one-element slice) apply
  unchanged; `deny_unknown_fields` holds on the new surface (a stray
  `relay` key is a parse error at `/spec`)
- `simulate-comms` transport power rejections (C7,
  `native/config/src/operations/comms.rs`): the optional `power` block
  lowers through the core validated constructors (`power_into_core`
  `:2399` — the Validated-lowering idiom, wildcard-free pointing
  match); component errors anchor at `/spec/power/solar_array`,
  `/spec/power/battery`, and `/spec/power/loads` with the core messages
  bubbled, the aggregate at `/spec/power`; `validate` runs the
  Context-free mirror of core rule (f4) — the gated link transmitter
  must carry a named transmit load, rejected at `/spec/power/loads`
  naming the transmitter (`:2827`); `deny_unknown_fields` holds inside
  the block (a stray key inside `power` is a parse error at `/spec`
  naming the field); the power-free canonical example is byte-locked to
  the C6 shape (no `power` key)
- `ContactOpportunity` (C8): non-empty `spacecraft_id`/`station_id`;
  `start_et_s`/`end_et_s` finite with start STRICTLY before end;
  `mean_rate_bps`/`peak_rate_bps` finite, ≥ 0, with peak at least mean;
  `priority` finite (any sign) — every rejection names the field,
  value, and bound
  (`native/core/src/comms/scheduling/opportunity.rs:36`)
- `StationCapacity` (C8): non-empty `station_id`; `antenna_count` at
  least 1; `setup_s`/`teardown_s` finite and ≥ 0
  (`native/core/src/comms/scheduling/scheduler.rs:40`);
  `GreedyPriorityScheduler::with_trimming` requires `min_contact_s`
  finite and STRICTLY positive (`scheduler.rs:188`)
- `GreedyPriorityScheduler::schedule` step (a) (C8): every station
  validates; station ids UNIQUE (the error names the duplicate); every
  opportunity validates; every `opportunity.station_id` resolves
  against the station list (the error names the missing id); an empty
  opportunity slice is Ok — an empty `Schedule`
  (`native/core/src/comms/scheduling/scheduler.rs:291`)
- `ScheduleMetrics::compute` (C8): the horizon must be finite with
  start STRICTLY before end; every station validates; station ids
  unique; every scheduled contact's `station_id` resolves (rejected
  opportunities' stations are NOT required to resolve)
  (`native/core/src/comms/scheduling/metrics.rs:88`)
- Contact batch guards (C8): an empty batch returns immediately with
  `wall_time_ms = 0` BEFORE `run_observed`; a batch larger than
  `MAX_CONTACT_BATCH_SIZE` (1,000) rejects whole with "exceeds the
  supported limit"; each item's embedded `ContactRequest` runs its own
  `Validatable` boundary inside the item (failures captured per item,
  never aborting the batch)
  (`native/core/src/comms/scheduling/batch.rs:136`-`:147`)
- `GroundTerminalSpec` C8 capacity rules (after the station geometry
  and RF chain): `antenna_count` at least 1; `setup_s`/`teardown_s`
  each finite and ≥ 0 — every rejection names the field, value, and
  bound (`native/core/src/comms/network/terminal.rs:111`)
- `CommsSimulationRequest` schedule rule (g) (C8, applied when
  `schedule` is `Some`): every interval `(start, end)` at index `i`
  has both endpoints finite and start STRICTLY before end (rejections
  name `schedule[i]` and the values); an EMPTY vec is VALID (zero
  scheduled contact time — the drain gate never opens, the C6
  conservation identity still holds with zero downlinked volume);
  intervals need NOT be sorted or disjoint (coalesced downstream by
  `comms/intervals.rs`)
  (`native/core/src/comms/simulation/service.rs:365`)
- `comms-schedule` transport rejections (C8,
  `native/config/src/operations/comms.rs`): non-empty `spacecraft`
  list with unique, non-blank ids and finite priorities
  (`validate_schedule_spacecraft_entries` `:2606`, paths
  `/spec/spacecraft/i/...`); non-empty `ground_terminals` with unique
  station ids (`/spec/ground_terminals`), each terminal lowering
  through the core capacity validation (bubbled at
  `/spec/ground_terminals/i`); the structural contact-batch cap —
  `spacecraft × ground_terminals` (exactly the batch item count) must
  not exceed `MAX_CONTACT_BATCH_SIZE`, rejected in the shared chain at
  `/spec/spacecraft` naming both counts, the product, and the limit
  (so `validate` catches what `run` would otherwise only hit after
  propagating the whole constellation); `trim_min_contact_s` finite and
  strictly positive when present (`validate_trim_floor` `:2647`,
  `/spec/trim_min_contact_s`); the shared link/threshold/sampling
  checks; per-spacecraft link-end resolution re-anchored at
  `/spec/spacecraft/i/comms` naming the spacecraft and element
  (`validate_schedule_link_ends` `:2666`); at run time every scenario
  must share ONE central body (`/spec/spacecraft`) and a derived time
  span (the INTERSECTION of the per-spacecraft trajectory spans) must
  be non-empty (`/spec/time_span_et_s`); any failed batch item fails
  the whole operation with the FIRST error in input order (partial
  schedules are never emitted) (`run_comms_schedule` `:3001`)
- `simulate-comms` schedule-block rejections (C8): the structural
  interval mirror `validate_schedule_intervals` (`:2224`) runs on BOTH
  the validate and run paths — each `[start, end]` pair finite with
  start strictly before end, rejected at `/spec/schedule/i`; NaN pairs
  are unreachable from JSON (helper-tested); the canonical example
  carries NO `schedule` key (byte-locked to the pre-C8 shape)
- `AttitudePointing::new` (C9): `boresight_b` finite and unit within
  `1e-9` (the frozen antenna-frame tolerance; rejection names the
  field); the attitude source itself carries no numeric bounds here —
  its own constructor validated it
  (`native/core/src/comms/link/pointing.rs:117`)
- `ContactRequest` attitude rule (d) (C9, applied when `attitude` is
  `Some`): the source `time_bounds()` must contain `link.time_span`
  within `TRAJECTORY_CONTAINMENT_TOL_S` (1e-6 s — the C1 containment
  reuse), so neither the gate nor the series can ever query the source
  out of range (`native/core/src/comms/contacts.rs:206`)
- C9 transport attitude rejections (`comms-contacts` /
  `simulate-comms`, `native/config/src/operations/comms.rs`): the
  optional `attitude` block (`AttitudeTelemetryDto`) is structurally
  mirrored on BOTH the validate and run paths at `/spec/attitude` —
  non-empty parallel `times_s`/`q_true_bi`, finite strictly increasing
  times, finite unit quaternions within 1e-9, finite `epoch_et_s`, and
  request-span containment, bubbling the core
  `TelemetryAttitudeSource`/`ContactRequest` messages;
  `deny_unknown_fields` holds inside the block; relay mode rejects an
  `attitude` block with the frozen v1 message on both paths and
  `comms-schedule` carries no attitude field at all (serde rejects it
  structurally — both documented v1 deferrals); the canonical
  `comms-contacts` example carries a minimal inline `attitude` block
  (identity quaternions over `[0, 600]` s) while the `simulate-comms`
  example stays attitude-free (the field is optional — absent means
  ideal pointing)

## Transport And User Surface (C10)

The C10 surface exposes the landed C0–C9 comms capability to python and
to runnable examples, and registers the external-validation baselines.
NO core comms domain code changed: every binding wraps a pub core type
and delegates validation to the core validated constructor (never
duplicated bindings-side); `LeibnizError` maps through `to_py_err`;
string enums parse lowercase with a `PyValueError` listing every
accepted value. The surface inherits the FROZEN conventions above
unchanged and restates them at every module head: `margin_db =
achieved − required` (a link closes iff
`margin_db >= closure_threshold_db`; the access switching function is
`g = closure_threshold_db − margin_db`), Doppler
`f_rx = f_tx · (1 − range_rate/c)` with positive range rate = opening,
uplink = ground to space / downlink = space to ground (unidirectional
selections), all dB math single-homed in `comms/link/units.rs`, time in
absolute TDB `et` seconds past J2000, and full determinism —
bit-identical replay is a test invariant on every surface. Angle units:
DEGREES at the python boundary, radians in core (constructors convert;
result channels stay in core units — angles rad, epochs `et` seconds).

### Bindings: Argument DTOs (`native/bindings/src/types/comms/`)

Argument DTOs are `#[pyclass(from_py_object)]` wrappers holding a
`pub(crate)` core spec; result DTOs (next table) are
`#[pyclass(frozen)]`. All 27 classes register in
`types::register` (`native/bindings/src/types/mod.rs:144`–`:170`,
export-locked by the `register_exports_comms_dtos` test `:218`); the
compute functions register through `modules::comms::compute::register`
(one line in `native/bindings/src/lib.rs:26`).

| Python class | Location | Frozen constructor / units |
|--------------|----------|----------------------------|
| `GainPattern` | `native/bindings/src/types/comms/specs.rs:77` | Staticmethod-only: `isotropic()`, `gaussian(peak_gain_dbi, half_power_beamwidth_deg)`, `parabolic(diameter_m, aperture_efficiency)`, `tabulated(points)` — `(off_boresight_deg, gain_dbi)` pairs; degrees lowered to radians, gains untouched (bit-exact) |
| `Antenna` | `native/bindings/src/types/comms/specs.rs:141` | `(name, boresight_b, reference_b, pattern, polarization, position_b=[0,0,0])`; body-frame unit vectors (the FROZEN antenna frame), `position_b` meters; polarization one of `"rhcp"`/`"lhcp"`/`"linear"` |
| `Transmitter` | `native/bindings/src/types/comms/specs.rs:180` | `(name, frequency_hz, rf_power_w, antenna, line_loss_db=0.0)` — Hz, W, dB per the frozen unit discipline; `antenna` is a name reference |
| `Receiver` | `native/bindings/src/types/comms/specs.rs:215` | `(name, antenna, *, system_noise_temperature_k=None, g_over_t_db_k=None, line_loss_db=0.0)` — EXACTLY one of the two keyword-only noise figures (K or dB/K) must be given |
| `Transponder` | `native/bindings/src/types/comms/specs.rs:254` | `(name, receive_antenna, transmit_antenna, translation_frequency_hz=0.0, gain_db=0.0)` — the C5 bent-pipe spec |
| `CommsSubsystem` | `native/bindings/src/types/comms/specs.rs:290` | `(antennas=[], transmitters=[], receivers=[], transponders=[])` — builds through the core consuming `with_*` chain (duplicate-name and cross-reference rules bubble from core) |
| `GroundTerminal` | `native/bindings/src/types/comms/specs.rs:329` | `(station, antennas=[], transmitters=[], receivers=[], antenna_count=1, setup_s=0.0, teardown_s=0.0)` — `station` is the existing `GroundStation` class; the last three are the C8 scheduling capacity |
| `LinkSelection` | `native/bindings/src/types/comms/specs.rs:366` | `(direction, transmitter, receiver, bit_rate_bps, required_ebn0_db)` — direction `"uplink"` or `"downlink"` (FROZEN unidirectional set; crosslink is not on the python surface), bit/s, dB |
| `RfPropagation` | `native/bindings/src/types/comms/specs.rs:411` | Staticmethod-only: `free_space_only()` (attenuation exactly 0.0) and `itu_analytic(water_vapor_density_g_m3=7.5, rain_rate_mm_h=0.0, rain_exceedance_percent=0.01, rain_height_km=4.0, rain_polarization="circular")` |
| `AttitudeTelemetry` | `native/bindings/src/types/comms/specs.rs:466` | `(times_s, q_bi, epoch_et_s=0.0)` — numpy 1-D float64 times (seconds relative to the epoch) plus numpy `(n, 4)` scalar-first Hamilton body-to-inertial quaternions; wraps the core `TelemetryAttitudeSource` (C9) |
| `Recorder` | `native/bindings/src/types/comms/specs.rs:509` | `(capacity_bits, initial_fill_bits=0.0)` — bits as f64 (the C6 convention) |
| `DataGeneration` | `native/bindings/src/types/comms/specs.rs:537` | Staticmethod-only: `constant_rate(rate_bps)`, `duty_cycled(rate_bps, period_s, duty_fraction)`, `piecewise(steps)` — `(t_s, rate_bps)` pairs, times seconds since sim start |
| `ScheduleSpacecraft` | `native/bindings/src/types/comms/specs.rs:586` | `(id, trajectory, comms, priority=0.0)` — one constellation entry for the C8 scheduler |
| `TrackingLimits` | `native/bindings/src/types/comms/modem.rs:25` | `(max_abs_doppler_hz=None, max_abs_doppler_rate_hz_s=None)` — `None` disables a bound; core requires at least one |
| `Acm` | `native/bindings/src/types/comms/modem.rs:55` | Staticmethod-only: `fixed(modcod)` and `threshold_hysteresis(up_threshold_db, down_threshold_db, initial_modcod=None)` — FROZEN strict-inequality hysteresis on the margin |
| `Modem` | `native/bindings/src/types/comms/modem.rs:98` | `(symbol_rate_hz, modcods, acm)` — MODCOD ladder ids MOST ROBUST FIRST (the core ladder rule rejects out-of-order ids) |
| C7 power classes | HISTORY — retired | The standalone `SolarArray` / `Battery` / `Loads` / `PowerSubsystem` binding tree was deleted during public execution unification; the native domain remains documented in [power.md](power.md). |

### Bindings: Result Classes And Compute Functions

Result classes export per-sample channels as numpy float64 1-D arrays
(bool channels as numpy bool arrays), parallel to the time channel;
OPTIONAL channels follow the core empty-means-absent convention — an
absent channel getter returns `None`, never an empty array (the modem
columns without a `modem` block, the pointing columns without an
`attitude` block, the power group without a `power` block).

| Python name | Location | Surface |
|-------------|----------|---------|
| `CommsLinkBudgetResult` | `native/bindings/src/types/comms/results.rs:53` | Wraps `LinkBudgetSeries`: `times_et_s`, `azimuth_rad`, `elevation_rad`, `range_km`, `range_rate_km_s`, `doppler_hz`, `doppler_rate_hz_s`, the full per-term dB breakdown (`tx_power_dbw` … `margin_db`), `above_min_elevation`; optional `selected_modcod` / `achieved_info_rate_bps`; counts plus `min_margin_db` / `max_margin_db` over above-mask samples (`None` when the pass never rises above the mask; both delegate to the single core home `LinkBudgetSeries::margin_summary_db`, shared with the `comms-link-budget` transport summary) |
| `CommsContactsResult` | `native/bindings/src/types/comms/results.rs:307` | Wraps one terminal's `ContactResult`: `station_id`, Brent-refined `windows` (the existing `AccessWindow` class), and the per-sample contact series (az/el/range/rate/Doppler/margin/atmospheric plus the optional modem and C9 pointing columns) |
| `ScheduledContact` | `native/bindings/src/types/comms/results.rs:495` | One placed C8 contact: ids, `antenna_index`, contact and busy epochs (`et` s), `trimmed`, `priority`, mean/peak rates, `scheduled_volume_bits` |
| `RejectedOpportunity` | `native/bindings/src/types/comms/results.rs:604` | One rejected opportunity with the stable lowercase `reason` (`"no_free_antenna"` / `"spacecraft_busy"` / `"trim_below_floor"`) |
| `StationUtilization` | `native/bindings/src/types/comms/results.rs:684` | Per-station `scheduled_contacts`, `busy_s`, `utilization` over the horizon |
| `CommsScheduleResult` | `native/bindings/src/types/comms/results.rs:735` | Wraps `Schedule` + `ScheduleMetrics`: `scheduled` / `rejected` / `utilization` lists plus the count and `satisfied_fraction` / `conflict_count` getters |
| `CommsSimulationResult` | `native/bindings/src/types/comms/results.rs:837` | Wraps `CommsSimulationResponse`: the full `CommsTelemetry` channel set as numpy arrays (the absolute-TDB time channel is exposed as `times_et_s`, matching the sibling result classes; the core telemetry field keeps its internal `times_s` name), raw RF `windows`, the five summary scalars, `pass_count` / `sample_count`; the C7 power channels (`battery_wh`, `solar_input_w`, `load_w`, `transmit_gated`, `transmit_gate_events`) are `None`/empty when the run carried no power subsystem — see [power.md](power.md) and [comms-analysis.md](comms-analysis.md) |
| `compute_comms_link_budget` | `native/bindings/src/modules/comms/compute.rs:115` | `(trajectory, ground_terminal, spacecraft_comms, link, ctx, *, rf_propagation=None, modem=None, central_mu_km3_s2=0.0, time_span=None, sample_step_s=10.0)` — the C1/C3/C4 chain over one pass; `time_span` defaults to the trajectory span; returns `CommsLinkBudgetResult` |
| `compute_comms_contacts` | `native/bindings/src/modules/comms/compute.rs:184` | `(trajectory, ground_terminals, spacecraft_comms, link, ctx, *, closure_threshold_db=0.0, rf_propagation=None, modem=None, tracking_limits=None, central_mu_km3_s2=0.0, attitude=None, time_span=None, sample_step_s=10.0, config=None)` — one `CommsContactsResult` per terminal in input order; `tracking_limits` adds one direction-resolved `DopplerTrackableConstraint` per terminal (the transport lowering mirror) |
| `simulate_comms` | `native/bindings/src/modules/comms/compute.rs:298` | `(trajectory, ground_terminal, spacecraft_comms, link, recorder, generation, ctx, *, closure_threshold_db=0.0, rf_propagation=None, modem=None, central_mu_km3_s2=0.0, sim_step_s=None, overhead_efficiency=1.0, power=None, schedule=None, attitude=None, time_span=None, sample_step_s=10.0, config=None)` — the C6/C7/C8 data-flow simulation against ONE ground terminal; relay-fed sources stay a documented v1 deferral on the python surface (the JSON operation carries them); returns `CommsSimulationResult` |
| `compute_comms_schedule` | `native/bindings/src/modules/comms/compute.rs:400` | `(spacecraft, ground_terminals, link, ctx, *, closure_threshold_db=0.0, rf_propagation=None, modem=None, central_mu_km3_s2=0.0, trim_min_contact_s=None, time_span=None, sample_step_s=10.0, config=None, max_threads=None)` — the C8 batch search (FROZEN row-major order, first-error-fails-all) plus greedy scheduling; default `time_span` = the INTERSECTION of the spacecraft trajectory spans; returns `CommsScheduleResult` |

### Python Facade (`python/src/leibniz/api/comms/`)

`specs.py` mirrors every argument DTO as a declarative dataclass with a
`to_native()` lowering (the `api/mission` `GroundStation`/`Instrument`
idiom; validation stays delegated to core through the bindings):
`GainPattern` `python/src/leibniz/api/comms/specs.py:59`, `Antenna`
`:136`, `Transmitter` `:172`, `Receiver` `:201`, `Transponder` `:234`,
`CommsSubsystem` `:264`, `GroundTerminal` `:290`, `LinkSelection`
`:330`, `Acm` `:368`, `Modem` `:428`, `TrackingLimits` `:448`,
`RfPropagation` `:478`, `Recorder` `:550`, `DataGeneration` `:567`,
`ScheduleSpacecraft` `:624`, `SolarArray` `:653`, `Battery` `:703`,
`Loads` `:730`, `PowerSubsystem` `:751`, `AttitudeTelemetry` `:779`.
The catalog bridge `terminal_from_catalog`
(`python/src/leibniz/api/comms/specs.py:843`) builds a receive
`GroundTerminal` from a `GROUND_STATION_CATALOG` station: a parabolic
`GainPattern` from `antenna_diameter_m` plus a composite-G/T `Receiver`
from `g_over_t_db_k` — the catalog RF figures are DSN 810-005
(modules 101/104) REPRESENTATIVE values (band- and
configuration-dependent; e.g. `gs_dss14` carries 70 m / G/T 61.0 dB/K /
EIRP 116 dBW), user-overridable per the plan's provenance note
(`python/src/leibniz/api/mission/ground_stations.py:29`); stations
without the RF metadata reject naming the catalog key and the missing
field. `frequency_hz` is band bookkeeping with TEETH: the carrier is
mapped to a band letter (`band_for_frequency_hz`, space-comms usage —
the 7.1x GHz deep-space uplink classifies as X) and rejected when it
falls outside the station's declared `bands` or outside the
`g_over_t_band` the catalog G/T figure applies to (all DSN catalog
G/T values are X-band figures; override `g_over_t_db_k` AND
`g_over_t_band` for other configurations) — a band-mismatched
composite G/T is never applied silently.

`analyzer.py` contributes `CommsAnalyzer`
(`python/src/leibniz/api/comms/analyzer.py:39`, exported from
`leibniz.api` — `python/src/leibniz/api/__init__.py:2`): four thin
stateless methods delegating to the compute functions with every spec
lowered via `to_native()` and the context via `ctx.native` (the
`CoverageAnalyzer` shape) — `link_budget` `:55`, `contacts` `:109`,
`simulate` `:174`, `schedule` `:261`. The `leibniz/api/comms/__init__`
stays export-free on purpose — the `api/analysis` / `api/mission`
subpackage convention; curated exports live only in
`leibniz/api/__init__.py`, and spec builders import from the full
module path `leibniz.api.comms.specs`.

### Examples

- `examples/python/13_link_budget.py` — X-band LEO downlink to DSS-14
  through `terminal_from_catalog`, the full per-term dB chain, contact
  windows with edge Doppler, and the DVB-S2 modem ladder under
  threshold-hysteresis ACM (the EXACT configuration frozen as the
  python golden case).
- `examples/python/14_constellation_downlink.py` — a 4-spacecraft
  constellation through `CommsAnalyzer.schedule` (visible contention)
  and `CommsAnalyzer.simulate` with schedule and power gating.
- `examples/rust/examples/13_link_budget.rs` /
  `14_constellation_downlink.rs` — SPICE-free core-API mirrors (`cargo
  run -p leibniz-examples --example 13_link_budget`); example 13 prints
  the ~91.97 dB margin manual check at 2000 km.
- NUMBERING: examples 11 and 12 are RESERVED for the in-flight ADCS
  milestone surface in both languages — the comms examples start at 13;
  do not renumber.

### Golden And Baseline Artifacts (pending external comparison)

- `validation/baselines/comms_c10_golden.json` — the transport-surface
  golden baseline (top-level json, row counts, pinned rows for
  `comms-contacts` / `simulate-comms` / `comms-schedule`), asserted by
  `native/config/tests/comms_golden_c10.rs` within the documented
  tolerances (epochs 1e-6 s, dB 1e-9, bits 1e-6, counts/ids exact);
  regenerated ONLY via `LEIBNIZ_REGEN_GOLDEN=1 cargo test -p
  leibniz-config --test comms_golden_c10` after an intended behavior
  change. The rust-side twin constants live in the embedded `mod
  golden` of `native/core/tests/comms_golden_c10.rs` (regenerated by
  its `--ignored regen_print_golden_constants` helper).
- `validation/baselines/comms_c10_python_golden.json` — the python-side
  golden baseline (the exact example-13 configuration through
  `CommsAnalyzer`, stride-10 series subsample), asserted by
  `python/tests/api/comms/test_golden.py`; regenerated ONLY via
  `LEIBNIZ_REGEN_GOLDEN=1 .venv/bin/pytest
  python/tests/api/comms/test_golden.py -q`.
- Both artifacts carry `status: pending-external-comparison` — STK/GMAT
  cross-checks could not run in this environment; the Leibniz-side
  numbers are regression-locked with exact reproduction configs stored
  in the artifacts (the ADCS M12 policy analog). The DSN 810-005
  external anchors (the per-term budget fixture and the 116 dBW EIRP
  cross-check) live in
  `native/core/tests/comms_dsn_link_budget_c10.rs`. See
  `validation/VALIDATION_MATRIX.md`, section "Comms User Surface and
  External Validation (C10) Native Cases".

## Cross-References

- Topocentric az/el/range (+ rates) single home:
  `native/core/src/environment/frames/topocentric.rs` —
  [environment.md](environment.md), section "Topocentric Frames Module (C0)"
- Atmospheric RF propagation single home (C3):
  `native/core/src/environment/rf/` (`RfPropagationModel`,
  `RfPropagationConfig`, `RainPolarization`, `build_rf_propagation`,
  `ELEVATION_VALIDITY_FLOOR_RAD`, the pub `gaseous`/`rain` math modules) —
  [environment.md](environment.md), section "RF Propagation Module (C3)";
  consumed here by `LinkAnalysisService`
  (`native/core/src/comms/link/service.rs:681`), `ContactService`
  (`native/core/src/comms/contacts.rs:284`), and `LinkClosureConstraint`
  (`native/core/src/comms/constraints/link_closure.rs:114`)
- Coverage station delegation (no duplicate ENU math):
  `native/core/src/analysis/coverage/station.rs` — [analysis.md](analysis.md)
- Analysis access engine (UNCHANGED by C2/C12 — `LinkClosureConstraint` plugs
  into the existing fallible seam): the pub `StateProvider` /
  `AccessConstraint` traits (`g < 0` = access; evaluation failure propagates) and
  `compute_access` Brent-refined windows
  `native/core/src/analysis/access/computation.rs:121`;
  `ElevationConstraint` `constraint.rs:189`, `LineOfSightConstraint`
  `constraint.rs:247`, `OcclusionConstraint` `constraint.rs:348` (the two
  constraints the C2 DTO gap closure wires to JSON) —
  [analysis.md](analysis.md)
- `Spacecraft` subsystem pattern: [spacecraft.md](spacecraft.md)
- Quaternion single home: `native/core/src/math/numerics/quaternion.rs` —
  [attitude.md](attitude.md)
- Transport surface for `comms-link-budget` (serde/DTOs live ONLY here, per
  the layering rules): input DTOs `native/config/src/dto/comms.rs:35`
  (`CommsLinkBudgetDto` + nested terminal/subsystem/link DTOs, degrees at
  the JSON boundary); handlers `native/config/src/operations/comms.rs`
  (`run_comms_link_budget` `:2049`, module `run`/`validate`/`example`
  `:2846`/`:3485`/`:3641`, NDJSON row mirror `LinkBudgetRowDto` `:1319`,
  module-local `require_full_backend` `:176`); catalog entry
  `native/config/src/registry.rs:404` (`needs_spice: true`,
  `implemented: true`, schema of `CommsLinkBudgetDto`); CLI subcommand
  `leibniz comms link-budget` `native/cli/src/main.rs:96` (dispatch
  `:273`, `comms-{sub}` mapping); `roundtrip_examples.rs` auto-covers the
  example envelope
- Transport surface for `comms-contacts` (C2): input DTO `CommsContactsDto`
  `native/config/src/dto/comms.rs:486` (multi-terminal: shared propagation,
  spacecraft chain, link selection, closure threshold defaulting to 0.0,
  and `extra_constraints` reusing `AccessConstraintDto`); handlers
  `native/config/src/operations/comms.rs` (`run_comms_contacts` `:2135`,
  per-terminal end resolution `validate_contact_link_ends` `:619`, NDJSON
  row mirrors `ContactRowDto` `:1459` / `ContactSampleRowDto` `:1491` with a
  `kind` discriminator, output shaping `build_comms_contacts_output`
  `:1636`, example `:3663`); catalog `OperationInfo` entry
  `native/config/src/registry.rs:416` (`needs_spice: true`,
  `implemented: true`, schema of `CommsContactsDto`); CLI `leibniz comms
  contacts` via the same `comms-{sub}` mapping; `roundtrip_examples.rs`
  auto-covers the example envelope
- C2 constraint-DTO JSON gap closure: `AccessConstraintDto` gains the
  `LineOfSight` (`native/config/src/dto/analysis.rs:129`) and `Occlusion`
  (`:142`) variants; the shared lowering `constraint_into_core`
  (`native/config/src/operations/analysis.rs:183`) applies the
  central-body source-frame rule — when the scenario names a central body,
  the constraint's source frame is overridden to that body's J2000 frame
  (the core default assumes earth-centered states, which is wrong as soon
  as the scenario is centered elsewhere); an EMPTY occluder list (the
  trivially-true core/bindings behavior) is rejected at the JSON surface;
  used by both the `access` operation and `comms-contacts`
  `extra_constraints`
- Transport surface for the C3 `rf_propagation` block (both comms
  operations): DTO enum `RfPropagationDto`
  `native/config/src/dto/comms.rs:397` (`free_space_only` /
  `itu_analytic` with serde defaults water 7.5 g/m³, rain 0.0 mm/h,
  exceedance 0.01 %, height 4.0 km, circular; `RainPolarizationDto`
  `:373`); optional field on `CommsLinkBudgetDto` `:47` and
  `CommsContactsDto` `:508` (absent = `FreeSpaceOnly`, the C1/C2
  behavior); lowering `rf_propagation_into_core`
  `native/config/src/operations/comms.rs:404` and
  `rain_polarization_into_core` `:388`; validate-time check
  `validate_rf_propagation` `:429` anchoring core messages at
  `/spec/rf_propagation`; both canonical examples carry a block
  (`itu_analytic` on `comms-link-budget`, `free_space_only` on
  `comms-contacts`), auto-covered by `roundtrip_examples.rs`
- Transport surface for the C4 modem/Doppler blocks: DTOs `ModemDto`
  `native/config/src/dto/comms.rs:79`, `AcmDto` `:98` (internally tagged
  `fixed_mod_cod` / `threshold_hysteresis`), `TrackingLimitsDto` `:124`;
  optional fields `modem`/`central_mu_km3_s2` on `CommsLinkBudgetDto`
  `:52`/`:59` and on `CommsContactsDto` `:513`/`:520` plus
  `tracking_limits` `:526` (contacts only); lowering `modem_into_core`
  `native/config/src/operations/comms.rs:455` and
  `tracking_limits_into_core` `:483` (the CORE `ModemConfig::validate` /
  `TrackingLimits::validate` are the single numeric sources; errors at
  `/spec/modem` and `/spec/tracking_limits`); central-mu resolution
  `validate_explicit_central_mu` `:527` / `resolve_central_mu` `:543`
  with the FROZEN precedence explicit-then-registry-then-0.0; row columns
  `range_rate_km_s`/`doppler_hz`/`doppler_rate_hz_s`/`selected_modcod`/
  `achieved_info_rate_bps` on `LinkBudgetRowDto` `:1329`-`:1341` and
  `doppler_rate_hz_s`/`selected_modcod`/`achieved_info_rate_bps` on
  `ContactSampleRowDto` `:1511`-`:1517` (the two modem columns serialize as
  EXPLICIT nulls when the modem block is absent — no
  `skip_serializing_if`; self-describing rows, a deliberate contrast with
  `max_elevation_rad`); top-level flags `modem_enabled`
  (`comms-link-budget` and `comms-contacts`) and
  `tracking_limits_enabled` (`comms-contacts`); per-terminal
  `DopplerTrackableConstraint` wiring inside `run_comms_contacts`
  `:2135` (one constraint per terminal at that terminal's resolved
  transmitting carrier, appended after the shared extra constraints);
  both extended examples auto-covered by `roundtrip_examples.rs`
- Transport surface for the C5 relay mode of `comms-contacts` (the
  catalog `OperationInfo` entry is UNCHANGED — same operation name, same
  CLI subcommand; `schema_of::<CommsContactsDto>` picks up the new
  fields automatically): `CommsContactsDto.link` becomes
  `Option<LinkSelectionDto>` (serde default; station-mode specs
  deserialize unchanged) plus `relay: Option<RelayDto>`
  `native/config/src/dto/comms.rs` — `RelayDto` (legs, junction
  transponder names, the single end-to-end
  `bit_rate_bps`/`required_ebn0_db` pair FROZEN v1, occluders,
  `skimming_altitude_km`, `user_propagation`/`user_comms`),
  `RelayLegDto` (tx/rx ends + transmitter/receiver names),
  `RelayEndDto` (internally tagged `ground {station_id}` / `relay` /
  `user`), and `TransponderDto` on `CommsSubsystemDto.transponders`;
  handlers `native/config/src/operations/comms.rs` — mode selection
  `validate_mode_exclusivity`, relay runner `run_comms_contacts_relay`
  (the main propagation block IS the relay spacecraft; user propagation
  errors anchor at `/spec/relay/user_propagation`; time span = explicit
  window else the INTERSECTION of the distinct leg trajectory spans;
  central-mu FROZEN precedence against the RELAY scenario), validate
  mirror `validate_comms_contacts_relay`, NDJSON row mirrors
  `RelayLegContactRowDto` / `RelayLegSampleRowDto` (fixed
  self-describing column set: ground columns explicit-null on crosslink
  legs, `occluded` explicit-null on ground legs; no modem columns) /
  `RelayPathContactRowDto` (NO tca fields — intersection tca is
  meaningless) / `RelayPathSampleRowDto`, output shaping
  `build_relay_contacts_output` (row order: per leg `leg_contact` then
  `leg_sample`, then `path_contact`, then `path_sample`; top-level json
  gains `mode: "relay"`, per-leg direction/kind summary, and path
  counts). The station-mode output is BYTE-IDENTICAL (no new top-level
  fields; `contact`/`sample` kinds untouched), and the canonical example
  stays the station-mode envelope (auto-covered by
  `roundtrip_examples.rs`)
- C6 analysis layer (`CommsTelemetry` frozen SoA contract + the
  backlog / oldest-data-latency / per-pass-volume / overflow-event
  metrics, `native/core/src/analysis/comms/`):
  [comms-analysis.md](comms-analysis.md) — the comms domain FILLS the
  telemetry (`CommsSimulationService`), analysis consumes it; analysis
  never imports from the comms domain (layering: comms depends on
  analysis, never the reverse)
- Transport surface for `simulate-comms` (C6): input DTOs
  `SimulateCommsDto` `native/config/src/dto/comms.rs:650` (one ground
  terminal + spacecraft chain + link selection + optional
  `rf_propagation`/`modem`/`central_mu_km3_s2` + `closure_threshold_db`
  + `generation` + `recorder` + `sample_step_s` + optional `sim_step_s`,
  absent = the contact-search step), `DataGenerationDto` `:828`
  (internally tagged `constant_rate` / `duty_cycled` /
  `piecewise_timeline`; knot times RELATIVE to the simulation start),
  `PiecewiseRateStepDto` `:856`, `RecorderDto` `:870`
  (`initial_fill_bits` defaults to 0.0); handlers
  `native/config/src/operations/comms.rs` — the FROZEN downlink-only v1
  rule `validate_simulate_comms_direction` `:2434` (uplink-driven and
  relay-fed simulations are documented deferrals), runner
  `run_simulate_comms` `:2682` (lowers exactly like a one-terminal
  station-mode contact search, wraps the `LinkBudgetRequest` in a
  `ContactRequest`, and hands `ContactSource::Ground` + the lowered
  profile/recorder to `CommsSimulationService`), validate mirror
  `validate_simulate_comms` `:2790`, lowerings `generation_into_core`
  `:2356` / `recorder_into_core` `:2389`, sim-step guard
  `validate_sim_step` `:2448`, NDJSON row mirrors
  `SimulateCommsPassRowDto` `:2500` (kind `pass`, one per window IN
  ORDER, enriched with the `per_pass_volume` downlinked-bits
  attribution; `max_elevation_rad` omits its key when absent — the C2
  precedent) and `SimulateCommsStepRowDto` `:2530` (kind `step`, one per
  telemetry sample AFTER every pass row; FIXED self-describing 10-key
  column set plus — since C7 — ONE documented optional group, the four
  power columns), output shaping `build_simulate_comms_output` `:2588`
  (top-level json carries ONLY `ok`, `operation`, `pass_count`,
  `sample_count`, the five summary keys `total_generated_bits` /
  `total_downlinked_bits` / `total_dropped_bits` / `peak_fill_bits` /
  `final_fill_bits`, and — since C7 — the always-present
  `transmit_gate_event_count` / `transmit_gate_events` keys — no
  duplicated row vectors), example `:3833`; catalog `OperationInfo`
  entry `native/config/src/registry.rs:429` (`needs_spice: true`,
  `implemented: true`, schema of `SimulateCommsDto`); CLI `leibniz comms
  simulate` — a SPECIAL CASE mapping `simulate` to the catalog name
  `simulate-comms` (not `comms-simulate`; the coverage `ground-track`
  precedent) `native/cli/src/main.rs:96` (dispatch `:273`);
  `roundtrip_examples.rs` auto-covers the example envelope on both
  feature builds
- Transport surface for the C7 `power` block of `simulate-comms` (the
  catalog entry, CLI subcommand, and canonical example are UNCHANGED —
  the example carries NO `power` key, byte-locked to the C6 shape):
  DTOs `PowerDto` `native/config/src/dto/comms.rs:954`, `SolarArrayDto`
  `:899`, `SolarArrayPointingDto` `:884` (internally tagged
  `sun_tracking` / `body_fixed_lvlh`), `BatteryDto` `:913`, `LoadsDto`
  `:941`, `TransmitLoadDto` `:929`, optional `power` field on
  `SimulateCommsDto` `:691` (serde default — absent means ungated);
  lowering `power_into_core`
  `native/config/src/operations/comms.rs:2391` (errors anchored at the
  offending sub-block), run wiring `:2759`, validate mirror of core
  rule (f4) `:2827`; `step` rows gain the four optional power columns
  `battery_wh` / `solar_input_w` / `load_w` / `transmit_gated`
  (`SimulateCommsStepRowDto` `:2562`-`:2574`, present TOGETHER iff the
  telemetry power group is non-empty, each key omitted entirely
  otherwise — the C2 max-elevation precedent; pass rows are unchanged);
  the top-level summary always carries `transmit_gate_event_count` plus
  the `transmit_gate_events` array (`build_simulate_comms_output`
  `:2588` — gate events are few and are summary data, not rows, so the
  no-duplicated-row-vector convention is respected)
- Power component page (the C7 spec/evaluation homes, FROZEN power
  conventions, and validation windows): [power.md](power.md)
- Transport surface for `comms-schedule` (C8): input DTOs
  `CommsScheduleDto` `native/config/src/dto/comms.rs:756`
  (constellation `spacecraft` + `ground_terminals` + shared `link`
  selection + optional `rf_propagation`/`modem`/`central_mu_km3_s2`
  (the FROZEN explicit-then-registry-then-0.0 precedence against the
  SHARED central body) + `closure_threshold_db` + optional
  `time_span_et_s` (absent = the INTERSECTION of the per-spacecraft
  trajectory spans) + `sample_step_s` + optional `config` + optional
  `trim_min_contact_s`; documented v1 omissions: no
  `extra_constraints`, no `tracking_limits`, no relay sources) and
  `ScheduleSpacecraftDto` `:805` (id, priority, its OWN `propagation`
  block — the `RelayDto` `user_propagation` precedent — and `comms`
  chain); `GroundTerminalDto` gains the C8 capacity fields
  `antenna_count`/`setup_s`/`teardown_s` `:154`-`:162` (serde defaults
  1 / 0.0 / 0.0, so every pre-C8 terminal spec lowers unchanged —
  regression-locked by `capacity_lowering_roundtrip`); handlers
  `native/config/src/operations/comms.rs` — the shared lowering chain
  `lower_comms_schedule` `:2990` with the helper validators
  (`validate_schedule_spacecraft_entries` `:2869`,
  `validate_trim_floor` `:2910`, `validate_schedule_link_ends`
  `:2929`), runner `run_comms_schedule` `:3290` (propagate each
  spacecraft in input order, batch items in the FROZEN row-major order
  — spacecraft OUTER, terminals INNER — through `ContactBatchService`,
  any failed item fails the operation with the FIRST error in input
  order, then `GreedyPriorityScheduler` + `ScheduleMetrics` over the
  shared horizon), Context-free validate mirror
  `validate_comms_schedule` `:3466`, NDJSON row mirrors
  `ScheduledContactRowDto` `:3107` (kind `scheduled_contact`) /
  `RejectedOpportunityRowDto` `:3143` (kind `rejected_opportunity`,
  `reason` via the stable `RejectionReason::as_str` ids), output
  shaping `build_comms_schedule_output` `:3210` (contacts then
  rejected, both in schedule order; the top-level json carries ONLY
  counts, `satisfied_fraction`, `total_scheduled_volume_bits`,
  `time_span_et_s`, and the `station_utilization`/`spacecraft_volume`
  summary arrays — no duplicated row vectors), example
  `comms_schedule_example` `:3909`; catalog `OperationInfo` entry
  `native/config/src/registry.rs:441` (`needs_spice: true`,
  `implemented: true`, schema of `CommsScheduleDto`); CLI `leibniz
  comms schedule` via the generic `comms-{sub}` mapping
  (`native/cli/src/main.rs:273` — no CLI change needed);
  `roundtrip_examples.rs` auto-covers the example envelope on both
  feature builds
- Transport surface for the C8 `schedule` block of `simulate-comms`
  (the catalog entry, CLI subcommand, and canonical example are
  UNCHANGED — the example carries NO `schedule` key, byte-locked to
  the pre-C8 shape by `simulate_comms_example_locks_no_schedule_key`):
  optional field `SimulateCommsDto.schedule`
  `native/config/src/dto/comms.rs:718` (`Vec<[f64; 2]>` absolute-`et`
  pairs — typically the `scheduled_contact` row epochs emitted by
  `comms-schedule`, closing the schedule-then-simulate loop);
  structural mirror `validate_schedule_intervals`
  `native/config/src/operations/comms.rs:2457` run on BOTH the
  validate and run paths (rejections at `/spec/schedule/i`); lowering
  onto the core `Option<Vec<(f64, f64)>>` tuples inside
  `run_simulate_comms` `:2766`
- C8 telemetry semantics under a schedule: with `schedule` present the
  `CommsTelemetry.link_closed` channel carries the composed
  DRAIN-ELIGIBILITY gate (scheduled AND RF-closed) rather than raw RF
  closure — the telemetry contract and its consumers are documented in
  [comms-analysis.md](comms-analysis.md); `response.windows` and
  `summary.pass_count` stay the RAW RF-feasible windows
- C9 attitude source seam (the analysis-layer post-hoc attitude
  sampling consumed by `AttitudePointing` and `ContactRequest.attitude`):
  the `AttitudeSource` trait + `TelemetryAttitudeSource` over the frozen
  `AdcsTelemetryView`, `native/core/src/analysis/adcs/attitude_source.rs`,
  and the `quat_slerp` extension of the quaternion single home
  (`native/core/src/math/numerics/quaternion.rs`) —
  [adcs-analysis.md](adcs-analysis.md); comms depends on analysis, never
  the reverse (the trait lives in analysis precisely so both comms and
  the future ADCS M11 machinery can consume it)
- C9 achieved-vs-geometric contact report (pure interval algebra over
  `AccessWindow` lists — the analysis-layer consumer of an
  attitude-gated run paired against an ideal-pointing run):
  `native/core/src/analysis/comms/achieved.rs`
  (`AchievedContactReport`, `ContactWindowPair`, `PairStatus`,
  `achieved_vs_geometric`) — [comms-analysis.md](comms-analysis.md)
- C9 closed-loop guidance: the `AntennaAlign`, `GroundStationTrack`,
  and `TargetTrack` modes + their wildcard-free registry/validate arms
  in `native/core/src/adcs/guidance/modes.rs`; the tracking modes
  resolve their moving target through the `GuidanceTargetQuery` env
  extension of `GuidanceContext`
  (`native/core/src/adcs/guidance/mod.rs:52`), plumbed
  `AocsSimulationRequest.guidance_targets` →
  `FswPipeline::with_guidance_targets` — [adcs.md](adcs.md)
- Transport surface for the C9 `attitude` block (both the catalog
  entries and CLI subcommands are UNCHANGED; the canonical
  `comms-contacts` example carries a minimal inline `attitude` block
  while the `simulate-comms` example stays attitude-free):
  `AttitudeTelemetryDto`
  `native/config/src/dto/comms.rs:450` (inline `times_s` / `q_true_bi` /
  `epoch_et_s` — times seconds RELATIVE to the epoch, quaternions
  scalar-first Hamilton body-to-inertial, `epoch_et_s` serde-default
  0.0); optional `attitude` field on `CommsContactsDto` `:551` and
  `SimulateCommsDto` `:728` (absent = ideal pointing, the exact pre-C9
  output byte-identically); `comms-contacts` with attitude runs the
  achieved-vs-geometric DOUBLE run — the attitude-gated (achieved)
  windows/series plus an ideal-pointing (geometric) reference run
  through the SAME engine — emitting the new `geometric_contact` and
  `lost_interval` row kinds and a per-station efficiency summary
  alongside the C2 `contact`/`sample` rows; the two pointing columns
  `off_boresight_rad`/`pointing_loss_db` serialize as EXPLICIT nulls
  when attitude is absent (self-describing rows — the C4 modem-column
  precedent); `simulate-comms` reports the top-level `attitude_enabled`
  flag; relay mode rejects an `attitude` block loudly (the C5
  relay-mode rejection precedent) and `comms-schedule` carries no
  attitude field at all — both explicitly attitude-free in v1; locked
  by the `operations/comms.rs` tests `attitude_dto_rejections`,
  `contacts_rows_carry_pointing_columns`, `attitude_report_block_shape`,
  `simulate_attitude_flag`, and `contacts_example_validates`
  (`cargo test -p leibniz-config`)
- C5/C6/C9 seams: C4 is LANDED — Doppler rate, receiver tracking limits,
  MODCOD/BER/FER, and ACM all live in the frozen `comms/modem/` home,
  with `DopplerTrackableConstraint` in `comms/constraints/doppler.rs`;
  C5 is LANDED — the promised `LinkDirection::Crosslink` variant is
  delivered, crosslink/relay contact services compose the C1 budget, the
  C2 contact engine, and the C4 Doppler home unchanged; C6 is LANDED —
  the `achieved_info_rate_bps` column feeds the
  frozen throughput integral (rate × (1 − FER) over scheduled ∩ closed
  intervals) as the scheduled drain rate of the recorder march in
  `comms/simulation/`, with the modem-absent fallback = the raw bit rate
  (FER 0.0); C3 atmospheric losses are LANDED — the `environment/rf`
  model supplies `atmospheric_db` per instant in
  `LinkClosureConstraint::g`, the C1 series, and the contact series;
  C9 is LANDED — attitude-driven off-boresight angles inject through
  the same `LinkSample` seam on the ground contact gate and series
  (`AttitudePointing` via `with_attitude_pointing` and
  `ContactRequest.attitude`; the crosslink series and relay legs stay
  IdealPointing — the documented v1 scope), the `AntennaAlign` guidance
  mode is registered, and C9 closed-loop STATION tracking is LANDED —
  `GroundStationTrack` / `TargetTrack` through the `GuidanceTargetQuery`
  env extension of `GuidanceContext`, key oracle in
  `adcs_ground_station_track_c9.rs` — [adcs.md](adcs.md); C7
  power gating is LANDED — the transmit power gate rides the C6 march
  (documented in [power.md](power.md); relay-fed power gating stays a
  documented deferral)
- C10 python bindings surface (PyO3 lives ONLY in `native/bindings`,
  per the layering rules): DTO family
  `native/bindings/src/types/comms/` (`specs.rs`, `modem.rs`,
  `power.rs`, `results.rs`; module doc `mod.rs`), compute entry points
  `native/bindings/src/modules/comms/compute.rs`, registration in
  `native/bindings/src/types/mod.rs:144`–`:170`
  (export-locked by `register_exports_comms_dtos` `:218`) and
  `native/bindings/src/lib.rs:26`; bindings unit tests run via
  `cargo test -p native-python` — see "Transport And User Surface
  (C10)" above
- C10 python facade: `python/src/leibniz/api/comms/specs.py`
  (dataclasses + `terminal_from_catalog` over the 810-005 catalog RF
  metadata in `python/src/leibniz/api/mission/ground_stations.py`),
  `python/src/leibniz/api/comms/analyzer.py` (`CommsAnalyzer`,
  exported from `leibniz.api`); python tests
  `python/tests/api/comms/` run via `.venv/bin/pytest python/tests`
  after `.venv/bin/maturin develop --release`
- C10 examples: `examples/python/13_link_budget.py`,
  `examples/python/14_constellation_downlink.py`,
  `examples/rust/examples/13_link_budget.rs`,
  `examples/rust/examples/14_constellation_downlink.rs` (examples
  11/12 reserved for the ADCS surface)
- C10 power user surface (bindings power classes, python power
  dataclasses, and the `CommsSimulationResult` power channels):
  [power.md](power.md), section "Python Surface (C10)"
- C10 telemetry-to-numpy mapping (the C6 `CommsTelemetry` channels on
  `CommsSimulationResult`, empty-means-absent mapped to `None`):
  [comms-analysis.md](comms-analysis.md)
- Transport surface for `simulate-comms-network` (N4, the multi-node
  store-and-forward network march over
  `native/core/src/comms/network/`): input DTOs
  `native/config/src/dto/comms.rs:1000` — `CommsNetworkDto` (nodes
  with per-destination INTEGER-BIT buffers and optional C7 `power`
  blocks reusing `PowerDto`; directed edges each embedding EXACTLY one
  ground-contact (`NetworkGroundContactDto`, the C2 station-mode
  fragment) or crosslink (`NetworkCrosslinkContactDto`, the C5
  fragment) engine spec plus optional C8 `schedule` intervals, the N4
  `duplex` flag, and a contention `priority`; C6
  `DataGenerationDto`-profiled `demands`; the routing `policy`
  (`greedy` | `min_cost_max_flow` | `contact_graph_routing`); an
  optional (Tx node x Rx antenna) `contention` block; and the ONE
  shared sim grid `time_span_et_s` + `sample_step_s`), with
  `DuplexDto` deriving `Serialize` too so the per-edge response echo
  serializes through the SAME serde shape as the request; handlers
  `native/config/src/operations/comms.rs` — the shared Context-free
  structural pass `validate_network_structure` run by BOTH arms
  (node/id/buffer rules; the self-loop and direction-vs-kind mirrors
  of the core topology rules; the demand origin-buffer/self-store
  mirrors of `graph::validate_demands`; the FROZEN N4 duplex
  reverse-pair rule DELEGATED to the PURE transport-shared core home
  `comms::network::graph::validate_duplex_pairs`, never re-implemented
  in config; power subsystems and generation profiles lower ONCE and
  are reused by the run path), runner `run_simulate_comms_network`
  (per-edge engine lowering onto `ContactRequest` /
  `CrosslinkContactRequest` over the shared grid, the core
  `CommsNetworkSimulationRequest::validate` as the single domain
  validation source, ONE deterministic
  `CommsNetworkSimulationService` run), Context-free validate mirror
  `validate_simulate_comms_network` (per-edge RF-chain constructor
  lowerings, link-end/crosslink name resolution, the shared
  `validate_direction_carrier` carrier cross-check, and per-edge modem
  lowerings anchored at `/spec/edges/<k>/ground/modem` /
  `/spec/edges/<k>/crosslink/modem`), output shaping
  `build_simulate_comms_network_output` (ONE structured JSON object —
  no ndjson rows; integer-bit totals as EXACT JSON integers; the
  `u128` `latency_bit_steps_sum` as a decimal string; per-edge duplex
  echo, buffer/latency/power series, and the optional schedule
  report), example `simulate_comms_network_example` (the 3-node line
  `sc-a -ISL-> sc-b -downlink-> gs` with a half-duplex ISL pair, a C7
  power block on the relay, and a contention block; auto-covered by
  `roundtrip_examples.rs`); catalog `OperationInfo` entry
  `native/config/src/registry.rs:546` (`needs_spice: true`,
  `implemented: true`, schema of `CommsNetworkDto`); CLI: dispatched
  through the generic `leibniz run` envelope (the `comms-{sub}`
  subcommand prefixing cannot produce the `simulate-`-prefixed catalog
  name); python binding `simulate_comms_network`
  (`native/bindings/src/modules/comms/compute.rs`) marshals the SAME
  frozen JSON schema through the shared
  `support/json_ops.rs::run_json_operation` runner (GIL released;
  `CliError` kind `Runtime` raises `RuntimeError`, everything else
  `ValueError` — the `to_py_err` policy; the `assess_payload` runner
  shares the same home), and the python facade lives in
  `python/src/leibniz/api/comms/` (`test_network.py` pins the
  transport shape, conservation, golden replay, and python-vs-CLI
  parity)
- Validation coverage: `validation/VALIDATION_MATRIX.md`, sections
  "Comms Foundations (C0) Native Cases",
  "Static Link Budget (C1) Native Cases",
  "RF-Feasible Contact Windows (C2) Native Cases",
  "Atmospheric RF Propagation (C3) Native Cases",
  "Modem Layer (C4) Native Cases",
  "Inter-Satellite Links and Bent-Pipe Relay (C5) Native Cases",
  "Data Volume, Recorder, and Data-Flow Simulation (C6) Native Cases",
  "Power Subsystem and Transmit Gating (C7) Native Cases",
  "Contact Scheduling and Station Contention (C8) Native Cases",
  "ADCS Attitude Coupling (C9) Native Cases",
  "Comms User Surface and External Validation (C10) Native Cases", and
  "Comms Network Store-and-Forward (N1-N4) Native Cases";
  `native/core/tests/comms_foundations_c0.rs`,
  `native/core/tests/comms_link_budget_c1.rs`,
  `native/core/tests/comms_contacts_c2.rs`,
  `native/core/tests/comms_rf_atmosphere_c3.rs`,
  `native/core/tests/comms_modem_c4.rs`,
  `native/core/tests/comms_isl_relay_c5.rs`,
  `native/core/tests/comms_dataflow_c6.rs`,
  `native/core/tests/comms_power_c7.rs`,
  `native/core/tests/comms_scheduling_c8.rs`,
  `native/core/tests/comms_adcs_coupling_c9.rs`,
  `native/core/tests/adcs_antenna_align_c9.rs`,
  `native/core/tests/comms_golden_c10.rs`,
  `native/core/tests/comms_dsn_link_budget_c10.rs`,
  `native/config/tests/comms_golden_c10.rs`
