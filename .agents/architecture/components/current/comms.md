# Comms — Current State

## Overview

The comms component provides the C0 communications foundations, the C1
static link budget, the C2 RF-feasible contact windows, the C3
atmospheric RF propagation integration, the C4 modem layer, the C5
inter-satellite links + bent-pipe relay paths, the C6 data-volume /
recorder / data-flow simulation layer, and the C7 power subsystem +
transmit gating extension. C0: the frozen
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
`comms/simulation/power.rs` is the power-evaluation home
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
([power.md](power.md)). Next: C9 attitude-driven off-boresight angles
inject through the same `LinkSample` seam (the IdealPointing zero angles
are the remaining C9 placeholder — UNCHANGED by C4, C5, and C6,
including the crosslink series) without touching the
frozen chain order. `analysis/coverage/station.rs` delegates all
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
  test). The seam shape and the frozen chain order are unchanged; the
  IdealPointing zero off-boresight angles remain the C9 seam.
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
- **Transmit power gate (C7)**: evaluated at step start and held across
  the whole step (ZOH — the same grid quantization as the C6 closure
  gate); transmitting is allowed iff the battery is STRICTLY above its
  depth-of-discharge floor (at exactly the floor the gate is OFF) AND
  the projected UNclamped with-transmit battery state at step end does
  not breach the floor (at-least comparison). A gated step suppresses
  the WHOLE step's drain; `transmit_gated[i] = true` means the link was
  closed and data was scheduled, power said no. The rule's single home
  is `comms/simulation/power.rs::transmit_gate_allows`.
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

## Native Core

### Source Files

- `native/core/src/comms/link/units.rs` — dB math and link-budget unit
  constants (single home); C5 adds the transparent-transponder
  `combined_cn0_dbhz` combination helper here
- `native/core/src/comms/link/pattern.rs` — `GainPattern` closed enum with
  the C0 gain formulas
- `native/core/src/comms/link/budget.rs` — C1 static link-budget chain:
  `fspl_db`, `LinkDirection`, `LinkSample`, `LinkBudget`,
  `LinkBudgetBreakdown` (frozen chain order, frozen per-term test surface)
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
  `LinkClosureConstraint` (the RF link-closure switching function)
- `native/core/src/comms/constraints/doppler.rs` — C4
  `DopplerTrackableConstraint`: receiver Doppler/Doppler-rate tracking
  feasibility as an access switching function
- `native/core/src/comms/contacts.rs` — C2 contact search:
  `ContactRequest` / `ContactService` / `ContactResult` /
  `ContactSamplePoint` (windows + per-sample series; C4 Doppler-rate and
  modem columns)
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
  (station geometry + ground RF chain)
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
- `native/core/src/comms/simulation/mod.rs` — C6 data-flow simulation
  module wiring + curated re-exports
- `native/core/src/comms/simulation/profile.rs` — C6 deterministic
  onboard data-generation profiles (`DataGenerationProfile` closed enum)
- `native/core/src/comms/simulation/flow.rs` — C6 recorder fill/drain
  march core (`DataFlowSim` / `DataFlowInput` / `DataFlowOutput`,
  `MAX_DATA_FLOW_SAMPLES`)
- `native/core/src/comms/simulation/service.rs` — C6 application
  service: `CommsSimulationService` + `CommsSimulationRequest` /
  `CommsSimulationResponse` / `CommsSimulationSummary` / `ContactSource`
  (contact search → data-flow march → `CommsTelemetry` assembly); C7
  adds the optional `power` request field, the (f1)–(f4) power rules,
  and the solar-series precompute
- `native/core/src/comms/simulation/power.rs` — NEW (C7). The power
  evaluation home for the data-flow march: `SOLAR_CONSTANT_W_M2`,
  `solar_irradiance_w_m2`, `SECONDS_PER_HOUR`, `PowerFlowInput`,
  `solar_input_w`, `battery_delta_wh` / `battery_step_wh`,
  `transmit_gate_allows` (documented in [power.md](power.md))
- `native/core/src/mission/power.rs` — NEW (C7). The spacecraft power
  hardware spec single home: `SolarArrayPointing`, `SolarArraySpec`,
  `BatterySpec` (the `floor_wh` DoD-floor home), `LoadSpec`,
  `PowerSubsystem` (documented in [power.md](power.md))
- `native/core/src/analysis/comms/` — the C6 analysis layer
  (`CommsTelemetry` frozen SoA contract + backlog/latency/pass-volume/
  overflow metrics), documented in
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
| `LinkSample` | `native/core/src/comms/link/budget.rs:69` | Per-instant link inputs `{range_km, tx_off_boresight_rad, rx_off_boresight_rad, atmospheric_db}` — the designed injection seam. C1 evaluates under the documented IdealPointing assumption (`ideal_free_space`: both off-boresight angles 0.0, atmospheric 0.0); since C3 the `atmospheric_db` term is supplied per sample by the `environment/rf` model selected by the request (`FreeSpaceOnly` = exactly 0.0, bit-identical C1 reproduction; `ItuAnalytic` = elevation and frequency dependent loss); C9 injects attitude-driven angles through this same struct without reordering the chain |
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
| `LinkClosureConstraint` | `native/core/src/comms/constraints/link_closure.rs:46` | C2 access constraint gating on RF link closure (atmosphere-aware since C3): a validated `LinkBudget`, a finite `closure_threshold_db`, plus the `RfPropagationConfig` and its built model (default `FreeSpaceOnly` — the bit-identical legacy C2 path). The switching function is the CORRECTED frozen form `g = closure_threshold_db − margin_db` (`g < 0` = link closed = access — NOT `required − achieved`, which is inconsistent for nonzero thresholds; see FROZEN Conventions). Fail-safe `+inf` rule: non-finite position components, a near-origin target on the atmospheric path (no local-up direction), or a NaN result return exactly `f64::INFINITY` (maximally violated, no access — never panics, never NaN); coincident states flow to `+inf` automatically via the `fspl_db` fail-safe |
| `ContactRequest` | `native/core/src/comms/contacts.rs:63` | Validated-input request (`Validatable` → `Validated<ContactRequest>`): a full C1 `LinkBudgetRequest` (trajectory, terminal, RF chains, direction, named ends, rate, requirement, span, step, the C3 `rf_propagation` model shared by the gate and the series, and the C4 `central_mu_km3_s2`/`modem` fields) plus `closure_threshold_db` and the `AccessConfig` root-finder/TCA tuning |
| `ContactSamplePoint` | `native/core/src/comms/contacts.rs:78` | One evaluated contact instant: `t_et_s` (absolute `et` s), `azimuth_rad` (North toward East, `[0, 2π)`), `elevation_rad`, `range_km`, `range_rate_km_s` (FROZEN sign: positive = opening), `doppler_hz` (first-order shift `f_rx − f_tx`), the C4 columns `doppler_rate_hz_s` (`:94`, the exact analytic time derivative of the shift) / `selected_modcod` (`:97`) / `achieved_info_rate_bps` (`:100`, both `None` when `request.link.modem` is `None`), `margin_db`, `atmospheric_db`, `above_min_elevation` (station-mask visibility flag mirroring the C1 rows: below-mask samples carry physically meaningless free-space margins) |
| `ContactSamplePoint.atmospheric_db` | `native/core/src/comms/contacts.rs:105` | C3: the per-instant atmospheric loss column, dB — elevation and frequency dependent from the request's `environment/rf` model; exactly 0.0 under `FreeSpaceOnly` (preserving the C2 series bit-identically) |
| `ContactResult` | `native/core/src/comms/contacts.rs:117` | Brent-refined `AccessWindow`s (elevation AND link closure AND extras) plus the full per-sample series in strictly increasing time order |
| `ContactService` | `native/core/src/comms/contacts.rs:184` | C2 application service: RF-feasible contact windows + the per-sample contact series over a propagated pass |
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
| `CrosslinkSamplePoint` | `native/core/src/comms/crosslink.rs:315` | NEW (C5). One ISL series instant: `t_et_s`, `range_km`, `range_rate_km_s` (positive = opening), `doppler_hz`, `doppler_rate_hz_s`, the C4 modem columns `selected_modcod`/`achieved_info_rate_bps` (`None` when `link.modem` is `None`), `margin_db` (IdealPointing free space — the C9 seam), `occluded` (self-describing-row flag: occluded rows carry physically meaningless margins) |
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
| `CommsSimulationService` | `native/core/src/comms/simulation/service.rs:397` | NEW (C6). Application service: contact search → data-flow march → telemetry assembly (ideal pointing — the C9 seam; C7 adds the optional transmit power gate) |
| `SOLAR_CONSTANT_W_M2` / `solar_irradiance_w_m2` | `native/core/src/comms/simulation/power.rs:31` / `:45` | NEW (C7). Total solar irradiance at 1 au (`1361.0` W/m²) and the inverse-square irradiance at a spacecraft-to-sun range (`SOLAR_CONSTANT_W_M2 · (AU_KM · AU_KM) / (d · d)`, the frozen op order, sharing the SRP models' `AU_KM` home) — the single named homes; every consumer references them, never the literals |
| `SECONDS_PER_HOUR` | `native/core/src/comms/simulation/power.rs:50` | NEW (C7). `3600.0` — the single named seconds-to-hours conversion for Wh math |
| `PowerFlowInput` | `native/core/src/comms/simulation/power.rs:56` | NEW (C7). Borrowed power-model input to one data-flow march: `battery: &BatterySpec`, scalar `base_load_w` / `transmit_load_w` (W), per-sample `solar_input_w: &[f64]` parallel to the march grid; re-exported at `comms::` and `comms::simulation::` |
| `DataFlowInput.power` | `native/core/src/comms/simulation/flow.rs:68` | NEW (C7). `Option<PowerFlowInput>` on the march input — `None` means ungated, the exact C6 behavior (regression-locked bit-identical float ops) |
| `DataFlowOutput.battery_wh` / `.load_w` / `.transmit_gated` | `native/core/src/comms/simulation/flow.rs:94` / `:97` / `:101` | NEW (C7). The OPTIONAL march power group (empty when the run had no power input): battery Wh state-at-sample (before any update, mirroring `fill_bits`), total electrical load W (the final sample records the base load, ungated), and the per-sample gate-blocked flag |
| `CommsSimulationRequest.power` | `native/core/src/comms/simulation/service.rs:150` | NEW (C7). `Option<PowerSubsystem>` gating the transmit (drain) side; v1 gates ground downlink sources only (rules (f1)–(f4)); `None` means ungated (C6, regression-locked) |
| `TransmitGateEvent` | `native/core/src/analysis/comms/telemetry.rs:87` | NEW (C7). One grid-quantized maximal run of power-gated samples: `start_et_s` / `end_et_s` absolute TDB `et` seconds (a single-sample run has `start_et_s == end_et_s`); analysis-layer home, re-exported at `analysis::comms` |
| `CommsTelemetry` power group | `native/core/src/analysis/comms/telemetry.rs:169`-`:181` | NEW (C7). The OPTIONAL five-field power group (`battery_wh`, `solar_input_w`, `load_w`, `transmit_gated`, `transmit_gate_events`) — empty-Vec-means-absent, the ONE exception to the C6 all-required rule; see [comms-analysis.md](comms-analysis.md) and [power.md](power.md) |
| `SolarArrayPointing` / `SolarArraySpec` / `BatterySpec` / `LoadSpec` / `PowerSubsystem` | `native/core/src/mission/power.rs:41` / `:56` / `:114` / `:194` / `:253` | NEW (C7). The power hardware spec single home consumed by `CommsSimulationRequest.power` — full rows in [power.md](power.md) |

### Public API

| Function / Method | Location | Description |
|--------------------|----------|-------------|
| `db` | `native/core/src/comms/link/units.rs:27` | Linear ratio to decibels: `10·log10(x)` (IEEE behavior: `db(0)` = −inf, negative input = NaN) |
| `undb` | `native/core/src/comms/link/units.rs:32` | Decibels to linear ratio: `10^(x/10)` |
| `km_to_m` | `native/core/src/comms/link/units.rs:40` | The ONE named km-to-m conversion used inside FSPL (frozen convention) |
| `GainPattern::validate` | `native/core/src/comms/link/pattern.rs:37` | Parameter validation; tabulated tables must start at exactly 0 rad, be strictly increasing, and cover to at least π |
| `GainPattern::gain_dbi` | `native/core/src/comms/link/pattern.rs:131` | Gain (dBi) at off-boresight angle and carrier frequency; pure, never panics; angle folded to `abs` and clamped to [0, π]; non-finite angle / non-positive parabolic frequency return −inf (fail-safe); Gaussian is exactly `peak − 3.0` at HPBW/2; parabolic peak is `db(η·(πD/λ)²)` with the 70·λ/D HPBW roll-off; tabulated knots return stored gains bit-exactly |
| `fspl_db` | `native/core/src/comms/link/budget.rs:36` | Free-space path loss `20·log10(4π·d·f/c)` — the ONLY place range km becomes meters (via `units::km_to_m`); fail-safe: non-finite or non-positive range/frequency returns +inf (the link can never close); never panics |
| `polarization_mismatch_db` | `native/core/src/comms/link/polarization.rs:38` | Mismatch loss (dB, non-negative) between tx and rx polarizations; pure and total; exhaustive match with NO wildcard arm (a new `Polarization` variant is a compile break); same sense 0.0, opposite circular 30.0, circular↔linear exactly 3.0; `Linear`/`Linear` = 0.0 is the documented v1 aligned-plane assumption |
| `LinkSample::ideal_free_space` | `native/core/src/comms/link/budget.rs:88` | The documented IdealPointing constructor: both off-boresight angles 0.0, atmospheric 0.0 — exactly what the `FreeSpaceOnly` model returns for every input, so evaluating this sample reproduces the C1 free-space chain bit-identically |
| `LinkBudget::new` | `native/core/src/comms/link/budget.rs:165` | Build a validated budget from the eleven raw chain parameters (validation: see Validation Rules) |
| `LinkBudget::from_ends` | `native/core/src/comms/link/budget.rs:197` | Build from resolved link ends (`TransmitterSpec` + tx `AntennaSpec`, `ReceiverSpec` + rx `AntennaSpec`, rate, requirement); the caller resolves antenna name references |
| `LinkBudget::evaluate` | `native/core/src/comms/link/budget.rs:248` | Evaluate the FROZEN chain order at one `LinkSample` (Template Method — C3/C9 evolve via inputs, never by reordering): (1) `tx_power_dbw = db(P_tx)`; (2) `tx_gain_dbi` at the sample angle; (3) `eirp_dbw = tx_power − tx_line_loss + tx_gain`; (4) `fspl_db`; (5) `atmospheric_db` (echoed from the sample — supplied by the `environment/rf` model since C3); (6) `polarization_db`; (7) `rx_gain_dbi` at the sample angle (always computed, informational under composite G/T); (8) `g_over_t_db_k` (GOverT used DIRECTLY; SystemNoiseTemperature composes `rx_gain − rx_line_loss − db(T)`); (9) `cn0_dbhz = eirp − fspl − atmospheric − polarization + g_over_t − k_dB`; (10) `ebn0_db = cn0 − db(bit_rate)`; (11) `margin_db = ebn0 − required` (FROZEN sign). Pure, never panics; degenerate range flows to margin −inf via the `fspl_db` fail-safe |
| `LinkBudget` getters | `native/core/src/comms/link/budget.rs:333`-`:343` | `frequency_hz`, `bit_rate_bps`, `required_ebn0_db` |
| `LinkAnalysisService::compute` | `native/core/src/comms/link/service.rs:663` | Validate the request, resolve the direction-appropriate ends, build the budget AND the `rf_propagation` model once (C3: `build_rf_propagation`), resolve the modem ladder/policy once (C4: `ModemSeriesState`, when `request.modem` is present), then evaluate at every instant of the deterministic grid `t_i = start + i·step` (end included only when exactly on the grid) with the per-sample atmospheric term `rf_model.attenuation_db(budget frequency, sample elevation)`, the C4 Doppler columns (shift from the projected range rate; rate through the shared `sample_range_acceleration` single home), and the C4 modem columns (the modem layer only READS `breakdown.cn0_dbhz`); station topocentric frame precomputed, per-epoch body-fixed rotation via the SPICE backend; wrapped in `run_observed("comms.link_budget", …)`; errors propagate loudly (the +inf fail-safe is for constraints only); fully deterministic — bit-identical replay is a test invariant |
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
| `LinkClosureConstraint::new` | `native/core/src/comms/constraints/link_closure.rs:69` | Build from a validated `LinkBudget` (already validated by `new`/`from_ends`, not re-validated) plus `closure_threshold_db`, which must be finite (rejection names the field); the RF propagation model starts as `FreeSpaceOnly` (preserving the C2 semantics bit-identically); getters `budget` `:95`, `closure_threshold_db` `:101` |
| `LinkClosureConstraint::with_rf_propagation` | `native/core/src/comms/constraints/link_closure.rs:88` | NEW (C3) consuming builder: select the `RfPropagationConfig` applied per instant; validates through `build_rf_propagation` (which calls `config.validate()`), storing both the pure-data config and the built model (the config is the model's single identity — `Clone` rebuilds from it) |
| `LinkClosureConstraint::rf_propagation` | `native/core/src/comms/constraints/link_closure.rs:106` | NEW (C3) getter: the `RfPropagationConfig` applied per instant (`Copy`; round-trips the builder) |
| `LinkClosureConstraint::g` (`AccessConstraint` impl) | `native/core/src/comms/constraints/link_closure.rs:170` | The corrected FROZEN switching function `g = closure_threshold_db − margin_db` (`g < 0` = access), evaluating the C1 chain at the instant's slant range with the IdealPointing angles (the C9 seam) and — since C3 — the configured per-instant atmospheric term. Under `FreeSpaceOnly` the term is 0.0 with NO elevation derivation (the bit-identical legacy C2 path, valid for arbitrary space targets); under `ItuAnalytic` the station-local elevation is derived from the ground-anchored target's radial J2000 position (`up = unit(target)`, spherical geodesy) and the attenuation is the model at (budget frequency, elevation). `g` stays continuous in time (the validity-floor clamp keeps the attenuation continuous in elevation — Brent-refinable); fail-safe `+inf` on non-finite positions, a near-origin target on the atmospheric path, or NaN; `name()` = `"link_closure"` (`:215`) |
| `doppler_shift_hz` | `native/core/src/comms/modem/doppler.rs:48` | First-order Doppler shift `f_rx − f_tx = −(f · km_to_m(range_rate_km_s) / c)` Hz — FROZEN sign `f_rx = f_tx·(1 − range_rate/c)` with positive range rate = opening; `km_to_m` and `SPEED_OF_LIGHT_M_S` from the `comms/link/units.rs` single home; fail-soft neutral: exactly `0.0` on non-finite/non-positive frequency or non-finite rate, exactly `+0.0` (not IEEE `−0.0`) at zero rate. Bit-frozen C2 code: the single home for the shift formula, inherited unchanged by the C4 rate as its exact time derivative |
| `ContactRequest::validate` (`Validatable` impl) | `native/core/src/comms/contacts.rs:132` | (a) the embedded `LinkBudgetRequest` runs the FULL C1 validation chain (including the C3 `rf_propagation` config check and the C4 `central_mu_km3_s2`/`modem` steps 4.6-4.7); (b) `closure_threshold_db` finite; (c) `AccessConfig` tuning: `brent_tol_s`/`tca_tol_s` finite and strictly positive, `brent_max_iter`/`tca_max_iter` at least 1 — every rejection names the field |
| `ContactService::compute` | `native/core/src/comms/contacts.rs:202` | Validate; resolve the link ends and build the budget ONCE via the single-home resolver; run `compute_access` with observer = spacecraft trajectory, target = station (so `ElevationConstraint`'s observer-is-the-spacecraft semantics hold) and the AND stack [elevation, link closure carrying the request's `rf_propagation` model via `with_rf_propagation` (C3 — the Brent-refined window edges agree with the series margins), caller extras in order]; evaluate the per-sample series on the SAME deterministic grid as C1 (single-home `sample_count`) with the per-sample `atmospheric_db` from the same model and — C4 — the Doppler-rate column through the shared `sample_range_acceleration` single home plus the modem columns through the shared `ModemSeriesState` (the modem layer only READS the evaluated C/N0, so every pre-C4 column and the windows stay bit-identical); enrich windows — `max_elevation_rad` from in-window series samples (`compute_access` never sets it; `None` when no sample falls inside), `target_id` = station id, `observer_id` stays `None`; wrapped in `run_observed("comms.contacts", …)`; errors propagate loudly (the +inf fail-safe is for constraints only); fully deterministic — bit-identical replay is a test invariant |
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
| `LinkSpec::direction` | `native/core/src/comms/network/link.rs:133` | FROZEN direction derivation from the end kinds: ground→space = `Uplink`, space→ground = `Downlink`, space→space = `Crosslink`, ground→ground rejected |
| `LinkSpec::validate` | `native/core/src/comms/network/link.rs:162` | Both ends valid, direction supported, named elements resolvable (through `budget`), `rf_propagation` config + carrier-window checks, the FROZEN v1 crosslink-FreeSpaceOnly rule, optional modem validation |
| `LinkSpec::resolve` | `native/core/src/comms/network/link.rs:202` | End-agnostic element resolution: `(transmitter, tx_antenna, receiver, rx_antenna)`, each antenna resolved from the SAME end as its owning element — the generalization of the C1 `resolve_link_ends` |
| `LinkSpec::budget` | `native/core/src/comms/network/link.rs:237` | Build the direction-agnostic static `LinkBudget` from the resolved ends (FROZEN chain order; the single numeric source of truth for the spec's bounds) |
| `LinkSpec::to_link_budget_request` | `native/core/src/comms/network/link.rs:254` | Bridge a ground-ended spec onto the C1 `LinkBudgetRequest` (uplink/downlink only; crosslinks rejected — they use `CrosslinkContactRequest`); copies every field so the C1 chain reproduces bit-identically |
| `RelayPath::new` / `validate` | `native/core/src/comms/network/relay.rs:40` / `:75` | Build/validate the path: ≥ 2 legs; one junction transponder per relay node; every leg passes `LinkSpec::validate`; junction ends are spacecraft antennas with EQUAL `CommsSubsystem` values; the named transponder resolves in the junction subsystem with its receive/transmit antennas matching the resolved leg antennas; carrier translation consistent within rel 1e-9; `bit_rate_bps`/`required_ebn0_db` bit-equal across legs (FROZEN v1) |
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
| `solar_input_w` | `native/core/src/comms/simulation/power.rs:95` | NEW (C7). Solar power at one sample, W: the FROZEN factor order `solar_irradiance_w_m2(d) · area · cell_efficiency · incidence · nu` (the inverse-square irradiance at the spacecraft-to-sun range `d`) with `nu` from the frozen `environment/eclipse` `cylindrical_shadow_fraction` (never re-derived); sun-tracking incidence exactly 1.0, body-fixed LVLH through the frozen M4 RSW triad clamped at 0.0; fail-soft 0.0 W (never panics, never NaN) — full row in [power.md](power.md) |
| `battery_delta_wh` / `battery_step_wh` | `native/core/src/comms/simulation/power.rs:169` / `:164` | NEW (C7). The frozen battery integration (net · dt / `SECONDS_PER_HOUR`, then · charge_eff or / discharge_eff) and its min/max-ASSIGNMENT clamp to `[floor_wh, capacity_wh]` (exact by construction) — full rows in [power.md](power.md) |
| `transmit_gate_allows` | `native/core/src/comms/simulation/power.rs:220` | NEW (C7). The FROZEN transmit gate rule (step-start ZOH; STRICTLY above the floor AND the projected unclamped with-transmit state at least the floor) — full row in [power.md](power.md) |
| `DataFlowSim::run` power extension | `native/core/src/comms/simulation/flow.rs:199` | NEW (C7). With `power: Some`: the battery starts FULL; state-at-sample pushes `battery_wh`; per step the gate decides at step start and a gated step zeroes the WHOLE step's drain; `load_w` = base + transmit while transmitting; `battery_step_wh` update with a loud per-sample overflow guard. With `power: None` the executed float ops are BIT-IDENTICAL to the C6 march (regression-locked) and the power channels stay empty |
| `CommsSimulationRequest::validate` power rules | `native/core/src/comms/simulation/service.rs:271`-`:312` | NEW (C7). Rules (f1)–(f4): subsystem validates; ground sources only; downlink only; the loads spec must key the ground link's transmitter — see Validation Rules |
| `CommsSimulationService::simulate` power steps | `native/core/src/comms/simulation/service.rs:455` | NEW (C7). Step (2c): precompute the per-sample solar series on the sim grid from the request trajectory (`StateProvider::state_at`) and the SPICE-backed sun state relative to the trajectory frame's central body (the occulting body; cylindrical shadow) BEFORE the source moves into the engine; step (6): the march runs with the `PowerFlowInput` bridge; step (7): the five telemetry power fields fill from the march plus `TransmitGateEvent::from_flags` (empty when `power` is `None` — C6-identical) |
| `TransmitGateEvent::from_flags` | `native/core/src/analysis/comms/telemetry.rs:105` | NEW (C7). Collapse per-sample gate flags into grid-quantized maximal runs (deterministic, never panics; mismatched lengths truncate defensively) |
| `Spacecraft::with_power` | `native/core/src/mission/spacecraft.rs:466` | NEW (C7). Builder: attach a `PowerSubsystem`; revalidates the spacecraft (the `with_comms` pattern) |
| `Spacecraft::power` | `native/core/src/mission/spacecraft.rs:512` | NEW (C7). Getter: `Option<&PowerSubsystem>`; `None` when no power subsystem is configured |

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
| `LegMarginEvaluator` | `native/core/src/comms/relay.rs:298` | Module-private. One relay leg's CONTINUOUS margin evaluator: the leg budget + `LinkClosureConstraint` (leg `rf_propagation` on ground legs, free space on crosslink legs) over the per-leg engine's observer/target provider pairing; `margin_db_at` inverts the FROZEN switching function (`threshold − g`), provider failures fail-safe to `−INFINITY` margin |
| `closed_windows_of` | `native/core/src/comms/relay.rs:413` | Module-private. Closed intervals (`g < 0`) of a continuous switching function over the span: the `compute_access` phase-1/2 coarse-grid + Brent pattern (shared `refine_crossing`) without TCA characterization; feeds the composed-margin gate of the end-to-end windows |
| `ModemSeriesState` | `native/core/src/comms/link/service.rs:401` | `pub(crate)`, C4. The single home for the modem-column math threaded through a sample loop: the resolved ladder, the pure policy, and the caller-owned `current_index` (`new` `:415` resolves the config once per series; `step` `:438` feeds the CURRENT rung's margin `(cn0 − db(Rs·eff)) − required` to the policy, applies the returned index to THIS sample, and computes `achieved = Rs·eff·(1 − FER)` from `ber_for_modcod` + `frame_error_rate`); the ACM state evolves over ALL samples including below-mask ones (documented v1 simplification); imported by `comms/contacts.rs` |
| `ModemConfig::resolve` | `native/core/src/comms/modem/config.rs:101` | `pub(crate)`, C4. Resolve the ladder against the embedded table and build the ACM policy — the pair both series loops thread per sample; re-validates defensively (single validation source) |
| `validate_rate` | `native/core/src/comms/simulation/profile.rs:156` | NEW (C6), module-private. Shared profile rate rule: finite and at least 0.0, error naming the variant and field |
| `ContactSource::time_span` / `sample_step_s` / `fallback_rate_bps` | `native/core/src/comms/simulation/service.rs:97` / `:107` / `:120` | NEW (C6), module-private. Source scalars read before the engine move: the absolute `(start, end)` span; the contact step (the FROZEN default march grid); the modem-absent fallback rate — the link's `bit_rate_bps` for ground sources, `legs()[0].bit_rate_bps` for relay sources (bit-equal across legs by `RelayPath` rule 8, the C5 one-end-to-end-rate freeze) |
| `SourceSeries` | `native/core/src/comms/simulation/service.rs:328` | NEW (C6), module-private. Engine-produced per-sample series feeding the march's ZOH lookup: `Ground(Vec<ContactSamplePoint>)` / `Relay(Vec<RelayEndToEndSample>)`; both expose the margin column (`margin_db` `:347`), only ground series carry the C4 modem achieved-rate column (`scheduled_drain_rate_bps` `:362` — `achieved_info_rate_bps` else the fallback; relay always the fallback; the closure gate is NOT applied here, `DataFlowSim` gates on `link_closed`) |
| `PowerPrecompute` | `native/core/src/comms/simulation/service.rs:482` | NEW (C7), function-local (inside `simulate`). The precomputed per-sample solar series plus the resolved transmit load, built at step (2c) before the source moves into the engine and consumed by the march bridge (step 6) and the telemetry assembly (step 7) |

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
  (any sign); tx/rx patterns and receiver noise re-validated
  (`native/core/src/comms/link/budget.rs:215`)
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
  (`native/config/src/operations/comms.rs:432` / `:448`)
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
  (`native/core/src/comms/constraints/link_closure.rs:69`);
  `with_rf_propagation` validates the config through
  `build_rf_propagation` (windows: water vapor `[0, 50]` g/m³, rain rate
  `[0, 500]` mm/h, exceedance `[0.001, 5]` %, rain height `[0, 20]` km —
  the `environment/rf` single source)
  (`native/core/src/comms/constraints/link_closure.rs:88`)
- `ContactRequest` (in `Validatable::validate` order,
  `native/core/src/comms/contacts.rs:132`): (a) the embedded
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
  validate rejects, and the core `RelayPath` junction rule compares only
  `CommsSubsystem` equality, which cannot catch a mis-join between
  JSON-identical chains; `validate` cannot build `LinkSpec`/`RelayPath`
  (no trajectory without propagation), so transponder wiring and carrier
  translation are core checks reached only at run time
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
- `CommsSimulationRequest` power rules (C7, rule (f), in check order,
  `native/core/src/comms/simulation/service.rs:271`-`:312`), applied
  when `power` is `Some`: (f1) the `PowerSubsystem` validates (defense
  in depth — an invalid subsystem is unconstructible through its public
  API, the recorder rule (c) precedent); (f2) the source must be
  `ContactSource::Ground` — power gating v1 supports ground downlink
  sources only (relay-fed power gating is a documented deferral
  matching the C5 no-modem-on-relay precedent); (f3) the ground link's
  `direction` must be `LinkDirection::Downlink` (the spacecraft
  transmits; an uplink-driven power gate is meaningless in v1); (f4)
  the loads spec must carry a transmit-load entry keyed by the ground
  link's `transmitter` name — every rejection names the field
- Service solar-precompute resolution rules (C7,
  `native/core/src/comms/simulation/service.rs:499`-`:518`): the
  trajectory frame origin must be `FrameOrigin::CentralBody`; the
  central body and `"sun"` must resolve in `ctx.bodies()`;
  provider/SPICE state failures propagate loudly
- `DataFlowSim::run` power input rules (C7,
  `native/core/src/comms/simulation/flow.rs:233`-`:262`): when `power`
  is `Some(p)` — `p.battery` re-validated defensively; `p.base_load_w`
  and `p.transmit_load_w` finite and at least 0.0; `p.solar_input_w`
  length equal to the march sample count; every solar entry finite and
  at least 0.0 (rejections name the index); a battery update whose
  unclamped intermediate overflows f64 rejects loudly naming the
  sample (`flow.rs:393`)
- Power spec validation windows (`SolarArraySpec` / `BatterySpec` /
  `LoadSpec` / `PowerSubsystem`, C7): documented on the power page —
  [power.md](power.md), Validation Rules
- `CommsTelemetry` power-group shape rules (C7): the optional
  five-field group's length/bounds/event rules
  (`native/core/src/analysis/comms/telemetry.rs:293`-`:347`) — see
  [power.md](power.md) and [comms-analysis.md](comms-analysis.md)
- `CommsTelemetry` shape validation (C6): the service DEFENSIVELY
  re-validates the assembled telemetry
  (`native/core/src/comms/simulation/service.rs:689`); the rules
  themselves live on the analysis page —
  [comms-analysis.md](comms-analysis.md), Validation Rules
- `simulate-comms` transport rejections (C6,
  `native/config/src/operations/comms.rs`): the FROZEN downlink-only v1
  scope gate FIRST — `link.direction` must be `downlink`
  (`/spec/link/direction`, `validate_simulate_comms_direction` `:2166`);
  generation profiles bubble the core message at `/spec/generation`
  (`generation_into_core` `:2088`); recorder bounds bubble the core
  message at `/spec/recorder` (`recorder_into_core` `:2121`);
  `sim_step_s` finite and strictly positive at `/spec/sim_step_s`
  (`validate_sim_step` `:2180`); `overhead_efficiency` finite, strictly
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
  `:2131` — the Validated-lowering idiom, wildcard-free pointing
  match); component errors anchor at `/spec/power/solar_array`,
  `/spec/power/battery`, and `/spec/power/loads` with the core messages
  bubbled, the aggregate at `/spec/power`; `validate` runs the
  Context-free mirror of core rule (f4) — the gated link transmitter
  must carry a named transmit load, rejected at `/spec/power/loads`
  naming the transmitter (`:2504`); `deny_unknown_fields` holds inside
  the block (a stray key inside `power` is a parse error at `/spec`
  naming the field); the power-free canonical example is byte-locked to
  the C6 shape (no `power` key)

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
  (`native/core/src/comms/link/service.rs:685`), `ContactService`
  (`native/core/src/comms/contacts.rs:249`), and `LinkClosureConstraint`
  (`native/core/src/comms/constraints/link_closure.rs:88`)
- Coverage station delegation (no duplicate ENU math):
  `native/core/src/analysis/coverage/station.rs` — [analysis.md](analysis.md)
- Analysis access engine (UNCHANGED by C2 — `LinkClosureConstraint` plugs
  into the existing seam): the pub `StateProvider` /
  `AccessConstraint` traits (`g < 0` = access, `+inf` fail-safe) and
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
  the layering rules): input DTOs `native/config/src/dto/comms.rs:28`
  (`CommsLinkBudgetDto` + nested terminal/subsystem/link DTOs, degrees at
  the JSON boundary); handlers `native/config/src/operations/comms.rs`
  (`run_comms_link_budget` `:1827`, module `run`/`validate`/`example`
  `:2384`/`:2406`/`:2553`, NDJSON row mirror `LinkBudgetRowDto` `:1224`,
  module-local `require_full_backend` `:118`); catalog entry
  `native/config/src/registry.rs:404` (`needs_spice: true`,
  `implemented: true`, schema of `CommsLinkBudgetDto`); CLI subcommand
  `leibniz comms link-budget` `native/cli/src/main.rs:96` (dispatch
  `:273`, `comms-{sub}` mapping); `roundtrip_examples.rs` auto-covers the
  example envelope
- Transport surface for `comms-contacts` (C2): input DTO `CommsContactsDto`
  `native/config/src/dto/comms.rs:431` (multi-terminal: shared propagation,
  spacecraft chain, link selection, closure threshold defaulting to 0.0,
  and `extra_constraints` reusing `AccessConstraintDto`); handlers
  `native/config/src/operations/comms.rs` (`run_comms_contacts` `:1904`,
  per-terminal end resolution `validate_contact_link_ends` `:524`, NDJSON
  row mirrors `ContactRowDto` `:1364` / `ContactSampleRowDto` `:1393` with a
  `kind` discriminator, output shaping `build_comms_contacts_output`
  `:1470`, example `:2571`); catalog `OperationInfo` entry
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
  `native/config/src/dto/comms.rs:372` (`free_space_only` /
  `itu_analytic` with serde defaults water 7.5 g/m³, rain 0.0 mm/h,
  exceedance 0.01 %, height 4.0 km, circular; `RainPolarizationDto`
  `:348`); optional field on `CommsLinkBudgetDto` `:40` and
  `CommsContactsDto` `:453` (absent = `FreeSpaceOnly`, the C1/C2
  behavior); lowering `rf_propagation_into_core`
  `native/config/src/operations/comms.rs:339` and
  `rain_polarization_into_core` `:323`; validate-time check
  `validate_rf_propagation` `:364` anchoring core messages at
  `/spec/rf_propagation`; both canonical examples carry a block
  (`itu_analytic` on `comms-link-budget`, `free_space_only` on
  `comms-contacts`), auto-covered by `roundtrip_examples.rs`
- Transport surface for the C4 modem/Doppler blocks: DTOs `ModemDto`
  `native/config/src/dto/comms.rs:72`, `AcmDto` `:91` (internally tagged
  `fixed_mod_cod` / `threshold_hysteresis`), `TrackingLimitsDto` `:117`;
  optional fields `modem`/`central_mu_km3_s2` on `CommsLinkBudgetDto`
  `:45`/`:52` and on `CommsContactsDto` `:458`/`:465` plus
  `tracking_limits` `:471` (contacts only); lowering `modem_into_core`
  `native/config/src/operations/comms.rs:390` and
  `tracking_limits_into_core` `:418` (the CORE `ModemConfig::validate` /
  `TrackingLimits::validate` are the single numeric sources; errors at
  `/spec/modem` and `/spec/tracking_limits`); central-mu resolution
  `validate_explicit_central_mu` `:432` / `resolve_central_mu` `:448`
  with the FROZEN precedence explicit-then-registry-then-0.0; row columns
  `range_rate_km_s`/`doppler_hz`/`doppler_rate_hz_s`/`selected_modcod`/
  `achieved_info_rate_bps` on `LinkBudgetRowDto` `:1234`-`:1246` and
  `doppler_rate_hz_s`/`selected_modcod`/`achieved_info_rate_bps` on
  `ContactSampleRowDto` `:1413`-`:1419` (the two modem columns serialize as
  EXPLICIT nulls when the modem block is absent — no
  `skip_serializing_if`; self-describing rows, a deliberate contrast with
  `max_elevation_rad`); top-level flags `modem_enabled`
  (`comms-link-budget` and `comms-contacts`) and
  `tracking_limits_enabled` (`comms-contacts`); per-terminal
  `DopplerTrackableConstraint` wiring inside `run_comms_contacts`
  `:1904` (one constraint per terminal at that terminal's resolved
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
  `SimulateCommsDto` `native/config/src/dto/comms.rs:586` (one ground
  terminal + spacecraft chain + link selection + optional
  `rf_propagation`/`modem`/`central_mu_km3_s2` + `closure_threshold_db`
  + `generation` + `recorder` + `sample_step_s` + optional `sim_step_s`,
  absent = the contact-search step), `DataGenerationDto` `:662`
  (internally tagged `constant_rate` / `duty_cycled` /
  `piecewise_timeline`; knot times RELATIVE to the simulation start),
  `PiecewiseRateStepDto` `:690`, `RecorderDto` `:704`
  (`initial_fill_bits` defaults to 0.0); handlers
  `native/config/src/operations/comms.rs` — the FROZEN downlink-only v1
  rule `validate_simulate_comms_direction` `:2166` (uplink-driven and
  relay-fed simulations are documented deferrals), runner
  `run_simulate_comms` `:2386` (lowers exactly like a one-terminal
  station-mode contact search, wraps the `LinkBudgetRequest` in a
  `ContactRequest`, and hands `ContactSource::Ground` + the lowered
  profile/recorder to `CommsSimulationService`), validate mirror
  `validate_simulate_comms` `:2472`, lowerings `generation_into_core`
  `:2088` / `recorder_into_core` `:2121`, sim-step guard
  `validate_sim_step` `:2180`, NDJSON row mirrors
  `SimulateCommsPassRowDto` `:2212` (kind `pass`, one per window IN
  ORDER, enriched with the `per_pass_volume` downlinked-bits
  attribution; `max_elevation_rad` omits its key when absent — the C2
  precedent) and `SimulateCommsStepRowDto` `:2242` (kind `step`, one per
  telemetry sample AFTER every pass row; FIXED self-describing 10-key
  column set plus — since C7 — ONE documented optional group, the four
  power columns), output shaping `build_simulate_comms_output` `:2299`
  (top-level json carries ONLY `ok`, `operation`, `pass_count`,
  `sample_count`, the five summary keys `total_generated_bits` /
  `total_downlinked_bits` / `total_dropped_bits` / `peak_fill_bits` /
  `final_fill_bits`, and — since C7 — the always-present
  `transmit_gate_event_count` / `transmit_gate_events` keys — no
  duplicated row vectors), example `:2874`; catalog `OperationInfo`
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
  DTOs `PowerDto` `native/config/src/dto/comms.rs:788`, `SolarArrayDto`
  `:733`, `SolarArrayPointingDto` `:718` (internally tagged
  `sun_tracking` / `body_fixed_lvlh`), `BatteryDto` `:747`, `LoadsDto`
  `:775`, `TransmitLoadDto` `:763`, optional `power` field on
  `SimulateCommsDto` `:627` (serde default — absent means ungated);
  lowering `power_into_core`
  `native/config/src/operations/comms.rs:2131` (errors anchored at the
  offending sub-block), run wiring `:2454`, validate mirror of core
  rule (f4) `:2504`; `step` rows gain the four optional power columns
  `battery_wh` / `solar_input_w` / `load_w` / `transmit_gated`
  (`SimulateCommsStepRowDto` `:2274`-`:2286`, present TOGETHER iff the
  telemetry power group is non-empty, each key omitted entirely
  otherwise — the C2 max-elevation precedent; pass rows are unchanged);
  the top-level summary always carries `transmit_gate_event_count` plus
  the `transmit_gate_events` array (`build_simulate_comms_output`
  `:2299` — gate events are few and are summary data, not rows, so the
  no-duplicated-row-vector convention is respected)
- Power component page (the C7 spec/evaluation homes, FROZEN power
  conventions, and validation windows): [power.md](power.md)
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
  `LinkClosureConstraint::g`, the C1 series, and the contact series — and
  C9 attitude-driven off-boresight angles inject through the same
  `LinkSample` seam (the IdealPointing zero angles are the remaining C9
  evaluation placeholder — the C9 attitude seam is UNCHANGED by C4, C5,
  C6, and C7, including the crosslink series and the relay legs); C9
  closed-loop station tracking additionally waits on the ADCS
  `GuidanceContext` environment extension — [adcs.md](adcs.md); C7
  power gating is LANDED — the transmit power gate rides the C6 march
  (documented in [power.md](power.md); relay-fed power gating stays a
  documented deferral)
- Validation coverage: `validation/VALIDATION_MATRIX.md`, sections
  "Comms Foundations (C0) Native Cases",
  "Static Link Budget (C1) Native Cases",
  "RF-Feasible Contact Windows (C2) Native Cases",
  "Atmospheric RF Propagation (C3) Native Cases",
  "Modem Layer (C4) Native Cases",
  "Inter-Satellite Links and Bent-Pipe Relay (C5) Native Cases", and
  "Data Volume, Recorder, and Data-Flow Simulation (C6) Native Cases";
  `native/core/tests/comms_foundations_c0.rs`,
  `native/core/tests/comms_link_budget_c1.rs`,
  `native/core/tests/comms_contacts_c2.rs`,
  `native/core/tests/comms_rf_atmosphere_c3.rs`,
  `native/core/tests/comms_modem_c4.rs`,
  `native/core/tests/comms_isl_relay_c5.rs`,
  `native/core/tests/comms_dataflow_c6.rs`
