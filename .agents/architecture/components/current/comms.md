# Comms — Current State

## Overview

The comms component provides the C0 communications foundations, the C1
static link budget, the C2 RF-feasible contact windows, the C3
atmospheric RF propagation integration, and the C4 modem layer. C0: the frozen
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

Consumers: C2, C3, and C4 are now landed — `LinkClosureConstraint` consumes
`margin_db` through the frozen switching function (atmosphere-aware since
C3), the contact series consumes the topocentric az/el/range (+ rates)
single home in `environment/frames/topocentric.rs` (documented in
[environment.md](environment.md)) and the constants in
`comms/link/units.rs`, and the modem layer consumes `breakdown.cn0_dbhz`
(read-only). Next: C5 crosslinks arrive as a new `LinkDirection` variant
(compile-break by design); C6 integrates the `achieved_info_rate_bps`
column into the frozen throughput integral (rate × (1 − FER) over
scheduled ∩ closed intervals); C9 attitude-driven off-boresight angles
inject through the same `LinkSample` seam (the IdealPointing zero angles
are the remaining C9 placeholder — UNCHANGED by C4) without touching the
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

## Native Core

### Source Files

- `native/core/src/comms/link/units.rs` — dB math and link-budget unit
  constants (single home)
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
- `native/core/src/mission/comms.rs` — spacecraft RF hardware spec home
  (`AntennaSpec`, `TransmitterSpec`, `ReceiverSpec`, `CommsSubsystem`) and
  the shared RF-chain cross-validation
- `native/core/src/mission/spacecraft.rs` — `Spacecraft.comms` field +
  `with_comms` builder (documented in [spacecraft.md](spacecraft.md))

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
| `CommsSubsystem` | `native/core/src/mission/comms.rs:357` | Spacecraft communications subsystem: antennas + transmit/receive chains referencing them by name; carried by `Spacecraft.comms` |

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
| `LinkAnalysisService::compute` | `native/core/src/comms/link/service.rs:631` | Validate the request, resolve the direction-appropriate ends, build the budget AND the `rf_propagation` model once (C3: `build_rf_propagation`), resolve the modem ladder/policy once (C4: `ModemSeriesState`, when `request.modem` is present), then evaluate at every instant of the deterministic grid `t_i = start + i·step` (end included only when exactly on the grid) with the per-sample atmospheric term `rf_model.attenuation_db(budget frequency, sample elevation)`, the C4 Doppler columns (shift from the projected range rate; rate through the shared `sample_range_acceleration` single home), and the C4 modem columns (the modem layer only READS `breakdown.cn0_dbhz`); station topocentric frame precomputed, per-epoch body-fixed rotation via the SPICE backend; wrapped in `run_observed("comms.link_budget", …)`; errors propagate loudly (the +inf fail-safe is for constraints only); fully deterministic — bit-identical replay is a test invariant |
| `LinkBudgetSeries::closed_sample_count` | `native/core/src/comms/link/service.rs:616` | Samples with `margin_db >= 0.0` AND at/above the station mask (link closed at the default zero threshold) |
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
| `CommsSubsystem::new` | `native/core/src/mission/comms.rs:365` | Empty subsystem (valid; populate via builders) |
| `CommsSubsystem::with_antennas` / `with_transmitters` / `with_receivers` | `native/core/src/mission/comms.rs:370` / `:377` / `:384` | Consuming builders replacing each list; re-validate the whole chain |
| `CommsSubsystem::validate` | `native/core/src/mission/comms.rs:392` | Full RF-chain validation (elements, unique names, antenna cross-references); called by `Spacecraft::validate` |
| `CommsSubsystem` getters | `native/core/src/mission/comms.rs:397`-`:424` | `antennas`, `transmitters`, `receivers` + `antenna`/`transmitter`/`receiver` name lookups |
| `Spacecraft::with_comms` | `native/core/src/mission/spacecraft.rs:458` | Builder: attach `CommsSubsystem`; revalidates the spacecraft |
| `Spacecraft::comms` | `native/core/src/mission/spacecraft.rs:497` | Getter: `Option<&CommsSubsystem>`; `None` when no comms subsystem is configured |

### Internal API (crate-private)

| Item | Location | Description |
|------|----------|-------------|
| `validate_rf_chain` | `native/core/src/mission/comms.rs:290` | Shared RF-chain rules (single home): every element valid, names unique within each list, every transmitter/receiver antenna reference resolvable; used by both `CommsSubsystem` and `GroundTerminalSpec` |
| `resolve_link_ends` | `native/core/src/comms/link/service.rs:171` | `pub(crate)` since C2. Direction-based end resolution (FROZEN convention): downlink resolves the transmitter in the spacecraft subsystem and the receiver in the terminal, uplink the reverse; antennas re-resolved defensively from the SAME end as their owning element; shared by request validation, `LinkAnalysisService::compute`, and — the C2 single-home reuse — `comms/contacts.rs` (never duplicated) |
| `sample_count` | `native/core/src/comms/link/service.rs:280` | `pub(crate)` since C2. Grid size `floor((end − start)/step) + 1` computed in f64 so pathological span/step pairs cannot overflow `usize`; reused by `comms/contacts.rs` so the contact series shares the C1 deterministic grid-snap logic (single home) |
| `TRAJECTORY_CONTAINMENT_TOL_S` | `native/core/src/comms/link/service.rs:80` | 1e-6 s slack on the time-span containment check (absorbs f64 epoch-offset rounding without admitting genuinely out-of-range spans) |
| `sample_range_acceleration` | `native/core/src/comms/link/service.rs:319` | `pub(crate)`, C4. The single home for the series Doppler-rate geometry: analytic range acceleration of one sample — station J2000 state through the inverse body-fixed transform (velocity = the transport term), station acceleration `omega × v_st` via `rotation_vector_j2000` (uniform rotation), spacecraft two-body `−mu·r/‖r‖³` (`mu = 0.0` = force-free) — fed to `range_acceleration_km_s2`; imported by `comms/contacts.rs` (never duplicated) |
| `ModemSeriesState` | `native/core/src/comms/link/service.rs:369` | `pub(crate)`, C4. The single home for the modem-column math threaded through a sample loop: the resolved ladder, the pure policy, and the caller-owned `current_index` (`new` `:383` resolves the config once per series; `step` `:406` feeds the CURRENT rung's margin `(cn0 − db(Rs·eff)) − required` to the policy, applies the returned index to THIS sample, and computes `achieved = Rs·eff·(1 − FER)` from `ber_for_modcod` + `frame_error_rate`); the ACM state evolves over ALL samples including below-mask ones (documented v1 simplification); imported by `comms/contacts.rs` |
| `ModemConfig::resolve` | `native/core/src/comms/modem/config.rs:101` | `pub(crate)`, C4. Resolve the ladder against the embedded table and build the ACM policy — the pair both series loops thread per sample; re-validates defensively (single validation source) |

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
  (`native/core/src/mission/comms.rs:290`)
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
  (`native/config/src/operations/comms.rs:367` / `:383`)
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
  epochs would otherwise be silently clamped (`service.rs:492`); (7)
  geometry guard — the trajectory frame origin must be the station's
  parent body and the units dimensional km, or the topocentric differencing
  would produce silently wrong rows (`service.rs:507`); (8) sample count at
  most `MAX_LINK_BUDGET_SAMPLES` (`service.rs:537`)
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
  (`native/core/src/comms/link/service.rs:442`), `ContactService`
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
  the layering rules): input DTOs `native/config/src/dto/comms.rs:26`
  (`CommsLinkBudgetDto` + nested terminal/subsystem/link DTOs, degrees at
  the JSON boundary); handlers `native/config/src/operations/comms.rs`
  (`run_comms_link_budget` `:936`, module `run`/`validate`/`example`
  `:1158`/`:1179`/`:1296`, NDJSON row mirror `LinkBudgetRowDto` `:629`,
  module-local `require_full_backend` `:80`); catalog entry
  `native/config/src/registry.rs:405` (`needs_spice: true`,
  `implemented: true`, schema of `CommsLinkBudgetDto`); CLI subcommand
  `leibniz comms link-budget` `native/cli/src/main.rs:95` (dispatch
  `:272`, `comms-{sub}` mapping); `roundtrip_examples.rs` auto-covers the
  example envelope
- Transport surface for `comms-contacts` (C2): input DTO `CommsContactsDto`
  `native/config/src/dto/comms.rs:382` (multi-terminal: shared propagation,
  spacecraft chain, link selection, closure threshold defaulting to 0.0,
  and `extra_constraints` reusing `AccessConstraintDto`); handlers
  `native/config/src/operations/comms.rs` (`run_comms_contacts` `:1013`,
  per-terminal end resolution `validate_contact_link_ends` `:450`, NDJSON
  row mirrors `ContactRowDto` `:769` / `ContactSampleRowDto` `:798` with a
  `kind` discriminator, output shaping `build_comms_contacts_output`
  `:875`, example `:1313`); catalog `OperationInfo` entry
  `native/config/src/registry.rs:417` (`needs_spice: true`,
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
  `native/config/src/dto/comms.rs:338` (`free_space_only` /
  `itu_analytic` with serde defaults water 7.5 g/m³, rain 0.0 mm/h,
  exceedance 0.01 %, height 4.0 km, circular; `RainPolarizationDto`
  `:314`); optional field on `CommsLinkBudgetDto` `:38` and
  `CommsContactsDto` `:395` (absent = `FreeSpaceOnly`, the C1/C2
  behavior); lowering `rf_propagation_into_core`
  `native/config/src/operations/comms.rs:274` and
  `rain_polarization_into_core` `:258`; validate-time check
  `validate_rf_propagation` `:299` anchoring core messages at
  `/spec/rf_propagation`; both canonical examples carry a block
  (`itu_analytic` on `comms-link-budget`, `free_space_only` on
  `comms-contacts`), auto-covered by `roundtrip_examples.rs`
- Transport surface for the C4 modem/Doppler blocks: DTOs `ModemDto`
  `native/config/src/dto/comms.rs:69`, `AcmDto` `:86` (internally tagged
  `fixed_mod_cod` / `threshold_hysteresis`), `TrackingLimitsDto` `:112`;
  optional fields `modem`/`central_mu_km3_s2` on `CommsLinkBudgetDto`
  `:43`/`:50` and on `CommsContactsDto` `:400`/`:407` plus
  `tracking_limits` `:413` (contacts only); lowering `modem_into_core`
  `native/config/src/operations/comms.rs:325` and
  `tracking_limits_into_core` `:353` (the CORE `ModemConfig::validate` /
  `TrackingLimits::validate` are the single numeric sources; errors at
  `/spec/modem` and `/spec/tracking_limits`); central-mu resolution
  `validate_explicit_central_mu` `:367` / `resolve_central_mu` `:383`
  with the FROZEN precedence explicit-then-registry-then-0.0; row columns
  `range_rate_km_s`/`doppler_hz`/`doppler_rate_hz_s`/`selected_modcod`/
  `achieved_info_rate_bps` on `LinkBudgetRowDto` `:639`-`:651` and
  `doppler_rate_hz_s`/`selected_modcod`/`achieved_info_rate_bps` on
  `ContactSampleRowDto` `:818`-`:824` (the two modem columns serialize as
  EXPLICIT nulls when the modem block is absent — no
  `skip_serializing_if`; self-describing rows, a deliberate contrast with
  `max_elevation_rad`); top-level flags `modem_enabled`
  (`comms-link-budget` and `comms-contacts`) and
  `tracking_limits_enabled` (`comms-contacts`); per-terminal
  `DopplerTrackableConstraint` wiring inside `run_comms_contacts`
  `:1013` (one constraint per terminal at that terminal's resolved
  transmitting carrier, appended after the shared extra constraints);
  both extended examples auto-covered by `roundtrip_examples.rs`
- C5/C6/C9 seams: C4 is LANDED — Doppler rate, receiver tracking limits,
  MODCOD/BER/FER, and ACM all live in the frozen `comms/modem/` home,
  with `DopplerTrackableConstraint` in `comms/constraints/doppler.rs`;
  C5 crosslinks arrive as a new `LinkDirection` variant (compile-break by
  design); C6 will integrate the `achieved_info_rate_bps` column into the
  frozen throughput integral (rate × (1 − FER) over scheduled ∩ closed
  intervals); C3 atmospheric losses are LANDED — the `environment/rf`
  model supplies `atmospheric_db` per instant in
  `LinkClosureConstraint::g`, the C1 series, and the contact series — and
  C9 attitude-driven off-boresight angles inject through the same
  `LinkSample` seam (the IdealPointing zero angles are the remaining C9
  evaluation placeholder — the C9 attitude seam is UNCHANGED by C4); C9
  closed-loop station tracking additionally waits on the ADCS
  `GuidanceContext` environment extension — [adcs.md](adcs.md)
- Validation coverage: `validation/VALIDATION_MATRIX.md`, sections
  "Comms Foundations (C0) Native Cases",
  "Static Link Budget (C1) Native Cases",
  "RF-Feasible Contact Windows (C2) Native Cases",
  "Atmospheric RF Propagation (C3) Native Cases", and
  "Modem Layer (C4) Native Cases";
  `native/core/tests/comms_foundations_c0.rs`,
  `native/core/tests/comms_link_budget_c1.rs`,
  `native/core/tests/comms_contacts_c2.rs`,
  `native/core/tests/comms_rf_atmosphere_c3.rs`,
  `native/core/tests/comms_modem_c4.rs`
