# Comms — Current State

## Overview

The comms component provides the C0 communications foundations: the frozen
dB/unit-convention home (`comms/link/units.rs`), the closed antenna
gain-pattern enum (`comms/link/pattern.rs`), the ground-terminal composition
(`comms/network/terminal.rs`), and the spacecraft RF hardware spec home
(`mission/comms.rs`) attached to `Spacecraft` via `Spacecraft::with_comms`.
Everything here is native-core domain code: no serde, no PyO3, no bindings.

Consumers: the C1 link-budget chain reads Tx/Rx ends from `CommsSubsystem`
and `GroundTerminalSpec` and computes gains via `GainPattern::gain_dbi`; the
C2 `LinkClosureConstraint` and C4 Doppler consume the topocentric az/el/range
(+ rates) single home in `environment/frames/topocentric.rs` (documented in
[environment.md](environment.md)) and the constants in `comms/link/units.rs`.
`analysis/coverage/station.rs` delegates all ENU/elevation math to that
topocentric home (see [analysis.md](analysis.md)).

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

## Native Core

### Source Files

- `native/core/src/comms/link/units.rs` — dB math and link-budget unit
  constants (single home)
- `native/core/src/comms/link/pattern.rs` — `GainPattern` closed enum with
  the C0 gain formulas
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

## Cross-References

- Topocentric az/el/range (+ rates) single home:
  `native/core/src/environment/frames/topocentric.rs` —
  [environment.md](environment.md), section "Topocentric Frames Module (C0)"
- Coverage station delegation (no duplicate ENU math):
  `native/core/src/analysis/coverage/station.rs` — [analysis.md](analysis.md)
- `Spacecraft` subsystem pattern: [spacecraft.md](spacecraft.md)
- Quaternion single home: `native/core/src/math/numerics/quaternion.rs` —
  [attitude.md](attitude.md)
- Validation coverage: `validation/VALIDATION_MATRIX.md`, section
  "Comms Foundations (C0) Native Cases";
  `native/core/tests/comms_foundations_c0.rs`
