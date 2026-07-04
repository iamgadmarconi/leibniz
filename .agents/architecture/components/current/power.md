# Power — Current State

## Overview

The power component (C7) is the first spacecraft power subsystem model
in Leibniz: validated power hardware specs (`mission/power.rs` — the
single power-spec home promised by the comms program freeze), the
deterministic power-evaluation math for the comms data-flow march
(`comms/simulation/power.rs`: solar input through the inverse-square
irradiance at the spacecraft-to-sun range and the frozen
`environment/eclipse` cylindrical shadow, battery energy integration
with charge/discharge efficiencies, and the transmit power gate), and
the optional power extension of the C6 data-flow layer — the
power-gated `DataFlowSim` march (`comms/simulation/flow.rs`), the
power-aware `CommsSimulationService` (`comms/simulation/service.rs`,
which precomputes the per-sample solar-input series from the request
trajectory and the SPICE-backed sun state), and the OPTIONAL power
group of the `CommsTelemetry` contract
(`analysis/comms/telemetry.rs`: five channels plus grid-quantized
`TransmitGateEvent` records). `Spacecraft` gains the sibling
`power: Option<PowerSubsystem>` field with the `with_power` immutable
revalidating builder (the `with_comms` pattern). Transport: the
`simulate-comms` operation gains the optional `power` block (absent
means ungated — the exact C6 behavior, regression-locked), four
optional power columns on `step` rows, and the always-present
`transmit_gate_event_count` / `transmit_gate_events` summary keys (see
Cross-References). Everything under `native/core` is domain code: no
serde, no PyO3, no bindings.

v1 scope (FROZEN, documented deferrals): power gates GROUND DOWNLINK
contact sources only (relay-fed power gating matches the C5
no-modem-on-relay precedent); the eclipse model is the CYLINDRICAL
binary shadow (conical is a documented future extension); the battery
starts FULL (no start-state configuration); array pointing is ideal
sun-tracking or a body-fixed LVLH normal (attitude-driven incidence is
a C9 seam); the `CommsSimulationRequest` carries the `PowerSubsystem`
directly (the `Spacecraft.power` field is the spec home seam — no
standalone power operation exists).

Consumers: the C6 data-flow march consumes `PowerFlowInput` (battery,
scalar loads, per-sample solar series) to gate the transmit side;
`analysis/comms` consumes the resulting telemetry power group
([comms-analysis.md](comms-analysis.md)); the C10 python surface is
LANDED — bindings power classes, python dataclasses, the power channels
on `CommsSimulationResult`, and the golden simulate baseline (see
"Python Surface (C10)" below).

## FROZEN Conventions

These conventions are frozen at C7; violations are defects.

- **Units**: power W, energy Wh, collecting areas m²; efficiencies and
  the depth-of-discharge limit are dimensionless fractions in the
  half-open interval `(0, 1]` (exactly `1.0` accepted, `0.0` rejected).
  Time is TDB `et` seconds past J2000 at the simulation boundary;
  positions central-body-centered inertial J2000 km (the SRP
  convention). `SECONDS_PER_HOUR = 3600.0`
  (`comms/simulation/power.rs`) is the single named seconds-to-hours
  conversion for Wh math.
- **Solar constant single home**: `SOLAR_CONSTANT_W_M2 = 1361.0` W/m²
  (total solar irradiance at 1 au) in `comms/simulation/power.rs` —
  every consumer references the const, never the literal.
- **Inverse-square irradiance single home**: `solar_irradiance_w_m2(d)
  = SOLAR_CONSTANT_W_M2 · (AU_KM · AU_KM) / (d · d)` (that exact op
  order, bit-frozen) in `comms/simulation/power.rs`, with `d` the
  spacecraft-to-sun range km — the house sun-flux convention shared
  with the SRP force (`dynamics/dynamics/perturbations/srp.rs`) and SRP
  torque (`dynamics/attitude/torques/srp.rs`) models, referencing the
  shared `AU_KM` home (never a second au literal).
- **Solar-input factor order (bit-frozen)**: `solar_input_w =
  solar_irradiance_w_m2(d) · area_m2 · cell_efficiency · incidence ·
  shadow_fraction`, in exactly that operation order (tests replay it
  bit-identically). Incidence: `SunTracking` is exactly `1.0` (darkness
  enters only through the shadow factor); `BodyFixedLvlh` rotates the
  LVLH-frame array normal into inertial axes through the frozen M4 RSW
  triad (x radial, y along-track, z orbit-normal) and dots it with the
  spacecraft-to-sun unit vector, clamped at `0.0` from below.
- **Cylindrical v1 eclipse**: the shadow factor is the CYLINDRICAL
  binary lit/dark fraction reused VERBATIM from `environment/eclipse`
  (`cylindrical_shadow_fraction` — bit-frozen; never re-derive or
  reorder shadow math). The conical model is a documented future
  extension.
- **Fail-soft solar evaluation**: `solar_input_w` never panics and
  never returns NaN — it returns exactly `0.0` W on non-finite input
  components, a degenerate spacecraft-to-sun range, or (for
  `BodyFixedLvlh`) degenerate orbit geometry, guarded BEFORE
  `rsw_basis_from_rv` could silently fabricate an identity triad (the
  `adcs/guidance/modes.rs` guard-first idiom).
- **DoD floor single home**: `floor_wh = capacity_wh · (1 −
  depth_of_discharge_limit)` lives ONLY in `BatterySpec::floor_wh` —
  consumers call the getter and never re-derive the formula. A limit of
  exactly `1.0` means the whole capacity is usable (floor exactly
  `0.0`).
- **Battery integration (frozen formula and op order)**: the battery
  integrates `(input − loads)`: `energy_wh = net_power_w · step_s /
  SECONDS_PER_HOUR`; charging (`net_power_w >= 0.0`) stores
  `energy_wh · charge_efficiency`, discharging costs
  `energy_wh / discharge_efficiency` (the battery delivers MORE than
  the load energy).
- **Clamp by construction**: the battery state is clamped with the
  direct min/max ASSIGNMENT form `min(max(state + delta, floor_wh),
  capacity_wh)`, so it lies within the closed interval
  `[floor_wh, capacity_wh]` EXACTLY for every (including non-dyadic)
  bound — never compute a clamp by subtraction, whose rounding can land
  an ulp outside a non-dyadic bound (the C6 drop-new-clamp lesson).
- **Start-full battery**: the battery starts at `capacity_wh` at march
  start — the frozen v1 convention (no start-state configuration).
- **Transmit gate rule (frozen, with strictness)**: evaluated at step
  start and held across the whole step (ZOH); transmitting is allowed
  iff the battery is STRICTLY above the DoD floor (at exactly the floor
  the gate is OFF — the battery must recharge above the floor first)
  AND the projected UNclamped with-transmit battery state at step end
  does not breach the floor (at-least comparison: landing exactly ON
  the floor is allowed). A gated step suppresses the WHOLE step's drain
  (`scheduled_bps` becomes `0.0`); `transmit_gated[i] = true` means the
  link was closed and data was scheduled but power said no.
- **Power absent means ungated (regression-locked)**: with `power:
  None` the executed float operations of the march are BIT-IDENTICAL to
  the C6 march and the telemetry power group stays empty — the exact C6
  behavior. The transport mirrors this: the canonical `simulate-comms`
  example carries no `power` key and is byte-locked to the C6 shape.
- **Empty-Vec-means-absent telemetry group**: the five power fields of
  `CommsTelemetry` (`battery_wh`, `solar_input_w`, `load_w`,
  `transmit_gated`, `transmit_gate_events`) form ONE optional group
  following the `AdcsTelemetryView` convention — the group counts as
  present when ANY field is non-empty, and then the four per-sample
  channels must ALL be parallel to `times_s` (this amends the C6
  every-channel-required statement; see
  [comms-analysis.md](comms-analysis.md)).
- **Gate events**: gated-off intervals are recorded as grid-quantized
  maximal runs of gated samples — `TransmitGateEvent {start_et_s,
  end_et_s}` with both epochs on the sample grid (a single-sample run
  has `start_et_s == end_et_s`); events are disjoint and ordered.
- **Determinism**: no RNG anywhere in power evaluation, the gated
  march, or the service — bit-identical replay of every f64 channel,
  gate flag, event epoch, window epoch, and summary field is a test
  invariant (`to_bits` tolerance 0).
- **Single homes**: power hardware specs in `mission/power.rs`; power
  evaluation math (solar input, battery steps, the gate rule) in
  `comms/simulation/power.rs`; eclipse geometry in
  `environment/eclipse`; the LVLH triad in the frozen
  `rsw_basis_from_rv` home. Specs are pure validated configuration data
  — no dynamics in `mission/power.rs`.

## Native Core

### Source Files

- `native/core/src/mission/power.rs` — the spacecraft power hardware
  spec single home: `SolarArrayPointing`, `SolarArraySpec`,
  `BatterySpec` (the `floor_wh` DoD-floor home), `LoadSpec`,
  `PowerSubsystem`; pure validated configuration data (style follows
  `mission/attitude.rs` / `mission/comms.rs`)
- `native/core/src/comms/simulation/power.rs` — the power evaluation
  home for the data-flow march: `SOLAR_CONSTANT_W_M2`,
  `solar_irradiance_w_m2`, `SECONDS_PER_HOUR`, `PowerFlowInput`,
  `solar_input_w`, `battery_delta_wh`, `battery_step_wh`,
  `transmit_gate_allows`
- `native/core/src/comms/simulation/flow.rs` — the C6 march extended
  with the optional power gate: `DataFlowInput.power`, the three
  optional power output channels of `DataFlowOutput`, the frozen
  power-gated step order inside `DataFlowSim::run`
- `native/core/src/comms/simulation/service.rs` — the power-aware
  application service: `CommsSimulationRequest.power`, the (f1)–(f4)
  power validation rules, the solar-series precompute, the
  `PowerFlowInput` bridge, and the telemetry power-group assembly
- `native/core/src/analysis/comms/telemetry.rs` — the telemetry power
  group: `TransmitGateEvent` (+ `from_flags`), the five optional power
  fields of `CommsTelemetry`, and their shape-validation rules
- `native/core/src/mission/spacecraft.rs` — `Spacecraft.power` field +
  `with_power` builder + `power()` accessor (documented in
  [spacecraft.md](spacecraft.md))

### Public Types

| Type | Location | Description |
|------|----------|-------------|
| `SolarArrayPointing` | `native/core/src/mission/power.rs:41` | Closed pointing-model enum (pure configuration data — the incidence math lives in `comms/simulation/power.rs`, not here): `SunTracking` (incidence exactly 1.0 whenever sunlit) and `BodyFixedLvlh {normal_lvlh}` (array normal fixed on the frozen M4 RSW LVLH axes; unit within 1e-9) |
| `SolarArraySpec` | `native/core/src/mission/power.rs:56` | Solar array: `area_m2` (finite, > 0), `cell_efficiency` (finite fraction in `(0, 1]`), `pointing`; private fields, validating constructor |
| `BatterySpec` | `native/core/src/mission/power.rs:114` | Battery: `capacity_wh` (finite, > 0), `depth_of_discharge_limit` / `charge_efficiency` / `discharge_efficiency` (finite fractions in `(0, 1]`); private fields, validating constructor; carries the DoD-floor single home `floor_wh` |
| `LoadSpec` | `native/core/src/mission/power.rs:194` | Electrical loads: constant `base_load_w` (finite, ≥ 0) plus named per-transmitter `transmit_loads_w` entries (non-empty unique names, finite ≥ 0 loads — zero allowed); private fields, validating constructor |
| `PowerSubsystem` | `native/core/src/mission/power.rs:253` | Spacecraft power subsystem: solar array + battery + loads; validation cascades to every component; carried by `Spacecraft.power` and by `CommsSimulationRequest.power` |
| `SOLAR_CONSTANT_W_M2` | `native/core/src/comms/simulation/power.rs:31` | Total solar irradiance at 1 au: `1361.0` W/m² — the single named home; every consumer references the const, never the literal |
| `solar_irradiance_w_m2` | `native/core/src/comms/simulation/power.rs:45` | Inverse-square irradiance at a spacecraft-to-sun range, W/m²: `SOLAR_CONSTANT_W_M2 · (AU_KM · AU_KM) / (d · d)` (bit-frozen op order; the SRP models' shared `AU_KM` home); pure math helper — callers guard the range |
| `SECONDS_PER_HOUR` | `native/core/src/comms/simulation/power.rs:50` | `3600.0` — the single named seconds-to-hours conversion for Wh math |
| `PowerFlowInput` | `native/core/src/comms/simulation/power.rs:56` | Borrowed power-model input to one data-flow march: `battery: &BatterySpec`, scalar `base_load_w` / `transmit_load_w` (W), and the per-sample `solar_input_w: &[f64]` series parallel to the march grid; re-exported at `comms::` and `comms::simulation::` |
| `DataFlowInput.power` | `native/core/src/comms/simulation/flow.rs:68` | NEW (C7). `Option<PowerFlowInput>` on the march input — `None` means ungated, the exact C6 behavior (regression-locked bit-identical float ops) |
| `DataFlowOutput.battery_wh` / `.load_w` / `.transmit_gated` | `native/core/src/comms/simulation/flow.rs:94` / `:97` / `:101` | NEW (C7). The OPTIONAL march power group (empty when the run had no power input): battery energy at each sample (Wh, state-at-sample before the step, mirroring `fill_bits`), total electrical load at each sample (W; the final sample records the base load, ungated — no step follows it), and the per-sample gate-blocked flag |
| `CommsSimulationRequest.power` | `native/core/src/comms/simulation/service.rs:150` | NEW (C7). `Option<PowerSubsystem>` gating the transmit (drain) side; v1 gates ground downlink sources only; `None` means ungated (C6, regression-locked) |
| `TransmitGateEvent` | `native/core/src/analysis/comms/telemetry.rs:87` | One grid-quantized maximal run of power-gated samples: `start_et_s` / `end_et_s`, absolute TDB `et` seconds (a single-sample run has `start_et_s == end_et_s`); `Copy`, `PartialEq`; lives in the analysis layer (the comms domain fills it) |
| `CommsTelemetry` power group | `native/core/src/analysis/comms/telemetry.rs:169`-`:181` | NEW (C7). The OPTIONAL five-field power group (empty-Vec-means-absent): `battery_wh` (Wh), `solar_input_w` (W), `load_w` (W), `transmit_gated` (flags), `transmit_gate_events` (grid-quantized maximal runs) — see [comms-analysis.md](comms-analysis.md) for the full telemetry contract |

### Public API

| Function / Method | Location | Description |
|--------------------|----------|-------------|
| `SolarArraySpec::new` / `validate` | `native/core/src/mission/power.rs:64` / `:83` | Construct/validate the array (area finite > 0; efficiency finite in `(0, 1]`; a `BodyFixedLvlh` normal must be a finite non-zero unit vector within 1e-9) |
| `SolarArraySpec` getters | `native/core/src/mission/power.rs:96`-`:107` | `area_m2`, `cell_efficiency`, `pointing` |
| `BatterySpec::new` / `validate` | `native/core/src/mission/power.rs:123` / `:145` | Construct/validate the battery (capacity finite > 0; DoD limit and both efficiencies finite fractions in `(0, 1]` — exactly `1.0` accepted) |
| `BatterySpec` getters | `native/core/src/mission/power.rs:160`-`:177` | `capacity_wh`, `depth_of_discharge_limit`, `charge_efficiency`, `discharge_efficiency` |
| `BatterySpec::floor_wh` | `native/core/src/mission/power.rs:186` | The DoD-floor SINGLE HOME: `floor_wh = capacity_wh · (1 − depth_of_discharge_limit)` — consumers (`comms/simulation/power.rs`) call this getter and never re-derive the formula; a limit of exactly `1.0` gives floor exactly `0.0` |
| `LoadSpec::new` / `validate` | `native/core/src/mission/power.rs:201` / `:216` | Construct/validate the loads (base finite ≥ 0; every transmit load a non-empty transmitter name with a finite ≥ 0 load; duplicate names rejected — the `CommsSubsystem` duplicate-name rule) |
| `LoadSpec` getters | `native/core/src/mission/power.rs:233` / `:238` | `base_load_w`, `transmit_loads_w` |
| `LoadSpec::transmit_load_w` | `native/core/src/mission/power.rs:243` | By-name transmit-load lookup returning `Option<f64>` — the key the service resolves against the ground link's transmitter |
| `PowerSubsystem::new` / `validate` | `native/core/src/mission/power.rs:261` / `:276` | Construct/validate the subsystem (the cascade of the three component validates) |
| `PowerSubsystem` getters | `native/core/src/mission/power.rs:284`-`:295` | `solar_array`, `battery`, `loads` |
| `Spacecraft::with_power` | `native/core/src/mission/spacecraft.rs:466` | Builder: attach a `PowerSubsystem`; revalidates the whole spacecraft aggregate (the `with_comms` pattern) |
| `Spacecraft::power` | `native/core/src/mission/spacecraft.rs:512` | Getter: `Option<&PowerSubsystem>`; `None` when no power subsystem is configured (power stays optional — the C6 regression) |
| `solar_input_w` | `native/core/src/comms/simulation/power.rs:95` | Solar power collected at one sample, W: the FROZEN factor order `solar_irradiance_w_m2(d) · area · cell_efficiency · incidence · nu` (the inverse-square irradiance at the spacecraft-to-sun range `d`) with `nu` from the frozen `environment/eclipse` `cylindrical_shadow_fraction` (never re-derived); incidence 1.0 for `SunTracking`, the M4 RSW-rotated clamped dot product for `BodyFixedLvlh`; fail-soft `0.0` W on non-finite input, degenerate sun range (≤ 1e-12 km), or degenerate orbit geometry (guard-first, before `rsw_basis_from_rv` could return identity); never panics, never NaN |
| `battery_delta_wh` | `native/core/src/comms/simulation/power.rs:169` | Battery energy change over one step, Wh (FROZEN formula and op order): `energy_wh = net_power_w · step_s / SECONDS_PER_HOUR`; charging (`net >= 0.0`) yields `energy_wh · charge_efficiency`, discharging `energy_wh / discharge_efficiency`; UNclamped — `battery_step_wh` applies the clamp |
| `battery_step_wh` | `native/core/src/comms/simulation/power.rs:187` | Battery energy after one step, Wh: the delta applied then clamped with the direct min/max ASSIGNMENT form `min(max(state + delta, floor_wh), capacity_wh)` — within `[floor_wh, capacity_wh]` EXACTLY by construction for every (including non-dyadic) bound |
| `transmit_gate_allows` | `native/core/src/comms/simulation/power.rs:220` | The FROZEN gate rule, evaluated at step start (ZOH): allowed iff `battery_wh` STRICTLY above `floor_wh()` AND the projected UNclamped with-transmit state at step end is at least `floor_wh()`; condition (2) is algebraically "solar plus deliverable battery headroom covers the total load over the step" |
| `DataFlowSim::run` (power extension) | `native/core/src/comms/simulation/flow.rs:199` | The C6 march plus the FROZEN power step order when `power` is `Some`: state-at-sample pushes `battery_wh` before any update; the final sample records the base load ungated; per step — (b) `want_transmit = scheduled_bps > 0.0`, (c) `transmit_gate_allows` on the step-start state, (d) a gated step zeroes the WHOLE step's `scheduled_bps`, (e) `transmit_gated[i] = want_transmit && !allowed`, (f) the unchanged C6 drain path, (g) `load_w = base + transmit while transmitting`, (h) `battery_step_wh` update with a loud per-sample overflow guard. With `power: None` the executed float ops are BIT-IDENTICAL to C6 and the power channels stay empty |
| `CommsSimulationRequest::validate` (power rules) | `native/core/src/comms/simulation/service.rs:271`-`:312` | Rules (f1)–(f4) — see Validation Rules |
| `CommsSimulationService::simulate` (power steps) | `native/core/src/comms/simulation/service.rs:455` | Step (2c): with `power: Some`, precompute the per-sample solar series on the sim grid `t_i = start + i·dt` BEFORE the source moves into the engine — spacecraft states through `StateProvider::state_at` on the request trajectory, the sun state through the SPICE-backed `CelestialBody::state_at` relative to the trajectory frame's central body (both looked up ONCE from `ctx.bodies()`), `solar_input_w` with the central body as the occulting body (cylindrical, the frozen v1 model); the trajectory frame origin must be `FrameOrigin::CentralBody` and both body lookups must resolve, else a loud validation error. Step (6): the march runs with a `PowerFlowInput` built from the subsystem battery, base load, the transmitter's transmit load, and the precomputed solar series. Step (7): the five telemetry power fields fill from the march plus `TransmitGateEvent::from_flags`; empty otherwise (C6-identical) |
| `TransmitGateEvent::from_flags` | `native/core/src/analysis/comms/telemetry.rs:105` | Collapse per-sample gate flags into grid-quantized maximal runs (one event per run of consecutive `true` flags, epochs = the run's first/last sample times); deterministic, never panics — mismatched slice lengths truncate to the shorter (a defensive convention, not a supported shape) |
| `CommsTelemetry::validate` (power group) | `native/core/src/analysis/comms/telemetry.rs:293`-`:347` | The OPTIONAL power-group shape rules — see Validation Rules |

### Internal API (crate-private)

| Item | Location | Description |
|------|----------|-------------|
| `validate_fraction_in_unit_interval` | `native/core/src/mission/power.rs:27` | Module-private shared rule: a dimensionless fraction must be finite, strictly above `0.0`, and at most `1.0` (boundary `1.0` accepted) — used by the efficiency and DoD-limit windows |
| `PowerPrecompute` | `native/core/src/comms/simulation/service.rs:482` | Function-local (inside `simulate`): the precomputed per-sample solar series plus the resolved transmit load, built at step (2c) before the source moves into the engine and consumed by the march bridge at step (6) and the telemetry assembly at step (7) |

## Validation Rules

- `SolarArraySpec` (`native/core/src/mission/power.rs:83`): `area_m2`
  finite and strictly positive; `cell_efficiency` finite, > 0, ≤ 1
  (exactly 1.0 accepted); a `BodyFixedLvlh` `normal_lvlh` must be a
  finite non-zero unit vector within 1e-9 (the shared
  `mission/attitude.rs` `validate_unit_vector` helper) — every
  rejection names the field and bound
- `BatterySpec` (`native/core/src/mission/power.rs:145`): `capacity_wh`
  finite and strictly positive; `depth_of_discharge_limit`,
  `charge_efficiency`, and `discharge_efficiency` each finite, > 0,
  ≤ 1 (a limit of exactly 1.0 means the whole capacity is usable,
  floor exactly 0.0)
- `LoadSpec` (`native/core/src/mission/power.rs:216`): `base_load_w`
  finite and ≥ 0; every transmit load carries a non-empty transmitter
  name and a finite ≥ 0 load (zero allowed); duplicate transmitter
  names rejected naming the duplicate
- `PowerSubsystem` (`native/core/src/mission/power.rs:276`): the
  cascade of the three component validates; `Spacecraft::with_power`
  re-runs the whole-aggregate validation
  (`native/core/src/mission/spacecraft.rs:466`)
- `DataFlowSim::run` power input rules
  (`native/core/src/comms/simulation/flow.rs:233`-`:262`): when `power`
  is `Some(p)` — `p.battery` re-validated (defense in depth: an invalid
  spec is unconstructible through its public API); `p.base_load_w` and
  `p.transmit_load_w` finite and ≥ 0; `p.solar_input_w` length equal to
  the march sample count; every solar entry finite and ≥ 0 (rejections
  name the index); additionally a battery update whose unclamped
  intermediate overflows f64 rejects loudly naming the sample
  (`flow.rs:393`) instead of poisoning the channels
- `CommsSimulationRequest` power rules (f1)–(f4), in check order
  (`native/core/src/comms/simulation/service.rs:271`-`:312`): (f1) the
  `PowerSubsystem` validates (defense in depth — unconstructible
  invalid through its public API, the recorder rule (c) precedent);
  (f2) the source must be `ContactSource::Ground` — power gating v1
  supports ground downlink sources only (relay-fed power gating is a
  documented deferral matching the C5 no-modem-on-relay precedent);
  (f3) the ground link's `direction` must be `LinkDirection::Downlink`
  (the spacecraft transmits; an uplink-driven power gate is meaningless
  in v1); (f4) the loads spec must carry a transmit-load entry keyed by
  the ground link's `transmitter` name
- Service solar-precompute resolution rules
  (`native/core/src/comms/simulation/service.rs:499`-`:518`): the
  trajectory frame origin must be `FrameOrigin::CentralBody`; the
  central body and `"sun"` must resolve in `ctx.bodies()`;
  provider/SPICE state failures propagate loudly
- `CommsTelemetry` power-group shape rules
  (`native/core/src/analysis/comms/telemetry.rs:293`-`:347`): the group
  counts as PRESENT when ANY of the five power fields is non-empty
  (nothing more is checked when absent); when present — `battery_wh`,
  `solar_input_w`, `load_w`, and `transmit_gated` must EACH have
  exactly `times_s.len()` entries; `battery_wh` / `solar_input_w` /
  `load_w` entries finite and ≥ 0; every `transmit_gate_events` entry
  finite with `start_et_s <= end_et_s`, inside the sampled span, and
  the events disjoint and ordered (`events[k].start_et_s` strictly
  above `events[k − 1].end_et_s`)
- `simulate-comms` transport power rules
  (`native/config/src/operations/comms.rs`): the optional `power` block
  lowers through the core validated constructors (`power_into_core`
  `:2131` — the Validated-lowering idiom, wildcard-free pointing
  match); component errors anchor at `/spec/power/solar_array`,
  `/spec/power/battery`, and `/spec/power/loads` with the core messages
  bubbled; the aggregate anchors at `/spec/power`; `validate` runs the
  Context-free mirror of core rule (f4) — the gated link transmitter
  must carry a named transmit load, rejected at `/spec/power/loads`
  naming the transmitter (`:2504`); `deny_unknown_fields` holds inside
  the block (a stray key is a parse error at `/spec`)

## Python Surface (C10)

The C10 user surface exposes the power specs and the power telemetry to
python with NO changes to any core power code (every constructor
delegates validation to the core spec constructors; `LeibnizError` maps
through `to_py_err`). Full surface documentation lives in
[comms.md](comms.md), section "Transport And User Surface (C10)"; the
power-specific rows are:

| Surface item | Location | Description |
|--------------|----------|-------------|
| `SolarArray` (bindings) | `native/bindings/src/types/comms/power.rs:22` | Staticmethod-only: `sun_tracking(area_m2, cell_efficiency)` and `body_fixed_lvlh(area_m2, cell_efficiency, normal_lvlh)` (the frozen M4 RSW LVLH triad) — wraps `SolarArraySpec` |
| `Battery` (bindings) | `native/bindings/src/types/comms/power.rs:64` | `(capacity_wh, depth_of_discharge_limit, charge_efficiency, discharge_efficiency)` — Wh plus fractions in `(0, 1]`; wraps `BatterySpec` (the `floor_wh` DoD-floor home stays core-side) |
| `Loads` (bindings) | `native/bindings/src/types/comms/power.rs:97` | `(base_load_w, transmit_loads=[])` — `(transmitter_name, watts)` pairs; wraps `LoadSpec` |
| `PowerSubsystem` (bindings) | `native/bindings/src/types/comms/power.rs:125` | `(solar_array, battery, loads)` — wraps the core `PowerSubsystem`; passed as the optional `power` keyword of `simulate_comms` (`native/bindings/src/modules/comms/compute.rs:298`) |
| Python dataclasses | `python/src/leibniz/api/comms/specs.py:653` / `:703` / `:730` / `:751` | `SolarArray`, `Battery`, `Loads`, `PowerSubsystem` — declarative mirrors with `to_native()` lowering, consumed by `CommsAnalyzer.simulate(power=...)` (`python/src/leibniz/api/comms/analyzer.py:174`) |
| `CommsSimulationResult` power channels | `native/bindings/src/types/comms/results.rs:837` | `battery_wh` (Wh), `solar_input_w` (W), `load_w` (W) as numpy float64 arrays, `transmit_gated` as a numpy bool array — each `None` when the run carried no power block, mirroring the frozen empty-Vec-means-absent telemetry convention; `transmit_gate_events` as `(start_et_s, end_et_s)` tuples (empty when absent or never gated) |

Locked by: the bindings empty-means-absent key test
`simulation_result_power_channels_none_when_absent`
(`cargo test -p native-python`), the python facade test
`test_power_channels_present_iff_power_passed`
(`python/tests/api/comms/test_simulation.py`), and the golden
simulate-comms case with a sun-tracking power subsystem — pinned
battery-channel values in `native/core/tests/comms_golden_c10.rs`
(1e-9 Wh at the pinned indices, both battery clamps exercised) and the
committed transport baseline
`validation/baselines/comms_c10_golden.json`
(`native/config/tests/comms_golden_c10.rs`). Example 14
(`examples/python/14_constellation_downlink.py`) demonstrates the
power-gated simulation end to end.

## Cross-References

- Comms data-flow layer (the C6 march, service, telemetry, and the
  `simulate-comms` operation this component extends):
  [comms.md](comms.md) — see its C7 FROZEN bullets and transport
  section
- Telemetry contract home (`CommsTelemetry` + metrics; the power group
  documented here rides that contract):
  [comms-analysis.md](comms-analysis.md)
- `Spacecraft` subsystem pattern (`power` as a sibling of
  `propulsion`/`payloads`/`attitude`/`comms`):
  [spacecraft.md](spacecraft.md)
- Eclipse geometry single home (bit-frozen, reused verbatim —
  `cylindrical_shadow_fraction` in
  `native/core/src/environment/eclipse/mod.rs`; the conical model is
  the documented future extension): [environment.md](environment.md)
- LVLH triad: the frozen M4 RSW basis (`rsw_basis_from_rv`,
  `pub(crate)` in `environment/frames`) — [adcs.md](adcs.md) /
  [attitude.md](attitude.md) for the frozen axes convention
- Transport surface for the `simulate-comms` power block: DTOs
  `PowerDto` `native/config/src/dto/comms.rs:788`, `SolarArrayDto`
  `:733`, `SolarArrayPointingDto` `:718` (internally tagged
  `sun_tracking` / `body_fixed_lvlh`), `BatteryDto` `:747`, `LoadsDto`
  `:775`, `TransmitLoadDto` `:763`, optional `power` field on
  `SimulateCommsDto` `:627` (serde default — absent means ungated);
  lowering `power_into_core`
  `native/config/src/operations/comms.rs:2123`; run wiring `:2446`;
  validate mirror `:2504`; `step` rows gain the four optional power
  columns (`SimulateCommsStepRowDto` `:2274`-`:2286`, present TOGETHER
  iff the telemetry power group is non-empty, each key omitted entirely
  otherwise — the C2 max-elevation precedent); the top-level summary
  always carries `transmit_gate_event_count` plus the
  `transmit_gate_events` array (`build_simulate_comms_output` `:2299`);
  the catalog entry, CLI subcommand, and canonical example are
  UNCHANGED (the example carries NO `power` key — byte-locked C6 shape,
  auto-covered by `roundtrip_examples.rs`)
- C9 seam: attitude-driven array incidence (the true-attitude
  refinement of `SolarArrayPointing`) remains a documented seam; C10 is
  LANDED — the python `api/comms/` surface, example 14, and the golden
  baselines carry power's python/binding surface (see "Python Surface
  (C10)" above and [comms.md](comms.md), "Transport And User Surface
  (C10)")
- Plan deferrals (power-related): relay-fed power gating (C5
  no-modem-on-relay precedent); the conical eclipse model; battery
  start-state configuration (starts FULL v1); a standalone power
  operation (none exists — power rides `simulate-comms`);
  `Spacecraft.power` consumption by the sim service (the request
  carries the subsystem directly in v1)
- Validation coverage: `validation/VALIDATION_MATRIX.md`, sections
  "Power Subsystem and Transmit Gating (C7) Native Cases" and
  "Comms User Surface and External Validation (C10) Native Cases";
  `native/core/tests/comms_power_c7.rs`,
  `native/core/tests/comms_golden_c10.rs` (the power-gated golden
  simulate case), `native/config/tests/comms_golden_c10.rs`,
  `python/tests/api/comms/test_simulation.py`
