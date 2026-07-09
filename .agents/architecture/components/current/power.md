# Power — Current State

## Overview

Power is a standalone domain module `native/core/src/power/` (a sibling
of `comms/`), created in milestone P0 of the approved power master plan
(P0–P10). The architecture decision (frozen at P0): the power
simulation is an ANALYSIS-LAYER simulation — a post-hoc deterministic
march over a completed trajectory / `SimulationRun`, exactly like the
comms simulation. It is NOT a kernel component: sim-time FSW power
(load shedding driving ADCS/comms behavior inside one propagation) is
explicitly out of scope for the whole plan.

The plan promotes and extends the C7 power subsystem that shipped
inside comms: validated hardware specs (`mission/power.rs`), the
deterministic Wh energy-balance math (now `power/energy.rs` — moved in
P0), the power-gated comms data-flow march, the N4 per-node network
gating, and the optional power group of the comms telemetry contract.
Later milestones add electrical-fidelity component models (IV-curve
arrays, DET/PPT bus solve, equivalent-circuit battery), attitude-driven
incidence, composed load timelines, a standalone power service +
analysis layer, a transport/python surface, and mission-life
degradation — see the Milestone Map below.

Everything under `native/core` is domain code: no serde, no PyO3, no
bindings (those live in `native/config` and `native/bindings` only).

## Current State After P0

P0 extracted the power domain with ZERO behavior change; the three
bit-identity goldens (`native/core/tests/comms_power_c7.rs`,
`native/core/tests/comms_network_power_n4.rs`,
`native/core/tests/comms_golden_c10.rs`) pass byte-UNCHANGED as the
primary oracle.

### The energy-balance single home

`native/core/src/power/energy.rs` is the single home of the
`EnergyBalance` fidelity tier — the exact C7 math, moved verbatim from
`comms/simulation/power.rs` with signatures unchanged. Its EIGHT public
items, all re-exported at the `native_core::power` root
(`native/core/src/power/mod.rs`):

| Item | Description |
|------|-------------|
| `SOLAR_CONSTANT_W_M2` | `1361.0` W/m² — total solar irradiance at 1 au; the single named home, every consumer references the const, never the literal |
| `SECONDS_PER_HOUR` | `3600.0` — the single named seconds-to-hours conversion for Wh math |
| `solar_irradiance_w_m2` | Inverse-square irradiance at a spacecraft-to-sun range: `SOLAR_CONSTANT_W_M2 · (AU_KM · AU_KM) / (d · d)` (bit-frozen op order); the house sun-flux convention shared with the SRP force/torque models through the shared `environment::AU_KM` home (`native/core/src/environment/mod.rs:19`) |
| `PowerFlowInput` | Borrowed power-model input to one data-flow march: `battery: &BatterySpec`, scalar `base_load_w` / `transmit_load_w`, per-sample `solar_input_w: &[f64]` |
| `solar_input_w` | Solar power collected at one sample, FROZEN factor order `irradiance · area_m2 · cell_efficiency · incidence · shadow_fraction`; cylindrical shadow reused verbatim from `environment/eclipse`; fail-soft `0.0` W (never panics, never NaN) on non-finite/degenerate geometry, guarded BEFORE `rsw_basis_from_rv` |
| `battery_delta_wh` | UNclamped battery energy change over one step: `net_power_w · step_s / SECONDS_PER_HOUR`, charge branch `· charge_efficiency`, discharge branch `/ discharge_efficiency` |
| `battery_step_wh` | Battery energy after one step, clamped with the direct min/max ASSIGNMENT form `min(max(state + delta, floor_wh), capacity_wh)` — never clamp by subtraction (the non-dyadic-bound ulp lesson) |
| `transmit_gate_allows` | The FROZEN gate rule, evaluated at step start (ZOH): allowed iff the battery is STRICTLY above the DoD floor AND the projected unclamped with-transmit state at step end is at least the floor |

The in-module `#[cfg(test)]` unit tests moved with the math into
`energy.rs`. Additional C7-era frozen details carried by this math: the
battery starts FULL at `capacity_wh` at march start (v1 convention,
closes in P3), and `power: None` is bit-identical to the un-powered C6
march (regression-locked).

The legacy path `native/core/src/comms/simulation/power.rs` is now a
pure re-export shim keeping every pre-P0 public path valid
(`comms::simulation::power::*`, the `comms::simulation::` root
re-exports, `comms::PowerFlowInput`). It is scheduled for DELETION in
P7; no code may be added there.

### Unchanged pieces

- **Spec home** `native/core/src/mission/power.rs` (untouched):
  `SolarArrayPointing` (`SunTracking` | `BodyFixedLvlh {normal_lvlh}`),
  `SolarArraySpec`, `BatterySpec` — carrying the DoD-floor SINGLE HOME
  `floor_wh = capacity_wh · (1 − depth_of_discharge_limit)`; consumers
  call the getter and never re-derive — `LoadSpec`, `PowerSubsystem`;
  all private-field validating-constructor specs. The
  `Spacecraft.power: Option<PowerSubsystem>` seam with the `with_power`
  revalidating builder and `power()` accessor
  (`native/core/src/mission/spacecraft.rs`) is likewise unchanged.
- **Comms consumers** (untouched; they now reach the math through the
  shim / the `power` re-imports): the power-gated data-flow march
  (`native/core/src/comms/simulation/flow.rs` —
  `DataFlowInput.power: Option<PowerFlowInput>`, the three optional
  power output channels), the solar-series precompute and power
  validation rules of the simulation service
  (`native/core/src/comms/simulation/service.rs`), and the N4 per-node
  network gating (`native/core/src/comms/network/power.rs` +
  `native/core/src/comms/network/netflow.rs`).
- **Telemetry surface** (untouched): the optional five-field power
  group of `CommsTelemetry` (`battery_wh`, `solar_input_w`, `load_w`,
  `transmit_gated`, `transmit_gate_events`) and `TransmitGateEvent`
  (+ `from_flags`) in `native/core/src/analysis/comms/telemetry.rs`.
- **Transport / python**: NO live power operation and NO python power
  surface exists today — both arrive in P8. The live comms operations
  are `comms-link-budget` / `comms-contacts` / `comms-schedule` only;
  the old `simulate-comms` data-flow operation (which carried the C7
  `power` block) is RETIRED, and
  `python/tests/api/comms/test_simulation.py` asserts the retired
  python surface (`CommsAnalyzer.simulate`, `_native.simulate_comms`)
  stays absent.

### P0 guard tests

`native/core/tests/power_domain_p0.rs` locks the extraction with five
guards: `p0_power_reexports_identity`, `p0_power_constants_bit_frozen`,
`p0_energy_math_reachable_at_new_home`,
`p0_power_layering_source_audit` (comment/string-stripped source scan
enforcing both the forbidden tokens and the convention-7 `crate::`
import allow-list), and `p0_power_single_home_doc_pointers` (the
matrix rows, `comms.md`, and the in-tree REUSE comments all cite the
`power/energy.rs` home, never the shim) — see
`validation/VALIDATION_MATRIX.md`, section "Power Domain Extraction
(P0) Native Cases".

## FROZEN Conventions

Frozen at P0 for the whole plan; violations are defects.

1. **Units**: power W, battery energy Wh (J only inside derivations),
   capacity Ah, voltage V, current A, temperature K, areas m². Time is
   TDB seconds past J2000 (`et`) everywhere; UTC appears only at the
   SPICE boundary.
2. **SoC**: `soc ∈ [0, 1]` over FULL capacity; the usable floor is
   `soc_floor = 1 − depth_of_discharge_limit`;
   `battery_wh = soc · capacity_wh` (the legacy Wh channel stays
   derivable from SoC).
3. **Sign conventions**: battery current positive = CHARGING. Per-step
   power balance identity (test invariant, 1e-12 relative):
   `P_array = P_loads + P_battery_charge + P_shunt + P_losses`, with
   discharge appearing as negative `P_battery_charge`.
4. **March semantics**: ZOH on an explicit grid, identical semantics to
   the comms march (the `sample_count` / `zoh_source_index` single
   homes). Gate and shed decisions are evaluated at step START; events
   are grid-quantized.
5. **Fidelity tiers**: the closed enum
   `PowerModelFidelity { EnergyBalance, Electrical }`. `EnergyBalance`
   is the exact existing C7 math, bit-frozen FOREVER — the
   `comms_power_c7`, `comms_network_power_n4`, and `comms_golden_c10`
   goldens enforce it and must never change. `Electrical` is the
   default for new specs (arrives P1/P2).
6. **Single homes**: power specs in `mission/power.rs`; electrical
   component math in `power/electrical/`; the EPS topology/bus solve in
   `power/eps/`; load composition in `power/loads/`; the march/service
   in `power/simulation/`; the solar constant and inverse-square
   irradiance in `power/energy.rs` (comms re-imports them); eclipse
   math ONLY in `environment/eclipse/`; attitude ONLY via the
   `analysis/adcs` `AttitudeSource` seam; quaternions ONLY via
   `math/numerics/quaternion.rs` (scalar-first Hamilton,
   body-to-inertial). Never add a second implementation of any of
   these.
7. **Layering**: transport → application → domain → infrastructure per
   [rules.md](../../rules.md). `analysis/power` never imports the
   `power/` domain (the mirror of the comms-analysis rule); `comms/`
   may import `power/`; `power/` NEVER imports `comms/`; `power/` may
   import `mission/`, `analysis/` contracts, `environment/`, and the
   `math/` numerics utilities (the quaternion/vector single homes) —
   nothing else from the crate (in particular never `dynamics/`: the
   shared `AU_KM` sun-flux constant was re-homed to the neutral
   `environment::AU_KM` single home in P0, and
   `dynamics/dynamics/perturbations/srp.rs` re-exports it so the SRP
   force/torque models and every pre-existing path keep compiling;
   never a second au literal). serde/PyO3 appear ONLY in
   `native/config` and `native/bindings` — never in `native/core`
   domain code. The allow-list is enforced by
   `p0_power_layering_source_audit`.
8. **Determinism**: the power march is fully deterministic — NO RNG
   anywhere in this plan. Bit-identical replay is a test invariant.
9. **Incidence**: per-panel body-frame unit normal `normal_b`;
   `incidence = max(0, dot(R(q_bi) · normal_b, sun_dir_inertial))`;
   attitude-first via the telemetry seam (`AttitudeSource`), analytic
   `SunTracking` / `BodyFixedLvlh` fallback for translational-only
   runs.

## Fidelity-Tier Semantics

- **`EnergyBalance`** — flat-efficiency Wh bookkeeping: THIS exact
  math (`power/energy.rs`): inverse-square irradiance × area ×
  cell efficiency × incidence × cylindrical shadow; battery Wh
  integration with scalar charge/discharge efficiencies and the
  assignment-form clamp; the strict-floor/at-least transmit gate.
  Bit-frozen forever.
- **`Electrical`** — datasheet IV-curve solar array (4-point model +
  linear temperature coefficients, deterministic MPP), DET/PPT bus
  solve with charge taper / shunt / load-shed, and an
  equivalent-circuit battery (`voc_v(soc)` table + internal resistance,
  coulomb counting). Arrives P1 (component math) / P2 (EPS solve);
  the default tier for new specs from P3.

Tiers are selected per run and share the geometry (panels, incidence,
eclipse), load composition, and march infrastructure.

## Milestone Map

| # | Milestone | One-line contents |
|---|-----------|-------------------|
| P0 | Extract power domain + freeze — **COMPLETE** (this extraction) | `power/` domain module; C7 math moved to `power/energy.rs` (signatures unchanged, comms re-imports via the P7-scheduled shim); conventions frozen; NO behavior change (goldens byte-unchanged) |
| P1 | Electrical component models (pure math) | `power/electrical/`: datasheet 4-point IV array + temp coefficients + deterministic MPP; parametric flat-plate array thermal (radiative equilibrium + first-order lag); equivalent-circuit battery (voc(soc) table, r_int, exact quadratic power-to-current solve, coulomb counting) |
| P2 | EPS topology + bus solve | `power/eps/`: closed enum `EpsTopology { DirectEnergyTransfer, PeakPowerTracking }`; per-step bus solve, harness efficiency, linear charge taper, shunt, load-shed at the SoC floor; `EpsStepResult` with the 1e-12 balance identity |
| P3 | Spec surface + tier plumbing | `mission/power.rs` extensions (back-compat): cell/circuit/thermal/battery-cell/EPS specs, `initial_soc` (closes the start-full deferral), `PowerModelFidelity` selector; services consume `Spacecraft.power` with request-field precedence (closes that deferral) |
| P4 | Geometry: panels, attitude incidence, conical eclipse | `power/geometry/`: multi-panel `PanelSpec { name, normal_b, area_m2 }`; pointing-source enum `TrueAttitude` (`AttitudeSource`) / analytic fallbacks; frozen-convention-9 incidence; eclipse model selector (cylindrical default, conical via `environment/eclipse`) |
| P5 | Load timeline composition | `power/loads/`: `LoadTimeline` — per-source named channels + exact total; `Base`, `ModeTimeline`, `CommsTransmit`, `AdcsActuators` (wheel + MTQ electrical from ADCS telemetry, new optional electrical spec params), `PayloadDuty` |
| P6 | Standalone power service + analysis | `power/simulation/`: `PowerSimulationService` over a trajectory / `SimulationRun` adapter; `analysis/power/`: `PowerTelemetry` SoA + `LoadShedEvent` + metrics (min SoC, DoD margin, per-orbit energy balance, eclipse depth, energy shares, throughput) |
| P7 | Coupled comms gate upgrade | Trait `TransmitPowerModel` in `power/`; `EnergyBalanceModel` (bit-identical, goldens prove) and `ElectricalModel` impls; comms flow consumes the trait; the P0 re-export shim is DELETED; optional electrical telemetry channels; N4 hook same treatment or documented deferral |
| P8 | Transport + python surface | `simulate-power` operation (`native/config` DTO + registry + NDJSON rows + roundtrip example + CLI subcommand); bindings + `PowerAnalyzer` python facade with numpy channels; python example |
| P9 | Mission-life degradation | `power/degradation/`: array annual-loss / BOL–EOL factor on the current axis; battery calendar fade + full-equivalent-cycle fade; all parameters optional (absent = zero degradation, bit-identical to P6) |
| P10 | Validation, goldens, docs | `VALIDATION_MATRIX.md` power rows; golden LEO eclipse-cycle scenario; cross-tier consistency bound; pending-external-comparison baselines (M12 policy); this page finalized |

Sequencing is strictly serial P0 → P10; every milestone leaves the
whole workspace green.

## Deferred (explicit)

Plan v2 deferrals (out of scope for P0–P10):

- panel self-shadowing
- thermal-subsystem coupling (array temperature stays parametric)
- multi-body eclipse for power (central-body occultation only)
- fluence-based radiation degradation
- battery aging beyond FEC + calendar fade
- sim-time FSW power (kernel-coupled load shedding)
- marengo-viz power channel export

Still-open C7 deferrals and the milestones that close them:

- the comms service does not consume `Spacecraft.power` (the request
  carries the `PowerSubsystem` directly) — closes P3
- the battery starts FULL with no `initial_soc` configuration — closes
  P3
- cylindrical-only eclipse — the conical selector arrives P4
- no attitude-driven incidence (analytic `SunTracking` /
  `BodyFixedLvlh` only) — closes P4
- power gating is ground-downlink-only in the comms v1 march (relay-fed
  and uplink gating rejected)

## Cross-References

- Comms data-flow layer (the power-gated march, service, and the
  N1–N4 network layer that consume this math): [comms.md](comms.md)
- Telemetry contract home (`CommsTelemetry` power group +
  `TransmitGateEvent` ride that contract):
  [comms-analysis.md](comms-analysis.md)
- `Spacecraft` subsystem pattern (`power` as a sibling of
  `propulsion` / `payloads` / `attitude` / `comms`):
  [spacecraft.md](spacecraft.md)
- Eclipse geometry single home
  (`native/core/src/environment/eclipse/mod.rs` — cylindrical +
  conical + `shadow_fraction` dispatch):
  [environment.md](environment.md)
- Attitude seam (`AttitudeSource`,
  `native/core/src/analysis/adcs/attitude_source.rs`) and the frozen
  RSW/LVLH axes: [adcs.md](adcs.md) / [attitude.md](attitude.md)
- Quaternion single home:
  `native/core/src/math/numerics/quaternion.rs`
- Bit-identity locks (byte-unchanged through P0; enforce the
  `EnergyBalance` freeze forever):
  `native/core/tests/comms_power_c7.rs`,
  `native/core/tests/comms_network_power_n4.rs`,
  `native/core/tests/comms_golden_c10.rs`
- P0 extraction guards: `native/core/tests/power_domain_p0.rs`
  (`p0_power_reexports_identity`, `p0_power_constants_bit_frozen`,
  `p0_energy_math_reachable_at_new_home`,
  `p0_power_layering_source_audit`,
  `p0_power_single_home_doc_pointers`)
- Validation coverage: `validation/VALIDATION_MATRIX.md`, sections
  "Power Subsystem and Transmit Gating (C7) Native Cases" and "Power
  Domain Extraction (P0) Native Cases"
- Master plan (authoritative source of the conventions and milestone
  table reproduced here): the approved power master plan P0–P10
  (2026-07-09), branch `power-sim-leibniz`
