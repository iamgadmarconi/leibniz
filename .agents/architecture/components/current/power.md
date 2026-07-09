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

## Electrical Component Models (P1)

P1 landed `native/core/src/power/electrical/` (`mod.rs` + `array.rs` +
`thermal.rs` + `battery.rs`): the pure component math of the
`Electrical` fidelity tier. Every public item is re-exported at the
`native_core::power::electrical` root. Fully deterministic (no RNG —
bit-identical replay is a locked invariant of all three files), pure
math only — the scope boundary is spelled out at the end of this
section. Guarded by the three separate-crate integration files
`native/core/tests/power_electrical_array_p1.rs` /
`power_electrical_battery_p1.rs` / `power_electrical_thermal_p1.rs`
(matrix section "Electrical Component Models (P1) Native Cases").

### `power/electrical/array.rs` — datasheet IV array + MPP

- **Model form and source**: the simplified explicit IV model FORM of
  Borowy & Salameh, IEEE Trans. Energy Conversion 11(2), 1996 —
  `I(V) = Isc · (1 − C1 · (exp(V / (C2 · Voc)) − 1))`, evaluated with
  `expm1`. Only the FORM is taken from the paper.
- **EXACT three-point constant fit** (NOT the Borowy–Salameh
  approximate closed form): `(0, Isc)` is automatic (`expm1(0) = 0`);
  `C1 = 1 / expm1(1 / C2)` enforces the open-circuit constraint
  `I(Voc) = 0` exactly (to within one ulp, since `current_a` reuses
  the same `expm1` expression); `C2` comes from a DETERMINISTIC root
  solve of `r(C2) = 1 − Imp/Isc` with the single-home
  `crate::math::numerics::rootfinding::amsterdam` solver on the
  documented bracket `[C2_SOLVE_BRACKET_LO = 1e-4,
  C2_SOLVE_BRACKET_HI = 1e6]` (`C2_SOLVE_XTOL = 1e-14`,
  `C2_SOLVE_MAX_ITER = 200`), using an overflow-safe ratio evaluation
  (the naive `expm1` ratio overflows to `inf/inf = NaN` for tiny
  `C2`). **Why the approximate closed form was rejected**: the
  standard Borowy–Salameh closed form
  (`C2 = (Vmp/Voc − 1)/ln(1 − Imp/Isc)`,
  `C1 = (1 − Imp/Isc)·exp(−Vmp/(C2·Voc))`) misses the `(Voc, 0)`
  point by order 1% (about 1.8% of Isc on a typical triple-junction
  cell) and therefore fails the milestone 1e-9 exactness oracle.
  Solvability requires the model fill-factor condition
  `Vmp/Voc + Imp/Isc > 1` plus an actual sign change across the
  bracket; datasheets violating either are rejected as inconsistent
  with the model.
- **Frozen condition-scaling op orders** (tests replay them
  bit-exactly): `isc_a_at(g, t) = max(0, max(0, isc_a +
  alpha_isc_a_per_k · (t − t_ref_k)) · (g / g_ref_w_m2))` — LINEAR
  temperature shift first, then an INNER max-with-zero clamp on the
  shifted Isc (so a dead-cold negative Isc can never multiply a
  negative upstream-buggy irradiance into phantom positive current),
  then the PROPORTIONAL irradiance ratio, then the outer
  max-with-zero clamp; `voc_v_at(t) = voc_v + beta_voc_v_per_k ·
  (t − t_ref_k)` — a LINEAR temperature shift with NO logarithmic
  Voc(G) irradiance term (a documented model limit, out of scope for
  P1).
- **MPP**: `p(v) = v · current_a(v, g, t)` is unimodal on
  `[0, voc_cond]` (the current is strictly decreasing in `v`), so the
  single-home `crate::math::numerics::rootfinding::golden_section_max`
  locates the maximum deterministically with the named consts
  `MPP_BRACKET_TOL_V = 1e-9` V and
  `MPP_GOLDEN_SECTION_MAX_ITER = 200`.
- **Blocking-diode clamp**: the outer `max(0, …)` in `current_a` is
  the blocking-diode convention — no reverse current into the array at
  voltages above Voc. Fail-soft hot path mirrors
  `power/energy.rs::solar_input_w` (non-finite inputs, non-positive
  irradiance, non-positive `voc_v_at`, or a zero-clamped `isc_a_at`
  give 0.0 A / an all-zero `MppPoint`; never a panic, never NaN).
- **Series × parallel array scaling** (`ArrayCircuit` +
  `SolarArrayModel`): `cells_per_string` identical cells in series
  (voltages add), `strings` identical strings in parallel (currents
  add); the array MPP scales the CELL MPP — `v · cells_per_string`,
  `i · strings`, then `p` as the product of the two scaled terms —
  frozen order, bit-reproducible from the cell MPP.

### `power/electrical/thermal.rs` — parametric flat-plate array temperature

The plan flags parametric array temperature as the weakest
electrical-fidelity link and REQUIRES this page to state the model and
its limits explicitly — see the limits list below.

- **Flat-plate energy balance** (per unit area): `C · dT/dt =
  alpha · q_inc + eps_eff · sigma · T_sink⁴ − eps_eff · sigma · T⁴`.
  The caller passes `q_inc` already incidence- and shadow-scaled;
  absorptivity is applied INSIDE the model.
- **Combined two-sided emissivity convention**: `eps_eff` folds BOTH
  radiating faces into one coefficient, so its legal range is (0, 2]
  (two faces of emissivity at most 1 each).
- **`STEFAN_BOLTZMANN_W_M2_K4` = 5.670374419e-8** — the crate's SINGLE
  Stefan–Boltzmann home (grep-verified at P1); future consumers
  reference the const, never the literal.
- **Equilibrium** (frozen op order): `T_eq = ((alpha · q_inc) /
  (eps_eff · sigma) + T_sink.powi(4)).powf(0.25)`.
- **Exact-factorization time constant** (NOT a Taylor
  linearization): `T⁴ − T_eq⁴ = (T − T_eq)·(T + T_eq)·(T² + T_eq²)`
  rewrites the ODE exactly as `dT/dt = −(T − T_eq)/tau(T)` with
  `tau = C / (eps_eff · sigma · (T + T_eq) · (T·T + T_eq·T_eq))`,
  evaluated at the step-START temperature. At `T == T_eq` it reduces
  exactly to the classical `C / (4 · eps_eff · sigma · T_eq³)`.
  `tau` must NEVER be linearized about the target equilibrium alone:
  that makes `tau` blow up as `T_eq` shrinks, and eclipse cooling
  toward a cold sink vanishes (a hot plate would hold its temperature
  forever over a deep-space sink — the P1-review defect).
- **Exponential ZOH step** (plan-frozen; NEVER forward Euler):
  `T_next = T_eq + (T − T_eq) · (−dt / tau).exp()` with the flux held
  constant over the step and `tau` frozen at its step-start value.
  Equilibrium is a bit-exact fixed point. Accuracy is pinned by an
  INDEPENDENT test-side RK4 integration of the quartic ODE: 5e-3
  relative per 60 s step across heating/cooling regimes, 1e-2
  relative per step over a full 35 min eclipse-cooling march.
- **Explicit model limits**:
  - parametric only — no conduction, no view factors, no albedo/IR
    split; one absorbed-flux term against a two-sided grey radiator;
  - a SINGLE lumped node per array — no in-plane or through-thickness
    gradients;
  - NO thermal-subsystem coupling (heaters, radiators, spacecraft
    bus) — a v2 deferral;
  - `tau` is re-evaluated from the exact factorization at EACH
    step's start temperature and target equilibrium, so it varies
    between steps with both the state and `q_inc`; the instantaneous
    relaxation rate is exact at the step start, and the only per-step
    error is `tau` drifting within the step (RK4-bounded);
  - ZOH-per-step semantics matching the frozen march convention.

### `power/electrical/battery.rs` — equivalent-circuit battery

- **Equivalent circuit**: an open-circuit source `voc` (from a
  `VocSocTable` — SoC axis strictly increasing with full [0, 1]
  coverage, Voc strictly positive and monotonic NON-decreasing, ties /
  flat segments legal as the constant-voltage idealization) behind an
  internal resistance: `V_t = voc + r · I`.
- **FROZEN charging-positive sign convention**: battery current
  positive = CHARGING; `p_terminal_w` positive = power INTO the
  terminals.
- **Quadratic terminal-power-to-current solve**: `P = (voc + R·I)·I`
  gives `R·I² + voc·I − P = 0` with `disc = voc·voc + 4.0·r·P`
  (frozen op order). The returned root is the PHYSICAL one in the
  CANCELLATION-STABLE rationalized form
  `I = 2.0·P / (voc + disc.sqrt())` (frozen op order) — algebraically
  identical to the textbook `(−voc + disc.sqrt()) / (2·r)`, which
  catastrophically cancels when `|4·r·P| << voc²` (taper powers,
  milli-ohm packs; it breaks the 1e-12 reconstruction identity and
  collapses to a spurious 0.0 A below r ≈ 1e-17 Ω, the P1-review
  defect). The stable form is exact in the `r → 0` limit. The other
  root's magnitude exceeds `voc/r`, a runaway-ohmic-loss branch. When `disc` is
  negative the requested DISCHARGE power exceeds the maximum
  deliverable terminal power `voc²/(4R)`: the solve SATURATES
  deterministically at the maximum-power current `I = −voc/(2·r)` —
  no error, because the P2 EPS shed logic owns deficit handling.
  `r = 0` short-circuits to the exact `I = P / voc` (enables the
  lossless-round-trip oracle); fail-soft `0.0` on non-finite inputs or
  `voc <= 0`.
- **Coulomb counting with charge-only coulombic efficiency**:
  `d_soc = i_eff · dt_s / (capacity_ah · SECONDS_PER_HOUR)` — reusing
  the `power/energy.rs` `SECONDS_PER_HOUR` single home — where
  `i_eff = coulombic_efficiency · i_a` when `i_a > 0` (charge) else
  `i_a` (discharge counts full current).
- **[0, 1] physical ASSIGNMENT clamp**: `step_soc` clamps to the
  PHYSICAL bounds with the frozen `min(max(sum, 0.0), 1.0)`
  assignment form — never clamp by subtraction (the non-dyadic-bound
  ulp lesson). A non-finite `i_a` / `dt_s` returns the SoC UNCHANGED
  (cell and pack): without the guard, `NaN.max(0.0)` eats the NaN and
  silently slams SoC to exactly 0.0 — a phantom instant full
  discharge (the P1-review defect).
- **Uniform-pack series/parallel scaling** (`BatteryPackModel`):
  identical cells sharing ONE SoC for the whole pack; voltage scales
  by `series`, resistance by `series/parallel`, capacity by
  `parallel`.
- **DoD-floor boundary**: the depth-of-discharge floor stays
  single-homed in `BatterySpec::floor_wh` (`mission/power.rs`) — P2
  (the EPS solve) consumes it; P1 NEVER touches it (`step_soc` clamps
  to the physical [0, 1] only).

### P1 seam decisions

- **Error-type seam**: `power/` names `LeibnizError` /
  `LeibnizResult` through the `crate::analysis` re-export (added to
  `native/core/src/analysis/mod.rs` in the P1 scaffold; precedent:
  the analysis `observability` re-export) because the frozen
  convention-7 `crate::` allow-list for `power/` excludes
  `crate::runtime`. Same items, a re-export, never a second home.
- **Fraction-validation visibility**: `mission/power.rs`
  `validate_fraction_in_unit_interval` became `pub(crate)` in P1 for
  reuse by `power/electrical` (thermal absorptivity, battery coulombic
  efficiency) — the single (0, 1] fraction-validation home. It stays
  crate-internal (still not `pub`).

### P1 scope boundary

Pure functions and small structs only: NO service, NO mission-spec
plumbing (P3), NO EPS solve (P2). P1 structs take raw
validated-at-construction primitives (`new(...)` returns
`LeibnizResult` and rejects out-of-domain values naming the field);
the `Validated(T)` spec surface arrives in P3.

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
  coulomb counting). The P1 component math has LANDED
  (`power/electrical/` — see "Electrical Component Models (P1)"
  below); the P2 EPS solve is still PENDING; the default tier for new
  specs from P3.

Tiers are selected per run and share the geometry (panels, incidence,
eclipse), load composition, and march infrastructure.

## Milestone Map

| # | Milestone | One-line contents |
|---|-----------|-------------------|
| P0 | Extract power domain + freeze — **COMPLETE** (this extraction) | `power/` domain module; C7 math moved to `power/energy.rs` (signatures unchanged, comms re-imports via the P7-scheduled shim); conventions frozen; NO behavior change (goldens byte-unchanged) |
| P1 | Electrical component models (pure math) — **COMPLETE** | `power/electrical/`: datasheet 4-point IV array + temp coefficients + deterministic MPP; parametric flat-plate array thermal (radiative equilibrium + first-order lag); equivalent-circuit battery (voc(soc) table, r_int, exact quadratic power-to-current solve, coulomb counting) — see "Electrical Component Models (P1)" |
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
- P1 electrical component guards:
  `native/core/tests/power_electrical_array_p1.rs`,
  `native/core/tests/power_electrical_battery_p1.rs`,
  `native/core/tests/power_electrical_thermal_p1.rs`
- Validation coverage: `validation/VALIDATION_MATRIX.md`, sections
  "Power Subsystem and Transmit Gating (C7) Native Cases", "Power
  Domain Extraction (P0) Native Cases", and "Electrical Component
  Models (P1) Native Cases"
- Master plan (authoritative source of the conventions and milestone
  table reproduced here): the approved power master plan P0–P10
  (2026-07-09), branch `power-sim-leibniz`
