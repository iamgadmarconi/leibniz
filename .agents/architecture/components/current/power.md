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
inside comms: validated hardware specs (`mission/power/` — a directory
module since P3, previously the single file `mission/power.rs`), the
deterministic Wh energy-balance math (now `power/energy.rs` — moved in
P0), the power-gated comms data-flow march, the N4 per-node network
gating, and the optional power group of the comms telemetry contract.
Later milestones added electrical-fidelity component models (IV-curve
arrays, DET/PPT bus solve, equivalent-circuit battery), attitude-driven
incidence, composed load timelines, a standalone power service +
analysis layer, a transport/python surface, and mission-life
degradation — ALL LANDED through P9; see the Milestone Map below.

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
battery started FULL at `capacity_wh` at march start (the v1
convention; CLOSED in P3 — `PowerSubsystem.initial_soc` landed, default
exactly `1.0`, consumed by the C7 march through the new
`PowerFlowInput.initial_battery_wh` field, and the default is
bit-identical to the frozen start-full behavior because an IEEE
multiply of `capacity_wh` by exactly `1.0` is exact — see "Current
State After P3"), and `power: None` is bit-identical to the un-powered
C6 march (regression-locked).

The legacy path `native/core/src/comms/simulation/power.rs` remained a
pure re-export shim keeping every pre-P0 public path valid
(`comms::simulation::power::*`, the `comms::simulation::` root
re-exports, `comms::PowerFlowInput`) until P7 DELETED it as scheduled —
the shim file and all its comms-root re-exports are gone;
`power/energy.rs` (re-exported at the `power::` root) is the ONLY
public home. See "Coupled Comms Transmit-Gate Upgrade (P7)".

### Unchanged pieces

- **Spec home** `native/core/src/mission/power/mod.rs` (untouched at
  P0; P3 promoted the single file `mission/power.rs` byte-verbatim to
  the directory module's `mod.rs` — see "Current State After P3"):
  `SolarArrayPointing` (`SunTracking` | `BodyFixedLvlh {normal_lvlh}`),
  `SolarArraySpec`, `BatterySpec` — carrying the DoD-floor SINGLE HOME
  `floor_wh = capacity_wh · (1 − depth_of_discharge_limit)`; consumers
  call the getter and never re-derive — `LoadSpec`, `PowerSubsystem`;
  all private-field validating-constructor specs. The
  `Spacecraft.power: Option<PowerSubsystem>` seam with the `with_power`
  revalidating builder and `power()` accessor
  (`native/core/src/mission/spacecraft.rs`) is likewise unchanged.
- **Comms consumers** (untouched at P0; they reached the math through
  the shim / the `power` re-imports until P7 rewired them onto the
  `power::` imports and the `TransmitPowerModel` trait — see the P7
  section): the power-gated data-flow march
  (`native/core/src/comms/simulation/flow.rs` —
  `DataFlowInput.power: Option<PowerFlowInput>`, the optional
  power output channels), the solar-series precompute and power
  validation rules of the simulation service
  (`native/core/src/comms/simulation/service.rs`), and the N4 per-node
  network gating (`native/core/src/comms/network/power.rs` +
  `native/core/src/comms/network/netflow.rs`).
- **Telemetry surface** (untouched): the optional five-field power
  group of `CommsTelemetry` (`battery_wh`, `solar_input_w`, `load_w`,
  `transmit_gated`, `transmit_gate_events`) and `TransmitGateEvent`
  (+ `from_flags`) in `native/core/src/analysis/comms/telemetry.rs`.
- **Transport / python**: ~~no live power operation / python surface~~
  — LANDED in P8: the `simulate-power` config operation, the CLI
  `leibniz power` subcommand, the `_native` power bindings family, and
  the `PowerAnalyzer` python facade (see "Transport and Python Surface
  (P8)" below). The live comms operations remain
  `comms-link-budget` / `comms-contacts` / `comms-schedule` only; the
  old `simulate-comms` data-flow operation (which carried the C7
  `power` block) stays RETIRED, and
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
  single-homed in `BatterySpec::floor_wh` (`mission/power/mod.rs`) —
  P2 (the EPS solve) consumes it; P1 NEVER touches it (`step_soc`
  clamps to the physical [0, 1] only).

### P1 seam decisions

- **Error-type seam**: `power/` names `LeibnizError` /
  `LeibnizResult` through the `crate::analysis` re-export (added to
  `native/core/src/analysis/mod.rs` in the P1 scaffold; precedent:
  the analysis `observability` re-export) because the frozen
  convention-7 `crate::` allow-list for `power/` excludes
  `crate::runtime`. Same items, a re-export, never a second home.
- **Fraction-validation visibility**: `mission/power/mod.rs`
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

## EPS Topology and Bus Solve (P2)

P2 landed `native/core/src/power/eps/` (`mod.rs` + `taper.rs` +
`det.rs` + `solve.rs`): the topology dispatch and per-step bus solve of
the `Electrical` fidelity tier, composing the P1 component models.
Every public item is re-exported at BOTH the
`native_core::power::eps` module root and the `native_core::power`
root (`mod.rs` — locked by `eps_p2_reexports_reachable`). Fully
deterministic (no RNG — bit-identical replay is a locked invariant of
all three files), pure math only — no service, no spec plumbing (both
arrive P3/P6). Guarded by the three separate-crate integration files
`native/core/tests/power_eps_taper_p2.rs` / `power_eps_det_p2.rs` /
`power_eps_solve_p2.rs` (matrix section "EPS Topology and Bus Solve
(P2) Native Cases").

### Topology and model surface (`power/eps/solve.rs`)

- **`EpsTopology`** — the CLOSED plan-frozen enum:
  `DirectEnergyTransfer` (array, battery, and loads share one
  unregulated bus node) | `PeakPowerTracking { mppt_efficiency }`
  (array held at its maximum power point through a converter).
  Consumers must match exhaustively without wildcard arms. (P3
  relocated the enum VERBATIM to its mission-layer spec home
  `mission/power/eps.rs`; the `pub use` re-export in
  `power/eps/solve.rs` keeps every pre-P3 path valid — see "Current
  State After P3".)
- **`EpsModel`** — validating constructor
  `new(topology, harness_efficiency, soc_taper_start, soc_floor)`
  returning `LeibnizResult`, every rejection a `Validation` error
  naming the offending field. `harness_efficiency` — and, on the PPT
  topology, `mppt_efficiency` (a `pub` enum field, so the model
  constructor owns its validation, the netflow defensive-validation
  idiom) — validate through the shared (0, 1] fraction single home
  `mission/power/mod.rs::validate_fraction_in_unit_interval`;
  `soc_taper_start` and `soc_floor` must each be finite and in
  [0, 1) — STRICTLY below 1 (since P3 both windows validate through
  the shared `mission/power/eps.rs::validate_soc_window` helper,
  messages unchanged). `soc_floor` is supplied RAW in P2; P3 now
  derives it exactly once (LANDED: `EpsModel::from_spec` in
  `power/eps/solve.rs` calls `BatterySpec::soc_floor`) per frozen
  convention 2 — the Wh floor formula stays single-homed in
  `BatterySpec::floor_wh` and is never re-derived inside `power/eps`.

### The FROZEN ten-step solve order

`EpsModel::step(EpsStepInput) → EpsStepResult` executes exactly this
order (frozen in the `solve.rs` module doc; the P2 tests replay it
step by step); every decision uses step-START state (frozen
convention 4). `EpsStepInput` caller contracts: `g_effective_w_m2` is
the plane-of-array irradiance ALREADY scaled by incidence and shadow
fraction — the P4 geometry layer (LANDED: `power/geometry/`, see
"Geometry: Panels, Attitude Incidence, Conical Eclipse (P4)") computes
exactly those per-sample factors via `evaluate_array_illumination`, and
the P6 march wires them into this input; the EPS solve applies no
further geometric scaling — and `load_w` is the total requested load
at the distribution OUTPUT, downstream of harness losses.

1. **Start-SoC assignment clamp**:
   `s0 = input.soc.max(0.0).min(1.0)` — the frozen ASSIGNMENT clamp
   (never `f64::clamp`): a NaN SoC lands on the `0.0` bound instead
   of propagating NaN (fail-soft).
2. **Fail-soft load guard**: `load_req = input.load_w` if finite and
   strictly positive, else `0.0` (NaN, infinite, zero, and negative
   demands all count as no load).
3. **Load shed**: `shed = s0 <= soc_floor` — AT-OR-BELOW the floor
   sheds, evaluated at step START. This EPS rule is DISTINCT from the
   frozen C7 transmit gate (STRICTLY-above-floor plus a projected
   end-of-step check, `power/energy.rs::transmit_gate_allows`), which
   stays untouched in the `EnergyBalance` tier forever; the P7
   `ElectricalModel` transmit gate COMPOSES the two rule families —
   the C7 gate shape on SoC plus this EPS shed/brownout signal on the
   with-transmit projection solve (see "Coupled Comms Transmit-Gate
   Upgrade (P7)"). The step-6b
   brownout guard may ALSO raise `shed` when the bus cannot deliver
   the load.
4. **Harness loss on the LOAD side**: `load_p_w = 0.0` if shed else
   `load_req`; `p_load_bus = load_p_w / harness_efficiency`;
   `loss_p_w = p_load_bus − load_p_w` — exactly `0.0` when shed.
5. **Source solve** by EXHAUSTIVE match on the topology (no wildcard
   arm). `PeakPowerTracking`: `array_p_w =
   array.mpp(g, t).p_w · mppt_efficiency` — one SINGLE multiplication
   of the MPP power (the plan exactness oracle; the bus voltage is
   assigned in step 8). `DirectEnergyTransfer`:
   `det_operating_point(array, battery, s0, g, t, p_load_bus)` — the
   frozen one-iteration fixed point, see "DET operating point" below.
6. **Net bus power**: `net_w = array_p_w − p_load_bus`; then (step
   6b) the **discharge-feasibility BROWNOUT guard**, evaluated on
   step-START state: when `net_w < 0` and the requested discharge
   exceeds the pack's maximum deliverable terminal power
   `voc² / (4r)` — the exact quadratic-saturation condition
   `voc·voc + 4·r·net_w < 0` at `s0`, never true for `r = 0` — the
   bus cannot physically serve the load. The step SHEDS the whole
   load (brownout: `shed = true`, `load_p_w = 0`, `loss_p_w = 0`),
   re-runs the step-5 source solve with a zero bus load (a DET
   operating point moves; the PPT MPP does not), and sets
   `net_w = array_p_w`, so step 7 takes the charge branch. No
   fictitious load service is ever booked past the deliverable
   power, and the booked battery power always stays feasible for
   the step-8 quadratic (locked by
   `infeasible_discharge_sheds_load_and_keeps_telemetry_consistent`).
7. **Charge split** on a non-negative net via `apply_charge` (frozen
   order: `p_taper = net · taper_factor(s0, soc_taper_start)`;
   `p_cap = charge_headroom_power_w(battery, s0, dt_s)`;
   `battery_p_w = p_taper.min(p_cap)`; the SHUNT takes the remainder
   `net − battery_p_w`, which bit-conserves the net and is
   non-negative). A negative net discharges the battery in full
   (`battery_p_w = net_w`, `shunt_p_w = 0.0`).
8. **Exact quadratic battery current**: `battery_i_a =
   battery.current_for_terminal_power_a(s0, battery_p_w)` — the P1
   cancellation-stable quadratic (positive = charging); the step-6b
   guard keeps every booked discharge feasible, so the quadratic
   never saturates here and the reported current stays consistent
   with the booked powers. PPT bus
   voltage = `battery.terminal_voltage_v(s0, battery_i_a)` (the
   battery-clamped node behind the tracking converter); DET bus
   voltage stays the step-5 operating-point voltage.
9. **SoC update with the EPS-level `[soc_floor, 1]` ASSIGNMENT
   clamp**, mirroring the energy-tier `battery_step_wh` clamp onto
   `[floor_wh, capacity_wh]`: a non-finite current or a
   non-finite/negative `dt_s` keeps the start SoC (the P1 `step_soc`
   guard idiom — never a silent NaN discharge); else `soc_next =
   (s0 + battery.delta_soc(battery_i_a, dt_s)).max(soc_floor).min(1.0)`.
   Shared artifact with the energy tier: a start below the floor is
   lifted to the floor by the clamp on its first update ("battery
   clamps at floor" per the plan).
10. **Assemble `EpsStepResult`** — the frozen convention-3 balance
    identity holds by construction to within one rounding of the
    additions.

### Charge taper + headroom (`power/eps/taper.rs`)

- **`taper_factor(soc, soc_taper_start)`**: SoC query clamped first
  with the assignment clamp (a NaN query lands on `0.0`, never
  propagates); exactly `1.0` at or below `soc_taper_start`, exactly
  `0.0` at or above `1.0`, and in between the frozen linear form
  `(1.0 − s) / (1.0 − soc_taper_start)`.
- **`charge_headroom_current_a`**: the exact inverse of the frozen
  pack coulomb counting (charge current is taxed by
  `coulombic_efficiency` in `delta_soc`) — frozen op order
  `(1.0 − s) · capacity_ah · SECONDS_PER_HOUR /
  (coulombic_efficiency · dt_s)`, so charging at exactly this current
  for `dt_s` lands SoC at exactly `1.0`. A non-finite or non-positive
  `dt_s` returns `f64::INFINITY` (no cap — the `min` in
  `apply_charge` then picks the taper power).
- **`charge_headroom_power_w`**: the pack terminal power that
  consumes exactly the remaining SoC headroom in one step, frozen op
  order `terminal_voltage_v(s, i) · i`.
- **`apply_charge` → `ChargeSplit`**: fail-soft entry (`net_w`
  non-finite or not strictly positive becomes `0.0`); invariants —
  `battery_p_w` at most the net, `shunt_p_w` non-negative,
  `battery_p_w + shunt_p_w` bit-equals the net. Excess power goes to
  the shunt per the plan: a DET topology dissipates it, a PPT
  topology backs the tracker off the same amount — the bookkeeping is
  identical.

### DET operating point (`power/eps/det.rs`)

In a DET EPS the array, battery, and loads share ONE unregulated
voltage node; the exact intersection is a transcendental fixed point.
The plan freezes a ONE-iteration seed-and-one-re-evaluation scheme
(steps a–h of the `det.rs` module doc): assignment-clamp the SoC,
fail-soft the load, seed at `v0 = battery.voc_v_at(s)` (the
zero-current battery terminal voltage), evaluate the array at the
seed, form the provisional battery power `p_bat0 = p_arr0 − p_load`,
run the EXACT battery quadratic solve (saturating deterministically at
the maximum-power current `−voc/(2r)` on an infeasible discharge),
take `bus_v = battery.terminal_voltage_v(s, i_bat0)` — the documented
AND tested closed form `(voc + sqrt(voc·voc + 4·r·p_bat0)) / 2` for a
feasible solve and `voc / 2` when saturated — resolve an array-Voc
OVERSHOOT of that candidate (step g2, below), and re-evaluate the
array exactly ONCE at the final `bus_v`, so the returned
`DetOperatingPoint` lies ON the IV curve by construction (the plan
1e-9 oracle, locked by `det_operating_point_lies_on_iv_curve` against
an INDEPENDENT test-side replay of the seed chain — not against the
production call itself).

**Step (g2) array-Voc overshoot guard**: when the array was
conducting at the seed, the pack resistance is positive, and the
step-(g) candidate exceeds `array.voc_v_at(t)`, the seed charge
current has lifted the battery terminal voltage past the
blocking-diode clamp — the candidate is a voltage the array can never
reach, and carrying it forward would book ZERO array power (a
spurious full-sun discharge that drains the march to the floor). In
exactly this regime the true node voltage is bracketed in
`(v0, array_voc)` with a guaranteed KCL-residual sign change, and the
bus voltage is resolved by the single-home deterministic
`math::numerics::rootfinding::amsterdam` solver on
`f(v) = i_array(v) − (v − v0)/r − p_load/v`
(`DET_OVERSHOOT_SOLVE_XTOL_V` = 1e-12 V,
`DET_OVERSHOOT_SOLVE_MAX_ITER` = 200 — bounded, no RNG). Outside the
overshoot regime the step is a no-op. Locked by
`det_seed_overshoot_recovers_node_intersection` (independent
test-side bisection oracle) and, through the step surface, by
`det_step_seed_overshoot_charges_in_full_sun`.

**Documented approximation bound** (the plan DET risk note): outside
the overshoot regime, `bus_v` is consistent with the SEED-net battery
current, not with the final post-taper battery current chosen later
by `EpsModel::step` — the final current is NOT fed back into the
array point. The resulting error is second-order (array-current slope
at the operating point times the pack internal resistance) and is
bounded by the `det_one_iteration_close_to_converged_fixed_point`
test against a fully converged (50-iteration) test-side fixed point
on the P2 reference configuration: within 1e-4 relative in BOTH bus
voltage and array power, with the measured gap about 9.4e-6 relative
in both channels (the bound was TIGHTENED from the plan's 2% ceiling
after measurement).

### `EpsStepResult` and the balance identity

The plan-frozen field set: `array_p_w`, `load_p_w`, `battery_p_w`
(positive = charging), `shunt_p_w`, `loss_p_w`, `bus_v`,
`battery_i_a`, `soc_next`, `shed` (true when the load was shed this
step — decision on step-START state, raised by the step-3 SoC-floor
rule OR the step-6b brownout guard). FROZEN convention-3 test invariant
(1e-12 relative, asserted on every step of the P2 sweeps):
`P_array = P_loads + P_battery_charge + P_shunt + P_losses`, with
discharge appearing as negative `P_battery_charge`.

### Fail-soft + determinism

- **Fail-soft hot path** (mirroring `power/energy.rs::solar_input_w`
  and the P1 component contracts): `EpsModel::step` and
  `det_operating_point` never panic and never leak NaN into any
  output field for the fail-soft input classes (NaN load / SoC / dt /
  irradiance / temperature, negative load or dt).
- **Determinism**: NO RNG anywhere; bit-identical replay is locked by
  `taper_math_is_bit_deterministic`, `det_is_bit_deterministic`, and
  `eps_step_is_bit_deterministic` (`to_bits` tolerance 0).

### P2 model limits

- the one-iteration DET approximation (bounded above — never
  iterated to convergence, by design, outside the step-(g2)
  overshoot regime, where the bracketed node solve takes over);
- the charge taper is evaluated at the step-START SoC only (ZOH — it
  is not re-evaluated within a step);
- shed is ALL-OR-NOTHING on the whole load for the step — the
  per-load essential/non-essential split arrives with P5 load
  composition. This includes the step-6b brownout: a discharge
  demand past the pack's deliverable power sheds the WHOLE load for
  the step rather than serving the deliverable fraction (partial
  service needs the P5 load composition to decide which loads
  survive).

## Current State After P3

P3 landed the validated spec surface and the fidelity-tier plumbing.
The mission-layer spec home was promoted from the single file
`mission/power.rs` to the DIRECTORY MODULE
`native/core/src/mission/power/`: `mod.rs` (the pre-P3 content moved
byte-verbatim — `SolarArrayPointing`, `SolarArraySpec`, `BatterySpec`,
`LoadSpec`, `PowerSubsystem` — plus the new P3 aggregate surface) with
the submodules `solar.rs`, `battery.rs`, and `eps.rs`, each re-exported
at the `mission::power` root so `mission::power::TYPE` stays the single
public path. Back-compat is total: every pre-P3 constructor keeps
working, the legacy `PowerSubsystem::new` defaults map bit-identically
onto the frozen C7 math, and the PRIMARY regression oracle is the three
bit-frozen goldens (`comms_power_c7`, `comms_network_power_n4`,
`comms_golden_c10`) passing unchanged. Guarded by the five
separate-crate integration files
`native/core/tests/power_specs_solar_p3.rs` /
`power_specs_battery_p3.rs` / `power_specs_eps_p3.rs` /
`power_subsystem_p3.rs` / `power_precedence_p3.rs` (matrix section
"Spec Surface and Tier Plumbing (P3) Native Cases").

### New spec types (`mission/power/` submodules + `mod.rs`)

All follow the frozen spec idiom: private fields,
`new(...) -> LeibnizResult<Self>` calling `validate()`, one getter per
field, no serde/PyO3. Frozen units: power W, energy Wh, capacity Ah,
voltage V, current A, temperature K, areas m², resistance Ω.

| Type (home) | Fields (units) | Validation rules |
|---|---|---|
| `SolarCellSpec` (`mission/power/solar.rs`) | `voc_v` V, `isc_a` A, `vmp_v` V, `imp_a` A, `g_ref_w_m2` W/m², `t_ref_k` K, `alpha_isc_a_per_k` A/K, `beta_voc_v_per_k` V/K | the six reference-condition parameters finite and strictly positive; `vmp_v` STRICTLY below `voc_v`; `imp_a` STRICTLY below `isc_a`; both temperature coefficients finite (any sign — negative is physical); the model fill-factor condition `vmp/voc + imp/isc > 1` (strictly), without which the P1 IV model has no c2 fit |
| `ArrayCircuitSpec` (`mission/power/solar.rs`) | `cells_per_string`, `strings` (u32 counts) | both counts at least 1 |
| `ArrayThermalSpec` (`mission/power/solar.rs`) | `absorptivity` (fraction), `emissivity_effective` (fraction, two-sided), `sink_temperature_k` K, `areal_heat_capacity_j_per_m2_k` J/(m²·K) | absorptivity a fraction in (0, 1] through the single fraction home; effective emissivity finite in (0, 2] (two radiating faces of at most 1 each); sink temperature finite non-negative (0.0 legal — deep space); areal heat capacity finite strictly positive |
| `BatteryCellSpec` (`mission/power/battery.rs`) | `voc_points` (soc, V) pairs, `r_int_ohm` Ω, `capacity_ah` Ah, `coulombic_efficiency` fraction (constructor takes `Option<f64>`; `None` resolves to exactly `1.0`) | voc curve: at least 2 points, soc finite and STRICTLY increasing with full [0, 1] coverage (first exactly 0.0, last exactly 1.0), voc finite strictly positive and monotone NON-decreasing (ties legal — the constant-voltage idealization); `r_int_ohm` finite NON-negative (0.0 legal — the lossless round-trip oracle needs it); `capacity_ah` finite strictly positive; coulombic efficiency a fraction in (0, 1] |
| `BatteryPackSpec` (`mission/power/battery.rs`) | `series`, `parallel` (u32 counts) | both counts strictly positive |
| `EpsSpec` (`mission/power/eps.rs`) | `topology` (`EpsTopology`), `harness_efficiency` fraction, `soc_taper_start` SoC | harness efficiency a fraction in (0, 1]; the topology through `validate_eps_topology` (exhaustive match; a `PeakPowerTracking` `mppt_efficiency` is a fraction in (0, 1]); `soc_taper_start` through `validate_soc_window` — finite, at least 0.0, STRICTLY below 1.0. NO `soc_floor` field: it is derived at lowering from `BatterySpec::soc_floor`, never carried twice |
| `ElectricalPowerSpec` (`mission/power/mod.rs`) | `solar_cell`, `array_circuit`, `array_thermal: Option<ArrayThermalSpec>`, `battery_cell`, `battery_pack`, `eps` | a pure cascade of the component validates — every rule stays single-homed in its component spec. An ABSENT `array_thermal` is legal: the P6 march holds the array at the cell reference temperature `t_ref_k`. Array GEOMETRY still comes from the legacy `SolarArraySpec` area/pointing path: the P4 geometry layer (`PanelArraySpec` / `PointingSource`, `power/geometry/`) has LANDED as pure geometry, but no service consumes it until the P6 march |
| `PowerModelFidelity` (`mission/power/mod.rs`) | CLOSED enum `EnergyBalance` \| `Electrical` (derives `Copy`/`Eq`) | closed by convention 5 — consumers match exhaustively, never with a wildcard arm |

**Extended `PowerSubsystem`** (`mission/power/mod.rs`): three new
private fields with getters — `fidelity` (default
`PowerModelFidelity::EnergyBalance`), `electrical:
Option<ElectricalPowerSpec>` (default `None`), `initial_soc` (default
exactly `1.0`) — and three re-validating builders, `with_fidelity`,
`with_electrical` (ALSO sets the tier to `Electrical` — the plan's
Electrical-is-default-for-new-specs rule; an explicit `with_fidelity`
afterwards can downgrade), and `with_initial_soc`. Aggregate validation
rules, in order: the pre-P3 component cascade; `electrical` (when
present) cascades; fidelity/electrical consistency by EXHAUSTIVE match
— `Electrical` REQUIRES `electrical` present, while `EnergyBalance`
with `electrical` present is LEGAL (the data is carried, the tier
ignores it); `initial_soc` finite, at most `1.0`, and at least
`BatterySpec::soc_floor` (BOTH boundaries accept exactly).

### Single-home moves

- **Validation helpers relocated to the mission spec submodules** —
  the P1/P2 model constructors now call them (messages byte-unchanged;
  the untouched P1/P2 suites prove it, and
  `eps_spec_and_model_share_one_validation_home` asserts message
  EQUALITY through both constructors):
  `mission/power/solar.rs` — `validate_solar_cell_values` (called by
  `SolarCellModel::new`, which keeps the c2-solve bracket/root checks
  inline), `validate_array_circuit_counts` (`ArrayCircuit::new`),
  `validate_flat_plate_thermal_values` (`FlatPlateThermalModel::new`);
  `mission/power/battery.rs` — `validate_voc_soc_points`
  (`VocSocTable::new`), `validate_battery_pack_counts`
  (`BatteryPackModel::new`); `mission/power/eps.rs` —
  `validate_eps_topology` and `validate_soc_window` (`EpsModel::new`).
- **`EpsTopology` relocated VERBATIM** from `power/eps/solve.rs` (its
  P2 birthplace) to `mission/power/eps.rs`; the
  `pub use crate::mission::power::EpsTopology` re-export in
  `power/eps/solve.rs` keeps every pre-P3 path valid
  (`power::EpsTopology`, `power::eps::EpsTopology`,
  `power::eps::solve::EpsTopology`) — locked by
  `eps_topology_paths_are_one_type` plus the P2
  `eps_p2_reexports_reachable`.
- **`BatterySpec::soc_floor`** — the SoC twin of `floor_wh`:
  `soc_floor = 1 − depth_of_discharge_limit`, the SINGLE home of the
  SoC-floor formula (frozen convention 2); `EpsModel::from_spec`
  consumes the getter and never re-derives.
- **`PowerSubsystem::initial_battery_wh`** — the SINGLE home of the
  soc-to-Wh conversion `initial_soc · capacity_wh` (frozen
  convention 2); the comms service sources
  `PowerFlowInput.initial_battery_wh` from it.

### Spec-to-model lowering inventory

Every lowering re-runs the FULL model validation (defense in depth), is
bit-identical to the direct P1/P2 construction, and replays
deterministically (locked by the P3 suites, `to_bits` tolerance 0):

| Constructor | Home | Lowers |
|---|---|---|
| `SolarCellModel::from_spec` | `power/electrical/array.rs` | `SolarCellSpec` → datasheet + full `new()` (the c2 fit re-runs) |
| `ArrayCircuit::from_spec` | `power/electrical/array.rs` | `ArrayCircuitSpec` |
| `SolarArrayModel::from_specs` | `power/electrical/array.rs` | `SolarCellSpec` + `ArrayCircuitSpec` (composes the two lowerings) |
| `FlatPlateThermalModel::from_spec` | `power/electrical/thermal.rs` | `ArrayThermalSpec` |
| `BatteryCellModel::from_spec` | `power/electrical/battery.rs` | `BatteryCellSpec` (rebuilds the `VocSocTable`) |
| `BatteryPackModel::from_spec` | `power/electrical/battery.rs` | `BatteryCellSpec` + `BatteryPackSpec` |
| `EpsModel::from_spec` | `power/eps/solve.rs` | `EpsSpec` + `BatterySpec` — derives the SoC floor exactly ONCE from `BatterySpec::soc_floor` |

### Fidelity-tier semantics (landed)

`PowerModelFidelity` is the CLOSED convention-5 enum. `EnergyBalance`
is the exact existing C7 math in `power/energy.rs`, bit-frozen forever
and enforced by the three goldens; it is the `PowerSubsystem::new`
default, so every legacy caller is bit-identical. `Electrical` selects
the P1/P2 component models and REQUIRES the `electrical` block
(`ElectricalPowerSpec`) on the subsystem — validation rejects the
combination `Electrical` + `electrical: None` loudly.
`with_electrical` attaches the block AND sets the tier to `Electrical`
in one step; `EnergyBalance` with a retained `electrical` block is a
legal documented downgrade (carried but ignored).

### Consumption seam: `resolve_power_subsystem` precedence

`mission/power/mod.rs::resolve_power_subsystem(explicit, spacecraft)`
is the SINGLE documented precedence home: the EXPLICIT request field
wins; `Spacecraft::power` is the fallback. The comms data-flow request
(`comms/simulation/service.rs`) gained a
`spacecraft: Option<Spacecraft>` field, and validation rule (a3) in
`CommsDataFlowRequest::validate` adopts the spacecraft's subsystem into
the `power` slot ONLY for gate-ELIGIBLE requests — a
`ContactSource::Ground` source with `link.direction = Downlink` —
BEFORE the (f) power rules run, so (f1)–(f4) police the RESOLVED
subsystem exactly like an explicit one (after validation, `power`
carries the effective subsystem). Eligibility ASYMMETRY (deliberate,
documented in rule (a3)): an EXPLICIT `power` field on a relay or
uplink request keeps the loud (f2)/(f3) rejections
(regression-locked), but the `Spacecraft.power` FALLBACK is
intentionally NOT adopted there — a spacecraft that owns a power
subsystem (e.g. for the P6 standalone power sim) must not make its
non-gateable comms requests invalid; such requests simply run ungated,
exactly the C6 path. The march starts the battery at
`PowerSubsystem::initial_battery_wh()`; `PowerFlowInput`
(`power/energy.rs`) gained the `initial_battery_wh` field, which
`DataFlowSim::run` (`comms/simulation/flow.rs`) validates into the
closed interval `[floor_wh, capacity_wh]` (both boundaries accepted;
an exactly-floor start leaves the first step gated by the
strictly-above-floor gate rule, no special case).

### P3 deferrals (explicit)

- ~~NO transport/config and NO python power surface until P8~~ —
  CLOSED in P8: the `simulate-power` operation, CLI subcommand,
  bindings, and `PowerAnalyzer` facade landed (see "Transport and
  Python Surface (P8)"). The plan's existing-comms-config-roundtrip
  key test remains discharged by the `leibniz-config` suite staying
  green: the RETIRED `simulate-comms` surface carried the old C7
  `power` block and no comms operation carries one, so there is no
  COMMS config power block to roundtrip — the power block now rides
  the dedicated `simulate-power` spec instead.
- ~~N4 per-node initial SoC~~ — CLOSED in P7:
  `NodePowerModel.initial_battery_wh` is now spec-driven through the
  mission single home `PowerSubsystem::initial_battery_wh()` and rule
  (i1') ACCEPTS a non-default `initial_soc` (see "Coupled Comms
  Transmit-Gate Upgrade (P7)"). A per-node `Electrical`-tier subsystem
  stays rejected loudly at the network request boundary (rule (i1') in
  `comms/network/service.rs`) — now as a DOCUMENTED P7 deferral, not a
  pending upgrade. Network-side `Spacecraft` precedence remains out of
  scope (rule (a3) scopes the network path out).
- ~~Per-tier model selection on the comms data-flow path~~ — CLOSED in
  P7: rule (f1') in `comms/simulation/service.rs` accepts BOTH tiers of
  the closed enum, and the service builds the matching
  `TransmitPowerModel` per fidelity tier (see "Coupled Comms
  Transmit-Gate Upgrade (P7)").
- Solar-cell model-consistency gap at lowering: the closed-form
  fill-factor check in `validate_solar_cell_values` is necessary but
  not sufficient for the c2 fit — a datasheet whose fill-factor margin
  is below about 1e-7 validates as a spec but is rejected (loudly, a
  validation error) by the c2 bracket-sign-change check when
  `SolarCellModel::from_spec` lowers it. Closing the gap would pull
  the fit machinery into the spec layer; pinned by
  `near_degenerate_fill_factor_validates_but_fails_lowering`
  (`power_specs_solar_p3.rs`).
- ~~Panel geometry (multi-panel `PanelSpec`, attitude-driven
  incidence, conical eclipse selector)~~ — CLOSED in P4 at the
  geometry level (see "Geometry: Panels, Attitude Incidence, Conical
  Eclipse (P4)"). `ElectricalPowerSpec` still deliberately carries no
  geometry, and the comms march still consumes the legacy
  `SolarArraySpec` area/pointing path — SERVICE consumption of
  `PanelArraySpec` / `PointingSource` arrives with the P6 march.

## Geometry: Panels, Attitude Incidence, Conical Eclipse (P4)

P4 landed `native/core/src/power/geometry/` (`mod.rs` + `panel.rs` +
`pointing.rs` + `incidence.rs` + `illumination.rs`): the pure per-sample
geometry layer shared by both fidelity tiers — multi-panel arrays,
attitude-first incidence, and the eclipse-model selector. Every public
item is re-exported at BOTH the `native_core::power::geometry` module
root and the `native_core::power` root (`mod.rs` — locked by
`p4_panel_reexports_reachable`). Fully deterministic (no RNG —
bit-identical replay is locked by
`p4_evaluator_determinism_bit_identical`), pure geometry only — see the
P4 scope boundary at the end of this section. Guarded by the three
separate-crate integration files
`native/core/tests/power_geometry_panels_p4.rs` /
`power_geometry_incidence_p4.rs` / `power_geometry_eclipse_p4.rs`
(matrix section "Power Geometry: Panels, Attitude Incidence, Conical
Eclipse (P4) Native Cases").

### `power/geometry/panel.rs` — panel specs

- **`PanelSpec { name, normal_b, area_m2 }`** — the frozen spec idiom
  (private fields, `new(...) -> LeibnizResult<Self>` calling
  `validate()`, one getter per field, no serde/PyO3). `normal_b` is the
  per-panel BODY-frame UNIT normal of frozen convention 9, validated
  through the shared `mission::attitude` single homes
  (`validate_unit_vector`, built-in 1e-9 unit tolerance;
  `validate_name`; `validate_finite_positive` for the strictly positive
  `area_m2` in m²). Every rejection names the offending field and
  bound.
- **`PanelArraySpec`** — an ordered multi-panel array: at least one
  panel, a per-member validation cascade (the member's own field
  message surfaces), and DUPLICATE PANEL NAMES REJECTED (mirroring the
  `LoadSpec` duplicate-transmitter rule). `panels()` preserves
  declaration order; `total_area_m2()` is the plain left-to-right area
  sum (deterministic, exact on dyadic areas).

### `power/geometry/pointing.rs` — the CLOSED `PointingSource` enum

Where panel incidence geometry comes from — a CLOSED convention-5 enum;
consumers match exhaustively with no wildcard arm:

- **`TrueAttitude(Arc<dyn AttitudeSource>)`** — true attitude through
  the shared `analysis/adcs` `AttitudeSource` seam (the ONLY attitude
  home; the C9 `AttitudePointing` idiom — code against the trait).
- **`AnalyticSunTracking`** — the exact legacy C7 `SunTracking`
  semantics: incidence exactly `1.0` (darkness enters only through the
  shadow factor).
- **`AnalyticBodyFixedLvlh { normal_lvlh }`** — the legacy LVLH-fixed
  array normal (frozen M4 RSW triad), delegating to the
  `lvlh_incidence` single home below.

**FROZEN attitude-first selection rule** (the
`PointingSource::attitude_first(attitude, analytic)` constructor):
telemetry wins whenever provided — `Some(source)` yields
`TrueAttitude`; only a run that carries NO attitude source at all
lowers the config-level `SolarArrayPointing` through `from_analytic`
(an EXHAUSTIVE match — a new `SolarArrayPointing` variant fails to
compile until deliberately mapped).

**FROZEN error semantics**: an explicitly provided attitude source that
errors INSIDE its time bounds PROPAGATES the error — never a silent
analytic fallback. Epochs OUTSIDE `time_bounds()` are ALSO a propagated
validation error: `TelemetryAttitudeSource` clamps to the edge node
only within its 1e-6 s containment tolerance
(`ATTITUDE_CONTAINMENT_TOL_S`) and errors farther out. Callers must
sample within bounds; the analytic fallback exists only for runs with
no attitude source at all.

**Documented analytic-variant semantics**: BOTH analytic variants
deliberately IGNORE the per-panel `normal_b` — they reproduce the
legacy C7 single-effective-normal array semantics, which is only
physically meaningful for a SINGLE-panel array (a rigid body cannot
present every face to the sun at once; summing one shared incidence
over multiple panels would over-collect power by up to the panel
count). `evaluate_array_illumination` therefore REJECTS a multi-panel
array combined with an analytic pointing source as a loud validation
`Err` (locked by `p4_multi_panel_analytic_pointing_rejected`); the
single-panel legacy semantics is locked by the translational-only key
test asserting bit-identical incidence under a different panel normal.

**Per-epoch resolve** (`PointingSource::resolve_at(epoch_et_s) ->
LeibnizResult<ResolvedPointing>`): the fallible/interpolating attitude
query happens ONCE per sample epoch; `ResolvedPointing::incidence`
(pure, infallible) then evaluates each panel — so an N-panel evaluator
performs ONE attitude interpolation per sample, not N (bit-identical to
per-panel queries since the source is deterministic; locked by
`p4_attitude_resolved_once_per_sample`). `PointingSource::incidence` is
the one-shot composition of the two.

### `power/geometry/incidence.rs` — the incidence single home

- **`attitude_incidence(q_bi, normal_b, sun_dir_i)`** IS frozen
  convention 9: `incidence = max(0, dot(R(q_bi) · normal_b,
  sun_dir_inertial))`, with `q_bi` the scalar-first Hamilton
  BODY-TO-INERTIAL quaternion rotated through `quat_rotate` (the
  `math/numerics/quaternion.rs` single home — never a second
  implementation). Fail-soft hot path (the `solar_input_w` mirror):
  any non-finite quaternion or vector component returns exactly `0.0`
  — never a panic, never NaN.
- **`lvlh_incidence(normal_lvlh, sc_pos_rel_body_km, sc_vel_i_km_s,
  sun_dir_i)`** is the VERBATIM, BIT-IDENTICAL relocation of the
  `SolarArrayPointing::BodyFixedLvlh` branch previously inlined in
  `power/energy.rs::solar_input_w` — identical float operation order
  (the frozen M4 RSW triad from `rsw_basis_from_rv`, the exact
  nine-term normal rotation, the clamped dot). `solar_input_w` now
  DELEGATES its LVLH incidence sub-step here (the function itself
  still lives in `power/energy.rs` — the single-home doc pointers are
  unchanged); the three bit-frozen goldens (`comms_power_c7`,
  `comms_network_power_n4`, `comms_golden_c10`) plus
  `p4_analytic_fallback_bit_identical_to_c7` prove the delegation is
  bit-identical. Degenerate orbit geometry (radial or angular-momentum
  norm ≤ 1e-12) is guarded FIRST (the `adcs/guidance/modes.rs` idiom —
  `rsw_basis_from_rv` silently returns identity on degenerate input)
  and fails soft to `0.0`. Because the delegation lets that `0.0`
  incidence FLOW through the frozen factor product (the pre-P4 code
  early-returned the literal `0.0` W), `solar_input_w` pins its step-(e)
  product with a trailing `f64::max(0.0, …)`: a validated-but-absurd
  `area_m2` can overflow `irradiance · area` to infinity, and
  `infinity · 0.0` would be NaN without the clamp (a bit-exact no-op for
  every finite product — all factors non-negative; locked by
  `solar_input_zero_incidence_with_overflowing_area_is_zero_not_nan`).

### `power/geometry/illumination.rs` — the per-sample evaluator

**`evaluate_array_illumination(panels, pointing, eclipse_model,
epoch_et_s, geometry) -> LeibnizResult<ArrayIllumination>`** evaluates
one epoch (TDB `et` seconds past J2000; all positions inertial J2000
km) in a frozen order:

0. composition guard: a multi-panel array with an ANALYTIC pointing
   source is a loud validation `Err` (the shared single-effective-normal
   incidence would over-collect power — see the pointing section);
1. fail-soft translational guard (below);
2. sun direction and range with the EXACT `energy.rs` `solar_input_w`
   step-(b) operation order (`sub3`, `norm3`, `scale3` with `1.0 / d`),
   so incidence inputs match the legacy path bit-for-bit;
3. pointing resolved ONCE at the sample epoch
   (`PointingSource::resolve_at` — one attitude interpolation per
   sample, not per panel), then per-panel incidence in `panels()`
   declaration order — attitude errors PROPAGATE and fail the whole
   sample loudly (`Err`), per the no-silent-fallback rule;
4. shadow fraction via `environment/eclipse::shadow_fraction` ONLY —
   the single shadow-math home; no shadow geometry is ever re-derived
   in `power/` (locked bit-exactly by
   `p4_eclipse_selector_reuses_environment_home`);
5. `effective_area_m2` as the plain left-to-right sum over panels of
   `area_m2 · incidence` (the shadow fraction is reported separately,
   NOT folded in).

`ArrayIllumination` carries `sun_range_km` (feeds the P6 inverse-square
irradiance), `shadow_fraction` (`nu` in [0, 1]), the per-panel
`incidence` vector, and `effective_area_m2`.

**Eclipse-model selector**: `EclipseModel::Cylindrical` is the FROZEN
v1 regression default (the P6 march defaults to it — the C7 behavior);
`EclipseModel::Conical` is opt-in and reaches the
`environment/eclipse::conical_shadow_fraction` single home (smooth
umbra/penumbra from finite sun/body apparent radii;
`SolarSampleGeometry.sun_radius_km` feeds it — the conical model
ONLY). CENTRAL-BODY occultation only, matching the existing C7
behavior; multi-body occultation stays explicitly deferred (v2).

**Zeroed-illumination fail-soft contract** (degenerate TRANSLATIONAL
geometry — the mirror of `solar_input_w`): a non-finite position /
velocity / radius, or a degenerate spacecraft-to-sun range (≤ 1e-12
km), returns `Ok` with the ZEROED illumination — `sun_range_km =
f64::INFINITY` (so a downstream inverse-square
`solar_irradiance_w_m2` evaluates to exactly `0.0` W/m²: finite over
infinity is positive zero in IEEE 754), `shadow_fraction = 0.0`, zero
incidence per panel, `effective_area_m2 = 0.0`. Zero collectable power,
never a panic, never NaN. ATTITUDE errors are deliberately NOT
fail-soft — they fail the sample via `Err` (above).

### P4 determinism

No RNG anywhere; two identical evaluator calls are bit-identical on
every f64 field including each per-panel incidence entry (`to_bits`
tolerance 0, locked by `p4_evaluator_determinism_bit_identical` on a
non-trivial true-attitude / slerp-interior / conical-penumbra fixture).

### P4 scope boundary

PURE GEOMETRY ONLY — no service, no march, no telemetry. NO service
consumes `PanelArraySpec` / `PointingSource` yet: SERVICE consumption
arrives with the P6 march (`power/simulation/`), and the legacy
`SolarArraySpec` area/pointing path is still what the comms data-flow
march consumes today (through the unchanged
`power/energy.rs::solar_input_w`). `ElectricalPowerSpec` deliberately
still carries no geometry block. The only landed production-path
changes are the internal bit-identical `lvlh_incidence` delegation
inside `solar_input_w` and its step-(e) never-NaN product clamp (a
bit-exact no-op for every finite product).

## Load Timeline Composition (P5)

P5 landed `native/core/src/power/loads/` (`mod.rs` + `interval.rs` +
`timeline.rs` + `modes.rs` + `comms_transmit.rs` + `payload.rs` +
`adcs.rs`): per-source named load channels composed onto one explicit
march grid with an exact total — the load side the P6 march will feed
into the EPS solve. Every public item is re-exported at both the
`native_core::power::loads` module root and the `native_core::power`
root. Fully deterministic (no RNG; bit-identical replay locked per
source and for the whole composition). Guarded by the six
separate-crate integration files
`native/core/tests/power_loads_intervals_p5.rs` /
`power_specs_actuators_p5.rs` / `power_loads_timeline_p5.rs` /
`power_loads_comms_payload_p5.rs` / `power_loads_adcs_p5.rs` /
`power_loads_integration_p5.rs` (matrix section "Power Load Timeline
Composition (P5) Native Cases").

### `power/loads/` module map

- **`interval.rs`** — the grid/interval primitive home: `MarchGrid`
  (explicit `start_et_s` / `step_s` / `sample_count` grid; `time_at(i)`
  uses the frozen PRODUCT rule `start + i as f64 * step`, never
  repeated addition), the half-open `TimeInterval` (start-inclusive,
  end-exclusive; empty and reversed intervals rejected),
  `validate_disjoint_sorted` (strictly increasing starts, no overlap —
  TOUCHING intervals are legal because ends are exclusive, mirroring
  the `transmit_gate_events` rule), `quantize_interval` /
  `interval_flags` (the frozen quantization rule below), and
  `zoh_resample_index` (the out-of-span-aware ZOH resampler below).

- **`timeline.rs`** — the composition core: the CLOSED `LoadSource`
  enum (`Base { load_w }` / `Modes` / `CommsTransmit` / `AdcsActuators`
  / `PayloadDuty` — exhaustive matches, no wildcard arms; a new variant
  fails to compile until handled everywhere), the frozen
  `channel_name()` single home, the named per-sample `LoadChannel`, and
  `LoadTimeline::compose(grid, sources)` which evaluates every source
  in declaration order, defensively re-checks each returned series
  (length, finite, non-negative), rejects duplicate channel names (the
  `LoadSpec` duplicate-transmitter mirror), and builds the exact total.
  `LoadTimeline::validate()` re-checks the whole invariant set
  including the 1e-12-relative total-vs-re-sum identity.

- **`modes.rs`** — the mode-schedule source: `ModeScheduleSpec` holds a
  named `(mode, load W)` table plus `ModeWindow` occupancies. Validation
  requires at least one mode, unique non-empty mode names, finite
  non-negative wattages, every window referencing a known mode, and a
  sorted NON-OVERLAPPING schedule (an overlapping mode schedule is a
  loud validation error; touching windows are legal). Evaluation writes
  each window's wattage into its quantized samples; uncovered samples
  are 0.0 W.

- **`comms_transmit.rs`** — the comms-transmit source:
  `CommsTransmitSource` applies a per-transmitter constant load over
  half-open transmit intervals, built either `from_schedule` (explicit
  intervals) or `from_telemetry` (the `CommsTelemetry` analysis
  contract — NEVER the `comms/` domain, per the layering rule). The
  wattage single home is `mission::power::LoadSpec::transmit_load_w`
  — a transmitter with no `transmit_loads_w` entry is a validation
  error naming it (the comms power gate f4 mirror), and the value is
  never re-derived. `transmit_intervals_from_telemetry` is the frozen
  telemetry-to-interval derivation (below).

- **`payload.rs`** — the payload duty source: `PayloadDutySource`
  (name, active draw W, disjoint sorted duty windows).
  `from_payload(&PayloadSpec, windows)` returns `Ok(None)` when the
  spec declares no `power_w` — the params-present rule below — and
  otherwise delegates to `new` with the payload's own name. Exactly
  `0.0` W is a legal draw (a zero channel), distinct from `None` (no
  channel at all).

- **`adcs.rs`** — the ADCS actuator source: `AdcsActuatorSource`
  derives reaction-wheel motor power and magnetorquer coil power from
  the `AdcsTelemetryView` analysis contract plus the mission electrical
  spec single homes. The two formula homes live here:
  `wheel_electrical_power_w` (`P = |τ·ω| / motor_efficiency +
  idle_power_w`) and `mtq_coil_power_w` (`P = (m / k)² · R`). MTQ
  dipole commands arrive via the explicit sample-major
  `MtqDipoleSeries` (the scoped deferral below). Construction rejects
  wheel-count mismatches, absent wheel channels when wheels are
  supplied, NON-UNIFORM telemetry time grids WHEN wheels are supplied
  (the wheel path is the only consumer of the telemetry time grid; the
  check is the single-home `uniform_grid_step` in `interval.rs`, whose
  tolerance carries an epoch-ulp term so genuinely uniform
  product-rule grids at fractional et epochs pass, naming the first
  offending index — `AdcsTelemetryView` only guarantees strictly
  increasing times, and ZOH resampling needs a uniform step; MTQ-only
  sources resample the `MtqDipoleSeries`' own grid and place NO
  sample-count or uniformity requirement on the telemetry times),
  magnetorquers without a dipole series (configs stay honest), series
  coils lacking electrical params (naming the coil), coil-count
  mismatches, and a source with NO contributing path at all (no wheel
  with electrical params and no MTQ series — "should be omitted").

### The FROZEN quantization rule

Interval-to-grid quantization is single-homed in
`interval.rs::quantize_interval` and shared by every windowed source
(modes, comms transmit, payload): sample `i` is active iff the
half-open `[start, end)` covers grid NODE `t_i` (decisions at step
START — frozen convention 4). The computation runs on RELATIVE offsets
— `rel = (edge − grid.start) / step`, the epoch-magnitude subtraction
happening exactly ONCE per edge, never on absolute per-sample times
(the documented et-scale ulp lesson from `zoh_source_index`). Each
ratio is snapped to its nearest integer with the single-home snap
tolerance `SAMPLE_GRID_SNAP_REL_TOL` (relative, with `abs()` on the
nearest because offsets here can be negative), then BOTH indices are
ceilings of the snapped relative offsets: `first = ceil(rel_start)` (a
start exactly on node `k` includes `k` — start-inclusive) and
`end_exclusive = ceil(rel_end)` (an end exactly on node `m` excludes
`m` — end-exclusive), clamped to the grid in f64 before casting. When
`end_exclusive <= first` the interval quantizes to NOTHING — this is
how a window narrower than the step that sits strictly BETWEEN two
nodes activates no sample at all, while an equally narrow window
containing one node activates exactly that sample. Degenerate
node-straddle rescue: when BOTH edges snap to the SAME node `k` (a
window narrower than the snap tolerance centred near a node), the
snapped pair alone would be the empty range `(k, k)` — the RAW ratios
decide instead: the window covers node `k` iff
`rel_start <= k < rel_end`, quantizing to `(k, k + 1)`, while a
sub-tolerance window entirely on one side of the node still yields
`None`. A payload window and
a mode window with identical `TimeInterval` endpoints therefore
activate the identical sample-index set across sources (locked by
`d_identical_windows_quantize_to_identical_sample_sets_across_sources`).

### The grid-math relocation (P0 idiom)

The comms ZOH grid trio — `sample_count`, `zoh_source_index`, and the
snap tolerance `SAMPLE_GRID_SNAP_REL_TOL` — was relocated VERBATIM from
`comms/link/service.rs` to the new single home
`math/numerics/grid.rs`, with comms re-importing the trio through
`comms/link/service.rs` (a `pub(crate) use`), exactly the P0
solar-constant relocation idiom. This exists so `power/loads` can reuse
the frozen comms ZOH semantics WITHOUT importing `comms/` (frozen
layering rule 7: `power/` never imports `comms/`). Zero arithmetic
change — the three bit-identity goldens (`comms_power_c7`,
`comms_network_power_n4`, `comms_golden_c10`) enforce that the
relocation is byte-neutral.

### FROZEN channel names + total summation order

`LoadSource::channel_name()` is the single home of the frozen names:
`base`, `modes`, `comms:{transmitter}` (e.g. `comms:x-band`),
`adcs_actuators`, `payload:{name}` (e.g. `payload:cam`). Duplicate
channel names are rejected at compose time. `total_w[i]` is the plain
LEFT-TO-RIGHT sum over channels in source DECLARATION ORDER at every
sample — the exactness contract behind the 1e-12 sum identity and
bit-identical replay (the same idiom as the P4 effective-area sum). An
empty source list is legal: no channels, all-zero total.

### The params-present rule

A load term contributes only when its electrical parameters are
present; absence is never silently zero-filled at the spec level:

- a reaction wheel whose `electrical()` is `None` contributes exactly
  0.0 W (other wheels in the same source still count) — but a source
  with NO contributing path at all is rejected outright;
- a `PayloadSpec` without `power_w` yields NO source (`from_payload`
  returns `Ok(None)`), not a zero channel;
- an explicit `MtqDipoleSeries` requires electrical params on EVERY
  coil — a series coil lacking `MtqElectricalSpec` is a loud config
  error naming the coil (an explicitly-supplied command series with an
  unusable coil is a config bug, not a zero).

### Wheel-speed derivation + regenerative-braking clamp

`AdcsTelemetryView` carries NO wheel-speed channel (recon truth): the
wheel angular rate is DERIVED as `ω = wheel_momentum_nms /
ReactionWheelSpec::rotor_inertia_kg_m2` (h = J·ω), with per-wheel
applied torque read from the `wheel_torque_nm` channel (both channels
sample-major flat, `sample * wheel_count + wheel`). The `abs()` in
`wheel_electrical_power_w` IS the frozen regenerative-braking clamp:
when `τ·ω < 0` the wheel decelerates and returns mechanical power, but
v1 still charges the full `|τ·ω| / η` electrical draw — regenerated
energy is NOT credited back to the bus (locked bitwise by
`b_regen_braking_clamp_gives_bitwise_identical_power`). Note
`idle_power_w` is drawn whenever the telemetry covers the sample — a
powered wheel idles even at zero torque.

### SCOPED DEFERRAL: telemetry-driven magnetorquer power

`AdcsTelemetryView` carries NO magnetorquer dipole channel, so
telemetry-driven MTQ power is deferred: dipole commands arrive via the
explicit `MtqDipoleSeries` input (sample-major flat, own uniform grid
on the run timeline, no epoch rebasing, magnitudes deliberately NOT
clamped against `max_dipole_a_m2` — the series is recorded truth data,
not a command to saturate here). When the telemetry SoA grows a dipole
channel, the derivation slots in beside the wheel path.

### Out-of-span 0 W + the one-full-step run-end rule

ZOH resampling of an external uniform series (the ADCS telemetry grid,
the MTQ dipole series) onto the march grid uses
`interval.rs::zoh_resample_index`, whose out-of-span contract is
deliberately DIFFERENT from the comms `zoh_source_index` (which clamps
to the series end because comms grids are co-extensive by
construction): a march sample BEFORE the source span or AT-OR-BEYOND
the end of the last covered source step returns `None` — there is no
data there, and the load composition treats it as exactly 0.0 W (never
an extrapolated hold).

Telemetry-derived transmit intervals follow the matching energy-side
rule: `transmit_intervals_from_telemetry` collapses maximal
`link_closed AND NOT gated` runs `j0..j1` with `j1 < n - 1` into
`[times_s[j0], times_s[j1] + step)` — an interior run's end extends
ONE FULL ZOH step past the last true node, because telemetry sample
`j` is ZOH-active over `[t_j, t_j + step)`. FINAL-sample exception
(frozen C7 semantics): the producing C7 flow simulates NO step after
the final telemetry sample and records base-only, ungated load there
(`comms/simulation/flow.rs`), so a run reaching sample `n - 1` ends AT
`times_s[n - 1]` (half-open — the final node carries no transmit
energy) and a run of only the final sample yields no interval;
extending past the final node would book one telemetry step of energy
the comms simulation never drew. The interior rule deliberately
DIFFERS from `TransmitGateEvent::from_flags`
(`analysis/comms/telemetry.rs`), which ends AT the last true node:
that type is a reporting artifact, this one is an energy interval —
dropping an interior run's last step width would under-count transmit
energy by one full step per run. `gated` means the optional
`transmit_gated` channel is present (non-empty) AND vetoes the
sample — frozen C7 semantics: a gated sample means power vetoed that
whole step's drain, never link closure; an empty channel means the
power group is absent and nothing is gated. The telemetry grid must be
UNIFORM per the single-home `uniform_grid_step` check in `interval.rs`
(at least 2 samples; every consecutive difference matching the first
within `UNIFORM_GRID_REL_TOL` = 1e-9 relative to the step PLUS an
epoch-ulp slack of a few `f64::EPSILON · max|t|` — telemetry times
come from the frozen product rule at absolute et epochs, so a
genuinely uniform grid's consecutive differences jitter at the epoch
ulp, ~1.19e-7 s near et = 8e8 s; the first offending index is named)
since `CommsTelemetry` only guarantees strictly increasing times. The
canonical step handed to interval construction and ZOH resampling is
the span average `(times_s[n-1] - times_s[0]) / (n - 1)`, not the
ulp-polluted first difference.

### New optional electrical spec params (back-compat)

P5 added optional electrical parameter groups to the mission spec
single homes, all defaulting to ABSENT so every existing constructor
call keeps compiling and validating unchanged:

- `ReactionWheelSpec.electrical: Option<WheelElectricalSpec>` —
  `WheelElectricalSpec { motor_efficiency, idle_power_w }`
  (`motor_efficiency` a fraction in the frozen half-open (0, 1] via
  the `mission::power` fraction validator; `idle_power_w` finite
  non-negative); attached via `with_electrical` (re-runs the aggregate
  validate), read via `electrical()`;
- `MagnetorquerSpec.electrical: Option<MtqElectricalSpec>` —
  `MtqElectricalSpec { moment_constant_a_m2_per_a, resistance_ohm }`
  (both finite strictly positive), same `with_electrical` /
  `electrical()` idiom;
- `PayloadSpec.power_w: Option<f64>` — finite non-negative (exactly
  `0.0` accepted), attached via `with_power_w`, read via `power_w()`.

The five-arg `ReactionWheelSpec::new`, three-arg
`MagnetorquerSpec::new`, and one-arg `PayloadSpec::new` constructors
default every group to `None` (locked by the
`*_constructor_defaults_*` cases in `power_specs_actuators_p5.rs`).
The formula homes stay in `power/loads/adcs.rs` — the spec types are
pure configuration.

### P5 deferrals (explicit)

- **Telemetry-driven MTQ power** — no dipole channel in
  `AdcsTelemetryView`; the explicit `MtqDipoleSeries` is the v1 input
  (scoped deferral above).
- **Per-payload telemetry duty derivation** — payload duty windows are
  explicit `TimeInterval` inputs; no payload activity telemetry channel
  exists to derive them from.
- ~~**Load channels in the power telemetry SoA**~~ — CLOSED in P6:
  `PowerTelemetry.load_channels` carries the per-source REQUESTED
  channels under the frozen P5 names and `load_p_w` the SERVED total;
  the P6 service composes and consumes `power/loads` — see
  "Standalone Power Service and Analysis Layer (P6)".

## Standalone Power Service and Analysis Layer (P6)

P6 landed the standalone power simulation — a POST-HOC deterministic
march over a completed trajectory / `SimulationRun`, per the frozen P0
architecture decision (never a kernel component): the march + service
home `native/core/src/power/simulation/` (`mod.rs` + `march.rs` +
`service.rs`), the analysis layer `native/core/src/analysis/power/`
(`mod.rs` + `telemetry.rs` + `metrics.rs`), and the run bridge
`native/core/src/simulation/power.rs`. Every public power item is
re-exported at both the `native_core::power::simulation` module root
and the `native_core::power` root; the analysis items at the
`native_core::analysis::power` root. Fully deterministic (no RNG;
bit-identical replay locked by `march_determinism_bit_identical` and
`service_two_identical_runs_bit_identical`). Guarded by the five
separate-crate integration files
`native/core/tests/power_analysis_telemetry_p6.rs` /
`power_analysis_metrics_p6.rs` / `power_simulation_march_p6.rs` /
`power_simulation_service_p6.rs` / `power_run_adapter_p6.rs` (matrix
section "Standalone Power Service and Analysis Layer (P6) Native
Cases").

### `power/simulation/service.rs` — the service boundary

`PowerSimulationService::simulate(request, ctx)` (`ctx` BY VALUE with
an elided lifetime — the `CommsDataFlowService::simulate` idiom)
validates, resolves the environment and attitude, composes loads,
marches the selected fidelity tier, and returns
`PowerSimulationResponse { telemetry: PowerTelemetry }` — deliberately
NO summary block: every derived number is an `analysis/power` metric
BY DESIGN (see the deferred list). `PowerSimulationRequest` fields
(order scaffold-FROZEN):

- **`state_provider: Arc<dyn StateProvider>`** — the trajectory state
  source (J2000 km, km/s — the comms solar-precompute seam).
- **`central_body: String`** — the registry name of the central
  (occulting) body sitting at the PROVIDER's coordinate origin; the
  march resolves BOTH it and `"sun"` in `ctx.bodies()`.
- **`time_span: (f64, f64)`** — ABSOLUTE TDB seconds past J2000 (et).
  Containment inside the provider's `time_bounds()` is REQUIRED —
  unlike the comms march — because the `Trajectory` `StateProvider`
  clamps out-of-span queries SILENTLY (see the deferred list).
- **`step_s`** — the ZOH grid step in seconds.
- **`power: Option<PowerSubsystem>` +
  `spacecraft: Option<Spacecraft>`** — resolved through the SINGLE P3
  precedence home `mission/power/mod.rs::resolve_power_subsystem`: the
  EXPLICIT field wins, `Spacecraft::power` is the fallback, and
  NEITHER present is a loud validation error
  (`service_precedence_explicit_power_wins_and_spacecraft_fallback`).
- **`attitude: Option<Arc<dyn AttitudeSource>>`** — attitude ONLY
  through the shared `analysis/adcs` seam (frozen convention 9;
  attitude-first, the P4 rule).
- **`panels: Option<PanelArraySpec>`** — the P4 per-panel body-frame
  geometry.
- **`eclipse_model: EclipseModel`** — the P4 selector (cylindrical
  frozen regression default, conical opt-in; single home
  `environment/eclipse`).
- **`loads: Option<Vec<LoadSource>>`** — the P5 sources; `None`
  defaults to a SINGLE `Base` source at the resolved subsystem's
  `LoadSpec::base_load_w` (`service_load_channels_and_default_base`).

The request implements `Validatable` with a FROZEN rule order (frozen
in the `service.rs` module doc; every rejection a `Validation` error
naming the offending field): span/step numerics and containment, the
`MAX_POWER_SIM_SAMPLES = 1_000_000` sample cap — a MIRROR of the comms
data-flow cap, declared as a NEW const because `power/` never imports
the comms home — subsystem resolution/precedence, and the tier ×
geometry composition rules (the tier-semantics section below).

### The FROZEN simulate order

`PowerSimulationService::simulate` executes exactly this order:

1. **Grid** — an explicit `MarchGrid` over the span, the sample count
   through the `math/numerics/grid.rs` `sample_count` single home (the
   frozen comms ZOH semantics), capped by `MAX_POWER_SIM_SAMPLES`
   (`service_sample_cap_rejected`).
2. **Bodies** — ONE registry lookup EACH for the central body and the
   sun, never per sample; a missing body is a loud error
   (`service_rejects_missing_bodies`).
3. **Pointing** — `PointingSource::attitude_first(attitude, analytic)`
   over the resolved subsystem's `SolarArrayPointing` (the P4 frozen
   attitude-first rule; no-silent-fallback error semantics).
4. **Panels** — an explicit `PanelArraySpec` is used as given; `None`
   synthesizes a DEFAULT SINGLE panel carrying the legacy
   `SolarArraySpec::area_m2` with a PLACEHOLDER normal, legal ONLY on
   the analytic paths (which ignore `normal_b`, the P4 rule) and
   BARRED from the true-attitude path
   (`service_rejects_true_attitude_without_panels`) — a placeholder
   normal under a real attitude would be silently wrong geometry.
5. **Loads** — `LoadTimeline::compose(grid, sources)` (the P5
   composition; channels + exact total feed the march and telemetry).
6. **Per-sample geometry** — `evaluate_array_illumination` (the P4
   single home) plus `solar_irradiance_w_m2` (the P0 inverse-square
   home) at every grid node.
7. **Frozen factor orders** — the ENERGY tier recomposes the C7
   `solar_input_w` factor order `irradiance · area · cell_efficiency ·
   incidence · nu` strictly left-to-right from the evaluator outputs,
   BIT-FOR-BIT equal to the legacy C7 path on analytic + cylindrical
   configs (the P4 recomposition idiom;
   `service_energy_tier_matches_direct_march_bit_identical`); the
   ELECTRICAL tier feeds `g_effective = irradiance ·
   (effective_area_m2 / total_area_m2) · nu` — the AREA-WEIGHTED mean
   incidence — into `ElectricalMarchInput.g_effective_w_m2` (the
   per-panel electrical mismatch, see the deferred list).
8. **Tier march** — `energy_balance_march` / `electrical_march` by
   EXHAUSTIVE match on `PowerModelFidelity` (no wildcard arm).
9. **Telemetry assembly** — the SoA channels, the per-source load
   channels under the frozen P5 names, and the grid-quantized
   `LoadShedEvent`s.
10. **Defensive re-validate** — the assembled telemetry passes
    `PowerTelemetry::validate()` before the response returns
    (`service_response_telemetry_validates`).

### `power/simulation/march.rs` — the two tier marches

- **`energy_balance_march(EnergyMarchInput) → EnergyMarchOutput`** —
  the `EnergyBalance` tier: the EXACT bit-frozen C7 `battery_step_wh`
  recurrence over the grid, locked bit-identically against a manual
  `battery_step_wh` loop
  (`energy_march_replay_matches_manual_battery_step_wh_loop_bit_identical`).
  Input: `battery: &BatterySpec`, `initial_battery_wh`, ZOH
  `array_p_w` / `load_w` series, `step_s`. Output: the `battery_wh`
  series plus the derived `soc` (frozen convention 2 —
  `battery_wh = soc · capacity_wh`). Clamps to
  `[floor_wh, capacity_wh]` with the frozen assignment form
  (`energy_march_clamps_at_capacity_and_floor`).
- **`electrical_march(ElectricalMarchInput) →
  ElectricalMarchOutput`** — the `Electrical` tier: one
  `EpsModel::step` (the P2 frozen ten-step solve) per sample on
  step-START state. Input: the P1/P2 models (`SolarArrayModel`,
  `BatteryPackModel`, `EpsModel`, `Option<&FlatPlateThermalModel>` +
  `t_ref_k`), the effective-irradiance and load series,
  `initial_soc`, `step_s`. Output: the full electrical channel set
  (`soc`, `battery_v`, `battery_i_a`, `bus_v`, `array_p_w`,
  `load_p_w`, `shunt_p_w`, `loss_p_w`, `battery_p_w`, `array_temp_k`,
  `shed`) satisfying the frozen convention-3 balance identity at every
  step (1e-12 relative,
  `electrical_march_balance_identity_per_step_and_summed`).

### Tier semantics in the P6 march

- **`EnergyBalance`** — the bit-frozen C7 `battery_step_wh` recurrence
  and NOTHING else: the tier NEVER sheds (the C7 math has no shed
  concept — all-false `shed`, empty `shed_events`), the OPTIONAL
  ELECTRICAL telemetry group stays EMPTY, and a request combining the
  energy tier with `attitude` or `panels` is REJECTED — the tier IS
  the frozen analytic C7 path
  (`service_rejects_energy_tier_with_attitude_or_panels`).
- **`Electrical`** — the P1/P2 component models built through the P3
  `from_spec` single homes. The EPS step is evaluated at EVERY sample
  on step-START state — INCLUDING the final sample, whose reported
  channels are its step-START solve and whose `soc_next` is DISCARDED
  (no step follows it; `electrical_march_final_sample_step_evaluated`).
  The array temperature series uses the FROZEN initial condition —
  radiative equilibrium at the FIRST sample's absorbed flux — followed
  by the exact exponential ZOH update per step, or holds a CONSTANT
  `t_ref_k` when the subsystem carries no `ArrayThermalSpec`
  (`electrical_march_thermal_series_exact`).

### `analysis/power/telemetry.rs` — the telemetry contract

`PowerTelemetry` is a SoA (field order scaffold-FROZEN): `times_s`,
`soc`, `battery_v`, `battery_i_a`, `bus_v`, `shunt_p_w`, `array_p_w`,
`solar_incident_w`, `load_p_w`, `load_channels`, `shadow_fraction`,
`incidence`, `shed`, `shed_events`. The `shadow_fraction` channel
carries the P4 evaluator's visible-sun fraction `nu` in [0, 1] (1.0
fully lit, 0.0 umbra — the convention the metrics eclipse detection is
written against).

- **The OPTIONAL ELECTRICAL group**: `battery_v` / `battery_i_a` /
  `bus_v` / `shunt_p_w` follow the empty-Vec-means-absent convention
  (the `CommsTelemetry` C7 power-group mirror) — present iff ANY of
  the four is non-empty, and then ALL FOUR must be fully populated; a
  PARTIAL group rejects naming the short channel
  (`telemetry_rejects_partial_electrical_group`). The `EnergyBalance`
  tier leaves all four EMPTY
  (`telemetry_energy_tier_shape_validates`). `battery_i_a` is the
  only SIGNED electrical channel (positive = CHARGING, frozen
  convention 3).
- **SERVED vs REQUESTED loads**: `load_p_w` is the SERVED total load
  (0 on shed steps in the Electrical tier) while `load_channels`
  (`PowerLoadChannel { name, power_w }`) carry the REQUESTED
  per-source P5 channels under the FROZEN P5 names (`base`, `modes`,
  `comms:{transmitter}`, `adcs_actuators`, `payload:{name}`) —
  documented at the contract, never re-derived (analysis never
  imports the `power/` domain). `validate()` deliberately does NOT
  cross-check the channel sum against `load_p_w` (they legitimately
  disagree on shed steps) nor `shed_events` against `shed` — both are
  producer invariants tested at the march level.
- **`LoadShedEvent::from_flags(times_s, shed)`** collapses maximal
  contiguous shed runs into grid-quantized
  `[start_et_s, end_et_s]` events — the
  `TransmitGateEvent::from_flags` idiom mirrored VERBATIM (a
  single-sample run has `start == end`;
  `load_shed_event_from_flags_oracles`).
- **`validate()` rules in FROZEN order**: (1) `times_s` non-empty,
  finite, strictly increasing; (2) required channels (`soc`,
  `array_p_w`, `solar_incident_w`, `load_p_w`, `shadow_fraction`,
  `incidence`, `shed`) length-parity plus finiteness, with `soc` /
  `shadow_fraction` / `incidence` in [0, 1] and the power channels
  non-negative; (3) the electrical group all-or-nothing; (4) load
  channels with non-empty UNIQUE names and parallel finite
  non-negative samples; (5) `shed_events` finite, `start <= end`,
  inside the sampled span, strictly ordered and disjoint (the
  mirrored `TransmitGateEvent` rule set of `CommsTelemetry`).

### `analysis/power/metrics.rs` — derived metrics

The FROZEN ZOH energy rule (the module-doc single home): step `i` (for
`i` in `0..=n-2`) contributes `channel[i] · (times_s[i+1] −
times_s[i])` watt-seconds; the FINAL sample contributes NOTHING — no
step follows it (the comms final-sample convention; locked
bit-identically by `final_sample_contributes_no_energy`); `Wh = Ws /
3600` through a locally mirrored `SECONDS_PER_HOUR` (never an import
from `power/`). Metrics deliberately do NOT call
`PowerTelemetry::validate` — each performs its OWN minimal shape
guards naming the channel (`metrics_reject_shape_mismatch`).

- **`min_soc`** → `MinSoc { soc, epoch_et_s, sample_index }`; ties
  resolve to the FIRST occurrence (strict `<` scan in index order).
- **`dod_margin(telemetry, soc_floor)`** = `min_soc − soc_floor`.
  `soc_floor` is an EXPLICIT parameter the CALLER derives from
  `BatterySpec::soc_floor` (the frozen convention-2 single home —
  never re-derived here); it must be finite, at least 0.0, strictly
  below 1.0.
- **`per_orbit_energy_balance(telemetry, orbit_period_s)`** — the
  orbit period is an EXPLICIT parameter; each step is assigned by its
  step-START time (`floor((t_i − t_0) / period)`, plain floor, no
  snapping); `array_wh` / `load_wh` / `net_wh` per orbit window with
  NOMINAL window bounds `t_0 + k · period`; a trailing PARTIAL orbit
  is included with its actual step coverage.
- **`worst_eclipse`** → `Option<EclipseStats>`: an eclipse sample has
  `shadow_fraction` strictly below 1.0; maximal runs collapse with
  grid-quantized durations (`times_s[last] − times_s[first]`); the
  worst run is the LONGEST, ties resolving to the EARLIEST;
  `worst_depth = 1 − min nu` over the run; `Ok(None)` on an
  eclipse-free span.
- **`per_source_energy_shares`** — per-channel Wh in declaration
  order plus `fraction = energy / total`; a ZERO total gives ZERO
  fractions (never NaN).
- **`battery_throughput_fec`** — `FEC = Σ |Δsoc| / 2` summed plain
  left-to-right (the P9 FEC precursor; exact on the sawtooth oracle).

### The P6 layering freeze

`analysis/power` imports NOTHING from the `power/` domain — the mirror
of the comms-analysis rule, enforced by the comment/string-stripped
source scan `analysis_power_layering_source_audit`
(`power_analysis_telemetry_p6.rs`); the constants and names it needs
(`SECONDS_PER_HOUR`, the frozen P5 channel names) are mirrored
locally, never imported. On the domain side, `power/simulation`
reaches `Context` / `Validatable` / `Validated` ONLY through the
`crate::analysis` root re-exports (the P1 error-type seam extended in
the P6 scaffold — same items, a re-export, never a second home;
`crate::runtime` stays outside the frozen convention-7 allow-list).

### The run bridge (`simulation/power.rs`)

`SimulationRunPowerAdapter<'run>` mirrors `SimulationRunCommsAdapter`
(`simulation/comms.rs`) and lives OUTSIDE the `power/` layering audit
tree (it may import `dynamics` / `runtime` / `simulation` freely;
attitude still flows ONLY through the `analysis/adcs` seam).
`SimulationRun::power_analysis()` borrows the run through it
(`power_analysis_method_borrows`).

- **`spacecraft_run` / `trajectory`** — id lookups failing LOUDLY: a
  missing spacecraft id and a missing trajectory component (the error
  says to attach one) are validation errors, mirroring the comms
  adapter.
- **`state_provider_arc`** — the canonical trajectory cloned ONCE
  into an owned `Arc<dyn StateProvider>` (the
  materialize-at-the-request-boundary compromise of the comms
  adapter's owned trajectory fields).
- **`central_body`** — `let`-`else` on `FrameOrigin::CentralBody`
  (the exact comms power-precompute guard, single-homed in
  `trajectory_central_body`): the occulting body sits at the
  trajectory frame origin, so any other origin is a loud rejection
  (`adapter_non_central_body_origin_is_loud`).
- **`with_run_state(id, request)`** — fills `state_provider` +
  `central_body` on the request from the run
  (`with_run_state_fills_request_fields`).
- **`attitude_source(id, epoch_et_s)` /
  `attitude_samples_to_source`** — the ALL-OR-NOTHING rule: every
  sample carrying attitude builds a `TelemetryAttitudeSource`
  (bit-exact at node epochs), every sample without attitude returns
  `Ok(None)` (the analytic-pointing fallback applies downstream —
  translational-only lanes), and MIXED presence or a
  times/attitudes length mismatch is a loud validation error — an
  inconsistent run must not silently drop attitude (the
  no-silent-fallback rule). `epoch_et_s` is an EXPLICIT caller
  parameter (see the deferred list).

## Coupled Comms Transmit-Gate Upgrade (P7)

P7 generalized the comms march power hook behind a per-step trait,
selected per fidelity tier by the comms service, deleted the P0
re-export shim, added the two OPTIONAL electrical telemetry channels
(`soc` / `bus_v`), and upgraded the N4 network path to spec-driven
per-node initial SoC — while the three bit-identity goldens
(`comms_power_c7.rs`, `comms_golden_c10.rs`,
`comms_network_power_n4.rs`) pass UNCHANGED, proving the trait
relocation of the `EnergyBalance` tier is bit-identical.

### `power/simulation/transmit.rs` — the `TransmitPowerModel` trait

`native/core/src/power/simulation/transmit.rs` is the single home of
the per-step transmit power algorithm the comms data-flow march
consumes (re-exported at `power::simulation` and the `power::` root).
The FROZEN trait shape:

- `sample_count()` — the march grid length (steps + 1 terminal
  sample; the `sample_count` / `zoh_source_index` single-home
  semantics);
- `step(index, transmit_requested)` → `TransmitPowerStep {
  transmit_allowed, sample }` — called once per step `index` in
  `0..sample_count − 1`, in order, exactly once each; the gate is
  decided at step START and held across the whole step (ZOH), and the
  internal battery state advances across the step;
- `final_sample()` → `TransmitPowerSample` — the terminal grid point;
  no step follows it, so no gate decision is taken (the frozen C7
  final-sample rule).

`TransmitPowerSample` carries `battery_wh` (state at the sample START,
before any update — the C7 state-at-sample rule), `load_w` (the
composed step load), and the OPTIONAL electrical channels
`soc: Option<f64>` / `bus_v: Option<f64>` (`None` on the energy tier).
Fully deterministic — no RNG; bit-identical replay is a test invariant
(`p7_transmit_models_deterministic_replay`).

### `EnergyBalanceModel` — the bit-frozen C7 impl

`EnergyBalanceModel::new(PowerFlowInput, step_s, sample_count)` wraps
the EXACT bit-frozen C7 math (`power/energy.rs` single homes:
`transmit_gate_allows`, `battery_delta_wh`, `battery_step_wh`) behind
the trait. Its `step` executes EXACTLY the float operations the
pre-P7 inline power block of `comms/simulation/flow.rs` executed per
step, in the same order: the frozen gate rule evaluated
UNCONDITIONALLY on the step-START state, `transmitting =
transmit_requested && allowed`, the exact C7 load composition
`base_load_w + (transmit_load_w when transmitting else 0.0)`, the
PRE-update `battery_wh` emission, and the clamped `battery_step_wh`
update with the VERBATIM pre-P7 overflow rejection on a non-finite
unclamped intermediate. Construction carries the five power
validation checks moved VERBATIM (byte-identical `data-flow power ...`
message strings) from the pre-P7 `DataFlowSim::run` — battery
validation, `initial_battery_wh` within the CLOSED
`[floor_wh, capacity_wh]`, non-negative finite base/transmit loads,
solar series length and per-entry checks — plus two new
`transmit power model ...` checks (`step_s` finite strictly positive,
`sample_count` at least 1). `soc` / `bus_v` stay `None`. The final
sample is the frozen C7 rule: base load only, current state, no state
change. DOCUMENTED P7 error-precedence change (the ONLY observable
difference, no golden value changes): the battery-update overflow
rejection now fires BEFORE the scheduled-drain-volume overflow guard
within one doubly-overflowing step (pre-P7 it fired after the drain).

### `ElectricalModel` — the P2 EPS wrap

`ElectricalModel::new(subsystem, transmit_load_w, g_effective_w_m2,
step_s)` requires `PowerModelFidelity::Electrical` plus a present
`ElectricalPowerSpec` (exhaustive match on the closed enum, loud
rejections otherwise) and lowers through the P3 spec-to-model single
homes exactly as the P6 service does (`SolarArrayModel::from_specs`,
`BatteryPackModel::from_spec`, `EpsModel::from_spec` — the SoC-floor
single home — and the optional `FlatPlateThermalModel::from_spec`).
The array temperature series is precomputed through the P6 single
home `array_temperature_series_k` (`power/simulation/march.rs` — the
march step (1) temperature-series rule, CALLED by both the march and
`ElectricalModel::new`, never re-derived): no thermal spec holds
`t_ref_k`; a thermal spec seeds radiative equilibrium at the first
sample then the exact P1 exponential ZOH update per step.

The FROZEN P7 electrical gate rule, all on step-START state: with
`candidate` the UNCONDITIONAL with-transmit P2 EPS projection solve,

    projected_soc = s0 + battery.delta_soc(candidate.battery_i_a, step_s)
    allowed = s0 > eps.soc_floor()
              && projected_soc >= eps.soc_floor()
              && !candidate.shed

— the C7 gate shape preserved (step-start SoC STRICTLY above the
floor; UNCLAMPED projected end-of-step SoC AT LEAST the floor — the
projection is the raw coulomb count, NEVER the P2 solve's `soc_next`,
which is assignment-clamped onto `[soc_floor, 1.0]` and can therefore
never express a projected breach; a projection landing EXACTLY on the
floor stays allowed, mirroring the C7 `transmit_gate_allows` unclamped
projection) plus the electrical-only brownout arm (`candidate.shed`
while `s0` is above the floor gates OFF above the floor). A
non-finite candidate current yields a NaN projection, which compares
false — conservatively OFF. The committed solve is `candidate` when
transmitting, else a second base-load-only `eps.step`; `soc` advances
to `committed.soc_next`.

Channel semantics (frozen): `battery_wh = soc · capacity_wh` — frozen
convention 2, derived exactly ONCE (in `transmit.rs`), `capacity_wh`
from the `BatterySpec::capacity_wh()` single home. SCALE CAVEAT
(documented, not validated): the legacy `capacity_wh` and the
electrical pack's coulomb scale (`voc · capacity_ah · series ·
parallel`) are independent spec inputs and deliberately NOT
cross-checked (a sloped voc curve has no single exact Wh equivalent),
so electrical-tier `battery_wh` is a DISPLAY-SCALE rescaling of the
SoC — energy accounting on this tier must use `soc` plus the pack
parameters, never `battery_wh` deltas. `load_w` carries
REQUESTED-load semantics (mirrors C7): base plus transmit while
transmitting, base alone otherwise — an EPS-internal base-load shed
(at-or-below-floor rule or a brownout inside the committed solve) is
NOT reflected in this channel; the shed shows up in the electrical
channels (`soc` holds, `bus_v` relaxes to open circuit). `soc =
Some(s0)` (step-START state); `bus_v = Some(committed.bus_v)`. The
final sample follows the P6 convention: a base-load-only solve at the
final stored SoC, its `bus_v` recorded, its `soc_next` DISCARDED.

### Comms march + service consumption

`comms/simulation/flow.rs` consumes the trait instead of inlining the
math: `DataFlowSim::run` keeps `DataFlowInput.power:
Option<PowerFlowInput>` as the ergonomic energy-tier adapter —
`Some(p)` wraps `p` in `EnergyBalanceModel::new` and delegates to the
same trait march (bit-identical, goldens prove);
`DataFlowSim::run_with_model` is the electrical-tier entry taking an
externally built model (`input.power` must be `None` there — a `Some`
is the loud ambiguous double-power-source rejection; a
`sample_count` mismatch with the march grid also rejects naming both
counts). `DataFlowOutput` gains the OPTIONAL `soc` / `bus_v` channels
forwarded verbatim from the model (empty on the energy tier and for
`power: None`).

`CommsDataFlowService` (`comms/simulation/service.rs`) builds the
model PER FIDELITY TIER (exhaustive match on the closed convention-5
enum; rule (f1') now accepts BOTH tiers): `EnergyBalance` (and
`power: None`) runs `DataFlowSim::run` VERBATIM over the bit-frozen
C7 `solar_input_w` series; `Electrical` precomputes the
`g_effective` series through the P7 flux single home
`evaluate_solar_flux_sample` (`power/simulation/flux.rs` — the P4
illumination plus the frozen mean-incidence / `g_effective` /
`solar_incident` compositions, SHARED with the P6 power service steps
(4)/(6), never re-derived) over the frozen DEFAULT single panel
(`default_panel_array` — the legacy `SolarArraySpec` area, normal
`[0, 0, 1]`) with the ANALYTIC
`PointingSource::attitude_first(None, ..)` path — ENFORCED by
validation rule (f5): a powered Electrical-tier request carrying a C9
contact attitude source rejects loudly (the default panel's
placeholder normal is meaningless under true attitude — the P6 rule
(f) precedent; never a silent analytic downgrade of provided
telemetry), while the EnergyBalance tier keeps accepting an attitude
source (the bit-frozen C7 solar math never consumed attitude) — and
the frozen cylindrical comms-v1 eclipse model, builds
`ElectricalModel::new`, and runs `run_with_model`. The telemetry
`solar_input_w` channel has TIER-DEPENDENT semantics: the CONVERTED
array input W on the energy tier (the bit-frozen C7 series); the
INCIDENT-on-array W (`max(0, irradiance · effective_area_m2 ·
shadow_fraction)`) on the electrical tier — the conversion happens
inside the EPS solve there, so a converted-W channel does not exist
pre-solve. `CommsTelemetry` gains the two OPTIONAL electrical
channels `soc` / `bus_v` (`analysis/comms/telemetry.rs`) — each
independently optional within a present power group,
empty-Vec-means-absent, `soc` bounded to `[0, 1]`, and a non-empty
electrical channel alone marks the group present.

### Shim deletion (P0 debt discharged)

`native/core/src/comms/simulation/power.rs` is DELETED as scheduled,
along with the comms-root re-exports (`comms::PowerFlowInput`, the
`comms::simulation::` power re-exports). `power/energy.rs` is the
ONLY public home of the energy math (`power::` root + `power::energy`
paths). The P0 guards (`power_domain_p0.rs`) and
`c7_reexports_reachable` were amended to assert the two `power` paths
are the only homes, and the byte-locked N4 golden's header pointer
was corrected to `power/energy.rs` (the exclusion recorded in the P0
matrix row is discharged).

### N4 network: per-node initial SoC + the EXPLICIT DEFERRAL RECORD

The N4 per-node march start state is now spec-driven:
`NodePowerModel.initial_battery_wh` (validated into the CLOSED
`[floor_wh, capacity_wh]`, both boundaries accepted) lowers from the
mission single home `PowerSubsystem::initial_battery_wh()` in
`comms/network/service.rs` — rule (i1') ACCEPTS a non-default
`initial_soc`, and the default (exactly `1.0`) is bit-identical to
the frozen pre-P7 start-FULL behavior.

DEFERRAL RECORD (electrical-tier and trait-based network power —
a planner decision from recon of `comms/network/power.rs`, recorded
here as the plan's "documented deferral" alternative): the N4 gate is
PER-NODE and LOAD-VALUED with POST-ROUTING load booking —
`comms/network/netflow.rs` `compute_gates` decides each node's gate
at step start from the WOULD-BE transmit load summed over its closed
declared Tx edges, and `finish_step` books the ACTUAL load only after
routing determines which edges moved bits — which the
single-spacecraft boolean-request `TransmitPowerModel` trait cannot
express. The network march therefore runs the bit-frozen
`EnergyBalance` math only; a per-node `Electrical`-tier subsystem
rejects loudly at the request boundary (rule (i1'),
`node_electrical_tier_rejected_documented_deferral`).

### P7 non-goals (explicit)

- NO `CommsTelemetry` shed channel — an EPS-internal shed is visible
  only through the electrical channels (`soc` holds / `bus_v`
  relaxes), never as a dedicated flag channel.
- NO attitude-driven incidence on the comms request — the comms
  electrical precompute runs the ANALYTIC pointing path only
  (`attitude_first(None, ..)`), and validation rule (f5) REJECTS a
  powered Electrical-tier request that carries a C9 contact attitude
  source (a loud documented deferral — never a silent analytic
  fallback while the RF chain consumes the true attitude); wiring an
  `AttitudeSource` through the comms power path stays open.
- NO relay or uplink power gating — the (f2)/(f3) rejections stay
  VERBATIM and tier-independent
  (`p7_electrical_relay_uplink_still_rejected`).

### P7 guard tests

`native/core/tests/power_transmit_model_p7.rs` (the trait + both
models), `native/core/tests/comms_electrical_gate_p7.rs` (the
electrical tier end to end through `CommsDataFlowService`), the
in-module tests of `comms/simulation/flow.rs` (trait march + double
source + mismatch + channel forwarding),
`analysis/comms/telemetry.rs` (the `soc` / `bus_v` rules), and
`comms/network/power.rs` (`initial_battery_wh` bounds), plus the
renamed P3/N4 boundary tests (`explicit_electrical_tier_accepted_p7`,
`adopted_spacecraft_electrical_tier_accepted_p7`,
`node_initial_soc_lowers_to_march_start_state`,
`node_electrical_tier_rejected_documented_deferral`) — see
`validation/VALIDATION_MATRIX.md`, section "Coupled Comms
Transmit-Gate Upgrade (P7) Native Cases".

## Transport and Python Surface (P8)

P8 landed the full user surface over the P6 standalone power service:
the `simulate-power` config operation, the CLI `leibniz power`
subcommand, the `_native` python bindings family, the `PowerAnalyzer`
facade, example 20, and the cross-surface golden/parity artifacts.
Guarded by `native/config/tests/power_transport_p8.rs`,
`native/config/tests/power_python_parity_p8.rs`, the in-module
bindings tests (`native/bindings/src/types/power/`,
`native/bindings/src/types/mod.rs`), and
`python/tests/api/power/` (`test_specs.py`, `test_simulation.py`,
`test_golden.py`) — matrix section "Power Transport and Python
Surface (P8) Cases".

### The `simulate-power` operation (`native/config`)

- **DTO block map** (`dto/power.rs`, `SimulatePowerDto`,
  `deny_unknown_fields`): `propagation` (the shared
  `AnalysisPropagationDto` propagate-then-analyze block), `power`
  (`PowerSubsystemDto` — legacy `solar_array` / `battery` / `loads`
  plus optional `electrical`, optional `fidelity` string, optional
  `initial_soc`), optional `panels` (body-frame unit normals),
  optional `attitude` (REUSES the comms C9 `AttitudeTelemetryDto`
  single home from `dto/comms.rs` — deliberately no second attitude
  DTO), optional `eclipse_model` string (default `cylindrical`),
  optional `loads` (the P5 source list: `base` / `mode_schedule` /
  `comms_transmit` / `payload_duty`; absent = the service default
  single base source; an EXPLICIT empty list is a legal zero-load
  timeline), optional `time_span_et_s` (default: the propagated
  trajectory's absolute span), `sample_step_s` (default 10.0), and
  optional `orbit_period_s`.
- **Lowering order** (`operations/power.rs`, run/validate parity):
  the Context-free blocks lower FIRST — power (before loads: the
  `comms_transmit` source resolves its wattage in the lowered
  subsystem's `LoadSpec`), panels, attitude
  (`TelemetryAttitudeSource::from_samples`), eclipse, loads, then the
  numeric checks (`sample_step_s`, `time_span_et_s`,
  `orbit_period_s`) — so `run` rejects everything `validate` rejects,
  identically, pre-propagation. Then propagation, the frozen
  central-body-origin let-else guard, the span default, and
  `PowerSimulationService::simulate`. Documented run-only checks: the
  SPICE gate, the propagation itself, the frame-origin guard, the
  body-registry lookups, and the core span-containment rules.
- **FROZEN NDJSON row column set** (one row per march sample):
  `t_et_s` / `soc` / `battery_v` / `battery_i_a` / `bus_v` /
  `shunt_p_w` / `array_p_w` / `solar_incident_w` / `load_p_w` /
  `loads` (map of FROZEN P5 channel names `base` / `modes` /
  `comms:x` / `payload:y` to that sample's requested draw — the same
  key set on every row) / `shadow_fraction` / `incidence` / `shed`.
  The four electrical columns serialize as EXPLICIT nulls on the
  `EnergyBalance` tier (fixed self-describing column set, no
  `skip_serializing_if` — the comms `LinkBudgetRowDto` convention).
- **Summary = the P6 metrics, verbatim**: every summary number is
  computed by the `analysis/power/metrics` single homes — transport
  adds NO arithmetic (`summary_matches_analysis_metrics_exactly`,
  `to_bits` 0). Blocks: `min_soc` (soc/epoch/index), `dod_margin`
  (via `BatterySpec::soc_floor`), `battery_throughput_fec`,
  `worst_eclipse` (null when the span never enters shadow),
  `energy_shares`, `shed_events` + `shed_step_count`, and `per_orbit`
  — present ONLY when the spec carries `orbit_period_s`. Top-level
  json carries `ok: true`, `operation`, `fidelity`, `sample_count`,
  `time_span_et_s`.
- **Registry entry** (`registry.rs`): domain `power`,
  `needs_spice: true`, `implemented: true`;
  `require_full_backend` runs FIRST in the handler (the operation
  resolves the real sun ephemeris; the analytic backend rejects at
  `/spec` with an actionable message). Roundtrip example: the full
  electrical-tier LEO envelope (schema_version "1") picked up by the
  `roundtrip_examples.rs` auto-test.
- **CLI**: `leibniz power <spec.json>` (`native/cli/src/main.rs`,
  `Command::Power`) wraps the raw spec into the `simulate-power`
  envelope via `envelope_from_spec`; NDJSON/JSON output through the
  standard `render_ndjson` framing.

### Bindings (`native/bindings`)

- **The 15 FROZEN python DTO names** (locked by
  `register_exports_power_dtos` in `types/mod.rs`): `SolarArray`,
  `Battery`, `PowerLoads`, `SolarCell`, `ArrayCircuit`,
  `ArrayThermal`, `BatteryCell`, `BatteryPack`, `Eps`,
  `ElectricalPower`, `PowerSubsystem`, `Panel`, `PanelArray`,
  `PowerLoad` (staticmethods `base` / `mode_schedule` /
  `comms_transmit` / `payload_duty`; plain construction rejects), and
  the frozen result class `PowerSimulationResult` (numpy channel
  getters, `None` electrical channels on the `EnergyBalance` tier,
  `load_channel(name)` by FROZEN P5 channel name, the P6 metric
  scalars cached at construction).
- **`compute_power_simulation`**
  (`modules/power/compute.rs`, frozen signature): positional
  `(trajectory, power, ctx)` then keyword-only `attitude=None`,
  `panels=None`, `eclipse_model="cylindrical"`, `loads=None`,
  `time_span=None` (absolute TDB et; default = trajectory span),
  `sample_step_s=10.0`. Clones inputs, runs
  `PowerSimulationService::simulate` inside `py.detach` (GIL
  released), maps errors via `to_py_err`; the attitude argument is
  the comms C9 `AttitudeTelemetry` spec class (single python home).

### Python facade (`python/src/leibniz/api/power/`)

- `PowerAnalyzer.simulate(trajectory, power, *, ctx, attitude=None,
  panels=None, eclipse_model="cylindrical", loads=None,
  time_span=None, sample_step_s=10.0)` — the stateless
  `CommsAnalyzer`-shaped orchestrator delegating to
  `_native.compute_power_simulation`; exported through
  `leibniz.api`. Spec dataclasses in `specs.py` (frozen, kw_only,
  `to_native()`); `AttitudeTelemetry` is RE-EXPORTED from the comms
  specs module, never redefined.
- **Example**: `examples/python/20_power_budget.py` — the canonical
  electrical-tier 550 km LEO march (conical eclipse, base +
  idle/imaging mode schedule + two `x-tx` transmit passes, 30 s
  grid). Every numeric literal is part of the FROZEN golden case.

### Golden and parity artifacts

- **Python golden**:
  `validation/baselines/power_p8_python_golden.json` — the exact
  example-20 configuration through `PowerAnalyzer.simulate`; a `case`
  block echoing the full config-op spec blocks (so the Rust parity
  test rebuilds the envelope verbatim, including the exact f64
  initial-state components), pinned channel samples at the
  deterministic first/second/quarter/half/last indices (the comms
  `pinned_indices` idiom), the P6 summary scalars, and the FROZEN
  tolerances block: times 1e-9 s abs, soc 1e-12, powers 1e-9 W, volts
  1e-9 V, amps 1e-9 A, fractions 1e-12, counts/indices/flags exact.
  Regenerate ONLY after an intended behavior change via
  `LEIBNIZ_REGEN_GOLDEN=1 .venv/bin/pytest
  python/tests/api/power/test_golden.py`. Back-to-back in-process
  runs are asserted BITWISE identical (no RNG).
- **python-vs-CLI parity**: `test_parity_python_vs_cli` (env-gated on
  `LEIBNIZ_CLI` + `LEIBNIZ_CSPICE`, marked `external`; skipped =
  recorded deferral) drives the built `leibniz power` binary on the
  golden envelope and compares every per-sample NDJSON channel.
- **python-vs-config-op parity (the in-process fallback)**:
  `native/config/tests/power_python_parity_p8.rs`
  (`config_op_matches_committed_python_baseline`) auto-discovers
  libcspice from the repo `.venv` (or `LEIBNIZ_CSPICE`) and the
  conftest kernel set from `data/kernels`, rebuilds the envelope from
  the artifact's `case` block, and asserts the stored python-surface
  numbers — closing the systematic-lowering-divergence gap between
  the bindings path and the config path on the SAME fixture.
  DOCUMENTED cross-surface residue: the python surface propagates
  through the unified `SimulationKernel` (incremental trajectory
  lane) while config analysis ops use
  `PropagationService::propagate` (one continuous adaptive pass); the
  step sequences differ at integrator roundoff (~1.2e-8 km on this
  fixture), which the conical-penumbra flux samples amplify to
  ~2.2e-12 of SoC — the SoC-derived comparisons therefore hold a
  documented cross-surface bound of 1e-11 (module docs) while every
  other channel holds the artifact tolerances verbatim. Erasing the
  residue requires making the two core propagation paths
  bit-identical (out of P8 scope).

### P8 deferrals (explicit)

- **ADCS-actuator load source is NOT exposed on the transport/python
  surface (v1)**: the core `AdcsActuators` P5 source (channel
  `adcs_actuators`) consumes an `AdcsTelemetryView` plus an
  `MtqDipoleSeries` that neither a config JSON spec nor the python
  `PowerLoad` DTOs can carry today — exposing it needs telemetry
  plumbing across the boundary. Run the unified simulation and
  compose the source on the CORE surface instead.
- **Per-orbit energy balance is CLI/config-only**: the `per_orbit`
  summary block rides `simulate-power` (gated by `orbit_period_s`);
  the python `PowerSimulationResult` does NOT carry it — python
  callers call the `analysis/power` metric through their own means
  or read the op output.
- **`CommsAnalyzer.simulate` remains RETIRED**: the master plan's P8
  line "`CommsAnalyzer.simulate(power=...)` keeps working" is STALE —
  that surface was retired with the `simulate-comms` operation before
  the power plan started, `test_comms_analyzer_surface_unchanged`
  asserts it stays absent, and P8 deliberately did NOT resurrect it.
  The coupled comms gate remains a CORE seam (`TransmitPowerModel`,
  P7).
- **Attitude input is inline sample arrays only**: both transport and
  python accept attitude as explicit `(times, q_bi)` telemetry
  samples (the comms C9 deferral mirrored) — no run-artifact or
  file-based attitude source on this surface yet.

## Mission-Life Degradation (P9)

P9 landed mission-life degradation: slow-timescale solar-array power
fade and battery capacity fade, evolved PER STEP inside the Electrical
march. The spec home is `native/core/src/mission/power/degradation.rs`
(re-exported at the `mission::power` root), the factor-math home is
`native/core/src/power/degradation/` (`mod.rs` + `array.rs` +
`battery.rs`, re-exported at the `power` root), the march coupling
lives in `power/simulation/march.rs` (`DegradationMarchInput`) +
`power/simulation/service.rs`, the telemetry group in
`analysis/power/telemetry.rs`, and the transport/python surface rides
the P8 `simulate-power` operation and bindings family. ALL parameters
are OPTIONAL: an absent component (or the whole block absent) means
ZERO degradation and BIT-IDENTICAL behavior to a run that never
mentioned degradation. Guarded by the four separate-crate integration
files `native/core/tests/power_specs_degradation_p9.rs` /
`power_degradation_models_p9.rs` / `power_degradation_march_p9.rs` /
`power_degradation_service_p9.rs`, the in-module config tests
(`native/config/src/operations/power.rs`), the in-module bindings
tests (`types/power/specs.rs` / `results.rs` / `types/mod.rs`), and
`python/tests/api/power/test_degradation.py` — matrix section
"Mission-Life Degradation (P9) Native Cases".

### The P9 architecture decision

- **Slow-timescale factors, evolved per step INSIDE the Electrical
  march** — never a second march loop, never a kernel component: the
  frozen P0 analysis-layer decision extends unchanged. The march
  evaluates the degradation state at every step START (frozen
  convention 4) so multi-year spans see the factors genuinely move
  within one run; `DegradationModels::snapshot_at(epoch, fec)` is the
  mission-epoch evaluation helper for point queries outside a march.
- **Electrical-tier-only in v1** — `PowerSubsystem::validate` (rule 5,
  `mission/power/mod.rs`) rejects a degradation spec on
  `PowerModelFidelity::EnergyBalance` (the bit-frozen C7 path; the
  message tells the caller to attach an electrical spec via
  `with_electrical` first), by EXHAUSTIVE match on the closed fidelity
  enum. The comms-coupled path has its own SINGLE enforcement point:
  `ElectricalModel::new` (`power/simulation/transmit.rs`) rejects a
  degradation-carrying subsystem, directing degraded studies to the
  standalone `PowerSimulationService` — protecting the comms data-flow
  service and keeping the c7/c10 goldens meaningful (N4 network
  degradation is deferred to v2 alongside it; see the deferred list).
- **Bit-identity-when-absent is STRUCTURAL** — every march amendment
  is guarded behind the `Option`: `degradation: None` executes EXACTLY
  the pre-P9 float-operation sequence, never a times-`1.0`.

### Spec surface (`mission/power/degradation.rs`)

Pure validated configuration in the sibling `mission::power` style
(private fields, `new(...) -> LeibnizResult<Self>` calling
`validate()`, one getter per field; no serde/PyO3); the factor MATH
never lives here.

- **`ArrayDegradationSpec`** — a PUBLIC-FIELD closed enum (the
  `EpsTopology` idiom): validation is owned by the single home
  `validate_array_degradation` (pub(crate)), shared with the model
  layer (`ArrayDegradationModel::from_spec` re-validates through the
  SAME function, so an invalid value fails with a byte-identical
  message through either constructor path — defense in depth).
  Variants: `AnnualRate { rate_per_year }` (fractional power fade per
  Julian year) and `BolEol { bol_factor, eol_factor, eol_years }`
  (begin/end-of-life factor anchors).
- **Validation windows**: fade rates (`rate_per_year`,
  `calendar_fade_per_year`, `cycle_fade_per_fec`) live in the
  HALF-OPEN window [0, 1) through the local `validate_fade_rate`
  single home — `0.0` ACCEPTED (zero degradation), `1.0` REJECTED
  (would zero the hardware within a year, breaking the
  strictly-positive factor contract); a deliberately DIFFERENT window
  from the (0, 1] fraction home. `bol_factor` / `eol_factor` are
  (0, 1] fractions with `eol_factor <= bol_factor` (mission life is
  monotone non-increasing; EQUAL accepted); `eol_years` finite
  strictly positive; `initial_fec` finite non-negative;
  `mission_start_et_s` finite.
- **`BatteryDegradationSpec`** — private
  `calendar_fade_per_year` / `cycle_fade_per_fec` / `initial_fec`;
  `new(calendar, cycle, initial_fec: Option<f64>)`. An `initial_fec`
  of `None` resolves to EXACTLY `0.0` (a fresh battery — the
  `coulombic_efficiency` `Option` idiom); a `Some` value pre-loads
  full-equivalent-cycle history accumulated BEFORE the simulated span.
- **`DegradationSpec`** — `mission_start_et_s` (the absolute TDB
  BEGIN-OF-LIFE epoch, seconds past J2000: elapsed mission life is
  measured from it in Julian years) plus `Option`al array and battery
  components. BOTH components `None` is LEGAL and equivalent to zero
  degradation (the harmless-empty convention of the loads field).
- **`PowerSubsystem` seam** — the private `degradation` field, the
  `with_degradation(spec)` builder (re-validates the aggregate,
  intended AFTER `with_electrical` — the tier rule above), the
  `degradation()` getter returning `Option<&DegradationSpec>`; the
  field participates in `Clone` / `PartialEq`.

### `power/degradation/` — the factor-math single homes

- **`SECONDS_PER_JULIAN_YEAR = 31_557_600.0`** (exactly 365.25 days of
  86 400 s): the SINGLE home of the mission-year length — every
  seconds-to-years conversion goes through `years_since`, never a
  re-derived literal.
- **`years_since(mission_start_et_s, epoch_et_s)`** — the FROZEN
  formula `max(0.0, (epoch − start) / SECONDS_PER_JULIAN_YEAR)`:
  epochs BEFORE mission start CLAMP to `0.0` years (begin-of-life
  factors — a documented choice); non-finite inputs fail-soft to `0.0`
  (the `solar_input_w` hot-path contract — NaN never leaks).
- **`ArrayDegradationModel::factor_at_years`** — the returned factor
  is a dimensionless multiplier in (0, 1]; fail-soft guard FIRST
  (non-finite or negative years yields the years-0 factor). Frozen
  formulas: `AnnualRate` is the COMPOUND `(1 − rate).powf(years)` (a
  rate of exactly `0.0` gives EXACTLY `1.0` at every years value —
  `1.0.powf(x)` is exact in IEEE 754); `BolEol` returns `bol_factor`
  BIT-EXACTLY at years 0, `eol_factor` BIT-EXACTLY at and beyond
  `eol_years` (HOLD beyond end-of-life — no extrapolation, a
  documented modeling choice), and otherwise the frozen op order
  `bol + (eol − bol) · (years / eol_years)`.
- **`BatteryDegradationModel`** — calendar fade is COMPOUND annual
  (`(1 − rate).powf(years)`, deliberately mirroring the array
  `AnnualRate` convention; the plan text said "per-year fraction" and
  the compound reading is PINNED in the module doc); cycle fade is
  LINEAR in full equivalent cycles (`max(0, 1 − fade · fec)`, clamped
  at `0.0`); the combined `capacity_factor(years, fec)` is the frozen
  composition `max(MIN_BATTERY_CAPACITY_FACTOR, calendar · cycle)`.
  `MIN_BATTERY_CAPACITY_FACTOR = 1e-9` is an arbitrary-but-FROZEN
  fail-soft floor keeping the degraded pack capacity STRICTLY positive
  so the coulomb-counting divisions downstream can never divide by
  zero (unreachable for realistic rates).
- **`fec_from_soc_series(soc)`** — the domain-side FEC single home:
  `FEC = Σ |soc[i+1] − soc[i]| / 2` in PLAIN LEFT-TO-RIGHT order (one
  FEC = one full discharge plus one full charge); empty/single-sample
  series give `0.0`; non-finite deltas are SKIPPED (fail-soft). THE
  DOCUMENTED MIRROR RELATIONSHIP: this is the bit-exact domain-side
  twin of `analysis::power::metrics::battery_throughput_fec` — the P6
  layering freeze (analysis never imports `power/`) FORBIDS sharing
  the code, so the two implementations MUST keep the identical plain
  left-to-right accumulation order; for all-finite input the results
  are bit-identical.
- **`DegradationModels::from_spec`** — the P9 spec-to-model lowering
  SINGLE home (defense-in-depth aggregate re-validation, then the
  per-component `from_spec` homes); `snapshot_at(epoch_et_s, fec)` →
  `DegradationSnapshot { years, array_factor,
  battery_calendar_factor, battery_cycle_factor,
  battery_capacity_factor }` is the ONE composition home — absent
  components contribute EXACTLY `1.0`; the march calls the same model
  methods per step and produces identical numbers.

### The CURRENT-AXIS statement (documented model choice)

The degradation factor applies ON THE CURRENT AXIS — `Isc` and `Imp` —
and is IMPLEMENTED as effective-irradiance scaling. This is EXACT for
the P1 array model: the cell current at a fixed voltage is LINEAR in
irradiance (`isc_a_at(g, t) = (isc_a + α·(t − t_ref)) · g / g_ref`,
and the exponential voltage-shape bracket carries no irradiance
dependence) while `Voc` carries no irradiance term at all — so
multiplying `Isc`/`Imp` by the factor `f` is ALGEBRAICALLY IDENTICAL
to multiplying the effective irradiance `g` by `f`:
`I(v, f·g, t) = f · I(v, g, t)` at every voltage. The march therefore
implements array degradation as a `g` multiplication, which scales the
MPP current and the MPP power by exactly `f` and leaves the MPP
VOLTAGE unchanged. The equivalence is asserted numerically against the
P1 `SolarArrayModel` MPP in
`degraded_mpp_monotone_decreasing_and_current_axis_equivalence`
(module-doc home: `power/degradation/array.rs`).

### March integration (`power/simulation/march.rs` + `service.rs`)

`ElectricalMarchInput` grew `degradation:
Option<DegradationMarchInput>` — the lowered `&DegradationModels` plus
`grid_start_et_s`, the ABSOLUTE TDB epoch of grid sample 0 (validated
finite when the coupling is attached).

- **Step-START factor evaluation, product-rule grid time** — per step
  `i`: `t_i = grid_start_et_s + i as f64 · step_s` (the frozen PRODUCT
  rule, never accumulation), `years_i = years_since(mission_start,
  t_i)`, factors from the model methods.
- **Array side** — the factor multiplies the EPS irradiance input
  (`step_g = g_effective[i] · factor_i` — the documented current-axis
  application); an ABSENT array model leaves the irradiance UNTOUCHED
  (structural bit-identity) and records `1.0` in the channel.
- **Battery side** — the capacity fade is FOLDED INTO the pack:
  `BatteryPackModel::with_capacity_factor(cap_factor_i)` rebuilds the
  working pack at the step-START factor, and `capacity_ah()` returns
  `cell capacity · parallel · capacity_factor` — so COULOMB COUNTING
  (`delta_soc`) and the P2 charge-taper COULOMB HEADROOM both read
  capacity through the SAME getter and stay MUTUALLY CONSISTENT
  automatically (charging at exactly the headroom current still lands
  SoC at exactly 1.0 under fade). `with_capacity_factor` takes `self`
  BY VALUE and only replaces the factor field — the voc-table `Vec`
  storage is MOVED, never cloned (ONE pack clone total, before the
  loop; the per-step cost is zero allocations). The factor window is
  finite, strictly above `0.0`, at most `1.0`. CAPACITY-ONLY in v1:
  `voc_v_at`, `r_int_ohm`, the terminal voltage, and the
  terminal-power quadratic are DELIBERATELY undegraded
  (internal-resistance growth is the explicit deferred battery-aging
  item).
- **FEC accumulation** — the running counter seeds at the model's
  `initial_fec` and accumulates `|soc_next − soc[i]| / 2` on every
  NON-FINAL step (plain left-to-right, bit-mirroring
  `fec_from_soc_series` and the analysis-side
  `battery_throughput_fec`); the FINAL sample's DISCARDED `soc_next`
  contributes NOTHING (the P6 final-sample convention).
  `battery_fec[i]` records the STEP-START count the sample-`i`
  capacity factor was computed from, so `battery_fec[0] ==
  initial_fec` exactly.
- **Temperature from UNDEGRADED flux** — the array temperature series
  is computed from the UNDEGRADED `g_effective_w_m2` (a FROZEN P9
  decision with a physical rationale: degradation reduces ELECTRICAL
  CONVERSION, not the absorbed flux the thermal model sees;
  `array_temp_k` is bit-identical between degraded and undegraded runs
  of the same `g` series).
- **Output channels** — `ElectricalMarchOutput` grew
  `array_degradation_factor` / `battery_capacity_factor` /
  `battery_fec`: exactly `n` entries when the coupling is attached
  (exactly `1.0` / `1.0` / `0.0` per sample for an attached coupling
  whose component model is absent), EMPTY when it is not.
- **Service consumption** (`service.rs`, simulate step 7) — when
  `subsystem.degradation()` is `Some` the spec is lowered ONCE through
  `DegradationModels::from_spec` and threaded with
  `grid_start_et_s = start` (the absolute span start IS grid sample
  0); `None` threads `None`. P9 needs NO new request-level validation
  rule: rule (e) re-validates the EFFECTIVE subsystem
  (`PowerSubsystem::validate`), which already enforces the
  Electrical-tier requirement — so the energy-tier arm's degradation
  group is ALWAYS empty (a degradation-carrying EnergyBalance
  subsystem is impossible). The march channels MOVE into the telemetry
  fields, so the empty-Vec-means-absent group flows through unchanged.

### The telemetry degradation group (`analysis/power/telemetry.rs`)

`PowerTelemetry` grew the OPTIONAL P9 group
`array_degradation_factor` / `battery_capacity_factor` / `battery_fec`
— empty-Vec-means-absent, validated by rule 6 as an EXACT mirror of
the electrical-group rule 3: if ANY of the three is non-empty then ALL
THREE must carry `times_s.len()` entries (a partial group rejects
naming the short channel); the two factor channels within [0, 1];
`battery_fec` finite and at least `0.0`. The channels are STEP-START
values (`battery_fec[0]` is the configured `initial_fec`;
non-decreasing by construction). Deliberately NOT enforced: monotone
non-decrease of `battery_fec` and its consistency with the `soc`
channel — producer invariants tested at the march level, not shape
invariants of this contract.

### Transport and python surface (P9 rides P8)

- **DTO block** (`dto/power.rs`): optional `degradation` on
  `PowerSubsystemDto` — `DegradationDto { mission_start_et_s,
  array: Option<ArrayDegradationDto>,
  battery: Option<BatteryDegradationDto> }`, `deny_unknown_fields`, NO
  unit conversion (all inputs already core units). The array selector
  is the tagged enum `type: "annual_rate" | "bol_eol"`; the battery
  block carries `calendar_fade_per_year` / `cycle_fade_per_fec` /
  optional `initial_fec`.
- **Lowering** (`operations/power.rs`, `degradation_into_core`): the
  variant mapping is infallible field-by-field; validation happens
  through the CORE model-layer single home
  (`ArrayDegradationModel::from_spec`, byte-identical messages to the
  `DegradationSpec::new` path) with errors ANCHORED at
  `/spec/power/degradation/array` / `.../battery`;
  `PowerSubsystem::with_degradation` runs LAST in
  `power_subsystem_into_core` (after electrical / fidelity /
  initial_soc — the tier is settled before the tier rule fires),
  anchoring the Electrical-tier-only rejection at
  `/spec/power/degradation`. Context-free, so run/validate parity
  holds pre-propagation.
- **Row columns** — the FROZEN P8 row set grew three columns:
  `array_degradation_factor` / `battery_capacity_factor` /
  `battery_fec`, serialized as EXPLICIT nulls whenever the run carried
  no degradation spec (the fixed self-describing column-set
  convention); the top-level json grew the `degradation_modeled`
  boolean flag following the telemetry group presence.
- **FROZEN python names** — the bindings register THREE new DTO
  classes (`register_exports_power_dtos` now locks 18 names):
  `ArrayDegradation` (keyword-only; EXACTLY ONE parameter group —
  `rate_per_year` alone, or `bol_factor + eol_factor + eol_years`
  together — a violation names both legal groups),
  `BatteryDegradation` (`calendar_fade_per_year`, `cycle_fade_per_fec`,
  optional `initial_fec`), and `PowerDegradation`
  (`mission_start_et_s`, optional `array` / `battery`). The
  `PowerSubsystem` DTO grew the keyword-only `degradation=None`
  argument (threaded through `with_degradation` LAST). The
  `PowerSimulationResult` grew the three getters
  `array_degradation_factor` / `battery_capacity_factor` /
  `battery_fec` — numpy float64 arrays on a degraded run, `None`
  (never empty arrays) when the group is absent. The python facade
  (`python/src/leibniz/api/power/specs.py`) mirrors the three
  dataclasses (frozen, kw_only, `to_native()`) and the `degradation`
  field on `PowerSubsystem`; `PowerAnalyzer.simulate` is UNCHANGED —
  degradation rides the subsystem spec.

### P9 deferrals (explicit)

- **Comms-coupled transmit-gate degradation + N4 network
  degradation** — the v1 guard in `ElectricalModel::new` rejects a
  degradation-carrying subsystem on the comms-coupled path (run
  degraded studies through the standalone `PowerSimulationService`);
  the N4 network march defers alongside (it runs the bit-frozen
  EnergyBalance tier only — the P7 deferral).
- **Battery internal-resistance growth** — v1 fades CAPACITY only
  (`BatteryPackModel::with_capacity_factor` → `capacity_ah`);
  `voc_v(soc)` and `r_int` stay undegraded.
- **Fluence-based radiation degradation** — the plan v2 deferral
  (unchanged; the P9 models are rate/anchor parameterizations, not
  environment-driven).

### P9 key tests

| Test | File | Oracle / tolerance |
| --- | --- | --- |
| `march_zero_degradation_bit_identity` | `power_degradation_march_p9.rs` | MILESTONE KEY: degradation `None` vs zero-rate spec vs both-components-absent — all shared channels bit-identical (`to_bits` tolerance 0); degraded runs carry all-exactly-1.0 factors |
| `service_zero_degradation_bit_identical_to_p6` | `power_degradation_service_p9.rs` | MILESTONE KEY: the same three-way comparison through the whole service (`to_bits` tolerance 0); run (a) carries the group EMPTY |
| `annual_rate_closed_form_over_synthetic_years` | `power_degradation_models_p9.rs` | MILESTONE KEY: `(1 − r)^years` closed form over the synthetic years sweep, 1e-12 relative (integer years also vs `powi`) |
| `march_constant_rate_closed_forms_over_mission_years` | `power_degradation_march_p9.rs` | MILESTONE KEY: 10 Julian years / 501 samples — factor closed form 1e-12 relative, degraded `array_p_w = factor · undegraded` 1e-9 relative, calendar factor 1e-12 relative with SoC pinned |
| `fec_on_dyadic_triangle_wave_is_exact` | `power_degradation_models_p9.rs` | MILESTONE KEY: N dyadic triangle cycles count EXACTLY N FEC (tolerance 0 — every half-delta dyadic) |
| `degraded_mpp_monotone_decreasing_and_current_axis_equivalence` | `power_degradation_models_p9.rs` | MILESTONE KEY (property): degraded MPP power monotone non-increasing over the sweep + strictly decreasing per integer year; fixed-voltage current linearity 1e-12 relative; searched MPP current 2e-8 relative, MPP voltage unchanged within 1e-6 V |
| `with_degradation_on_energy_balance_tier_is_rejected_naming_the_tier` | `power_specs_degradation_p9.rs` | message-substring: the Electrical-tier-only rule names the tier |
| `pack_capacity_factor_unit_block` | `power_degradation_march_p9.rs` | default factor bit-inert (`to_bits` 0); factor 0.5 halves capacity / doubles `delta_soc` (1e-15 rel); headroom charge lands SoC at 1.0 (1e-12) |
| `march_fec_evolution_mirrors_soc_series` | `power_degradation_march_p9.rs` | `battery_fec` bit-equals the inline mirror accumulation; 1e-12 vs `fec_from_soc_series` prefix; no final-step contribution |
| `march_degradation_does_not_touch_absorbed_flux` | `power_degradation_march_p9.rs` | `array_temp_k` bit-identical degraded vs undegraded (`to_bits` 0) |
| `march_balance_identity_survives_degradation` | `power_degradation_march_p9.rs` | frozen convention-3 balance identity at every step, 1e-12 relative, both degradations active |
| `march_degraded_replay_bit_identical` / `service_degraded_replay_bit_identical` | march / service P9 files | determinism: two identical degraded runs bit-identical on every channel (`to_bits` 0) |
| `service_initial_fec_passes_through_to_first_sample` | `power_degradation_service_p9.rs` | `battery_fec[0]` exactly the configured `initial_fec`; first-sample factor bit-equals `snapshot_at(span_start, initial_fec)` |
| `transmit_electrical_model_rejects_degradation_carrying_subsystem` | `power_degradation_service_p9.rs` | message-substring: the comms-coupled v1 guard names degradation and points at `PowerSimulationService` |
| `validate_accepts_degradation_block` | `native/config/src/operations/power.rs` | MILESTONE KEY (transport): both array variants pass the Context-free `validate` |
| `test_degraded_run_exposes_degradation_channels` / `test_annual_rate_closed_form_at_last_sample` | `python/tests/api/power/test_degradation.py` | MILESTONE KEY (python): three numpy getters parallel to the grid, factors in (0, 1], `fec[0] == initial_fec`; last-sample factor closed form within 1e-12 |

## Validation, Goldens, and External Baselines (P10)

P10 landed the plan's validation closure: a golden fixed-config LEO
eclipse-cycle scenario with a real-ephemeris python twin, the
Electrical-vs-EnergyBalance cross-tier consistency bound, the
M12-policy external-comparison baseline store, five new
`VALIDATION_MATRIX.md` acceptance metrics, and this page finalized.
Matrix section "Power Validation, Goldens, and External Baselines
(P10) Cases" (which also carries the "Pending External Comparison
(P10)" table). No production code changed in P10 — every deliverable
is a test, an artifact, or documentation.

### The golden scenario and its twin (the C10 two-artifact precedent)

- **The stub-sun Rust golden** —
  `native/core/tests/power_golden_p10.rs`: the frozen trivially
  reproducible fixture (circular equatorial LEO, mu 398600.4418
  km³/s², radius 7000 km, sun FIXED at `[1.495978707e8, 0, 0]` km via
  the P6 `SunSpice` spkezr stub, span (0, 11700) et s at step 30 s —
  391 samples, ~2 orbits, cylindrical eclipse) marched through the
  public `PowerSimulationService` TWICE: RUN E (the bit-frozen
  `EnergyBalance` tier, default `initial_soc` 1.0) and RUN L (the
  `Electrical` tier — DET EPS, flat-plate thermal, 8s4p pack,
  `initial_soc` 0.65, the FROZEN three-source load timeline `base` /
  `modes` / `payload:cam` with a 1400 W burst over [8100, 8700) sized
  to trip the DoD floor). Embedded pinned constants (stride-20
  subsample plus the last sample; epochs 1e-9 s, soc/fractions 1e-12,
  powers/volts/amps 1e-9, counts/flags exact), the golden shed event
  (`start_et_s 8550.0`, `end_et_s 9810.0`), closed-form eclipse
  crossings within one grid step, bit-identical two-run replay, and
  the `#[ignore]` `regen_print_golden_constants` helper (the
  `comms_golden_c10.rs` recipe).
- **The real-ephemeris python twin** —
  `python/tests/api/power/test_golden_p10.py` against
  `validation/baselines/power_p10_python_golden.json`: the SAME power
  config on the P8 golden trajectory VERBATIM (550 km / 51.6 deg LEO,
  real repo ephemerides, two orbits, 30 s ZOH grid, 383 samples)
  through `PowerAnalyzer.simulate`, both tiers — the exact
  `comms_c10_golden.json` vs `comms_c10_python_golden.json` precedent:
  separate numbers, same scenario intent. ONE documented divergence,
  recorded in the artifact `case` block: the burst wattage is 1200 W
  vs the Rust twin's 1400 W (the real-ephemeris run does not reach the
  SoC floor at the spec fixture's 900 W burst — min SoC 0.3166 — so
  the twin's burst trips a robust three-event shed list at et
  8580/8640/8700 s; the stub-sun Rust golden independently raised its
  own burst to 1400 W). Regeneration:
  `LEIBNIZ_REGEN_GOLDEN=1` (the P8 idiom).

### The cross-tier bound (a BOUND, not equality)

`native/core/tests/power_cross_tier_p10.rs` runs both
`PowerModelFidelity` tiers over ONE matched config and asserts:
shared geometry channels (`shadow_fraction` / `incidence` /
`solar_incident_w`) BIT-identical (the tier-independent service
geometry loop); lit array power within 1e-6 relative (dark 1e-9 W
absolute); per-sample SoC within **1e-6 absolute**; `load_p_w` exactly
equal (no shed on either tier). The bound is a SANITY BOUND, not
equality — the tiers model different physics: they integrate different
state variables (absolute battery Wh through `battery_step_wh` vs
coulomb-counted SoC through `voc(soc)` in the EPS solve), clamp at
different homes, locate the MPP by a fixed-iteration golden-section
search, and accumulate f64 rounding-order differences over the ~390
march steps. The matched config collapses every MODELED difference —
flat 3.6 V voc table, zero `r_int` (the legal lossless case), unit
harness and unit mppt efficiency, taper start 0.99 with the scenario
provably inside (0.25, 0.95) so taper/floor/shed branches never fire,
coulombic efficiency 0.9 EQUAL to the energy tier's
`charge_efficiency` with `discharge_efficiency` exactly 1.0, and the
MPP exactly proportional to G (the energy-tier cell efficiency is
DERIVED from the public `SolarArrayModel::from_specs` MPP at the
reference point) — leaving only integration-variable, clamp-home,
MPP-search, and rounding residuals, which is why the bound is tight.

### The M12-policy baseline store

`validation/baselines/leibniz_power/` (README + two CSVs), guarded by
`native/core/tests/validation_baselines_power_p10.rs`: scenario P-A
`leo_eclipse_energy_soc.csv` (EnergyBalance tier) and scenario P-B
`leo_eclipse_electrical.csv` (Electrical tier, DET) over the identical
frozen fixed-sun geometry, 391 rows each, `{:.17e}` columns,
regression-locked at 1e-9 absolute per column. NO external tool was
installed (the plan forbids it); the external half is PENDING with
acceptance targets frozen in the README and the matrix: `soc_abs` at
most **0.01** per sample, `battery_v_abs` at most **0.05 V** per
sample, eclipse entry/exit epochs within **one 30 s sample step**.
Stored-artifact physics gates keep the CSVs non-self-referential
(closed-form eclipse epochs, the frozen C7 soc slopes, the
reconstructed pack-voc window, the harness-grossed bus balance, the
charge-sign gates). Regeneration env vars: `LEIBNIZ_WRITE_BASELINES=1`
(the CSV store) and `LEIBNIZ_REGEN_GOLDEN=1` (the python golden — and
the P8 golden before it). The CSV `generated:` header stamp defaults
to the frozen FIRST-generation date (unchanged-physics regeneration
stays byte-identical); regenerating after an INTENDED behavior change
must also set `LEIBNIZ_BASELINE_GENERATED_DATE=YYYY-MM-DD` so the
artifact carries its true provenance date.

### The five new matrix metrics

Added to the `VALIDATION_MATRIX.md` Acceptance Metrics table:
`soc_abs` (max absolute SoC error, dimensionless, SoC in [0, 1] over
FULL capacity), `battery_v_abs` (max absolute battery/bus
terminal-voltage error, V), `energy_balance_rel` (relative per-step
residual of the frozen convention-3 identity
`P_array = P_loads + P_battery_charge + P_shunt + P_losses`, discharge
as negative charge), `shed_epoch_abs_s` and `gate_epoch_abs_s`
(absolute load-shed / transmit-gate event epoch errors, s,
grid-quantized).

### P10 key tests

| Test | File | Oracle / tolerance |
| --- | --- | --- |
| `golden_energy_tier_pinned_channels_and_metrics` | `native/core/tests/power_golden_p10.rs` | MILESTONE KEY: RUN E pinned stride-20 channels + metrics (min_soc 0.770315734989644230 at 3990 s; times 1e-9 s, soc/fractions 1e-12, powers 1e-9 W) |
| `golden_electrical_tier_pinned_channels_events_and_metrics` | `power_golden_p10.rs` | MILESTONE KEY: RUN L pinned channels, the golden shed event 8550.0 → 9810.0 et s at 1e-9 s, min_soc exactly the 0.2 floor, load composition 1e-12 relative |
| `golden_eclipse_crossings_match_closed_form` | `power_golden_p10.rs` | closed-form cylindrical crossings within one 30 s grid step (registry Earth radius) |
| `golden_two_runs_bit_identical_replay` | `power_golden_p10.rs` | determinism: both fixtures replay `to_bits`-identical (tolerance 0) |
| `regen_print_golden_constants` | `power_golden_p10.rs` | `#[ignore]` regeneration helper (`--ignored --nocapture`) |
| `cross_tier_shared_geometry_channels_bit_identical` | `native/core/tests/power_cross_tier_p10.rs` | geometry channels bit-identical across tiers (`to_bits` 0) |
| `cross_tier_matched_config_lit_array_power_within_documented_bound` | `power_cross_tier_p10.rs` | lit 1e-6 relative / dark 1e-9 W absolute |
| `cross_tier_matched_config_soc_within_documented_bound` | `power_cross_tier_p10.rs` | MILESTONE KEY: SoC within 1e-6 absolute per sample (the documented bound, not equality); `load_p_w` exactly equal; no shed |
| `cross_tier_paths_genuinely_differ_and_non_vacuous` | `power_cross_tier_p10.rs` | non-vacuity: tier code paths genuinely ran; charge AND discharge exercised |
| `leo_eclipse_energy_soc_baseline_matches_stored_artifact` | `native/core/tests/validation_baselines_power_p10.rs` | MILESTONE KEY: stored P-A CSV vs fresh run, 1e-9 absolute per column |
| `leo_eclipse_electrical_baseline_matches_stored_artifact` | `validation_baselines_power_p10.rs` | MILESTONE KEY: stored P-B CSV vs fresh run, 1e-9 absolute per column |
| `baseline_artifacts_are_well_formed` | `validation_baselines_power_p10.rs` | 391 rows, 5/9 columns, finite, strictly increasing times, exact grid endpoints |
| `energy_baseline_satisfies_closed_form_eclipse_physics` | `validation_baselines_power_p10.rs` | stored-artifact gates: closed-form eclipse epochs (one step), soc window, C7 slopes 1e-6 relative |
| `electrical_baseline_satisfies_soc_bounds_and_balance_gates` | `validation_baselines_power_p10.rs` | stored-artifact gates: reconstructed voc in [24.0, 32.8] V, bus balance 1e-6 relative, sign gates |
| `test_golden_energy_tier_matches_committed_baseline` / `test_golden_electrical_tier_matches_committed_baseline` | `python/tests/api/power/test_golden_p10.py` | python twin vs `power_p10_python_golden.json` at the artifact tolerances (times 1e-9 s, soc 1e-12, W/V/A 1e-9, fractions 1e-12, counts/flags exact); three shed events 8580/8640/8700 s |
| `test_determinism_bitwise_replay` | `test_golden_p10.py` | two in-process electrical runs bitwise identical (numpy `array_equal`) |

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
   default for new specs (component math landed P1/P2; the spec-level
   selector landed P3 — `PowerSubsystem::with_electrical` sets it).
6. **Single homes**: power specs in `mission/power/` (the directory
   module since P3: `mod.rs` + `solar.rs` + `battery.rs` + `eps.rs`,
   each re-exported at the `mission::power` root); electrical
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
10. **Frozen raw helper; fallible service boundary** (the C11 audit
    hardening, merged into P0's relocation): `solar_input_w`
    (`power/energy.rs`) keeps the frozen factor order and valid-input
    bits but is FALLIBLE — invalid raw or derived geometry (non-finite
    vectors/radius, degenerate Sun range, undefined `BodyFixedLvlh`
    basis) is a loud error, never publishable darkness. Neither comms
    service calls it directly: both use the one crate-private
    `validated_solar_input_w` authority, which additionally rejects a
    non-finite or negative computed sample (and an exact zero that is
    NOT physical eclipse or non-illuminated incidence) before
    publishing a solar sample or entering a battery march.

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
  above); the P2 EPS solve has LANDED too (`power/eps/` — see "EPS
  Topology and Bus Solve (P2)" above); the P3 spec surface and tier
  selector have LANDED (see "Current State After P3" — `Electrical`
  requires the `ElectricalPowerSpec` block, and
  `PowerSubsystem::with_electrical` selects the tier for new specs);
  the P7 coupled comms gate has LANDED too (the comms service runs
  the `Electrical` tier through `ElectricalModel` — see "Coupled
  Comms Transmit-Gate Upgrade (P7)").

Tiers are selected per run and share the geometry (panels, incidence,
eclipse — the P4 layer, LANDED as pure geometry; the P6 march consumes
it), load composition, and march infrastructure.

## Milestone Map

| # | Milestone | One-line contents |
|---|-----------|-------------------|
| P0 | Extract power domain + freeze — **COMPLETE** (this extraction) | `power/` domain module; C7 math moved to `power/energy.rs` (signatures unchanged; comms re-imported via a shim until its scheduled P7 deletion); conventions frozen; NO behavior change (goldens byte-unchanged) |
| P1 | Electrical component models (pure math) — **COMPLETE** | `power/electrical/`: datasheet 4-point IV array + temp coefficients + deterministic MPP; parametric flat-plate array thermal (radiative equilibrium + first-order lag); equivalent-circuit battery (voc(soc) table, r_int, exact quadratic power-to-current solve, coulomb counting) — see "Electrical Component Models (P1)" |
| P2 | EPS topology + bus solve — **COMPLETE** | `power/eps/`: closed enum `EpsTopology { DirectEnergyTransfer, PeakPowerTracking { mppt_efficiency } }` + validated `EpsModel` with the FROZEN ten-step per-step bus solve (harness efficiency, linear charge taper + coulomb-headroom cap, shunt, AT-OR-BELOW-floor load shed at step start); `EpsStepResult` with the 1e-12 balance identity — see "EPS Topology and Bus Solve (P2)" |
| P3 | Spec surface + tier plumbing — **COMPLETE** | `mission/power/` directory-module extensions (back-compat): cell/circuit/thermal/battery-cell/EPS specs + `ElectricalPowerSpec`, `initial_soc` (closed the start-full deferral), `PowerModelFidelity` selector; the comms service consumes `Spacecraft.power` with request-field precedence (closed that deferral) — see "Current State After P3" |
| P4 | Geometry: panels, attitude incidence, conical eclipse — **COMPLETE** | `power/geometry/`: multi-panel `PanelSpec { name, normal_b, area_m2 }` + `PanelArraySpec`; the CLOSED `PointingSource` enum — `TrueAttitude` (`AttitudeSource`) / analytic fallbacks — with the frozen attitude-first rule and no-silent-fallback error semantics; the frozen-convention-9 incidence single home (`lvlh_incidence` relocated bit-identically out of `power/energy.rs`); the per-sample `evaluate_array_illumination` evaluator; eclipse model selector (cylindrical frozen default, conical via `environment/eclipse`) — see "Geometry: Panels, Attitude Incidence, Conical Eclipse (P4)" |
| P5 | Load timeline composition — **COMPLETE** | `power/loads/`: `LoadTimeline` — per-source named channels + exact left-to-right total on an explicit `MarchGrid`; `Base`, `ModeScheduleSpec`, `CommsTransmit` (schedule or `CommsTelemetry`-derived energy intervals), `AdcsActuators` (wheel `\|τ·ω\|/η + idle` with momentum-derived ω + MTQ `(m/k)²·R` from the explicit `MtqDipoleSeries`), `PayloadDuty` (`from_payload` params-present rule); new optional electrical params on `ReactionWheelSpec` / `MagnetorquerSpec` / `PayloadSpec` (back-compat); grid trio relocated to `math/numerics/grid.rs` — see "Load Timeline Composition (P5)" |
| P6 | Standalone power service + analysis — **COMPLETE** | `power/simulation/` (`march.rs` + `service.rs`): the two-tier ZOH march — `energy_balance_march` (the bit-frozen C7 `battery_step_wh` recurrence) / `electrical_march` (per-sample P2 EPS solve, frozen thermal initial condition) — and `PowerSimulationService` with the FROZEN simulate order over a trajectory `StateProvider` (`resolve_power_subsystem` precedence, attitude-first pointing, P4 geometry, P5 loads, `MAX_POWER_SIM_SAMPLES`); `analysis/power/` (`telemetry.rs` + `metrics.rs`): `PowerTelemetry` SoA + `LoadShedEvent` + metrics (min SoC, DoD margin, per-orbit energy balance, worst eclipse, energy shares, FEC throughput); the run bridge `SimulationRunPowerAdapter` (`simulation/power.rs`) + `SimulationRun::power_analysis()` — see "Standalone Power Service and Analysis Layer (P6)" |
| P7 | Coupled comms gate upgrade — **COMPLETE** | `power/simulation/transmit.rs`: trait `TransmitPowerModel` (`sample_count` / `step(index, transmit_requested)` → `{transmit_allowed, sample}` / `final_sample`); `EnergyBalanceModel` (bit-identical — goldens prove) and `ElectricalModel` (P2 EPS wrap, frozen gate: strictly-above-floor AND projected at-least-floor AND no candidate shed) impls; comms flow consumes the trait (`run` keeps the `PowerFlowInput` adapter, `run_with_model` is the electrical entry); per-tier model selection in the comms service; the P0 re-export shim DELETED; optional `soc`/`bus_v` telemetry channels; N4 per-node initial-SoC upgrade + the DOCUMENTED electrical/trait network deferral — see "Coupled Comms Transmit-Gate Upgrade (P7)" |
| P8 | Transport + python surface — **COMPLETE** | `simulate-power` operation (`native/config` DTO + registry + NDJSON rows + roundtrip example + CLI `leibniz power` subcommand); `_native` bindings family + `PowerAnalyzer` python facade with numpy channels; example `examples/python/20_power_budget.py`; python golden + cross-surface parity artifacts — see "Transport and Python Surface (P8)" |
| P9 | Mission-life degradation — **COMPLETE** | `mission/power/degradation.rs` specs (`ArrayDegradationSpec` / `BatteryDegradationSpec` / `DegradationSpec`, `mission_start_et_s` begin-of-life epoch) + `power/degradation/` factor math (`SECONDS_PER_JULIAN_YEAR`, `years_since`, compound `AnnualRate` / interpolated-and-held `BolEol` array factor on the CURRENT axis, battery calendar-compound × cycle-linear capacity factor with the `MIN_BATTERY_CAPACITY_FACTOR` floor, `fec_from_soc_series`); step-START per-step evolution inside `electrical_march` (`DegradationMarchInput`, capacity fade folded via `BatteryPackModel::with_capacity_factor`, temperature from UNDEGRADED flux); the optional three-channel telemetry group; DTO/bindings/python surface; all parameters optional (absent = zero degradation, bit-identical to P6); Electrical-tier-only v1 (`ElectricalModel::new` guards the comms-coupled path) — see "Mission-Life Degradation (P9)" |
| P10 | Validation, goldens, docs — **COMPLETE** | Golden LEO eclipse-cycle scenario (`power_golden_p10.rs` embedded pinned constants + the real-ephemeris python twin `test_golden_p10.py` / `power_p10_python_golden.json`); the cross-tier consistency bound (`power_cross_tier_p10.rs`, SoC within 1e-6 absolute on the matched config — a documented bound, not equality); the M12-policy external-baseline store (`validation/baselines/leibniz_power/`, regression-locked at 1e-9, external comparison pending); five new `VALIDATION_MATRIX.md` acceptance metrics (`soc_abs`, `battery_v_abs`, `energy_balance_rel`, `shed_epoch_abs_s`, `gate_epoch_abs_s`) + the "Power Validation, Goldens, and External Baselines (P10) Cases" section; this page complete — see "Validation, Goldens, and External Baselines (P10)" |

Sequencing is strictly serial P0 → P10; every milestone leaves the
whole workspace green.

## Deferred (explicit)

Plan v2 deferrals (out of scope for P0–P10):

- panel self-shadowing
- thermal-subsystem coupling (array temperature stays parametric)
- multi-body eclipse for power (central-body occultation only)
- fluence-based radiation degradation (the P9 models are rate/anchor
  parameterizations, not environment-driven)
- battery aging beyond FEC + calendar fade
- comms-coupled transmit-gate degradation and N4 network degradation —
  the v1 guard in `ElectricalModel::new`
  (`power/simulation/transmit.rs`) rejects a degradation-carrying
  subsystem on the comms-coupled path; run degraded studies through
  the standalone `PowerSimulationService` (see "Mission-Life
  Degradation (P9)")
- battery internal-resistance growth — P9 v1 fades CAPACITY only
  (`BatteryPackModel::with_capacity_factor` → `capacity_ah`);
  `voc_v(soc)` and `r_int` stay undegraded
- sim-time FSW power (kernel-coupled load shedding)
- marengo-viz power channel export

P10 closure note: the Leibniz-side halves of the external validation
are LANDED (the frozen baseline store, goldens, and matrix rows), but
the external STK/GMAT-class comparison itself remains PENDING — no
external tool was installed (the plan forbids it); tracked, with the
frozen acceptance targets, in the `VALIDATION_MATRIX.md` section
"Pending External Comparison (P10)".

Still-open C7 deferrals and the milestones that close them:

- ~~the comms service does not consume `Spacecraft.power`~~ — CLOSED
  in P3: validation rule (a3) adopts `Spacecraft.power` for
  gate-eligible (ground downlink) requests through
  `resolve_power_subsystem`; the explicit request field wins (see
  "Current State After P3"). The N4 network path got its per-node
  initial-SoC upgrade in P7; network-side `Spacecraft` precedence
  stays out of scope (see the P7 section)
- ~~the battery starts FULL with no `initial_soc` configuration~~ —
  CLOSED in P3: `PowerSubsystem.initial_soc` (default exactly `1.0`,
  bit-identical to start-full) feeds the march through
  `PowerFlowInput.initial_battery_wh`
- ~~cylindrical-only eclipse~~ — CLOSED in P4: the `EclipseModel`
  selector on `evaluate_array_illumination` reaches the
  `environment/eclipse` conical single home; cylindrical stays the
  frozen regression default, central-body occultation only (multi-body
  stays a v2 deferral) — see "Geometry: Panels, Attitude Incidence,
  Conical Eclipse (P4)"
- ~~no attitude-driven incidence (analytic `SunTracking` /
  `BodyFixedLvlh` only)~~ — CLOSED in P4 at the geometry level:
  `PointingSource::TrueAttitude` + the frozen-convention-9
  `attitude_incidence` single home. SERVICE consumption LANDED with
  the P6 march (`PowerSimulationService`, Electrical tier). The comms
  electrical precompute (P7) runs the P4 geometry too, but through
  the ANALYTIC pointing path only — attitude-driven incidence on the
  COMMS request is an explicit P7 non-goal (see the P7 section)
- power gating is ground-downlink-only in the comms march (relay-fed
  and uplink gating rejected) — confirmed as a P7 non-goal, the
  (f2)/(f3) rejections are tier-independent
- electrical-tier and trait-based N4 network power: the DOCUMENTED P7
  deferral — the per-node load-valued gate with post-routing load
  booking (`netflow.rs` `compute_gates` / `finish_step`) does not fit
  the single-spacecraft boolean-request trait (see the P7 section)
- `CommsTelemetry` shed channel: a P7 non-goal (shed is visible only
  through the electrical channels)

P6 scope boundaries and gotchas (explicit):

- **Per-panel electrical mismatch** — the Electrical tier maps a
  multi-panel array onto ONE IV circuit through the AREA-WEIGHTED
  mean incidence (`g_effective = irradiance · effective_area_m2 /
  total_area_m2 · nu`); per-string IV solves for panels at different
  incidences are out of scope.
- **No summary block on `PowerSimulationResponse`** — the response
  carries telemetry only; every derived number is an
  `analysis/power` metric BY DESIGN (the analysis layer never
  imports `power/`, and the service never precomputes analysis).
- **Span containment is REQUIRED** — unlike the comms march, the P6
  request rejects a `time_span` not contained in the provider's
  `time_bounds()`, because the `Trajectory` `StateProvider` clamps
  out-of-span queries SILENTLY: an uncontained span would march on
  silently frozen endpoint states instead of failing loudly.
- **The run-adapter epoch is an explicit caller parameter** — the
  run time grid is epoch-RELATIVE and the scenario epoch is not
  stored on `SimulationRun`, so `attitude_source` /
  `attitude_samples_to_source` take `epoch_et_s` explicitly; callers
  anchor the absolute TDB axis themselves.
- ~~Transport / python surface is P8~~ — CLOSED in P8: the
  `simulate-power` config operation, the CLI `leibniz power`
  subcommand, and the `PowerAnalyzer` python facade all drive the P6
  service (see "Transport and Python Surface (P8)").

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
- P2 EPS solve guards: `native/core/tests/power_eps_taper_p2.rs`,
  `native/core/tests/power_eps_det_p2.rs`,
  `native/core/tests/power_eps_solve_p2.rs`
- P3 spec-surface + tier-plumbing guards:
  `native/core/tests/power_specs_solar_p3.rs`,
  `native/core/tests/power_specs_battery_p3.rs`,
  `native/core/tests/power_specs_eps_p3.rs`,
  `native/core/tests/power_subsystem_p3.rs`,
  `native/core/tests/power_precedence_p3.rs`
- P4 geometry guards:
  `native/core/tests/power_geometry_panels_p4.rs`,
  `native/core/tests/power_geometry_incidence_p4.rs`,
  `native/core/tests/power_geometry_eclipse_p4.rs`
- P5 load-composition guards:
  `native/core/tests/power_loads_intervals_p5.rs`,
  `native/core/tests/power_specs_actuators_p5.rs`,
  `native/core/tests/power_loads_timeline_p5.rs`,
  `native/core/tests/power_loads_comms_payload_p5.rs`,
  `native/core/tests/power_loads_adcs_p5.rs`,
  `native/core/tests/power_loads_integration_p5.rs`
- P6 service + analysis guards:
  `native/core/tests/power_analysis_telemetry_p6.rs`,
  `native/core/tests/power_analysis_metrics_p6.rs`,
  `native/core/tests/power_simulation_march_p6.rs`,
  `native/core/tests/power_simulation_service_p6.rs`,
  `native/core/tests/power_run_adapter_p6.rs`
- P7 coupled-gate guards:
  `native/core/tests/power_transmit_model_p7.rs`,
  `native/core/tests/comms_electrical_gate_p7.rs` (plus the in-module
  tests of `comms/simulation/flow.rs`, `analysis/comms/telemetry.rs`,
  and `comms/network/power.rs`, and the renamed boundary tests in
  `power_precedence_p3.rs` / `comms_network_service_n4.rs`)
- P8 transport + python-surface guards:
  `native/config/tests/power_transport_p8.rs`,
  `native/config/tests/power_python_parity_p8.rs`,
  `python/tests/api/power/test_specs.py` /
  `test_simulation.py` / `test_golden.py`, the committed baseline
  `validation/baselines/power_p8_python_golden.json`, and the
  in-module bindings tests of `native/bindings/src/types/power/`
  and `native/bindings/src/types/mod.rs`
  (`register_exports_power_dtos`)
- P10 validation golden + baseline guards:
  `native/core/tests/power_golden_p10.rs`,
  `native/core/tests/power_cross_tier_p10.rs`,
  `native/core/tests/validation_baselines_power_p10.rs`,
  `python/tests/api/power/test_golden_p10.py`
- Validation coverage: `validation/VALIDATION_MATRIX.md`, sections
  "Power Subsystem and Transmit Gating (C7) Native Cases", "Power
  Domain Extraction (P0) Native Cases", "Electrical Component
  Models (P1) Native Cases", "EPS Topology and Bus Solve (P2)
  Native Cases", "Spec Surface and Tier Plumbing (P3) Native
  Cases", "Power Geometry: Panels, Attitude Incidence, Conical
  Eclipse (P4) Native Cases", "Power Load Timeline Composition
  (P5) Native Cases", "Standalone Power Service and Analysis
  Layer (P6) Native Cases", "Coupled Comms Transmit-Gate
  Upgrade (P7) Native Cases", "Power Transport and Python
  Surface (P8) Cases", "Mission-Life Degradation (P9) Native
  Cases", and "Power Validation, Goldens, and External Baselines
  (P10) Cases" (with its "Pending External Comparison (P10)"
  subsection and the five power acceptance metrics)
- Validation artifact homes: `validation/baselines/leibniz_power/`
  (the P10 CSV baseline store — `leo_eclipse_energy_soc.csv`,
  `leo_eclipse_electrical.csv`, README with the frozen reproduction
  configs and pending-external acceptance targets),
  `validation/baselines/power_p8_python_golden.json` (the P8 python
  golden), and `validation/baselines/power_p10_python_golden.json`
  (the P10 python twin golden)
- Master plan (authoritative source of the conventions and milestone
  table reproduced here): the approved power master plan P0–P10
  (2026-07-09), branch `power-sim-leibniz`
