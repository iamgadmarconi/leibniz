# Leibniz Power Baselines (P10)

Frozen Leibniz-side power baselines for the two documented LEO eclipse
scenarios. External comparison tools (STK, GMAT, Basilisk) cannot run in
the Leibniz CI environment, so these artifacts freeze the Leibniz results
with exact reproduction configs; the external cross-comparison is a
**pending** follow-up (see "Pending external comparison" below). This
follows the ADCS M12 policy (`validation/baselines/leibniz_adcs/`).

Guarded by `native/core/tests/validation_baselines_power_p10.rs`
(tests `leo_eclipse_energy_soc_baseline_matches_stored_artifact`,
`leo_eclipse_electrical_baseline_matches_stored_artifact`,
`baseline_artifacts_are_well_formed`,
`energy_baseline_satisfies_closed_form_eclipse_physics`,
`electrical_baseline_satisfies_soc_bounds_and_balance_gates`).

## Regeneration

```
LEIBNIZ_WRITE_BASELINES=1 cargo test -p native-core --test validation_baselines_power_p10
```

Without the env var the tests parse the stored CSVs and compare them
against a fresh run within **1e-9** absolute per column.

**`generated:` header stamp**: by default the writer stamps the frozen
FIRST-generation date (`2026-07-11`), so regenerating **unchanged**
physics produces a byte-identical artifact. When regenerating after an
**intended** behavior change, set the override so the artifact carries
its true provenance (external comparators reconcile artifact vintage
against this header):

```
LEIBNIZ_WRITE_BASELINES=1 LEIBNIZ_BASELINE_GENERATED_DATE=YYYY-MM-DD \
  cargo test -p native-core --test validation_baselines_power_p10
```

## Conventions (frozen)

- **Units**: power W, battery energy Wh, capacity Ah, voltage V,
  current A, temperature K; areas m^2; irradiance W/m^2.
- **SoC**: in [0, 1] over FULL capacity; usable floor
  `soc_floor = 1 - depth_of_discharge_limit`;
  `battery_wh = soc * capacity_wh`.
- **Sign**: battery current positive = CHARGING (discharge is negative
  charge). Per-step balance identity:
  `P_array = P_loads + P_battery_charge + P_shunt + P_losses`.
- **Time**: TDB `et` seconds past J2000 everywhere; the `t_s` column is
  the absolute march grid time.
- **March**: ZOH on an explicit grid, grid time by the frozen product
  rule `t_i = start + i * step`; every gate/shed decision is evaluated
  at step START; the sample-`i` powers drive the `i -> i+1` update.
- **Eclipse**: cylindrical shadow (`environment/eclipse`), binary
  `shadow_fraction` (1.0 lit, 0.0 dark).
- **Incidence**: ideal sun tracking — incidence factor exactly 1.0
  whenever sunlit (both scenarios).
- **CSV format**: `#`-prefixed header comment lines, then
  comma-separated data rows written with Rust `{:.17e}` formatting
  (18 significant digits, exact f64 round-trip).

## Shared scenario geometry (external reproducers take note)

Both scenarios march the PUBLIC `PowerSimulationService`
(`native/core/src/power/simulation/service.rs`) over the identical
orbit/sun/span/step:

| Item | Frozen value |
| --- | --- |
| Orbit | circular equatorial, radius R = 7000.0 km, mu = 398600.4418 km^3/s^2 (the textbook value, deliberately NOT the body-catalog value, so external tools reproduce it exactly) |
| Orbit rate | W = sqrt(mu/R^3) ~ 1.0780e-3 rad/s (period ~5828.5 s) |
| Craft state at t | position R [cos(Wt), sin(Wt), 0] km, velocity R W [-sin(Wt), cos(Wt), 0] km/s (starts on the sun line, fully lit) |
| **Sun** | **FIXED at [1.495978707e8, 0, 0] km from Earth in J2000** — 1 au on the +x axis, zero velocity. Trivially configurable in STK/GMAT-class tools as a fixed sun vector; no ephemerides are consulted. |
| Solar flux | inverse-square: `irradiance = 1361.0 * (1.495978707e8 / range_km)^2` W/m^2 with `range_km` the craft-to-sun distance (slightly above 1361 on the sun side of the orbit) |
| Occulting body | Earth at the origin, radius **6378.137 km** (the Leibniz body-registry value, echoed here; the ONLY registry number the scenarios consume) |
| Eclipse model | cylindrical; closed-form entry/exit at orbit angle pi -/+ alpha, alpha = asin(6378.137/7000) — t_in ~ 1851.1 s, t_out ~ 3977.4 s (orbit two adds one period) |
| Span / step | t = 0, 30, ..., 11700 s (step 30.0 s, 391 samples, ~2 orbits) |
| Loads | base load only, constant 150.0 W (no transmit/payload/actuator sources) |

## Scenario P-A — `leo_eclipse_energy_soc.csv` (EnergyBalance tier)

The exact bit-frozen C7 Wh energy-balance math — the externally
simplest case.

| Item | Frozen value |
| --- | --- |
| Fidelity tier | `PowerModelFidelity::EnergyBalance` (the subsystem default) |
| Solar array | `SolarArraySpec::new(4.0, 0.3, SunTracking)` — area 4.0 m^2, cell efficiency 0.3, ideal sun tracking (incidence exactly 1) |
| Battery | `BatterySpec::new(420.0, 0.8, 0.95, 0.92)` — capacity 420.0 Wh, depth-of-discharge limit 0.8 (floor 84 Wh, soc_floor 0.2), charge efficiency 0.95, discharge efficiency 0.92 |
| Loads | `LoadSpec::new(150.0, [])` — base 150.0 W |
| Initial SoC | 1.0 (the default: battery starts FULL) |
| Array power | `irradiance * 4.0 * 0.3 * incidence * shadow_fraction` (the frozen C7 factor order; ~1633 W lit, 0 dark) |
| Battery update | per 30 s step: `delta_wh = net_w * 30 / 3600`, times 0.95 when charging, divided by 0.92 when discharging; assignment clamp onto [84, 420] Wh |

**Columns**: `t_s, soc, array_p_w, load_p_w, shadow_fraction`
(every sample, 391 rows).

**Stored-artifact physics gates**
(`energy_baseline_satisfies_closed_form_eclipse_physics`, asserted on
the CSV itself so it is not purely self-referential): dark-sample run
boundaries within ONE 30 s step of the closed-form epochs
`t_in = (pi - alpha)/W`, `t_out = (pi + alpha)/W` (plus one period for
orbit two); soc within [0.2, 1.0] (exact by clamp construction; the
floor `1 - 0.8` is one f64 rounding below decimal 0.2); away from clamp
onsets, the lit-and-charging soc slope equals
`(array_p_w - load_p_w) * 0.95 / 3600 / 420` per second and the dark
slope equals `-load_p_w / 0.92 / 3600 / 420` per second, each within
1e-6 relative (the frozen C7 piecewise-linear closed form). Observed
soc range in the frozen artifact: [0.7703, 1.0].

## Scenario P-B — `leo_eclipse_electrical.csv` (Electrical tier, DET)

Same orbit/sun/span/step and legacy scalars, plus the electrical block
(IV-curve array, equivalent-circuit battery, DirectEnergyTransfer bus).

| Item | Frozen value |
| --- | --- |
| Fidelity tier | `PowerModelFidelity::Electrical` |
| Legacy scalars | identical to P-A (`SolarArraySpec::new(4.0, 0.3, SunTracking)`, `BatterySpec::new(420.0, 0.8, 0.95, 0.92)`, `LoadSpec::new(150.0, [])`) — the DoD limit sets soc_floor 0.2; the legacy efficiencies are ignored by this tier |
| Solar cell | `SolarCellSpec::new(2.70, 0.52, 2.41, 0.50, 1361.0, 301.15, 0.0004, -0.0062)` — voc 2.70 V, isc 0.52 A, vmp 2.41 V, imp 0.50 A at g_ref 1361 W/m^2 / t_ref 301.15 K; alpha_isc 0.0004 A/K, beta_voc -0.0062 V/K |
| Array circuit | `ArrayCircuitSpec::new(20, 30)` — 20 cells per string, 30 strings |
| Array thermal | `ArrayThermalSpec::new(0.90, 1.62, 210.0, 9000.0)` — absorptivity 0.90, effective (two-sided) emissivity 1.62, sink 210.0 K, areal heat capacity 9000.0 J/(m^2 K); initial condition = radiative equilibrium at the first sample's flux, then the exponential ZOH update per step |
| Battery cell | `BatteryCellSpec::new([(0.0, 3.0), (0.5, 3.6), (1.0, 4.1)], 0.05, 3.0, Some(0.99))` — piecewise-linear voc(soc) table, internal resistance 0.05 ohm, capacity 3.0 Ah, coulombic efficiency 0.99 |
| Battery pack | `BatteryPackSpec::new(8, 4)` — 8 series x 4 parallel: pack voc span 24.0..32.8 V, pack resistance 0.1 ohm, pack capacity 12.0 Ah |
| EPS | `EpsSpec::new(DirectEnergyTransfer, 0.96, 0.90)` — DET topology, harness efficiency 0.96, charge taper from soc 0.90 |
| Initial SoC | 0.65 (`with_initial_soc(0.65)`) |
| Panels | the service default single panel at the legacy area (analytic sun tracking; the panel normal is a placeholder ignored by the analytic pointing) |
| Effective irradiance | `g_effective = irradiance * incidence * shadow_fraction` (plane-of-array; the IV model consumes irradiance directly — collecting area enters through the cell datasheet times the 20x30 circuit) |
| Bus solve | the frozen P2 one-iteration DET operating point (`power/eps/det.rs`): seed at the battery open-circuit voltage, one exact battery quadratic solve, one array re-evaluation at the bus voltage |

**Columns**: `t_s, soc, battery_v, battery_i_a, bus_v, array_p_w,
load_p_w, shunt_p_w, shadow_fraction` (every sample, 391 rows).
`battery_v` is the exact pack terminal voltage at the booked current;
`bus_v` is the DET one-iteration operating-point voltage (they differ
by the documented one-iteration approximation).

**Stored-artifact physics gates**
(`electrical_baseline_satisfies_soc_bounds_and_balance_gates`):

- soc within [soc_floor, 1.0] at every sample (observed range in the
  frozen artifact: [0.65, 0.99998]);
- **pack voc window, reconstructed**: the open-circuit voltage
  recovered from the exact ohmic terminal law,
  `voc = battery_v - 0.1 * battery_i_a`, must lie within the frozen
  voc table span **[24.0, 32.8] V**. The RAW terminal voltage
  legitimately exceeds the voc span by the ohmic term `r_pack * i`
  during bulk charging (observed max 33.14 V at ~11.5 A charge
  current), so the gate targets the reconstruction — which is
  voc-table-bounded by construction — rather than the raw channel;
- **bus power balance** at every sample:
  `|array_p_w - (load_p_w / 0.96 + battery_v * battery_i_a +
  shunt_p_w)| <= 1e-6 * max(1, array_p_w)`. Verified against the
  frozen 10-step EPS order (`power/eps/solve.rs`): step 4 books
  `loss_p_w = load_p_w / harness - load_p_w`, so the step-10 identity
  collapses to `array = load/harness + battery_p + shunt`; the booked
  `battery_i_a` is the exact inverse of
  `p = i * (voc + r i) = i * battery_v` (the step-6b brownout guard
  keeps every discharge feasible, so the quadratic never saturates),
  hence `battery_v * battery_i_a` reconstructs the booked battery
  terminal power to rounding (observed max residual 1.1e-13 W in the
  frozen artifact). NOTE: DET's `bus_v` does NOT satisfy this
  reconstruction — it is the step-5 seed operating point under the
  one-iteration approximation — which is why the gate uses
  `battery_v`;
- **sign gates** (frozen convention: positive = charging):
  `battery_i_a < 0` at every full-shadow sample; `battery_i_a >= 0`
  whenever the array covers the grossed-up load.

## Determinism

The power march is fully deterministic — **no RNG anywhere** (frozen
plan convention). Same-environment reruns are **bit-identical**, so any
regression-gate failure signals a real behavior change, not noise.
Across platforms/toolchains, libm `sin`/`cos`/`asin`/`sqrt`
implementations may differ in the last ulp; the 1e-9 regression
tolerance absorbs that drift.

---

## Pending external comparison

The external half of the P10 validation is pending and tracked by the
power master plan. Target tools:

- **STK** (AGI/Ansys): Solar Panel tool / Power analysis with a fixed
  sun vector, cylindrical shadow, and a scripted battery balance for
  P-A; the EPS-level battery/bus models for P-B.
- **GMAT or Basilisk-class power models**: Basilisk
  `simpleSolarPanel` / `simpleBattery` / `simplePowerSink` (P-A) and
  its battery/bus extensions, or an equivalent GMAT power scripting
  setup, under the identical frozen configs above.

**Acceptance targets** (quoted by the P10 docs package; evaluated over
the full two-orbit span under the identical frozen configs):

| Quantity | Target |
| --- | --- |
| `soc_abs` | at most **0.01** absolute per sample |
| `battery_v_abs` (P-B) | at most **0.05 V** per sample |
| Eclipse entry/exit epochs | within **one 30 s sample step** |
