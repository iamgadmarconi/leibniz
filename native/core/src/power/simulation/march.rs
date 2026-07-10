//! The power march (P6, owned by p6-march): ZOH time-stepping over an
//! explicit grid for both fidelity tiers.
//!
//! Frozen conventions: power in W, battery energy in Wh, SoC in [0,1]
//! over FULL capacity (`battery_wh = soc * capacity_wh`), battery
//! current positive = CHARGING, temperatures in K. Per-step balance
//! identity (test invariant, 1e-12 relative):
//! `P_array = P_loads + P_battery_charge + P_shunt + P_losses`, with
//! discharge as negative charge. ZOH semantics identical to the comms
//! march; shed decisions evaluated at step START. `EnergyBalance` is
//! the exact existing C7 math, bit-frozen forever. Fully deterministic
//! — no RNG.

use crate::{
    analysis::{LeibnizError, LeibnizResult},
    mission::power::BatterySpec,
    power::{
        electrical::{BatteryPackModel, FlatPlateThermalModel, SolarArrayModel},
        energy::battery_step_wh,
        eps::{EpsModel, EpsStepInput},
    },
};

/// Inputs to the EnergyBalance-tier march (the bit-frozen C7 math).
///
/// `array_p_w` and `load_w` are ZOH series over the march grid;
/// `initial_battery_wh` is absolute battery energy in Wh.
#[derive(Debug, Clone, Copy)]
pub struct EnergyMarchInput<'a> {
    /// Battery spec (capacity Wh, DoD floor, charge/discharge efficiencies).
    pub battery: &'a BatterySpec,
    /// Initial battery energy in Wh (absolute, not SoC).
    pub initial_battery_wh: f64,
    /// Delivered array power series in W (ZOH over the grid).
    pub array_p_w: &'a [f64],
    /// Total load power series in W (ZOH over the grid).
    pub load_w: &'a [f64],
    /// Grid step in seconds.
    pub step_s: f64,
}

/// Outputs of the EnergyBalance-tier march.
///
/// `battery_wh = soc * capacity_wh` (frozen SoC convention, SoC in
/// [0,1] over FULL capacity).
#[derive(Debug, Clone, PartialEq)]
pub struct EnergyMarchOutput {
    /// Battery energy series in Wh.
    pub battery_wh: Vec<f64>,
    /// State-of-charge series in [0,1] over FULL capacity.
    pub soc: Vec<f64>,
}

/// Inputs to the Electrical-tier march.
///
/// `g_effective_w_m2` is the effective irradiance series (incidence
/// and shadow already applied) in W/m^2; temperatures in K.
#[derive(Debug, Clone, Copy)]
pub struct ElectricalMarchInput<'a> {
    /// Solar array electrical model.
    pub array: &'a SolarArrayModel,
    /// Battery pack electrical model.
    pub battery: &'a BatteryPackModel,
    /// EPS topology/solve model.
    pub eps: &'a EpsModel,
    /// Optional array thermal model; `None` holds `t_ref_k`.
    pub thermal: Option<&'a FlatPlateThermalModel>,
    /// Reference array temperature in K (used when `thermal` is None).
    pub t_ref_k: f64,
    /// Effective irradiance series in W/m^2 (incidence and shadow applied).
    pub g_effective_w_m2: &'a [f64],
    /// Total load power series in W (ZOH over the grid).
    pub load_w: &'a [f64],
    /// Initial state of charge in [0,1] over FULL capacity.
    pub initial_soc: f64,
    /// Grid step in seconds.
    pub step_s: f64,
}

/// Outputs of the Electrical-tier march.
///
/// Sign convention: `battery_i_a` and `battery_p_w` positive =
/// CHARGING (discharge is negative charge). Per-step balance identity
/// (1e-12 relative): `array_p_w = load_p_w + battery_p_w + shunt_p_w
/// + loss_p_w`.
#[derive(Debug, Clone, PartialEq)]
pub struct ElectricalMarchOutput {
    /// State-of-charge series in [0,1] over FULL capacity.
    pub soc: Vec<f64>,
    /// Battery terminal voltage series in V.
    pub battery_v: Vec<f64>,
    /// Battery current series in A (positive = CHARGING).
    pub battery_i_a: Vec<f64>,
    /// Bus voltage series in V.
    pub bus_v: Vec<f64>,
    /// Delivered array power series in W.
    pub array_p_w: Vec<f64>,
    /// Delivered load power series in W.
    pub load_p_w: Vec<f64>,
    /// Shunt-dissipated power series in W.
    pub shunt_p_w: Vec<f64>,
    /// Conversion-loss power series in W.
    pub loss_p_w: Vec<f64>,
    /// Battery power series in W (positive = CHARGING).
    pub battery_p_w: Vec<f64>,
    /// Array temperature series in K.
    pub array_temp_k: Vec<f64>,
    /// Per-sample load-shed flags (decision at step START).
    pub shed: Vec<bool>,
}

/// Validate the march step duration: finite and strictly positive.
fn validate_step_s(step_s: f64) -> LeibnizResult<()> {
    if !step_s.is_finite() || step_s <= 0.0 {
        return Err(LeibnizError::validation(format!(
            "power march step_s must be finite and strictly positive, got {step_s}"
        )));
    }
    Ok(())
}

/// Validate a pair of parallel per-sample input series: equal, non-zero
/// lengths. Returns the shared length `n`.
fn validate_series_lengths(
    len_a: usize,
    name_a: &str,
    len_b: usize,
    name_b: &str,
) -> LeibnizResult<usize> {
    if len_a == 0 || len_b == 0 {
        return Err(LeibnizError::validation(format!(
            "power march input series {name_a} and {name_b} must be non-empty \
             (got lengths {len_a} and {len_b})"
        )));
    }
    if len_a != len_b {
        return Err(LeibnizError::validation(format!(
            "power march input series {name_a} (length {len_a}) and {name_b} \
             (length {len_b}) must have equal lengths"
        )));
    }
    Ok(len_a)
}

/// Validate every entry of a named per-sample input series: finite and
/// at least `0.0`.
fn validate_series_entries(series: &[f64], name: &str) -> LeibnizResult<()> {
    for (index, &value) in series.iter().enumerate() {
        if !value.is_finite() || value < 0.0 {
            return Err(LeibnizError::validation(format!(
                "power march {name}[{index}] must be finite and at least 0.0, got {value}"
            )));
        }
    }
    Ok(())
}

/// March the EnergyBalance tier (the exact existing C7 math,
/// bit-frozen forever) over the input grid.
///
/// FROZEN march (frozen convention 5 — the march adds NO arithmetic of
/// its own beyond the per-sample SoC division):
/// `battery_wh[0] = initial_battery_wh`; for `i` in `0..n-1`:
/// `battery_wh[i+1] = battery_step_wh(battery, battery_wh[i],
/// array_p_w[i] - load_w[i], step_s)` — the exact bit-frozen C7
/// function (`power/energy.rs`, assignment clamp onto
/// `[floor_wh, capacity_wh]`; its formula is NEVER re-derived here).
/// `soc[i] = battery_wh[i] / battery.capacity_wh()` per sample (plain
/// division; frozen SoC convention 2). ZOH: the sample-`i` powers hold
/// over the step from sample `i` to sample `i+1`.
///
/// The energy tier never sheds and carries no electrical channels (the
/// service leaves those telemetry channels empty).
///
/// Validation (loud, naming fields): the battery spec is re-validated
/// defensively; `step_s` finite strictly positive; `array_p_w` and
/// `load_w` of equal non-zero length with every entry finite and at
/// least `0.0`; `initial_battery_wh` finite and within the closed
/// interval `[battery.floor_wh(), battery.capacity_wh()]` (the P3
/// `initial_battery_wh` single home guarantees this for service
/// callers; re-checked defensively).
pub fn energy_balance_march(input: EnergyMarchInput<'_>) -> LeibnizResult<EnergyMarchOutput> {
    input.battery.validate()?;
    validate_step_s(input.step_s)?;
    let n = validate_series_lengths(
        input.array_p_w.len(),
        "array_p_w",
        input.load_w.len(),
        "load_w",
    )?;
    validate_series_entries(input.array_p_w, "array_p_w")?;
    validate_series_entries(input.load_w, "load_w")?;
    let floor_wh = input.battery.floor_wh();
    let capacity_wh = input.battery.capacity_wh();
    if !input.initial_battery_wh.is_finite()
        || input.initial_battery_wh < floor_wh
        || input.initial_battery_wh > capacity_wh
    {
        return Err(LeibnizError::validation(format!(
            "power march initial_battery_wh must be finite and within \
             [floor_wh = {floor_wh}, capacity_wh = {capacity_wh}], got {}",
            input.initial_battery_wh
        )));
    }

    // FROZEN march: seed with the initial state, then one bit-frozen
    // battery_step_wh per step — no other arithmetic.
    let mut battery_wh = Vec::with_capacity(n);
    battery_wh.push(input.initial_battery_wh);
    for i in 0..n - 1 {
        let next = battery_step_wh(
            input.battery,
            battery_wh[i],
            input.array_p_w[i] - input.load_w[i],
            input.step_s,
        );
        battery_wh.push(next);
    }
    // Frozen convention 2: soc = battery_wh / capacity_wh, plain
    // per-sample division over FULL capacity.
    let soc = battery_wh.iter().map(|&wh| wh / capacity_wh).collect();
    Ok(EnergyMarchOutput { battery_wh, soc })
}

/// The SINGLE HOME of the array temperature-series rule (the P6
/// `electrical_march` step (1); consumed unchanged by the P7
/// `ElectricalModel` — never re-derived anywhere else).
///
/// FROZEN rule: with no thermal model every sample is held at the cell
/// reference temperature `t_ref_k` (the documented
/// `ElectricalPowerSpec::validate` forward note). With a thermal
/// model: `array_temp_k[0] = thermal.equilibrium_temperature_k(g[0])`
/// — the FROZEN deterministic initial condition, radiative equilibrium
/// at the first sample's incident flux — then for `i` in `0..n-1`:
/// `array_temp_k[i+1] = thermal.step_temperature_k(array_temp_k[i],
/// g[i], step_s)`, the exact P1 exponential ZOH update
/// (`power/electrical/thermal.rs`).
///
/// An empty `g_effective_w_m2` returns an empty series (callers
/// validate non-emptiness at their own boundaries). Fully
/// deterministic — no RNG; bit-identical on replay.
pub fn array_temperature_series_k(
    thermal: Option<&FlatPlateThermalModel>,
    t_ref_k: f64,
    g_effective_w_m2: &[f64],
    step_s: f64,
) -> Vec<f64> {
    let n = g_effective_w_m2.len();
    let mut array_temp_k = Vec::with_capacity(n);
    if n == 0 {
        return array_temp_k;
    }
    match thermal {
        None => array_temp_k.resize(n, t_ref_k),
        Some(thermal) => {
            array_temp_k.push(thermal.equilibrium_temperature_k(g_effective_w_m2[0]));
            for i in 0..n - 1 {
                let next =
                    thermal.step_temperature_k(array_temp_k[i], g_effective_w_m2[i], step_s);
                array_temp_k.push(next);
            }
        }
    }
    array_temp_k
}

/// March the Electrical tier (array/battery/EPS solve per step) over
/// the input grid.
///
/// FROZEN march order:
///
/// 1. TEMPERATURE series first. If `thermal` is `None`,
///    `array_temp_k[i] = t_ref_k` for every sample — the documented
///    `ElectricalPowerSpec::validate` forward note
///    (`mission/power/mod.rs`): an absent thermal spec holds the array
///    at the cell reference temperature. Else
///    `array_temp_k[0] = thermal.equilibrium_temperature_k(g[0])` —
///    the FROZEN deterministic initial condition: radiative
///    equilibrium at the first sample's incident flux — and for `i` in
///    `0..n-1`: `array_temp_k[i+1] = thermal.step_temperature_k(
///    array_temp_k[i], g[i], step_s)`, the exact P1 exponential ZOH
///    update (`power/electrical/thermal.rs`).
/// 2. EPS series. `soc[0] = initial_soc`; for EVERY sample `i` in
///    `0..n` the FROZEN P2 10-step solve `eps.step(...)`
///    (`power/eps/solve.rs`) runs on the step-START state (frozen
///    convention 4) and its channels are recorded;
///    `battery_v[i] = battery.terminal_voltage_v(soc[i],
///    result.battery_i_a)` — the exact pack terminal voltage at the
///    booked current (for DET this can differ from `bus_v` by the
///    documented one-iteration approximation); for `i` strictly below
///    `n-1`: `soc[i+1] = result.soc_next`.
///
/// FROZEN CONVENTION — final sample: the FINAL sample's step IS
/// evaluated (its channels are recorded) but its `soc_next` is
/// DISCARDED. Every output channel has exactly `n` entries and
/// describes the step-START solve at that sample; there is no state
/// past the grid.
///
/// Validation (loud, naming fields): `g_effective_w_m2` and `load_w`
/// of equal non-zero length with every entry finite and at least
/// `0.0`; `step_s` finite strictly positive; `initial_soc` finite in
/// `[0, 1]`; `t_ref_k` finite strictly positive.
pub fn electrical_march(input: ElectricalMarchInput<'_>) -> LeibnizResult<ElectricalMarchOutput> {
    validate_step_s(input.step_s)?;
    let n = validate_series_lengths(
        input.g_effective_w_m2.len(),
        "g_effective_w_m2",
        input.load_w.len(),
        "load_w",
    )?;
    validate_series_entries(input.g_effective_w_m2, "g_effective_w_m2")?;
    validate_series_entries(input.load_w, "load_w")?;
    if !input.initial_soc.is_finite() || !(0.0..=1.0).contains(&input.initial_soc) {
        return Err(LeibnizError::validation(format!(
            "power march initial_soc must be finite and within [0, 1], got {}",
            input.initial_soc
        )));
    }
    if !input.t_ref_k.is_finite() || input.t_ref_k <= 0.0 {
        return Err(LeibnizError::validation(format!(
            "power march t_ref_k must be finite and strictly positive, got {}",
            input.t_ref_k
        )));
    }

    // (1) FROZEN temperature series first, through the single home
    // `array_temperature_series_k` (this file — never re-derived).
    let array_temp_k = array_temperature_series_k(
        input.thermal,
        input.t_ref_k,
        input.g_effective_w_m2,
        input.step_s,
    );

    // (2) FROZEN EPS series: one P2 10-step solve per sample on the
    // step-START state; the final sample's step is evaluated (its
    // channels recorded) but its soc_next is discarded.
    let mut soc = Vec::with_capacity(n);
    let mut battery_v = Vec::with_capacity(n);
    let mut battery_i_a = Vec::with_capacity(n);
    let mut bus_v = Vec::with_capacity(n);
    let mut array_p_w = Vec::with_capacity(n);
    let mut load_p_w = Vec::with_capacity(n);
    let mut shunt_p_w = Vec::with_capacity(n);
    let mut loss_p_w = Vec::with_capacity(n);
    let mut battery_p_w = Vec::with_capacity(n);
    let mut shed = Vec::with_capacity(n);
    soc.push(input.initial_soc);
    for i in 0..n {
        let result = input.eps.step(EpsStepInput {
            array: input.array,
            battery: input.battery,
            g_effective_w_m2: input.g_effective_w_m2[i],
            array_temperature_k: array_temp_k[i],
            load_w: input.load_w[i],
            soc: soc[i],
            dt_s: input.step_s,
        });
        array_p_w.push(result.array_p_w);
        load_p_w.push(result.load_p_w);
        battery_p_w.push(result.battery_p_w);
        shunt_p_w.push(result.shunt_p_w);
        loss_p_w.push(result.loss_p_w);
        bus_v.push(result.bus_v);
        battery_i_a.push(result.battery_i_a);
        shed.push(result.shed);
        // The exact pack terminal voltage at the booked current; for
        // DET this can differ from bus_v by the documented
        // one-iteration approximation.
        battery_v.push(input.battery.terminal_voltage_v(soc[i], result.battery_i_a));
        if i < n - 1 {
            soc.push(result.soc_next);
        }
    }
    Ok(ElectricalMarchOutput {
        soc,
        battery_v,
        battery_i_a,
        bus_v,
        array_p_w,
        load_p_w,
        shunt_p_w,
        loss_p_w,
        battery_p_w,
        array_temp_k,
        shed,
    })
}
