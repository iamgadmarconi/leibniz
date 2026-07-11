//! P7 per-step transmit power models: the trait seam the comms
//! data-flow march consumes instead of inlining the C7 energy math.
//!
//! OWNER: package `p7-transmit-models` (the public signatures below are
//! SCAFFOLD-FROZEN — other P7 packages compile against them; the
//! private internals belong to the owner).
//!
//! FROZEN conventions (violations are defects):
//! - Units: power W, battery energy Wh, capacity Ah, voltage V,
//!   current A; time TDB `et` seconds past J2000.
//! - SoC in `[0, 1]` over FULL capacity; `battery_wh = soc *
//!   capacity_wh` (frozen convention 2 — the sample `battery_wh`
//!   channel of the electrical tier is derived exactly ONCE, in
//!   [`ElectricalModel`]); usable floor `soc_floor = 1 -
//!   depth_of_discharge_limit` (the `BatterySpec::soc_floor()` /
//!   `floor_wh()` single homes — never re-derived).
//! - Sign: battery current positive = CHARGING; per-step balance
//!   identity (1e-12 relative): `P_array = P_loads + P_battery_charge +
//!   P_shunt + P_losses` with discharge as negative charge.
//! - March: ZOH on an explicit grid; the gate decision is evaluated at
//!   step START and held across the whole step; fully deterministic —
//!   no RNG.
//! - Fidelity tiers: [`EnergyBalanceModel`] wraps the EXACT bit-frozen
//!   C7 math from `crate::power::energy` (the `comms_power_c7`,
//!   `comms_network_power_n4`, and `comms_golden_c10` goldens enforce
//!   it forever); [`ElectricalModel`] is the P7 electrical tier (the
//!   P2 EPS solve from `crate::power::eps`).
//! - P9 SCOPED DEFERRAL: the comms-coupled transmit gate does NOT
//!   consume mission-life degradation in v1 — [`ElectricalModel::new`]
//!   rejects a degradation-carrying subsystem (the single enforcement
//!   point protecting the comms data-flow service and keeping the
//!   c7/c10 goldens meaningful); comms-coupled gate degradation and N4
//!   network degradation are deferred to v2. Degraded studies run
//!   through the standalone `PowerSimulationService`
//!   (`power/simulation/service.rs`). `EnergyBalanceModel` needs no
//!   guard: `PowerSubsystem::validate` already bars degradation from
//!   the EnergyBalance tier.
//!
//! Layering: this file never touches serialization or binding
//! machinery and imports only the frozen convention-7 allow-list crate
//! roots (`power`, `mission`, `analysis`).

use crate::{
    analysis::{LeibnizError, LeibnizResult},
    mission::power::{PowerModelFidelity, PowerSubsystem},
    power::{
        electrical::{BatteryPackModel, FlatPlateThermalModel, SolarArrayModel},
        energy::{PowerFlowInput, battery_delta_wh, battery_step_wh, transmit_gate_allows},
        eps::{EpsModel, EpsStepInput},
        simulation::march::array_temperature_series_k,
    },
};

/// One per-sample power state emitted by a [`TransmitPowerModel`].
///
/// `battery_wh` is the battery state at the sample START (before any
/// step update — mirrors the C7 `battery_wh` channel), Wh. `load_w` is
/// the composed step load, W. `soc` (state of charge in `[0, 1]` over
/// FULL capacity, frozen convention 2) and `bus_v` (bus voltage, V)
/// are OPTIONAL electrical-tier channels: `None` for the energy model.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TransmitPowerSample {
    /// Battery energy at the sample START (before any update), Wh.
    pub battery_wh: f64,
    /// Composed electrical load over the step starting here, W.
    pub load_w: f64,
    /// OPTIONAL electrical channel: state of charge in `[0, 1]` over
    /// FULL capacity (`None` for the energy-balance tier).
    pub soc: Option<f64>,
    /// OPTIONAL electrical channel: bus voltage, V (`None` for the
    /// energy-balance tier).
    pub bus_v: Option<f64>,
}

/// The outcome of one ZOH march step of a [`TransmitPowerModel`]:
/// whether the transmit gate (decided at step START, frozen
/// convention) allowed the requested transmission, plus the sample
/// state at the step start.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TransmitPowerStep {
    /// Whether the power gate ALLOWED the requested transmission for
    /// the whole step (decision at step START, held ZOH).
    pub transmit_allowed: bool,
    /// Power state at the step-START sample.
    pub sample: TransmitPowerSample,
}

/// Per-step transmit power model marched in lockstep with the comms
/// data-flow ZOH grid (`sample_count` / `zoh_source_index` single-home
/// semantics).
///
/// The march calls [`TransmitPowerModel::step`] once per step `index`
/// in `0..sample_count - 1` (in order, exactly once each) with
/// `transmit_requested` telling whether the link wants to drain over
/// that step, then [`TransmitPowerModel::final_sample`] once for the
/// terminal sample (no step follows it — the frozen C7 final-sample
/// rule). Fully deterministic: bit-identical replay is a test
/// invariant.
pub trait TransmitPowerModel {
    /// Number of samples on the march grid (steps + 1 terminal sample).
    fn sample_count(&self) -> usize;

    /// Execute the step starting at sample `index`: decide the
    /// transmit gate at step START (frozen convention) and advance the
    /// internal battery state across the step.
    fn step(&mut self, index: usize, transmit_requested: bool) -> LeibnizResult<TransmitPowerStep>;

    /// Emit the terminal sample (state at the final grid point; no
    /// step follows it, so no gate decision is taken).
    fn final_sample(&mut self) -> LeibnizResult<TransmitPowerSample>;
}

/// EnergyBalance-tier transmit power model: the EXACT bit-frozen C7
/// math from `crate::power::energy` (`battery_step_wh` /
/// `transmit_gate_allows` single homes) behind the
/// [`TransmitPowerModel`] trait. `soc` / `bus_v` are `None` — the
/// energy tier carries no electrical channels.
///
/// BIT-FROZEN: [`EnergyBalanceModel::step`] executes EXACTLY the float
/// operations the pre-P7 inline power block of
/// `comms/simulation/flow.rs` executed per step (steps (b)-(h) of the
/// C7 march), in the same order — the goldens prove the trait
/// relocation is bit-identical.
#[derive(Debug, Clone)]
pub struct EnergyBalanceModel<'a> {
    input: PowerFlowInput<'a>,
    step_s: f64,
    sample_count: usize,
    /// Battery state, Wh; starts at `input.initial_battery_wh` and is
    /// advanced by the bit-frozen `battery_step_wh` per step.
    battery_state_wh: f64,
}

impl<'a> EnergyBalanceModel<'a> {
    /// Build an energy-balance model over `sample_count` grid samples
    /// separated by `step_s` seconds (ZOH march, frozen grid rule).
    ///
    /// Validation, loud and naming the field:
    ///
    /// - `step_s` finite and strictly positive, `sample_count` at
    ///   least 1 (new P7 checks, messages prefixed `transmit power
    ///   model`; checked first, mirroring the pre-P7 flow order where
    ///   `step_s` and the sample count validated before the power
    ///   block);
    /// - the five power validation checks moved VERBATIM (byte-identical
    ///   message strings, beginning `data-flow power`) from the pre-P7
    ///   `DataFlowSim::run`: `battery.validate()`;
    ///   `initial_battery_wh` finite and within the CLOSED interval
    ///   `[battery.floor_wh(), battery.capacity_wh()]` (single-home
    ///   getters, never re-derived; both boundaries accepted — starting
    ///   exactly at the floor simply leaves the first step gated by the
    ///   strictly-above-floor rule); `base_load_w` and
    ///   `transmit_load_w` each finite and at least `0.0`; the
    ///   `solar_input_w` length equal to `sample_count` with every
    ///   entry finite and at least `0.0` (the message names the index).
    pub fn new(input: PowerFlowInput<'a>, step_s: f64, sample_count: usize) -> LeibnizResult<Self> {
        if !step_s.is_finite() || step_s <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "transmit power model step_s must be finite and strictly positive, got {step_s}"
            )));
        }
        if sample_count < 1 {
            return Err(LeibnizError::validation(format!(
                "transmit power model sample_count must be at least 1, got {sample_count}"
            )));
        }
        // The five moved C7 checks, VERBATIM (byte-identical rendered
        // messages, `data-flow power ...`), in the pre-P7 order.
        input.battery.validate()?;
        // P3 march start state: within the closed battery interval
        // (both bounds through the single-home getters, never
        // re-derived). Exactly-floor and exactly-capacity are
        // accepted — starting exactly at the floor simply leaves
        // the first step gated (the strictly-above-floor gate rule).
        let floor_wh = input.battery.floor_wh();
        let capacity_wh = input.battery.capacity_wh();
        if !input.initial_battery_wh.is_finite()
            || input.initial_battery_wh < floor_wh
            || input.initial_battery_wh > capacity_wh
        {
            return Err(LeibnizError::validation(format!(
                "data-flow power initial_battery_wh must be finite and within \
                 [floor_wh = {floor_wh}, capacity_wh = {capacity_wh}], got {}",
                input.initial_battery_wh
            )));
        }
        if !input.base_load_w.is_finite() || input.base_load_w < 0.0 {
            return Err(LeibnizError::validation(format!(
                "data-flow power base_load_w must be finite and >= 0, got {}",
                input.base_load_w
            )));
        }
        if !input.transmit_load_w.is_finite() || input.transmit_load_w < 0.0 {
            return Err(LeibnizError::validation(format!(
                "data-flow power transmit_load_w must be finite and >= 0, got {}",
                input.transmit_load_w
            )));
        }
        if input.solar_input_w.len() != sample_count {
            let n = sample_count;
            return Err(LeibnizError::validation(format!(
                "data-flow power solar_input_w length ({}) must equal drain_rate_bps \
                 length ({n})",
                input.solar_input_w.len()
            )));
        }
        for (index, &solar_w) in input.solar_input_w.iter().enumerate() {
            if !solar_w.is_finite() || solar_w < 0.0 {
                return Err(LeibnizError::validation(format!(
                    "data-flow power solar_input_w[{index}] must be finite and >= 0, \
                     got {solar_w}"
                )));
            }
        }
        // C7 march start: the validated spec-driven initial state.
        let battery_state_wh = input.initial_battery_wh;
        Ok(Self {
            input,
            step_s,
            sample_count,
            battery_state_wh,
        })
    }
}

impl TransmitPowerModel for EnergyBalanceModel<'_> {
    fn sample_count(&self) -> usize {
        self.sample_count
    }

    /// The bit-frozen C7 step (pre-P7 `flow.rs` steps (b)-(h)):
    ///
    /// - (c) the frozen gate rule on the step-START state, computed
    ///   UNCONDITIONALLY (the C7 order — the gate runs whether or not
    ///   a transmission is requested);
    /// - (d) `transmitting = transmit_requested && allowed`;
    /// - (g) `load_w_step = base_load_w + (transmit_load_w when
    ///   transmitting else 0.0)` — the exact C7 float expression;
    /// - (h) battery update through the bit-frozen `battery_delta_wh`
    ///   / `battery_step_wh` single homes (`power/energy.rs`,
    ///   assignment clamp onto `[floor_wh, capacity_wh]`), with the
    ///   VERBATIM pre-P7 overflow rejection on a non-finite unclamped
    ///   intermediate (never poison the channels under an Ok status).
    ///
    /// The emitted `battery_wh` is the PRE-update state (the C7
    /// state-at-sample rule); `soc` / `bus_v` are `None`.
    ///
    /// Caller contract (the trait march rule): `index` in
    /// `0..sample_count - 1`, in order, exactly once each.
    fn step(&mut self, index: usize, transmit_requested: bool) -> LeibnizResult<TransmitPowerStep> {
        // (c) Frozen gate rule, evaluated on the step-start state —
        // UNCONDITIONALLY (the C7 operation order).
        let allowed = transmit_gate_allows(
            self.input.battery,
            self.battery_state_wh,
            self.input.solar_input_w[index],
            self.input.base_load_w,
            self.input.transmit_load_w,
            self.step_s,
        );
        // (d) Suppress the whole step's drain when power says no.
        let transmitting = transmit_requested && allowed;
        // (g) Electrical load over the step: the base load plus the
        // transmit load while actually transmitting (exact C7 float
        // expression — `base + 0.0` is bit-exact for the validated
        // non-negative base).
        let load_w_step = self.input.base_load_w
            + if transmitting {
                self.input.transmit_load_w
            } else {
                0.0
            };
        // The C7 state-at-sample rule: the emitted battery state is
        // BEFORE any update (mirrors the `battery_wh` channel).
        let battery_wh = self.battery_state_wh;
        // (h) Battery update, clamped within floor..=capacity exactly
        // by construction; a non-finite unclamped intermediate rejects
        // loudly (the VERBATIM pre-P7 overflow guard) instead of
        // poisoning the channels.
        let net_power_w = self.input.solar_input_w[index] - load_w_step;
        let delta_wh = battery_delta_wh(self.input.battery, net_power_w, self.step_s);
        if !(self.battery_state_wh + delta_wh).is_finite() {
            let i = index;
            let battery_state_wh = self.battery_state_wh;
            return Err(LeibnizError::validation(format!(
                "data-flow battery update over the step starting at sample {i} \
                 overflows f64 (net power {net_power_w} W over step_s = {} s on \
                 battery {battery_state_wh} Wh)",
                self.step_s
            )));
        }
        self.battery_state_wh = battery_step_wh(
            self.input.battery,
            self.battery_state_wh,
            net_power_w,
            self.step_s,
        );
        Ok(TransmitPowerStep {
            transmit_allowed: allowed,
            sample: TransmitPowerSample {
                battery_wh,
                load_w: load_w_step,
                soc: None,
                bus_v: None,
            },
        })
    }

    /// The frozen C7 final-sample rule: no step follows the final
    /// sample, so the recorded load is the base load only, ungated;
    /// the battery state is the current (post-last-step) state. No
    /// state change.
    fn final_sample(&mut self) -> LeibnizResult<TransmitPowerSample> {
        Ok(TransmitPowerSample {
            battery_wh: self.battery_state_wh,
            load_w: self.input.base_load_w,
            soc: None,
            bus_v: None,
        })
    }
}

/// Electrical-tier transmit power model: EPS solve per step
/// (`crate::power::eps` single home) over the effective irradiance
/// series `g_effective_w_m2` (W/m^2, per sample), populating the
/// OPTIONAL `soc` / `bus_v` channels. Battery current positive =
/// CHARGING; the per-step balance identity holds to 1e-12 relative.
///
/// FROZEN P7 gate rule (preserves the C7 shape — strictly above the
/// floor AND projected end-of-step at or above the floor, evaluated at
/// step START — plus the electrical brownout): with `candidate` the
/// UNCONDITIONAL with-transmit EPS solve on the step-START state,
/// `allowed = s0 > eps.soc_floor() && projected_soc >=
/// eps.soc_floor() && !candidate.shed`, where `projected_soc = s0 +
/// battery.delta_soc(candidate.battery_i_a, step_s)` is the UNCLAMPED
/// coulomb-count projection of the with-transmit end-of-step state.
/// The P2 solve's `candidate.soc_next` is assignment-clamped onto
/// `[soc_floor, 1.0]` and MUST NOT feed this conjunct (a clamped value
/// can never sit below the floor, which would make the projection rule
/// vacuous — mirroring the C7 `transmit_gate_allows` single home,
/// which projects the UNCLAMPED end-of-step energy). A projection that
/// lands EXACTLY on the floor stays allowed (the at-least rule) and
/// the brownout arm (`candidate.shed` while `s0` is above the floor)
/// is the electrical-only OFF path above the floor.
///
/// The `battery_wh` channel is `soc * capacity_wh` — frozen
/// convention 2, derived exactly ONCE in this file (here), with
/// `capacity_wh` from the `BatterySpec::capacity_wh()` single home.
/// SCALE CAVEAT (documented, not validated): the legacy
/// `BatterySpec::capacity_wh()` scale and the electrical pack's
/// coulomb scale (`voc_v_at(soc) * capacity_ah() * series * parallel`)
/// are INDEPENDENT spec inputs and are deliberately NOT cross-checked
/// (`PowerSubsystem::validate` accepts any combination, and a sloped
/// voc curve has no single exact Wh equivalent). On the Electrical
/// tier `battery_wh` is therefore a DISPLAY-SCALE channel — a linear
/// rescaling of the SoC by the legacy capacity — and is
/// energy-consistent with the pack's actual drain ONLY when the user
/// sizes `capacity_wh` to match the pack. Energy accounting on this
/// tier must use the `soc` channel plus the pack parameters, never
/// `battery_wh` deltas.
///
/// REQUESTED-load semantics (mirrors C7): the `load_w` channel reports
/// the requested composition — base plus transmit while transmitting,
/// base alone otherwise. An EPS-internal base-load shed (the
/// at-or-below-floor rule or a brownout inside the committed solve) is
/// NOT reflected in this channel; the shed shows up in the electrical
/// channels (`soc` holds, `bus_v` relaxes to open circuit).
#[derive(Debug, Clone)]
pub struct ElectricalModel {
    /// P1 array model, lowered through the P3 single home
    /// `SolarArrayModel::from_specs`.
    array: SolarArrayModel,
    /// P1 battery pack model, lowered through the P3 single home
    /// `BatteryPackModel::from_spec`.
    battery: BatteryPackModel,
    /// P2 EPS model, lowered through `EpsModel::from_spec` (the
    /// SoC-floor single home: `BatterySpec::soc_floor`).
    eps: EpsModel,
    /// Constant base (housekeeping) load, W
    /// (`LoadSpec::base_load_w()`).
    base_load_w: f64,
    /// Transmit load while the transmitter is on, W.
    transmit_load_w: f64,
    /// Full battery capacity, Wh (`BatterySpec::capacity_wh()` — the
    /// frozen-convention-2 `battery_wh = soc * capacity_wh` scale).
    /// DISPLAY-SCALE on this tier: deliberately NOT cross-validated
    /// against the electrical pack's coulomb scale — see the type-doc
    /// scale caveat.
    capacity_wh: f64,
    /// State of charge in `[0, 1]` over FULL capacity; starts at
    /// `PowerSubsystem::initial_soc()` and advances by the committed
    /// EPS solve per step.
    soc: f64,
    /// Effective irradiance series, W/m^2 (incidence and shadow
    /// already applied), one entry per grid sample.
    g_effective_w_m2: Vec<f64>,
    /// Array temperature series, K, precomputed through the P6 single
    /// home `array_temperature_series_k` (`power/simulation/march.rs`
    /// — the march step (1) temperature-series rule, CALLED here,
    /// never re-derived): no thermal spec holds the cell reference
    /// temperature; a thermal spec seeds radiative equilibrium at the
    /// first sample then the exact P1 exponential ZOH update per step.
    array_temp_k: Vec<f64>,
    /// Grid step, seconds.
    step_s: f64,
}

impl ElectricalModel {
    /// Build an electrical model from the validated `subsystem` (its
    /// Electrical-tier spec, battery, and loads), the transmit load
    /// (W), and the per-sample effective irradiance series (W/m^2,
    /// one entry per grid sample; `step_s` seconds between samples).
    ///
    /// Rejects (loud validation naming the field) unless
    /// `subsystem.fidelity()` is [`PowerModelFidelity::Electrical`]
    /// (exhaustive match on the closed enum — no wildcard arm) AND
    /// `subsystem.electrical()` is present. P9: ALSO rejects a
    /// degradation-carrying subsystem — the comms-coupled transmit
    /// power model does not support mission-life degradation in v1
    /// (the module-doc scoped deferral; the single enforcement point
    /// for the comms data-flow path); degraded studies go through the
    /// standalone `PowerSimulationService`
    /// (`power/simulation/service.rs`). Lowers through the P3
    /// spec-to-model single homes exactly as the P6 service does
    /// (`power/simulation/service.rs`, Electrical arm):
    /// `SolarArrayModel::from_specs`, `BatteryPackModel::from_spec`,
    /// `EpsModel::from_spec` (the SoC-floor single home), and the
    /// optional `FlatPlateThermalModel::from_spec`. Then validates
    /// `transmit_load_w` finite and at least `0.0`;
    /// `g_effective_w_m2` non-empty with every entry finite and at
    /// least `0.0` (the message names the index); `step_s` finite and
    /// strictly positive.
    ///
    /// The array temperature series is precomputed here through the
    /// P6 single home
    /// [`crate::power::simulation::march::array_temperature_series_k`]
    /// — see [`ElectricalModel::array_temp_k`].
    pub fn new(
        subsystem: &PowerSubsystem,
        transmit_load_w: f64,
        g_effective_w_m2: Vec<f64>,
        step_s: f64,
    ) -> LeibnizResult<Self> {
        // Exhaustive match on the closed fidelity enum (frozen
        // convention: no wildcard arm — a new tier fails to compile
        // until handled here).
        match subsystem.fidelity() {
            PowerModelFidelity::EnergyBalance => {
                return Err(LeibnizError::validation(
                    "transmit power model fidelity must be PowerModelFidelity::Electrical \
                     to build an ElectricalModel (got PowerModelFidelity::EnergyBalance; \
                     use EnergyBalanceModel for the energy tier)"
                        .to_string(),
                ));
            }
            PowerModelFidelity::Electrical => {}
        }
        let Some(electrical) = subsystem.electrical() else {
            return Err(LeibnizError::validation(
                "transmit power model electrical must be present on the subsystem to \
                 build an ElectricalModel (fidelity is PowerModelFidelity::Electrical \
                 but electrical is None)"
                    .to_string(),
            ));
        };
        // P9 SCOPED DEFERRAL — the SINGLE enforcement point protecting
        // the comms data-flow service (comms/simulation/service.rs
        // builds ElectricalModel) and keeping the c7/c10 goldens
        // meaningful: the comms-coupled gate does not consume
        // mission-life degradation in v1 (N4 network degradation is
        // deferred to v2 alongside it).
        if subsystem.degradation().is_some() {
            return Err(LeibnizError::validation(
                "transmit power model subsystem carries a mission-life degradation spec: \
                 the comms-coupled transmit power model does not support degradation in \
                 v1 — run degraded studies through the standalone PowerSimulationService \
                 (power/simulation/service.rs), or drop the degradation block for the \
                 comms-coupled path"
                    .to_string(),
            ));
        }
        // The P3 spec-to-model lowering single homes — exactly the P6
        // service lowering (power/simulation/service.rs, Electrical
        // arm).
        let array =
            SolarArrayModel::from_specs(electrical.solar_cell(), electrical.array_circuit())?;
        let battery =
            BatteryPackModel::from_spec(electrical.battery_cell(), electrical.battery_pack())?;
        // The SoC-floor single home.
        let eps = EpsModel::from_spec(electrical.eps(), subsystem.battery())?;
        let thermal = electrical
            .array_thermal()
            .map(FlatPlateThermalModel::from_spec)
            .transpose()?;
        if !transmit_load_w.is_finite() || transmit_load_w < 0.0 {
            return Err(LeibnizError::validation(format!(
                "transmit power model transmit_load_w must be finite and at least 0.0, \
                 got {transmit_load_w}"
            )));
        }
        if g_effective_w_m2.is_empty() {
            return Err(LeibnizError::validation(
                "transmit power model g_effective_w_m2 must contain at least 1 sample, got 0"
                    .to_string(),
            ));
        }
        for (index, &g) in g_effective_w_m2.iter().enumerate() {
            if !g.is_finite() || g < 0.0 {
                return Err(LeibnizError::validation(format!(
                    "transmit power model g_effective_w_m2[{index}] must be finite and \
                     at least 0.0, got {g}"
                )));
            }
        }
        if !step_s.is_finite() || step_s <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "transmit power model step_s must be finite and strictly positive, got {step_s}"
            )));
        }
        // Precompute the array temperature series through the P6
        // single home `array_temperature_series_k`
        // (power/simulation/march.rs — the march step (1) rule, called,
        // never re-derived): no thermal spec holds every sample at the
        // cell reference temperature; a thermal spec seeds radiative
        // equilibrium at the first sample's incident flux, then the
        // exact P1 exponential ZOH update per step.
        let array_temp_k = array_temperature_series_k(
            thermal.as_ref(),
            electrical.solar_cell().t_ref_k(),
            &g_effective_w_m2,
            step_s,
        );
        Ok(Self {
            array,
            battery,
            eps,
            base_load_w: subsystem.loads().base_load_w(),
            transmit_load_w,
            capacity_wh: subsystem.battery().capacity_wh(),
            soc: subsystem.initial_soc(),
            g_effective_w_m2,
            array_temp_k,
            step_s,
        })
    }

    /// Run the frozen P2 EPS solve at sample `index` on the current
    /// SoC with the given load (the ONE `eps.step` call site — both
    /// the candidate and the committed solves flow through it).
    fn eps_step_at(&self, index: usize, load_w: f64) -> crate::power::eps::EpsStepResult {
        self.eps.step(EpsStepInput {
            array: &self.array,
            battery: &self.battery,
            g_effective_w_m2: self.g_effective_w_m2[index],
            array_temperature_k: self.array_temp_k[index],
            load_w,
            soc: self.soc,
            dt_s: self.step_s,
        })
    }
}

impl TransmitPowerModel for ElectricalModel {
    fn sample_count(&self) -> usize {
        self.g_effective_w_m2.len()
    }

    /// The FROZEN P7 electrical step:
    ///
    /// 1. `candidate` = the P2 EPS projection solve with the FULL
    ///    requested load (base plus transmit) on the step-START state
    ///    — run UNCONDITIONALLY (deterministic op count, mirroring the
    ///    C7 unconditional gate).
    /// 2. FROZEN gate rule (the C7 shape plus the electrical
    ///    brownout, all on step-START state): `allowed = s0 >
    ///    eps.soc_floor() && projected_soc >= eps.soc_floor() &&
    ///    !candidate.shed` (strict above the floor; UNCLAMPED
    ///    projected end-of-step AT-LEAST the floor; no shed/brownout
    ///    in the with-transmit solve). `projected_soc = s0 +
    ///    battery.delta_soc(candidate.battery_i_a, step_s)` — never
    ///    the floor-clamped `candidate.soc_next`, which cannot express
    ///    a projected breach (see the type doc). A non-finite
    ///    candidate current yields a NaN projection, which compares
    ///    false and conservatively gates OFF.
    /// 3. `transmitting = transmit_requested && allowed`; the
    ///    COMMITTED solve is `candidate` when transmitting, else a
    ///    SECOND `eps.step` with the base load only (all other inputs
    ///    identical); `soc` advances to `committed.soc_next`.
    ///
    /// Sample channels: `battery_wh = s0 * capacity_wh` (frozen
    /// convention 2, the single derivation in this file); `load_w` is
    /// the REQUESTED composition (base plus transmit when
    /// transmitting, else base — EPS-internal base-load shed is NOT
    /// reflected here, see the type doc); `soc = Some(s0)` (step-START
    /// state); `bus_v = Some(committed.bus_v)`.
    ///
    /// Never errors after construction (the P2 EPS solve is
    /// fail-soft). Caller contract (the trait march rule): `index` in
    /// `0..sample_count - 1`, in order, exactly once each.
    fn step(&mut self, index: usize, transmit_requested: bool) -> LeibnizResult<TransmitPowerStep> {
        let s0 = self.soc;
        // (1) Unconditional with-transmit projection solve.
        let candidate = self.eps_step_at(index, self.base_load_w + self.transmit_load_w);
        // (2) Frozen gate rule on step-START state. The projection is
        // the UNCLAMPED coulomb count s0 + delta_soc(candidate
        // current): the P2 solve assignment-clamps `soc_next` onto
        // [soc_floor, 1.0], so feeding it here would make the
        // projected-end-of-step conjunct vacuous and transmit through
        // a projected floor breach (the C7 `transmit_gate_allows`
        // single home projects the UNCLAMPED end-of-step state). A
        // non-finite candidate current gives a NaN projection, which
        // compares false — conservatively OFF.
        let soc_floor = self.eps.soc_floor();
        let projected_soc = s0 + self.battery.delta_soc(candidate.battery_i_a, self.step_s);
        let allowed = s0 > soc_floor && projected_soc >= soc_floor && !candidate.shed;
        // (3) Commit: the candidate when transmitting, else the
        // base-only solve.
        let transmitting = transmit_requested && allowed;
        let committed = if transmitting {
            candidate
        } else {
            self.eps_step_at(index, self.base_load_w)
        };
        self.soc = committed.soc_next;
        Ok(TransmitPowerStep {
            transmit_allowed: allowed,
            sample: TransmitPowerSample {
                // Frozen convention 2 — the SINGLE battery_wh
                // derivation in this file.
                battery_wh: s0 * self.capacity_wh,
                // REQUESTED-load semantics (mirrors C7).
                load_w: if transmitting {
                    self.base_load_w + self.transmit_load_w
                } else {
                    self.base_load_w
                },
                soc: Some(s0),
                bus_v: Some(committed.bus_v),
            },
        })
    }

    /// The P6 final-sample convention (`electrical_march`: the final
    /// sample's step IS evaluated, its channels recorded, its
    /// `soc_next` DISCARDED): evaluate a base-load-only solve at the
    /// final stored SoC with the LAST sample's irradiance and
    /// temperature, record its `bus_v`, and leave the state unchanged.
    fn final_sample(&mut self) -> LeibnizResult<TransmitPowerSample> {
        let last = self.g_effective_w_m2.len() - 1;
        let committed_final = self.eps_step_at(last, self.base_load_w);
        Ok(TransmitPowerSample {
            battery_wh: self.soc * self.capacity_wh,
            load_w: self.base_load_w,
            soc: Some(self.soc),
            bus_v: Some(committed_final.bus_v),
        })
    }
}
