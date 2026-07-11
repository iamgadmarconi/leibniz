//! P2 per-step EPS solve (topology dispatch + balance bookkeeping) — owned by package `p2-eps-solve`.
//!
//! # Frozen conventions
//!
//! Units: power W, irradiance W/m^2, voltage V, current A, temperature
//! K, time s. SoC in [0, 1] over FULL capacity (frozen convention 2).
//! **Sign**: battery current positive = CHARGING; battery power positive
//! = power INTO the battery (frozen convention 3). Every gate/shed
//! decision is evaluated at step START on the explicit grid (frozen
//! convention 4). Pure deterministic math — no RNG anywhere.
//!
//! # FROZEN step algorithm (tests replay it step by step)
//!
//! [`EpsModel::step`] executes exactly this order; every decision uses
//! step-START state:
//!
//! 1. `s0 = input.soc.max(0.0).min(1.0)` — the frozen ASSIGNMENT clamp
//!    (never `f64::clamp`): a NaN SoC lands on the `0.0` bound instead
//!    of propagating NaN (fail-soft).
//! 2. `load_req = input.load_w` if finite and strictly positive, else
//!    `0.0` (fail-soft: NaN, infinite, zero, and negative demands all
//!    count as no load).
//! 3. `shed = s0 <= soc_floor` — the EPS load-shed rule, AT-OR-BELOW
//!    the floor sheds, evaluated at step start. This rule is DISTINCT
//!    from the frozen C7 transmit gate (strictly-above-floor plus a
//!    projected end-of-step check), which stays untouched in the
//!    `EnergyBalance` tier until P7. The step-6b brownout guard may
//!    ALSO raise `shed` when the bus cannot deliver the load.
//! 4. `load_p_w = 0.0` if shed else `load_req`;
//!    `p_load_bus = load_p_w / harness_efficiency`;
//!    `loss_p_w = p_load_bus - load_p_w` — the harness/distribution
//!    loss on the load side, exactly `0.0` when shed.
//! 5. Source solve by EXHAUSTIVE match on the topology (no wildcard
//!    arm). `PeakPowerTracking { mppt_efficiency }`:
//!    `array_p_w = array.mpp(g, t).p_w * mppt_efficiency` — one SINGLE
//!    multiplication of the MPP power (the plan exactness oracle);
//!    `bus_v` is assigned in step 8. `DirectEnergyTransfer`:
//!    `op = det_operating_point(array, battery, s0, g, t, p_load_bus)`;
//!    `array_p_w = op.array_p_w`; `bus_v = op.bus_v`.
//! 6. `net_w = array_p_w - p_load_bus`; then (step 6b) the
//!    discharge-feasibility BROWNOUT guard, evaluated on step-START
//!    state: when `net_w < 0.0` and the requested discharge exceeds the
//!    pack's maximum deliverable terminal power `voc^2 / (4 r)` — the
//!    exact quadratic-saturation condition
//!    `voc*voc + 4.0*r*net_w < 0.0` with `voc = battery.voc_v_at(s0)`
//!    and `r = battery.r_int_ohm()` (never true for `r == 0`) — the
//!    bus cannot physically serve the load. The step then SHEDS the
//!    whole load (brownout: `shed = true`, `load_p_w = 0.0`,
//!    `loss_p_w = 0.0`), re-runs the step-5 source solve with a zero
//!    bus load (a DET operating point moves; the PPT MPP does not), and
//!    sets `net_w = array_p_w` (non-negative, so step 7 takes the
//!    charge branch). This is the EPS deficit handling that the P1
//!    battery quadratic saturation defers to: no fictitious load
//!    service is ever booked past the deliverable power, and the
//!    booked `battery_p_w` of step 7 is always feasible for the
//!    step-8 quadratic (no saturation in the booked regime).
//! 7. If `net_w >= 0.0`: `split = apply_charge(net_w, battery, s0,
//!    dt_s, soc_taper_start)`; `battery_p_w = split.battery_p_w`;
//!    `shunt_p_w = split.shunt_p_w`. Else (discharge):
//!    `battery_p_w = net_w`; `shunt_p_w = 0.0`.
//! 8. `battery_i_a = battery.current_for_terminal_power_a(s0,
//!    battery_p_w)` — the exact P1 quadratic (positive = charging);
//!    the step-6b guard keeps every booked discharge inside the
//!    feasible region, so the quadratic never saturates here and
//!    the booked step-7 powers stay consistent with the reported
//!    current. For `PeakPowerTracking`,
//!    `bus_v = battery.terminal_voltage_v(s0, battery_i_a)` — the
//!    battery-clamped bus behind the tracking converter. For
//!    `DirectEnergyTransfer`, `bus_v` stays the step-5 operating-point
//!    voltage — the documented ONE-iteration approximation: the final
//!    post-taper battery current is NOT fed back into the array point.
//! 9. SoC update with the EPS-level assignment clamp mirroring the
//!    energy-tier `battery_step_wh` clamp onto
//!    `[floor_wh, capacity_wh]`: if `battery_i_a` or `input.dt_s` is
//!    not finite, or `input.dt_s` is negative, then `soc_next = s0`
//!    (the P1 `step_soc` guard idiom — never a silent NaN discharge);
//!    else `soc_next = (s0 + battery.delta_soc(battery_i_a,
//!    dt_s)).max(soc_floor).min(1.0)`. Shared artifact with the energy
//!    tier: a start below the floor is lifted to the floor by the
//!    clamp on its first update — "battery clamps at floor" per the
//!    plan.
//! 10. Assemble [`EpsStepResult`]. FROZEN invariant (convention 3),
//!     holding by construction to within one rounding of the
//!     additions: `array_p_w = load_p_w + battery_p_w + shunt_p_w +
//!     loss_p_w`, discharge appearing as negative `battery_p_w`,
//!     tested at 1e-12 relative.

// P3: `EpsTopology` moved VERBATIM to `mission/power/eps.rs` (its
// mission-layer spec home); this re-export keeps every pre-P3 path —
// `power::EpsTopology`, `power::eps::EpsTopology`,
// `power::eps::solve::EpsTopology` — valid (the P2 re-export lock in
// `power_eps_solve_p2` proves it).
pub use crate::mission::power::EpsTopology;
use crate::{
    analysis::LeibnizResult,
    mission::power::{
        BatterySpec, EpsSpec,
        eps::{validate_eps_topology, validate_soc_window},
        validate_fraction_in_unit_interval,
    },
    power::{
        electrical::{BatteryPackModel, SolarArrayModel},
        eps::{det::det_operating_point, taper::apply_charge},
    },
};

/// Inputs to one EPS step, evaluated at step START on the explicit grid
/// (frozen convention 4).
///
/// Frozen units: power W, irradiance W/m^2, temperature K, time s; SoC
/// in [0, 1] over FULL capacity (frozen convention 2).
#[derive(Debug, Clone, Copy)]
pub struct EpsStepInput<'a> {
    /// Solar-array electrical model.
    pub array: &'a SolarArrayModel,
    /// Battery pack electrical model.
    pub battery: &'a BatteryPackModel,
    /// Effective irradiance reaching the array (incidence and eclipse
    /// already applied), W/m^2.
    ///
    /// Caller contract: this is the plane-of-array irradiance ALREADY
    /// scaled by the incidence factor and the shadow fraction — the P4
    /// geometry layer provides it; the EPS solve applies no further
    /// geometric scaling.
    pub g_effective_w_m2: f64,
    /// Array temperature, K.
    pub array_temperature_k: f64,
    /// Total bus load demand, W.
    ///
    /// Caller contract: the total REQUESTED load at the distribution
    /// OUTPUT, downstream of harness losses — the solve grosses it up
    /// by `1 / harness_efficiency` to the bus side.
    pub load_w: f64,
    /// State of charge at step start, in [0, 1] over full capacity.
    pub soc: f64,
    /// Step duration, s.
    pub dt_s: f64,
}

/// Result of one EPS step.
///
/// Field set is plan-frozen. Frozen convention 3 (test invariant, 1e-12
/// relative): `array_p_w = load_p_w + battery_p_w + shunt_p_w + loss_p_w`
/// with battery power positive = CHARGING (discharge as negative charge).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EpsStepResult {
    /// Array power delivered to the bus, W.
    pub array_p_w: f64,
    /// Load power actually served, W.
    pub load_p_w: f64,
    /// Battery power, W; positive = charging (frozen sign convention).
    pub battery_p_w: f64,
    /// Shunt-dissipated power, W.
    pub shunt_p_w: f64,
    /// Conversion/harness losses, W.
    pub loss_p_w: f64,
    /// Bus voltage, V.
    pub bus_v: f64,
    /// Battery current, A; positive = charging.
    pub battery_i_a: f64,
    /// State of charge at step end, in [0, 1] over full capacity.
    pub soc_next: f64,
    /// True when the load was shed this step (decision on step-START
    /// state): either the SoC-floor rule (step 3, at-or-below the
    /// floor) or the discharge-feasibility brownout guard (step 6b, the
    /// requested discharge exceeded the pack's maximum deliverable
    /// power `voc^2 / (4 r)`).
    pub shed: bool,
}

/// Validated EPS model: topology plus bus-level parameters.
///
/// SoC floor follows frozen convention 2:
/// `soc_floor = 1 - depth_of_discharge_limit`. The floor is supplied
/// RAW to [`EpsModel::new`]; the P3 derivation point is now LANDED:
/// [`EpsModel::from_spec`] lowers an
/// [`EpsSpec`](crate::mission::power::EpsSpec) plus a
/// [`BatterySpec`](crate::mission::power::BatterySpec) by calling
/// [`BatterySpec::soc_floor`](crate::mission::power::BatterySpec::soc_floor)
/// — the SINGLE home of the SoC-floor formula. Neither it nor the Wh
/// twin (`BatterySpec::floor_wh`) is ever re-derived inside
/// `power/eps`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EpsModel {
    topology: EpsTopology,
    harness_efficiency: f64,
    soc_taper_start: f64,
    soc_floor: f64,
}

impl EpsModel {
    /// Validating constructor; `LeibnizError::validation` messages name
    /// the offending field.
    ///
    /// `harness_efficiency` is a fraction in the half-open (0, 1] (the
    /// single fraction-validation home
    /// `mission::power::validate_fraction_in_unit_interval`); when the
    /// topology is [`EpsTopology::PeakPowerTracking`], its
    /// `mppt_efficiency` is validated the same way — the enum field is
    /// `pub`, so the model constructor owns its validation (the netflow
    /// defensive-validation idiom). `soc_taper_start` and `soc_floor`
    /// must each be finite, at least `0.0`, and STRICTLY below `1.0`.
    ///
    /// P3 single-homed the topology and SoC-window checks in
    /// `mission::power::eps` (`validate_eps_topology`,
    /// `validate_soc_window`) — shared with `EpsSpec::validate`, so an
    /// invalid value fails identically (byte-identical message) through
    /// either constructor.
    pub fn new(
        topology: EpsTopology,
        harness_efficiency: f64,
        soc_taper_start: f64,
        soc_floor: f64,
    ) -> LeibnizResult<Self> {
        validate_fraction_in_unit_interval(harness_efficiency, "eps harness_efficiency")?;
        validate_eps_topology(topology)?;
        validate_soc_window(soc_taper_start, "eps soc_taper_start")?;
        validate_soc_window(soc_floor, "eps soc_floor")?;
        Ok(Self {
            topology,
            harness_efficiency,
            soc_taper_start,
            soc_floor,
        })
    }

    /// Lower a validated mission-layer [`EpsSpec`] plus [`BatterySpec`]
    /// into an [`EpsModel`] — the P3 spec-to-model lowering.
    ///
    /// The SoC floor is derived exactly ONCE, here, from
    /// [`BatterySpec::soc_floor`] (frozen convention 2: `soc_floor =
    /// 1 - depth_of_discharge_limit`) — never re-derived inside
    /// `power/eps`.
    pub fn from_spec(spec: &EpsSpec, battery: &BatterySpec) -> LeibnizResult<EpsModel> {
        EpsModel::new(
            spec.topology(),
            spec.harness_efficiency(),
            spec.soc_taper_start(),
            battery.soc_floor(),
        )
    }

    /// EPS bus topology.
    pub fn topology(&self) -> EpsTopology {
        self.topology
    }

    /// Harness efficiency, fraction.
    pub fn harness_efficiency(&self) -> f64 {
        self.harness_efficiency
    }

    /// SoC at which charge taper begins, in [0, 1].
    pub fn soc_taper_start(&self) -> f64 {
        self.soc_taper_start
    }

    /// Usable SoC floor, `1 - depth_of_discharge_limit`, in [0, 1].
    pub fn soc_floor(&self) -> f64 {
        self.soc_floor
    }

    /// Advance one step: solve the bus, split charge, and report the
    /// plan-frozen balance fields (frozen convention 3, 1e-12 relative).
    ///
    /// Executes the FROZEN 10-step order documented in the module doc;
    /// every decision (shed, taper, charge split) uses step-START state
    /// (frozen convention 4). Never panics, never returns NaN for the
    /// fail-soft input classes covered by the P1 component contracts.
    // Steps (1) and (9) use the frozen min/max ASSIGNMENT clamp
    // intentionally: unlike `f64::clamp`, a NaN operand lands on a
    // bound instead of propagating NaN (fail-soft).
    #[allow(clippy::manual_clamp, reason = "the frozen min/max ASSIGNMENT clamp lands a NaN operand on a bound instead of propagating NaN (fail-soft), unlike f64::clamp")]
    pub fn step(&self, input: EpsStepInput<'_>) -> EpsStepResult {
        // (1) Frozen assignment clamp: NaN SoC lands at 0.0.
        let s0 = input.soc.max(0.0).min(1.0);
        // (2) Fail-soft load: only a finite strictly positive demand
        // counts.
        let load_req = if input.load_w.is_finite() && input.load_w > 0.0 {
            input.load_w
        } else {
            0.0
        };
        // (3) EPS load-shed rule: AT-OR-BELOW the floor sheds,
        // evaluated at step START. DISTINCT from the frozen C7 transmit
        // gate (strictly-above-floor plus projected end-of-step),
        // untouched in the EnergyBalance tier until P7. Step (6b) may
        // also raise the flag on a brownout.
        let mut shed = s0 <= self.soc_floor;
        // (4) Served load, bus-side gross-up, harness loss (exactly 0.0
        // when shed).
        let mut load_p_w = if shed { 0.0 } else { load_req };
        let p_load_bus = load_p_w / self.harness_efficiency;
        let mut loss_p_w = p_load_bus - load_p_w;
        // (5) Source solve — EXHAUSTIVE match, no wildcard arm. The PPT
        // arm is one SINGLE multiplication of the MPP power (the plan
        // exactness oracle); its bus voltage is assigned in step (8).
        // The DET arm carries the operating-point voltage through.
        let solve_source = |p_load_bus_w: f64| -> (f64, Option<f64>) {
            match self.topology {
                EpsTopology::PeakPowerTracking { mppt_efficiency } => (
                    input
                        .array
                        .mpp(input.g_effective_w_m2, input.array_temperature_k)
                        .p_w
                        * mppt_efficiency,
                    None,
                ),
                EpsTopology::DirectEnergyTransfer => {
                    let op = det_operating_point(
                        input.array,
                        input.battery,
                        s0,
                        input.g_effective_w_m2,
                        input.array_temperature_k,
                        p_load_bus_w,
                    );
                    (op.array_p_w, Some(op.bus_v))
                }
            }
        };
        let (mut array_p_w, mut det_bus_v) = solve_source(p_load_bus);
        // (6) Net bus power.
        let mut net_w = array_p_w - p_load_bus;
        // (6b) Discharge-feasibility brownout guard (step-START state):
        // a requested discharge past the pack's maximum deliverable
        // terminal power voc^2/(4r) — the exact quadratic-saturation
        // condition, never true for r == 0 — cannot be served. Shed the
        // whole load (brownout), re-run the source solve with a zero
        // bus load, and take the charge branch on the array surplus. No
        // fictitious load service is ever booked, and the booked
        // battery power stays feasible for the step-(8) quadratic.
        if net_w < 0.0 {
            let voc_v = input.battery.voc_v_at(s0);
            let r_int_ohm = input.battery.r_int_ohm();
            if voc_v * voc_v + 4.0 * r_int_ohm * net_w < 0.0 {
                shed = true;
                load_p_w = 0.0;
                loss_p_w = 0.0;
                let (unloaded_array_p_w, unloaded_det_bus_v) = solve_source(0.0);
                array_p_w = unloaded_array_p_w;
                det_bus_v = unloaded_det_bus_v;
                net_w = array_p_w;
            }
        }
        // (7) Charge split (taper + headroom cap) on a non-negative
        // net; a negative net discharges the battery in full.
        let (battery_p_w, shunt_p_w) = if net_w >= 0.0 {
            let split = apply_charge(net_w, input.battery, s0, input.dt_s, self.soc_taper_start);
            (split.battery_p_w, split.shunt_p_w)
        } else {
            (net_w, 0.0)
        };
        // (8) Exact battery quadratic (positive = charging). The
        // step-(6b) guard keeps every booked discharge feasible, so the
        // quadratic never saturates here and the reported current stays
        // consistent with the booked step-(7) powers (which keep the
        // balance identity). PPT: bus voltage is the battery-clamped
        // node behind the tracking converter. DET: bus voltage stays
        // the step-(5) operating point — the documented one-iteration
        // approximation (the final post-taper battery current is NOT
        // fed back into the array point).
        let battery_i_a = input.battery.current_for_terminal_power_a(s0, battery_p_w);
        let bus_v = match det_bus_v {
            Some(v) => v,
            None => input.battery.terminal_voltage_v(s0, battery_i_a),
        };
        // (9) SoC update with the EPS-level assignment clamp onto
        // [soc_floor, 1.0], mirroring the energy-tier battery_step_wh
        // clamp onto [floor_wh, capacity_wh]. Guard (the P1 step_soc
        // idiom): a non-finite current or non-finite/negative dt keeps
        // the start SoC — never a silent NaN discharge. Shared
        // artifact: a start below the floor is lifted to the floor by
        // the clamp on its first update ("battery clamps at floor").
        let soc_next = if !battery_i_a.is_finite() || !input.dt_s.is_finite() || input.dt_s < 0.0 {
            s0
        } else {
            (s0 + input.battery.delta_soc(battery_i_a, input.dt_s))
                .max(self.soc_floor)
                .min(1.0)
        };
        // (10) Assemble; the frozen convention-3 balance identity holds
        // by construction to within one rounding of the additions.
        EpsStepResult {
            array_p_w,
            load_p_w,
            battery_p_w,
            shunt_p_w,
            loss_p_w,
            bus_v,
            battery_i_a,
            soc_next,
            shed,
        }
    }
}
