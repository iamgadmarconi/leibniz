//! The single home of the `EnergyBalance` fidelity tier of the power
//! model, moved here from `comms/simulation/power.rs` in milestone P0.
//!
//! Plan freeze: the fidelity selector is the closed enum
//! `PowerModelFidelity { EnergyBalance, Electrical }` (arriving in P3).
//! `EnergyBalance` IS this exact math, bit-frozen forever — the
//! `comms_power_c7`, `comms_network_power_n4`, and `comms_golden_c10`
//! goldens enforce it and must never change. This module serves the
//! comms data-flow march (via the legacy `comms/simulation/power.rs`
//! shim, whose deletion is scheduled for P7) and the future standalone
//! power service (P6).
//!
//! FROZEN conventions: power is W, energy Wh (via the single named
//! [`SECONDS_PER_HOUR`] conversion), positions central-body-centered
//! inertial J2000 km, time steps seconds (time is TDB `et` seconds past
//! J2000 at the simulation boundary). The battery starts at
//! [`PowerFlowInput::initial_battery_wh`] — the P3 spec-driven start
//! (`initial_soc * capacity_wh`, single-homed in
//! `PowerSubsystem::initial_battery_wh`), validated by the march into
//! the closed interval `[floor_wh, capacity_wh]`; the default
//! `initial_soc = 1.0` reproduces the frozen pre-P3 start-FULL
//! (`capacity_wh`) behavior bit-identically. The eclipse
//! model is the CYLINDRICAL binary lit/dark shadow from
//! `environment/eclipse` (frozen v1 choice, matching the
//! rectangular-eclipse closed-form oracle; the conical model is a
//! documented future extension — never re-derive shadow math). Transmit
//! gate rule (evaluated at step start, ZOH): transmitting is allowed iff
//! the battery is STRICTLY above its depth-of-discharge floor AND the
//! projected unclamped with-transmit battery state at step end does not
//! breach the floor. Error contract (the post-audit hardening):
//! [`solar_input_w`] and the service-boundary authority
//! [`validated_solar_input_w`] are FALLIBLE — invalid raw or derived
//! geometry is a loud error, never publishable as physical darkness;
//! the operation order and valid-input bits remain frozen. The other
//! helpers ([`solar_irradiance_w_m2`], [`battery_delta_wh`],
//! [`battery_step_wh`]) are pure math that PROPAGATES non-finite
//! inputs; their callers guard finiteness first (see each function's
//! docs — e.g. the comms march validates the solar/load series at its
//! boundary). Fully deterministic — no RNG anywhere in power
//! evaluation (bit-identical replay is a frozen test invariant).

use crate::{
    analysis::{LeibnizError, LeibnizResult},
    environment::{AU_KM, eclipse::cylindrical_shadow_fraction, frames::LocalOrbitalBasis},
    math::numerics::math::{dot3, is_finite_vec3, norm3, scale3, sub3},
    mission::power::{BatterySpec, SolarArrayPointing, SolarArraySpec},
};

const MIN_SOLAR_RANGE_KM: f64 = 1.0e-12;

/// Solar constant at 1 au, W/m^2.
///
/// UNITS NOTE: total solar irradiance at 1 au, W per m^2. Every consumer
/// references this const, never the literal. At any other
/// spacecraft-to-sun range the irradiance falls off with the inverse
/// square — the single named home is [`solar_irradiance_w_m2`].
pub const SOLAR_CONSTANT_W_M2: f64 = 1361.0;

/// Total solar irradiance at the given spacecraft-to-sun range, W/m^2:
/// the 1-au [`SOLAR_CONSTANT_W_M2`] scaled by the inverse-square falloff
/// `(AU_KM / range)^2` — the house sun-flux convention shared with the
/// SRP force (`dynamics/dynamics/perturbations/srp.rs`) and SRP torque
/// (`dynamics/attitude/torques/srp.rs`) models, referencing the shared
/// `environment::AU_KM` home (neutral: `power/` never imports
/// `dynamics/`).
///
/// FROZEN op order (tests replay it bit-identically):
/// `SOLAR_CONSTANT_W_M2 * (AU_KM * AU_KM) / (sun_range_km * sun_range_km)`.
///
/// Pure math helper: the service boundary guards the range through
/// [`validated_solar_input_w`] before this arithmetic is reachable.
pub fn solar_irradiance_w_m2(sun_range_km: f64) -> f64 {
    SOLAR_CONSTANT_W_M2 * (AU_KM * AU_KM) / (sun_range_km * sun_range_km)
}

/// Seconds per hour (the single named s-to-h conversion for Wh math).
pub const SECONDS_PER_HOUR: f64 = 3600.0;

/// Borrowed power-model input to one data-flow march: the battery spec,
/// the scalar loads, and the per-sample solar input series (parallel to
/// the march sample grid).
#[derive(Debug, Clone, Copy)]
pub struct PowerFlowInput<'a> {
    /// Battery spec (capacity Wh, DoD floor, efficiencies).
    pub battery: &'a BatterySpec,
    /// Constant base (housekeeping) load, W.
    pub base_load_w: f64,
    /// Transmit load while the transmitter is on, W.
    pub transmit_load_w: f64,
    /// Battery energy at march start, Wh — sourced from
    /// `PowerSubsystem::initial_battery_wh` (the single home of the
    /// SoC-to-Wh conversion, `initial_soc * capacity_wh`; frozen
    /// convention 2). The march validates it into the closed interval
    /// `[battery.floor_wh(), battery.capacity_wh()]`. The frozen pre-P3
    /// behavior (the battery starts FULL) equals `capacity_wh` exactly
    /// and is reproduced bit-identically by the default `initial_soc`
    /// of `1.0` (an IEEE multiply by exactly `1.0` is exact).
    pub initial_battery_wh: f64,
    /// Per-sample solar input, W (parallel to the march sample grid).
    pub solar_input_w: &'a [f64],
}

/// Solar power collected by the array at one sample, W: the
/// inverse-square solar irradiance at the spacecraft-to-sun range
/// ([`solar_irradiance_w_m2`]) times area, cell efficiency, incidence
/// factor (per the array pointing model), and the `environment/eclipse`
/// CYLINDRICAL shadow fraction (frozen v1 eclipse-model choice; conical
/// is a documented future extension).
///
/// All positions are central-body-centered inertial J2000 km (the SRP
/// convention). FROZEN factor order (tests replay it bit-identically):
/// `solar_irradiance_w_m2(d) * area_m2 * cell_efficiency * incidence *
/// nu`, with `d` the spacecraft-to-sun range km.
///
/// Incidence per pointing model:
/// - `SunTracking`: exactly `1.0` (the array tracks the sun; darkness
///   enters only through the shadow factor).
/// - `BodyFixedLvlh`: the LVLH-frame array normal is rotated into the
///   inertial frame through the frozen RSW triad
///   ([`LocalOrbitalBasis::rsw`] — rows R radial, S along-track, W
///   orbit-normal) and dotted with the sun direction, clamped at `0.0`
///   from below; a degenerate basis is a loud validation error. The
///   Electrical tier's per-panel counterpart lives in
///   `power/geometry/incidence.rs` (the P4 single home).
///
/// Invalid raw or derived geometry is an error; it cannot be published as
/// physical darkness. The operation order and valid-input bits are frozen.
pub fn solar_input_w(
    array: &SolarArraySpec,
    sc_pos_i_km: [f64; 3],
    sc_vel_i_km_s: [f64; 3],
    sun_pos_i_km: [f64; 3],
    occulting_body_pos_i_km: [f64; 3],
    occulting_body_radius_km: f64,
) -> LeibnizResult<f64> {
    // (a) Invalid raw geometry remains distinguishable from physical zero.
    if !is_finite_vec3(sc_pos_i_km)
        || !is_finite_vec3(sc_vel_i_km_s)
        || !is_finite_vec3(sun_pos_i_km)
        || !is_finite_vec3(occulting_body_pos_i_km)
        || !occulting_body_radius_km.is_finite()
    {
        return Err(LeibnizError::validation(
            "comms solar-input vectors and occulting-body radius must be finite",
        ));
    }
    if occulting_body_radius_km <= 0.0 {
        return Err(LeibnizError::validation(format!(
            "comms solar-input occulting-body radius must be positive, got \
             {occulting_body_radius_km}",
        )));
    }

    // (b) Sun direction and range from the spacecraft; the range feeds
    // the inverse-square irradiance at step (e).
    let sun_rel = sub3(sun_pos_i_km, sc_pos_i_km);
    let d = norm3(sun_rel);
    if !d.is_finite() || d <= MIN_SOLAR_RANGE_KM {
        return Err(LeibnizError::validation(format!(
            "comms solar-input spacecraft-to-Sun range must be finite and greater than \
             {MIN_SOLAR_RANGE_KM} km, got {d}",
        )));
    }
    let sun_dir = scale3(sun_rel, 1.0 / d);

    // (c) Incidence factor per the pointing model.
    let incidence = match array.pointing() {
        SolarArrayPointing::SunTracking => 1.0,
        SolarArrayPointing::BodyFixedLvlh { normal_lvlh } => {
            let r_rel = sub3(sc_pos_i_km, occulting_body_pos_i_km);
            let basis = LocalOrbitalBasis::rsw(r_rel, sc_vel_i_km_s).map_err(|error| {
                LeibnizError::validation(format!(
                    "comms solar-input BodyFixedLvlh basis is undefined: {error}",
                ))
            })?;
            let normal_i = basis.local_to_source(normal_lvlh);
            f64::max(0.0, dot3(normal_i, sun_dir))
        }
    };

    // (d) Cylindrical shadow fraction (frozen v1 eclipse-model choice;
    // never re-derive shadow math).
    let nu = cylindrical_shadow_fraction(
        sc_pos_i_km,
        sun_pos_i_km,
        occulting_body_pos_i_km,
        occulting_body_radius_km,
    )?;

    // (e) FROZEN factor order (bit-identical replay): the inverse-square
    // irradiance at the spacecraft-to-sun range, then the array factors.
    let power_w =
        solar_irradiance_w_m2(d) * array.area_m2() * array.cell_efficiency() * incidence * nu;
    if !power_w.is_finite() || power_w < 0.0 {
        return Err(LeibnizError::runtime(format!(
            "comms solar-input evaluation produced invalid power {power_w} W",
        )));
    }
    Ok(power_w)
}

/// Fallible service-boundary authority for one solar-input sample.
///
/// All raw vectors and the occulting-body radius must be finite. Derived
/// spacecraft-to-sun geometry must remain finite and have a range greater
/// than [`MIN_SOLAR_RANGE_KM`]. A body-fixed LVLH array additionally requires
/// a finite, non-degenerate RSW basis. Only after those checks does this call
/// the bit-frozen [`solar_input_w`] helper; a non-finite or negative computed
/// power is an error rather than a publishable series sample.
///
/// Exact zero remains successful for valid physical eclipse or non-illuminated
/// incidence. Invalid geometry is always an error and therefore cannot enter a
/// battery march or telemetry channel as fabricated darkness.
pub(crate) fn validated_solar_input_w(
    array: &SolarArraySpec,
    sc_pos_i_km: [f64; 3],
    sc_vel_i_km_s: [f64; 3],
    sun_pos_i_km: [f64; 3],
    occulting_body_pos_i_km: [f64; 3],
    occulting_body_radius_km: f64,
) -> LeibnizResult<f64> {
    let geometry = validate_solar_input_geometry(
        array,
        sc_pos_i_km,
        sc_vel_i_km_s,
        sun_pos_i_km,
        occulting_body_pos_i_km,
        occulting_body_radius_km,
    )?;

    let power_w = solar_input_w(
        array,
        sc_pos_i_km,
        sc_vel_i_km_s,
        sun_pos_i_km,
        occulting_body_pos_i_km,
        occulting_body_radius_km,
    )?;
    if !power_w.is_finite() || power_w < 0.0 {
        return Err(LeibnizError::validation(format!(
            "comms solar input must be finite and >= 0 W after validated geometry, got {power_w}"
        )));
    }
    if power_w == 0.0 && !geometry.exact_zero_is_physical {
        return Err(LeibnizError::validation(
            "comms solar input underflowed to 0 W without eclipse or non-illuminated incidence",
        ));
    }
    Ok(power_w)
}

struct ValidatedSolarGeometry {
    exact_zero_is_physical: bool,
}

fn validate_solar_input_geometry(
    array: &SolarArraySpec,
    sc_pos_i_km: [f64; 3],
    sc_vel_i_km_s: [f64; 3],
    sun_pos_i_km: [f64; 3],
    occulting_body_pos_i_km: [f64; 3],
    occulting_body_radius_km: f64,
) -> LeibnizResult<ValidatedSolarGeometry> {
    for (field, vector) in [
        ("sc_pos_i_km", sc_pos_i_km),
        ("sc_vel_i_km_s", sc_vel_i_km_s),
        ("sun_pos_i_km", sun_pos_i_km),
        ("occulting_body_pos_i_km", occulting_body_pos_i_km),
    ] {
        if !is_finite_vec3(vector) {
            return Err(LeibnizError::validation(format!(
                "comms solar geometry {field} must be finite, got {vector:?}"
            )));
        }
    }
    if !occulting_body_radius_km.is_finite() || occulting_body_radius_km <= 0.0 {
        return Err(LeibnizError::validation(format!(
            "comms solar geometry occulting_body_radius_km must be positive finite, got \
             {occulting_body_radius_km}"
        )));
    }

    let sun_rel = sub3(sun_pos_i_km, sc_pos_i_km);
    if !is_finite_vec3(sun_rel) {
        return Err(LeibnizError::validation(format!(
            "comms solar geometry spacecraft-to-sun vector overflowed, got {sun_rel:?}"
        )));
    }
    let sun_range_km = norm3(sun_rel);
    if !sun_range_km.is_finite() || sun_range_km <= MIN_SOLAR_RANGE_KM {
        return Err(LeibnizError::validation(format!(
            "comms solar geometry spacecraft-to-sun range must be finite and > \
             {MIN_SOLAR_RANGE_KM} km, got {sun_range_km}"
        )));
    }
    let sun_dir = scale3(sun_rel, 1.0 / sun_range_km);
    if !is_finite_vec3(sun_dir) {
        return Err(LeibnizError::validation(format!(
            "comms solar geometry spacecraft-to-sun direction must be finite, got {sun_dir:?}"
        )));
    }

    let incidence = match array.pointing() {
        SolarArrayPointing::SunTracking => 1.0,
        SolarArrayPointing::BodyFixedLvlh { normal_lvlh } => {
            let r_rel = sub3(sc_pos_i_km, occulting_body_pos_i_km);
            if !is_finite_vec3(r_rel) {
                return Err(LeibnizError::validation(format!(
                    "comms solar geometry occulting-body-relative position overflowed, got \
                     {r_rel:?}"
                )));
            }
            let basis = LocalOrbitalBasis::rsw(r_rel, sc_vel_i_km_s).map_err(|error| {
                LeibnizError::validation(format!(
                    "comms solar geometry BodyFixedLvlh basis is undefined: {error}"
                ))
            })?;
            if basis
                .rows()
                .iter()
                .any(|axis| !is_finite_vec3(*axis) || norm3(*axis) == 0.0)
            {
                return Err(LeibnizError::validation(
                    "comms solar geometry BodyFixedLvlh basis is undefined after normalization",
                ));
            }
            let normal_i = basis.local_to_source(normal_lvlh);
            f64::max(0.0, dot3(normal_i, sun_dir))
        }
    };
    if !incidence.is_finite() {
        return Err(LeibnizError::validation(format!(
            "comms solar geometry incidence must be finite, got {incidence}"
        )));
    }
    let shadow_fraction = cylindrical_shadow_fraction(
        sc_pos_i_km,
        sun_pos_i_km,
        occulting_body_pos_i_km,
        occulting_body_radius_km,
    )?;
    Ok(ValidatedSolarGeometry {
        exact_zero_is_physical: incidence == 0.0 || shadow_fraction == 0.0,
    })
}

/// Battery energy change over one step, Wh, for the given net power
/// (positive = charging), applying the charge/discharge efficiency.
///
/// FROZEN formula and operation order (closed-form tests replay it
/// bit-identically): `energy_wh = net_power_w * step_s /
/// SECONDS_PER_HOUR`; charging (`net_power_w >= 0.0`) yields
/// `energy_wh * charge_efficiency`, discharging yields
/// `energy_wh / discharge_efficiency` (the battery must deliver MORE
/// than the load energy). The result is UNclamped —
/// [`battery_step_wh`] applies the floor/capacity clamp.
pub fn battery_delta_wh(battery: &BatterySpec, net_power_w: f64, step_s: f64) -> f64 {
    let energy_wh = net_power_w * step_s / SECONDS_PER_HOUR;
    if net_power_w >= 0.0 {
        energy_wh * battery.charge_efficiency()
    } else {
        energy_wh / battery.discharge_efficiency()
    }
}

/// Battery energy after one step, Wh: the [`battery_delta_wh`] delta
/// applied to `battery_wh` and clamped to the battery's valid range.
///
/// The clamp is the direct min/max ASSIGNMENT form
/// `min(max(state + delta, floor_wh), capacity_wh)`, so the clamped
/// state lies within the closed interval `floor_wh()..=capacity_wh()`
/// EXACTLY by construction for every (including non-dyadic) bound —
/// never compute a clamp by subtraction, whose rounding can land an ulp
/// outside a non-dyadic bound (the C6 drop-new-clamp lesson).
pub fn battery_step_wh(
    battery: &BatterySpec,
    battery_wh: f64,
    net_power_w: f64,
    step_s: f64,
) -> f64 {
    f64::min(
        f64::max(
            battery_wh + battery_delta_wh(battery, net_power_w, step_s),
            battery.floor_wh(),
        ),
        battery.capacity_wh(),
    )
}

/// Whether the transmit gate allows transmitting over the step starting
/// at this sample (the battery stays above its depth-of-discharge floor
/// under the transmit load).
///
/// FROZEN gate rule, evaluated at step start (ZOH — the decision is held
/// across the whole step): transmitting is allowed iff BOTH
/// 1. `battery_wh` is STRICTLY above `floor_wh()` — the battery is above
///    the DoD floor (strict: at exactly the floor the gate is OFF; the
///    battery must recharge above the floor first), AND
/// 2. `battery_wh + battery_delta_wh(battery, solar_input_w -
///    (base_load_w + transmit_load_w), step_s)` is at least `floor_wh()`
///    — the projected UNclamped with-transmit battery state at step end
///    does not breach the floor.
///
/// Condition (2) is algebraically the statement that the solar input
/// plus the deliverable battery headroom (the headroom energy
/// `battery_wh - floor_wh()` times the discharge efficiency, per step)
/// covers the total load `base_load_w + transmit_load_w` over the step.
pub fn transmit_gate_allows(
    battery: &BatterySpec,
    battery_wh: f64,
    solar_input_w: f64,
    base_load_w: f64,
    transmit_load_w: f64,
    step_s: f64,
) -> bool {
    let floor_wh = battery.floor_wh();
    if battery_wh <= floor_wh {
        return false;
    }
    let net_power_w = solar_input_w - (base_load_w + transmit_load_w);
    battery_wh + battery_delta_wh(battery, net_power_w, step_s) >= floor_wh
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Test convenience for valid geometry; invalid-input tests call the
    /// fallible production function through `super::solar_input_w` directly.
    fn solar_input_w(
        array: &SolarArraySpec,
        sc_pos_i_km: [f64; 3],
        sc_vel_i_km_s: [f64; 3],
        sun_pos_i_km: [f64; 3],
        occulting_body_pos_i_km: [f64; 3],
        occulting_body_radius_km: f64,
    ) -> f64 {
        super::solar_input_w(
            array,
            sc_pos_i_km,
            sc_vel_i_km_s,
            sun_pos_i_km,
            occulting_body_pos_i_km,
            occulting_body_radius_km,
        )
        .expect("valid solar-input geometry")
    }

    /// Battery with the given DoD floor fraction and symmetric
    /// efficiencies (physically valid: capacity > 0, DoD and
    /// efficiencies in (0, 1]).
    fn battery(capacity_wh: f64, dod: f64, charge_eff: f64, discharge_eff: f64) -> BatterySpec {
        BatterySpec::new(capacity_wh, dod, charge_eff, discharge_eff)
            .expect("battery spec should build")
    }

    fn sun_tracking_array(area_m2: f64, cell_efficiency: f64) -> SolarArraySpec {
        SolarArraySpec::new(area_m2, cell_efficiency, SolarArrayPointing::SunTracking)
            .expect("solar array spec should build")
    }

    fn lvlh_array(area_m2: f64, cell_efficiency: f64, normal_lvlh: [f64; 3]) -> SolarArraySpec {
        SolarArraySpec::new(
            area_m2,
            cell_efficiency,
            SolarArrayPointing::BodyFixedLvlh { normal_lvlh },
        )
        .expect("solar array spec should build")
    }

    /// (1) FROZEN closed forms, dyadic so every f64 op is exact:
    /// charging 100 W for 3600 s at charge_efficiency 0.5 stores exactly
    /// 50 Wh; discharging 100 W for 3600 s at discharge_efficiency 0.5
    /// costs exactly 200 Wh.
    #[test]
    fn battery_delta_wh_matches_closed_forms_exactly() {
        let b = battery(1000.0, 0.5, 0.5, 0.5);
        assert_eq!(battery_delta_wh(&b, 100.0, 3600.0), 50.0);
        assert_eq!(battery_delta_wh(&b, -100.0, 3600.0), -200.0);
        // Zero net power is charging by convention (>= 0.0) and exact.
        assert_eq!(battery_delta_wh(&b, 0.0, 3600.0), 0.0);
    }

    /// (2) REGRESSION (min/max clamp form, mirroring the C6 drop-new
    /// lesson): the clamped state equals a FRACTIONAL (non-dyadic)
    /// capacity and floor bit-exactly after overflowing steps in either
    /// direction; the subtraction form can land an ulp outside.
    #[test]
    fn battery_step_wh_clamps_at_fractional_bounds_exactly() {
        // capacity 123.456 Wh, DoD 0.7 gives the non-dyadic floor
        // 123.456 * 0.3 = 37.0368... Wh.
        let b = battery(123.456, 0.7, 0.9, 0.9);
        let capacity = b.capacity_wh();
        let floor = b.floor_wh();
        assert!(floor > 0.0 && floor < capacity);

        // Overflowing charge step from near the top: bit-exact capacity.
        let charged = battery_step_wh(&b, capacity - 1.0e-6, 1.0e6, 60.0);
        assert_eq!(charged.to_bits(), capacity.to_bits());

        // Over-deep discharge step from near the floor: bit-exact floor.
        let discharged = battery_step_wh(&b, floor + 1.0e-6, -1.0e6, 60.0);
        assert_eq!(discharged.to_bits(), floor.to_bits());

        // A non-clamping step is the unclamped delta applied verbatim.
        let mid = 0.5 * (floor + capacity);
        let expected = mid + battery_delta_wh(&b, -10.0, 60.0);
        assert_eq!(battery_step_wh(&b, mid, -10.0, 60.0), expected);
    }

    /// (3) FROZEN gate truth table: strict condition (1) at the floor,
    /// projected-breach rejection, stay-above acceptance, and the
    /// at-least boundary of condition (2).
    #[test]
    fn transmit_gate_truth_table() {
        // capacity 100 Wh, DoD 0.5: floor exactly 50 Wh (dyadic);
        // discharge efficiency exactly 1.0 keeps the projections exact.
        let b = battery(100.0, 0.5, 1.0, 1.0);
        assert_eq!(b.floor_wh(), 50.0);

        // At exactly the floor: OFF even with abundant solar (strict).
        assert!(!transmit_gate_allows(&b, 50.0, 1.0e6, 0.0, 0.0, 60.0));

        // Above the floor but the projected state breaches it: OFF.
        // delta = -240 W * 60 s / 3600 = -4 Wh; 52 - 4 = 48 < 50.
        assert!(!transmit_gate_allows(&b, 52.0, 0.0, 0.0, 240.0, 60.0));

        // Above the floor and the projected state stays above: ON.
        // delta = -60 W * 60 s / 3600 = -1 Wh; 52 - 1 = 51 >= 50.
        assert!(transmit_gate_allows(&b, 52.0, 0.0, 0.0, 60.0, 60.0));

        // Boundary: the projected battery lands EXACTLY on the floor —
        // condition (2) is at-least, so the gate is ON.
        // delta = -120 W * 60 s / 3600 = -2 Wh; 52 - 2 = 50 == floor.
        assert!(transmit_gate_allows(&b, 52.0, 0.0, 0.0, 120.0, 60.0));

        // Charging net power (solar covers the loads): ON above floor.
        assert!(transmit_gate_allows(&b, 50.5, 500.0, 100.0, 100.0, 60.0));
    }

    /// (4) Gate equivalence over a scenario grid: the gate matches the
    /// projected-form oracle EXACTLY (same code path), and — away from
    /// float knife edges — the hand-derived power-form inequality
    /// `solar + (b - floor) * discharge_eff * SECONDS_PER_HOUR / step_s
    /// >= base + transmit`.
    #[test]
    fn transmit_gate_matches_power_form_inequality() {
        let batteries = [battery(200.0, 0.6, 0.9, 0.8), battery(75.5, 0.4, 0.95, 0.9)];
        let mut checked_power_form = 0_usize;
        for b in &batteries {
            let floor = b.floor_wh();
            let capacity = b.capacity_wh();
            for battery_wh in [floor, floor + 0.1, 0.5 * (floor + capacity), capacity] {
                for solar_w in [0.0, 50.0, 500.0] {
                    for base_w in [10.0, 100.0] {
                        for transmit_w in [0.0, 40.0, 400.0] {
                            for step_s in [1.0, 60.0, 600.0] {
                                let gate = transmit_gate_allows(
                                    b, battery_wh, solar_w, base_w, transmit_w, step_s,
                                );
                                // Projected-form oracle: bit-exact (the
                                // same float code path as the gate).
                                let net_w = solar_w - (base_w + transmit_w);
                                let projected = battery_wh + battery_delta_wh(b, net_w, step_s);
                                let oracle = battery_wh > floor && projected >= floor;
                                assert_eq!(
                                    gate, oracle,
                                    "gate vs projected oracle: b={battery_wh} solar={solar_w} \
                                     base={base_w} tx={transmit_w} step={step_s}"
                                );
                                // Hand-derived power form (deliverable
                                // headroom power plus solar covers the
                                // loads); assert only when decidedly on
                                // one side of the float knife edge. The
                                // power form only applies to the
                                // discharging branch of the delta.
                                if net_w < 0.0 {
                                    let lhs = solar_w
                                        + (battery_wh - floor)
                                            * b.discharge_efficiency()
                                            * SECONDS_PER_HOUR
                                            / step_s;
                                    let rhs = base_w + transmit_w;
                                    let scale = f64::max(1.0, f64::max(lhs.abs(), rhs.abs()));
                                    if (lhs - rhs).abs() > 1e-9 * scale {
                                        assert_eq!(
                                            gate,
                                            battery_wh > floor && lhs >= rhs,
                                            "gate vs power form: b={battery_wh} solar={solar_w} \
                                             base={base_w} tx={transmit_w} step={step_s}"
                                        );
                                        checked_power_form += 1;
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
        assert!(
            checked_power_form > 100,
            "grid must exercise the power form, checked {checked_power_form}"
        );
    }

    /// (5a) SunTracking, fully lit, sun direction exact by construction
    /// (power-of-two range): exactly the inverse-square irradiance at
    /// the range times area times efficiency.
    #[test]
    fn solar_input_sun_tracking_fully_lit_exact() {
        let array = sun_tracking_array(2.5, 0.3);
        let sc_pos = [8192.0, 0.0, 0.0];
        // Power-of-two range makes sun_dir exactly [1, 0, 0] and the
        // norm3 range exact.
        let d = 134_217_728.0;
        let sun_pos = [8192.0 + d, 0.0, 0.0];
        let got = solar_input_w(&array, sc_pos, [0.0, 7.5, 0.0], sun_pos, [0.0; 3], 6378.137);
        let expected = solar_irradiance_w_m2(d) * 2.5 * 0.3;
        assert_eq!(got.to_bits(), expected.to_bits());
    }

    /// (5a') REGRESSION (inverse-square falloff — the house sun-flux
    /// convention shared with the SRP force/torque models): at exactly
    /// `AU_KM` the irradiance is bit-exactly the 1-au solar constant,
    /// and doubling a power-of-two sun range quarters the collected
    /// power bit-exactly (every op is exact scaling by powers of two).
    /// Omitting the `(AU_KM / d)^2` factor would make near and far
    /// collections equal.
    #[test]
    fn solar_input_scales_inverse_square_with_sun_range() {
        assert_eq!(
            solar_irradiance_w_m2(AU_KM).to_bits(),
            SOLAR_CONSTANT_W_M2.to_bits(),
            "irradiance at 1 au is exactly the solar constant"
        );

        let array = sun_tracking_array(2.0, 0.5);
        let sc_pos = [7000.0, 0.0, 0.0];
        let sc_vel = [0.0, 7.5, 0.0];
        let d = 134_217_728.0; // 2^27 km: sun-side, fully lit
        let near = solar_input_w(
            &array,
            sc_pos,
            sc_vel,
            [7000.0 + d, 0.0, 0.0],
            [0.0; 3],
            6378.137,
        );
        let far = solar_input_w(
            &array,
            sc_pos,
            sc_vel,
            [7000.0 + 2.0 * d, 0.0, 0.0],
            [0.0; 3],
            6378.137,
        );
        assert!(near > 0.0 && far > 0.0, "both placements must be lit");
        assert_eq!(
            (4.0 * far).to_bits(),
            near.to_bits(),
            "doubling the sun range must quarter the power exactly"
        );
    }

    /// (5b) BodyFixedLvlh incidence oracles: radial normal with a radial
    /// sun gives incidence exactly 1.0; anti-radial gives exactly 0.0
    /// (the max clamp); 45-degree geometry gives sqrt(2)/2 within 1e-15.
    #[test]
    fn solar_input_lvlh_incidence_oracles() {
        let area = 2.0;
        let eff = 0.25;
        let sc_pos = [8192.0, 0.0, 0.0];
        let sc_vel = [0.0, 7.5, 0.0];
        let body = [0.0; 3];
        let radius = 6378.137;
        let d = 134_217_728.0;
        let full = solar_irradiance_w_m2(d) * area * eff;

        // Radial normal [1,0,0], sun exactly radial: incidence 1.0.
        let radial = lvlh_array(area, eff, [1.0, 0.0, 0.0]);
        let sun_radial = [8192.0 + d, 0.0, 0.0];
        let got = solar_input_w(&radial, sc_pos, sc_vel, sun_radial, body, radius);
        assert_eq!(got.to_bits(), full.to_bits());

        // Anti-radial normal: incidence clamps to exactly 0.0.
        let anti_radial = lvlh_array(area, eff, [-1.0, 0.0, 0.0]);
        let got = solar_input_w(&anti_radial, sc_pos, sc_vel, sun_radial, body, radius);
        assert_eq!(got, 0.0);

        // 45-degree sun in the orbit plane: incidence sqrt(2)/2 within
        // 1e-15 relative (the range is recomputed through the same
        // sub3/norm3 ops the implementation runs).
        let sun_45 = [8192.0 + 67_108_864.0, 67_108_864.0, 0.0];
        let d_45 = norm3(sub3(sun_45, sc_pos));
        let got = solar_input_w(&radial, sc_pos, sc_vel, sun_45, body, radius);
        let expected = solar_irradiance_w_m2(d_45) * area * eff * std::f64::consts::FRAC_1_SQRT_2;
        assert!(
            (got - expected).abs() <= 1e-15 * expected,
            "45-degree incidence: got {got}, expected {expected}"
        );
    }

    /// (5b') REGRESSION (LVLH frame-rotation DIRECTION — the frozen M4
    /// RSW convention): a rotated orbit geometry whose RSW triad differs
    /// from the identity — spacecraft on +y with velocity along -x, so
    /// r_hat = +y, s_hat = -x, w_hat = +z, all axis-aligned and exact.
    /// Each LVLH-axis array normal collects full power exactly when the
    /// sun sits along ITS rotated inertial direction. An inverted
    /// rotation (the transpose — inertial into LVLH instead of LVLH into
    /// inertial) or swapped along-track/orbit-normal rows would clamp at
    /// least one of these oracles to 0.0; the identity-triad fixtures of
    /// (5b) cannot see either regression.
    #[test]
    fn solar_input_lvlh_rotation_direction_non_identity_triad() {
        let area = 2.0;
        let eff = 0.25;
        // r along +y (power-of-two radius), v along -x: h = r x v is +z.
        let sc_pos = [0.0, 8192.0, 0.0];
        let sc_vel = [-7.5, 0.0, 0.0];
        let body = [0.0; 3];
        let radius = 6378.137;
        let d = 134_217_728.0; // 2^27 km: sun_dir and range exact
        let full = solar_irradiance_w_m2(d) * area * eff;

        // Radial normal [1,0,0]_lvlh maps to +y inertial; sun on +y:
        // incidence exactly 1.0. (The transposed rotation would map it
        // to -x and clamp to 0.0.)
        let radial = lvlh_array(area, eff, [1.0, 0.0, 0.0]);
        let sun_y = [0.0, 8192.0 + d, 0.0];
        let got = solar_input_w(&radial, sc_pos, sc_vel, sun_y, body, radius);
        assert_eq!(
            got.to_bits(),
            full.to_bits(),
            "radial normal must collect full power from a +y (radial) sun"
        );

        // The SAME radial array with the sun along +x — the radial
        // direction of the identity-triad fixture — collects exactly
        // 0.0: the triad here is genuinely not the identity.
        let sun_x = [d, 8192.0, 0.0];
        let got = solar_input_w(&radial, sc_pos, sc_vel, sun_x, body, radius);
        assert_eq!(got, 0.0, "radial normal is orthogonal to a +x sun here");

        // Along-track normal [0,1,0]_lvlh maps to -x inertial; sun on
        // -x: incidence exactly 1.0. (Swapped s/w rows would map it to
        // +z; the transpose to +x — both clamp to 0.0.)
        let along_track = lvlh_array(area, eff, [0.0, 1.0, 0.0]);
        let sun_neg_x = [-d, 8192.0, 0.0];
        let got = solar_input_w(&along_track, sc_pos, sc_vel, sun_neg_x, body, radius);
        assert_eq!(
            got.to_bits(),
            full.to_bits(),
            "along-track normal must collect full power from a -x (along-track) sun"
        );

        // Orbit-normal [0,0,1]_lvlh maps to +z inertial; sun on +z:
        // incidence exactly 1.0. (Swapped s/w rows would map it to -x
        // and clamp to 0.0.)
        let orbit_normal = lvlh_array(area, eff, [0.0, 0.0, 1.0]);
        let sun_z = [0.0, 8192.0, d];
        let got = solar_input_w(&orbit_normal, sc_pos, sc_vel, sun_z, body, radius);
        assert_eq!(
            got.to_bits(),
            full.to_bits(),
            "orbit-normal normal must collect full power from a +z (orbit-normal) sun"
        );
    }

    /// (5c) Anti-sun shadow cylinder (perpendicular distance below the
    /// body radius): exactly 0.0 W even for a sun-tracking array —
    /// darkness enters only through the shadow factor.
    #[test]
    fn solar_input_in_shadow_cylinder_is_zero() {
        let array = sun_tracking_array(2.5, 0.3);
        let got = solar_input_w(
            &array,
            [-7000.0, 0.0, 0.0],
            [0.0, 7.5, 0.0],
            [1.5e8, 0.0, 0.0],
            [0.0; 3],
            6378.137,
        );
        assert_eq!(got, 0.0);
    }

    /// (5d) A NaN in any input vector component or the radius is an error,
    /// never fabricated darkness.
    #[test]
    fn solar_input_nan_inputs_are_rejected() {
        for pointing in [
            SolarArrayPointing::SunTracking,
            SolarArrayPointing::BodyFixedLvlh {
                normal_lvlh: [1.0, 0.0, 0.0],
            },
        ] {
            let array = SolarArraySpec::new(2.5, 0.3, pointing).expect("array should build");
            let good_pos = [7000.0, 0.0, 0.0];
            let good_vel = [0.0, 7.5, 0.0];
            let good_sun = [1.5e8, 0.0, 0.0];
            let good_body = [0.0; 3];
            for axis in 0..3 {
                let mut pos = good_pos;
                pos[axis] = f64::NAN;
                assert!(
                    super::solar_input_w(&array, pos, good_vel, good_sun, good_body, 6378.137)
                        .is_err()
                );
                let mut vel = good_vel;
                vel[axis] = f64::NAN;
                assert!(
                    super::solar_input_w(&array, good_pos, vel, good_sun, good_body, 6378.137)
                        .is_err()
                );
                let mut sun = good_sun;
                sun[axis] = f64::NAN;
                assert!(
                    super::solar_input_w(&array, good_pos, good_vel, sun, good_body, 6378.137)
                        .is_err()
                );
                let mut body = good_body;
                body[axis] = f64::NAN;
                assert!(
                    super::solar_input_w(&array, good_pos, good_vel, good_sun, body, 6378.137)
                        .is_err()
                );
            }
            assert!(
                super::solar_input_w(&array, good_pos, good_vel, good_sun, good_body, f64::NAN,)
                    .is_err()
            );
        }
    }

    /// (5e) Degenerate geometry is an error: zero
    /// spacecraft-to-sun range, zero orbit radius, and zero velocity
    /// (degenerate angular momentum) for the LVLH pointing.
    #[test]
    fn solar_input_degenerate_geometry_is_rejected() {
        let tracking = sun_tracking_array(2.5, 0.3);
        let lvlh = lvlh_array(2.5, 0.3, [1.0, 0.0, 0.0]);
        let pos = [7000.0, 0.0, 0.0];
        let vel = [0.0, 7.5, 0.0];
        let sun = [1.5e8, 0.0, 0.0];

        // Sun coincident with the spacecraft: degenerate range.
        assert!(super::solar_input_w(&tracking, pos, vel, pos, [0.0; 3], 6378.137).is_err());
        assert!(super::solar_input_w(&lvlh, pos, vel, pos, [0.0; 3], 6378.137).is_err());

        // Spacecraft at the occulting body center: degenerate r_rel.
        assert!(super::solar_input_w(&lvlh, pos, vel, sun, pos, 6378.137).is_err());

        // Zero velocity: degenerate angular momentum for the LVLH triad.
        assert!(super::solar_input_w(&lvlh, pos, [0.0; 3], sun, [0.0; 3], 6378.137).is_err());
    }

    #[test]
    fn validated_solar_input_geometry_rejects_invalid_input_before_frozen_energy_balance_math() {
        let tracking = sun_tracking_array(2.5, 0.3);
        let lvlh = lvlh_array(2.5, 0.3, [1.0, 0.0, 0.0]);
        let sc_pos = [7000.0, 0.0, 0.0];
        let sc_vel = [0.0, 7.5, 0.0];
        let sun_pos = [1.5e8, 0.0, 0.0];
        let body_pos = [0.0; 3];
        let body_radius = 6378.137;

        let frozen = solar_input_w(&tracking, sc_pos, sc_vel, sun_pos, body_pos, body_radius);
        let validated =
            validated_solar_input_w(&tracking, sc_pos, sc_vel, sun_pos, body_pos, body_radius)
                .expect("valid solar geometry should evaluate");
        assert_eq!(validated.to_bits(), frozen.to_bits());

        for (label, array, pos, vel, sun, body, radius) in [
            (
                "non-finite spacecraft position",
                &tracking,
                [f64::NAN, 0.0, 0.0],
                sc_vel,
                sun_pos,
                body_pos,
                body_radius,
            ),
            (
                "non-finite spacecraft velocity",
                &tracking,
                sc_pos,
                [0.0, f64::INFINITY, 0.0],
                sun_pos,
                body_pos,
                body_radius,
            ),
            (
                "non-finite sun position",
                &tracking,
                sc_pos,
                sc_vel,
                [f64::NAN, 0.0, 0.0],
                body_pos,
                body_radius,
            ),
            (
                "non-finite occulting-body position",
                &tracking,
                sc_pos,
                sc_vel,
                sun_pos,
                [0.0, f64::NEG_INFINITY, 0.0],
                body_radius,
            ),
            (
                "non-finite occulting-body radius",
                &tracking,
                sc_pos,
                sc_vel,
                sun_pos,
                body_pos,
                f64::NAN,
            ),
            (
                "coincident spacecraft and sun",
                &tracking,
                sc_pos,
                sc_vel,
                sc_pos,
                body_pos,
                body_radius,
            ),
            (
                "overflowed spacecraft-to-sun vector",
                &tracking,
                [-f64::MAX, 0.0, 0.0],
                sc_vel,
                [f64::MAX, 0.0, 0.0],
                body_pos,
                body_radius,
            ),
            (
                "undefined LVLH angular momentum",
                &lvlh,
                sc_pos,
                [0.0; 3],
                sun_pos,
                body_pos,
                body_radius,
            ),
        ] {
            assert!(
                validated_solar_input_w(array, pos, vel, sun, body, radius).is_err(),
                "{label} must fail before the frozen helper becomes service output"
            );
        }

        let overflowing_array = SolarArraySpec::new(f64::MAX, 1.0, SolarArrayPointing::SunTracking)
            .expect("finite positive array area remains structurally valid");
        assert!(
            validated_solar_input_w(
                &overflowing_array,
                sc_pos,
                sc_vel,
                [sc_pos[0] + AU_KM, 0.0, 0.0],
                body_pos,
                body_radius,
            )
            .is_err(),
            "non-finite computed power must not enter the march"
        );

        let underflowing_array = SolarArraySpec::new(
            f64::MIN_POSITIVE,
            f64::MIN_POSITIVE,
            SolarArrayPointing::SunTracking,
        )
        .expect("finite positive array values remain structurally valid");
        assert!(
            validated_solar_input_w(
                &underflowing_array,
                sc_pos,
                sc_vel,
                [sc_pos[0] + AU_KM, 0.0, 0.0],
                body_pos,
                body_radius,
            )
            .is_err(),
            "numeric underflow must not masquerade as physical darkness"
        );

        let eclipse = validated_solar_input_w(
            &tracking,
            [-7000.0, 0.0, 0.0],
            sc_vel,
            [1.5e8, 0.0, 0.0],
            body_pos,
            body_radius,
        )
        .expect("physical eclipse is valid geometry");
        let back_facing = validated_solar_input_w(
            &lvlh_array(2.5, 0.3, [-1.0, 0.0, 0.0]),
            [8192.0, 0.0, 0.0],
            sc_vel,
            [8192.0 + 134_217_728.0, 0.0, 0.0],
            body_pos,
            body_radius,
        )
        .expect("back-facing incidence is valid geometry");
        assert_eq!((eclipse, back_facing), (0.0, 0.0));
    }

    /// (5f) REGRESSION (P4 NaN escape, re-frozen post-audit): a VALIDATED
    /// spec with an absurd-but-finite area (1e306 m^2) makes
    /// `irradiance * area` overflow to infinity; a zero incidence
    /// multiplied into that overflowed product is `infinity * 0.0 = NaN`.
    /// Under the fail-fast contract NEITHER zero-incidence route may
    /// publish that NaN (or a fabricated 0.0): both reject loudly —
    /// - the degenerate-geometry path (spacecraft at the occulting-body
    ///   center) errors on the undefined LVLH basis;
    /// - the clamped anti-sun path errors on the non-finite computed
    ///   power.
    #[test]
    fn solar_input_zero_incidence_with_overflowing_area_rejects_loudly() {
        let huge_area_m2 = 1.0e306;
        let lvlh = lvlh_array(huge_area_m2, 0.5, [1.0, 0.0, 0.0]);
        let pos = [8192.0, 0.0, 0.0];
        let vel = [0.0, 7.5, 0.0];
        let sun = [8192.0 + 134_217_728.0, 0.0, 0.0];
        let radius = 6378.137;

        // The leading product genuinely overflows for this fixture —
        // otherwise the regression is vacuous.
        let d = norm3(sub3(sun, pos));
        assert!(
            (solar_irradiance_w_m2(d) * huge_area_m2).is_infinite(),
            "fixture must overflow irradiance * area to infinity"
        );

        // Degenerate geometry (spacecraft at the body center): the
        // undefined LVLH basis is a loud validation error, never NaN.
        assert!(
            super::solar_input_w(&lvlh, pos, vel, sun, pos, radius).is_err(),
            "degenerate geometry with an overflowing area must reject loudly"
        );

        // Anti-sun clamped incidence (sun radial, normal anti-radial):
        // the overflowed product times the zero incidence is NaN, which
        // the fail-fast tail rejects — never a published NaN sample.
        let anti = lvlh_array(huge_area_m2, 0.5, [-1.0, 0.0, 0.0]);
        assert!(
            super::solar_input_w(&anti, pos, vel, sun, [0.0; 3], radius).is_err(),
            "clamped anti-sun incidence with an overflowing area must reject loudly"
        );
    }

    /// Determinism: replaying identical inputs is bit-identical (no RNG
    /// anywhere in power evaluation).
    #[test]
    fn power_math_is_bit_deterministic() {
        let b = battery(123.456, 0.7, 0.9, 0.8);
        let array = lvlh_array(3.3, 0.29, [0.0, 1.0, 0.0]);
        let first = (
            battery_delta_wh(&b, -77.7, 12.5),
            battery_step_wh(&b, 60.0, -77.7, 12.5),
            solar_input_w(
                &array,
                [7000.0, 100.0, -300.0],
                [0.1, 7.4, 0.3],
                [1.4e8, 2.0e7, -5.0e6],
                [0.0; 3],
                6378.137,
            ),
        );
        let second = (
            battery_delta_wh(&b, -77.7, 12.5),
            battery_step_wh(&b, 60.0, -77.7, 12.5),
            solar_input_w(
                &array,
                [7000.0, 100.0, -300.0],
                [0.1, 7.4, 0.3],
                [1.4e8, 2.0e7, -5.0e6],
                [0.0; 3],
                6378.137,
            ),
        );
        assert_eq!(first.0.to_bits(), second.0.to_bits());
        assert_eq!(first.1.to_bits(), second.1.to_bits());
        assert_eq!(first.2.to_bits(), second.2.to_bits());
    }
}
