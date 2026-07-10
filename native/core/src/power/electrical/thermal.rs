//! Flat-plate array thermal model (P1, Electrical fidelity tier):
//! radiative-equilibrium temperature with an EXACT exponential
//! zero-order-hold (ZOH) update of the linearized first-order lag.
//!
//! # Model
//!
//! Per unit area of a flat plate absorbing incident flux `q_inc`
//! (W/m^2) on one face and radiating from BOTH faces with a combined
//! two-sided effective emissivity `eps_eff` into a sink at
//! `sink_temperature_k`:
//!
//! ```text
//! C * dT/dt = alpha * q_inc
//!           + eps_eff * sigma * T_sink^4
//!           - eps_eff * sigma * T^4
//! ```
//!
//! where `C` is the areal heat capacity (J per m^2 per K), `alpha` the
//! solar absorptivity, and `sigma` the Stefan–Boltzmann constant
//! ([`STEFAN_BOLTZMANN_W_M2_K4`]). The caller passes `q_inc` already
//! incidence- and shadow-scaled (`G * incidence * shadow_fraction`);
//! absorptivity is applied INSIDE this model. `eps_eff` folds both
//! radiating faces into one coefficient, so its legal range is
//! (0, 2]: two faces of emissivity at most 1 each.
//!
//! # Frozen op orders
//!
//! Every consumer (and every test oracle) must reproduce these exact
//! expressions — they are the frozen bit-level contract:
//!
//! * Equilibrium:
//!   `T_eq = ((alpha * q_inc) / (eps_eff * sigma) + T_sink.powi(4)).powf(0.25)`
//! * Time constant, from the EXACT quartic factorization
//!   `T^4 - T_eq^4 = (T - T_eq) * (T + T_eq) * (T^2 + T_eq^2)`, which
//!   rewrites the ODE as `dT/dt = -(T - T_eq) / tau(T)` with NO
//!   approximation at the current temperature:
//!   `tau = C / (eps_eff * sigma * (T + T_eq) * (T * T + T_eq * T_eq))`.
//!   At `T == T_eq` this reduces to the familiar equilibrium
//!   linearization `C / (4 * eps_eff * sigma * T_eq^3)` exactly.
//! * Exponential ZOH step (flux held constant over the step and `tau`
//!   frozen at its step-START value; NO forward Euler — plan-frozen):
//!   `T_next = T_eq + (T - T_eq) * (-dt / tau).exp()`
//!
//! `tau` MUST be evaluated at the step-start temperature, never at
//! `T_eq` alone: linearizing about the target equilibrium makes `tau`
//! blow up as `T_eq` shrinks and eclipse cooling toward a cold sink
//! vanishes entirely (a hot plate would hold its temperature forever
//! over a deep-space sink) — the exact-factorization `tau` above keeps
//! the instantaneous relaxation rate exact in every regime.
//!
//! Exactness property (locked by tests): when `T == T_eq` the
//! difference term is exactly `0.0`, so the step returns `T_eq`
//! bit-exactly — equilibrium is a true fixed point.
//!
//! # Fail-soft and degenerate guards
//!
//! Mirroring the `power/energy.rs` `solar_input_w` fail-soft contract:
//! a non-finite or negative `q_inc` is treated as `0.0` (sink-only
//! equilibrium; never a panic, never NaN for finite non-negative
//! inputs). A non-finite or non-positive `tau` denominator (a
//! non-finite temperature, or both `t_k` and `T_eq` at 0) yields an
//! INFINITE time constant — no relaxation. The step guard: an infinite
//! `tau`, a non-finite `t_k` or `dt_s`, or a negative `dt_s` returns
//! `t_k` unchanged.
//!
//! # Model limits (plan requirement — parametric array temperature is
//! the weakest electrical-fidelity link)
//!
//! * Parametric only: no conduction, no view factors, no albedo/IR
//!   split — one absorbed-flux term against a two-sided grey radiator.
//! * No thermal-subsystem coupling (heaters, radiators, spacecraft
//!   bus): a v2 deferral.
//! * Single lumped node per array — no in-plane or through-thickness
//!   gradients.
//! * `tau` is evaluated from the exact quartic factorization at each
//!   step's START temperature and target equilibrium, so it varies
//!   between steps with both the state and `q_inc`; the instantaneous
//!   relaxation rate is exact at the step start, and the only
//!   per-step error is `tau` drifting within the step (first order in
//!   `dt/tau`, bounded by the RK4-reference tests).
//! * ZOH-per-step semantics matching the frozen march convention: the
//!   flux is held constant across each step and decisions/updates are
//!   evaluated on the explicit grid.
//!
//! FROZEN conventions: temperature K, flux W/m^2, time seconds;
//! absorptivity is a fraction in (0, 1] (the single fraction-validation
//! home is `mission::power::validate_fraction_in_unit_interval`). Pure
//! deterministic math — no RNG, no service plumbing.

use crate::analysis::LeibnizResult;
use crate::mission::power::solar::validate_flat_plate_thermal_values;
use crate::mission::power::ArrayThermalSpec;

/// Stefan–Boltzmann constant, W m^-2 K^-4 (CODATA 2018 exact value).
///
/// SINGLE HOME: this is the only Stefan–Boltzmann constant in
/// `native/core` (grep-verified at P1). Future consumers must
/// reference this `const`, never the literal.
pub const STEFAN_BOLTZMANN_W_M2_K4: f64 = 5.670374419e-8;

/// Parametric flat-plate thermal model: absorbed solar flux vs
/// two-sided effective radiated emission around a sink temperature,
/// with an areal heat capacity setting the first-order time constant.
///
/// See the module doc for the full ODE, the frozen op orders, the
/// fail-soft contract, and the model limits.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FlatPlateThermalModel {
    absorptivity: f64,
    emissivity_effective: f64,
    sink_temperature_k: f64,
    areal_heat_capacity_j_per_m2_k: f64,
}

impl FlatPlateThermalModel {
    /// Validated constructor; errors are `LeibnizError::validation`
    /// naming the offending field.
    ///
    /// Bounds: `absorptivity` a fraction in the half-open interval
    /// (0, 1]; `emissivity_effective` finite, strictly greater than 0,
    /// at most 2.0 (two radiating faces of emissivity at most 1 each);
    /// `sink_temperature_k` finite non-negative (0.0 legal — deep
    /// space); `areal_heat_capacity_j_per_m2_k` finite strictly
    /// positive.
    ///
    /// The bounds validation is single-homed in
    /// `mission::power::solar::validate_flat_plate_thermal_values`
    /// (shared with `ArrayThermalSpec::validate`).
    pub fn new(
        absorptivity: f64,
        emissivity_effective: f64,
        sink_temperature_k: f64,
        areal_heat_capacity_j_per_m2_k: f64,
    ) -> LeibnizResult<Self> {
        validate_flat_plate_thermal_values(
            absorptivity,
            emissivity_effective,
            sink_temperature_k,
            areal_heat_capacity_j_per_m2_k,
        )?;
        Ok(Self {
            absorptivity,
            emissivity_effective,
            sink_temperature_k,
            areal_heat_capacity_j_per_m2_k,
        })
    }

    /// P3 spec-to-model lowering SINGLE HOME for the array thermal
    /// model: build the model from a validated
    /// [`crate::mission::power::ArrayThermalSpec`] (mission-layer
    /// config; `power` imports `mission` — the allowed layering
    /// direction). Units: temperature K, areal heat capacity
    /// J/(m^2 K). Delegates to [`Self::new`] so the shared bounds
    /// validation re-runs — defense in depth.
    pub fn from_spec(spec: &ArrayThermalSpec) -> LeibnizResult<Self> {
        Self::new(
            spec.absorptivity(),
            spec.emissivity_effective(),
            spec.sink_temperature_k(),
            spec.areal_heat_capacity_j_per_m2_k(),
        )
    }

    /// Solar absorptivity, fraction in (0, 1].
    pub fn absorptivity(&self) -> f64 {
        self.absorptivity
    }

    /// Effective emissivity (both radiating faces folded in), in (0, 2].
    pub fn emissivity_effective(&self) -> f64 {
        self.emissivity_effective
    }

    /// Radiative sink temperature, K.
    pub fn sink_temperature_k(&self) -> f64 {
        self.sink_temperature_k
    }

    /// Areal heat capacity, J m^-2 K^-1.
    pub fn areal_heat_capacity_j_per_m2_k(&self) -> f64 {
        self.areal_heat_capacity_j_per_m2_k
    }

    /// Radiative-equilibrium temperature for `incident_flux_w_m2`, K.
    ///
    /// Frozen op order:
    /// `((alpha * q_inc) / (eps_eff * sigma) + T_sink.powi(4)).powf(0.25)`.
    ///
    /// Fail-soft (mirrors `power/energy.rs::solar_input_w`): a
    /// non-finite or negative `incident_flux_w_m2` is treated as `0.0`,
    /// giving the sink-only equilibrium. Never returns NaN for a
    /// validated model.
    pub fn equilibrium_temperature_k(&self, incident_flux_w_m2: f64) -> f64 {
        let q_inc = if incident_flux_w_m2.is_finite() && incident_flux_w_m2 >= 0.0 {
            incident_flux_w_m2
        } else {
            0.0
        };
        ((self.absorptivity * q_inc) / (self.emissivity_effective * STEFAN_BOLTZMANN_W_M2_K4)
            + self.sink_temperature_k.powi(4))
        .powf(0.25)
    }

    /// First-order relaxation time constant for the step from `t_k`
    /// toward `t_eq_k`, s.
    ///
    /// EXACT quartic factorization (not a Taylor linearization):
    /// `T^4 - T_eq^4 = (T - T_eq) * (T + T_eq) * (T^2 + T_eq^2)`, so
    /// the energy-balance ODE is exactly
    /// `dT/dt = -(T - T_eq) / tau(T)` with (frozen op order)
    /// `tau = C / (eps_eff * sigma * (t_k + t_eq_k) * (t_k * t_k + t_eq_k * t_eq_k))`.
    /// At `t_k == t_eq_k` this reduces exactly to the equilibrium
    /// linearization `C / (4 * eps_eff * sigma * T_eq^3)`. Evaluating
    /// at the CURRENT temperature (never at `t_eq_k` alone) is what
    /// keeps eclipse cooling toward a cold sink physical — see the
    /// module doc.
    ///
    /// Degenerate guard: a non-finite `t_k` / `t_eq_k` or a
    /// non-positive denominator (both temperatures 0 — a plate already
    /// at absolute zero over a deep-space sink with zero flux) returns
    /// `f64::INFINITY` — no relaxation.
    pub fn time_constant_s(&self, t_k: f64, t_eq_k: f64) -> f64 {
        let denominator = self.emissivity_effective
            * STEFAN_BOLTZMANN_W_M2_K4
            * (t_k + t_eq_k)
            * (t_k * t_k + t_eq_k * t_eq_k);
        if !denominator.is_finite() || denominator <= 0.0 {
            return f64::INFINITY;
        }
        self.areal_heat_capacity_j_per_m2_k / denominator
    }

    /// Step temperature `t_k` toward the equilibrium for
    /// `incident_flux_w_m2` over `dt_s` seconds, K — the exponential
    /// ZOH update with the flux held constant over the step and `tau`
    /// frozen at its step-START value from the exact quartic
    /// factorization (NO forward Euler; plan-frozen).
    ///
    /// Frozen op order: with `t_eq = equilibrium_temperature_k(q)` and
    /// `tau = time_constant_s(t_k, t_eq)`, the update IS the exact
    /// expression `t_eq + (t_k - t_eq) * (-dt_s / tau).exp()`.
    ///
    /// Documented degenerate guard: if `tau` is infinite, or `t_k` /
    /// `dt_s` is non-finite, or `dt_s` is negative, `t_k` is returned
    /// unchanged.
    ///
    /// Exactness property: when `t_k == t_eq` the difference term is
    /// exactly `0.0`, so the update returns `t_eq` exactly —
    /// equilibrium is a bit-exact fixed point.
    pub fn step_temperature_k(&self, t_k: f64, incident_flux_w_m2: f64, dt_s: f64) -> f64 {
        let t_eq = self.equilibrium_temperature_k(incident_flux_w_m2);
        let tau = self.time_constant_s(t_k, t_eq);
        if !tau.is_finite() || !t_k.is_finite() || !dt_s.is_finite() || dt_s < 0.0 {
            return t_k;
        }
        t_eq + (t_k - t_eq) * (-dt_s / tau).exp()
    }
}
