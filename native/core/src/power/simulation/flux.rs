//! Per-sample solar-flux composition (the P7 single home): the frozen
//! DEFAULT single-panel rule and the effective-irradiance /
//! incident-power factor compositions shared by the standalone P6
//! power service (`power/simulation/service.rs` steps (4)/(6)) and the
//! comms electrical precompute (`comms/simulation/service.rs` step
//! (2c) — `comms` importing `power` is the allowed layering
//! direction). Never re-derive these compositions at a call site: the
//! two services (and the P7 consistency tests) must stay bit-identical
//! by construction, not by parallel maintenance.
//!
//! FROZEN conventions: irradiance in W/m^2 via the inverse-square
//! single home [`solar_irradiance_w_m2`]; incidence and shadow via the
//! P4 single home [`evaluate_array_illumination`] (shadow math ONLY in
//! `environment/eclipse`); every composition uses the frozen
//! LEFT-TO-RIGHT factor order with the trailing never-NaN `max` guard
//! of `power::solar_input_w` step (e). Fully deterministic — no RNG;
//! bit-identical on replay.

use crate::{
    analysis::LeibnizResult,
    environment::eclipse::EclipseModel,
    power::{
        energy::solar_irradiance_w_m2,
        geometry::{
            ArrayIllumination, PanelArraySpec, PanelSpec, PointingSource, SolarSampleGeometry,
            evaluate_array_illumination,
        },
    },
};

/// The FROZEN default single panel (the P6 service step (4) rule,
/// single-homed here): one panel named `"array"` with the placeholder
/// body-frame normal `[0, 0, 1]` and the legacy
/// `SolarArraySpec::area_m2` area. The placeholder normal is ignored
/// by both analytic pointing variants; the request-validation rules of
/// the consuming services bar it from the true-attitude path (P6 rule
/// (f); comms rule (f5)).
pub fn default_panel_array(area_m2: f64) -> LeibnizResult<PanelArraySpec> {
    PanelArraySpec::new(vec![PanelSpec::new("array", [0.0, 0.0, 1.0], area_m2)?])
}

/// One evaluated solar-flux sample: the P4 illumination plus the
/// frozen derived factors every consumer reads.
#[derive(Debug, Clone, PartialEq)]
pub struct SolarFluxSample {
    /// The raw P4 illumination result (per-panel incidence, shadow
    /// fraction, effective area, sun range).
    pub illumination: ArrayIllumination,
    /// Inverse-square solar irradiance at the sample, W/m^2 (exactly
    /// `0.0` on the zeroed-sample infinite-range path).
    pub irradiance_w_m2: f64,
    /// FROZEN definition: area-weighted mean incidence
    /// `min(1.0, effective_area_m2 / total_area_m2)` in `[0, 1]` (the
    /// trailing `min` closes the unit-norm ulp overshoot — the P6 step
    /// (6) rule; for every in-range value it is a bit-exact no-op).
    pub mean_incidence: f64,
    /// Effective plane-of-array irradiance, W/m^2 — the `EpsStepInput`
    /// contract: `max(0.0, irradiance * mean_incidence *
    /// shadow_fraction)`, frozen left-to-right factor order with the
    /// never-NaN `max` guard.
    pub g_effective_w_m2: f64,
    /// Incident-on-array power, W: `max(0.0, irradiance *
    /// effective_area_m2 * shadow_fraction)`, frozen left-to-right
    /// factor order with the never-NaN `max` guard.
    pub solar_incident_w: f64,
}

/// Evaluate one solar-flux sample at `epoch_et_s` (TDB seconds past
/// J2000): the P4 single home [`evaluate_array_illumination`] followed
/// by the FROZEN factor compositions documented on
/// [`SolarFluxSample`]. Attitude errors PROPAGATE (the
/// no-silent-fallback rule); degenerate translational geometry
/// fail-softs to the zeroed sample (infinite sun range, exactly `0.0`
/// irradiance).
pub fn evaluate_solar_flux_sample(
    panels: &PanelArraySpec,
    pointing: &PointingSource,
    eclipse_model: EclipseModel,
    epoch_et_s: f64,
    geometry: &SolarSampleGeometry,
) -> LeibnizResult<SolarFluxSample> {
    let illumination =
        evaluate_array_illumination(panels, pointing, eclipse_model, epoch_et_s, geometry)?;
    // Inverse-square irradiance; an infinite (zeroed-sample) range
    // gives exactly 0.0.
    let irradiance_w_m2 = solar_irradiance_w_m2(illumination.sun_range_km);
    // FROZEN mean-incidence definition (see the field doc).
    let mean_incidence = f64::min(
        1.0,
        illumination.effective_area_m2 / panels.total_area_m2(),
    );
    // FROZEN left-to-right factor orders; the trailing max is the
    // never-NaN guard of `power::solar_input_w` step (e): an
    // overflowed leading product against a zero shadow fraction would
    // otherwise yield NaN, and for every finite product it is a
    // bit-exact no-op (all factors are non-negative).
    let g_effective_w_m2 = f64::max(
        0.0,
        irradiance_w_m2 * mean_incidence * illumination.shadow_fraction,
    );
    let solar_incident_w = f64::max(
        0.0,
        irradiance_w_m2 * illumination.effective_area_m2 * illumination.shadow_fraction,
    );
    Ok(SolarFluxSample {
        illumination,
        irradiance_w_m2,
        mean_incidence,
        g_effective_w_m2,
        solar_incident_w,
    })
}
