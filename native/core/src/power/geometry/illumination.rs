//! Per-sample array illumination evaluator (P4): combines panels,
//! pointing, and the eclipse-model selector.
//!
//! Shadow math ONLY via `environment/eclipse` (the single eclipse
//! home); incidence per frozen convention 9 via the pointing source.
//! All positions are inertial J2000 km; epochs are TDB `et` seconds
//! past J2000; areas in m^2. Fully deterministic, no RNG — two
//! identical calls produce bit-identical results (a frozen test
//! invariant, `p4_evaluator_determinism_bit_identical`).
//!
//! # Zeroed-sample contract (fail-soft translational geometry)
//!
//! Degenerate TRANSLATIONAL geometry yields zero collectable power —
//! never a panic, never a NaN (the mirror of
//! [`crate::power::solar_input_w`]'s fail-soft contract). When any
//! position/velocity vector or radius is non-finite, or the
//! spacecraft-to-sun range is degenerate, the evaluator returns `Ok`
//! with the ZEROED illumination:
//!
//! - `sun_range_km = f64::INFINITY`, so a downstream inverse-square
//!   irradiance ([`crate::power::solar_irradiance_w_m2`]) evaluates to
//!   exactly `0.0` W/m^2 (finite / infinity is positive zero in IEEE
//!   754);
//! - `shadow_fraction = 0.0`, `incidence = 0.0` per panel,
//!   `effective_area_m2 = 0.0`.
//!
//! ATTITUDE errors are NOT fail-soft: an explicitly provided attitude
//! source that errors (in-bounds or sampled out-of-bounds) fails the
//! whole sample loudly via `Err` — the frozen no-silent-fallback rule.

use super::{incidence::IncidenceGeometry, panel::PanelArraySpec, pointing::PointingSource};
use crate::{
    analysis::{LeibnizError, LeibnizResult},
    environment::eclipse::{EclipseModel, shadow_fraction},
    math::numerics::math::{is_finite_vec3, norm3, scale3, sub3},
};

/// Raw per-sample geometry inputs for one illumination evaluation.
#[derive(Debug, Clone, Copy)]
pub struct SolarSampleGeometry {
    /// Spacecraft inertial position, J2000 km.
    pub sc_pos_i_km: [f64; 3],
    /// Spacecraft inertial velocity, J2000 km/s.
    pub sc_vel_i_km_s: [f64; 3],
    /// Sun inertial position, J2000 km.
    pub sun_pos_i_km: [f64; 3],
    /// Occulting-body inertial position, J2000 km.
    pub occulting_body_pos_i_km: [f64; 3],
    /// Occulting-body radius, km.
    pub occulting_body_radius_km: f64,
    /// Sun radius, km (used by the conical eclipse model ONLY).
    pub sun_radius_km: f64,
}

/// Per-sample illumination result for a whole panel array.
#[derive(Debug, Clone, PartialEq)]
pub struct ArrayIllumination {
    /// Spacecraft-to-sun range, km (feeds the P6 inverse-square
    /// irradiance; `f64::INFINITY` on the zeroed-sample path).
    pub sun_range_km: f64,
    /// Visible-sun fraction nu in [0, 1] (1.0 lit, 0.0 umbra), from the
    /// `environment/eclipse` single home.
    pub shadow_fraction: f64,
    /// Per-panel incidence factors, parallel to
    /// [`PanelArraySpec::panels`] order.
    pub incidence: Vec<f64>,
    /// Sum over panels of area * incidence, m^2 (the shadow fraction is
    /// NOT folded in — it is reported separately above).
    pub effective_area_m2: f64,
}

/// The zeroed illumination of the module-level zeroed-sample contract:
/// infinite sun range (downstream inverse-square irradiance evaluates
/// to exactly 0.0 W/m^2), zero shadow fraction, zero incidence per
/// panel, zero effective area.
fn zeroed_illumination(panels: &PanelArraySpec) -> ArrayIllumination {
    ArrayIllumination {
        sun_range_km: f64::INFINITY,
        shadow_fraction: 0.0,
        incidence: vec![0.0; panels.panels().len()],
        effective_area_m2: 0.0,
    }
}

/// Evaluate the illumination of a panel array at one epoch (TDB `et`
/// seconds past J2000).
///
/// # Multi-panel arrays REQUIRE true attitude
///
/// The analytic pointing fallbacks reproduce the legacy C7
/// single-effective-normal semantics: they return ONE shared incidence
/// for every panel (`AnalyticSunTracking` exactly `1.0`;
/// `AnalyticBodyFixedLvlh` the single stored LVLH normal's incidence).
/// Summing `area * incidence` over MULTIPLE panels with a shared
/// incidence over-collects power by up to the panel count — a rigid
/// body cannot illuminate opposed faces simultaneously. A multi-panel
/// array combined with an analytic pointing source is therefore a
/// LOUD validation `Err`, never silently wrong power: per-panel
/// body-frame normals are honored only by the `TrueAttitude` path.
///
/// Algorithm (frozen order; bit-identity to the legacy C7
/// `solar_input_w` fallback path depends on it):
///
/// 0. Composition guard: a multi-panel array with an analytic pointing
///    source is rejected with a validation `Err` (see above).
/// 1. Fail-soft translational guard: non-finite positions/velocities/
///    radii return `Ok` with the ZEROED illumination (see the
///    module-level zeroed-sample contract) — degenerate translational
///    geometry yields zero collectable power, never a panic or NaN.
/// 2. Sun direction and range with the EXACT `energy.rs`
///    `solar_input_w` step-(b) operation order (`sub3` then `norm3`
///    then `scale3` with `1.0 / d`), so incidence inputs match the
///    legacy path bit-for-bit; a degenerate range (at most 1e-12 km)
///    returns the same zeroed illumination.
/// 3. Per-panel incidence via the pointing source resolved ONCE at the
///    sample epoch ([`PointingSource::resolve_at`] — one attitude
///    interpolation per sample, not per panel; bit-identical to
///    per-panel queries since the source is deterministic), in
///    [`PanelArraySpec::panels`] order. Attitude errors PROPAGATE (the
///    no-silent-fallback rule): a `TrueAttitude` source erroring
///    in-bounds, or sampled out-of-bounds, fails the whole sample
///    loudly with `Err`.
/// 4. Shadow fraction via [`crate::environment::eclipse::shadow_fraction`],
///    the ONLY shadow-math home — no shadow geometry is ever re-derived
///    here. [`EclipseModel::Cylindrical`] is the frozen v1 regression
///    default (P6 defaults to it; conical is opt-in). CENTRAL-BODY
///    occultation only — multi-body occultation is explicitly deferred
///    (v2), matching the existing C7 behavior.
/// 5. `effective_area_m2` as the plain left-to-right sum over panels of
///    `area_m2 * incidence`.
///
/// Fully deterministic — no RNG; two identical calls are bit-identical.
pub fn evaluate_array_illumination(
    panels: &PanelArraySpec,
    pointing: &PointingSource,
    eclipse_model: EclipseModel,
    epoch_et_s: f64,
    geometry: &SolarSampleGeometry,
) -> LeibnizResult<ArrayIllumination> {
    // (0) Composition guard: the analytic fallbacks carry ONE shared
    // effective-normal incidence (legacy C7 semantics) — summing it
    // over multiple panels would over-collect by up to the panel
    // count. Reject loudly rather than return silently wrong power.
    if panels.panels().len() > 1 {
        match pointing {
            PointingSource::TrueAttitude(_) => {}
            PointingSource::AnalyticSunTracking | PointingSource::AnalyticBodyFixedLvlh { .. } => {
                return Err(LeibnizError::validation(format!(
                    "a multi-panel array ({} panels) requires a true attitude source: the \
                     analytic pointing fallbacks reproduce the legacy single-effective-normal \
                     semantics and would over-collect power by summing one shared incidence \
                     over every panel",
                    panels.panels().len()
                )));
            }
        }
    }

    // (1) Fail-soft translational guard (mirror of `solar_input_w`
    // step (a)): degenerate translational geometry yields the zeroed
    // illumination, never a panic or NaN.
    if !is_finite_vec3(geometry.sc_pos_i_km)
        || !is_finite_vec3(geometry.sc_vel_i_km_s)
        || !is_finite_vec3(geometry.sun_pos_i_km)
        || !is_finite_vec3(geometry.occulting_body_pos_i_km)
        || !geometry.occulting_body_radius_km.is_finite()
        || !geometry.sun_radius_km.is_finite()
    {
        return Ok(zeroed_illumination(panels));
    }

    // (2) Sun direction and range — the EXACT `energy.rs`
    // `solar_input_w` step-(b) op order (sub3, norm3, scale3 with
    // 1.0/d), so incidence inputs match the legacy path bit-for-bit.
    let sun_rel = sub3(geometry.sun_pos_i_km, geometry.sc_pos_i_km);
    let d = norm3(sun_rel);
    if d <= 1e-12 {
        return Ok(zeroed_illumination(panels));
    }
    let sun_dir = scale3(sun_rel, 1.0 / d);

    // (3) Incidence geometry: spacecraft position RELATIVE to the
    // occulting body (the LVLH triad home consumes it).
    let r_rel = sub3(geometry.sc_pos_i_km, geometry.occulting_body_pos_i_km);
    let incidence_geometry = IncidenceGeometry {
        sun_dir_i: sun_dir,
        sc_pos_rel_body_km: r_rel,
        sc_vel_i_km_s: geometry.sc_vel_i_km_s,
    };

    // (4) Pointing state resolved ONCE at the sample epoch (one
    // attitude interpolation per sample, not per panel), then per-panel
    // incidence in declaration order; attitude errors PROPAGATE (no
    // silent fallback) and fail the whole sample.
    let resolved = pointing.resolve_at(epoch_et_s)?;
    let mut incidence = Vec::with_capacity(panels.panels().len());
    for panel in panels.panels() {
        incidence.push(resolved.incidence(panel.normal_b(), &incidence_geometry));
    }

    // (5) Shadow fraction via the environment/eclipse single home —
    // NEVER re-derive shadow geometry here. Cylindrical is the frozen
    // v1 regression default; conical is opt-in. Central-body
    // occultation only (multi-body occultation is deferred, v2).
    // Invalid shadow geometry PROPAGATES (the post-audit fail-fast
    // eclipse contract), like attitude errors above.
    let nu = shadow_fraction(
        eclipse_model,
        geometry.sc_pos_i_km,
        geometry.sun_pos_i_km,
        geometry.occulting_body_pos_i_km,
        geometry.sun_radius_km,
        geometry.occulting_body_radius_km,
    )?;

    // (6) Plain left-to-right effective-area sum in panel order —
    // deterministic, bit-identical on replay.
    let mut effective_area_m2 = 0.0;
    for (panel, inc) in panels.panels().iter().zip(&incidence) {
        effective_area_m2 += panel.area_m2() * inc;
    }

    Ok(ArrayIllumination {
        sun_range_km: d,
        shadow_fraction: nu,
        incidence,
        effective_area_m2,
    })
}
