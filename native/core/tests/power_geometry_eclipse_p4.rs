//! P4 per-sample array illumination evaluator + conical/cylindrical
//! eclipse selector (frozen-name milestone tests, cited by the P4
//! docs):
//!
//! 1. `p4_conical_matches_cylindrical_in_umbra_and_full_sun` (KEY) —
//!    both eclipse models agree exactly (1.0 / 0.0) at the full-sun and
//!    deep-umbra points, through `evaluate_array_illumination`.
//! 2. `p4_penumbra_strictly_between` (KEY) — the conical model is
//!    strictly inside (0, 1) where the cylindrical model is binary,
//!    monotone across the penumbra annulus, and at most 1 everywhere.
//! 3. `p4_eclipse_selector_reuses_environment_home` — `to_bits`
//!    tolerance 0 against the DIRECT `environment/eclipse` calls: the
//!    selector dispatches to the single shadow-math home with zero
//!    re-derived geometry.
//! 4. `p4_translational_only_run_works_via_fallback` (KEY) — the
//!    no-attitude 3DOF path is the C7 fallback BIT-IDENTICALLY
//!    (`to_bits` 0 vs the legacy `solar_input_w` in the frozen factor
//!    order), over a lit-and-eclipsed synthetic orbit march.
//! 5. `p4_multi_panel_effective_area_closed_form` — identity-attitude
//!    multi-panel closed form: effective area 2 + sqrt(2) within 1e-12
//!    relative, per-panel incidence within 1e-15 each.
//! 6. `p4_degenerate_geometry_zeroed_illumination` — the zeroed-sample
//!    contract (infinite range, zero fraction/incidence/area; a
//!    downstream inverse-square irradiance is exactly 0.0).
//! 7. `p4_attitude_error_fails_sample_loudly` — an in-bounds-erroring
//!    attitude source fails the whole sample via `Err`.
//! 8. `p4_evaluator_determinism_bit_identical` — bit-identical replay
//!    on every f64 field (no RNG anywhere).
//! 9. `p4_multi_panel_analytic_pointing_rejected` — a multi-panel array
//!    combined with EITHER analytic pointing fallback is a loud
//!    validation `Err` (the shared single-effective-normal incidence
//!    would over-collect power by up to the panel count); single-panel
//!    analytic and multi-panel true-attitude both stay `Ok`.
//! 10. `p4_attitude_resolved_once_per_sample` — the evaluator queries a
//!    `TrueAttitude` source exactly ONCE per sample (not once per
//!    panel), and not at all on the zeroed-sample path.

use std::{
    f64::consts::FRAC_1_SQRT_2,
    sync::{
        Arc,
        atomic::{AtomicUsize, Ordering},
    },
};

use native_core::{
    analysis::adcs::{AttitudeSource, TelemetryAttitudeSource},
    environment::{
        AU_KM,
        eclipse::{EclipseModel, conical_shadow_fraction, cylindrical_shadow_fraction},
    },
    math::numerics::quaternion::{QUAT_IDENTITY, Quat, quat_from_axis_angle},
    mission::power::{SolarArrayPointing, SolarArraySpec},
    power::{
        geometry::{
            ArrayIllumination, PanelArraySpec, PanelSpec, PointingSource, SolarSampleGeometry,
            evaluate_array_illumination,
        },
        solar_input_w, solar_irradiance_w_m2,
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

const EARTH_RADIUS_KM: f64 = 6378.137;
const SUN_RADIUS_KM: f64 = 696_000.0;
const SUN_POS: [f64; 3] = [AU_KM, 0.0, 0.0];
const BODY_POS: [f64; 3] = [0.0, 0.0, 0.0];

/// Shared eclipse fixture points (body at the origin, sun on +x at
/// 1 au). At 7000 km behind the body the conical penumbra annulus
/// spans roughly perpendicular offsets 6346..6411 km, so:
/// - `FULL_SUN` is unobstructed;
/// - `DEEP_UMBRA` sits on the anti-sun axis, deep inside the umbra;
/// - `PEN_INNER` is inside the shadow CYLINDER (cylindrical 0.0) but
///   strictly inside the conical penumbra annulus;
/// - `PEN_OUTER` is outside the cylinder (cylindrical 1.0) but also
///   strictly inside the conical annulus.
const FULL_SUN: [f64; 3] = [7000.0, 0.0, 0.0];
const DEEP_UMBRA: [f64; 3] = [-7000.0, 0.0, 0.0];
const PEN_INNER: [f64; 3] = [-7000.0, 6378.0, 0.0];
const PEN_OUTER: [f64; 3] = [-7000.0, 6400.0, 0.0];
const FIXTURE_POINTS: [[f64; 3]; 4] = [FULL_SUN, DEEP_UMBRA, PEN_INNER, PEN_OUTER];

/// Per-sample geometry at a fixture point (nondegenerate filler
/// velocity; the fixture pointing paths never fail on it).
fn geometry_at(sc_pos_i_km: [f64; 3]) -> SolarSampleGeometry {
    SolarSampleGeometry {
        sc_pos_i_km,
        sc_vel_i_km_s: [0.0, 7.5, 0.0],
        sun_pos_i_km: SUN_POS,
        occulting_body_pos_i_km: BODY_POS,
        occulting_body_radius_km: EARTH_RADIUS_KM,
        sun_radius_km: SUN_RADIUS_KM,
    }
}

/// One sun-tracking panel — the simplest fixture array (incidence is
/// exactly 1.0, so `shadow_fraction` carries all the eclipse signal).
fn single_panel_array(area_m2: f64) -> PanelArraySpec {
    let panel = PanelSpec::new("main", [0.0, 0.0, 1.0], area_m2).expect("panel should build");
    PanelArraySpec::new(vec![panel]).expect("array should build")
}

fn evaluate_fixture(sc_pos_i_km: [f64; 3], model: EclipseModel) -> ArrayIllumination {
    let panels = single_panel_array(3.0);
    let pointing = PointingSource::AnalyticSunTracking;
    evaluate_array_illumination(&panels, &pointing, model, 0.0, &geometry_at(sc_pos_i_km))
        .expect("fixture evaluation should succeed")
}

/// Test-local mock attitude source (the C9 idiom: code against the
/// trait): errors on EVERY query, even strictly inside its declared
/// time bounds.
#[derive(Debug)]
struct FailingAttitudeSource;

impl AttitudeSource for FailingAttitudeSource {
    fn attitude_at(&self, epoch_et_s: f64) -> LeibnizResult<Quat> {
        Err(LeibnizError::validation(format!(
            "FailingAttitudeSource::attitude_at: deliberate failure at epoch_et_s = \
             {epoch_et_s} (inside the declared bounds)",
        )))
    }

    fn time_bounds(&self) -> (f64, f64) {
        (0.0, 100.0)
    }
}

/// (1) MILESTONE KEY TEST (exact): at the full-sun point BOTH eclipse
/// models return exactly 1.0 and at the deep-umbra point BOTH return
/// exactly 0.0, asserted through `evaluate_array_illumination` — and
/// the effective areas agree between the models (the eclipse selector
/// never touches incidence).
#[test]
fn p4_conical_matches_cylindrical_in_umbra_and_full_sun() {
    let lit_cyl = evaluate_fixture(FULL_SUN, EclipseModel::Cylindrical);
    let lit_con = evaluate_fixture(FULL_SUN, EclipseModel::Conical);
    assert_eq!(
        lit_cyl.shadow_fraction, 1.0,
        "cylindrical full-sun fraction must be exactly 1.0"
    );
    assert_eq!(
        lit_con.shadow_fraction, 1.0,
        "conical full-sun fraction must be exactly 1.0"
    );
    assert_eq!(
        lit_cyl.effective_area_m2, lit_con.effective_area_m2,
        "the eclipse model must not change the effective area"
    );

    let umbra_cyl = evaluate_fixture(DEEP_UMBRA, EclipseModel::Cylindrical);
    let umbra_con = evaluate_fixture(DEEP_UMBRA, EclipseModel::Conical);
    assert_eq!(
        umbra_cyl.shadow_fraction, 0.0,
        "cylindrical deep-umbra fraction must be exactly 0.0"
    );
    assert_eq!(
        umbra_con.shadow_fraction, 0.0,
        "conical deep-umbra fraction must be exactly 0.0"
    );
    assert_eq!(
        umbra_cyl.effective_area_m2, umbra_con.effective_area_m2,
        "the eclipse model must not change the effective area"
    );
}

/// (2) MILESTONE KEY TEST: at both penumbra points the CONICAL fraction
/// is strictly inside (0, 1) while the cylindrical answers are exactly
/// 0.0 (inner, inside the cylinder) and exactly 1.0 (outer, outside);
/// the conical fraction is monotone across the annulus (outer > inner);
/// and every sampled conical value is at most 1.0.
#[test]
fn p4_penumbra_strictly_between() {
    let inner_con = evaluate_fixture(PEN_INNER, EclipseModel::Conical).shadow_fraction;
    let outer_con = evaluate_fixture(PEN_OUTER, EclipseModel::Conical).shadow_fraction;
    assert!(
        inner_con > 0.0 && inner_con < 1.0,
        "conical at the inner penumbra point must be strictly in (0, 1), got {inner_con}"
    );
    assert!(
        outer_con > 0.0 && outer_con < 1.0,
        "conical at the outer penumbra point must be strictly in (0, 1), got {outer_con}"
    );

    let inner_cyl = evaluate_fixture(PEN_INNER, EclipseModel::Cylindrical).shadow_fraction;
    let outer_cyl = evaluate_fixture(PEN_OUTER, EclipseModel::Cylindrical).shadow_fraction;
    assert_eq!(
        inner_cyl, 0.0,
        "cylindrical inside the shadow cylinder must be exactly 0.0"
    );
    assert_eq!(
        outer_cyl, 1.0,
        "cylindrical outside the shadow cylinder must be exactly 1.0"
    );

    // Monotone across the annulus: farther from the shadow axis sees
    // more of the solar disk.
    assert!(
        outer_con > inner_con,
        "conical must increase across the annulus: outer {outer_con} vs inner {inner_con}"
    );

    // Every sampled conical value is at most 1.0.
    for sc_pos in FIXTURE_POINTS {
        let nu = evaluate_fixture(sc_pos, EclipseModel::Conical).shadow_fraction;
        assert!(
            nu <= 1.0,
            "conical fraction at {sc_pos:?} must be at most 1.0, got {nu}"
        );
    }
}

/// (3) `to_bits` tolerance 0: for all four fixture points and both
/// models, the evaluator's `shadow_fraction` bit-equals the DIRECT
/// `cylindrical_shadow_fraction` / `conical_shadow_fraction` call with
/// the same arguments — proof the selector dispatches to the
/// `environment/eclipse` single home with zero re-derived math.
#[test]
fn p4_eclipse_selector_reuses_environment_home() {
    for sc_pos in FIXTURE_POINTS {
        let via_cyl = evaluate_fixture(sc_pos, EclipseModel::Cylindrical).shadow_fraction;
        let direct_cyl = cylindrical_shadow_fraction(sc_pos, SUN_POS, BODY_POS, EARTH_RADIUS_KM)
            .expect("fixture geometry is valid for the cylindrical home");
        assert_eq!(
            via_cyl.to_bits(),
            direct_cyl.to_bits(),
            "cylindrical selector must be bit-identical to the direct call at {sc_pos:?}"
        );

        let via_con = evaluate_fixture(sc_pos, EclipseModel::Conical).shadow_fraction;
        let direct_con =
            conical_shadow_fraction(sc_pos, SUN_POS, BODY_POS, SUN_RADIUS_KM, EARTH_RADIUS_KM)
                .expect("fixture geometry is valid for the conical home");
        assert_eq!(
            via_con.to_bits(),
            direct_con.to_bits(),
            "conical selector must be bit-identical to the direct call at {sc_pos:?}"
        );
    }
}

/// (4) MILESTONE KEY TEST (`to_bits` tolerance 0): the no-attitude 3DOF
/// path. A run with NO attitude source falls back to the analytic LVLH
/// pointing; marching a synthetic circular orbit and recomputing the
/// FROZEN factor order `irradiance * area * efficiency * incidence *
/// nu` strictly left-to-right from the evaluator's outputs reproduces
/// the legacy C7 `solar_input_w` bit-identically on every sample — the
/// evaluator IS the C7 fallback. The sweep is non-vacuous: it includes
/// both lit and eclipsed samples. The per-panel body normal is IGNORED
/// on the analytic path (asserted with a second, different normal).
#[test]
fn p4_translational_only_run_works_via_fallback() {
    let normal_lvlh = [1.0, 0.0, 0.0];
    let area_m2 = 4.0;
    let cell_efficiency = 0.3;

    let pointing =
        PointingSource::attitude_first(None, SolarArrayPointing::BodyFixedLvlh { normal_lvlh });
    // Panel normal [0,0,1] deliberately DIFFERS from the LVLH normal —
    // the analytic fallback must ignore it.
    let panels = single_panel_array(area_m2);
    let other_normal_panel =
        PanelSpec::new("other", [0.0, 1.0, 0.0], area_m2).expect("panel should build");
    let other_panels = PanelArraySpec::new(vec![other_normal_panel]).expect("array should build");

    let legacy = SolarArraySpec::new(
        area_m2,
        cell_efficiency,
        SolarArrayPointing::BodyFixedLvlh { normal_lvlh },
    )
    .expect("legacy array spec should build");

    // Synthetic circular orbit: radius 7000 km in the xy plane, speed
    // 7.5 km/s tangential, sun on +x at 1 au. Samples near theta = pi
    // sit inside the shadow cylinder (eclipsed); sun-side samples are
    // lit.
    let sample_count = 24_usize;
    let mut lit = 0_usize;
    let mut eclipsed = 0_usize;
    for k in 0..sample_count {
        let theta = 2.0 * std::f64::consts::PI * k as f64 / sample_count as f64;
        let sc_pos = [7000.0 * theta.cos(), 7000.0 * theta.sin(), 0.0];
        let sc_vel = [-7.5 * theta.sin(), 7.5 * theta.cos(), 0.0];
        let epoch_et_s = 60.0 * k as f64;
        let geometry = SolarSampleGeometry {
            sc_pos_i_km: sc_pos,
            sc_vel_i_km_s: sc_vel,
            sun_pos_i_km: SUN_POS,
            occulting_body_pos_i_km: BODY_POS,
            occulting_body_radius_km: EARTH_RADIUS_KM,
            sun_radius_km: SUN_RADIUS_KM,
        };

        let out = evaluate_array_illumination(
            &panels,
            &pointing,
            EclipseModel::Cylindrical,
            epoch_et_s,
            &geometry,
        )
        .expect("every march sample must return Ok");

        if out.shadow_fraction == 1.0 {
            lit += 1;
        } else {
            assert_eq!(
                out.shadow_fraction, 0.0,
                "sample {k}: cylindrical fraction must be binary"
            );
            eclipsed += 1;
        }

        // FROZEN factor order, multiplied strictly left-to-right.
        let recomputed = solar_irradiance_w_m2(out.sun_range_km)
            * area_m2
            * cell_efficiency
            * out.incidence[0]
            * out.shadow_fraction;
        let legacy_w = solar_input_w(&legacy, sc_pos, sc_vel, SUN_POS, BODY_POS, EARTH_RADIUS_KM)
            .expect("fixture geometry is valid for the C7 helper");
        assert_eq!(
            recomputed.to_bits(),
            legacy_w.to_bits(),
            "sample {k}: the evaluator must be the C7 fallback bit-identically \
             (recomputed {recomputed} vs legacy {legacy_w})"
        );

        // The panel body normal is IGNORED on the analytic path: a
        // different normal yields bit-identical incidence.
        let other = evaluate_array_illumination(
            &other_panels,
            &pointing,
            EclipseModel::Cylindrical,
            epoch_et_s,
            &geometry,
        )
        .expect("the other-normal sample must return Ok");
        assert_eq!(
            other.incidence[0].to_bits(),
            out.incidence[0].to_bits(),
            "sample {k}: the analytic fallback must ignore the per-panel body normal"
        );
    }

    assert!(
        lit >= 1 && eclipsed >= 1,
        "the march must include both lit ({lit}) and eclipsed ({eclipsed}) samples"
    );
}

/// (5) Multi-panel closed form (1e-12 relative): identity-quaternion
/// telemetry (body frame equals inertial) with the sun exactly along
/// +x from a power-of-two range, so per-panel incidence is the plain
/// clamped x component of each normal: [1, 0, 0, sqrt(2)/2], and the
/// effective area is 2*1 + 3*0 + 4*0 + 2*(sqrt(2)/2) = 2 + sqrt(2).
#[test]
fn p4_multi_panel_effective_area_closed_form() {
    let epoch_et_s = 1.0e8;
    let source = TelemetryAttitudeSource::from_samples(
        vec![0.0, 10.0],
        vec![QUAT_IDENTITY, QUAT_IDENTITY],
        epoch_et_s,
    )
    .expect("telemetry source should build");
    let pointing = PointingSource::TrueAttitude(Arc::new(source));

    let panels = PanelArraySpec::new(vec![
        PanelSpec::new("px", [1.0, 0.0, 0.0], 2.0).expect("px should build"),
        PanelSpec::new("mx", [-1.0, 0.0, 0.0], 3.0).expect("mx should build"),
        PanelSpec::new("py", [0.0, 1.0, 0.0], 4.0).expect("py should build"),
        PanelSpec::new("diag", [FRAC_1_SQRT_2, FRAC_1_SQRT_2, 0.0], 2.0)
            .expect("diag should build"),
    ])
    .expect("array should build");

    // Power-of-two sun range (2^27 km) along +x: sun_rel is exactly
    // [2^27, 0, 0], the norm is exact, and sun_dir is exactly [1,0,0].
    let d = 134_217_728.0;
    let geometry = SolarSampleGeometry {
        sc_pos_i_km: [7000.0, 0.0, 0.0],
        sc_vel_i_km_s: [0.0, 7.5, 0.0],
        sun_pos_i_km: [7000.0 + d, 0.0, 0.0],
        occulting_body_pos_i_km: BODY_POS,
        occulting_body_radius_km: EARTH_RADIUS_KM,
        sun_radius_km: SUN_RADIUS_KM,
    };

    // Query AT the telemetry epoch: a node hit (bit-exact stored quat).
    let out = evaluate_array_illumination(
        &panels,
        &pointing,
        EclipseModel::Cylindrical,
        epoch_et_s,
        &geometry,
    )
    .expect("multi-panel evaluation should succeed");

    assert_eq!(out.sun_range_km.to_bits(), d.to_bits(), "exact 2^27 range");
    assert_eq!(out.shadow_fraction, 1.0, "sun-side point is fully lit");

    let expected_incidence = [1.0, 0.0, 0.0, FRAC_1_SQRT_2];
    assert_eq!(out.incidence.len(), 4, "one incidence entry per panel");
    for (i, (&got, &expected)) in out.incidence.iter().zip(&expected_incidence).enumerate() {
        assert!(
            (got - expected).abs() <= 1e-15,
            "panel {i}: incidence {got} must be within 1e-15 of {expected}"
        );
    }

    let expected_area = 2.0 + 2.0_f64.sqrt();
    assert!(
        (out.effective_area_m2 - expected_area).abs() <= 1e-12 * expected_area,
        "effective area {} must be within 1e-12 relative of 2 + sqrt(2) = {expected_area}",
        out.effective_area_m2
    );
}

/// (6) The zeroed-sample contract: a sun coincident with the spacecraft
/// (degenerate range) and, separately, a NaN position component both
/// yield `Ok` with infinite range, zero shadow fraction, all-zero
/// incidence, and zero effective area — and a downstream
/// `solar_irradiance_w_m2(f64::INFINITY)` is exactly 0.0 (the zeroed
/// contract kills power without NaN). The multi-panel array requires a
/// TrueAttitude source (analytic fallbacks are single-panel only); the
/// zeroed guards fire BEFORE any attitude query, so the epoch never
/// reaches the telemetry source.
#[test]
fn p4_degenerate_geometry_zeroed_illumination() {
    let panels = PanelArraySpec::new(vec![
        PanelSpec::new("a", [1.0, 0.0, 0.0], 2.0).expect("a should build"),
        PanelSpec::new("b", [0.0, 0.0, 1.0], 3.0).expect("b should build"),
    ])
    .expect("array should build");
    let source = TelemetryAttitudeSource::from_samples(
        vec![0.0, 10.0],
        vec![QUAT_IDENTITY, QUAT_IDENTITY],
        0.0,
    )
    .expect("telemetry source should build");
    let pointing = PointingSource::TrueAttitude(Arc::new(source));

    let sc_pos = [7000.0, 0.0, 0.0];
    let coincident = SolarSampleGeometry {
        sc_pos_i_km: sc_pos,
        sc_vel_i_km_s: [0.0, 7.5, 0.0],
        sun_pos_i_km: sc_pos, // sun coincident with the spacecraft
        occulting_body_pos_i_km: BODY_POS,
        occulting_body_radius_km: EARTH_RADIUS_KM,
        sun_radius_km: SUN_RADIUS_KM,
    };
    let mut nan_pos = geometry_at(sc_pos);
    nan_pos.sc_pos_i_km[1] = f64::NAN;

    for (label, geometry) in [("coincident sun", coincident), ("NaN position", nan_pos)] {
        for model in [EclipseModel::Cylindrical, EclipseModel::Conical] {
            let out = evaluate_array_illumination(&panels, &pointing, model, 0.0, &geometry)
                .expect("degenerate geometry must return Ok, never Err");
            assert_eq!(
                out.sun_range_km,
                f64::INFINITY,
                "{label}: the zeroed sample carries an infinite sun range"
            );
            assert_eq!(
                out.shadow_fraction, 0.0,
                "{label}: the zeroed sample carries zero shadow fraction"
            );
            assert_eq!(
                out.incidence,
                vec![0.0, 0.0],
                "{label}: the zeroed sample carries zero incidence per panel"
            );
            assert_eq!(
                out.effective_area_m2, 0.0,
                "{label}: the zeroed sample carries zero effective area"
            );
        }
    }

    // Downstream inverse-square irradiance at the infinite range is
    // exactly 0.0 W/m^2 — zero power, no NaN.
    assert_eq!(
        solar_irradiance_w_m2(f64::INFINITY),
        0.0,
        "the infinite-range irradiance must be exactly 0.0"
    );
}

/// (7) FROZEN no-silent-fallback rule: a mock attitude source erroring
/// strictly INSIDE its time bounds makes `evaluate_array_illumination`
/// return `Err` — the error propagates through the panel loop and fails
/// the whole sample loudly.
#[test]
fn p4_attitude_error_fails_sample_loudly() {
    let panels = single_panel_array(2.0);
    let pointing = PointingSource::TrueAttitude(Arc::new(FailingAttitudeSource));

    // Epoch 50.0 is strictly inside the mock's declared (0.0, 100.0).
    let err = evaluate_array_illumination(
        &panels,
        &pointing,
        EclipseModel::Cylindrical,
        50.0,
        &geometry_at(FULL_SUN),
    )
    .expect_err("an in-bounds attitude error must fail the whole sample");
    assert!(
        err.to_string().contains("deliberate failure"),
        "the propagated error must be the source's own error, got: {err}"
    );
}

/// (8) Determinism: two identical calls on a non-trivial fixture (true
/// attitude, slerped interior epoch, conical penumbra geometry,
/// multiple distinct panels) produce field-by-field bit-identical
/// results — `to_bits` on every f64 including each incidence entry.
#[test]
fn p4_evaluator_determinism_bit_identical() {
    let epoch_et_s = 1.0e8;
    let q0 = QUAT_IDENTITY;
    let q1 = quat_from_axis_angle([0.0, 1.0, 0.0], 0.3).expect("q1 should build");
    let source = TelemetryAttitudeSource::from_samples(vec![0.0, 10.0], vec![q0, q1], epoch_et_s)
        .expect("telemetry source should build");
    let pointing = PointingSource::TrueAttitude(Arc::new(source));

    let panels = PanelArraySpec::new(vec![
        PanelSpec::new("px", [1.0, 0.0, 0.0], 2.0).expect("px should build"),
        PanelSpec::new("diag", [FRAC_1_SQRT_2, 0.0, FRAC_1_SQRT_2], 3.5).expect("diag builds"),
    ])
    .expect("array should build");

    // Conical penumbra geometry with a skewed velocity: every output
    // field is non-trivial.
    let geometry = SolarSampleGeometry {
        sc_pos_i_km: PEN_INNER,
        sc_vel_i_km_s: [0.1, 7.4, 0.3],
        sun_pos_i_km: SUN_POS,
        occulting_body_pos_i_km: BODY_POS,
        occulting_body_radius_km: EARTH_RADIUS_KM,
        sun_radius_km: SUN_RADIUS_KM,
    };
    // Interior epoch: exercises the slerp path, not the node hit.
    let query_et_s = epoch_et_s + 5.0;

    let evaluate = || {
        evaluate_array_illumination(
            &panels,
            &pointing,
            EclipseModel::Conical,
            query_et_s,
            &geometry,
        )
        .expect("the determinism fixture must evaluate")
    };
    let first = evaluate();
    let second = evaluate();

    // Non-trivial: penumbra fraction and distinct nonzero incidences.
    assert!(
        first.shadow_fraction > 0.0 && first.shadow_fraction < 1.0,
        "fixture must sit in the penumbra, got {}",
        first.shadow_fraction
    );
    assert!(
        first.incidence.iter().all(|&inc| inc > 0.0),
        "fixture incidences must be non-trivial, got {:?}",
        first.incidence
    );

    assert_eq!(
        first.sun_range_km.to_bits(),
        second.sun_range_km.to_bits(),
        "sun_range_km must replay bit-identically"
    );
    assert_eq!(
        first.shadow_fraction.to_bits(),
        second.shadow_fraction.to_bits(),
        "shadow_fraction must replay bit-identically"
    );
    assert_eq!(first.incidence.len(), second.incidence.len());
    for (i, (a, b)) in first.incidence.iter().zip(&second.incidence).enumerate() {
        assert_eq!(
            a.to_bits(),
            b.to_bits(),
            "incidence[{i}] must replay bit-identically"
        );
    }
    assert_eq!(
        first.effective_area_m2.to_bits(),
        second.effective_area_m2.to_bits(),
        "effective_area_m2 must replay bit-identically"
    );
}

/// (9) A multi-panel array combined with EITHER analytic pointing
/// fallback is a LOUD validation `Err`: the analytic variants return
/// one shared single-effective-normal incidence for every panel, so
/// summing `area * incidence` over multiple panels would over-collect
/// power by up to the panel count (e.g. six lit cubesat faces, or two
/// opposed wings both at full incidence — physically impossible for a
/// rigid body). Single-panel analytic and multi-panel true-attitude
/// combinations both stay `Ok`.
#[test]
fn p4_multi_panel_analytic_pointing_rejected() {
    // Two OPPOSED wings: a rigid body can never illuminate both at
    // once, yet a shared analytic incidence would sum both areas.
    let opposed_wings = PanelArraySpec::new(vec![
        PanelSpec::new("plus_y", [0.0, 1.0, 0.0], 3.0).expect("plus_y should build"),
        PanelSpec::new("minus_y", [0.0, -1.0, 0.0], 3.0).expect("minus_y should build"),
    ])
    .expect("array should build");
    let geometry = geometry_at(FULL_SUN);

    let analytic_sources = [
        PointingSource::AnalyticSunTracking,
        PointingSource::AnalyticBodyFixedLvlh {
            normal_lvlh: [1.0, 0.0, 0.0],
        },
    ];
    for pointing in &analytic_sources {
        let err = evaluate_array_illumination(
            &opposed_wings,
            pointing,
            EclipseModel::Cylindrical,
            0.0,
            &geometry,
        )
        .expect_err("a multi-panel array with an analytic pointing source must be rejected");
        let msg = err.to_string();
        assert!(
            msg.contains("multi-panel") && msg.contains("attitude"),
            "the rejection must name the multi-panel-needs-attitude rule, got: {msg}"
        );
    }

    // Single-panel analytic stays Ok (the legacy C7 fallback contract).
    for pointing in &analytic_sources {
        let out = evaluate_array_illumination(
            &single_panel_array(3.0),
            pointing,
            EclipseModel::Cylindrical,
            0.0,
            &geometry,
        )
        .expect("a single-panel array with an analytic pointing source must stay Ok");
        assert_eq!(out.incidence.len(), 1);
    }

    // Multi-panel TrueAttitude stays Ok: per-panel normals are honored,
    // and the opposed wings can never BOTH be lit — with identity
    // attitude and the sun on +x, both y-facing wings see exactly 0.0.
    let source = TelemetryAttitudeSource::from_samples(
        vec![0.0, 10.0],
        vec![QUAT_IDENTITY, QUAT_IDENTITY],
        0.0,
    )
    .expect("telemetry source should build");
    let pointing = PointingSource::TrueAttitude(Arc::new(source));
    let out = evaluate_array_illumination(
        &opposed_wings,
        &pointing,
        EclipseModel::Cylindrical,
        0.0,
        &geometry,
    )
    .expect("a multi-panel array with a true attitude source must stay Ok");
    assert_eq!(
        out.effective_area_m2, 0.0,
        "identity attitude, sun on +x: neither y-facing wing collects"
    );
}

/// Test-local counting attitude source: always returns the identity
/// quaternion and counts how many times it is queried.
#[derive(Debug)]
struct CountingAttitudeSource {
    calls: AtomicUsize,
}

impl AttitudeSource for CountingAttitudeSource {
    fn attitude_at(&self, _epoch_et_s: f64) -> LeibnizResult<Quat> {
        self.calls.fetch_add(1, Ordering::SeqCst);
        Ok(QUAT_IDENTITY)
    }

    fn time_bounds(&self) -> (f64, f64) {
        (0.0, 100.0)
    }
}

/// (10) One attitude interpolation per SAMPLE, not per panel: the
/// evaluator resolves a `TrueAttitude` source exactly once for a
/// three-panel array (the P6 march hot path must not multiply the
/// per-sample attitude cost by the panel count), and the zeroed-sample
/// path (degenerate translational geometry) never queries the source
/// at all.
#[test]
fn p4_attitude_resolved_once_per_sample() {
    let source = Arc::new(CountingAttitudeSource {
        calls: AtomicUsize::new(0),
    });
    let pointing = PointingSource::TrueAttitude(source.clone());

    let panels = PanelArraySpec::new(vec![
        PanelSpec::new("px", [1.0, 0.0, 0.0], 2.0).expect("px should build"),
        PanelSpec::new("py", [0.0, 1.0, 0.0], 3.0).expect("py should build"),
        PanelSpec::new("pz", [0.0, 0.0, 1.0], 4.0).expect("pz should build"),
    ])
    .expect("array should build");

    let out = evaluate_array_illumination(
        &panels,
        &pointing,
        EclipseModel::Cylindrical,
        50.0,
        &geometry_at(FULL_SUN),
    )
    .expect("the three-panel sample must evaluate");
    assert_eq!(out.incidence.len(), 3, "one incidence entry per panel");
    assert_eq!(
        source.calls.load(Ordering::SeqCst),
        1,
        "a three-panel sample must query the attitude source exactly once"
    );

    // The zeroed-sample path returns before any attitude query.
    let mut degenerate = geometry_at(FULL_SUN);
    degenerate.sun_pos_i_km = degenerate.sc_pos_i_km; // coincident sun
    evaluate_array_illumination(
        &panels,
        &pointing,
        EclipseModel::Cylindrical,
        50.0,
        &degenerate,
    )
    .expect("the degenerate sample must return Ok (zeroed)");
    assert_eq!(
        source.calls.load(Ordering::SeqCst),
        1,
        "the zeroed-sample path must not query the attitude source"
    );
}
