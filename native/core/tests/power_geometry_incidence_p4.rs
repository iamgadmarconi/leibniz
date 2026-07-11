//! P4 incidence single home + attitude-first pointing enum (frozen-name
//! milestone tests, cited by the P4 docs):
//!
//! 1. `p4_sun_tracking_telemetry_incidence_unity` (KEY) — synthetic
//!    sun-tracking quaternion telemetry gives incidence identically 1
//!    (1e-12), at node epochs AND slerped interior epochs.
//! 2. `p4_off_point_telemetry_incidence_cos30` (KEY) — fixed 30-degree
//!    off-point telemetry gives incidence = cos 30 deg (1e-15 on the
//!    bit-exact node-hit path, 1e-12 at the slerped midpoint).
//! 3. `p4_analytic_fallback_bit_identical_to_c7` (KEY) — the relocated
//!    `lvlh_incidence` reproduces the legacy C7 `solar_input_w` path
//!    bit-identically (`to_bits` tolerance 0) over a geometry sweep in
//!    the FROZEN factor order, including the degenerate-geometry paths;
//!    every swept incidence is ALSO checked against an INDEPENDENT
//!    test-local RSW-triad reconstruction (1e-12 absolute), so a botched
//!    relocation (swapped RSW rows, transposed rotation, dropped clamp)
//!    fails HERE — not only in the `power/energy.rs` closed-form
//!    oracles.
//! 4. `p4_attitude_error_propagates_no_silent_fallback` — an explicitly
//!    provided attitude source that errors inside its bounds, and an
//!    out-of-bounds telemetry epoch, BOTH propagate as `Err` (never a
//!    silent analytic fallback).
//! 5. `p4_attitude_first_selection` — the FROZEN attitude-first rule:
//!    telemetry wins whenever provided.
//! 6. `p4_incidence_fail_soft_non_finite` — the incidence hot paths
//!    return exactly 0.0 on any non-finite component (never panic,
//!    never NaN).

use std::{f64::consts::FRAC_PI_2, sync::Arc};

use native_core::{
    analysis::adcs::{AttitudeSource, TelemetryAttitudeSource},
    environment::eclipse::cylindrical_shadow_fraction,
    math::numerics::{
        math::{cross3, dot3, norm3, scale3, sub3},
        quaternion::{QUAT_IDENTITY, Quat, quat_from_axis_angle, quat_mul},
    },
    mission::power::{SolarArrayPointing, SolarArraySpec},
    power::{
        geometry::{IncidenceGeometry, PointingSource, attitude_incidence, lvlh_incidence},
        solar_input_w, solar_irradiance_w_m2,
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

const EARTH_RADIUS_KM: f64 = 6378.137;

/// Physical filler translational geometry — the `TrueAttitude` path
/// never reads it.
fn filler_geometry(sun_dir_i: [f64; 3]) -> IncidenceGeometry {
    IncidenceGeometry {
        sun_dir_i,
        sc_pos_rel_body_km: [7000.0, 0.0, 0.0],
        sc_vel_i_km_s: [0.0, 7.5, 0.0],
    }
}

/// Test-local mock attitude source (the C9 idiom: code against the
/// trait, not `TelemetryAttitudeSource`): errors on EVERY query, even
/// strictly inside its declared time bounds.
#[derive(Debug)]
struct MockAttitudeSource;

impl AttitudeSource for MockAttitudeSource {
    fn attitude_at(&self, epoch_et_s: f64) -> LeibnizResult<Quat> {
        Err(LeibnizError::validation(format!(
            "MockAttitudeSource::attitude_at: deliberate failure at epoch_et_s = {epoch_et_s} \
             (inside the declared bounds)",
        )))
    }

    fn time_bounds(&self) -> (f64, f64) {
        (0.0, 100.0)
    }
}

/// (1) MILESTONE KEY TEST: sun-tracking quaternion telemetry gives
/// incidence identically 1 within 1e-12, at node epochs AND at strictly
/// interior (slerped) epochs.
///
/// Construction: `q0` maps body +z onto inertial +x (the sun line);
/// each node adds an extra INERTIAL spin about the sun line itself,
/// which preserves the normal-to-sun alignment. The slerp geodesic
/// between two members of the spin coset stays inside the coset, so the
/// alignment is preserved analytically at interior epochs too.
#[test]
fn p4_sun_tracking_telemetry_incidence_unity() {
    let sun_dir_i = [1.0, 0.0, 0.0];
    let normal_b = [0.0, 0.0, 1.0];
    let epoch_et_s = 1.0e8;

    // q0: rotation about +y by +90 degrees maps body +z onto inertial +x.
    let q0 = quat_from_axis_angle([0.0, 1.0, 0.0], FRAC_PI_2).expect("q0 should build");

    let times_rel: Vec<f64> = (0..=10).map(|k| 10.0 * k as f64).collect();
    let quats: Vec<[f64; 4]> = (0..=10)
        .map(|k| {
            let theta = 0.3 * k as f64;
            let spin =
                quat_from_axis_angle([1.0, 0.0, 0.0], theta).expect("spin quat should build");
            // Extra inertial rotation ABOUT the sun line: left-multiply.
            quat_mul(spin, q0)
        })
        .collect();

    let source = TelemetryAttitudeSource::from_samples(times_rel.clone(), quats, epoch_et_s)
        .expect("telemetry source should build");
    let pointing = PointingSource::TrueAttitude(Arc::new(source));
    let geometry = filler_geometry(sun_dir_i);

    // Node epochs (bit-exact stored-quaternion path).
    for &t_rel in &times_rel {
        let inc = pointing
            .incidence(epoch_et_s + t_rel, normal_b, &geometry)
            .expect("in-bounds node incidence should evaluate");
        assert!(
            (inc - 1.0).abs() <= 1e-12,
            "node t_rel = {t_rel}: incidence {inc} must be within 1e-12 of 1.0"
        );
    }

    // Strictly interior (slerped) epochs: the geodesic stays inside the
    // spin coset, so alignment is preserved analytically.
    for t_rel in [5.0, 12.5, 97.5] {
        let inc = pointing
            .incidence(epoch_et_s + t_rel, normal_b, &geometry)
            .expect("in-bounds interior incidence should evaluate");
        assert!(
            (inc - 1.0).abs() <= 1e-12,
            "interior t_rel = {t_rel}: incidence {inc} must be within 1e-12 of 1.0"
        );
    }
}

/// (2) MILESTONE KEY TEST: constant 30-degree off-point telemetry gives
/// incidence = cos 30 deg — within 1e-15 absolute at a NODE epoch (the
/// frozen bit-exact stored-quaternion node-hit contract) and within
/// 1e-12 at the midpoint (slerp of identical unit quaternions
/// renormalizes).
#[test]
fn p4_off_point_telemetry_incidence_cos30() {
    let sun_dir_i = [1.0, 0.0, 0.0];
    let normal_b = [0.0, 0.0, 1.0];
    let epoch_et_s = 1.0e8;
    let off_point_rad = 30.0_f64.to_radians();

    // 90 + 30 degrees about +y: body +z lands 30 degrees off the sun
    // line, so incidence = cos 30 deg.
    let q = quat_from_axis_angle([0.0, 1.0, 0.0], FRAC_PI_2 + off_point_rad)
        .expect("off-point quat should build");
    let source = TelemetryAttitudeSource::from_samples(vec![0.0, 10.0], vec![q, q], epoch_et_s)
        .expect("telemetry source should build");
    let pointing = PointingSource::TrueAttitude(Arc::new(source));
    let geometry = filler_geometry(sun_dir_i);

    let expected = off_point_rad.cos();

    // Node epoch: the bit-exact stored-quaternion path.
    let at_node = pointing
        .incidence(epoch_et_s, normal_b, &geometry)
        .expect("node incidence should evaluate");
    assert!(
        (at_node - expected).abs() <= 1e-15,
        "node incidence {at_node} must be within 1e-15 of cos 30 deg = {expected}"
    );

    // Midpoint epoch: slerp of identical unit quaternions renormalizes.
    let at_mid = pointing
        .incidence(epoch_et_s + 5.0, normal_b, &geometry)
        .expect("midpoint incidence should evaluate");
    assert!(
        (at_mid - expected).abs() <= 1e-12,
        "midpoint incidence {at_mid} must be within 1e-12 of cos 30 deg = {expected}"
    );
}

/// (3) MILESTONE KEY TEST (`to_bits` tolerance 0): the relocated
/// `lvlh_incidence` reproduces the legacy C7 `solar_input_w`
/// `BodyFixedLvlh` path bit-identically over a sweep of geometries,
/// recomputing the sun direction with the EXACT energy.rs op order and
/// multiplying the FROZEN factor order strictly left-to-right:
/// `irradiance * area * efficiency * incidence * nu`. Also locks the
/// `PointingSource` analytic variants and the relocated
/// degenerate-geometry paths.
///
/// INDEPENDENT ORACLE (the actual relocation check): the plumbing
/// assertions above route through `lvlh_incidence` on BOTH sides, so
/// they alone cannot catch a botched relocation. Every swept case is
/// therefore ALSO checked against a test-local RSW-triad
/// reconstruction (`r_hat = r/|r|`, `w_hat = (r x v)/|r x v|`,
/// `s_hat = w_hat x r_hat`, LVLH-to-inertial rotation, clamped dot)
/// within 1e-12 absolute — swapped RSW rows, a transposed rotation, or
/// a dropped clamp all fail this oracle. The sweep is non-vacuous for
/// the clamp: at least one case has a strictly negative unclamped dot.
#[test]
fn p4_analytic_fallback_bit_identical_to_c7() {
    let area_m2 = 2.5;
    let cell_efficiency = 0.3;
    let body_pos = [0.0_f64; 3];
    let radius = EARTH_RADIUS_KM;

    // (sc_pos, sc_vel, sun_pos, normal_lvlh): a mix of sun-side lit and
    // anti-sun eclipsed positions, exactly-unit normals, and varied
    // velocities; sun ranges around 1.5e8 km.
    let cases: [([f64; 3], [f64; 3], [f64; 3], [f64; 3]); 13] = [
        // Sun-side lit, identity-adjacent triads, axis normals.
        (
            [7000.0, 0.0, 0.0],
            [0.0, 7.5, 0.0],
            [1.5e8, 0.0, 0.0],
            [1.0, 0.0, 0.0],
        ),
        (
            [7000.0, 0.0, 0.0],
            [0.0, 7.5, 0.0],
            [1.5e8, 0.0, 0.0],
            [0.0, 1.0, 0.0],
        ),
        (
            [7000.0, 0.0, 0.0],
            [0.0, 7.5, 0.0],
            [1.5e8, 0.0, 0.0],
            [0.0, 0.0, 1.0],
        ),
        (
            [7000.0, 0.0, 0.0],
            [0.0, 7.5, 0.0],
            [1.5e8, 0.0, 0.0],
            [0.36, 0.48, 0.8],
        ),
        // Non-identity triad: r along +y, v along -x (w = +z).
        (
            [0.0, 8192.0, 0.0],
            [-7.5, 0.0, 0.0],
            [0.0, 1.4e8, 0.0],
            [1.0, 0.0, 0.0],
        ),
        (
            [0.0, 8192.0, 0.0],
            [-7.5, 0.0, 0.0],
            [-1.5e8, 0.0, 0.0],
            [0.0, 1.0, 0.0],
        ),
        (
            [0.0, 8192.0, 0.0],
            [-7.5, 0.0, 0.0],
            [0.0, 0.0, 1.5e8],
            [0.0, 0.0, 1.0],
        ),
        // Inclined, off-axis geometry with skewed sun and velocities.
        (
            [4000.0, 4000.0, 3000.0],
            [-5.0, 5.0, 2.0],
            [1.2e8, 5.0e7, -3.0e7],
            [0.36, 0.48, 0.8],
        ),
        (
            [4000.0, 4000.0, 3000.0],
            [-5.0, 5.0, 2.0],
            [1.2e8, 5.0e7, -3.0e7],
            [0.0, 1.0, 0.0],
        ),
        (
            [-3000.0, 6000.0, 2000.0],
            [2.0, 1.0, -7.0],
            [1.6e8, -2.0e7, 4.0e7],
            [0.0, 0.0, 1.0],
        ),
        // Anti-sun eclipsed (inside the shadow cylinder): nu = 0.
        (
            [-7000.0, 0.0, 0.0],
            [0.0, 7.5, 0.0],
            [1.5e8, 0.0, 0.0],
            [1.0, 0.0, 0.0],
        ),
        (
            [-6800.0, 100.0, -200.0],
            [0.1, 7.4, 0.3],
            [1.5e8, 0.0, 0.0],
            [0.36, 0.48, 0.8],
        ),
        (
            [0.0, -7000.0, 0.0],
            [7.5, 0.0, 0.0],
            [0.0, 1.5e8, 0.0],
            [0.0, 1.0, 0.0],
        ),
    ];

    let mut lit = 0_usize;
    let mut eclipsed = 0_usize;
    let mut clamped = 0_usize;

    for (i, &(sc_pos, sc_vel, sun_pos, normal)) in cases.iter().enumerate() {
        let spec = SolarArraySpec::new(
            area_m2,
            cell_efficiency,
            SolarArrayPointing::BodyFixedLvlh {
                normal_lvlh: normal,
            },
        )
        .expect("legacy LVLH array spec should build");

        // (a) EXACT energy.rs step-b operation order.
        let sun_rel = sub3(sun_pos, sc_pos);
        let d = norm3(sun_rel);
        let sun_dir = scale3(sun_rel, 1.0 / d);
        let r_rel = sub3(sc_pos, body_pos);

        // (b) Relocated single-home incidence.
        let inc = lvlh_incidence(normal, r_rel, sc_vel, sun_dir);

        // (b') INDEPENDENT RSW-triad oracle: rebuild the frozen M4 triad
        // locally (never through `rsw_basis_from_rv`), rotate the LVLH
        // normal into the inertial frame, and clamp — a swapped row,
        // transposed rotation, or dropped clamp in the relocation fails
        // here.
        let r_hat = scale3(r_rel, 1.0 / norm3(r_rel));
        let h = cross3(r_rel, sc_vel);
        let w_hat = scale3(h, 1.0 / norm3(h));
        let s_hat = cross3(w_hat, r_hat);
        let normal_i = [
            normal[0] * r_hat[0] + normal[1] * s_hat[0] + normal[2] * w_hat[0],
            normal[0] * r_hat[1] + normal[1] * s_hat[1] + normal[2] * w_hat[1],
            normal[0] * r_hat[2] + normal[1] * s_hat[2] + normal[2] * w_hat[2],
        ];
        let unclamped = dot3(normal_i, sun_dir);
        if unclamped < 0.0 {
            clamped += 1;
        }
        let oracle_inc = f64::max(0.0, unclamped);
        assert!(
            (inc - oracle_inc).abs() <= 1e-12,
            "case {i}: lvlh_incidence {inc} must match the independent RSW-triad oracle \
             {oracle_inc} within 1e-12"
        );

        // (c) Shadow factor (the frozen v1 cylindrical model).
        let nu = cylindrical_shadow_fraction(sc_pos, sun_pos, body_pos, radius)
            .expect("fixture geometry is valid for the cylindrical home");
        if nu == 1.0 {
            lit += 1;
        } else {
            assert_eq!(nu, 0.0, "case {i}: cylindrical nu must be binary");
            eclipsed += 1;
        }

        // (d) FROZEN factor order, multiplied strictly left-to-right.
        let expected = solar_irradiance_w_m2(d) * area_m2 * cell_efficiency * inc * nu;
        let got = solar_input_w(&spec, sc_pos, sc_vel, sun_pos, body_pos, radius)
            .expect("fixture geometry is valid for the C7 helper");
        assert_eq!(
            expected.to_bits(),
            got.to_bits(),
            "case {i}: recomputed C7 path {expected} must be bit-identical to \
             solar_input_w {got}"
        );

        // The analytic PointingSource variants reproduce the same math.
        let geometry = IncidenceGeometry {
            sun_dir_i: sun_dir,
            sc_pos_rel_body_km: r_rel,
            sc_vel_i_km_s: sc_vel,
        };
        let lvlh_source = PointingSource::AnalyticBodyFixedLvlh {
            normal_lvlh: normal,
        };
        let ps_inc = lvlh_source
            .incidence(0.0, [0.0, 0.0, 1.0], &geometry)
            .expect("analytic LVLH incidence is infallible");
        assert_eq!(
            ps_inc.to_bits(),
            inc.to_bits(),
            "case {i}: PointingSource LVLH incidence must be bit-identical to lvlh_incidence"
        );
        let st_inc = PointingSource::AnalyticSunTracking
            .incidence(0.0, [0.0, 0.0, 1.0], &geometry)
            .expect("analytic sun-tracking incidence is infallible");
        assert_eq!(
            st_inc, 1.0,
            "case {i}: sun-tracking incidence is exactly 1.0"
        );
    }

    assert!(
        lit >= 1 && eclipsed >= 1,
        "the sweep must mix lit ({lit}) and eclipsed ({eclipsed}) geometries"
    );
    assert!(
        clamped >= 1,
        "the sweep must exercise the incidence clamp (at least one strictly negative \
         unclamped dot), got {clamped}"
    );

    // Degenerate geometry is a loud error under the post-audit
    // fail-fast contract of `solar_input_w` (never fabricated darkness).
    let spec = SolarArraySpec::new(
        area_m2,
        cell_efficiency,
        SolarArrayPointing::BodyFixedLvlh {
            normal_lvlh: [1.0, 0.0, 0.0],
        },
    )
    .expect("degenerate-path array spec should build");
    let pos = [7000.0, 0.0, 0.0];
    let vel = [0.0, 7.5, 0.0];
    let sun = [1.5e8, 0.0, 0.0];
    // Spacecraft at the occulting body center: degenerate radial norm.
    assert!(
        solar_input_w(&spec, pos, vel, sun, pos, radius).is_err(),
        "spacecraft at body center must reject loudly (degenerate LVLH basis)"
    );
    // Zero velocity: degenerate angular momentum.
    assert!(
        solar_input_w(&spec, pos, [0.0; 3], sun, [0.0; 3], radius).is_err(),
        "zero velocity must reject loudly (degenerate LVLH basis)"
    );
}

/// (4) FROZEN error semantics: an explicitly provided attitude source
/// that errors INSIDE its time bounds propagates its error through
/// `PointingSource::incidence` (never a silent analytic fallback), and
/// an epoch OUTSIDE a real telemetry source's bounds (beyond the 1e-6 s
/// containment tolerance) is ALSO a propagated error.
#[test]
fn p4_attitude_error_propagates_no_silent_fallback() {
    let geometry = filler_geometry([1.0, 0.0, 0.0]);
    let normal_b = [0.0, 0.0, 1.0];

    // In-bounds mock failure: 50.0 is strictly inside (0.0, 100.0).
    let mock = PointingSource::TrueAttitude(Arc::new(MockAttitudeSource));
    let err = mock
        .incidence(50.0, normal_b, &geometry)
        .expect_err("an in-bounds source error must propagate, never fall back");
    assert!(
        err.to_string().contains("deliberate failure"),
        "the propagated error must be the source's own error, got: {err}"
    );

    // Real telemetry source queried 1.0 s beyond its last node — far
    // outside the 1e-6 s containment tolerance.
    let epoch_et_s = 1.0e8;
    let q = quat_from_axis_angle([0.0, 1.0, 0.0], FRAC_PI_2).expect("quat should build");
    let source = TelemetryAttitudeSource::from_samples(vec![0.0, 10.0], vec![q, q], epoch_et_s)
        .expect("telemetry source should build");
    let telemetry = PointingSource::TrueAttitude(Arc::new(source));
    telemetry
        .incidence(epoch_et_s + 11.0, normal_b, &geometry)
        .expect_err("an out-of-bounds telemetry epoch must propagate as Err");
}

/// (5) FROZEN attitude-first selection rule: `Some(source)` yields
/// `TrueAttitude` regardless of the analytic model; `None` lowers the
/// analytic model via `from_analytic` (both variants, exhaustively).
#[test]
fn p4_attitude_first_selection() {
    let n = [0.36, 0.48, 0.8];

    // Telemetry wins whenever provided.
    let source: Arc<dyn AttitudeSource> = Arc::new(MockAttitudeSource);
    match PointingSource::attitude_first(Some(source), SolarArrayPointing::SunTracking) {
        PointingSource::TrueAttitude(_) => {}
        PointingSource::AnalyticSunTracking => {
            panic!("Some(source) must select TrueAttitude, got AnalyticSunTracking")
        }
        PointingSource::AnalyticBodyFixedLvlh { .. } => {
            panic!("Some(source) must select TrueAttitude, got AnalyticBodyFixedLvlh")
        }
    }

    // None + SunTracking lowers to the analytic sun-tracking source.
    match PointingSource::attitude_first(None, SolarArrayPointing::SunTracking) {
        PointingSource::AnalyticSunTracking => {}
        PointingSource::TrueAttitude(_) => {
            panic!("None + SunTracking must select AnalyticSunTracking, got TrueAttitude")
        }
        PointingSource::AnalyticBodyFixedLvlh { .. } => {
            panic!("None + SunTracking must select AnalyticSunTracking, got AnalyticBodyFixedLvlh")
        }
    }

    // None + BodyFixedLvlh carries the normal through exactly.
    match PointingSource::attitude_first(None, SolarArrayPointing::BodyFixedLvlh { normal_lvlh: n })
    {
        PointingSource::AnalyticBodyFixedLvlh { normal_lvlh } => {
            assert_eq!(normal_lvlh, n, "the LVLH normal must carry through exactly")
        }
        PointingSource::TrueAttitude(_) => {
            panic!("None + BodyFixedLvlh must select AnalyticBodyFixedLvlh, got TrueAttitude")
        }
        PointingSource::AnalyticSunTracking => {
            panic!(
                "None + BodyFixedLvlh must select AnalyticBodyFixedLvlh, got AnalyticSunTracking"
            )
        }
    }

    // from_analytic covers both config variants (exhaustive).
    match PointingSource::from_analytic(SolarArrayPointing::SunTracking) {
        PointingSource::AnalyticSunTracking => {}
        PointingSource::TrueAttitude(_) | PointingSource::AnalyticBodyFixedLvlh { .. } => {
            panic!("from_analytic(SunTracking) must yield AnalyticSunTracking")
        }
    }
    match PointingSource::from_analytic(SolarArrayPointing::BodyFixedLvlh { normal_lvlh: n }) {
        PointingSource::AnalyticBodyFixedLvlh { normal_lvlh } => {
            assert_eq!(normal_lvlh, n, "the LVLH normal must carry through exactly")
        }
        PointingSource::TrueAttitude(_) | PointingSource::AnalyticSunTracking => {
            panic!("from_analytic(BodyFixedLvlh) must yield AnalyticBodyFixedLvlh")
        }
    }
}

/// (6) Fail-soft hot paths: `attitude_incidence` and `lvlh_incidence`
/// return exactly 0.0 for a NaN in ANY vector component or quaternion
/// component (never panic, never NaN).
#[test]
fn p4_incidence_fail_soft_non_finite() {
    let good_normal_b = [0.0, 0.0, 1.0];
    let good_sun = [1.0, 0.0, 0.0];

    // attitude_incidence: NaN in each quaternion component.
    for i in 0..4 {
        let mut q = QUAT_IDENTITY;
        q[i] = f64::NAN;
        assert_eq!(
            attitude_incidence(q, good_normal_b, good_sun),
            0.0,
            "NaN quaternion component {i} must fail soft to exactly 0.0"
        );
    }
    // attitude_incidence: NaN in each vector component.
    for axis in 0..3 {
        let mut normal = good_normal_b;
        normal[axis] = f64::NAN;
        assert_eq!(
            attitude_incidence(QUAT_IDENTITY, normal, good_sun),
            0.0,
            "NaN normal_b component {axis} must fail soft to exactly 0.0"
        );
        let mut sun = good_sun;
        sun[axis] = f64::NAN;
        assert_eq!(
            attitude_incidence(QUAT_IDENTITY, good_normal_b, sun),
            0.0,
            "NaN sun_dir_i component {axis} must fail soft to exactly 0.0"
        );
    }

    // lvlh_incidence: NaN in each component of each of the four vectors.
    let good_normal_lvlh = [1.0, 0.0, 0.0];
    let good_pos = [7000.0, 0.0, 0.0];
    let good_vel = [0.0, 7.5, 0.0];
    for axis in 0..3 {
        let mut normal = good_normal_lvlh;
        normal[axis] = f64::NAN;
        assert_eq!(
            lvlh_incidence(normal, good_pos, good_vel, good_sun),
            0.0,
            "NaN normal_lvlh component {axis} must fail soft to exactly 0.0"
        );
        let mut pos = good_pos;
        pos[axis] = f64::NAN;
        assert_eq!(
            lvlh_incidence(good_normal_lvlh, pos, good_vel, good_sun),
            0.0,
            "NaN sc_pos_rel_body_km component {axis} must fail soft to exactly 0.0"
        );
        let mut vel = good_vel;
        vel[axis] = f64::NAN;
        assert_eq!(
            lvlh_incidence(good_normal_lvlh, good_pos, vel, good_sun),
            0.0,
            "NaN sc_vel_i_km_s component {axis} must fail soft to exactly 0.0"
        );
        let mut sun = good_sun;
        sun[axis] = f64::NAN;
        assert_eq!(
            lvlh_incidence(good_normal_lvlh, good_pos, good_vel, sun),
            0.0,
            "NaN sun_dir_i component {axis} must fail soft to exactly 0.0"
        );
    }
}
