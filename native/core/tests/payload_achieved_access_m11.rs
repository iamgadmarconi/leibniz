//! M11 milestone key tests for the achieved-vs-geometric access assessment
//! (`analysis::adcs::compute_achieved_access`).
//!
//! Geometry harness: circular equatorial orbit `r(t) = R [cos(n t + phi0),
//! sin(n t + phi0), 0]` with `R = 7000` km, `mu = 398600.4418` km^3/s^2,
//! `n = sqrt(mu / R^3)`, `phi0 = -pi/2` so the overhead pass over the fixed
//! target `P = [p, 0, 0]` km (`p = 6378`) falls mid-span of `(0, T/2)`.
//!
//! Closed-form window-edge oracle: the in-plane nadir-to-target angle
//! `theta(t)` satisfies `cos theta = (R - p c) / sqrt(R^2 + p^2 - 2 R p c)`
//! with `c = cos(n t + phi0)`; setting `theta = gamma` gives the quadratic
//! `p^2 c^2 - 2 R p (1 - K) c + R^2 (1 - K) - K p^2 = 0` with
//! `K = cos^2 gamma`; the root in [-1, 1] closest to 1 yields the half-width
//! `t* = acos(c) / n` around the overhead time `t_over = (pi/2)/n`.
//!
//! FROZEN conventions: scalar-first Hamilton quaternions, body-to-inertial;
//! km/km/s translational, rad rotational.

use native_core::{
    analysis::{
        access::AccessConfig,
        adcs::{
            AdcsTelemetryView, FixedTargetProvider, ReferenceOrbitProvider, compute_achieved_access,
        },
    },
    dynamics::attitude::ReferenceOrbit,
    environment::{bodies::BodyRegistry, frames::Frame, spice::SpiceBackend},
    math::numerics::quaternion::{Quat, quat_from_axis_angle, quat_from_dcm, quat_mul},
    mission::{
        fov::FovGeometry,
        spacecraft::{PayloadSpec, PointingRequirement},
    },
    runtime::{context::Context, errors::LeibnizResult},
};

// ---------------------------------------------------------------------------
// Harness constants
// ---------------------------------------------------------------------------

const MU_KM3_S2: f64 = 398600.4418;
const R_KM: f64 = 7000.0;
const P_KM: f64 = 6378.0;
const PHI0_RAD: f64 = -std::f64::consts::FRAC_PI_2;
const GAMMA_RAD: f64 = 0.35;
const SAMPLE_STEP_S: f64 = 30.0;

fn mean_motion_rad_s() -> f64 {
    (MU_KM3_S2 / (R_KM * R_KM * R_KM)).sqrt()
}

fn orbital_period_s() -> f64 {
    2.0 * std::f64::consts::PI / mean_motion_rad_s()
}

// ---------------------------------------------------------------------------
// Mock SPICE context (the body-frame FOV constraint never consults SPICE).
// ---------------------------------------------------------------------------

struct NullSpice;

impl SpiceBackend for NullSpice {
    fn load_kernels(&self) -> LeibnizResult<()> {
        Ok(())
    }
    fn validate_body_fixed_frame(&self, _: &str) -> LeibnizResult<String> {
        unimplemented!()
    }
    fn pxform(&self, _: &str, _: &str, _: f64) -> LeibnizResult<[[f64; 3]; 3]> {
        unimplemented!()
    }
    fn sxform(&self, _: &str, _: &str, _: f64) -> LeibnizResult<[[f64; 6]; 6]> {
        unimplemented!()
    }
    fn spkezr(&self, _: &str, _: f64, _: &str, _: &str, _: &str) -> LeibnizResult<[f64; 6]> {
        unimplemented!()
    }
}

// ---------------------------------------------------------------------------
// Attitude fixtures (public quaternion API only; rsw_basis_from_rv is not
// public, so the nadir attitude is built from an explicit DCM).
// ---------------------------------------------------------------------------

/// Exact nadir body-to-inertial attitude at time `t`: DCM `C_BI` columns are
/// `b1 = -r_hat(t)` (the boresight image), `b2 = [0, 0, 1]` (orbit normal),
/// `b3 = b1 x b2`.
fn q_nadir(t: f64) -> Quat {
    let a = mean_motion_rad_s() * t + PHI0_RAD;
    let (sin_a, cos_a) = a.sin_cos();
    let b1 = [-cos_a, -sin_a, 0.0];
    let b2 = [0.0, 0.0, 1.0];
    // b3 = b1 x b2 with b2 = z_hat.
    let b3 = [b1[1], -b1[0], 0.0];
    let c_bi = [
        [b1[0], b2[0], b3[0]],
        [b1[1], b2[1], b3[1]],
        [b1[2], b2[2], b3[2]],
    ];
    quat_from_dcm(c_bi).expect("nadir DCM must be orthonormal and proper")
}

/// Synthetic telemetry on a uniform 1 s grid covering one orbital period,
/// with per-sample true/commanded attitude channels supplied by closures.
///
/// The recorded body rate matches the `q_nadir` history kinematically: the
/// nadir frame rotates about inertial z at `+n`, and inertial z is BODY Y
/// (`b2` in `q_nadir`), so `omega_b = [0, n, 0]` (`q_dot = 0.5 q ⊗ omega`).
fn telemetry(q_true: impl Fn(f64) -> Quat, q_ref: impl Fn(f64) -> Quat) -> AdcsTelemetryView {
    let n = mean_motion_rad_s();
    let n_samples = orbital_period_s().ceil() as usize + 1;
    let times_s: Vec<f64> = (0..n_samples).map(|i| i as f64).collect();
    AdcsTelemetryView {
        q_true_bi: times_s.iter().map(|&t| q_true(t)).collect(),
        q_ref_bi: times_s.iter().map(|&t| q_ref(t)).collect(),
        omega_true_b_rad_s: vec![[0.0, n, 0.0]; n_samples],
        times_s,
        ..Default::default()
    }
}

fn payload() -> PayloadSpec {
    PayloadSpec::new("camera")
        .expect("payload builds")
        .with_boresight([1.0, 0.0, 0.0])
        .expect("boresight is unit")
        .with_fov(FovGeometry::Circular {
            half_angle_rad: GAMMA_RAD,
        })
        .expect("fov is valid")
}

fn observer() -> ReferenceOrbitProvider {
    let n = mean_motion_rad_s();
    let (sin_phi0, cos_phi0) = PHI0_RAD.sin_cos();
    let r0 = [R_KM * cos_phi0, R_KM * sin_phi0, 0.0];
    let v0 = [-R_KM * n * sin_phi0, R_KM * n * cos_phi0, 0.0];
    ReferenceOrbitProvider::new(
        ReferenceOrbit::Kepler {
            mu_km3_s2: MU_KM3_S2,
            r0_km: r0,
            v0_km_s: v0,
        },
        0.0,
        Frame::body_j2000("earth"),
    )
    .expect("reference orbit provider builds")
}

fn target() -> FixedTargetProvider {
    FixedTargetProvider::new([P_KM, 0.0, 0.0, 0.0, 0.0, 0.0], Frame::body_j2000("earth"))
        .expect("target provider builds")
}

fn access_config() -> AccessConfig {
    AccessConfig {
        brent_tol_s: 1e-6,
        ..Default::default()
    }
}

// ---------------------------------------------------------------------------
// Fixture self-check: the recorded body rate must be kinematically
// consistent with the q_nadir attitude history (q_dot = 0.5 q ⊗ omega).
// ---------------------------------------------------------------------------

/// For the constant-rate single-axis nadir law, the exact step relation is
/// `q(t + dt) = q(t) ⊗ exp_quat(omega_b * dt)` with `omega_b` constant in the
/// body frame — so the recorded rate channel can be checked sample-to-sample
/// against the quaternion channel with zero discretization error.
#[test]
fn telemetry_fixture_body_rate_is_kinematically_consistent_with_q_nadir() {
    let view = telemetry(q_nadir, q_nadir);
    let last = view.times_s.len() - 2;
    for i in [0usize, 100, 1000, last] {
        let dt = view.times_s[i + 1] - view.times_s[i];
        let q0 = view.q_true_bi[i];
        let q1 = view.q_true_bi[i + 1];
        let omega = view.omega_true_b_rad_s[i];
        let rate = (omega[0] * omega[0] + omega[1] * omega[1] + omega[2] * omega[2]).sqrt();
        assert!(rate > 0.0, "fixture rate must be nonzero");
        let axis = [omega[0] / rate, omega[1] / rate, omega[2] / rate];
        let step = quat_from_axis_angle(axis, rate * dt).expect("step quaternion builds");
        let q_pred = quat_mul(q0, step);
        // Compare up to the global quaternion sign (q and -q are the same
        // rotation; quat_from_dcm may pick either branch).
        let mut direct = 0.0f64;
        let mut flipped = 0.0f64;
        for c in 0..4 {
            direct += (q_pred[c] - q1[c]) * (q_pred[c] - q1[c]);
            flipped += (q_pred[c] + q1[c]) * (q_pred[c] + q1[c]);
        }
        let err = direct.sqrt().min(flipped.sqrt());
        assert!(
            err <= 1e-9,
            "sample {i}: recorded omega {omega:?} is kinematically inconsistent \
             with the q_nadir history (quaternion step error {err})",
        );
    }
}

// ---------------------------------------------------------------------------
// Closed-form oracle
// ---------------------------------------------------------------------------

/// Half-width `t*` (seconds) of the access window around the overhead time,
/// for an effective circular half-angle `gamma_eff`.
///
/// Solves `p^2 c^2 - 2 R p (1 - K) c + R^2 (1 - K) - K p^2 = 0` with
/// `K = cos^2 gamma_eff`, takes the root in [-1, 1] closest to 1, and maps
/// `c = cos(n t*)` to `t* = acos(c) / n`.
fn oracle_half_width_s(gamma_eff_rad: f64) -> f64 {
    let k = gamma_eff_rad.cos().powi(2);
    let a2 = P_KM * P_KM;
    let a1 = -2.0 * R_KM * P_KM * (1.0 - k);
    let a0 = R_KM * R_KM * (1.0 - k) - k * P_KM * P_KM;
    let disc = a1 * a1 - 4.0 * a2 * a0;
    assert!(disc > 0.0, "oracle quadratic must have real roots");
    let sqrt_disc = disc.sqrt();
    let c_plus = (-a1 + sqrt_disc) / (2.0 * a2);
    let c_minus = (-a1 - sqrt_disc) / (2.0 * a2);
    let mut best = f64::NAN;
    let mut best_gap = f64::INFINITY;
    for c in [c_plus, c_minus] {
        if (-1.0..=1.0).contains(&c) {
            let gap = (1.0 - c).abs();
            if gap < best_gap {
                best_gap = gap;
                best = c;
            }
        }
    }
    assert!(best.is_finite(), "oracle must find a root in [-1, 1]");
    best.acos() / mean_motion_rad_s()
}

/// Oracle window edges `(start_s, end_s)` around the overhead time for an
/// effective half-angle.
fn oracle_edges_s(gamma_eff_rad: f64) -> (f64, f64) {
    let t_over = -PHI0_RAD / mean_motion_rad_s();
    let half = oracle_half_width_s(gamma_eff_rad);
    (t_over - half, t_over + half)
}

// ---------------------------------------------------------------------------
// KEY TEST 1: milestone equivalence — identical true/commanded channels make
// the achieved tier equal the geometric tier, and both match the closed form.
// ---------------------------------------------------------------------------

#[test]
fn identical_channels_make_achieved_equal_geometric_and_match_the_oracle() {
    let spice = NullSpice;
    let bodies = BodyRegistry::new();
    let ctx = Context::new(&spice, &bodies);

    let view = telemetry(q_nadir, q_nadir);
    let time_span = (0.0, orbital_period_s() / 2.0);

    let report = compute_achieved_access(
        &observer(),
        &target(),
        &payload(),
        &view,
        0.0,
        time_span,
        SAMPLE_STEP_S,
        &[],
        &access_config(),
        &ctx,
    )
    .expect("assessment must run");

    // Exactly one overhead pass in the half-period span, in both tiers.
    assert_eq!(report.geometric.len(), 1, "geometric window count");
    assert_eq!(report.achieved.len(), 1, "achieved window count");

    // Identical channel arrays give identical g evaluations, so the two
    // tiers agree to root-finder noise (1e-9 s).
    for (g, a) in report.geometric.iter().zip(report.achieved.iter()) {
        assert!(
            (g.start_epoch_et() - a.start_epoch_et()).abs() <= 1e-9,
            "start mismatch: geometric {} vs achieved {}",
            g.start_epoch_et(),
            a.start_epoch_et(),
        );
        assert!(
            (g.end_epoch_et() - a.end_epoch_et()).abs() <= 1e-9,
            "end mismatch: geometric {} vs achieved {}",
            g.end_epoch_et(),
            a.end_epoch_et(),
        );
    }

    // Geometric edges match the closed-form quadratic oracle within 1e-3 s.
    let (start_oracle, end_oracle) = oracle_edges_s(GAMMA_RAD);
    let window = &report.geometric[0];
    assert!(
        (window.start_epoch_et() - start_oracle).abs() <= 1e-3,
        "geometric start {} vs oracle {start_oracle}",
        window.start_epoch_et(),
    );
    assert!(
        (window.end_epoch_et() - end_oracle).abs() <= 1e-3,
        "geometric end {} vs oracle {end_oracle}",
        window.end_epoch_et(),
    );

    // Nothing lost, perfect efficiency.
    assert!(report.lost_intervals_et.is_empty(), "no lost intervals");
    assert_eq!(report.lost_duration_s, 0.0, "lost duration is exactly zero");
    let efficiency = report.efficiency.expect("geometric duration is nonzero");
    assert!(
        (efficiency - 1.0).abs() <= 1e-12,
        "efficiency {efficiency} must be 1 within 1e-12",
    );

    // No pointing requirement declared: no within-budget tier.
    assert!(report.within_budget.is_none());
}

// ---------------------------------------------------------------------------
// KEY TEST 2: milestone 5-degree off-pointing — a constant out-of-plane
// boresight tilt shrinks the achieved in-plane half-width to
// delta = acos(cos gamma / cos beta).
// ---------------------------------------------------------------------------

#[test]
fn five_degree_off_pointing_shrinks_the_achieved_window_per_the_oracle() {
    let spice = NullSpice;
    let bodies = BodyRegistry::new();
    let ctx = Context::new(&spice, &bodies);

    // 5 degrees in rad.
    let beta = 0.087_266_462_599_716_47_f64;
    let q_tilt = quat_from_axis_angle([0.0, 0.0, 1.0], beta).expect("tilt quaternion builds");
    // True attitude: nadir followed by a constant OUT-OF-PLANE tilt (body
    // axis 3 maps to the in-plane transverse direction, so the boresight
    // image becomes cos(beta) * (-r_hat) + sin(beta) * z_hat).
    let q_true = move |t: f64| quat_mul(q_nadir(t), q_tilt);

    let view = telemetry(q_true, q_nadir);
    let time_span = (0.0, orbital_period_s() / 2.0);

    // Declare a pointing accuracy budget alpha for the within-budget tier.
    let alpha = 0.05;
    let payload = payload()
        .with_pointing(PointingRequirement::new(alpha).expect("pointing requirement builds"))
        .expect("payload with pointing builds");

    let report = compute_achieved_access(
        &observer(),
        &target(),
        &payload,
        &view,
        0.0,
        time_span,
        SAMPLE_STEP_S,
        &[],
        &access_config(),
        &ctx,
    )
    .expect("assessment must run");

    assert_eq!(report.geometric.len(), 1, "geometric window count");
    assert_eq!(report.achieved.len(), 1, "achieved window count");

    // Geometric edges still match the gamma oracle.
    let (g_start, g_end) = oracle_edges_s(GAMMA_RAD);
    let geometric = &report.geometric[0];
    assert!(
        (geometric.start_epoch_et() - g_start).abs() <= 1e-3,
        "geometric start {} vs oracle {g_start}",
        geometric.start_epoch_et(),
    );
    assert!(
        (geometric.end_epoch_et() - g_end).abs() <= 1e-3,
        "geometric end {} vs oracle {g_end}",
        geometric.end_epoch_et(),
    );

    // Achieved edges match the oracle with gamma replaced by
    // delta = acos(cos gamma / cos beta) < gamma.
    let delta = (GAMMA_RAD.cos() / beta.cos()).acos();
    assert!(delta < GAMMA_RAD, "the tilt must shrink the half-angle");
    let (a_start, a_end) = oracle_edges_s(delta);
    let achieved = &report.achieved[0];
    assert!(
        (achieved.start_epoch_et() - a_start).abs() <= 1e-3,
        "achieved start {} vs oracle {a_start}",
        achieved.start_epoch_et(),
    );
    assert!(
        (achieved.end_epoch_et() - a_end).abs() <= 1e-3,
        "achieved end {} vs oracle {a_end}",
        achieved.end_epoch_et(),
    );

    // Achieved total duration is strictly below geometric.
    let geometric_total: f64 = report
        .geometric
        .iter()
        .map(|w| w.end_epoch_et() - w.start_epoch_et())
        .sum();
    let achieved_total: f64 = report
        .achieved
        .iter()
        .map(|w| w.end_epoch_et() - w.start_epoch_et())
        .sum();
    assert!(
        achieved_total < geometric_total,
        "achieved {achieved_total} s must be strictly below geometric {geometric_total} s",
    );

    // Efficiency matches the closed-form ratio t*(delta) / t*(gamma).
    let efficiency = report.efficiency.expect("geometric duration is nonzero");
    assert!(
        (efficiency - achieved_total / geometric_total).abs() <= 1e-12,
        "efficiency must be the achieved/geometric ratio",
    );
    let oracle_ratio = oracle_half_width_s(delta) / oracle_half_width_s(GAMMA_RAD);
    assert!(
        ((efficiency - oracle_ratio) / oracle_ratio).abs() <= 1e-4,
        "efficiency {efficiency} vs closed-form ratio {oracle_ratio}",
    );

    // Lost duration matches 2 * (t*(gamma) - t*(delta)).
    let lost_oracle = 2.0 * (oracle_half_width_s(GAMMA_RAD) - oracle_half_width_s(delta));
    assert!(
        (report.lost_duration_s - lost_oracle).abs() <= 2e-3,
        "lost duration {} vs oracle {lost_oracle}",
        report.lost_duration_s,
    );

    // Within-budget tier: true attitude with the FOV shrunk by alpha, so the
    // oracle half-angle becomes acos(cos(gamma - alpha) / cos(beta)).
    let within_budget = report
        .within_budget
        .as_ref()
        .expect("pointing requirement declared: within-budget tier present");
    assert_eq!(within_budget.len(), 1, "within-budget window count");
    let delta_budget = ((GAMMA_RAD - alpha).cos() / beta.cos()).acos();
    let (b_start, b_end) = oracle_edges_s(delta_budget);
    let budget = &within_budget[0];
    assert!(
        (budget.start_epoch_et() - b_start).abs() <= 1e-3,
        "within-budget start {} vs oracle {b_start}",
        budget.start_epoch_et(),
    );
    assert!(
        (budget.end_epoch_et() - b_end).abs() <= 1e-3,
        "within-budget end {} vs oracle {b_end}",
        budget.end_epoch_et(),
    );
}
