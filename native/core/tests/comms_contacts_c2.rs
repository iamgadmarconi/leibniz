//! C2 RF-feasible contact-window public-API integration tests.
//!
//! OWNER: c2-docs-validation-integration. This file compiles as a separate
//! crate: only `pub` items of native-core are reachable, so it guards the
//! re-export wiring of the C2 packages (`LinkClosureConstraint`, the
//! `ContactService` family, the modem-home Doppler placeholder) and their
//! composition with the unchanged access engine (`compute_access`,
//! `RangeConstraint`, `OcclusionConstraint`, the pub `StateProvider`
//! trait).
//!
//! FROZEN conventions under test: `margin_db = achieved - required`; the
//! access switching function is `g = closure_threshold_db - margin_db`
//! with `g < 0` = access (a link closes iff
//! `margin_db >= closure_threshold_db`); Doppler
//! `f_rx = f_tx * (1 - range_rate/c)` with positive range rate = opening;
//! time is TDB `et` seconds past J2000 everywhere; the contact search and
//! series are fully deterministic (bit-identical replay is a test
//! invariant).
//!
//! The analytic two-body tests are pure geometry against closed forms: a
//! `CircularOrbitProvider` (exact circular equatorial states) versus a
//! `FixedStateProvider`, with a `NullSpice` backend proving the link
//! constraint never touches SPICE. The service-level tests define a local
//! identity-`sxform` `SpiceBackend` mock so ECEF equals J2000 and the
//! flyby geometry has closed-form oracles.

use std::f64::consts::TAU;

use native_core::{
    analysis::{
        access::{
            AccessConfig, AccessConstraint, AccessPass, OcclusionConstraint, RangeConstraint,
            StateProvider, compute_access,
        },
        coverage::GroundStationSpec,
    },
    comms::{
        ContactRequest, ContactResult, ContactSamplePoint, ContactService, GainPattern,
        GroundTerminalSpec, LinkBudget, LinkBudgetRequest, LinkClosureConstraint, LinkDirection,
        link::budget::{LinkSample, fspl_db},
    },
    dynamics::{
        dynamics::context::{StateLayout, UnitSystem},
        trajectory::{Trajectory, TrajectoryMetadata},
    },
    environment::{
        bodies::BodyRegistry,
        frames::{Frame, FrameAxes, FrameOrigin, InertialAxes},
        rf::RfPropagationConfig,
        spice::{SpiceBackend, SpiceCapabilities, SpiceCapability},
    },
    mission::{
        comms::{
            AntennaSpec, CommsSubsystem, Polarization, ReceiverNoise, ReceiverSpec, TransmitterSpec,
        },
        scenario::BodyRegistryKey,
    },
    runtime::{context::Context, errors::LeibnizResult},
};

// ---------------------------------------------------------------------------
// SpiceBackend stubs
// ---------------------------------------------------------------------------

/// SPICE stub whose every frame/ephemeris query is unreachable: proves the
/// analytic two-body tests (link-closure + range constraints, exact
/// providers) never touch SPICE.
struct NullSpice;

impl SpiceBackend for NullSpice {
    fn load_kernels(&self) -> LeibnizResult<()> {
        Ok(())
    }
    fn validate_body_fixed_frame(&self, _body_name: &str) -> LeibnizResult<String> {
        unimplemented!()
    }
    fn pxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
        unimplemented!()
    }
    fn sxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
        unimplemented!()
    }
    fn spkezr(
        &self,
        _target: &str,
        _et: f64,
        _frame: &str,
        _abcorr: &str,
        _observer: &str,
    ) -> LeibnizResult<[f64; 6]> {
        unimplemented!()
    }
}

/// Identity 3x3 rotation for the pxform mock.
fn identity3() -> [[f64; 3]; 3] {
    let mut m = [[0.0; 3]; 3];
    for (i, row) in m.iter_mut().enumerate() {
        row[i] = 1.0;
    }
    m
}

/// Identity 6x6 state transform for the sxform mock.
fn identity6() -> [[f64; 6]; 6] {
    let mut m = [[0.0; 6]; 6];
    for (i, row) in m.iter_mut().enumerate() {
        row[i] = 1.0;
    }
    m
}

/// SPICE stub whose body-fixed rotation is the identity, so ECEF equals
/// J2000, the rotation rate is zero, and every geometric quantity has a
/// closed-form oracle. `spkezr` stays unreachable (earth-to-earth frame
/// hops never translate).
struct IdentitySpice;

impl SpiceBackend for IdentitySpice {
    fn capabilities(&self) -> SpiceCapabilities {
        SpiceCapabilities::only(SpiceCapability::FrameTransforms)
    }

    fn load_kernels(&self) -> LeibnizResult<()> {
        Ok(())
    }
    fn validate_body_fixed_frame(&self, _body_name: &str) -> LeibnizResult<String> {
        Ok("IAU_EARTH".to_string())
    }
    fn pxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
        Ok(identity3())
    }
    fn sxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
        Ok(identity6())
    }
    fn spkezr(
        &self,
        _target: &str,
        _et: f64,
        _frame: &str,
        _abcorr: &str,
        _observer: &str,
    ) -> LeibnizResult<[f64; 6]> {
        unimplemented!()
    }
}

// ---------------------------------------------------------------------------
// StateProvider fixtures (the trait is pub: local impls compile out-of-crate)
// ---------------------------------------------------------------------------

/// Constant-state provider (a fixed inertial point), valid for all time.
struct FixedStateProvider {
    state: [f64; 6],
}

impl FixedStateProvider {
    /// Fixed point at `[x_km, 0, 0]` with zero velocity.
    fn on_x_axis(x_km: f64) -> Self {
        Self {
            state: [x_km, 0.0, 0.0, 0.0, 0.0, 0.0],
        }
    }
}

impl StateProvider for FixedStateProvider {
    fn state_at(&self, _epoch_et: f64, _ctx: &Context<'_>) -> LeibnizResult<[f64; 6]> {
        Ok(self.state)
    }
    fn frame(&self) -> Frame {
        Frame::body_j2000("earth")
    }
    fn time_bounds(&self) -> (f64, f64) {
        (f64::NEG_INFINITY, f64::INFINITY)
    }
}

/// EXACT two-body circular equatorial orbit: position
/// `a*[cos(n t), sin(n t), 0]` km, velocity `a*n*[-sin(n t), cos(n t), 0]`
/// km/s with `n = sqrt(mu / a^3)`, valid for all time.
struct CircularOrbitProvider {
    a_km: f64,
    n_rad_s: f64,
}

impl CircularOrbitProvider {
    fn new(mu_km3_s2: f64, a_km: f64) -> Self {
        Self {
            a_km,
            n_rad_s: (mu_km3_s2 / (a_km * a_km * a_km)).sqrt(),
        }
    }
}

impl StateProvider for CircularOrbitProvider {
    fn state_at(&self, epoch_et: f64, _ctx: &Context<'_>) -> LeibnizResult<[f64; 6]> {
        let angle = self.n_rad_s * epoch_et;
        let (a, n) = (self.a_km, self.n_rad_s);
        Ok([
            a * angle.cos(),
            a * angle.sin(),
            0.0,
            a * n * (-angle.sin()),
            a * n * angle.cos(),
            0.0,
        ])
    }
    fn frame(&self) -> Frame {
        Frame::body_j2000("earth")
    }
    fn time_bounds(&self) -> (f64, f64) {
        (f64::NEG_INFINITY, f64::INFINITY)
    }
}

// ---------------------------------------------------------------------------
// Analytic two-body fixture: isotropic budget + closed-form windows
// ---------------------------------------------------------------------------

/// Gravitational parameter, km^3/s^2 (WGS-84 value pinned by the plan).
const MU_KM3_S2: f64 = 398600.4418;

/// Circular orbit radius, km.
const A_KM: f64 = 7000.0;

/// Fixed inertial target point radius, km (Earth's equatorial radius, so
/// the point sits exactly on the registry Earth sphere).
const R_FIXED_KM: f64 = 6378.137;

/// X-band carrier of the isotropic budget, Hz.
const FREQUENCY_HZ: f64 = 8.425e9;

/// Isotropic-antenna budget (pure range dependence): 20 W, zero line
/// losses, both ends isotropic RHCP, 200 K system noise temperature,
/// 1 Mbit/s, required Eb/N0 0 dB. Under IdealPointing the margin depends
/// on range ONLY through `fspl_db`, so `margin_db + fspl_db` is constant.
fn isotropic_budget() -> LinkBudget {
    LinkBudget::new(
        FREQUENCY_HZ,
        20.0, // tx power, W
        0.0,  // tx line loss, dB
        GainPattern::Isotropic,
        Polarization::Rhcp,
        GainPattern::Isotropic,
        Polarization::Rhcp,
        ReceiverNoise::SystemNoiseTemperature { temp_k: 200.0 },
        0.0,   // rx line loss, dB
        1.0e6, // bit rate, bit/s
        0.0,   // required Eb/N0, dB
    )
    .expect("isotropic budget builds")
}

/// Closure threshold making the link close EXACTLY when the range is at
/// most `r_star_km`, by construction: `M0 = margin_db + fspl_db` of one
/// evaluated breakdown (constant in range under IdealPointing), then
/// `T = M0 - fspl_db(r_star, f)` — so `margin(r) >= T` iff
/// `fspl_db(r, f) <= fspl_db(r_star, f)` iff `r <= r_star`.
fn closure_threshold_for(budget: &LinkBudget, r_star_km: f64) -> f64 {
    let sample = LinkSample::ideal_free_space(1000.0).expect("valid free-space sample");
    let probe = budget
        .evaluate(&sample)
        .expect("valid isotropic budget evaluation");
    let m0 = probe.margin_db + probe.fspl_db;
    m0 - fspl_db(r_star_km, budget.frequency_hz()).expect("valid closure path loss")
}

/// Link-closure constraint whose closure range is exactly `r_star_km`.
fn link_constraint(r_star_km: f64) -> LinkClosureConstraint {
    let budget = isotropic_budget();
    let threshold_db = closure_threshold_for(&budget, r_star_km);
    LinkClosureConstraint::new(budget, threshold_db).expect("link constraint builds")
}

/// Mean motion `n = sqrt(mu / a^3)`, rad/s — same f64 expression as the
/// provider, so the closed forms and the sampled geometry share `n`.
fn mean_motion_rad_s() -> f64 {
    (MU_KM3_S2 / (A_KM * A_KM * A_KM)).sqrt()
}

/// Orbit period `P = 2*pi/n`, seconds.
fn period_s() -> f64 {
    TAU / mean_motion_rad_s()
}

/// Half-angle of the closure window: `range^2(t) = a^2 + R^2 -
/// 2 a R cos(n t)`, so closure (`range <= r_star`) holds iff `cos(n t)`
/// is at least `c_star = (a^2 + R^2 - r_star^2) / (2 a R)`.
fn theta_star_rad(r_star_km: f64, target_radius_km: f64) -> f64 {
    let c_star = (A_KM * A_KM + target_radius_km * target_radius_km - r_star_km * r_star_km)
        / (2.0 * A_KM * target_radius_km);
    c_star.acos()
}

/// Closed-form interior window for revolution `k`:
/// `[k P - theta_star/n, k P + theta_star/n]`.
fn expected_window(k: usize, r_star_km: f64, target_radius_km: f64) -> (f64, f64) {
    let n = mean_motion_rad_s();
    let half_width_s = theta_star_rad(r_star_km, target_radius_km) / n;
    let center_s = k as f64 * period_s();
    (center_s - half_width_s, center_s + half_width_s)
}

/// The shared analytic search span `(P/2, P/2 + 2P)`: covers the k = 1 and
/// k = 2 passes with both edges interior.
fn analytic_span() -> (f64, f64) {
    let p = period_s();
    (0.5 * p, 0.5 * p + 2.0 * p)
}

/// Access tuning shared by the analytic tests: Brent tolerance 1e-8 s so
/// the refined crossings resolve far below the 1e-6 s assertions.
fn tight_config() -> AccessConfig {
    AccessConfig {
        brent_tol_s: 1e-8,
        ..AccessConfig::default()
    }
}

/// Sum of window durations, seconds.
fn total_duration_s(windows: &[AccessPass]) -> f64 {
    windows.iter().map(|w| w.duration_s()).sum()
}

/// Every `inner` window must lie inside SOME `outer` window (edges within
/// `tol_s`).
fn assert_contained(inner: &[AccessPass], outer: &[AccessPass], tol_s: f64, label: &str) {
    for window in inner {
        assert!(
            outer.iter().any(|o| {
                window.start_epoch_et() >= o.start_epoch_et() - tol_s
                    && window.end_epoch_et() <= o.end_epoch_et() + tol_s
            }),
            "{label}: window [{}, {}] is not contained in any outer window",
            window.start_epoch_et(),
            window.end_epoch_et()
        );
    }
}

/// Window edges must match the closed forms pairwise within `tol_s`.
fn assert_edges_match(windows: &[AccessPass], expected: &[(f64, f64)], tol_s: f64, label: &str) {
    assert_eq!(
        windows.len(),
        expected.len(),
        "{label}: got {} windows, expected {}",
        windows.len(),
        expected.len()
    );
    for (i, (window, (start, end))) in windows.iter().zip(expected.iter()).enumerate() {
        assert!(
            (window.start_epoch_et() - start).abs() <= tol_s,
            "{label}: window {i} start {} vs expected {start}",
            window.start_epoch_et()
        );
        assert!(
            (window.end_epoch_et() - end).abs() <= tol_s,
            "{label}: window {i} end {} vs expected {end}",
            window.end_epoch_et()
        );
    }
}

// ---------------------------------------------------------------------------
// Analytic two-body tests (NullSpice: the constraints never call SPICE)
// ---------------------------------------------------------------------------

/// MILESTONE KEY TEST: the link-closure crossing epochs from the public
/// `compute_access` + `LinkClosureConstraint` surface land on the
/// closed-form two-body window edges within 1e-6 s.
///
/// Construction: the isotropic budget closes exactly at range 2000 km by
/// the `T = M0 - fspl_db(2000, f)` threshold identity; the circular-orbit
/// versus fixed-point geometry gives `range^2(t) = a^2 + R^2 -
/// 2 a R cos(n t)`, so the interior windows are `[k P - theta*/n,
/// k P + theta*/n]` with `theta* = acos((a^2 + R^2 - r*^2)/(2 a R))`.
/// The span `(P/2, P/2 + 2P)` contains exactly the k = 1 and k = 2
/// passes. NullSpice proves the whole search never touches SPICE.
#[test]
fn margin_crossing_epochs_match_analytic_two_body() {
    let spice = NullSpice;
    let bodies = BodyRegistry::new();
    let ctx = Context::new(&spice, &bodies);

    let orbit = CircularOrbitProvider::new(MU_KM3_S2, A_KM);
    let fixed = FixedStateProvider::on_x_axis(R_FIXED_KM);
    let link = link_constraint(2000.0);
    let constraints: [&dyn AccessConstraint; 1] = [&link];

    let windows = compute_access(
        &orbit,
        &fixed,
        &constraints,
        analytic_span(),
        60.0,
        &tight_config(),
        &ctx,
    )
    .expect("access computes");

    let expected = [
        expected_window(1, 2000.0, R_FIXED_KM),
        expected_window(2, 2000.0, R_FIXED_KM),
    ];
    assert_edges_match(&windows, &expected, 1e-6, "link-closure two-body");
}

/// MILESTONE KEY TEST (public API): ANDing `LinkClosureConstraint` with
/// the existing `RangeConstraint` through `compute_access` can only ever
/// SHRINK the windows.
///
/// Case A (range binds): link closure at 2000 km AND range 1500 km equals
/// the range-only windows within 1e-6 s. Case B (link binds): link
/// closure at 2000 km AND range 3000 km equals the link-only windows
/// within 1e-6 s. Then a five-threshold sweep (closure ranges 1200 to
/// 2800 km against a fixed 2000 km range constraint) asserts the AND
/// window set is always contained in EACH single-constraint window set
/// (containment within 1e-6 s) and the AND total duration never exceeds
/// the minimum single-constraint total.
#[test]
fn composite_and_only_shrinks() {
    let spice = NullSpice;
    let bodies = BodyRegistry::new();
    let ctx = Context::new(&spice, &bodies);

    let orbit = CircularOrbitProvider::new(MU_KM3_S2, A_KM);
    let fixed = FixedStateProvider::on_x_axis(R_FIXED_KM);
    let span = analytic_span();
    let config = tight_config();

    let windows_for = |constraints: &[&dyn AccessConstraint]| -> Vec<AccessPass> {
        compute_access(&orbit, &fixed, constraints, span, 60.0, &config, &ctx)
            .expect("access computes")
    };

    // Case A: the range constraint binds (1500 km inside the 2000 km
    // closure range) — AND equals range-only within 1e-6 s.
    {
        let link = link_constraint(2000.0);
        let range = RangeConstraint::new(1500.0).expect("test range constraint should be valid");
        let and_windows = windows_for(&[&link, &range]);
        let range_only = windows_for(&[&range]);
        assert!(!range_only.is_empty());
        let expected: Vec<(f64, f64)> = range_only
            .iter()
            .map(|w| (w.start_epoch_et(), w.end_epoch_et()))
            .collect();
        assert_edges_match(&and_windows, &expected, 1e-6, "case A (range binds)");
    }

    // Case B: the link constraint binds (2000 km closure inside the
    // 3000 km range limit) — AND equals link-only within 1e-6 s.
    {
        let link = link_constraint(2000.0);
        let range = RangeConstraint::new(3000.0).expect("test range constraint should be valid");
        let and_windows = windows_for(&[&link, &range]);
        let link_only = windows_for(&[&link]);
        assert!(!link_only.is_empty());
        let expected: Vec<(f64, f64)> = link_only
            .iter()
            .map(|w| (w.start_epoch_et(), w.end_epoch_et()))
            .collect();
        assert_edges_match(&and_windows, &expected, 1e-6, "case B (link binds)");
    }

    // Five-threshold sweep against a fixed 2000 km range constraint:
    // containment in BOTH single-constraint window sets, and the AND
    // total never exceeds the minimum single-constraint total.
    let range = RangeConstraint::new(2000.0).expect("test range constraint should be valid");
    let range_only = windows_for(&[&range]);
    assert!(!range_only.is_empty());
    for r_star_km in [1200.0, 1600.0, 2000.0, 2400.0, 2800.0] {
        let link = link_constraint(r_star_km);
        let and_windows = windows_for(&[&link, &range]);
        let link_only = windows_for(&[&link]);
        assert!(
            !and_windows.is_empty(),
            "closure range {r_star_km} km: the sweep must be non-vacuous"
        );
        let label = format!("sweep r* = {r_star_km} km");
        assert_contained(&and_windows, &link_only, 1e-6, &label);
        assert_contained(&and_windows, &range_only, 1e-6, &label);
        let and_total = total_duration_s(&and_windows);
        let min_single = total_duration_s(&link_only).min(total_duration_s(&range_only));
        assert!(
            and_total <= min_single + 1e-6,
            "{label}: AND total {and_total} s exceeds the minimum single-constraint \
             total {min_single} s"
        );
    }
}

/// Gap-closure cross-check at core level: `OcclusionConstraint` composes
/// with `LinkClosureConstraint` under AND semantics, truncating each pass
/// where the observer-target segment dips below the Earth limb.
///
/// The fixed point lies exactly on the registry Earth radius. The occultation
/// test applies to the open observer-target segment, so the surface contact is
/// clear above the local limb, tangent at the limb, and blocked below it. The
/// exact circular orbit and isotropic link keep the complete fixture analytic.
/// The
/// 5000 km closure range makes the link window half-angle (0.751 rad)
/// wider than the closed-form grazing half-angle
/// `theta_h = acos(R/a) + acos(R/r_t)`, so Earth blocks both
/// shoulders of every pass: the AND windows are strictly contained in the
/// link-only windows, land on the `k P +- theta_h/n` closed forms within
/// 1e-6 s at fine, reference, and coarse sample steps, and total strictly less
/// duration.
#[test]
fn surface_endpoint_occlusion_composes_with_link_and_is_sample_step_stable() {
    let spice = IdentitySpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = Context::new(&spice, &bodies);

    // The closed forms below hardcode the registry Earth radius; anchor it.
    let earth_radius_km = bodies.get("earth").expect("registry has earth").radius_km;
    assert_eq!(earth_radius_km, 6378.137);

    let target_radius_km = earth_radius_km;
    let orbit = CircularOrbitProvider::new(MU_KM3_S2, A_KM);
    let fixed = FixedStateProvider::on_x_axis(target_radius_km);
    let link = link_constraint(5000.0);
    let occlusion = OcclusionConstraint::new(
        &[BodyRegistryKey::new("earth").expect("earth body id")],
        Frame::body_j2000("earth"),
        0.0,
    )
    .expect("occlusion constraint builds");

    let span = analytic_span();
    let config = tight_config();
    let and_windows = compute_access(
        &orbit,
        &fixed,
        &[&link, &occlusion],
        span,
        60.0,
        &config,
        &ctx,
    )
    .expect("link AND occlusion access computes");
    let link_constraints: [&dyn AccessConstraint; 1] = [&link];
    let link_only = compute_access(&orbit, &fixed, &link_constraints, span, 60.0, &config, &ctx)
        .expect("link-only access computes");

    // Closed forms: link-only windows at half-angle theta*(5000 km);
    // occlusion truncates to the grazing half-angle theta_h.
    let expected_link = [
        expected_window(1, 5000.0, target_radius_km),
        expected_window(2, 5000.0, target_radius_km),
    ];
    assert_edges_match(&link_only, &expected_link, 1e-6, "link-only");

    let n = mean_motion_rad_s();
    let theta_h_rad = (earth_radius_km / A_KM).acos() + (earth_radius_km / target_radius_km).acos();
    let half_width_s = theta_h_rad / n;
    let expected_and: Vec<(f64, f64)> = [1.0, 2.0]
        .iter()
        .map(|k| {
            let center_s = k * period_s();
            (center_s - half_width_s, center_s + half_width_s)
        })
        .collect();
    assert_edges_match(&and_windows, &expected_and, 1e-6, "link AND occlusion");
    for sample_step_s in [15.0, 180.0] {
        let windows = compute_access(
            &orbit,
            &fixed,
            &[&link, &occlusion],
            span,
            sample_step_s,
            &config,
            &ctx,
        )
        .expect("surface-endpoint occlusion access computes across sample steps");
        assert_edges_match(
            &windows,
            &expected_and,
            1e-6,
            &format!("link AND occlusion at {sample_step_s} s"),
        );
    }

    // Containment plus strictly smaller total duration (Earth blocks part
    // of each pass; the shrink is ~74 s per shoulder, far above the 1e-6 s
    // refinement tolerance).
    assert_contained(&and_windows, &link_only, 1e-6, "link AND occlusion");
    let and_total = total_duration_s(&and_windows);
    let link_total = total_duration_s(&link_only);
    assert!(
        and_total < link_total,
        "occlusion must strictly shrink the link-only windows: AND total {and_total} s, \
         link-only total {link_total} s"
    );
}

// ---------------------------------------------------------------------------
// ContactService fixtures: ground terminal + spacecraft chain + linear flyby
// ---------------------------------------------------------------------------

/// Downlink carrier frequency, Hz (spacecraft transmitter).
const SC_FREQUENCY_HZ: f64 = 8.425e9;

/// Flyby geometry: `y(t) = FLYBY_Y0 + FLYBY_VY * t` km with the spacecraft
/// x pinned `FLYBY_ALT_KM` above the station under the identity rotation.
const FLYBY_Y0_KM: f64 = -3000.0;
const FLYBY_VY_KM_S: f64 = 5.0;
const FLYBY_ALT_KM: f64 = 1000.0;

fn gaussian(peak_gain_dbi: f64, half_power_beamwidth_rad: f64) -> GainPattern {
    GainPattern::Gaussian {
        peak_gain_dbi,
        half_power_beamwidth_rad,
    }
}

/// Ground terminal at (0, 0) with a 30 deg elevation mask: 60 dBi Gaussian
/// dish, 100 K temperature-path receiver, zero rx line loss.
fn ground_terminal() -> GroundTerminalSpec {
    let station = GroundStationSpec::new("gs", 0.0, 0.0, 0.0, 30.0, "earth", R_FIXED_KM)
        .expect("test ground station should be valid");
    GroundTerminalSpec::new(station)
        .with_antennas(vec![
            AntennaSpec::new(
                "dish",
                [0.0, 0.0, 0.0],
                [0.0, 0.0, 1.0],
                [1.0, 0.0, 0.0],
                gaussian(60.0, 0.01),
                Polarization::Rhcp,
            )
            .expect("ground antenna builds"),
        ])
        .expect("antennas validate")
        .with_receivers(vec![
            ReceiverSpec::new(
                "gs-rx",
                "dish",
                ReceiverNoise::SystemNoiseTemperature { temp_k: 100.0 },
                0.0,
            )
            .expect("ground receiver builds"),
        ])
        .expect("receivers validate")
}

/// Spacecraft transmit chain: 40 dBi Gaussian HGA, X-band 20 W with 1.5 dB
/// line loss.
fn spacecraft_subsystem() -> CommsSubsystem {
    CommsSubsystem::new()
        .with_antennas(vec![
            AntennaSpec::new(
                "hga",
                [0.0, 0.0, 1.0],
                [0.0, 0.0, 1.0],
                [1.0, 0.0, 0.0],
                gaussian(40.0, 0.02),
                Polarization::Rhcp,
            )
            .expect("spacecraft antenna builds"),
        ])
        .expect("antennas validate")
        .with_transmitters(vec![
            TransmitterSpec::new("sc-tx", SC_FREQUENCY_HZ, 20.0, 1.5, "hga")
                .expect("spacecraft transmitter builds"),
        ])
        .expect("transmitters validate")
}

/// Straight-line flyby over [0, 1200] s with a knot every 60 s: position
/// `[7378.137, y0 + vy*t, 0]` km, velocity `[0, vy, 0]` km/s (linear
/// resampling reproduces the linear path exactly). Under the identity
/// rotation the station ECEF is `[6378.137, 0, 0]`, so
/// `range = sqrt(1000^2 + y^2)` and `range_rate = y*vy/range`.
fn flyby_trajectory() -> Trajectory {
    let times: Vec<f64> = (0..=20).map(|i| 60.0 * f64::from(i)).collect();
    let mut states = Vec::with_capacity(times.len() * 6);
    for &t in &times {
        states.extend_from_slice(&[
            // 1000.0 is an exact multiple of the f64 ulp at this magnitude,
            // so this sum is 6378.137 + 1000 km with NO extra rounding.
            R_FIXED_KM + FLYBY_ALT_KM,
            FLYBY_Y0_KM + FLYBY_VY_KM_S * t,
            0.0,
            0.0,
            FLYBY_VY_KM_S,
            0.0,
        ]);
    }
    let frame = Frame {
        origin: FrameOrigin::CentralBody("earth".into()),
        axes: FrameAxes::Inertial(InertialAxes::J2000),
    };
    let meta = TrajectoryMetadata {
        epoch_et: Some(0.0),
        state_layout: StateLayout::Translational6,
        accepted_steps: times.len(),
        rejected_steps: 0,
    };
    Trajectory::new(
        times,
        states,
        6,
        frame,
        UnitSystem::DimensionalKm,
        meta,
        None,
    )
    .expect("flyby trajectory builds")
}

/// The budget the service resolves for this downlink, rebuilt from the
/// same public chain parameters (`LinkBudget::from_ends` delegates to
/// `new`, so the margin function is identical).
fn flyby_budget() -> LinkBudget {
    LinkBudget::new(
        SC_FREQUENCY_HZ,
        20.0, // spacecraft tx power, W
        1.5,  // spacecraft tx line loss, dB
        gaussian(40.0, 0.02),
        Polarization::Rhcp,
        gaussian(60.0, 0.01),
        Polarization::Rhcp,
        ReceiverNoise::SystemNoiseTemperature { temp_k: 100.0 },
        0.0,   // ground rx line loss, dB
        2.0e6, // bit rate, bit/s
        4.4,   // required Eb/N0, dB
    )
    .expect("flyby budget builds")
}

/// Threshold making the flyby link close exactly at ranges up to 1500 km:
/// strictly binding inside the 30 deg elevation window (whose edge range
/// is 2000 km), so BOTH constraints shape the contact windows.
fn flyby_closure_threshold_db() -> f64 {
    let sample = LinkSample::ideal_free_space(1500.0).expect("valid free-space sample");
    flyby_budget()
        .evaluate(&sample)
        .expect("valid flyby budget evaluation")
        .margin_db
}

/// Full contact request for the flyby downlink pass.
fn flyby_contact_request() -> ContactRequest {
    ContactRequest {
        link: LinkBudgetRequest {
            trajectory: flyby_trajectory(),
            terminal: ground_terminal(),
            spacecraft_comms: spacecraft_subsystem(),
            direction: LinkDirection::Downlink,
            transmitter: "sc-tx".to_string(),
            receiver: "gs-rx".to_string(),
            bit_rate_bps: 2.0e6,
            required_ebn0_db: 4.4,
            time_span: (0.0, 1200.0),
            sample_step_s: 60.0,
            rf_propagation: RfPropagationConfig::FreeSpaceOnly,
            central_mu_km3_s2: 0.0,
            modem: None,
        },
        closure_threshold_db: flyby_closure_threshold_db(),
        access_config: AccessConfig::default(),
        attitude: None,
    }
}

/// Run the flyby contact search with a fresh identity-rotation context.
fn compute_flyby_contacts() -> ContactResult {
    let spice = IdentitySpice;
    let bodies = BodyRegistry::new();
    let ctx = Context::new(&spice, &bodies);
    ContactService::compute(flyby_contact_request(), &[], ctx).expect("contact compute succeeds")
}

// ---------------------------------------------------------------------------
// ContactService tests (public API, identity rotation)
// ---------------------------------------------------------------------------

/// End-to-end through the PUBLIC `ContactService::compute` re-export: the
/// flyby downlink yields at least one window; every series sample inside a
/// window clears both gates (`margin_db >= closure_threshold_db`,
/// elevation at least the 30 deg mask); windows carry `target_id` equal to
/// the station id and a populated `max_elevation_rad`.
#[test]
fn contact_service_public_api_end_to_end() {
    let threshold_db = flyby_closure_threshold_db();
    let mask_rad = 30.0_f64.to_radians();
    let result = compute_flyby_contacts();

    assert!(
        !result.windows.is_empty(),
        "the flyby pass must produce at least one contact window"
    );
    assert_eq!(result.series.len(), 21, "60 s grid over [0, 1200] s");

    let mut samples_inside = 0usize;
    for window in &result.windows {
        assert_eq!(
            window.target_id(),
            Some("gs"),
            "windows carry the station id"
        );
        assert!(
            window.max_elevation_rad().is_some(),
            "windows carry a populated max_elevation_rad"
        );
        for sample in result
            .series
            .iter()
            .filter(|s| s.t_et_s >= window.start_epoch_et() && s.t_et_s <= window.end_epoch_et())
        {
            samples_inside += 1;
            assert!(
                sample.margin_db >= threshold_db,
                "sample at {} s inside a window: margin {} dB below the closure \
                 threshold {threshold_db} dB",
                sample.t_et_s,
                sample.margin_db
            );
            assert!(
                sample.elevation_rad >= mask_rad,
                "sample at {} s inside a window: elevation {} rad below the mask {mask_rad} rad",
                sample.t_et_s,
                sample.elevation_rad
            );
            assert!(
                sample.above_min_elevation,
                "sample at {} s inside a window must carry the above-mask flag",
                sample.t_et_s
            );
        }
    }
    assert!(
        samples_inside > 0,
        "the in-window assertions must be non-vacuous"
    );
    // The flag is self-describing on every row: it equals the mask rule
    // exactly, and the flyby's below-mask shoulders exercise `false`.
    assert!(
        result.series.iter().any(|s| !s.above_min_elevation),
        "the flyby shoulders must produce below-mask samples"
    );
    for sample in &result.series {
        assert_eq!(
            sample.above_min_elevation,
            sample.elevation_rad >= mask_rad,
            "sample at {} s: above_min_elevation must equal the mask rule",
            sample.t_et_s
        );
    }
}

/// FROZEN Doppler sign and value on the flyby series: `doppler_hz` is
/// positive while the range rate is negative (approaching) and negative
/// while it is positive (receding); every sample matches the raw
/// first-order form `-(f * range_rate_km_s * 1000.0 / 299792458.0)` within
/// 1e-12 relative (exactly 0.0 at zero range rate).
#[test]
fn doppler_column_sign_and_value() {
    let result = compute_flyby_contacts();
    assert_eq!(result.series.len(), 21);

    let mut saw_approaching = false;
    let mut saw_receding = false;
    for sample in &result.series {
        let ContactSamplePoint {
            t_et_s,
            range_rate_km_s,
            doppler_hz,
            ..
        } = *sample;

        // FROZEN sign: f_rx = f_tx * (1 - range_rate/c), positive range
        // rate = opening.
        if range_rate_km_s < 0.0 {
            saw_approaching = true;
            assert!(
                doppler_hz > 0.0,
                "sample at {t_et_s} s: approaching (range rate {range_rate_km_s} km/s) \
                 must give a positive shift, got {doppler_hz} Hz"
            );
        } else if range_rate_km_s > 0.0 {
            saw_receding = true;
            assert!(
                doppler_hz < 0.0,
                "sample at {t_et_s} s: receding (range rate {range_rate_km_s} km/s) \
                 must give a negative shift, got {doppler_hz} Hz"
            );
        }

        // Raw-f64 recompute of the first-order closed form.
        let expected_hz = -(SC_FREQUENCY_HZ * range_rate_km_s * 1000.0 / 299_792_458.0);
        if expected_hz == 0.0 {
            assert_eq!(
                doppler_hz, 0.0,
                "sample at {t_et_s} s: zero range rate must give exactly 0.0 Hz"
            );
        } else {
            let rel = ((doppler_hz - expected_hz) / expected_hz).abs();
            assert!(
                rel <= 1e-12,
                "sample at {t_et_s} s: doppler {doppler_hz} Hz vs raw {expected_hz} Hz, \
                 relative error {rel}"
            );
        }
    }
    assert!(
        saw_approaching && saw_receding,
        "the flyby must sweep both signs"
    );
}

/// All seven f64 columns of one series sample, as bits.
fn sample_bits(sample: &ContactSamplePoint) -> [u64; 7] {
    [
        sample.t_et_s,
        sample.azimuth_rad,
        sample.elevation_rad,
        sample.range_km,
        sample.range_rate_km_s,
        sample.doppler_hz,
        sample.margin_db,
    ]
    .map(f64::to_bits)
}

/// Determinism invariant through the public API: two identical
/// `ContactService` runs produce `to_bits`-identical windows and series
/// (tolerance 0 on every f64 field).
#[test]
fn bit_identical_replay() {
    let first = compute_flyby_contacts();
    let second = compute_flyby_contacts();

    assert_eq!(first.series.len(), second.series.len());
    assert!(!first.series.is_empty());
    for (i, (a, b)) in first.series.iter().zip(second.series.iter()).enumerate() {
        assert_eq!(sample_bits(a), sample_bits(b), "series sample {i} differs");
    }

    assert_eq!(first.windows.len(), second.windows.len());
    assert!(!first.windows.is_empty());
    for (i, (a, b)) in first.windows.iter().zip(second.windows.iter()).enumerate() {
        assert_eq!(
            a.start_epoch_et().to_bits(),
            b.start_epoch_et().to_bits(),
            "window {i} start"
        );
        assert_eq!(
            a.end_epoch_et().to_bits(),
            b.end_epoch_et().to_bits(),
            "window {i} end"
        );
        assert_eq!(
            a.duration_s().to_bits(),
            b.duration_s().to_bits(),
            "window {i} duration"
        );
        assert_eq!(
            a.tca_epoch_et().map(f64::to_bits),
            b.tca_epoch_et().map(f64::to_bits),
            "window {i} tca epoch"
        );
        assert_eq!(
            a.tca_range_km().map(f64::to_bits),
            b.tca_range_km().map(f64::to_bits),
            "window {i} tca range"
        );
        assert_eq!(
            a.max_elevation_rad().map(f64::to_bits),
            b.max_elevation_rad().map(f64::to_bits),
            "window {i} max elevation"
        );
        assert_eq!(a.observer_id(), b.observer_id(), "window {i} observer id");
        assert_eq!(a.target_id(), b.target_id(), "window {i} target id");
    }
}
