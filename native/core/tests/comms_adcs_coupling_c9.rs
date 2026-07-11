//! C9 ADCS-coupling public-API integration tests: attitude-driven antenna
//! pointing through `ContactService` plus the achieved-vs-geometric
//! contact report.
//!
//! OWNER: c9-contacts-report. This file compiles as a separate crate:
//! only `pub` items of native-core are reachable, so it guards the
//! re-export wiring of the C9 packages (`AttitudeSource` /
//! `TelemetryAttitudeSource`, the `ContactRequest.attitude` seam and the
//! `off_boresight_rad` / `pointing_loss_db` series columns,
//! `achieved_vs_geometric`).
//!
//! FROZEN conventions under test: `margin_db = achieved - required`; the
//! access switching function is `g = closure_threshold_db - margin_db`
//! with `g < 0` = access (a link closes iff
//! `margin_db >= closure_threshold_db`); quaternions are scalar-first
//! Hamilton `[qw, qx, qy, qz]`, body-to-inertial
//! (`v_I = C_BI(q) v_B`), single home `math/numerics/quaternion.rs`; the
//! off-boresight angle is the angle in `[0, pi]` between the
//! attitude-rotated body boresight and the link line of sight; time is
//! TDB `et` seconds past J2000 everywhere; the contact search and series
//! are fully deterministic (no RNG anywhere — bit-identical replay is a
//! test invariant).
//!
//! Geometry: the C2 flyby rebuilt under an identity-`sxform` SPICE stub
//! (ECEF equals J2000), so the station line of sight
//! `[-1000, 3000 - 5t, 0]` km lies in the x-y plane at every instant and
//! a synthetic tracking attitude — the shortest rotation taking the body
//! boresight `[0, 0, 1]` onto the line of sight — has closed forms for
//! every off-point assertion.

use std::{f64::consts::PI, sync::Arc};

use native_core::{
    analysis::{
        access::AccessConfig,
        adcs::{AdcsTelemetryView, AttitudeSource, TelemetryAttitudeSource},
        comms::{PairStatus, achieved_vs_geometric},
        coverage::GroundStationSpec,
    },
    comms::{
        ContactRequest, ContactResult, ContactService, GainPattern, GroundTerminalSpec, LinkBudget,
        LinkBudgetRequest, LinkDirection,
        link::{
            budget::{LinkSample, fspl_db},
            units::SPEED_OF_LIGHT_M_S,
        },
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
    math::numerics::{
        math::{cross3, dot3, norm3, scale3, sub3},
        quaternion::{Quat, quat_from_axis_angle, quat_mul},
    },
    mission::comms::{
        AntennaSpec, CommsSubsystem, Polarization, ReceiverNoise, ReceiverSpec, TransmitterSpec,
    },
    runtime::{context::Context, errors::LeibnizResult},
};

// ---------------------------------------------------------------------------
// SpiceBackend stub
// ---------------------------------------------------------------------------

/// Identity 6x6 state transform for the sxform mock.
fn identity6() -> [[f64; 6]; 6] {
    let mut m = [[0.0; 6]; 6];
    for (i, row) in m.iter_mut().enumerate() {
        row[i] = 1.0;
    }
    m
}

/// SPICE stub whose body-fixed rotation is the identity, so ECEF equals
/// J2000, the rotation rate is zero, and the flyby geometry has
/// closed-form oracles.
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
        Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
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
// Fixtures: the C2 flyby chain with a 20-degree-HPBW spacecraft antenna
// ---------------------------------------------------------------------------

/// Ground uplink carrier, Hz (unused by the downlink under test).
const GROUND_FREQUENCY_HZ: f64 = 7.15e9;

/// Downlink carrier, Hz (spacecraft transmitter).
const SC_FREQUENCY_HZ: f64 = 8.425e9;

/// Base required Eb/N0 before the closure-range tuning shift, dB.
const REQUIRED_EBN0_DB: f64 = 4.4;

/// Spacecraft antenna: 40 dBi Gaussian peak.
const SC_PEAK_GAIN_DBI: f64 = 40.0;

/// Spacecraft-antenna half-power beamwidth, rad (20 degrees): a 5-degree
/// off-point sits well in-band (theta/HPBW = 0.25).
const SC_HPBW_RAD: f64 = 0.3490658503988659;

/// 5 degrees in radians (the constant off-point of the pattern-drop test).
const THETA_5DEG_RAD: f64 = 0.08726646259971647;

/// 3 degrees in radians (the constant off-point of the degraded pass).
const THETA_3DEG_RAD: f64 = 0.05235987755982988;

/// Flyby geometry: `y(t) = FLYBY_Y0 + FLYBY_VY * t` km with the
/// spacecraft x pinned 1000 km above the station under the identity
/// rotation.
const FLYBY_Y0_KM: f64 = -3000.0;
const FLYBY_VY_KM_S: f64 = 5.0;
const FLYBY_ALT_KM: f64 = 1000.0;
const EARTH_R_KM: f64 = 6378.137;

/// Station J2000 position under the identity rotation (lat 0, lon 0).
const STATION_POS_KM: [f64; 3] = [EARTH_R_KM, 0.0, 0.0];

/// Body-frame antenna boresight (the FROZEN antenna-frame convention).
const BORESIGHT_B: [f64; 3] = [0.0, 0.0, 1.0];

fn gaussian(peak_gain_dbi: f64, half_power_beamwidth_rad: f64) -> GainPattern {
    GainPattern::Gaussian {
        peak_gain_dbi,
        half_power_beamwidth_rad,
    }
}

/// The spacecraft transmit pattern (the pointed end of the downlink).
fn sc_pattern() -> GainPattern {
    gaussian(SC_PEAK_GAIN_DBI, SC_HPBW_RAD)
}

/// Ground terminal at (0, 0) with a 30 deg elevation mask: 60 dBi
/// Gaussian dish, 100 K temperature-path receiver (the contacts.rs C2
/// fixture).
fn ground_terminal() -> GroundTerminalSpec {
    let station = GroundStationSpec::new("gs", 0.0, 0.0, 0.0, 30.0, "earth", EARTH_R_KM)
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
        .with_transmitters(vec![
            TransmitterSpec::new("gs-tx", GROUND_FREQUENCY_HZ, 100.0, 0.0, "dish")
                .expect("ground transmitter builds"),
        ])
        .expect("transmitters validate")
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

/// Spacecraft RF chain (the contacts.rs C2 fixture BUT with the
/// 20-degree-HPBW Gaussian): X-band 20 W with 1.5 dB line loss.
fn spacecraft_subsystem() -> CommsSubsystem {
    CommsSubsystem::new()
        .with_antennas(vec![
            AntennaSpec::new(
                "hga",
                [0.0, 0.0, 1.0],
                BORESIGHT_B,
                [1.0, 0.0, 0.0],
                sc_pattern(),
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
        .with_receivers(vec![
            ReceiverSpec::new(
                "sc-rx",
                "hga",
                ReceiverNoise::SystemNoiseTemperature { temp_k: 300.0 },
                0.5,
            )
            .expect("spacecraft receiver builds"),
        ])
        .expect("receivers validate")
}

/// Straight-line flyby over [0, 1200] s with a knot every 60 s: position
/// `[7378.137, y0 + vy*t, 0]` km, velocity `[0, vy, 0]` km/s (linear
/// resampling reproduces the linear path exactly).
fn flyby_trajectory() -> Trajectory {
    let times: Vec<f64> = (0..=20).map(|i| 60.0 * f64::from(i)).collect();
    let mut states = Vec::with_capacity(times.len() * 6);
    for &t in &times {
        states.extend_from_slice(&[
            EARTH_R_KM + FLYBY_ALT_KM,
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

/// Spacecraft J2000 position at flyby time `t_s`.
fn spacecraft_position_km(t_s: f64) -> [f64; 3] {
    [
        EARTH_R_KM + FLYBY_ALT_KM,
        FLYBY_Y0_KM + FLYBY_VY_KM_S * t_s,
        0.0,
    ]
}

/// The downlink budget rebuilt from the same PUBLIC chain parameters the
/// service resolves (`LinkBudget::from_ends` delegates to `new`, so the
/// margin function is identical).
fn budget_with_required(required_ebn0_db: f64) -> LinkBudget {
    LinkBudget::new(
        SC_FREQUENCY_HZ,
        20.0, // spacecraft tx power, W
        1.5,  // spacecraft tx line loss, dB
        sc_pattern(),
        Polarization::Rhcp,
        gaussian(60.0, 0.01),
        Polarization::Rhcp,
        ReceiverNoise::SystemNoiseTemperature { temp_k: 100.0 },
        0.0,   // ground rx line loss, dB
        2.0e6, // bit rate, bit/s
        required_ebn0_db,
    )
    .expect("flyby budget builds")
}

/// `M0 = margin_db + fspl_db` of any evaluated breakdown (constant in
/// range under ideal pointing): margin >= T iff `fspl(r) <= M0 - T`.
fn m0_of(budget: &LinkBudget) -> f64 {
    let sample = LinkSample::ideal_free_space(1000.0).expect("valid free-space sample");
    let probe = budget
        .evaluate(&sample)
        .expect("valid flyby budget evaluation");
    probe.margin_db + probe.fspl_db
}

/// Required Eb/N0 tuned (exactly the contacts.rs `tuned_required_ebn0_db`
/// construction, through the PUBLIC `LinkBudget::new` + `evaluate` +
/// `fspl_db` surface) so the ideal-pointing margin is 0 dB at exactly
/// 1500 km: at closure threshold 0 dB the ideal closure range `r_star` is
/// exactly 1500.0 km, strictly inside the 30-degree elevation window
/// (edge range 2000 km), so the link gate is binding.
fn tuned_required_ebn0_db() -> f64 {
    let base = budget_with_required(REQUIRED_EBN0_DB);
    REQUIRED_EBN0_DB
        + (m0_of(&base) - fspl_db(1500.0, base.frequency_hz()).expect("valid free-space path loss"))
}

/// The tuned budget (for in-test margin recomputes).
fn tuned_budget() -> LinkBudget {
    budget_with_required(tuned_required_ebn0_db())
}

/// Full contact request for the tuned binding flyby downlink.
fn contact_request(brent_tol_s: f64, attitude: Option<Arc<dyn AttitudeSource>>) -> ContactRequest {
    ContactRequest {
        link: LinkBudgetRequest {
            trajectory: flyby_trajectory(),
            terminal: ground_terminal(),
            spacecraft_comms: spacecraft_subsystem(),
            direction: LinkDirection::Downlink,
            transmitter: "sc-tx".to_string(),
            receiver: "gs-rx".to_string(),
            bit_rate_bps: 2.0e6,
            required_ebn0_db: tuned_required_ebn0_db(),
            time_span: (0.0, 1200.0),
            sample_step_s: 60.0,
            rf_propagation: RfPropagationConfig::FreeSpaceOnly,
            central_mu_km3_s2: 0.0,
            modem: None,
        },
        closure_threshold_db: 0.0,
        access_config: AccessConfig {
            brent_tol_s,
            ..AccessConfig::default()
        },
        attitude,
    }
}

/// Run one contact search with a fresh identity-rotation context.
fn compute(request: ContactRequest) -> ContactResult {
    let spice = IdentitySpice;
    let bodies = BodyRegistry::new();
    let ctx = Context::new(&spice, &bodies);
    ContactService::compute(request, &[], ctx).expect("contact compute succeeds")
}

/// Closed-form margin-crossing epochs at closure range `r_star_km`:
/// `range(t) = sqrt(1000^2 + y(t)^2)` with `y(t) = -3000 + 5t`, so
/// `t = (3000 -+ sqrt(r_star^2 - 1e6)) / 5`.
fn crossing_epochs(r_star_km: f64) -> (f64, f64) {
    let half_chord_km = (r_star_km * r_star_km - 1.0e6).sqrt();
    (
        (3000.0 - half_chord_km) / 5.0,
        (3000.0 + half_chord_km) / 5.0,
    )
}

// ---------------------------------------------------------------------------
// Synthetic attitude fixtures
// ---------------------------------------------------------------------------

/// Perfect-tracking attitude at flyby time `t_s`: the shortest rotation
/// taking the body boresight `[0, 0, 1]` onto the station line of sight
/// `[-1000, 3000 - 5t, 0]` (z component 0, so the rotation axis
/// `unit(cross(b, los))` is well-defined at every instant), via
/// `quat_from_axis_angle(unit(cross3(b, los)), atan2(|cross|, dot))`.
fn tracking_quat(t_s: f64) -> Quat {
    let los = sub3(STATION_POS_KM, spacecraft_position_km(t_s));
    let cross = cross3(BORESIGHT_B, los);
    let axis = scale3(cross, 1.0 / norm3(cross));
    let angle = norm3(cross).atan2(dot3(BORESIGHT_B, los));
    quat_from_axis_angle(axis, angle).expect("tracking quat builds")
}

/// Telemetry-backed attitude source over `q_of_t` sampled on the 1 s grid
/// `times_s = 0..=1200` (every 60 s series sample hits a node
/// bit-exactly): `q_true_bi` from `q_of_t`, `q_ref_bi` mirrored, zero
/// rates, no wheels, anchored at `epoch_et_s = 0.0`.
fn telemetry_source(q_of_t: impl Fn(f64) -> Quat) -> Arc<dyn AttitudeSource> {
    let times_s: Vec<f64> = (0..=1200).map(f64::from).collect();
    let q_true_bi: Vec<[f64; 4]> = times_s.iter().map(|&t| q_of_t(t)).collect();
    let n = times_s.len();
    let view = AdcsTelemetryView {
        times_s,
        q_ref_bi: q_true_bi.clone(),
        q_true_bi,
        omega_true_b_rad_s: vec![[0.0; 3]; n],
        ..Default::default()
    };
    Arc::new(TelemetryAttitudeSource::new(&view, 0.0).expect("telemetry attitude source builds"))
}

/// EXACT constant off-point tracking source: the same
/// `q_off(t) = q_z(offset) * tracking_quat(t)` construction as the
/// telemetry fixtures, but evaluated analytically at EVERY queried epoch
/// (no slerp between nodes) — because the line of sight lies in the x-y
/// plane, the rotated boresight is exactly `offset_rad` off the line of
/// sight at every instant, so the margin-crossing epochs have a closed
/// form tight enough for the 1e-6 s window-edge assertions.
#[derive(Debug)]
struct OffPointTrackingSource {
    offset_rad: f64,
}

impl AttitudeSource for OffPointTrackingSource {
    fn attitude_at(&self, epoch_et_s: f64) -> LeibnizResult<Quat> {
        let q_off = quat_from_axis_angle([0.0, 0.0, 1.0], self.offset_rad)?;
        Ok(quat_mul(q_off, tracking_quat(epoch_et_s)))
    }

    fn time_bounds(&self) -> (f64, f64) {
        (0.0, 1200.0)
    }
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

/// MILESTONE KEY TEST (C9 equivalence): with perfect-tracking telemetry
/// the achieved contact windows equal the geometric (ideal-pointing)
/// windows. Both runs (brent_tol_s 1e-6) produce exactly one window whose
/// start/end epochs agree within 1e-3 s of each other AND of the
/// closed-form crossing epochs `t = (3000 -+ sqrt(1500^2 - 1e6)) / 5`,
/// and `achieved_vs_geometric` at 1e-3 s edge tolerance reports every
/// pair `Achieved` with `|efficiency - 1| <= 1e-6`.
#[test]
fn perfect_tracking_achieved_windows_equal_geometric() {
    let geometric = compute(contact_request(1e-6, None));
    let achieved = compute(contact_request(1e-6, Some(telemetry_source(tracking_quat))));

    assert_eq!(geometric.windows.len(), 1, "geometric window count");
    assert_eq!(achieved.windows.len(), 1, "achieved window count");
    let g = &geometric.windows[0];
    let a = &achieved.windows[0];

    // Pairwise agreement AND closed-form agreement, both within 1e-3 s.
    let (expected_start, expected_end) = crossing_epochs(1500.0);
    for (label, got, expected) in [
        ("geometric start", g.start_epoch_et(), expected_start),
        ("geometric end", g.end_epoch_et(), expected_end),
        ("achieved start", a.start_epoch_et(), expected_start),
        ("achieved end", a.end_epoch_et(), expected_end),
    ] {
        assert!(
            (got - expected).abs() <= 1e-3,
            "{label} {got} vs closed form {expected}"
        );
    }
    assert!(
        (a.start_epoch_et() - g.start_epoch_et()).abs() <= 1e-3,
        "start epochs {} vs {}",
        a.start_epoch_et(),
        g.start_epoch_et()
    );
    assert!(
        (a.end_epoch_et() - g.end_epoch_et()).abs() <= 1e-3,
        "end epochs {} vs {}",
        a.end_epoch_et(),
        g.end_epoch_et()
    );

    // The report agrees: every pair Achieved, efficiency 1 within 1e-6.
    let report = achieved_vs_geometric(&geometric.windows, &achieved.windows, 1e-3);
    assert_eq!(report.pairs.len(), 1);
    assert!(
        report
            .pairs
            .iter()
            .all(|pair| pair.status == PairStatus::Achieved),
        "every pair must be Achieved, got {:?}",
        report.pairs[0].status
    );
    assert!(
        (report.efficiency - 1.0).abs() <= 1e-6,
        "efficiency {} must be 1 within 1e-6",
        report.efficiency
    );
    assert!(report.unmatched_achieved.is_empty());
}

/// MILESTONE KEY TEST (C9 pattern drop): telemetry
/// `q_off(t) = quat_mul(q_z5, tracking_quat(t))` with `q_z5` a 5-degree
/// rotation about inertial +z. Because the line of sight lies in the x-y
/// plane, the rotated boresight is EXACTLY 5 degrees off at every
/// instant; the telemetry nodes (1 s grid) contain every series sample
/// (60 s grid), so `attitude_at` returns the stored quaternions
/// bit-exactly. For every sample: `off_boresight_rad` within 1e-12 of
/// 5 degrees; the margin drop (ideal-run margin minus attitude-run
/// margin) equals the Gaussian pattern rolloff at 5 degrees within
/// 1e-9 dB; `pointing_loss_db` equals `gain_dbi(0) - gain_dbi(5 deg)`
/// within 1e-9; the ideal-run columns stay `None`.
#[test]
fn constant_five_degree_offpoint_margin_drop_matches_pattern() {
    let q_z5 = quat_from_axis_angle([0.0, 0.0, 1.0], THETA_5DEG_RAD).expect("q_z5 builds");
    let source = telemetry_source(move |t| quat_mul(q_z5, tracking_quat(t)));

    let ideal = compute(contact_request(1e-6, None));
    let attitude = compute(contact_request(1e-6, Some(source)));
    assert_eq!(ideal.series.len(), 21);
    assert_eq!(attitude.series.len(), 21);

    let pattern = sc_pattern();
    let expected_rolloff_db = pattern
        .gain_dbi(0.0, SC_FREQUENCY_HZ)
        .expect("valid boresight gain evaluation")
        - pattern
            .gain_dbi(THETA_5DEG_RAD, SC_FREQUENCY_HZ)
            .expect("valid five-degree gain evaluation");
    assert!(
        (expected_rolloff_db - 0.75).abs() <= 1e-12,
        "Gaussian rolloff at theta/HPBW = 0.25 is 12 * 0.0625 = 0.75 dB, got {expected_rolloff_db}"
    );

    for (i, (ideal_sample, att_sample)) in
        ideal.series.iter().zip(attitude.series.iter()).enumerate()
    {
        // Ideal-run columns stay None.
        assert_eq!(
            ideal_sample.off_boresight_rad, None,
            "ideal sample {i} off-boresight column"
        );
        assert_eq!(
            ideal_sample.pointing_loss_db, None,
            "ideal sample {i} pointing-loss column"
        );

        // Constant 5-degree off-point at every sample (node-exact
        // telemetry, in-plane line of sight).
        let theta = att_sample
            .off_boresight_rad
            .expect("attitude runs populate off_boresight_rad");
        assert!(
            (theta - THETA_5DEG_RAD).abs() <= 1e-12,
            "sample {i}: off-boresight {theta} rad vs 5 deg = {THETA_5DEG_RAD} rad"
        );

        // Margin drop = the pattern rolloff at 5 degrees, within 1e-9 dB.
        let drop_db = ideal_sample.margin_db - att_sample.margin_db;
        assert!(
            (drop_db - expected_rolloff_db).abs() <= 1e-9,
            "sample {i}: margin drop {drop_db} dB vs pattern rolloff {expected_rolloff_db} dB"
        );

        // Pointing-loss column = gain(0) - gain(5 deg), within 1e-9 dB.
        let loss_db = att_sample
            .pointing_loss_db
            .expect("attitude runs populate pointing_loss_db");
        assert!(
            (loss_db - expected_rolloff_db).abs() <= 1e-9,
            "sample {i}: pointing loss {loss_db} dB vs pattern rolloff {expected_rolloff_db} dB"
        );
    }
}

/// MILESTONE KEY TEST (C9 report): a constant 3-degree off-point source
/// (the same `q_z * tracking_quat` construction, evaluated analytically)
/// drops the margin by the constant rolloff `L`, shifting the closure
/// range to `fspl(r_star_att) = M0 - L - T` (the FSPL closed form
/// inverted with raw f64 ops). The achieved window edges land on the
/// shifted closed-form epochs within 1e-6 s (brent_tol_s 1e-8), the
/// report pair is `Degraded`, the lost intervals are exactly the two
/// shoulder fragments (within 1e-6 s), and the efficiency equals
/// achieved_total / geometric_total within 1e-9.
#[test]
fn achieved_vs_geometric_report_on_degraded_pass() {
    let geometric = compute(contact_request(1e-8, None));
    let achieved = compute(contact_request(
        1e-8,
        Some(Arc::new(OffPointTrackingSource {
            offset_rad: THETA_3DEG_RAD,
        })),
    ));
    assert_eq!(geometric.windows.len(), 1);
    assert_eq!(achieved.windows.len(), 1);
    let g = &geometric.windows[0];
    let a = &achieved.windows[0];

    // Geometric edges: the ideal closure range is 1500 km by the tuning.
    let (geo_start, geo_end) = crossing_epochs(1500.0);
    assert!((g.start_epoch_et() - geo_start).abs() <= 1e-6);
    assert!((g.end_epoch_et() - geo_end).abs() <= 1e-6);

    // Shifted closure range: fspl(r_att) = M0 - L - T with T = 0, the
    // FSPL closed form fspl = 20*log10(4*pi*(r*1000)*f/c) inverted with
    // raw f64 ops.
    let pattern = sc_pattern();
    let l_db = pattern
        .gain_dbi(0.0, SC_FREQUENCY_HZ)
        .expect("valid boresight gain evaluation")
        - pattern
            .gain_dbi(THETA_3DEG_RAD, SC_FREQUENCY_HZ)
            .expect("valid three-degree gain evaluation");
    let fspl_att_db = m0_of(&tuned_budget()) - l_db - 0.0;
    let r_att_km = 10.0_f64.powf(fspl_att_db / 20.0) * SPEED_OF_LIGHT_M_S
        / (4.0 * PI * 1000.0 * SC_FREQUENCY_HZ);
    assert!(
        r_att_km > FLYBY_ALT_KM && r_att_km < 1500.0,
        "the shifted closure range {r_att_km} km must stay inside the pass"
    );
    let (att_start, att_end) = crossing_epochs(r_att_km);
    assert!(
        (a.start_epoch_et() - att_start).abs() <= 1e-6,
        "achieved start {} vs shifted closed form {att_start}",
        a.start_epoch_et()
    );
    assert!(
        (a.end_epoch_et() - att_end).abs() <= 1e-6,
        "achieved end {} vs shifted closed form {att_end}",
        a.end_epoch_et()
    );

    // The report: one Degraded pair, the two shoulder fragments lost.
    let report = achieved_vs_geometric(&geometric.windows, &achieved.windows, 1e-3);
    assert_eq!(report.pairs.len(), 1);
    assert_eq!(report.pairs[0].status, PairStatus::Degraded);
    assert!(report.unmatched_achieved.is_empty());
    assert_eq!(report.lost_intervals.len(), 2, "two shoulder fragments");
    let expected_shoulders = [(geo_start, att_start), (att_end, geo_end)];
    for (i, ((got_start, got_end), (want_start, want_end))) in report
        .lost_intervals
        .iter()
        .zip(expected_shoulders.iter())
        .enumerate()
    {
        assert!(
            (got_start - want_start).abs() <= 1e-6,
            "shoulder {i} start {got_start} vs {want_start}"
        );
        assert!(
            (got_end - want_end).abs() <= 1e-6,
            "shoulder {i} end {got_end} vs {want_end}"
        );
    }

    // Efficiency = achieved_total / geometric_total (recomputed from the
    // window edges: the achieved window lies inside the geometric one).
    let geo_total_s = g.end_epoch_et() - g.start_epoch_et();
    let ach_total_s = a.end_epoch_et() - a.start_epoch_et();
    assert!(
        (report.efficiency - ach_total_s / geo_total_s).abs() <= 1e-9,
        "efficiency {} vs {}",
        report.efficiency,
        ach_total_s / geo_total_s
    );
    assert!(report.efficiency < 1.0, "the pass must be degraded");
}

/// Determinism invariant (no RNG anywhere): two identical achieved runs —
/// separately built telemetry sources, separately built requests —
/// produce bit-identical window epochs and series columns (every f64 via
/// `to_bits`, including the two C9 columns).
#[test]
fn attitude_replay_bit_identical() {
    let first = compute(contact_request(1e-6, Some(telemetry_source(tracking_quat))));
    let second = compute(contact_request(1e-6, Some(telemetry_source(tracking_quat))));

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
    }

    assert_eq!(first.series.len(), second.series.len());
    assert!(!first.series.is_empty());
    for (i, (a, b)) in first.series.iter().zip(second.series.iter()).enumerate() {
        let columns = |s: &native_core::comms::ContactSamplePoint| {
            (
                [
                    s.t_et_s,
                    s.azimuth_rad,
                    s.elevation_rad,
                    s.range_km,
                    s.range_rate_km_s,
                    s.doppler_hz,
                    s.doppler_rate_hz_s,
                    s.margin_db,
                    s.atmospheric_db,
                ]
                .map(f64::to_bits),
                s.off_boresight_rad.map(f64::to_bits),
                s.pointing_loss_db.map(f64::to_bits),
            )
        };
        assert_eq!(columns(a), columns(b), "series sample {i} differs");
        // The attitude run populates both C9 columns on every sample.
        assert!(
            a.off_boresight_rad.is_some() && a.pointing_loss_db.is_some(),
            "sample {i}: attitude runs populate the C9 columns"
        );
    }
}

/// C9 regression pin (ideal pointing unchanged): the attitude-None run's
/// margins equal the `LinkBudget` `ideal_free_space` closed form
/// bit-exactly, and both new columns are `None` on every sample.
#[test]
fn ideal_pointing_regression_unchanged() {
    let budget = tuned_budget();
    let result = compute(contact_request(1e-6, None));
    assert_eq!(result.series.len(), 21);

    for (i, sample) in result.series.iter().enumerate() {
        assert_eq!(sample.off_boresight_rad, None, "sample {i} off-boresight");
        assert_eq!(sample.pointing_loss_db, None, "sample {i} pointing loss");
        let link_sample = LinkSample::ideal_free_space(sample.range_km)
            .expect("computed range must make a valid free-space sample");
        let expected_margin_db = budget
            .evaluate(&link_sample)
            .expect("valid free-space budget evaluation")
            .margin_db;
        assert_eq!(
            sample.margin_db.to_bits(),
            expected_margin_db.to_bits(),
            "sample {i}: margin {} dB vs ideal free-space chain {} dB",
            sample.margin_db,
            expected_margin_db
        );
    }
}
