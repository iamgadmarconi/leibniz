//! M5 vector-sensor (star tracker, magnetometer, sun sensor, orbit
//! knowledge) and sensor-suite builder tests.
//!
//! OWNER: m5-vector-sensors. This file compiles as a separate crate: only
//! `pub` items of native-core are reachable.
//!
//! Determinism idiom: dropout cases prove ZERO draws were consumed by
//! comparing a post-dropout sentinel `uniform()` bit-for-bit against a
//! fresh identical substream's first draw; produced samples are replayed
//! draw-for-draw from a cloned substream.

use native_core::{
    adcs::{
        AocsEnvironment, AttitudeSensor, AttitudeTruth, MagnetometerSensor, MeasurementKind,
        OrbitKnowledgeSensor, SensorSuiteSpec, StarTrackerSensor, SunSensor, build_sensor_suite,
    },
    math::{
        numerics::{
            math::{add3, dot3, mul_mat3_vec3, normalize3},
            quaternion::{
                QUAT_IDENTITY, Quat, quat_error, quat_from_axis_angle, quat_rotate_inv,
                quat_rotation_vector, quat_to_dcm,
            },
        },
        rng::SeededRng,
    },
    mission::attitude::{
        GyroSpec, MagnetometerSpec, OrbitKnowledgeSpec, StarTrackerSpec, SunSensorSpec,
    },
    runtime::errors::LeibnizResult,
};

/// Test double for the frozen `AocsEnvironment` trait: settable sun
/// direction, shadow factor, and inertial field vector.
struct MockEnv {
    sun_direction_i: Option<[f64; 3]>,
    shadow: f64,
    b_field_i_t: Option<[f64; 3]>,
}

impl Default for MockEnv {
    fn default() -> Self {
        Self {
            sun_direction_i: None,
            shadow: 1.0,
            b_field_i_t: None,
        }
    }
}

impl AocsEnvironment for MockEnv {
    fn sun_direction_i(&self, _t_s: f64) -> Option<[f64; 3]> {
        self.sun_direction_i
    }

    fn shadow_factor(&self, _t_s: f64, _r_i_km: [f64; 3]) -> LeibnizResult<f64> {
        Ok(self.shadow)
    }

    fn b_field_i_t(&self, _t_s: f64, _r_i_km: [f64; 3]) -> LeibnizResult<Option<[f64; 3]>> {
        Ok(self.b_field_i_t)
    }
}

fn truth_with(q_bi: Quat, omega_b_rad_s: [f64; 3], position_i_km: [f64; 3]) -> AttitudeTruth {
    AttitudeTruth {
        t_s: 10.0,
        q_bi,
        omega_b_rad_s,
        wheel_momenta_nms: Vec::new(),
        gimbal_angles_rad: Vec::new(),
        position_i_km,
        velocity_i_km_s: [0.0, 7.5, 0.0],
    }
}

fn star_tracker_spec(
    q_bs: Quat,
    sigma_cross_rad: f64,
    sigma_roll_rad: f64,
    sun_exclusion_rad: f64,
    earth_exclusion_rad: f64,
    max_rate_rad_s: f64,
) -> StarTrackerSpec {
    StarTrackerSpec::new(
        "st",
        5.0,
        q_bs,
        sigma_cross_rad,
        sigma_roll_rad,
        sun_exclusion_rad,
        earth_exclusion_rad,
        max_rate_rad_s,
    )
    .expect("star tracker spec")
}

/// Assert that `rng` (after a dropout) has consumed zero draws: its next
/// uniform matches the first draw of a fresh, identically seeded substream
/// bit-for-bit.
fn assert_zero_draws(rng: &mut SeededRng, master_seed: u64, substream: &str) {
    let mut fresh = SeededRng::substream(master_seed, substream);
    assert_eq!(
        rng.uniform().to_bits(),
        fresh.uniform().to_bits(),
        "dropout must consume zero draws"
    );
}

// ---------------------------------------------------------------------------
// 1) Star tracker: mounting round-trip with zero noise.
// ---------------------------------------------------------------------------

#[test]
fn star_tracker_noise_free_roundtrips_mounting() {
    let q_bs = quat_from_axis_angle([0.0, 1.0, 0.0], 0.3).expect("q_bs");
    let mut sensor =
        StarTrackerSensor::new(&star_tracker_spec(q_bs, 0.0, 0.0, 0.0, 0.0, 1.0)).expect("sensor");

    let axis = normalize3([1.0, 2.0, 3.0]).expect("axis");
    let q_true = quat_from_axis_angle(axis, 0.7).expect("q_true");
    let truth = truth_with(q_true, [0.0; 3], [7000.0, 0.0, 0.0]);

    let mut rng = SeededRng::substream(1, "adcs.sensors.st");
    let measurement = sensor
        .sample(&truth, &MockEnv::default(), &mut rng)
        .expect("sampling should succeed")
        .expect("noise-free sample");
    match measurement.kind {
        MeasurementKind::StarTrackerQuaternion { q_bi, .. } => {
            for i in 0..4 {
                assert!(
                    (q_bi[i] - q_true[i]).abs() < 1.0e-13,
                    "component {i}: {} vs {}",
                    q_bi[i],
                    q_true[i]
                );
            }
        }
        other => panic!("expected StarTrackerQuaternion, got {other:?}"),
    }
}

// ---------------------------------------------------------------------------
// 2) Star tracker: cross/roll sigma mapping (ensemble).
// ---------------------------------------------------------------------------

#[test]
fn star_tracker_cross_roll_sigma_mapping() {
    const RUNS: usize = 400;
    let sigma_cross = 1.0e-4;
    let sigma_roll = 4.0e-4;
    let mut sensor = StarTrackerSensor::new(&star_tracker_spec(
        QUAT_IDENTITY,
        sigma_cross,
        sigma_roll,
        0.0,
        0.0,
        1.0,
    ))
    .expect("sensor");

    let q_true = quat_from_axis_angle([0.0, 1.0, 0.0], 1.0).expect("q_true");
    let truth = truth_with(q_true, [0.0; 3], [7000.0, 0.0, 0.0]);

    let mut sum_sq = [0.0f64; 3];
    for run in 0..RUNS {
        let mut rng = SeededRng::substream(2024, &format!("adcs.sensors.st.run{run}"));
        let measurement = sensor
            .sample(&truth, &MockEnv::default(), &mut rng)
            .expect("sampling should succeed")
            .expect("sample");
        let q_meas = match measurement.kind {
            MeasurementKind::StarTrackerQuaternion { q_bi, .. } => q_bi,
            other => panic!("expected StarTrackerQuaternion, got {other:?}"),
        };
        // Identity mounting: sensor axes == body axes, so the rotation
        // vector of the measurement error IS the drawn sensor-axes vector.
        let v = quat_rotation_vector(quat_error(q_true, q_meas));
        for i in 0..3 {
            sum_sq[i] += v[i] * v[i];
        }
    }

    let expected = [
        sigma_cross * sigma_cross,
        sigma_cross * sigma_cross,
        sigma_roll * sigma_roll,
    ];
    for i in 0..3 {
        let variance = sum_sq[i] / RUNS as f64;
        let ratio = variance / expected[i];
        assert!(
            (0.7..=1.3).contains(&ratio),
            "axis {i} variance {variance} vs expected {} (ratio {ratio})",
            expected[i]
        );
    }
}

// ---------------------------------------------------------------------------
// 3) Star tracker: dropouts consume zero draws (sun / earth / rate).
// ---------------------------------------------------------------------------

#[test]
fn star_tracker_dropouts_consume_zero_draws() {
    let spec = star_tracker_spec(QUAT_IDENTITY, 1.0e-4, 4.0e-4, 0.5, 0.5, 0.5);
    let mut sensor = StarTrackerSensor::new(&spec).expect("sensor");

    // (a) Sun inside the exclusion cone: boresight_i = +z (identity truth
    // and mounting), sun aligned with the boresight.
    let sun_env = MockEnv {
        sun_direction_i: Some([0.0, 0.0, 1.0]),
        ..MockEnv::default()
    };
    let truth = truth_with(QUAT_IDENTITY, [0.0; 3], [7000.0, 0.0, 0.0]);
    let mut rng = SeededRng::substream(41, "adcs.sensors.st");
    assert!(
        sensor
            .sample(&truth, &sun_env, &mut rng)
            .expect("sampling should succeed")
            .is_none()
    );
    assert_zero_draws(&mut rng, 41, "adcs.sensors.st");

    // (b) Earth inside the exclusion cone: nadir-pointing geometry — the
    // central body sits at the origin, position [0,0,-7000] puts the earth
    // direction on the +z boresight.
    let truth = truth_with(QUAT_IDENTITY, [0.0; 3], [0.0, 0.0, -7000.0]);
    let mut rng = SeededRng::substream(43, "adcs.sensors.st");
    assert!(
        sensor
            .sample(&truth, &MockEnv::default(), &mut rng)
            .expect("sampling should succeed")
            .is_none()
    );
    assert_zero_draws(&mut rng, 43, "adcs.sensors.st");

    // (c) Body rate above the tracking limit.
    let truth = truth_with(QUAT_IDENTITY, [1.0, 0.0, 0.0], [7000.0, 0.0, 0.0]);
    let mut rng = SeededRng::substream(47, "adcs.sensors.st");
    assert!(
        sensor
            .sample(&truth, &MockEnv::default(), &mut rng)
            .expect("sampling should succeed")
            .is_none()
    );
    assert_zero_draws(&mut rng, 47, "adcs.sensors.st");
}

// ---------------------------------------------------------------------------
// 4) Star tracker: measurement covariance rotates with the mounting.
// ---------------------------------------------------------------------------

#[test]
fn star_tracker_r_matrix_rotates_with_mounting() {
    let q_bs = quat_from_axis_angle([1.0, 0.0, 0.0], 0.4).expect("q_bs");
    let sigma_cross = 2.0e-4;
    let sigma_roll = 1.0e-3;
    let mut sensor = StarTrackerSensor::new(&star_tracker_spec(
        q_bs,
        sigma_cross,
        sigma_roll,
        0.0,
        0.0,
        1.0,
    ))
    .expect("sensor");

    let truth = truth_with(QUAT_IDENTITY, [0.0; 3], [7000.0, 0.0, 0.0]);
    let mut rng = SeededRng::substream(53, "adcs.sensors.st");
    let measurement = sensor
        .sample(&truth, &MockEnv::default(), &mut rng)
        .expect("sampling should succeed")
        .expect("sample");
    let r_att_rad2 = match measurement.kind {
        MeasurementKind::StarTrackerQuaternion { r_att_rad2, .. } => r_att_rad2,
        other => panic!("expected StarTrackerQuaternion, got {other:?}"),
    };

    // Hand-computed C_bs * diag(sc^2, sc^2, sr^2) * C_bs^T.
    let c = quat_to_dcm(q_bs);
    let diag = [
        sigma_cross * sigma_cross,
        sigma_cross * sigma_cross,
        sigma_roll * sigma_roll,
    ];
    for i in 0..3 {
        for j in 0..3 {
            let mut expected = 0.0;
            for (k, d) in diag.iter().enumerate() {
                expected += c[i][k] * d * c[j][k];
            }
            assert!(
                (r_att_rad2[i][j] - expected).abs() < 1.0e-15,
                "r[{i}][{j}] = {} vs {expected}",
                r_att_rad2[i][j]
            );
        }
    }
}

// ---------------------------------------------------------------------------
// 5) Magnetometer: zero-noise measurement is bit-exact.
// ---------------------------------------------------------------------------

#[test]
fn magnetometer_zero_noise_is_exact() {
    let field = [2.0e-5, -1.0e-5, 4.0e-5];
    let bias = [1.0e-7, 0.0, -2.0e-7];
    let mount = [
        [1.0, 1.0e-3, -2.0e-3],
        [-1.0e-3, 1.0, 5.0e-4],
        [2.0e-3, -5.0e-4, 1.0],
    ];
    let spec = MagnetometerSpec::new("mag", 2.0, 0.0, bias, Some(mount)).expect("spec");
    let mut sensor = MagnetometerSensor::new(&spec).expect("sensor");

    let env = MockEnv {
        b_field_i_t: Some(field),
        ..MockEnv::default()
    };
    let q = quat_from_axis_angle([0.0, 0.0, 1.0], 0.4).expect("q");
    let truth = truth_with(q, [0.0; 3], [7000.0, 0.0, 0.0]);

    let mut rng = SeededRng::substream(59, "adcs.sensors.mag");
    let measurement = sensor
        .sample(&truth, &env, &mut rng)
        .expect("sampling should succeed")
        .expect("sample");
    let expected = add3(mul_mat3_vec3(mount, quat_rotate_inv(q, field)), bias);
    match measurement.kind {
        MeasurementKind::MagnetometerField {
            b_b_t,
            b_ref_i_t,
            sigma_t,
        } => {
            for i in 0..3 {
                assert_eq!(b_b_t[i].to_bits(), expected[i].to_bits(), "body axis {i}");
                assert_eq!(
                    b_ref_i_t[i].to_bits(),
                    field[i].to_bits(),
                    "reference axis {i}"
                );
            }
            // The per-axis sigma rides on the measurement (frozen M5 seam).
            assert_eq!(sigma_t.to_bits(), 0.0f64.to_bits());
        }
        other => panic!("expected MagnetometerField, got {other:?}"),
    }
}

// ---------------------------------------------------------------------------
// 6) Magnetometer: no field model = fail-soft dropout, zero draws.
// ---------------------------------------------------------------------------

#[test]
fn magnetometer_without_field_model_drops_out() {
    let spec = MagnetometerSpec::new("mag", 2.0, 5.0e-8, [0.0; 3], None).expect("spec");
    let mut sensor = MagnetometerSensor::new(&spec).expect("sensor");

    let truth = truth_with(QUAT_IDENTITY, [0.0; 3], [7000.0, 0.0, 0.0]);
    let mut rng = SeededRng::substream(61, "adcs.sensors.mag");
    assert!(
        sensor
            .sample(&truth, &MockEnv::default(), &mut rng)
            .expect("sampling should succeed")
            .is_none(),
        "environment without a field model must drop out"
    );
    assert_zero_draws(&mut rng, 61, "adcs.sensors.mag");
}

// ---------------------------------------------------------------------------
// 7) Sun sensor: eclipse and FOV dropouts (zero draws), penumbra above the
//    frozen 0.5 threshold still produces.
// ---------------------------------------------------------------------------

#[test]
fn sun_sensor_eclipse_and_fov_dropouts() {
    let spec = SunSensorSpec::new("css", 2.0, [1.0, 0.0, 0.0], 0.5, 1.0e-3).expect("spec");
    let mut sensor = SunSensor::new(&spec).expect("sensor");
    let truth = truth_with(QUAT_IDENTITY, [0.0; 3], [7000.0, 0.0, 0.0]);

    // Full umbra blinds the sensor.
    let env = MockEnv {
        sun_direction_i: Some([1.0, 0.0, 0.0]),
        shadow: 0.0,
        ..MockEnv::default()
    };
    let mut rng = SeededRng::substream(67, "adcs.sensors.css");
    assert!(
        sensor
            .sample(&truth, &env, &mut rng)
            .expect("sampling should succeed")
            .is_none()
    );
    assert_zero_draws(&mut rng, 67, "adcs.sensors.css");

    // Sunlit but the sun is outside the field of view.
    let env = MockEnv {
        sun_direction_i: Some([0.0, 1.0, 0.0]),
        shadow: 1.0,
        ..MockEnv::default()
    };
    let mut rng = SeededRng::substream(71, "adcs.sensors.css");
    assert!(
        sensor
            .sample(&truth, &env, &mut rng)
            .expect("sampling should succeed")
            .is_none()
    );
    assert_zero_draws(&mut rng, 71, "adcs.sensors.css");

    // Penumbra above the frozen 0.5 threshold, sun on the boresight:
    // the sensor still produces.
    let env = MockEnv {
        sun_direction_i: Some([1.0, 0.0, 0.0]),
        shadow: 0.6,
        ..MockEnv::default()
    };
    let mut rng = SeededRng::substream(73, "adcs.sensors.css");
    assert!(
        sensor
            .sample(&truth, &env, &mut rng)
            .expect("sampling should succeed")
            .is_some()
    );
}

// ---------------------------------------------------------------------------
// 8) Sun sensor: angular noise ensemble (two transverse DOF, small-angle).
// ---------------------------------------------------------------------------

#[test]
fn sun_sensor_angular_noise_ensemble() {
    const RUNS: usize = 400;
    let sigma = 1.0e-3;
    let spec = SunSensorSpec::new("css", 2.0, [0.0, 0.0, 1.0], 1.0, sigma).expect("spec");
    let mut sensor = SunSensor::new(&spec).expect("sensor");

    let s_i = [0.0, 0.0, 1.0];
    let env = MockEnv {
        sun_direction_i: Some(s_i),
        ..MockEnv::default()
    };
    let truth = truth_with(QUAT_IDENTITY, [0.0; 3], [7000.0, 0.0, 0.0]);
    let s_true_b = quat_rotate_inv(truth.q_bi, s_i);

    let mut sum_sq_angle = 0.0f64;
    for run in 0..RUNS {
        let mut rng = SeededRng::substream(4242, &format!("adcs.sensors.css.run{run}"));
        let measurement = sensor
            .sample(&truth, &env, &mut rng)
            .expect("sampling should succeed")
            .expect("sample");
        let s_b = match measurement.kind {
            MeasurementKind::SunVector { s_b, .. } => s_b,
            other => panic!("expected SunVector, got {other:?}"),
        };
        let angle = dot3(s_b, s_true_b).clamp(-1.0, 1.0).acos();
        sum_sq_angle += angle * angle;
    }

    // Small-angle: the normalized noisy vector deviates by the two
    // transverse noise components, so E[angle^2] = 2 sigma^2.
    let mean_sq = sum_sq_angle / RUNS as f64;
    let expected = 2.0 * sigma * sigma;
    let ratio = mean_sq / expected;
    assert!(
        (0.7..=1.3).contains(&ratio),
        "mean squared angle {mean_sq} vs expected {expected} (ratio {ratio})"
    );
}

// ---------------------------------------------------------------------------
// 9) Orbit knowledge: truth passthrough and GPS noise (variances + frozen
//    draw order).
// ---------------------------------------------------------------------------

#[test]
fn orbit_truth_passthrough_and_gps_noise() {
    const RUNS: usize = 400;
    let truth = truth_with(QUAT_IDENTITY, [0.0; 3], [6800.0, -120.0, 45.0]);

    // Truth variant: exact passthrough, zero draws.
    let mut sensor = OrbitKnowledgeSensor::new(&OrbitKnowledgeSpec::Truth, 1.0).expect("sensor");
    let mut rng = SeededRng::substream(79, "adcs.sensors.orbit_knowledge");
    let measurement = sensor
        .sample(&truth, &MockEnv::default(), &mut rng)
        .expect("sampling should succeed")
        .expect("truth sample");
    match measurement.kind {
        MeasurementKind::OrbitState { r_i_km, v_i_km_s } => {
            for i in 0..3 {
                assert_eq!(r_i_km[i].to_bits(), truth.position_i_km[i].to_bits());
                assert_eq!(v_i_km_s[i].to_bits(), truth.velocity_i_km_s[i].to_bits());
            }
        }
        other => panic!("expected OrbitState, got {other:?}"),
    }
    assert_zero_draws(&mut rng, 79, "adcs.sensors.orbit_knowledge");

    // GpsNoise variant: per-component variances match the sigmas.
    let position_sigma_km = 0.01;
    let velocity_sigma_km_s = 1.0e-5;
    let spec = OrbitKnowledgeSpec::GpsNoise {
        position_sigma_km,
        velocity_sigma_km_s,
    };
    let mut sensor = OrbitKnowledgeSensor::new(&spec, 1.0).expect("sensor");

    let mut sum_sq_r = [0.0f64; 3];
    let mut sum_sq_v = [0.0f64; 3];
    for run in 0..RUNS {
        let mut rng = SeededRng::substream(88, &format!("adcs.sensors.orbit.run{run}"));
        let measurement = sensor
            .sample(&truth, &MockEnv::default(), &mut rng)
            .expect("sampling should succeed")
            .expect("gps sample");
        match measurement.kind {
            MeasurementKind::OrbitState { r_i_km, v_i_km_s } => {
                for i in 0..3 {
                    let dr = r_i_km[i] - truth.position_i_km[i];
                    let dv = v_i_km_s[i] - truth.velocity_i_km_s[i];
                    sum_sq_r[i] += dr * dr;
                    sum_sq_v[i] += dv * dv;
                }
            }
            other => panic!("expected OrbitState, got {other:?}"),
        }
    }
    for i in 0..3 {
        let var_r = sum_sq_r[i] / RUNS as f64;
        let var_v = sum_sq_v[i] / RUNS as f64;
        let ratio_r = var_r / (position_sigma_km * position_sigma_km);
        let ratio_v = var_v / (velocity_sigma_km_s * velocity_sigma_km_s);
        assert!(
            (0.7..=1.3).contains(&ratio_r),
            "position axis {i} variance ratio {ratio_r}"
        );
        assert!(
            (0.7..=1.3).contains(&ratio_v),
            "velocity axis {i} variance ratio {ratio_v}"
        );
    }

    // Frozen draw order: 3 position then 3 velocity gaussians, locked by
    // replaying from a cloned substream.
    let mut rng = SeededRng::substream(97, "adcs.sensors.orbit_knowledge");
    let mut replay = rng.clone();
    let measurement = sensor
        .sample(&truth, &MockEnv::default(), &mut rng)
        .expect("sampling should succeed")
        .expect("gps sample");
    let mut expected_r = truth.position_i_km;
    for component in &mut expected_r {
        *component += replay.gaussian_scaled(position_sigma_km);
    }
    let mut expected_v = truth.velocity_i_km_s;
    for component in &mut expected_v {
        *component += replay.gaussian_scaled(velocity_sigma_km_s);
    }
    match measurement.kind {
        MeasurementKind::OrbitState { r_i_km, v_i_km_s } => {
            for i in 0..3 {
                assert_eq!(r_i_km[i].to_bits(), expected_r[i].to_bits(), "r axis {i}");
                assert_eq!(v_i_km_s[i].to_bits(), expected_v[i].to_bits(), "v axis {i}");
            }
        }
        other => panic!("expected OrbitState, got {other:?}"),
    }
    // Exactly 6 draws consumed.
    assert_eq!(rng.gaussian().to_bits(), replay.gaussian().to_bits());
    assert_eq!(rng.next_u64(), replay.next_u64());
}

// ---------------------------------------------------------------------------
// 10) Suite: duplicate names across categories and mixed gyro rates are
//     rejected with the offending sensor named.
// ---------------------------------------------------------------------------

#[test]
fn suite_rejects_duplicate_names_and_mixed_gyro_rates() {
    // Two sensors named "alpha" in DIFFERENT categories.
    let duplicate = SensorSuiteSpec {
        gyros: vec![GyroSpec::new("alpha", 50.0, 1.0e-5, 1.0e-7, 1.0e-4, None).expect("gyro")],
        sun_sensors: vec![
            SunSensorSpec::new("alpha", 2.0, [1.0, 0.0, 0.0], 1.0, 1.0e-3).expect("sun"),
        ],
        ..SensorSuiteSpec::default()
    };
    let message = duplicate
        .validate()
        .expect_err("cross-category duplicate names must be rejected")
        .to_string();
    assert!(
        message.contains("alpha"),
        "error must name the offending sensor: {message}"
    );

    // Two gyros at different sample rates.
    let mixed_rates = SensorSuiteSpec {
        gyros: vec![
            GyroSpec::new("imu-fast", 50.0, 1.0e-5, 1.0e-7, 1.0e-4, None).expect("gyro"),
            GyroSpec::new("imu-slow", 100.0, 1.0e-5, 1.0e-7, 1.0e-4, None).expect("gyro"),
        ],
        ..SensorSuiteSpec::default()
    };
    let message = mixed_rates
        .validate()
        .expect_err("mixed gyro rates must be rejected")
        .to_string();
    assert!(
        message.contains("imu-slow"),
        "error must name the offending gyro: {message}"
    );
}

// ---------------------------------------------------------------------------
// 11) Suite: frozen build order — gyros, star trackers, magnetometers,
//     sun sensors, orbit knowledge last.
// ---------------------------------------------------------------------------

#[test]
fn suite_build_order_is_frozen() {
    let spec = SensorSuiteSpec {
        gyros: vec![GyroSpec::new("gyro-a", 50.0, 1.0e-5, 1.0e-7, 1.0e-4, None).expect("gyro")],
        star_trackers: vec![
            StarTrackerSpec::new("st-a", 5.0, QUAT_IDENTITY, 1.0e-4, 4.0e-4, 0.5, 0.5, 1.0)
                .expect("star tracker"),
        ],
        magnetometers: vec![
            MagnetometerSpec::new("mag-a", 2.0, 5.0e-8, [0.0; 3], None).expect("magnetometer"),
        ],
        sun_sensors: vec![
            SunSensorSpec::new("css-a", 2.0, [1.0, 0.0, 0.0], 1.0, 1.0e-3).expect("sun sensor"),
        ],
        orbit: Some(OrbitKnowledgeSpec::Truth),
    };
    let sensors = build_sensor_suite(&spec, 0.5).expect("suite builds");
    let names: Vec<&str> = sensors.iter().map(|sensor| sensor.name()).collect();
    assert_eq!(
        names,
        vec!["gyro-a", "st-a", "mag-a", "css-a", "orbit_knowledge"],
        "build order is a frozen determinism contract"
    );
    // The orbit sensor samples every control tick: rate = 1 / control_dt_s.
    assert_eq!(sensors[4].sample_rate_hz().to_bits(), 2.0f64.to_bits());
}

// ---------------------------------------------------------------------------
// Extra guard: dropped-out star tracker at zero sigma still consumes zero
// draws while a produced sample always consumes exactly three (the frozen
// draw-count contract holds independent of sigma).
// ---------------------------------------------------------------------------

#[test]
fn star_tracker_zero_sigma_sample_still_consumes_three_draws() {
    let mut sensor =
        StarTrackerSensor::new(&star_tracker_spec(QUAT_IDENTITY, 0.0, 0.0, 0.0, 0.0, 1.0))
            .expect("sensor");
    let truth = truth_with(QUAT_IDENTITY, [0.0; 3], [7000.0, 0.0, 0.0]);

    let mut rng = SeededRng::substream(101, "adcs.sensors.st");
    let mut replay = rng.clone();
    assert!(
        sensor
            .sample(&truth, &MockEnv::default(), &mut rng)
            .expect("sampling should succeed")
            .is_some()
    );

    replay.gaussian_scaled(0.0);
    replay.gaussian_scaled(0.0);
    replay.gaussian_scaled(0.0);
    assert_eq!(rng.gaussian().to_bits(), replay.gaussian().to_bits());
    assert_eq!(rng.next_u64(), replay.next_u64());
}
