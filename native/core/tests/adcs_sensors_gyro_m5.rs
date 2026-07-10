//! M5 rate-gyro sensor-model tests.
//!
//! OWNER: m5-gyro. This file compiles as a separate crate: only `pub`
//! items of native-core are reachable.
//!
//! MILESTONE KEY TESTS: ARW/RRW ensemble slopes — the ensemble angle
//! variance must grow as `sigma_v^2 * t` and the ensemble bias variance as
//! `sigma_u^2 * t` (standard Farrenkopf discretization), plus the
//! bit-frozen draw-order replay contract.

use native_core::{
    adcs::{
        estimation::AttitudeTruth,
        sensors::{AttitudeSensor, GyroSensor, Measurement, MeasurementKind, NullAocsEnvironment},
    },
    math::{
        numerics::math::{add3, mul_mat3_vec3},
        rng::SeededRng,
    },
    mission::attitude::GyroSpec,
};

const RUNS: usize = 400;
const RATE_HZ: f64 = 10.0;
const DT_S: f64 = 0.1;

fn truth_at(t_s: f64, omega_b_rad_s: [f64; 3]) -> AttitudeTruth {
    AttitudeTruth {
        t_s,
        q_bi: [1.0, 0.0, 0.0, 0.0],
        omega_b_rad_s,
        wheel_momenta_nms: Vec::new(),
        gimbal_angles_rad: Vec::new(),
        position_i_km: [7000.0, 0.0, 0.0],
        velocity_i_km_s: [0.0, 7.5, 0.0],
    }
}

fn gyro_rate(measurement: &Measurement) -> [f64; 3] {
    let MeasurementKind::GyroRate { omega_b_rad_s } = measurement.kind else {
        panic!("gyro must emit MeasurementKind::GyroRate");
    };
    omega_b_rad_s
}

/// Ensemble variance about the ensemble mean (population normalization;
/// N = 400 makes the 1/N vs 1/(N-1) distinction negligible next to the
/// [0.7, 1.3] acceptance band).
fn ensemble_variance(values: &[f64]) -> f64 {
    let n = values.len() as f64;
    let mean = values.iter().sum::<f64>() / n;
    values.iter().map(|v| (v - mean) * (v - mean)).sum::<f64>() / n
}

/// MILESTONE KEY TEST: ensemble angle variance integrates ARW linearly,
/// `Var(theta(T)) = sigma_v^2 * T`.
#[test]
fn arw_ensemble_angle_variance_grows_linearly() {
    let sigma_v = 1e-4;
    let spec = GyroSpec::new("gyro", RATE_HZ, sigma_v, 0.0, 0.0, None).unwrap();

    // theta(T/2) after 50 samples, theta(T) after 100 samples, per run.
    let mut theta_half = vec![[0.0f64; 3]; RUNS];
    let mut theta_full = vec![[0.0f64; 3]; RUNS];
    for run in 0..RUNS {
        let mut sensor = GyroSensor::new(&spec).unwrap();
        let mut rng = SeededRng::substream(0xA5C3, &format!("arw.{run}"));
        let mut theta = [0.0f64; 3];
        for n in 0..100 {
            let measurement = sensor
                .sample(
                    &truth_at(n as f64 * DT_S, [0.0; 3]),
                    &NullAocsEnvironment,
                    &mut rng,
                )
                .expect("gyro sampling should succeed")
                .expect("gyro never drops out on finite truth");
            let omega_meas = gyro_rate(&measurement);
            for axis in 0..3 {
                theta[axis] += omega_meas[axis] * DT_S;
            }
            if n == 49 {
                theta_half[run] = theta;
            }
        }
        theta_full[run] = theta;
    }

    let expected_var_full = sigma_v * sigma_v * 10.0; // sigma_v^2 * T = 1e-7
    for axis in 0..3 {
        let per_axis_full: Vec<f64> = theta_full.iter().map(|t| t[axis]).collect();
        let per_axis_half: Vec<f64> = theta_half.iter().map(|t| t[axis]).collect();
        let var_full = ensemble_variance(&per_axis_full);
        let var_half = ensemble_variance(&per_axis_half);

        let level = var_full / expected_var_full;
        assert!(
            (0.7..=1.3).contains(&level),
            "axis {axis}: Var(theta(10s)) = {var_full:e} is {level:.3}x the \
             expected sigma_v^2*T = {expected_var_full:e}, outside [0.7, 1.3]"
        );

        let growth = var_full / var_half;
        assert!(
            (1.5..=2.5).contains(&growth),
            "axis {axis}: Var(T)/Var(T/2) = {growth:.3} outside [1.5, 2.5] \
             (angle variance must grow linearly in time)"
        );
    }
}

/// MILESTONE KEY TEST: ensemble bias variance integrates RRW linearly,
/// `Var(b_n) = sigma_u^2 * dt * (n - 1)` (no increment on the first
/// sample).
#[test]
fn rrw_ensemble_bias_variance_grows_linearly() {
    let sigma_u = 1e-5;
    let spec = GyroSpec::new("gyro", RATE_HZ, 0.0, sigma_u, 0.0, None).unwrap();

    // Measured rate at sample 51 (50 walk increments) and sample 101
    // (100 walk increments), per run.
    let mut rate_at_51 = vec![[0.0f64; 3]; RUNS];
    let mut rate_at_101 = vec![[0.0f64; 3]; RUNS];
    for run in 0..RUNS {
        let mut sensor = GyroSensor::new(&spec).unwrap();
        let mut rng = SeededRng::substream(0xA5C3, &format!("rrw.{run}"));
        for n in 0..101 {
            let measurement = sensor
                .sample(
                    &truth_at(n as f64 * DT_S, [0.0; 3]),
                    &NullAocsEnvironment,
                    &mut rng,
                )
                .expect("gyro sampling should succeed")
                .expect("gyro never drops out on finite truth");
            let omega_meas = gyro_rate(&measurement);

            // With zero truth rate and zero ARW the measured rate equals
            // the walked bias exactly. Signed zero is normalized before
            // the bit comparison (`x + 0.0` maps -0.0 to +0.0): on the
            // draw-free first sample the zero-sigma initial-bias draw
            // `0.0 * N(0,1)` carries the gaussian's sign as -0.0, while
            // the measurement sum normalizes it to +0.0 — IEEE-equal,
            // different bits.
            let walked_bias = sensor
                .true_gyro_bias_rad_s()
                .expect("gyro must expose its true bias");
            for axis in 0..3 {
                assert_eq!(
                    (omega_meas[axis] + 0.0).to_bits(),
                    (walked_bias[axis] + 0.0).to_bits(),
                    "run {run} sample {n} axis {axis}: measured rate must \
                     equal the walked bias exactly"
                );
            }

            if n == 50 {
                rate_at_51[run] = omega_meas;
            }
        }
        // n == 100 was the last loop iteration: sample 101.
        rate_at_101[run] = sensor.true_gyro_bias_rad_s().unwrap();
    }

    // Exactly 100 increments after the draw-free first sample.
    let expected_var_101 = sigma_u * sigma_u * DT_S * 100.0; // 1e-9
    for axis in 0..3 {
        let per_axis_101: Vec<f64> = rate_at_101.iter().map(|b| b[axis]).collect();
        let per_axis_51: Vec<f64> = rate_at_51.iter().map(|b| b[axis]).collect();
        let var_101 = ensemble_variance(&per_axis_101);
        let var_51 = ensemble_variance(&per_axis_51);

        let level = var_101 / expected_var_101;
        assert!(
            (0.7..=1.3).contains(&level),
            "axis {axis}: Var(b) at sample 101 = {var_101:e} is {level:.3}x \
             the expected sigma_u^2*dt*100 = {expected_var_101:e}, outside \
             [0.7, 1.3]"
        );

        let growth = var_101 / var_51;
        assert!(
            (1.5..=2.5).contains(&growth),
            "axis {axis}: Var(sample 101)/Var(sample 51) = {growth:.3} \
             outside [1.5, 2.5] (bias variance must grow linearly)"
        );
    }
}

/// Ensemble variance of the very first measurement matches the initial
/// bias draw, `Var = sigma_b0^2`.
#[test]
fn initial_bias_ensemble_variance() {
    let sigma_b0 = 2e-4;
    let spec = GyroSpec::new("gyro", RATE_HZ, 0.0, 0.0, sigma_b0, None).unwrap();

    let mut first_rates = vec![[0.0f64; 3]; RUNS];
    for run in 0..RUNS {
        let mut sensor = GyroSensor::new(&spec).unwrap();
        let mut rng = SeededRng::substream(0xA5C3, &format!("bias.{run}"));
        let measurement = sensor
            .sample(&truth_at(0.0, [0.0; 3]), &NullAocsEnvironment, &mut rng)
            .expect("gyro sampling should succeed")
            .expect("gyro never drops out on finite truth");
        first_rates[run] = gyro_rate(&measurement);
    }

    let expected_var = sigma_b0 * sigma_b0; // 4e-8
    for axis in 0..3 {
        let per_axis: Vec<f64> = first_rates.iter().map(|r| r[axis]).collect();
        let var = ensemble_variance(&per_axis);
        let level = var / expected_var;
        assert!(
            (0.7..=1.3).contains(&level),
            "axis {axis}: first-measurement variance {var:e} is {level:.3}x \
             the expected sigma_b0^2 = {expected_var:e}, outside [0.7, 1.3]"
        );
    }
}

/// PUBLIC REPLAY CONTRACT: the draw order is bit-frozen. First sample: 3
/// initial-bias draws then 3 ARW draws. Second sample: 3 RRW bias-walk
/// draws then 3 ARW draws. Replaying that documented order on a clone of
/// the same substream reproduces every measurement component bit-for-bit.
#[test]
fn draw_order_is_bit_frozen() {
    let sigma_v = 3e-4;
    let sigma_u = 2e-5;
    let sigma_b0 = 1e-3;
    let mount = [[1.001, 1e-4, 0.0], [0.0, 0.999, -2e-4], [5e-5, 0.0, 1.0]];
    let spec = GyroSpec::new("gyro-rx", RATE_HZ, sigma_v, sigma_u, sigma_b0, Some(mount)).unwrap();
    let mut sensor = GyroSensor::new(&spec).unwrap();
    let mut rng = SeededRng::substream(42, "gyro.rx");
    let mut replay = rng.clone();

    let omega = [0.02, -0.01, 0.005];
    let first = sensor
        .sample(&truth_at(0.0, omega), &NullAocsEnvironment, &mut rng)
        .unwrap()
        .unwrap();
    let second = sensor
        .sample(&truth_at(DT_S, omega), &NullAocsEnvironment, &mut rng)
        .unwrap()
        .unwrap();
    let measured_first = gyro_rate(&first);
    let measured_second = gyro_rate(&second);

    // Replay the documented draw order on the cloned substream.
    // First sample: 3 initial-bias draws, then 3 ARW draws.
    let mut bias = [0.0f64; 3];
    for axis in &mut bias {
        *axis = replay.gaussian_scaled(sigma_b0);
    }
    let sigma_rate = sigma_v / DT_S.sqrt();
    let mut eta_first = [0.0f64; 3];
    for component in &mut eta_first {
        *component = replay.gaussian_scaled(sigma_rate);
    }
    let expected_first = add3(add3(mul_mat3_vec3(mount, omega), bias), eta_first);

    // Second sample: 3 RRW bias-walk draws, then 3 ARW draws.
    let sigma_walk = sigma_u * DT_S.sqrt();
    for axis in &mut bias {
        *axis += replay.gaussian_scaled(sigma_walk);
    }
    let mut eta_second = [0.0f64; 3];
    for component in &mut eta_second {
        *component = replay.gaussian_scaled(sigma_rate);
    }
    let expected_second = add3(add3(mul_mat3_vec3(mount, omega), bias), eta_second);

    for axis in 0..3 {
        assert_eq!(
            measured_first[axis].to_bits(),
            expected_first[axis].to_bits(),
            "first measurement axis {axis} diverged from the frozen draw order"
        );
        assert_eq!(
            measured_second[axis].to_bits(),
            expected_second[axis].to_bits(),
            "second measurement axis {axis} diverged from the frozen draw order"
        );
    }

    // The diagnostic truth-bias channel reports the same walked bias.
    let true_bias = sensor.true_gyro_bias_rad_s().unwrap();
    for axis in 0..3 {
        assert_eq!(
            true_bias[axis].to_bits(),
            bias[axis].to_bits(),
            "true_gyro_bias_rad_s axis {axis} diverged from the replayed walk"
        );
    }
}
