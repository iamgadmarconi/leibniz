//! M5 MEKF and TRIAD estimation tests.
//!
//! OWNER: m5-mekf. This file compiles as a separate crate: only `pub`
//! items of native-core are reachable.
//!
//! Synthetic self-consistency Monte Carlo: measurements are generated
//! directly from `SeededRng` substreams (no sensor models needed). The
//! filter is configured with the SAME noise densities that drive the
//! synthetic truth, and the matched prior draws the true initial attitude
//! and bias errors from the configured initial covariance, so the
//! time-averaged NEES must be statistically consistent with its 6-dof
//! chi-square expectation.
//!
//! FROZEN conventions: scalar-first Hamilton quaternion `[qw, qx, qy, qz]`,
//! body-to-inertial (`v_I = C_BI(q) v_B`); rotational SI units (rad, rad/s).

use nalgebra::{Cholesky, SMatrix, SVector};
use native_core::{
    adcs::{AttitudeEstimator, InitialAttitude, Measurement, MeasurementKind, Mekf, MekfConfig},
    math::{
        numerics::{
            math::norm3,
            quaternion::{
                QUAT_IDENTITY, Quat, quat_error, quat_from_axis_angle, quat_mul, quat_normalize,
                quat_rotation_vector,
            },
        },
        rng::SeededRng,
    },
};

/// Constant true body rate, rad/s.
const TRUE_RATE_RAD_S: [f64; 3] = [0.002, -0.001, 0.0015];
/// Gyro cadence: 50 Hz.
const GYRO_DT_S: f64 = 0.02;
/// 120 s scenario at 50 Hz.
const STEPS: usize = 6000;
/// Star tracker cadence: 1 Hz (every 50th gyro step).
const ST_EVERY_STEPS: usize = 50;
/// Filter AND truth angle random walk density, rad/sqrt(s).
const SIGMA_V: f64 = 1.0e-4;
/// Filter AND truth rate random walk density, (rad/s)/sqrt(s).
const SIGMA_U: f64 = 1.0e-6;
/// Star-tracker per-axis noise, rad (r_att_rad2 = 1e-8 I).
const ST_SIGMA_RAD: f64 = 1.0e-4;
/// Initial attitude uncertainty (matched prior), rad.
const SIGMA_ATT0: f64 = 1.0e-2;
/// Initial gyro-bias uncertainty (matched prior), rad/s.
const SIGMA_BIAS0: f64 = 1.0e-4;
/// Steady-state statistics window: the last 60 s of the 120 s run.
const STEADY_START_S: f64 = 60.0;
const SEEDS: u64 = 10;

/// Quaternion of a rotation vector (identity for tiny norms).
fn rotvec_quat(v: [f64; 3]) -> Quat {
    let angle = norm3(v);
    if angle < 1.0e-15 {
        QUAT_IDENTITY
    } else {
        quat_from_axis_angle(v, angle).expect("non-zero rotation vector")
    }
}

fn gaussian3(rng: &mut SeededRng, sigma: f64) -> [f64; 3] {
    [
        rng.gaussian_scaled(sigma),
        rng.gaussian_scaled(sigma),
        rng.gaussian_scaled(sigma),
    ]
}

fn gyro_measurement(t_s: f64, omega_b_rad_s: [f64; 3]) -> Measurement {
    Measurement {
        t_s,
        sensor: "gyro".to_string(),
        kind: MeasurementKind::GyroRate { omega_b_rad_s },
    }
}

fn star_measurement(t_s: f64, q_bi: Quat) -> Measurement {
    let mut r_att_rad2 = [[0.0; 3]; 3];
    for (i, row) in r_att_rad2.iter_mut().enumerate() {
        row[i] = ST_SIGMA_RAD * ST_SIGMA_RAD;
    }
    Measurement {
        t_s,
        sensor: "star".to_string(),
        kind: MeasurementKind::StarTrackerQuaternion { q_bi, r_att_rad2 },
    }
}

#[test]
fn mekf_synthetic_consistency_10_seeds() {
    // Exact per-step truth attitude increment for the constant rate.
    let step_quat = quat_from_axis_angle(TRUE_RATE_RAD_S, norm3(TRUE_RATE_RAD_S) * GYRO_DT_S)
        .expect("non-zero rate");
    // Filter reference initial attitude (fixed, arbitrary).
    let q0 = quat_from_axis_angle([0.3, -0.4, 0.85], 0.9).expect("valid axis-angle");

    let mut per_seed_nees = Vec::new();
    let mut contained: usize = 0;
    let mut pooled: usize = 0;

    for seed in 0..SEEDS {
        let master = 0xADC5_0000_u64 + seed;
        let mut rng_init = SeededRng::substream(master, "m5.mekf.mc.init");
        let mut rng_gyro = SeededRng::substream(master, "m5.mekf.mc.gyro");
        let mut rng_bias = SeededRng::substream(master, "m5.mekf.mc.bias");
        let mut rng_st = SeededRng::substream(master, "m5.mekf.mc.st");

        // Matched prior: the TRUE initial attitude error and gyro bias are
        // drawn from the very distribution the filter is told to assume.
        let att_err0 = gaussian3(&mut rng_init, SIGMA_ATT0);
        let mut q_true = quat_normalize(quat_mul(q0, rotvec_quat(att_err0)))
            .expect("perturbed initial attitude normalizes");
        let mut b_true = gaussian3(&mut rng_init, SIGMA_BIAS0);

        let mut mekf = Mekf::new(MekfConfig {
            sigma_v_rad_per_sqrt_s: SIGMA_V,
            sigma_u_rad_per_s_per_sqrt_s: SIGMA_U,
            initial_attitude: InitialAttitude::Quaternion(q0),
            sigma_att0_rad: SIGMA_ATT0,
            sigma_bias0_rad_s: SIGMA_BIAS0,
            gate_chi2: None,
        })
        .expect("valid MEKF config");
        mekf.initialize(0.0).expect("initialize at t = 0");

        let gyro_noise_sigma = SIGMA_V / GYRO_DT_S.sqrt();
        let bias_walk_sigma = SIGMA_U * GYRO_DT_S.sqrt();
        let mut nees_sum = 0.0;
        let mut nees_count: usize = 0;

        for step in 1..=STEPS {
            let t = step as f64 * GYRO_DT_S;

            // Truth: exact axis-angle attitude integration; the gyro
            // measures the constant true rate plus the current bias plus
            // white noise over this step.
            q_true = quat_normalize(quat_mul(q_true, step_quat)).expect("truth normalizes");
            let mut omega_meas = TRUE_RATE_RAD_S;
            let noise = gaussian3(&mut rng_gyro, gyro_noise_sigma);
            for axis in 0..3 {
                omega_meas[axis] += b_true[axis] + noise[axis];
            }
            mekf.propagate_to(t, Some(&gyro_measurement(t, omega_meas)))
                .expect("gyro propagation");
            // Bias random walk across the step.
            let walk = gaussian3(&mut rng_bias, bias_walk_sigma);
            for axis in 0..3 {
                b_true[axis] += walk[axis];
            }

            if step % ST_EVERY_STEPS != 0 {
                continue;
            }
            // 1 Hz star tracker: truth attitude perturbed by per-axis noise.
            let st_noise = gaussian3(&mut rng_st, ST_SIGMA_RAD);
            let q_meas = quat_normalize(quat_mul(q_true, rotvec_quat(st_noise)))
                .expect("measured quaternion normalizes");
            mekf.update(&star_measurement(t, q_meas))
                .expect("star update");

            if t <= STEADY_START_S {
                continue;
            }
            // Steady-tick consistency statistics (post-update).
            let nav = mekf.navigation_state().expect("initialized filter");
            let p = nav.covariance.expect("mekf carries covariance");
            let b_est = nav.gyro_bias_rad_s.expect("mekf carries a bias state");
            let e_att = quat_rotation_vector(quat_error(nav.q_bi, q_true));
            let error = SVector::<f64, 6>::from([
                e_att[0],
                e_att[1],
                e_att[2],
                b_true[0] - b_est[0],
                b_true[1] - b_est[1],
                b_true[2] - b_est[2],
            ]);
            let p_mat = SMatrix::<f64, 6, 6>::from_fn(|r, c| p[r][c]);
            let chol = Cholesky::new(p_mat).expect("posterior covariance is SPD");
            let nees = error.dot(&chol.solve(&error));
            nees_sum += nees;
            nees_count += 1;

            for axis in 0..3 {
                pooled += 1;
                if e_att[axis].abs() <= 3.0 * p[axis][axis].sqrt() {
                    contained += 1;
                }
            }
        }

        assert!(nees_count > 0, "seed {seed}: no steady-state samples");
        per_seed_nees.push(nees_sum / nees_count as f64);
    }

    // (a) Time-averaged 6-dof NEES per seed, averaged across seeds, must
    // lie in the loose consistency band [3.0, 10.2] (0.5x..1.7x dof = 6).
    let mean_nees = per_seed_nees.iter().sum::<f64>() / per_seed_nees.len() as f64;
    eprintln!("[mekf-mc] per-seed NEES {per_seed_nees:?} mean {mean_nees}");
    assert!(
        (3.0..=10.2).contains(&mean_nees),
        "mean NEES {mean_nees} outside [3.0, 10.2]; per-seed averages {per_seed_nees:?}"
    );

    // (b) Per-axis attitude 3-sigma containment pooled over seeds and
    // steady ticks must reach at least 0.97.
    let containment = contained as f64 / pooled as f64;
    assert!(
        containment >= 0.97,
        "3-sigma attitude containment {containment} below 0.97 \
         ({contained}/{pooled} samples)"
    );
}
