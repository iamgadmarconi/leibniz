//! M10 noisy range/bearing relative-navigation tests (owned by the
//! rpo-noisy-nav package). Public API only.
//!
//! The determinism contract is FROZEN: draws come only from the
//! `"rpo.nav.range_bearing"` substream of the run's master seed, each
//! in-range estimate consumes exactly four gaussians (range, bearing-1,
//! bearing-2, range-rate), and above-max-range estimates are truth
//! passthrough with ZERO draws.

use native_core::{
    adcs::estimation::AttitudeTruth,
    dynamics::rpo::{
        NoisyRangeBearingConfig, RelativeNavConfig, RelativeNavigation, RelativeState,
        build_relative_navigation,
    },
    math::numerics::quaternion::{QUAT_IDENTITY, quat_from_axis_angle},
    runtime::errors::LeibnizError,
};

const MU_KM3_S2: f64 = 398600.4418;
const RADIUS_KM: f64 = 7000.0;

/// Circular equatorial orbit state at phase angle `phase` (rad).
fn circular_state(radius_km: f64, phase: f64) -> ([f64; 3], [f64; 3]) {
    let v = (MU_KM3_S2 / radius_km).sqrt();
    let (s, c) = phase.sin_cos();
    ([radius_km * c, radius_km * s, 0.0], [-v * s, v * c, 0.0])
}

/// Chaser truth sample offset from the circular target by `offset_i_km`
/// and `offset_v_i_km_s` in inertial axes, with a non-trivial attitude.
fn chaser_truth(offset_i_km: [f64; 3], offset_v_i_km_s: [f64; 3]) -> AttitudeTruth {
    let (r_t, v_t) = circular_state(RADIUS_KM, 0.0);
    AttitudeTruth {
        t_s: 0.0,
        q_bi: quat_from_axis_angle([0.0, 1.0, 0.0], 0.3).unwrap(),
        omega_b_rad_s: [1e-3, -2e-3, 5e-4],
        wheel_momenta_nms: Vec::new(),
        gimbal_angles_rad: Vec::new(),
        position_i_km: [
            r_t[0] + offset_i_km[0],
            r_t[1] + offset_i_km[1],
            r_t[2] + offset_i_km[2],
        ],
        velocity_i_km_s: [
            v_t[0] + offset_v_i_km_s[0],
            v_t[1] + offset_v_i_km_s[1],
            v_t[2] + offset_v_i_km_s[2],
        ],
    }
}

fn target_state() -> ([f64; 3], [f64; 3]) {
    circular_state(RADIUS_KM, 0.0)
}

fn target_q() -> [f64; 4] {
    quat_from_axis_angle([0.0, 0.0, 1.0], -0.1).unwrap()
}

const TARGET_OMEGA: [f64; 3] = [2e-4, -1e-4, 3e-4];

fn base_config() -> NoisyRangeBearingConfig {
    NoisyRangeBearingConfig {
        sigma_range_km: 5e-3,
        sigma_range_rate_km_s: 1e-4,
        sigma_bearing_rad: 1e-3,
        bias_range_km: 2e-3,
        bias_range_rate_km_s: -5e-5,
        max_range_km: 50.0,
    }
}

fn build_noisy(
    config: NoisyRangeBearingConfig,
    master_seed: u64,
) -> Box<dyn RelativeNavigation> {
    build_relative_navigation(&RelativeNavConfig::NoisyRangeBearing(config), master_seed)
        .unwrap()
}

fn estimate(
    nav: &mut dyn RelativeNavigation,
    chaser: &AttitudeTruth,
) -> RelativeState {
    let (r_t, v_t) = target_state();
    nav.estimate(chaser, r_t, v_t, target_q(), TARGET_OMEGA).unwrap()
}

/// Exact relative truth from the same inputs `estimate` sees.
fn truth_state(chaser: &AttitudeTruth) -> RelativeState {
    let (r_t, v_t) = target_state();
    RelativeState::compute(
        r_t,
        v_t,
        chaser.position_i_km,
        chaser.velocity_i_km_s,
        target_q(),
        TARGET_OMEGA,
        chaser.q_bi,
        chaser.omega_b_rad_s,
    )
    .unwrap()
}

/// Scripted 200-tick chaser truth series: an in-range offset that varies
/// smoothly per tick.
fn scripted_chaser(tick: usize) -> AttitudeTruth {
    let k = tick as f64;
    chaser_truth(
        [
            1.0 + 0.01 * k,
            2.0 - 0.005 * k,
            0.5 + 0.002 * (k * 0.1).sin(),
        ],
        [1e-4, -2e-4 + 1e-6 * k, 5e-5],
    )
}

fn translational_bits(state: &RelativeState) -> Vec<u64> {
    let mut bits = Vec::with_capacity(8);
    bits.extend(state.position_lvlh_km.iter().map(|x| x.to_bits()));
    bits.extend(state.velocity_lvlh_km_s.iter().map(|x| x.to_bits()));
    bits.push(state.range_km.to_bits());
    bits.push(state.range_rate_km_s.to_bits());
    bits
}

fn assert_bitwise_equal(a: &RelativeState, b: &RelativeState) {
    assert_eq!(translational_bits(a), translational_bits(b));
    for i in 0..4 {
        assert_eq!(a.q_rel[i].to_bits(), b.q_rel[i].to_bits());
    }
    for i in 0..3 {
        assert_eq!(
            a.omega_rel_b_rad_s[i].to_bits(),
            b.omega_rel_b_rad_s[i].to_bits()
        );
    }
}

// -- 1. bit determinism -----------------------------------------------------

#[test]
fn same_master_seed_is_bit_identical_over_200_ticks() {
    let mut nav_a = build_noisy(base_config(), 42);
    let mut nav_b = build_noisy(base_config(), 42);
    for tick in 0..200 {
        let chaser = scripted_chaser(tick);
        let est_a = estimate(nav_a.as_mut(), &chaser);
        let est_b = estimate(nav_b.as_mut(), &chaser);
        assert_eq!(
            translational_bits(&est_a),
            translational_bits(&est_b),
            "tick {tick} diverged"
        );
    }
}

#[test]
fn different_master_seed_changes_first_estimate() {
    let chaser = scripted_chaser(0);
    let mut nav_a = build_noisy(base_config(), 42);
    let mut nav_b = build_noisy(base_config(), 43);
    let est_a = estimate(nav_a.as_mut(), &chaser);
    let est_b = estimate(nav_b.as_mut(), &chaser);
    assert_ne!(translational_bits(&est_a), translational_bits(&est_b));
}

// -- 2. zero-noise reduction --------------------------------------------------

#[test]
fn zero_sigma_zero_bias_recovers_truth_and_still_draws() {
    let zero = NoisyRangeBearingConfig {
        sigma_range_km: 0.0,
        sigma_range_rate_km_s: 0.0,
        sigma_bearing_rad: 0.0,
        bias_range_km: 0.0,
        bias_range_rate_km_s: 0.0,
        max_range_km: 50.0,
    };

    let chaser_1 = scripted_chaser(0);
    let chaser_2 = scripted_chaser(1);
    let truth_1 = truth_state(&chaser_1);

    let mut nav = build_noisy(zero.clone(), 7);
    let est_1 = estimate(nav.as_mut(), &chaser_1);

    // Range / range-rate exact; position is scale3(u, range), which must
    // match the truth position within 1e-15 relative per component.
    assert_eq!(est_1.range_km.to_bits(), truth_1.range_km.to_bits());
    assert_eq!(
        est_1.range_rate_km_s.to_bits(),
        truth_1.range_rate_km_s.to_bits()
    );
    for i in 0..3 {
        let scale = truth_1.position_lvlh_km[i].abs().max(1.0);
        assert!(
            (est_1.position_lvlh_km[i] - truth_1.position_lvlh_km[i]).abs()
                <= 1e-15 * scale,
            "position component {i}: {} vs {}",
            est_1.position_lvlh_km[i],
            truth_1.position_lvlh_km[i]
        );
        let scale_v = truth_1.velocity_lvlh_km_s[i].abs().max(1.0);
        assert!(
            (est_1.velocity_lvlh_km_s[i] - truth_1.velocity_lvlh_km_s[i]).abs()
                <= 1e-15 * scale_v,
            "velocity component {i}: {} vs {}",
            est_1.velocity_lvlh_km_s[i],
            truth_1.velocity_lvlh_km_s[i]
        );
    }

    // Draw consumption: the same nav at tick 2 (truth changed) must
    // bitwise match an independently seeded nav that also ran tick 1 —
    // both consumed exactly four draws at tick 1.
    let est_2 = estimate(nav.as_mut(), &chaser_2);
    let mut nav_fresh = build_noisy(zero, 7);
    let _ = estimate(nav_fresh.as_mut(), &chaser_1);
    let est_2_fresh = estimate(nav_fresh.as_mut(), &chaser_2);
    assert_bitwise_equal(&est_2, &est_2_fresh);
}

// -- 3. ensemble statistics ---------------------------------------------------

#[test]
fn ensemble_statistics_match_configured_sigmas_and_biases() {
    const N: usize = 4000;
    let config = base_config();
    let chaser = chaser_truth([1.0, 2.0, 0.5], [1e-4, -2e-4, 5e-5]);
    let truth = truth_state(&chaser);
    let u_true = {
        let inv = 1.0 / truth.range_km;
        [
            truth.position_lvlh_km[0] * inv,
            truth.position_lvlh_km[1] * inv,
            truth.position_lvlh_km[2] * inv,
        ]
    };

    let mut range_errors = Vec::with_capacity(N);
    let mut rate_errors = Vec::with_capacity(N);
    let mut angle_sq_sum = 0.0;
    for k in 0..N {
        let mut nav = build_noisy(config.clone(), k as u64);
        let est = estimate(nav.as_mut(), &chaser);
        range_errors.push(est.range_km - truth.range_km);
        rate_errors.push(est.range_rate_km_s - truth.range_rate_km_s);
        let u_noisy = {
            let inv = 1.0 / est.range_km;
            [
                est.position_lvlh_km[0] * inv,
                est.position_lvlh_km[1] * inv,
                est.position_lvlh_km[2] * inv,
            ]
        };
        let cos = (u_noisy[0] * u_true[0] + u_noisy[1] * u_true[1] + u_noisy[2] * u_true[2])
            .clamp(-1.0, 1.0);
        angle_sq_sum += cos.acos().powi(2);
    }

    let n = N as f64;
    let mean = |xs: &[f64]| xs.iter().sum::<f64>() / n;
    let std = |xs: &[f64], m: f64| {
        (xs.iter().map(|x| (x - m) * (x - m)).sum::<f64>() / (n - 1.0)).sqrt()
    };

    // Range: mean recovers the bias within 4 sigma / sqrt(N); std of the
    // debiased error within 5 percent of sigma_range_km.
    let range_mean = mean(&range_errors);
    assert!(
        (range_mean - config.bias_range_km).abs() <= 4.0 * config.sigma_range_km / n.sqrt(),
        "range bias recovery: mean {range_mean}, bias {}",
        config.bias_range_km
    );
    let range_std = std(&range_errors, range_mean);
    assert!(
        (range_std - config.sigma_range_km).abs() <= 0.05 * config.sigma_range_km,
        "range std {range_std} vs sigma {}",
        config.sigma_range_km
    );

    // Range rate: mean recovers the bias; std within 5 percent of sigma.
    let rate_mean = mean(&rate_errors);
    assert!(
        (rate_mean - config.bias_range_rate_km_s).abs()
            <= 4.0 * config.sigma_range_rate_km_s / n.sqrt(),
        "range-rate bias recovery: mean {rate_mean}, bias {}",
        config.bias_range_rate_km_s
    );
    let rate_std = std(&rate_errors, rate_mean);
    assert!(
        (rate_std - config.sigma_range_rate_km_s).abs()
            <= 0.05 * config.sigma_range_rate_km_s,
        "range-rate std {rate_std} vs sigma {}",
        config.sigma_range_rate_km_s
    );

    // Bearing: two independent transverse gaussians, so the angular error
    // RMS is sqrt(2) times sigma_bearing_rad within 5 percent.
    let angle_rms = (angle_sq_sum / n).sqrt();
    let expected = std::f64::consts::SQRT_2 * config.sigma_bearing_rad;
    assert!(
        (angle_rms - expected).abs() <= 0.05 * expected,
        "bearing RMS {angle_rms} vs expected {expected}"
    );
}

// -- 3b. vector/scalar self-consistency --------------------------------------

/// The noisy estimate's VECTOR state is exactly consistent with its
/// SCALAR channels: the radial velocity along the stored (noisy) line of
/// sight equals the stored range_rate_km_s. Bearing noise must not leak
/// into the radial velocity — with sigma_bearing 1e-3 rad and transverse
/// relative speeds of order 1e-3 km/s a leak would be ~1e-6 km/s, far
/// above the float tolerance asserted here (and above tight configured
/// range-rate sigmas).
#[test]
fn noisy_velocity_radial_component_matches_the_range_rate_channel() {
    let mut nav = build_noisy(base_config(), 314);
    for tick in 0..200 {
        let chaser = scripted_chaser(tick);
        let est = estimate(nav.as_mut(), &chaser);
        let u = {
            let inv = 1.0
                / (est.position_lvlh_km[0].powi(2)
                    + est.position_lvlh_km[1].powi(2)
                    + est.position_lvlh_km[2].powi(2))
                .sqrt();
            [
                est.position_lvlh_km[0] * inv,
                est.position_lvlh_km[1] * inv,
                est.position_lvlh_km[2] * inv,
            ]
        };
        let radial_rate = est.velocity_lvlh_km_s[0] * u[0]
            + est.velocity_lvlh_km_s[1] * u[1]
            + est.velocity_lvlh_km_s[2] * u[2];
        assert!(
            (radial_rate - est.range_rate_km_s).abs() <= 1e-12,
            "tick {tick}: radial velocity {radial_rate} km/s must equal the \
             range_rate channel {} km/s (bearing noise leaked into the \
             radial velocity)",
            est.range_rate_km_s,
        );
    }
}

// -- 4. max-range handover ------------------------------------------------------

#[test]
fn above_max_range_is_truth_passthrough_with_zero_draws() {
    let config = NoisyRangeBearingConfig {
        max_range_km: 5.0,
        ..base_config()
    };
    let far = chaser_truth([8.0, 6.0, 0.0], [1e-4, -2e-4, 5e-5]); // range 10 km
    let near = chaser_truth([1.0, 2.0, 0.5], [1e-4, -2e-4, 5e-5]);

    // Above-range estimate is the truth, bitwise, in ALL fields.
    let mut nav = build_noisy(config.clone(), 99);
    let est_far = estimate(nav.as_mut(), &far);
    let truth_far = truth_state(&far);
    assert!(truth_far.range_km > config.max_range_km);
    assert_bitwise_equal(&est_far, &truth_far);

    // Zero draws consumed above range: the next below-range estimate is
    // bit-identical to a fresh nav's first below-range estimate.
    let est_near_after_far = estimate(nav.as_mut(), &near);
    let mut nav_fresh = build_noisy(config, 99);
    let est_near_fresh = estimate(nav_fresh.as_mut(), &near);
    assert_bitwise_equal(&est_near_after_far, &est_near_fresh);
}

// -- 5. attitude passthrough ------------------------------------------------------

#[test]
fn relative_attitude_is_truth_passthrough_in_every_case() {
    let config = NoisyRangeBearingConfig {
        max_range_km: 5.0,
        ..base_config()
    };
    let mut nav = build_noisy(config, 5);
    for chaser in [
        chaser_truth([1.0, 2.0, 0.5], [1e-4, -2e-4, 5e-5]), // in range (noisy)
        chaser_truth([8.0, 6.0, 0.0], [1e-4, -2e-4, 5e-5]), // above range
        chaser_truth([0.1, -0.2, 0.05], [0.0, 0.0, 0.0]),   // close in
    ] {
        let est = estimate(nav.as_mut(), &chaser);
        let truth = truth_state(&chaser);
        for i in 0..4 {
            assert_eq!(est.q_rel[i].to_bits(), truth.q_rel[i].to_bits());
        }
        for i in 0..3 {
            assert_eq!(
                est.omega_rel_b_rad_s[i].to_bits(),
                truth.omega_rel_b_rad_s[i].to_bits()
            );
        }
    }
}

// -- 6. validation ---------------------------------------------------------------

#[test]
fn validation_rejects_bad_configs() {
    let cases = [
        NoisyRangeBearingConfig {
            sigma_range_km: -1e-3,
            ..base_config()
        },
        NoisyRangeBearingConfig {
            sigma_range_rate_km_s: f64::NAN,
            ..base_config()
        },
        NoisyRangeBearingConfig {
            sigma_bearing_rad: 0.5,
            ..base_config()
        },
        NoisyRangeBearingConfig {
            sigma_bearing_rad: 0.7,
            ..base_config()
        },
        NoisyRangeBearingConfig {
            bias_range_km: f64::NAN,
            ..base_config()
        },
        NoisyRangeBearingConfig {
            bias_range_rate_km_s: f64::INFINITY,
            ..base_config()
        },
        NoisyRangeBearingConfig {
            max_range_km: 0.0,
            ..base_config()
        },
    ];
    for (i, config) in cases.into_iter().enumerate() {
        assert!(
            matches!(config.validate(), Err(LeibnizError::Validation(_))),
            "case {i} unexpectedly validated"
        );
        assert!(
            matches!(
                RelativeNavConfig::NoisyRangeBearing(config).validate(),
                Err(LeibnizError::Validation(_))
            ),
            "enum case {i} unexpectedly validated"
        );
    }

    // The base config validates through both surfaces.
    base_config().validate().unwrap();
    RelativeNavConfig::NoisyRangeBearing(base_config())
        .validate()
        .unwrap();
}

#[test]
fn builder_produces_noisy_range_bearing_nav_id() {
    let nav =
        build_relative_navigation(&RelativeNavConfig::NoisyRangeBearing(base_config()), 0)
            .unwrap();
    assert_eq!(nav.nav_id(), "noisy_range_bearing");
}

// -- regression safety -------------------------------------------------------------

#[test]
fn truth_navigation_ignores_master_seed_and_echoes_truth() {
    let chaser = chaser_truth([1.0, 2.0, 0.5], [1e-4, -2e-4, 5e-5]);
    let truth = truth_state(&chaser);
    for seed in [0_u64, 42, u64::MAX] {
        let mut nav = build_relative_navigation(&RelativeNavConfig::Truth, seed).unwrap();
        assert_eq!(nav.nav_id(), "truth");
        let est = estimate(nav.as_mut(), &chaser);
        assert_bitwise_equal(&est, &truth);
    }
}

#[test]
fn degenerate_los_uses_conventional_radial_axis() {
    // Chaser exactly on the target: zero LVLH position, u = [1, 0, 0].
    let config = NoisyRangeBearingConfig {
        bias_range_km: 1e-3,
        ..base_config()
    };
    let chaser = AttitudeTruth {
        t_s: 0.0,
        q_bi: QUAT_IDENTITY,
        omega_b_rad_s: [0.0; 3],
        wheel_momenta_nms: Vec::new(),
        gimbal_angles_rad: Vec::new(),
        position_i_km: target_state().0,
        velocity_i_km_s: target_state().1,
    };
    let mut nav = build_noisy(config, 11);
    let est = estimate(nav.as_mut(), &chaser);
    // Noisy range floors at a physical minimum and the direction is a
    // small-angle corruption of [1, 0, 0], so x dominates.
    assert!(est.range_km > 0.0);
    assert!(est.position_lvlh_km[0] > 0.0);
    assert!(est.position_lvlh_km[0].abs() > est.position_lvlh_km[1].abs());
    assert!(est.position_lvlh_km[0].abs() > est.position_lvlh_km[2].abs());
}
