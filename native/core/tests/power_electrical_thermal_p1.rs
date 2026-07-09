//! P1 milestone guards — flat-plate array thermal model
//! (`power/electrical/thermal.rs`): radiative-equilibrium temperature,
//! the exact-factorization first-order lag (tau evaluated at the
//! step-start temperature), the exponential ZOH step, and an
//! INDEPENDENT RK4 integration of the quartic ODE as the physics
//! oracle (eclipse cooling included).
//!
//! Test names are frozen for the P1 docs matrix rows. Fully
//! deterministic: no RNG, no SPICE, no Context.

use native_core::analysis::LeibnizError;
use native_core::power::electrical::{FlatPlateThermalModel, STEFAN_BOLTZMANN_W_M2_K4};

/// Reference parameters shared by the P1 thermal tests.
const ABSORPTIVITY: f64 = 0.92;
const EMISSIVITY_EFFECTIVE: f64 = 1.7;
const SINK_TEMPERATURE_K: f64 = 3.0;
const AREAL_HEAT_CAPACITY_J_PER_M2_K: f64 = 8000.0;
const INCIDENT_FLUX_W_M2: f64 = 1200.0;

fn reference_model() -> FlatPlateThermalModel {
    FlatPlateThermalModel::new(
        ABSORPTIVITY,
        EMISSIVITY_EFFECTIVE,
        SINK_TEMPERATURE_K,
        AREAL_HEAT_CAPACITY_J_PER_M2_K,
    )
    .expect("reference thermal model should build")
}

fn rel_err(actual: f64, expected: f64) -> f64 {
    (actual - expected).abs() / expected.abs()
}

/// Test-side replay of the documented frozen formulas, computed from
/// the same public constant (a WIRING pin — the independent physics
/// oracle is `rk4_reference` below).
fn oracle_t_eq(q_inc: f64) -> f64 {
    ((ABSORPTIVITY * q_inc) / (EMISSIVITY_EFFECTIVE * STEFAN_BOLTZMANN_W_M2_K4)
        + SINK_TEMPERATURE_K.powi(4))
    .powf(0.25)
}

fn oracle_tau(t_k: f64, t_eq_k: f64) -> f64 {
    AREAL_HEAT_CAPACITY_J_PER_M2_K
        / (EMISSIVITY_EFFECTIVE
            * STEFAN_BOLTZMANN_W_M2_K4
            * (t_k + t_eq_k)
            * (t_k * t_k + t_eq_k * t_eq_k))
}

/// INDEPENDENT physics oracle: classical RK4 integration of the
/// module's stated quartic energy-balance ODE
/// `C * dT/dt = alpha * q_inc + eps_eff * sigma * T_sink^4
///            - eps_eff * sigma * T^4`
/// with `substeps` sub-steps over `dt_s`. Shares NO expression with the
/// implementation's equilibrium / time-constant / exponential-step
/// formulas — only the ODE statement and the public constant.
fn rk4_reference(
    model: &FlatPlateThermalModel,
    t0_k: f64,
    q_inc_w_m2: f64,
    dt_s: f64,
    substeps: usize,
) -> f64 {
    let radiation = model.emissivity_effective() * STEFAN_BOLTZMANN_W_M2_K4;
    let absorbed_w_m2 =
        model.absorptivity() * q_inc_w_m2 + radiation * model.sink_temperature_k().powi(4);
    let rate =
        |t: f64| (absorbed_w_m2 - radiation * t.powi(4)) / model.areal_heat_capacity_j_per_m2_k();
    let h = dt_s / substeps as f64;
    let mut t = t0_k;
    for _ in 0..substeps {
        let k1 = rate(t);
        let k2 = rate(t + 0.5 * h * k1);
        let k3 = rate(t + 0.5 * h * k2);
        let k4 = rate(t + h * k3);
        t += h * (k1 + 2.0 * k2 + 2.0 * k3 + k4) / 6.0;
    }
    t
}

/// (1) MILESTONE KEY TEST: one exponential ZOH step from 250 K over
/// 60 s matches the independently computed closed form
/// `T_eq + (T0 - T_eq) * exp(-dt/tau)` within 1e-12 relative, with
/// `T_eq` and `tau` also recomputed test-side from the documented
/// formulas using the same public constant (`tau` evaluated at the
/// step-START temperature per the frozen contract). The PHYSICS of the
/// step (not just the wiring) is pinned by the RK4-reference tests (2)
/// and (2b).
#[test]
fn thermal_exponential_step_matches_closed_form_1e_minus_12() {
    let model = reference_model();
    let t0_k = 250.0;
    let dt_s = 60.0;

    let t_eq = oracle_t_eq(INCIDENT_FLUX_W_M2);
    let tau = oracle_tau(t0_k, t_eq);
    let expected = t_eq + (t0_k - t_eq) * (-dt_s / tau).exp();

    let actual = model.step_temperature_k(t0_k, INCIDENT_FLUX_W_M2, dt_s);
    assert!(
        rel_err(actual, expected) <= 1e-12,
        "one-step ZOH update off closed form: actual {actual}, expected {expected}"
    );
}

/// (2) INDEPENDENT PHYSICS ORACLE — eclipse cooling. From the sunlit
/// equilibrium, a 35-step 60 s march at zero flux (a 35 min LEO
/// eclipse over the 3 K sink) must track the fine-substep RK4
/// integration of the quartic ODE within 1e-2 relative at EVERY step,
/// and must actually cool by more than 100 K overall. This is the
/// regime a target-equilibrium tau linearization gets wrong by five
/// orders of magnitude (0.0009 K of cooling in 35 min); the RK4 oracle
/// shares no expression with the implementation.
#[test]
fn eclipse_cooling_march_tracks_quartic_rk4_reference() {
    let model = reference_model();
    let t_start_k = model.equilibrium_temperature_k(INCIDENT_FLUX_W_M2);
    let dt_s = 60.0;

    let mut t_impl_k = t_start_k;
    let mut t_ref_k = t_start_k;
    for step in 0..35 {
        t_impl_k = model.step_temperature_k(t_impl_k, 0.0, dt_s);
        t_ref_k = rk4_reference(&model, t_ref_k, 0.0, dt_s, 200);
        assert!(
            rel_err(t_impl_k, t_ref_k) <= 1e-2,
            "eclipse cooling off the RK4 quartic reference at step {step}: \
             impl {t_impl_k}, rk4 {t_ref_k}"
        );
    }
    assert!(
        t_start_k - t_impl_k > 100.0,
        "35 min of eclipse over a 3 K sink must cool by well over 100 K \
         (started {t_start_k}, ended {t_impl_k})"
    );
}

/// (2b) Single-step accuracy against the RK4 quartic reference across
/// heating AND cooling regimes: one 60 s ZOH step from 100 / 250 /
/// 400 K and from the sunlit equilibrium, under full sun and in
/// eclipse, stays within 5e-3 relative of the 2000-substep RK4
/// reference (the tau-frozen-within-step linearization error bound; a
/// target-equilibrium tau is off by 2.5e-2 or more on the eclipse
/// cases); heating from 0 K works (temperature rises) and lands
/// within 5e-2.
#[test]
fn single_step_matches_quartic_rk4_within_linearization_error() {
    let model = reference_model();
    let dt_s = 60.0;
    let t_sunlit_eq_k = model.equilibrium_temperature_k(INCIDENT_FLUX_W_M2);

    for &(t0_k, q_inc) in &[
        (100.0, 0.0),
        (250.0, 0.0),
        (t_sunlit_eq_k, 0.0),
        (400.0, 0.0),
        (100.0, INCIDENT_FLUX_W_M2),
        (250.0, INCIDENT_FLUX_W_M2),
        (400.0, INCIDENT_FLUX_W_M2),
    ] {
        let stepped = model.step_temperature_k(t0_k, q_inc, dt_s);
        let reference = rk4_reference(&model, t0_k, q_inc, dt_s, 2000);
        assert!(
            rel_err(stepped, reference) <= 5e-3,
            "single step off RK4 at T0 {t0_k}, q {q_inc}: impl {stepped}, rk4 {reference}"
        );
    }

    // Heating from absolute zero: the exact-factorization tau stays
    // finite (denominator ~ T_eq^3), so the plate heats up.
    let from_zero = model.step_temperature_k(0.0, INCIDENT_FLUX_W_M2, dt_s);
    let reference = rk4_reference(&model, 0.0, INCIDENT_FLUX_W_M2, dt_s, 2000);
    assert!(from_zero > 0.0, "a sunlit plate at 0 K must heat up");
    assert!(
        rel_err(from_zero, reference) <= 5e-2,
        "heating from 0 K off RK4: impl {from_zero}, rk4 {reference}"
    );
}

/// (3) Equilibrium is a bit-exact fixed point: stepping from the
/// model's own equilibrium returns it exactly (the difference term is
/// exactly 0), for several step sizes.
#[test]
fn equilibrium_is_a_fixed_point() {
    let model = reference_model();
    let t_eq = model.equilibrium_temperature_k(INCIDENT_FLUX_W_M2);
    for dt_s in [0.0, 1.0, 60.0, 3600.0, 86400.0] {
        let stepped = model.step_temperature_k(t_eq, INCIDENT_FLUX_W_M2, dt_s);
        assert_eq!(
            stepped.to_bits(),
            t_eq.to_bits(),
            "equilibrium not a bit-exact fixed point at dt {dt_s}"
        );
    }
}

/// (4) From T0 below AND above T_eq, successive steps approach the
/// equilibrium monotonically: the sign of (T - T_eq) never flips and
/// the magnitude strictly decreases (until it hits exactly 0), landing
/// within 1e-9 after enough steps. Deterministic loop, no tolerance
/// games.
#[test]
fn march_converges_monotonically_to_equilibrium() {
    let model = reference_model();
    let t_eq = model.equilibrium_temperature_k(INCIDENT_FLUX_W_M2);
    let dt_s = 60.0;

    for t0_k in [250.0, 400.0] {
        let initial_sign = (t0_k - t_eq).signum();
        let mut t_k = t0_k;
        let mut prev_diff = t0_k - t_eq;
        for step in 0..500 {
            let next = model.step_temperature_k(t_k, INCIDENT_FLUX_W_M2, dt_s);
            if next == t_k {
                // Converged to the floating-point fixed point (within a
                // few ulp of T_eq): the exponential update reproduces
                // the state bit-exactly, so the march has landed.
                break;
            }
            t_k = next;
            let diff = t_k - t_eq;
            if diff != 0.0 {
                assert_eq!(
                    diff.signum(),
                    initial_sign,
                    "sign of (T - T_eq) flipped at step {step} from T0 {t0_k}"
                );
            }
            assert!(
                diff.abs() < prev_diff.abs(),
                "|T - T_eq| did not strictly decrease at step {step} from T0 {t0_k}: \
                 prev {prev_diff}, now {diff}"
            );
            prev_diff = diff;
        }
        assert!(
            (t_k - t_eq).abs() <= 1e-9,
            "march from T0 {t0_k} did not land within 1e-9 of T_eq: T {t_k}, T_eq {t_eq}"
        );
    }
}

/// (5) Zero flux: the equilibrium is the sink temperature within 1e-12
/// relative (quartic root round-trip); the fully degenerate sink 0.0
/// case gives equilibrium 0.0 and an infinite time constant ONLY at
/// the true no-relaxation point (plate already at 0 K); a HOT plate
/// over the deep-space sink must still COOL — one 60 s step from 250 K
/// drops and tracks the RK4 quartic reference within 2e-3 relative
/// (the regression pin for the eclipse-cooling infinite-hold defect).
#[test]
fn zero_flux_equilibrium_is_sink_temperature() {
    let warm_sink = FlatPlateThermalModel::new(
        ABSORPTIVITY,
        EMISSIVITY_EFFECTIVE,
        150.0,
        AREAL_HEAT_CAPACITY_J_PER_M2_K,
    )
    .expect("warm-sink model should build");
    assert!(
        rel_err(warm_sink.equilibrium_temperature_k(0.0), 150.0) <= 1e-12,
        "zero-flux equilibrium should round-trip to the sink temperature"
    );

    let deep_space = FlatPlateThermalModel::new(
        ABSORPTIVITY,
        EMISSIVITY_EFFECTIVE,
        0.0,
        AREAL_HEAT_CAPACITY_J_PER_M2_K,
    )
    .expect("deep-space model should build");
    let t_eq = deep_space.equilibrium_temperature_k(0.0);
    assert_eq!(t_eq, 0.0, "sink 0 and flux 0 equilibrium must be 0.0");

    // The ONLY no-relaxation point: plate AND equilibrium both at 0 K.
    assert_eq!(
        deep_space.time_constant_s(0.0, t_eq),
        f64::INFINITY,
        "plate at 0 K over a 0 K equilibrium must give an infinite time constant"
    );
    assert_eq!(
        deep_space.step_temperature_k(0.0, 0.0, 60.0).to_bits(),
        0.0f64.to_bits(),
        "the degenerate 0 K plate must hold bit-exactly"
    );

    // A hot plate radiating into deep space MUST cool: finite tau
    // (evaluated at the plate temperature) and an RK4-consistent drop.
    let t0_k = 250.0;
    let tau = deep_space.time_constant_s(t0_k, t_eq);
    assert!(
        tau.is_finite() && tau > 0.0,
        "a 250 K plate over deep space must have a finite positive tau, got {tau}"
    );
    let stepped = deep_space.step_temperature_k(t0_k, 0.0, 60.0);
    assert!(
        stepped < t0_k,
        "a 250 K plate over the 0 K deep-space sink must cool, got {stepped}"
    );
    let reference = rk4_reference(&deep_space, t0_k, 0.0, 60.0, 2000);
    assert!(
        rel_err(stepped, reference) <= 2e-3,
        "deep-space cooling step off RK4: impl {stepped}, rk4 {reference}"
    );
}

/// (6) Fail-soft hot path: negative and NaN flux are treated as 0.0
/// (equilibrium equals the sink-only value bit-exactly); a NaN
/// temperature into the step returns unchanged per the guard; and no
/// method ever returns NaN for finite non-negative inputs.
#[test]
fn fail_soft_inputs() {
    let model = reference_model();
    let sink_only = model.equilibrium_temperature_k(0.0);
    for bad_flux in [-1.0, -1200.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert_eq!(
            model.equilibrium_temperature_k(bad_flux).to_bits(),
            sink_only.to_bits(),
            "flux {bad_flux} must fail-soft to the sink-only equilibrium"
        );
    }

    // NaN temperature into the step comes back unchanged (still NaN).
    assert!(
        model
            .step_temperature_k(f64::NAN, INCIDENT_FLUX_W_M2, 60.0)
            .is_nan(),
        "NaN temperature must pass through the step guard unchanged"
    );

    // No method returns NaN for finite non-negative inputs.
    for q_inc in [0.0, 1.0, 500.0, 1361.0, 5000.0] {
        let t_eq = model.equilibrium_temperature_k(q_inc);
        assert!(t_eq.is_finite(), "equilibrium NaN/inf at flux {q_inc}");
        for t_k in [0.0, 3.0, 250.0, 400.0] {
            let tau = model.time_constant_s(t_k, t_eq);
            assert!(!tau.is_nan(), "time constant NaN at T {t_k}, flux {q_inc}");
            for dt_s in [0.0, 60.0, 3600.0] {
                let stepped = model.step_temperature_k(t_k, q_inc, dt_s);
                assert!(
                    !stepped.is_nan(),
                    "step NaN at T {t_k}, flux {q_inc}, dt {dt_s}"
                );
            }
        }
    }
}

/// (7) The time constant reduces at `t_k == t_eq` to the classical
/// equilibrium linearization `C / (4 * eps_eff * sigma * T_eq^3)`
/// within 1e-12 relative (the exact factorization subsumes it), is
/// positive and finite, and away from equilibrium matches the
/// hand-computed exact-factorization form
/// `C / (eps_eff * sigma * (t + t_eq) * (t^2 + t_eq^2))`.
#[test]
fn time_constant_matches_hand_formula() {
    let model = reference_model();
    let t_eq = model.equilibrium_temperature_k(INCIDENT_FLUX_W_M2);

    // At equilibrium: the classical 4*T_eq^3 linearization, recovered
    // exactly by the factorization ((2*T_eq)*(2*T_eq^2) = 4*T_eq^3).
    let tau_eq = model.time_constant_s(t_eq, t_eq);
    assert!(
        tau_eq.is_finite() && tau_eq > 0.0,
        "tau at equilibrium must be positive finite"
    );
    let expected_eq = AREAL_HEAT_CAPACITY_J_PER_M2_K
        / (4.0 * EMISSIVITY_EFFECTIVE * STEFAN_BOLTZMANN_W_M2_K4 * t_eq.powi(3));
    assert!(
        rel_err(tau_eq, expected_eq) <= 1e-12,
        "equilibrium tau off the classical linearization: actual {tau_eq}, \
         expected {expected_eq}"
    );

    // Away from equilibrium: the exact-factorization hand formula.
    let t_k = 250.0;
    let tau = model.time_constant_s(t_k, t_eq);
    assert!(tau.is_finite() && tau > 0.0, "tau must be positive finite");
    let expected = AREAL_HEAT_CAPACITY_J_PER_M2_K
        / (EMISSIVITY_EFFECTIVE
            * STEFAN_BOLTZMANN_W_M2_K4
            * (t_k + t_eq)
            * (t_k * t_k + t_eq * t_eq));
    assert!(
        rel_err(tau, expected) <= 1e-12,
        "time constant off hand formula: actual {tau}, expected {expected}"
    );
}

/// (8) Constructor validation: out-of-range absorptivity, emissivity,
/// sink temperature, and heat capacity are each rejected with a
/// `LeibnizError::Validation` naming the field; boundary values
/// (absorptivity 1.0, emissivity 2.0, sink 0.0) construct fine.
#[test]
fn validation_rejections() {
    let assert_validation_names = |result: Result<FlatPlateThermalModel, LeibnizError>,
                                   field: &str,
                                   case: &str| {
        match result {
            Err(LeibnizError::Validation(msg)) => assert!(
                msg.contains(field),
                "validation message for {case} must name '{field}', got: {msg}"
            ),
            other => panic!("{case} must fail validation, got {other:?}"),
        }
    };

    let ok_e = EMISSIVITY_EFFECTIVE;
    let ok_s = SINK_TEMPERATURE_K;
    let ok_c = AREAL_HEAT_CAPACITY_J_PER_M2_K;

    for bad_absorptivity in [0.0, 1.5, f64::NAN] {
        assert_validation_names(
            FlatPlateThermalModel::new(bad_absorptivity, ok_e, ok_s, ok_c),
            "absorptivity",
            "out-of-range absorptivity",
        );
    }
    for bad_emissivity in [0.0, 2.5] {
        assert_validation_names(
            FlatPlateThermalModel::new(ABSORPTIVITY, bad_emissivity, ok_s, ok_c),
            "emissivity_effective",
            "out-of-range emissivity_effective",
        );
    }
    assert_validation_names(
        FlatPlateThermalModel::new(ABSORPTIVITY, ok_e, -1.0, ok_c),
        "sink_temperature_k",
        "negative sink temperature",
    );
    assert_validation_names(
        FlatPlateThermalModel::new(ABSORPTIVITY, ok_e, ok_s, 0.0),
        "areal_heat_capacity_j_per_m2_k",
        "zero heat capacity",
    );

    // Boundary acceptances.
    let boundary = FlatPlateThermalModel::new(1.0, 2.0, 0.0, ok_c)
        .expect("absorptivity 1.0, emissivity 2.0, sink 0.0 must construct");
    assert_eq!(boundary.absorptivity(), 1.0);
    assert_eq!(boundary.emissivity_effective(), 2.0);
    assert_eq!(boundary.sink_temperature_k(), 0.0);
    assert_eq!(boundary.areal_heat_capacity_j_per_m2_k(), ok_c);
}

/// (9) Bit determinism: replaying the 100-step march of test (2) gives
/// a `to_bits`-identical temperature trajectory.
#[test]
fn thermal_step_is_bit_deterministic() {
    let march = || -> Vec<u64> {
        let model = reference_model();
        let mut t_k = 250.0;
        let mut trajectory = Vec::with_capacity(100);
        for _ in 0..100 {
            t_k = model.step_temperature_k(t_k, INCIDENT_FLUX_W_M2, 60.0);
            trajectory.push(t_k.to_bits());
        }
        trajectory
    };
    assert_eq!(
        march(),
        march(),
        "thermal march replay must be bit-identical"
    );
}
