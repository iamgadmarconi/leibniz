//! M9 RPO translational guidance tests (owned by the rpo-guidance-core
//! package): Hablani glideslope reference profile, hold-point delta-v vs
//! the analytic station-keeping budget, CW equilibrium holds, fly-around
//! injection, transfer-to-hold targeting, profiled approach rates,
//! validation rejections, registry coverage, and bit-exact determinism.
//!
//! All guidance is driven purely inside the CW model (CW-in-CW): impulses
//! add to the velocity, velocity setpoints replace it, then the state
//! coasts one tick with `CwModel::propagate`.

use native_core::{
    dynamics::rpo::{
        ApproachProfile, CwModel, GlideslopeImpulseCount, PhaseActivation, RelativeMotionModel,
        RelativeState, TranslationalCommand, TranslationalGuidance, TranslationalGuidanceConfig,
        TranslationalGuidanceContext, TranslationalGuidanceRegistry,
        glideslope::{GlideslopeContinuousGuidance, GlideslopeImpulsiveGuidance},
        glideslope_duration, glideslope_range_at,
    },
    runtime::errors::LeibnizError,
};

const MU_KM3_S2: f64 = 398600.4418;
const A_KM: f64 = 7000.0;

/// Bit-frozen total delta-v (km/s) of the Hablani reference case
/// (regression lock; see
/// `hablani_glideslope_matches_exponential_profile_and_stays_on_line`).
const HABLANI_TOTAL_DV_KM_S_BITS: u64 = 0x3F7610746860A297;

fn cw_model() -> CwModel {
    CwModel::from_mu_and_radius(MU_KM3_S2, A_KM).expect("valid CW model")
}

fn period_s(cw: &CwModel) -> f64 {
    2.0 * std::f64::consts::PI / cw.mean_motion_rad_s()
}

fn norm3(v: [f64; 3]) -> f64 {
    (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()
}

fn sub3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

/// Build a translational-only `RelativeState` directly from an LVLH state
/// vector (attitude fields take neutral values).
fn relative_from(state: [f64; 6]) -> RelativeState {
    let position = [state[0], state[1], state[2]];
    let velocity = [state[3], state[4], state[5]];
    let range = norm3(position);
    let range_rate = if range > 1e-12 {
        dot3(position, velocity) / range
    } else {
        0.0
    };
    RelativeState {
        position_lvlh_km: position,
        velocity_lvlh_km_s: velocity,
        range_km: range,
        range_rate_km_s: range_rate,
        q_rel: [1.0, 0.0, 0.0, 0.0],
        omega_rel_b_rad_s: [0.0; 3],
    }
}

/// One recorded control tick: time, the state BEFORE the command applied,
/// and the emitted command.
struct TickRecord {
    t_s: f64,
    state_before: [f64; 6],
    command: TranslationalCommand,
}

/// Closed CW-in-CW simulation of a guidance law at fixed tick length.
struct SimRun {
    ticks: Vec<TickRecord>,
    /// `(t_s, dv_lvlh_km_s)` per emitted impulse, in order.
    impulses: Vec<(f64, [f64; 3])>,
    /// Accumulated |dv| over impulses AND setpoint corrections, km/s.
    total_dv_km_s: f64,
    final_state: [f64; 6],
}

fn run_sim(
    cw: &CwModel,
    guidance: &mut dyn TranslationalGuidance,
    state0: [f64; 6],
    dt_s: f64,
    n_ticks: usize,
) -> SimRun {
    let mut state = state0;
    let mut ticks = Vec::with_capacity(n_ticks);
    let mut impulses = Vec::new();
    let mut total_dv = 0.0;
    for i in 0..n_ticks {
        let t = i as f64 * dt_s;
        let relative = relative_from(state);
        let ctx = TranslationalGuidanceContext {
            t_s: t,
            phase_elapsed_s: t,
            control_dt_s: dt_s,
            relative: &relative,
        };
        let command = guidance.command(&ctx).expect("guidance command");
        ticks.push(TickRecord {
            t_s: t,
            state_before: state,
            command,
        });
        match command {
            TranslationalCommand::Coast => {}
            TranslationalCommand::Impulse { dv_lvlh_km_s } => {
                state[3] += dv_lvlh_km_s[0];
                state[4] += dv_lvlh_km_s[1];
                state[5] += dv_lvlh_km_s[2];
                total_dv += norm3(dv_lvlh_km_s);
                impulses.push((t, dv_lvlh_km_s));
            }
            TranslationalCommand::VelocitySetpoint { v_lvlh_km_s } => {
                let dv = [
                    v_lvlh_km_s[0] - state[3],
                    v_lvlh_km_s[1] - state[4],
                    v_lvlh_km_s[2] - state[5],
                ];
                total_dv += norm3(dv);
                state[3] = v_lvlh_km_s[0];
                state[4] = v_lvlh_km_s[1];
                state[5] = v_lvlh_km_s[2];
            }
        }
        state = cw.propagate(&state, dt_s).expect("CW coast");
    }
    SimRun {
        ticks,
        impulses,
        total_dv_km_s: total_dv,
        final_state: state,
    }
}

fn activation_at(state: [f64; 6]) -> PhaseActivation {
    PhaseActivation {
        t_activation_s: 0.0,
        state_lvlh_at_activation: state,
    }
}

/// Hablani reference-case parameters (shared by the profile and
/// determinism tests).
struct HablaniCase {
    start: [f64; 6],
    target: [f64; 3],
    rho_dot_0: f64,
    rho_dot_t: f64,
    impulse_count: GlideslopeImpulseCount,
    dt_s: f64,
}

fn hablani_case() -> HablaniCase {
    HablaniCase {
        start: [0.0, -2.0, 0.0, 0.0, 0.0, 0.0],
        target: [0.0, -0.1, 0.0],
        rho_dot_0: -2e-3,
        rho_dot_t: -1e-4,
        impulse_count: GlideslopeImpulseCount::new(8).expect("valid impulse count"),
        dt_s: 1.0,
    }
}

fn run_hablani(case: &HablaniCase) -> SimRun {
    let cw = cw_model();
    let config = TranslationalGuidanceConfig::GlideslopeImpulsive {
        target_lvlh_km: case.target,
        rho_dot_0_km_s: case.rho_dot_0,
        rho_dot_t_km_s: case.rho_dot_t,
        impulse_count: case.impulse_count,
    };
    let mut guidance =
        TranslationalGuidanceRegistry::build(&config, &cw, &activation_at(case.start), case.dt_s)
            .expect("glideslope build");
    assert_eq!(guidance.mode_id(), "glideslope_impulsive");
    let rho0 = norm3(sub3(
        [case.start[0], case.start[1], case.start[2]],
        case.target,
    ));
    let duration = glideslope_duration(rho0, case.rho_dot_0, case.rho_dot_t).expect("duration");
    let n_ticks = (duration / case.dt_s).ceil() as usize + 20;
    run_sim(&cw, guidance.as_mut(), case.start, case.dt_s, n_ticks)
}

#[test]
fn hablani_glideslope_matches_exponential_profile_and_stays_on_line() {
    let case = hablani_case();
    let rho0 = 1.9;
    let a = (case.rho_dot_0 - case.rho_dot_t) / rho0;

    // (c) Closed-form duration matches the hand formula.
    let duration = glideslope_duration(rho0, case.rho_dot_0, case.rho_dot_t).expect("duration");
    let duration_hand = (case.rho_dot_t / case.rho_dot_0).ln() / a;
    assert!(
        ((duration - duration_hand) / duration_hand).abs() < 1e-12,
        "duration {duration} vs hand-computed {duration_hand}"
    );

    let run = run_hablani(&case);
    let n = case.impulse_count.get();
    assert_eq!(
        run.impulses.len(),
        n + 1,
        "expected {n} glide impulses plus the terminal null"
    );

    // Glideslope line geometry: u points from the arrival point back to
    // the start (here exactly -S, the v-bar).
    let line_unit = [0.0, -1.0, 0.0];
    let leg_time = duration / n as f64;

    // (a) At every impulse epoch the simulated distance-to-go matches the
    // closed-form exponential profile and the chaser is on the line.
    for k in 1..n {
        let (t_k, _) = run.impulses[k];
        let expected_tick = (k as f64 * leg_time / case.dt_s).ceil() * case.dt_s;
        assert_eq!(t_k, expected_tick, "impulse {k} firing tick");
        let tick = run
            .ticks
            .iter()
            .find(|tick| tick.t_s == t_k)
            .expect("tick record at impulse epoch");
        let offset = sub3(
            [
                tick.state_before[0],
                tick.state_before[1],
                tick.state_before[2],
            ],
            case.target,
        );
        let rho_sim = dot3(offset, line_unit);
        let lateral = [
            offset[0] - rho_sim * line_unit[0],
            offset[1] - rho_sim * line_unit[1],
            offset[2] - rho_sim * line_unit[2],
        ];
        let rho_expected =
            glideslope_range_at(rho0, case.rho_dot_0, case.rho_dot_t, k as f64 * leg_time);
        assert!(
            ((rho_sim - rho_expected) / rho_expected).abs() < 1e-6,
            "impulse {k}: distance-to-go {rho_sim} vs closed form {rho_expected}"
        );
        assert!(
            norm3(lateral) < 1e-9,
            "impulse {k}: lateral deviation {} km",
            norm3(lateral)
        );
    }

    // (b) After the terminal impulse: at rest, on the arrival point.
    let (t_terminal, _) = run.impulses[n];
    assert_eq!(t_terminal, (duration / case.dt_s).ceil() * case.dt_s);
    let after = run
        .ticks
        .iter()
        .find(|tick| tick.t_s == t_terminal + case.dt_s)
        .expect("tick after terminal impulse");
    let position = [
        after.state_before[0],
        after.state_before[1],
        after.state_before[2],
    ];
    let velocity = [
        after.state_before[3],
        after.state_before[4],
        after.state_before[5],
    ];
    assert!(
        norm3(velocity) < 1e-9,
        "post-terminal relative speed {} km/s",
        norm3(velocity)
    );
    assert!(
        norm3(sub3(position, case.target)) < 1e-6,
        "post-terminal position miss {} km",
        norm3(sub3(position, case.target))
    );
    // All commands after the terminal impulse are Coast.
    for tick in run.ticks.iter().filter(|tick| tick.t_s > t_terminal) {
        assert_eq!(tick.command, TranslationalCommand::Coast);
    }

    // (d) Total delta-v is finite, positive, and bit-frozen.
    assert!(run.total_dv_km_s.is_finite() && run.total_dv_km_s > 0.0);
    assert_eq!(
        run.total_dv_km_s.to_bits(),
        HABLANI_TOTAL_DV_KM_S_BITS,
        "total dv {} (bits {:#018X}) drifted from the regression lock",
        run.total_dv_km_s,
        run.total_dv_km_s.to_bits()
    );
}

#[test]
fn hablani_glideslope_replay_is_bit_identical() {
    let case = hablani_case();
    let first = run_hablani(&case);
    let second = run_hablani(&case);
    assert_eq!(first.impulses.len(), second.impulses.len());
    for (index, ((t_a, dv_a), (t_b, dv_b))) in first
        .impulses
        .iter()
        .zip(second.impulses.iter())
        .enumerate()
    {
        assert_eq!(t_a.to_bits(), t_b.to_bits(), "impulse {index} epoch");
        for axis in 0..3 {
            assert_eq!(
                dv_a[axis].to_bits(),
                dv_b[axis].to_bits(),
                "impulse {index} dv axis {axis}"
            );
        }
    }
    assert_eq!(
        first.total_dv_km_s.to_bits(),
        second.total_dv_km_s.to_bits()
    );
}

#[test]
fn rbar_hold_dv_matches_analytic_station_keeping() {
    let cw = cw_model();
    let n = cw.mean_motion_rad_s();
    let period = period_s(&cw);
    let point = [0.5, 0.0, 0.0];
    let dt = 5.0;
    let duration = 2.0 * period;
    let config = TranslationalGuidanceConfig::HoldPoint {
        position_lvlh_km: point,
        correction_period_s: period / 10.0,
    };
    let start = [0.5, 0.0, 0.0, 0.0, 0.0, 0.0];
    let mut guidance =
        TranslationalGuidanceRegistry::build(&config, &cw, &activation_at(start), dt)
            .expect("hold-point build");
    assert_eq!(guidance.mode_id(), "hold_point");
    let n_ticks = (duration / dt).ceil() as usize;
    let run = run_sim(&cw, guidance.as_mut(), start, dt, n_ticks);

    // Analytic budget: the CW residual acceleration at a radial hold is
    // 3 n^2 x0, so the impulsive station-keeping cost over T is ~3 n^2 x0 T
    // (impulsive dead-band/periodic discretization tolerance 30%).
    let expected_dv = 3.0 * n * n * point[0] * duration;
    assert!(
        ((run.total_dv_km_s - expected_dv) / expected_dv).abs() < 0.3,
        "hold dv {} km/s vs analytic {} km/s",
        run.total_dv_km_s,
        expected_dv
    );

    // The chaser stays near the hold point: each correction leg is a
    // closed CW hop, whose excursion is bounded by ~(3 n^2 x0) tau^2 scale.
    let tau = period / 10.0;
    let excursion_bound = 2.0 * (3.0 * n * n * point[0]) * tau * tau / 8.0;
    for tick in &run.ticks {
        let error = norm3(sub3(
            [
                tick.state_before[0],
                tick.state_before[1],
                tick.state_before[2],
            ],
            point,
        ));
        assert!(
            error < excursion_bound,
            "position error {error} km at t = {} exceeds {excursion_bound} km",
            tick.t_s
        );
    }
}

#[test]
fn vbar_hold_point_needs_no_dv() {
    let cw = cw_model();
    let period = period_s(&cw);
    let point = [0.0, -0.4, 0.0];
    let start = [0.0, -0.4, 0.0, 0.0, 0.0, 0.0];
    let config = TranslationalGuidanceConfig::HoldPoint {
        position_lvlh_km: point,
        correction_period_s: period / 10.0,
    };
    let dt = 5.0;
    let mut guidance =
        TranslationalGuidanceRegistry::build(&config, &cw, &activation_at(start), dt)
            .expect("hold-point build");
    let n_ticks = (period / dt).ceil() as usize;
    let run = run_sim(&cw, guidance.as_mut(), start, dt, n_ticks);
    assert_eq!(
        run.total_dv_km_s, 0.0,
        "a v-bar equilibrium hold must spend exactly zero delta-v"
    );
    for tick in &run.ticks {
        assert_eq!(tick.command, TranslationalCommand::Coast);
    }
    // A v-bar equilibrium is exactly stationary in the CW model.
    assert_eq!(run.final_state, start);
}

#[test]
fn fly_around_injects_closed_relative_orbit() {
    let cw = cw_model();
    let n = cw.mean_motion_rad_s();
    let period = period_s(&cw);
    let amplitude = 1.0;
    let start = [0.2, 0.5, 0.0, 0.0, 0.0, 0.0];
    let config = TranslationalGuidanceConfig::FlyAround {
        amplitude_km: amplitude,
    };
    let mut guidance =
        TranslationalGuidanceRegistry::build(&config, &cw, &activation_at(start), 1.0)
            .expect("fly-around build");
    assert_eq!(guidance.mode_id(), "fly_around");

    // Injection impulse at the first tick, then Coast.
    let relative = relative_from(start);
    let ctx = TranslationalGuidanceContext {
        t_s: 0.0,
        phase_elapsed_s: 0.0,
        control_dt_s: 1.0,
        relative: &relative,
    };
    let TranslationalCommand::Impulse { dv_lvlh_km_s } =
        guidance.command(&ctx).expect("injection command")
    else {
        panic!("expected an injection impulse");
    };
    assert_eq!(
        guidance.command(&ctx).expect("post-injection command"),
        TranslationalCommand::Coast
    );

    let mut state = start;
    state[3] += dv_lvlh_km_s[0];
    state[4] += dv_lvlh_km_s[1];
    state[5] += dv_lvlh_km_s[2];
    let post_injection = state;

    // Drift-free invariants over one full period in 100 steps.
    let center_y = post_injection[1] - 2.0 * post_injection[3] / n;
    let radial_semi_axis =
        (post_injection[0] * post_injection[0] + (post_injection[3] / n).powi(2)).sqrt();
    assert!(
        (radial_semi_axis - 0.5 * amplitude).abs() < 1e-9,
        "radial semi-axis {radial_semi_axis} km"
    );
    let step = period / 100.0;
    for _ in 0..100 {
        state = cw.propagate(&state, step).expect("fly-around coast");
        // Drift-free condition vy = -2 n x holds along the whole ellipse.
        assert!((state[4] + 2.0 * n * state[0]).abs() < 1e-12);
        // The along-track oscillation center is invariant.
        assert!(((state[1] - 2.0 * state[3] / n) - center_y).abs() < 1e-9);
        // Constant radial semi-axis (2x1 football geometry).
        let semi_axis = (state[0] * state[0] + (state[3] / n).powi(2)).sqrt();
        assert!((semi_axis - 0.5 * amplitude).abs() < 1e-9);
    }
    // Closed relative orbit: back to the post-injection state.
    for axis in 0..3 {
        assert!(
            (state[axis] - post_injection[axis]).abs() < 1e-9,
            "period-return position axis {axis}"
        );
        assert!(
            (state[axis + 3] - post_injection[axis + 3]).abs() < 1e-12,
            "period-return velocity axis {axis}"
        );
    }
}

#[test]
fn transfer_to_hold_hits_point_in_model() {
    let cw = cw_model();
    let start = [0.0, -2.0, 0.0, 0.0, 0.0, 0.0];
    let target = [0.0, -0.5, 0.0];
    let tof = 1450.0; // ~quarter period, exact multiple of the tick
    let dt = 1.0;
    let n_ticks = (tof / dt) as usize + 20;

    for midcourse in [false, true] {
        let config = TranslationalGuidanceConfig::TransferToHold {
            target_lvlh_km: target,
            transfer_time_s: tof,
            midcourse_correction: midcourse,
        };
        let mut guidance =
            TranslationalGuidanceRegistry::build(&config, &cw, &activation_at(start), dt)
                .expect("transfer build");
        assert_eq!(guidance.mode_id(), "transfer_to_hold");
        let run = run_sim(&cw, guidance.as_mut(), start, dt, n_ticks);

        let expected_impulses = if midcourse { 3 } else { 2 };
        assert_eq!(
            run.impulses.len(),
            expected_impulses,
            "midcourse = {midcourse}"
        );
        assert_eq!(run.impulses[0].0, 0.0, "departure epoch");
        if midcourse {
            assert_eq!(run.impulses[1].0, 0.5 * tof, "midcourse epoch");
        }
        let (t_null, _) = run.impulses[expected_impulses - 1];
        assert_eq!(t_null, tof, "arrival-null epoch");

        // Arrival miss at the null tick, and at rest afterwards.
        let arrival = run
            .ticks
            .iter()
            .find(|tick| tick.t_s == tof)
            .expect("arrival tick");
        let miss = norm3(sub3(
            [
                arrival.state_before[0],
                arrival.state_before[1],
                arrival.state_before[2],
            ],
            target,
        ));
        assert!(
            miss < 1e-9,
            "arrival miss {miss} km (midcourse {midcourse})"
        );
        let after = run
            .ticks
            .iter()
            .find(|tick| tick.t_s == tof + dt)
            .expect("post-null tick");
        let speed = norm3([
            after.state_before[3],
            after.state_before[4],
            after.state_before[5],
        ]);
        assert!(
            speed < 1e-12,
            "post-null speed {speed} km/s (midcourse {midcourse})"
        );
    }
}

#[test]
fn profiled_approach_respects_rate_profile() {
    let cw = cw_model();
    let knots = vec![(2.0, -2e-3), (1.0, -1e-3), (0.1, -1e-4)];
    let target = [0.0, -0.05, 0.0];
    let config = TranslationalGuidanceConfig::ProfiledApproach {
        target_lvlh_km: target,
        knots: knots.clone(),
    };
    let start = [0.0, -2.0, 0.0, 0.0, 0.0, 0.0];
    let mut guidance =
        TranslationalGuidanceRegistry::build(&config, &cw, &activation_at(start), 1.0)
            .expect("profiled build");
    assert_eq!(guidance.mode_id(), "profiled_approach");

    let profile = ApproachProfile::new(knots).expect("profile");
    let direction = {
        let raw = [1.0, -2.0, 0.5];
        let norm = norm3(raw);
        [raw[0] / norm, raw[1] / norm, raw[2] / norm]
    };
    let half_rate = -1e-4 + ((0.5 - 0.1) / 0.9) * (-1e-3 + 1e-4);
    let expectations = [
        (1.5, -1.5e-3),
        (1.0, -1e-3),
        (0.5, half_rate),
        (0.1, -1e-4),
        (3.0, -2e-3),  // clamped above the span
        (0.05, -1e-4), // clamped below the span
    ];
    for (range, expected_rate) in expectations {
        assert!((profile.closing_rate_at(range) - expected_rate).abs() < 1e-15);
        let state = [
            target[0] + range * direction[0],
            target[1] + range * direction[1],
            target[2] + range * direction[2],
            0.0,
            0.0,
            0.0,
        ];
        let relative = relative_from(state);
        let ctx = TranslationalGuidanceContext {
            t_s: 0.0,
            phase_elapsed_s: 0.0,
            control_dt_s: 1.0,
            relative: &relative,
        };
        let TranslationalCommand::VelocitySetpoint { v_lvlh_km_s } =
            guidance.command(&ctx).expect("profiled command")
        else {
            panic!("expected a velocity setpoint at range {range}");
        };
        // Setpoint magnitude equals the profiled rate; direction opposes
        // the line of sight (points from the chaser toward the aim point).
        assert!(
            (norm3(v_lvlh_km_s) - expected_rate.abs()).abs() < 1e-15,
            "setpoint magnitude at range {range}"
        );
        let along = dot3(v_lvlh_km_s, direction);
        assert!(
            (along - expected_rate).abs() < 1e-15,
            "setpoint direction at range {range}"
        );
        let lateral = [
            v_lvlh_km_s[0] - along * direction[0],
            v_lvlh_km_s[1] - along * direction[1],
            v_lvlh_km_s[2] - along * direction[2],
        ];
        assert!(norm3(lateral) < 1e-12, "setpoint LOS alignment at {range}");
    }

    // At (essentially) zero range the setpoint is zero.
    let relative = relative_from([target[0], target[1], target[2], 0.0, 0.0, 0.0]);
    let ctx = TranslationalGuidanceContext {
        t_s: 0.0,
        phase_elapsed_s: 0.0,
        control_dt_s: 1.0,
        relative: &relative,
    };
    assert_eq!(
        guidance.command(&ctx).expect("zero-range command"),
        TranslationalCommand::VelocitySetpoint {
            v_lvlh_km_s: [0.0; 3]
        }
    );
}

#[test]
fn glideslope_continuous_commands_profile_rate_and_damps_lateral_error() {
    let start = [0.0, -2.0, 0.0, 0.0, 0.0, 0.0];
    let target = [0.0, -0.1, 0.0];
    let rho_dot_0 = -2e-3;
    let rho_dot_t = -1e-4;
    let mut guidance =
        GlideslopeContinuousGuidance::new(&activation_at(start), target, rho_dot_0, rho_dot_t)
            .expect("continuous glideslope");
    assert_eq!(guidance.mode_id(), "glideslope_continuous");
    let rho0 = 1.9;
    let a = (rho_dot_0 - rho_dot_t) / rho0;
    let line_unit = [0.0, -1.0, 0.0];

    // At activation the commanded along-line rate is exactly rho_dot_0.
    let relative = relative_from(start);
    let ctx = TranslationalGuidanceContext {
        t_s: 0.0,
        phase_elapsed_s: 0.0,
        control_dt_s: 1.0,
        relative: &relative,
    };
    let TranslationalCommand::VelocitySetpoint { v_lvlh_km_s } =
        guidance.command(&ctx).expect("activation setpoint")
    else {
        panic!("expected a velocity setpoint");
    };
    for axis in 0..3 {
        // Roundoff-level tolerance: (a * rho0 + rho_dot_T) reconstructs
        // rho_dot_0 up to a few ulps of ~2e-3.
        assert!((v_lvlh_km_s[axis] - rho_dot_0 * line_unit[axis]).abs() < 1e-17);
    }

    // Off the line: profile rate along the line plus lateral damping.
    let rho_now: f64 = 1.0;
    let lateral_offset = [0.02, 0.0, -0.01];
    let state = [
        target[0] + rho_now * line_unit[0] + lateral_offset[0],
        target[1] + rho_now * line_unit[1] + lateral_offset[1],
        target[2] + rho_now * line_unit[2] + lateral_offset[2],
        0.0,
        0.0,
        0.0,
    ];
    let relative = relative_from(state);
    let ctx = TranslationalGuidanceContext {
        t_s: 100.0,
        phase_elapsed_s: 100.0,
        control_dt_s: 1.0,
        relative: &relative,
    };
    let TranslationalCommand::VelocitySetpoint { v_lvlh_km_s } =
        guidance.command(&ctx).expect("off-line setpoint")
    else {
        panic!("expected a velocity setpoint");
    };
    let along_rate = a * rho_now + rho_dot_t;
    let lateral_gain = 0.01;
    for axis in 0..3 {
        let expected = along_rate * line_unit[axis] - lateral_gain * lateral_offset[axis];
        assert!(
            (v_lvlh_km_s[axis] - expected).abs() < 1e-15,
            "continuous setpoint axis {axis}"
        );
    }
}

#[test]
fn registry_builds_every_config_variant() {
    let cw = cw_model();
    let start = [0.0, -2.0, 0.0, 0.0, 0.0, 0.0];
    let activation = activation_at(start);
    let cases: Vec<(TranslationalGuidanceConfig, &str)> = vec![
        (TranslationalGuidanceConfig::Coast, "coast"),
        (
            TranslationalGuidanceConfig::HoldPoint {
                position_lvlh_km: [0.5, 0.0, 0.0],
                correction_period_s: 583.0,
            },
            "hold_point",
        ),
        (
            TranslationalGuidanceConfig::TransferToHold {
                target_lvlh_km: [0.0, -0.5, 0.0],
                transfer_time_s: 1450.0,
                midcourse_correction: true,
            },
            "transfer_to_hold",
        ),
        (
            TranslationalGuidanceConfig::GlideslopeImpulsive {
                target_lvlh_km: [0.0, -0.1, 0.0],
                rho_dot_0_km_s: -2e-3,
                rho_dot_t_km_s: -1e-4,
                impulse_count: GlideslopeImpulseCount::new(8).expect("valid impulse count"),
            },
            "glideslope_impulsive",
        ),
        (
            TranslationalGuidanceConfig::GlideslopeContinuous {
                target_lvlh_km: [0.0, -0.1, 0.0],
                rho_dot_0_km_s: -2e-3,
                rho_dot_t_km_s: -1e-4,
            },
            "glideslope_continuous",
        ),
        (
            TranslationalGuidanceConfig::ProfiledApproach {
                target_lvlh_km: [0.0, 0.0, 0.0],
                knots: vec![(2.0, -2e-3), (0.1, -1e-4)],
            },
            "profiled_approach",
        ),
        (
            // Amplitude 3.0 km: from 2 km behind on the v-bar the injected
            // ellipse (center offset 1.0 km, along-track semi-axis 3.0 km)
            // encloses the target.
            TranslationalGuidanceConfig::FlyAround { amplitude_km: 3.0 },
            "fly_around",
        ),
        (
            TranslationalGuidanceConfig::Retreat {
                direction_lvlh: [0.0, 1.0, 0.0],
                rate_km_s: 1e-4,
            },
            "retreat",
        ),
    ];
    for (config, expected_mode_id) in cases {
        config
            .validate()
            .unwrap_or_else(|error| panic!("{expected_mode_id} validate: {error}"));
        let guidance = TranslationalGuidanceRegistry::build(&config, &cw, &activation, 1.0)
            .unwrap_or_else(|error| panic!("{expected_mode_id} build: {error}"));
        assert_eq!(guidance.mode_id(), expected_mode_id);
    }

    // Retreat command is the constant open-loop setpoint.
    let mut retreat = TranslationalGuidanceRegistry::build(
        &TranslationalGuidanceConfig::Retreat {
            direction_lvlh: [0.0, 1.0, 0.0],
            rate_km_s: 1e-4,
        },
        &cw,
        &activation,
        1.0,
    )
    .expect("retreat build");
    let relative = relative_from(start);
    let ctx = TranslationalGuidanceContext {
        t_s: 0.0,
        phase_elapsed_s: 0.0,
        control_dt_s: 1.0,
        relative: &relative,
    };
    assert_eq!(
        retreat.command(&ctx).expect("retreat command"),
        TranslationalCommand::VelocitySetpoint {
            v_lvlh_km_s: [0.0, 1e-4, 0.0]
        }
    );
}

#[test]
fn validation_rejects_degenerate_configurations() {
    let cw = cw_model();
    let period = period_s(&cw);
    let start = [0.0, -2.0, 0.0, 0.0, 0.0, 0.0];
    let activation = activation_at(start);

    // Glideslope rate-pair rejections through config validation and the
    // registry. Invalid impulse counts cannot cross the typed constructor.
    assert!(matches!(
        GlideslopeImpulseCount::new(1),
        Err(LeibnizError::Validation(_))
    ));
    let bad_glideslopes = [
        // Arrival rate not slower than initial rate (a >= 0).
        TranslationalGuidanceConfig::GlideslopeImpulsive {
            target_lvlh_km: [0.0, -0.1, 0.0],
            rho_dot_0_km_s: -1e-4,
            rho_dot_t_km_s: -2e-3,
            impulse_count: GlideslopeImpulseCount::new(8).expect("valid impulse count"),
        },
        // Non-closing (zero) arrival rate.
        TranslationalGuidanceConfig::GlideslopeImpulsive {
            target_lvlh_km: [0.0, -0.1, 0.0],
            rho_dot_0_km_s: -2e-3,
            rho_dot_t_km_s: 0.0,
            impulse_count: GlideslopeImpulseCount::new(8).expect("valid impulse count"),
        },
        // Positive (opening) rates.
        TranslationalGuidanceConfig::GlideslopeImpulsive {
            target_lvlh_km: [0.0, -0.1, 0.0],
            rho_dot_0_km_s: 2e-3,
            rho_dot_t_km_s: 1e-4,
            impulse_count: GlideslopeImpulseCount::new(8).expect("valid impulse count"),
        },
    ];
    for config in &bad_glideslopes {
        assert!(matches!(
            config.validate(),
            Err(LeibnizError::Validation(_))
        ));
        assert!(matches!(
            TranslationalGuidanceRegistry::build(config, &cw, &activation, 1.0),
            Err(LeibnizError::Validation(_))
        ));
    }

    // Singular leg TOF: rates chosen so T = one period and N = 2 puts the
    // leg time at half the period, inside the CW singular window. The
    // structural config validation passes; the registry build must
    // surface the CW model's singular-TOF rejection.
    let rho0 = 1.9;
    let ratio: f64 = 0.05;
    let a = ratio.ln() / period;
    let rho_dot_0 = a * rho0 / (1.0 - ratio);
    let rho_dot_t = ratio * rho_dot_0;
    let singular_leg = TranslationalGuidanceConfig::GlideslopeImpulsive {
        target_lvlh_km: [0.0, -0.1, 0.0],
        rho_dot_0_km_s: rho_dot_0,
        rho_dot_t_km_s: rho_dot_t,
        impulse_count: GlideslopeImpulseCount::new(2).expect("valid impulse count"),
    };
    assert!(singular_leg.validate().is_ok());
    assert!(matches!(
        TranslationalGuidanceRegistry::build(&singular_leg, &cw, &activation, 1.0),
        Err(LeibnizError::Validation(_))
    ));

    // Glideslope anchored on top of the arrival point is degenerate.
    let on_target = TranslationalGuidanceConfig::GlideslopeContinuous {
        target_lvlh_km: [0.0, -2.0, 0.0],
        rho_dot_0_km_s: -2e-3,
        rho_dot_t_km_s: -1e-4,
    };
    assert!(on_target.validate().is_ok());
    assert!(matches!(
        TranslationalGuidanceRegistry::build(&on_target, &cw, &activation, 1.0),
        Err(LeibnizError::Validation(_))
    ));

    // Hold point / transfer with singular correction and transfer times.
    let singular_hold = TranslationalGuidanceConfig::HoldPoint {
        position_lvlh_km: [0.5, 0.0, 0.0],
        correction_period_s: period / 2.0,
    };
    assert!(singular_hold.validate().is_ok());
    assert!(matches!(
        TranslationalGuidanceRegistry::build(&singular_hold, &cw, &activation, 1.0),
        Err(LeibnizError::Validation(_))
    ));
    let singular_transfer = TranslationalGuidanceConfig::TransferToHold {
        target_lvlh_km: [0.0, -0.5, 0.0],
        transfer_time_s: period,
        midcourse_correction: false,
    };
    assert!(singular_transfer.validate().is_ok());
    assert!(matches!(
        TranslationalGuidanceRegistry::build(&singular_transfer, &cw, &activation, 1.0),
        Err(LeibnizError::Validation(_))
    ));

    // Structural rejections shared by validate() and the registry.
    let structurally_bad = [
        TranslationalGuidanceConfig::HoldPoint {
            position_lvlh_km: [f64::NAN, 0.0, 0.0],
            correction_period_s: 600.0,
        },
        TranslationalGuidanceConfig::HoldPoint {
            position_lvlh_km: [0.5, 0.0, 0.0],
            correction_period_s: 0.0,
        },
        TranslationalGuidanceConfig::TransferToHold {
            target_lvlh_km: [0.0, -0.5, 0.0],
            transfer_time_s: -10.0,
            midcourse_correction: false,
        },
        TranslationalGuidanceConfig::ProfiledApproach {
            target_lvlh_km: [0.0, 0.0, 0.0],
            knots: vec![(1.0, -1e-3)], // single knot
        },
        TranslationalGuidanceConfig::ProfiledApproach {
            target_lvlh_km: [0.0, 0.0, 0.0],
            knots: vec![(0.1, -1e-4), (1.0, -1e-3)], // unsorted (increasing)
        },
        TranslationalGuidanceConfig::ProfiledApproach {
            target_lvlh_km: [0.0, 0.0, 0.0],
            knots: vec![(2.0, 1e-3), (1.0, -1e-4)], // opening (positive) rate
        },
        TranslationalGuidanceConfig::FlyAround { amplitude_km: 0.0 },
        TranslationalGuidanceConfig::FlyAround {
            amplitude_km: f64::NAN,
        },
        TranslationalGuidanceConfig::Retreat {
            direction_lvlh: [0.0, 2.0, 0.0], // not a unit vector
            rate_km_s: 1e-4,
        },
        TranslationalGuidanceConfig::Retreat {
            direction_lvlh: [0.0, 1.0, 0.0],
            rate_km_s: 0.0,
        },
    ];
    for config in &structurally_bad {
        assert!(
            matches!(config.validate(), Err(LeibnizError::Validation(_))),
            "expected structural validation rejection for {config:?}"
        );
        assert!(matches!(
            TranslationalGuidanceRegistry::build(config, &cw, &activation, 1.0),
            Err(LeibnizError::Validation(_))
        ));
    }

    // Fly-around whose activation radial offset exceeds amplitude / 2:
    // structurally fine, rejected at build against the activation.
    let tight_fly_around = TranslationalGuidanceConfig::FlyAround { amplitude_km: 0.3 };
    assert!(tight_fly_around.validate().is_ok());
    let offset_activation = activation_at([0.2, 0.5, 0.0, 0.0, 0.0, 0.0]);
    assert!(matches!(
        TranslationalGuidanceRegistry::build(&tight_fly_around, &cw, &offset_activation, 1.0),
        Err(LeibnizError::Validation(_))
    ));

    // Direct constructor rejection for the impulsive glideslope anchored
    // on the arrival point.
    assert!(matches!(
        GlideslopeImpulsiveGuidance::new(
            &cw,
            &activation_at([0.0, -0.1, 0.0, 0.0, 0.0, 0.0]),
            [0.0, -0.1, 0.0],
            -2e-3,
            -1e-4,
            GlideslopeImpulseCount::new(8).expect("valid impulse count"),
            1.0,
        ),
        Err(LeibnizError::Validation(_))
    ));
}

#[test]
fn fly_around_centers_ellipse_on_target_from_negative_vbar() {
    // Activation BEHIND the target on the v-bar (y0 < 0): the injection
    // must pick the vx root that pulls the along-track ellipse center
    // toward the target (a fixed positive root would leave the center at
    // y0 - amplitude, an ellipse that never encloses the target).
    let cw = cw_model();
    let n = cw.mean_motion_rad_s();
    let period = period_s(&cw);
    let amplitude = 1.0;
    let start = [0.0, -0.6, 0.0, 0.0, 0.0, 0.0];
    let config = TranslationalGuidanceConfig::FlyAround {
        amplitude_km: amplitude,
    };
    let mut guidance =
        TranslationalGuidanceRegistry::build(&config, &cw, &activation_at(start), 1.0)
            .expect("fly-around build");

    let relative = relative_from(start);
    let ctx = TranslationalGuidanceContext {
        t_s: 0.0,
        phase_elapsed_s: 0.0,
        control_dt_s: 1.0,
        relative: &relative,
    };
    let TranslationalCommand::Impulse { dv_lvlh_km_s } =
        guidance.command(&ctx).expect("injection command")
    else {
        panic!("expected an injection impulse");
    };
    let mut state = start;
    state[3] += dv_lvlh_km_s[0];
    state[4] += dv_lvlh_km_s[1];
    state[5] += dv_lvlh_km_s[2];

    // The along-track ellipse center must enclose the target: |y_c| below
    // the along-track semi-axis (= amplitude). For y0 = -0.6, amplitude
    // 1.0 the toward-target root gives y_c = -0.6 + 1.0 = +0.4.
    let center_y = state[1] - 2.0 * state[3] / n;
    assert!(
        (center_y - 0.4).abs() < 1e-9,
        "toward-target root must center the ellipse at y_c = 0.4 km, got {center_y}"
    );
    assert!(
        center_y.abs() < amplitude,
        "ellipse center offset {center_y} km must be inside the along-track \
         semi-axis {amplitude} km"
    );

    // Coast one full period: the along-track excursion must straddle the
    // target (min y < 0 < max y) — the chaser actually flies AROUND it.
    let mut min_y = state[1];
    let mut max_y = state[1];
    let step = period / 400.0;
    for _ in 0..400 {
        state = cw.propagate(&state, step).expect("fly-around coast");
        min_y = min_y.min(state[1]);
        max_y = max_y.max(state[1]);
    }
    assert!(
        min_y < 0.0 && max_y > 0.0,
        "fly-around must encircle the target along-track (y spans \
         [{min_y}, {max_y}] km)"
    );
}

#[test]
fn fly_around_rejects_non_enclosing_geometry() {
    // 2 km ahead on the v-bar with a 0.5 km amplitude: the best achievable
    // along-track center offset is 2.0 - 0.5 = 1.5 km, far outside the
    // 0.5 km along-track semi-axis — the ellipse would loop 1.5 km ahead
    // of the target and never encircle it. Must be a build-time rejection,
    // never a silent offset fly-around.
    let cw = cw_model();
    let config = TranslationalGuidanceConfig::FlyAround { amplitude_km: 0.5 };
    let activation = activation_at([0.0, 2.0, 0.0, 0.0, 0.0, 0.0]);
    let Err(error) = TranslationalGuidanceRegistry::build(&config, &cw, &activation, 1.0) else {
        panic!("non-enclosing fly-around must be rejected");
    };
    assert!(matches!(error, LeibnizError::Validation(_)));
    assert!(
        error.to_string().contains("enclose"),
        "rejection must name the enclosure failure: {error}"
    );
}

#[test]
fn glideslope_impulsive_probes_tick_quantized_leg_tofs() {
    // Rates tuned for a 800 s glideslope over rho0 = 1.9 km with N = 2
    // (ideal leg time 400 s). On a 300 s control grid the SECOND leg fires
    // at t = 600 s and arrives at t = 900 s — a 300 s quantized TOF, under
    // the CW short-TOF conditioning floor (n*tof about 0.32 rad) even
    // though the ideal 400 s leg is fine. Construction must reject the
    // 300 s grid instead of letting the run die at t = 600 s.
    let cw = cw_model();
    let start = [0.0, -2.0, 0.0, 0.0, 0.0, 0.0];
    let rho0: f64 = 1.9;
    let duration_s: f64 = 800.0;
    let ratio: f64 = 0.05;
    let a = ratio.ln() / duration_s;
    let rho_dot_0 = a * rho0 / (1.0 - ratio);
    let rho_dot_t = ratio * rho_dot_0;
    let config = TranslationalGuidanceConfig::GlideslopeImpulsive {
        target_lvlh_km: [0.0, -0.1, 0.0],
        rho_dot_0_km_s: rho_dot_0,
        rho_dot_t_km_s: rho_dot_t,
        impulse_count: GlideslopeImpulseCount::new(2).expect("valid impulse count"),
    };
    config.validate().expect("structurally valid glideslope");

    // Exact-multiple grid (dt = 400 s): every quantized leg equals the
    // ideal 400 s leg; builds.
    assert!(
        TranslationalGuidanceRegistry::build(&config, &cw, &activation_at(start), 400.0).is_ok(),
        "the 400 s grid solves the ideal leg TOFs and must build"
    );

    // Coarse 300 s grid: the quantized second-leg TOF collapses to 300 s
    // and crosses the CW conditioning floor; rejected at construction.
    let Err(error) =
        TranslationalGuidanceRegistry::build(&config, &cw, &activation_at(start), 300.0)
    else {
        panic!("the 300 s grid quantizes a leg TOF under the CW floor");
    };
    assert!(matches!(error, LeibnizError::Validation(_)));
    assert!(
        error.to_string().contains("tick-quantized"),
        "rejection must name the quantized leg TOF: {error}"
    );
}

#[test]
fn transfer_midcourse_with_coarse_tick_is_rejected_at_build() {
    // transfer_time_s = 400 s (a departure TOF the CW solver accepts) with
    // control_dt_s = 480 s: the mid-course burn fires at the first tick at
    // or after 200 s, which is t = 480 s — PAST the whole transfer.
    // Without the construction guard the run errors mid-flight at tick 1
    // ("no remaining time of flight").
    let cw = cw_model();
    let start = [0.0, -2.0, 0.0, 0.0, 0.0, 0.0];
    let config = TranslationalGuidanceConfig::TransferToHold {
        target_lvlh_km: [0.0, -0.5, 0.0],
        transfer_time_s: 400.0,
        midcourse_correction: true,
    };
    config.validate().expect("structurally valid transfer");
    let Err(error) =
        TranslationalGuidanceRegistry::build(&config, &cw, &activation_at(start), 480.0)
    else {
        panic!("mid-course past the transfer end must be rejected");
    };
    assert!(matches!(error, LeibnizError::Validation(_)));
    assert!(
        error.to_string().contains("remaining"),
        "rejection must name the missing remaining time of flight: {error}"
    );

    // The same transfer WITHOUT the mid-course correction builds.
    let no_midcourse = TranslationalGuidanceConfig::TransferToHold {
        target_lvlh_km: [0.0, -0.5, 0.0],
        transfer_time_s: 400.0,
        midcourse_correction: false,
    };
    assert!(
        TranslationalGuidanceRegistry::build(&no_midcourse, &cw, &activation_at(start), 480.0)
            .is_ok()
    );
}

#[test]
fn glideslope_continuous_equilibrium_is_the_arrival_point() {
    // Past the arrival plane the law must damp the chaser BACK to the
    // arrival point (setpoint = -gain * offset), not keep commanding the
    // closing arrival rate (which would balance the damping 10 m PAST the
    // arrival point and burn forever).
    let start = [0.0, -2.0, 0.0, 0.0, 0.0, 0.0];
    let target = [0.0, -0.1, 0.0];
    let rho_dot_t = -1e-4;
    let mut guidance =
        GlideslopeContinuousGuidance::new(&activation_at(start), target, -2e-3, rho_dot_t)
            .expect("continuous glideslope");
    let lateral_gain = 0.01;

    // 20 m past the arrival plane on the target side (line unit is -S, so
    // "past" means y above the target y).
    let overshoot = [target[0], target[1] + 0.02, target[2], 0.0, 0.0, 0.0];
    let relative = relative_from(overshoot);
    let ctx = TranslationalGuidanceContext {
        t_s: 0.0,
        phase_elapsed_s: 0.0,
        control_dt_s: 1.0,
        relative: &relative,
    };
    let TranslationalCommand::VelocitySetpoint { v_lvlh_km_s } =
        guidance.command(&ctx).expect("overshoot setpoint")
    else {
        panic!("expected a velocity setpoint past the arrival plane");
    };
    for axis in 0..3 {
        let offset = overshoot[axis] - target[axis];
        let expected = -lateral_gain * offset;
        assert!(
            (v_lvlh_km_s[axis] - expected).abs() < 1e-15,
            "past the arrival plane the setpoint must be pure damping back \
             to the arrival point; axis {axis}: {} vs {expected}",
            v_lvlh_km_s[axis],
        );
    }

    // Exactly ON the arrival point: the commanded setpoint is zero (the
    // arrival point is the equilibrium; no perpetual station-keeping burn).
    let on_station = [target[0], target[1], target[2], 0.0, 0.0, 0.0];
    let relative = relative_from(on_station);
    let ctx = TranslationalGuidanceContext {
        t_s: 10.0,
        phase_elapsed_s: 10.0,
        control_dt_s: 1.0,
        relative: &relative,
    };
    assert_eq!(
        guidance.command(&ctx).expect("on-station setpoint"),
        TranslationalCommand::VelocitySetpoint {
            v_lvlh_km_s: [0.0; 3]
        }
    );
}
