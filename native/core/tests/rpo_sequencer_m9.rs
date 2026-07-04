//! M9 RPO sequencer / navigation / burn tests (owned by the
//! rpo-sequencer-nav-burns package). Public API only.
//!
//! Synthetic relative states are built through
//! `RelativeState::compute_translational` from hand-picked inertial
//! states: a target on a circular equatorial orbit at 7000 km and a
//! chaser offset radially (pure range control) or phase-shifted along
//! the same circular orbit (co-orbiting, near-zero LVLH velocity).

use native_core::{
    adcs::{estimation::AttitudeTruth, guidance::GuidanceModeConfig},
    dynamics::rpo::{
        BurnExecutor, BurnKind, BurnRecord, ExitReason, PhaseTransitionRecord, RelativeNavConfig,
        RelativeNavigation, RelativeState, RpoAbortPolicy, RpoExitRule, RpoPhaseSpec, RpoSequencer,
        TranslationalGuidanceConfig, TruthRelativeNavigation, build_relative_navigation,
    },
    math::numerics::quaternion::quat_from_axis_angle,
    runtime::{errors::LeibnizError, rigid_body_layout::RigidBodyLayout},
};

const MU_KM3_S2: f64 = 398600.4418;
const RADIUS_KM: f64 = 7000.0;

/// Circular equatorial orbit state at phase angle `phase` (rad).
fn circular_state(radius_km: f64, phase: f64) -> ([f64; 3], [f64; 3]) {
    let v = (MU_KM3_S2 / radius_km).sqrt();
    let (s, c) = phase.sin_cos();
    ([radius_km * c, radius_km * s, 0.0], [-v * s, v * c, 0.0])
}

/// Relative state with an exact radial separation of `range_km` and the
/// target's inertial velocity (range equals the offset exactly).
fn rel_at_range(range_km: f64) -> RelativeState {
    let (r_t, v_t) = circular_state(RADIUS_KM, 0.0);
    let r_c = [r_t[0] + range_km, r_t[1], r_t[2]];
    RelativeState::compute_translational(r_t, v_t, r_c, v_t).unwrap()
}

/// Co-orbiting chaser phase-shifted along the target's circular orbit so
/// the LVLH position is approximately `[0, y_km, 0]` with near-zero LVLH
/// velocity; `extra_v_i_km_s` adds an inertial velocity perturbation.
fn rel_trailing(y_km: f64, extra_v_i_km_s: [f64; 3]) -> RelativeState {
    let (r_t, v_t) = circular_state(RADIUS_KM, 0.0);
    let (r_c, v_c) = circular_state(RADIUS_KM, y_km / RADIUS_KM);
    let v_c = [
        v_c[0] + extra_v_i_km_s[0],
        v_c[1] + extra_v_i_km_s[1],
        v_c[2] + extra_v_i_km_s[2],
    ];
    RelativeState::compute_translational(r_t, v_t, r_c, v_c).unwrap()
}

fn coast_phase(name: &str, exit: Vec<RpoExitRule>) -> RpoPhaseSpec {
    RpoPhaseSpec {
        name: name.to_string(),
        translational: TranslationalGuidanceConfig::Coast,
        attitude: GuidanceModeConfig::LvlhHold,
        exit,
        max_duration_s: None,
    }
}

// -- sequencer: rule firing and completion ---------------------------------

#[test]
fn sequencer_advances_on_range_below_and_completes() {
    let phases = vec![
        coast_phase("approach", vec![RpoExitRule::RangeBelow { range_km: 0.5 }]),
        coast_phase(
            "hold",
            vec![RpoExitRule::ElapsedInPhase { duration_s: 100.0 }],
        ),
    ];
    let mut seq = RpoSequencer::new(phases, RpoAbortPolicy::default()).unwrap();
    seq.initialize(0.0).unwrap();

    // Range ramp 2.0 -> 0.4 km; the transition fires at the FIRST step
    // whose range is strictly below 0.5 (t = 40, range 0.4).
    let script = [(0.0, 2.0), (10.0, 1.5), (20.0, 1.0), (30.0, 0.6)];
    for (t_s, range_km) in script {
        let step = seq.step(t_s, &rel_at_range(range_km), 0.0).unwrap();
        assert!(!step.phase_changed, "no transition expected at t={t_s}");
        assert!(step.transition.is_none());
        assert_eq!(step.phase_index, 0);
        assert!(!step.complete && !step.aborted);
    }

    let step = seq.step(40.0, &rel_at_range(0.4), 0.0).unwrap();
    assert!(step.phase_changed);
    assert_eq!(step.phase_index, 1);
    assert!(!step.complete && !step.aborted);
    let transition = step.transition.expect("transition record expected");
    assert_eq!(transition.t_s, 40.0);
    assert_eq!(transition.from_phase, "approach");
    assert_eq!(transition.to_phase, "hold");
    assert_eq!(
        transition.reason,
        ExitReason::RuleSatisfied { rule_index: 0 }
    );
    assert_eq!(seq.active_phase().name, "hold");

    // 99 s into the hold phase: not yet.
    let step = seq.step(139.0, &rel_at_range(0.4), 0.0).unwrap();
    assert!(!step.complete && step.transition.is_none());

    // 100 s after entering the hold phase (t = 140): the LAST phase
    // exits, so the sequence completes with the terminal record
    // convention (to_phase equals from_phase).
    let step = seq.step(140.0, &rel_at_range(0.4), 0.0).unwrap();
    assert!(step.complete);
    assert!(!step.aborted && !step.phase_changed);
    assert_eq!(step.phase_index, 1);
    let terminal = step.transition.expect("terminal record expected");
    assert_eq!(terminal.from_phase, "hold");
    assert_eq!(terminal.to_phase, "hold");
    assert_eq!(terminal.reason, ExitReason::RuleSatisfied { rule_index: 0 });
}

// -- sequencer: hold box ----------------------------------------------------

fn hold_box_phases() -> Vec<RpoPhaseSpec> {
    vec![coast_phase(
        "station-keep",
        vec![RpoExitRule::HoldBox {
            center_lvlh_km: [0.0, -0.25, 0.0],
            half_extents_km: [0.03, 0.03, 0.03],
            max_speed_km_s: 5e-5,
            hold_s: 60.0,
        }],
    )]
}

/// Drive the hold-box phase at dt = 5 s with `violation` injected at
/// t = 30 s; assert the rule does NOT fire 60 s after the FIRST entry
/// (t = 60) and fires exactly 60 s after the SECOND entry (t = 95).
fn assert_hold_timer_resets(violation: &RelativeState) {
    let mut seq = RpoSequencer::new(hold_box_phases(), RpoAbortPolicy::default()).unwrap();
    seq.initialize(0.0).unwrap();
    let contained = rel_trailing(-0.25, [0.0; 3]);

    let mut t_s = 0.0;
    while t_s < 95.0 {
        let rel = if t_s == 30.0 { violation } else { &contained };
        let step = seq.step(t_s, rel, 0.0).unwrap();
        assert!(
            !step.complete,
            "hold box must not fire at t={t_s} (timer reset at 30 s is frozen)"
        );
        t_s += 5.0;
    }
    // 60 s of continuous containment since the second entry at t = 35.
    let step = seq.step(95.0, &contained, 0.0).unwrap();
    assert!(step.complete, "hold box must fire at t=95");
    assert_eq!(
        step.transition.unwrap().reason,
        ExitReason::RuleSatisfied { rule_index: 0 }
    );
}

#[test]
fn hold_box_requires_continuous_containment() {
    // Leaving the position box resets the dwell timer.
    assert_hold_timer_resets(&rel_trailing(-0.35, [0.0; 3]));
}

#[test]
fn hold_box_speed_violation_resets_timer() {
    // A relative-speed violation INSIDE the box also resets the timer.
    let fast_inside = rel_trailing(-0.25, [0.0, 5e-4, 0.0]);
    assert!(
        (fast_inside.position_lvlh_km[1] + 0.25).abs() < 0.03,
        "speed-violating state must remain inside the position box"
    );
    assert_hold_timer_resets(&fast_inside);
}

// -- sequencer: abort routing ------------------------------------------------

#[test]
fn budget_exceeded_routes_to_abort_phase() {
    let never = || vec![RpoExitRule::ElapsedInPhase { duration_s: 1e9 }];
    let phases = vec![
        coast_phase("approach", never()),
        coast_phase("dock", never()),
        coast_phase(
            "safe-retreat",
            vec![RpoExitRule::ElapsedInPhase { duration_s: 20.0 }],
        ),
    ];
    let abort = RpoAbortPolicy {
        dv_budget_km_s: Some(0.01),
        abort_phase_index: Some(2),
    };
    let mut seq = RpoSequencer::new(phases, abort).unwrap();
    seq.initialize(0.0).unwrap();
    let rel = rel_at_range(2.0);

    // Under budget: nothing happens.
    let step = seq.step(0.0, &rel, 0.009).unwrap();
    assert!(!step.phase_changed && !step.aborted);

    // Breach while in phase 0: transition DIRECTLY to the abort phase.
    let step = seq.step(5.0, &rel, 0.011).unwrap();
    assert!(step.phase_changed);
    assert_eq!(step.phase_index, 2);
    assert!(!step.aborted && !step.complete);
    let transition = step.transition.expect("abort transition record expected");
    assert_eq!(transition.from_phase, "approach");
    assert_eq!(transition.to_phase, "safe-retreat");
    assert_eq!(transition.reason, ExitReason::DvBudgetExceeded);
    assert_eq!(seq.active_phase().name, "safe-retreat");

    // The budget trigger is ONE-SHOT: the total is monotone and stays
    // above the budget on every later tick — and the retreat burns push
    // it further up — so the abort phase must KEEP RUNNING (re-detecting
    // the same breach would give the declared abort phase exactly one
    // guidance tick, making it functionally dead).
    let step = seq.step(10.0, &rel, 0.012).unwrap();
    assert!(
        !step.aborted && !step.complete && !step.phase_changed,
        "the abort phase must keep running while the retreat spends delta-v"
    );
    assert_eq!(step.phase_index, 2);
    let step = seq.step(15.0, &rel, 0.050).unwrap();
    assert!(!step.aborted && !step.complete);

    // The abort phase completes normally through its own exit rule (it is
    // the last phase: terminal completion record), 20 s after entry.
    let step = seq.step(25.0, &rel, 0.055).unwrap();
    assert!(step.complete && !step.aborted);
    let terminal = step.transition.expect("terminal record expected");
    assert_eq!(terminal.from_phase, "safe-retreat");
    assert_eq!(terminal.to_phase, "safe-retreat");
}

#[test]
fn budget_breach_inside_abort_phase_terminates() {
    // A breach FIRST detected while the abort phase is already active (no
    // prior routing) terminates the run: there is no further response to
    // route into.
    let phases = vec![coast_phase(
        "retreat",
        vec![RpoExitRule::ElapsedInPhase { duration_s: 1e9 }],
    )];
    let abort = RpoAbortPolicy {
        dv_budget_km_s: Some(0.01),
        abort_phase_index: Some(0),
    };
    let mut seq = RpoSequencer::new(phases, abort).unwrap();
    seq.initialize(0.0).unwrap();
    let rel = rel_at_range(2.0);

    let step = seq.step(0.0, &rel, 0.011).unwrap();
    assert!(step.aborted && !step.complete);
    assert!(step.transition.is_none());
    assert_eq!(step.abort_trigger, Some(ExitReason::DvBudgetExceeded));

    // The abort state is latched (and the trigger reported only on the
    // latching step).
    let step = seq.step(5.0, &rel, 0.012).unwrap();
    assert!(step.aborted && !step.complete);
    assert_eq!(step.abort_trigger, None);
}

#[test]
fn multiple_hold_box_rules_in_one_phase_are_rejected() {
    // The sequencer keeps a SINGLE hold-dwell timer; two HoldBox rules in
    // one phase would silently corrupt it (one rule's non-containment
    // wipes the other's accrued dwell) — the phase validation must reject
    // the configuration explicitly.
    let hold_box = |center_y: f64| RpoExitRule::HoldBox {
        center_lvlh_km: [0.0, center_y, 0.0],
        half_extents_km: [0.03, 0.03, 0.03],
        max_speed_km_s: 5e-5,
        hold_s: 60.0,
    };
    let phase = coast_phase("dual-box", vec![hold_box(-0.25), hold_box(-0.5)]);
    let error = phase.validate().expect_err("two HoldBox rules rejected");
    assert!(matches!(error, LeibnizError::Validation(_)));
    assert!(
        error.to_string().contains("HoldBox"),
        "rejection must name the HoldBox multiplicity: {error}"
    );
    assert!(matches!(
        RpoSequencer::new(
            vec![coast_phase(
                "dual-box",
                vec![hold_box(-0.25), hold_box(-0.5)]
            )],
            RpoAbortPolicy::default(),
        ),
        Err(LeibnizError::Validation(_))
    ));

    // One HoldBox rule (plus any number of non-HoldBox rules) stays valid.
    let single = coast_phase(
        "single-box",
        vec![
            RpoExitRule::RangeAbove { range_km: 5.0 },
            hold_box(-0.25),
            RpoExitRule::ElapsedInPhase { duration_s: 1e6 },
        ],
    );
    single.validate().expect("a single HoldBox rule validates");
}

#[test]
fn timeout_without_abort_phase_terminates() {
    let mut phase = coast_phase("approach", Vec::new());
    phase.max_duration_s = Some(50.0);
    let mut seq = RpoSequencer::new(vec![phase], RpoAbortPolicy::default()).unwrap();
    seq.initialize(0.0).unwrap();
    let rel = rel_at_range(2.0);

    let step = seq.step(50.0, &rel, 0.0).unwrap();
    assert!(!step.aborted, "elapsed == max_duration_s must not time out");

    let step = seq.step(51.0, &rel, 0.0).unwrap();
    assert!(step.aborted);
    assert!(!step.complete);
    assert!(step.transition.is_none());
}

// -- sequencer: OR semantics --------------------------------------------------

#[test]
fn exit_rules_or_semantics_first_index_wins() {
    // Only rule 1 satisfied: its index is reported.
    let phases = vec![
        coast_phase(
            "phase-a",
            vec![
                RpoExitRule::ElapsedInPhase { duration_s: 100.0 },
                RpoExitRule::RangeBelow { range_km: 1.0 },
            ],
        ),
        coast_phase("phase-b", Vec::new()),
    ];
    let mut seq = RpoSequencer::new(phases, RpoAbortPolicy::default()).unwrap();
    seq.initialize(0.0).unwrap();
    let step = seq.step(10.0, &rel_at_range(0.5), 0.0).unwrap();
    assert_eq!(
        step.transition.unwrap().reason,
        ExitReason::RuleSatisfied { rule_index: 1 }
    );

    // Both rules satisfied simultaneously: the LOWER index wins.
    let phases = vec![
        coast_phase(
            "phase-a",
            vec![
                RpoExitRule::ElapsedInPhase { duration_s: 5.0 },
                RpoExitRule::RangeBelow { range_km: 1.0 },
            ],
        ),
        coast_phase("phase-b", Vec::new()),
    ];
    let mut seq = RpoSequencer::new(phases, RpoAbortPolicy::default()).unwrap();
    seq.initialize(0.0).unwrap();
    let step = seq.step(10.0, &rel_at_range(0.5), 0.0).unwrap();
    assert_eq!(
        step.transition.unwrap().reason,
        ExitReason::RuleSatisfied { rule_index: 0 }
    );
}

// -- constructor rejections ----------------------------------------------------

#[test]
fn constructor_rejections() {
    // Empty phase list.
    assert!(matches!(
        RpoSequencer::new(Vec::new(), RpoAbortPolicy::default()),
        Err(LeibnizError::Validation(_))
    ));

    // Abort index out of range (== phases.len() is already invalid).
    let abort = RpoAbortPolicy {
        dv_budget_km_s: None,
        abort_phase_index: Some(1),
    };
    assert!(matches!(
        RpoSequencer::new(vec![coast_phase("only", Vec::new())], abort),
        Err(LeibnizError::Validation(_))
    ));

    // Non-finite and non-positive rule values.
    for rule in [
        RpoExitRule::RangeBelow { range_km: f64::NAN },
        RpoExitRule::RangeBelow { range_km: -1.0 },
        RpoExitRule::RangeAbove {
            range_km: f64::INFINITY,
        },
        RpoExitRule::ElapsedInPhase { duration_s: 0.0 },
        RpoExitRule::HoldBox {
            center_lvlh_km: [0.0, f64::NAN, 0.0],
            half_extents_km: [0.1; 3],
            max_speed_km_s: 1e-4,
            hold_s: 60.0,
        },
        RpoExitRule::HoldBox {
            center_lvlh_km: [0.0; 3],
            half_extents_km: [0.1, -0.1, 0.1],
            max_speed_km_s: 1e-4,
            hold_s: 60.0,
        },
        RpoExitRule::HoldBox {
            center_lvlh_km: [0.0; 3],
            half_extents_km: [0.1; 3],
            max_speed_km_s: 0.0,
            hold_s: 60.0,
        },
        RpoExitRule::HoldBox {
            center_lvlh_km: [0.0; 3],
            half_extents_km: [0.1; 3],
            max_speed_km_s: 1e-4,
            hold_s: -60.0,
        },
    ] {
        assert!(
            matches!(rule.validate(), Err(LeibnizError::Validation(_))),
            "rule {rule:?} must be rejected"
        );
        assert!(matches!(
            RpoSequencer::new(
                vec![coast_phase("bad-rule", vec![rule])],
                RpoAbortPolicy::default()
            ),
            Err(LeibnizError::Validation(_))
        ));
    }

    // Empty (whitespace) phase name.
    assert!(matches!(
        RpoSequencer::new(
            vec![coast_phase("   ", Vec::new())],
            RpoAbortPolicy::default()
        ),
        Err(LeibnizError::Validation(_))
    ));

    // Non-positive max_duration_s.
    let mut phase = coast_phase("bad-duration", Vec::new());
    phase.max_duration_s = Some(0.0);
    assert!(matches!(
        RpoSequencer::new(vec![phase], RpoAbortPolicy::default()),
        Err(LeibnizError::Validation(_))
    ));

    // Non-positive delta-v budget.
    let abort = RpoAbortPolicy {
        dv_budget_km_s: Some(-1.0),
        abort_phase_index: None,
    };
    assert!(matches!(
        RpoSequencer::new(vec![coast_phase("ok", Vec::new())], abort),
        Err(LeibnizError::Validation(_))
    ));

    // Invalid attitude guidance config (non-unit quaternion).
    let mut phase = coast_phase("bad-attitude", Vec::new());
    phase.attitude = GuidanceModeConfig::InertialHold {
        q_ri: [0.5, 0.5, 0.5, 0.6],
    };
    assert!(matches!(
        RpoSequencer::new(vec![phase], RpoAbortPolicy::default()),
        Err(LeibnizError::Validation(_))
    ));

    // Invalid translational guidance config (non-finite retreat).
    let mut phase = coast_phase("bad-translational", Vec::new());
    phase.translational = TranslationalGuidanceConfig::Retreat {
        direction_lvlh: [f64::NAN; 3],
        rate_km_s: f64::NAN,
    };
    assert!(matches!(
        RpoSequencer::new(vec![phase], RpoAbortPolicy::default()),
        Err(LeibnizError::Validation(_))
    ));
}

// -- navigation ------------------------------------------------------------------

#[test]
fn truth_navigation_is_exact_passthrough() {
    let (r_t, v_t) = circular_state(RADIUS_KM, 0.0);
    let target_q_bi = quat_from_axis_angle([0.0, 0.0, 1.0], 0.3).unwrap();
    let target_omega_b_rad_s = [0.0, 1e-3, -2e-3];

    let chaser = AttitudeTruth {
        t_s: 12.5,
        q_bi: quat_from_axis_angle([1.0, 0.0, 0.0], 0.2).unwrap(),
        omega_b_rad_s: [1e-3, -5e-4, 2e-4],
        wheel_momenta_nms: Vec::new(),
        gimbal_angles_rad: Vec::new(),
        position_i_km: [r_t[0] + 0.5, r_t[1] + 0.2, r_t[2] - 0.1],
        velocity_i_km_s: [v_t[0] + 1e-4, v_t[1] - 2e-4, v_t[2] + 5e-5],
    };

    // M10 scaffold: the builder takes the master seed; Truth ignores it.
    let mut nav = build_relative_navigation(&RelativeNavConfig::Truth, 0).unwrap();
    assert_eq!(nav.nav_id(), "truth");
    // The concrete type behaves identically.
    assert_eq!(TruthRelativeNavigation.nav_id(), "truth");

    let estimated = nav
        .estimate(&chaser, r_t, v_t, target_q_bi, target_omega_b_rad_s)
        .unwrap();
    let expected = RelativeState::compute(
        r_t,
        v_t,
        chaser.position_i_km,
        chaser.velocity_i_km_s,
        target_q_bi,
        target_omega_b_rad_s,
        chaser.q_bi,
        chaser.omega_b_rad_s,
    )
    .unwrap();

    // Field-for-field bitwise equality: truth passthrough is exact.
    for axis in 0..3 {
        assert_eq!(
            estimated.position_lvlh_km[axis].to_bits(),
            expected.position_lvlh_km[axis].to_bits()
        );
        assert_eq!(
            estimated.velocity_lvlh_km_s[axis].to_bits(),
            expected.velocity_lvlh_km_s[axis].to_bits()
        );
        assert_eq!(
            estimated.omega_rel_b_rad_s[axis].to_bits(),
            expected.omega_rel_b_rad_s[axis].to_bits()
        );
    }
    assert_eq!(estimated.range_km.to_bits(), expected.range_km.to_bits());
    assert_eq!(
        estimated.range_rate_km_s.to_bits(),
        expected.range_rate_km_s.to_bits()
    );
    for component in 0..4 {
        assert_eq!(
            estimated.q_rel[component].to_bits(),
            expected.q_rel[component].to_bits()
        );
    }
}

// -- burns --------------------------------------------------------------------

fn norm3(v: [f64; 3]) -> f64 {
    (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()
}

/// Coupled actuator-free layout `[r(3), v(3), q(4), omega(3)]` (13-dim).
fn coupled_layout() -> RigidBodyLayout {
    RigidBodyLayout::new(true, false, 0, 0).unwrap()
}

fn coupled_state(r: [f64; 3], v: [f64; 3]) -> Vec<f64> {
    vec![
        r[0], r[1], r[2], v[0], v[1], v[2], 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
    ]
}

#[test]
fn burn_executor_conversion_round_trips() {
    // Target at [7000, 0, 0] with circular velocity along +y: the RSW
    // rows are exactly R = [1,0,0], S = [0,1,0], W = [0,0,1].
    let (target_r, target_v) = circular_state(RADIUS_KM, 0.0);
    let s_row = [0.0, 1.0, 0.0];
    let layout = coupled_layout();
    assert_eq!(layout.dim(), 13);

    let chaser_r = [target_r[0] + 0.5, target_r[1], target_r[2]];
    let mut state = coupled_state(chaser_r, target_v);
    let pre_state = state.clone();

    let mut exec = BurnExecutor::new();
    let dv_lvlh = [0.0, -1e-3, 0.0]; // along-track retro
    let record = exec
        .execute(
            0.0,
            0,
            "approach",
            BurnKind::Impulse,
            dv_lvlh,
            target_r,
            target_v,
            layout,
            &mut state,
        )
        .unwrap();

    // dv_inertial == -1e-3 * S row within 1e-15 per component.
    for (axis, (dv, s)) in record.dv_inertial_km_s.iter().zip(&s_row).enumerate() {
        assert!(
            (dv - (-1e-3) * s).abs() <= 1e-15,
            "dv_inertial[{axis}] = {dv} differs from -1e-3 * S",
        );
    }
    assert!((record.dv_mag_km_s - norm3(dv_lvlh)).abs() <= 1e-15);
    assert_eq!(record.t_s, 0.0);
    assert_eq!(record.phase_index, 0);
    assert_eq!(record.phase_name, "approach");
    assert_eq!(record.kind, BurnKind::Impulse);
    let dv_i = record.dv_inertial_km_s;

    // The impulse lands EXACTLY on the velocity block (indices 3..6);
    // everything else is untouched.
    for (index, (post, pre)) in state.iter().zip(&pre_state).enumerate() {
        let expected = if (3..6).contains(&index) {
            pre + dv_i[index - 3]
        } else {
            *pre
        };
        assert_eq!(
            post.to_bits(),
            expected.to_bits(),
            "state[{index}] mismatch after burn"
        );
    }

    // Ledger total equals the sum of magnitudes after 3 burns.
    let dv2 = [1e-4, 0.0, 0.0];
    let dv3 = [0.0, 0.0, 2e-4];
    exec.execute(
        5.0,
        1,
        "hold",
        BurnKind::VelocityMatch,
        dv2,
        target_r,
        target_v,
        layout,
        &mut state,
    )
    .unwrap();
    exec.execute(
        10.0,
        1,
        "hold",
        BurnKind::Impulse,
        dv3,
        target_r,
        target_v,
        layout,
        &mut state,
    )
    .unwrap();
    assert_eq!(exec.records().len(), 3);
    let expected_total = norm3(dv_lvlh) + norm3(dv2) + norm3(dv3);
    assert!((exec.total_dv_km_s() - expected_total).abs() <= 1e-15);
    assert_eq!(exec.records()[1].kind, BurnKind::VelocityMatch);
    assert_eq!(exec.records()[1].phase_name, "hold");

    // into_records returns the chronological ledger.
    let records = exec.into_records();
    assert_eq!(records.len(), 3);
    assert_eq!(records[0].t_s, 0.0);
    assert_eq!(records[2].t_s, 10.0);
}

#[test]
fn burn_executor_rejections() {
    let (target_r, target_v) = circular_state(RADIUS_KM, 0.0);
    let mut exec = BurnExecutor::new();

    // Attitude-only layout: no translational block to burn against.
    let attitude_only = RigidBodyLayout::new(false, false, 0, 0).unwrap();
    let mut att_state = vec![1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
    assert!(matches!(
        exec.execute(
            0.0,
            0,
            "p",
            BurnKind::Impulse,
            [1e-3, 0.0, 0.0],
            target_r,
            target_v,
            attitude_only,
            &mut att_state,
        ),
        Err(LeibnizError::Validation(_))
    ));

    // Wrong-length state for a coupled layout.
    let layout = coupled_layout();
    let mut short_state = vec![0.0; 12];
    assert!(matches!(
        exec.execute(
            0.0,
            0,
            "p",
            BurnKind::Impulse,
            [1e-3, 0.0, 0.0],
            target_r,
            target_v,
            layout,
            &mut short_state,
        ),
        Err(LeibnizError::Validation(_))
    ));

    // Non-finite delta-v.
    let mut state = coupled_state([RADIUS_KM + 0.5, 0.0, 0.0], target_v);
    assert!(matches!(
        exec.execute(
            0.0,
            0,
            "p",
            BurnKind::Impulse,
            [f64::NAN, 0.0, 0.0],
            target_r,
            target_v,
            layout,
            &mut state,
        ),
        Err(LeibnizError::Validation(_))
    ));

    // Zero-magnitude delta-v records nothing and leaves the state alone.
    let pre_state = state.clone();
    assert!(matches!(
        exec.execute(
            0.0,
            0,
            "p",
            BurnKind::Impulse,
            [0.0; 3],
            target_r,
            target_v,
            layout,
            &mut state,
        ),
        Err(LeibnizError::Validation(_))
    ));
    assert_eq!(state, pre_state);

    // Degenerate target state (undefined LVLH frame).
    assert!(matches!(
        exec.execute(
            0.0,
            0,
            "p",
            BurnKind::Impulse,
            [1e-3, 0.0, 0.0],
            [0.0; 3],
            target_v,
            layout,
            &mut state,
        ),
        Err(LeibnizError::Validation(_))
    ));

    // No rejection recorded anything.
    assert!(exec.records().is_empty());
    assert_eq!(exec.total_dv_km_s(), 0.0);
}

// -- determinism ------------------------------------------------------------------

/// One full scripted run: range ramp with a burn every tick; returns the
/// transition records, the ledger, and the cumulative delta-v.
fn run_script() -> (Vec<PhaseTransitionRecord>, Vec<BurnRecord>, f64) {
    let phases = vec![
        coast_phase("approach", vec![RpoExitRule::RangeBelow { range_km: 0.5 }]),
        coast_phase(
            "hold",
            vec![RpoExitRule::ElapsedInPhase { duration_s: 100.0 }],
        ),
    ];
    let abort = RpoAbortPolicy {
        dv_budget_km_s: Some(1.0),
        abort_phase_index: None,
    };
    let mut seq = RpoSequencer::new(phases, abort).unwrap();
    seq.initialize(0.0).unwrap();

    let (target_r, target_v) = circular_state(RADIUS_KM, 0.0);
    let layout = coupled_layout();
    let mut state = coupled_state([target_r[0] + 2.0, target_r[1], target_r[2]], target_v);
    let mut exec = BurnExecutor::new();
    let mut transitions = Vec::new();

    let mut t_s: f64 = 0.0;
    while t_s <= 270.0 {
        let range_km = (2.0 - 0.01 * t_s).max(0.4);
        let step = seq
            .step(t_s, &rel_at_range(range_km), exec.total_dv_km_s())
            .unwrap();
        if let Some(transition) = step.transition {
            transitions.push(transition);
        }
        if step.complete || step.aborted {
            break;
        }
        let phase_name = seq.active_phase().name.clone();
        exec.execute(
            t_s,
            step.phase_index,
            &phase_name,
            BurnKind::Impulse,
            [0.0, -1e-5, 0.0],
            target_r,
            target_v,
            layout,
            &mut state,
        )
        .unwrap();
        t_s += 10.0;
    }

    let total = exec.total_dv_km_s();
    (transitions, exec.into_records(), total)
}

#[test]
fn sequencer_and_ledger_are_deterministic() {
    let (transitions_a, ledger_a, total_a) = run_script();
    let (transitions_b, ledger_b, total_b) = run_script();

    assert!(!transitions_a.is_empty(), "script must produce transitions");
    assert!(!ledger_a.is_empty(), "script must produce burns");
    assert_eq!(transitions_a, transitions_b);
    assert_eq!(ledger_a.len(), ledger_b.len());
    assert_eq!(total_a.to_bits(), total_b.to_bits());
    for (a, b) in ledger_a.iter().zip(&ledger_b) {
        assert_eq!(a.t_s.to_bits(), b.t_s.to_bits());
        assert_eq!(a.phase_index, b.phase_index);
        assert_eq!(a.phase_name, b.phase_name);
        assert_eq!(a.kind, b.kind);
        assert_eq!(a.dv_mag_km_s.to_bits(), b.dv_mag_km_s.to_bits());
        for axis in 0..3 {
            assert_eq!(
                a.dv_lvlh_km_s[axis].to_bits(),
                b.dv_lvlh_km_s[axis].to_bits()
            );
            assert_eq!(
                a.dv_inertial_km_s[axis].to_bits(),
                b.dv_inertial_km_s[axis].to_bits()
            );
        }
    }
}
