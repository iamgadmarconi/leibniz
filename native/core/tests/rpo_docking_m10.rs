//! M10 docking-capture integration tests (public API only).
//!
//! Conventions under test (frozen): capture limits are INCLUSIVE; hold-time
//! semantics mirror the sequencer HoldBox rule (dwell timer starts on the
//! first satisfied step, resets on any violated step, capture fires at or
//! above `hold_time_s`); the captured state latches; non-finite port fields
//! are fail-safe violated. `PortRelativeState` quantities are SI meters,
//! m/s, rad.

use native_core::{
    dynamics::rpo::{
        CaptureCriteria, CaptureDetector, PortRelativeState, RpoDockingConfig,
        docking::first_violated,
    },
    mission::spacecraft::DockingPort,
    runtime::errors::LeibnizError,
};

/// Baseline criteria: closing-rate window [0.0, 0.05] m/s, hold 5 s.
fn baseline_criteria() -> CaptureCriteria {
    CaptureCriteria {
        max_axial_offset_m: 10.0,
        max_lateral_offset_m: 0.1,
        min_closing_rate_m_s: 0.0,
        max_closing_rate_m_s: 0.05,
        max_misalignment_rad: 0.05,
        max_roll_error_rad: 0.05,
        max_relative_rate_rad_s: 0.01,
        hold_time_s: 5.0,
    }
}

/// Baseline port relative state satisfying every baseline criterion.
fn baseline_port() -> PortRelativeState {
    PortRelativeState {
        axial_offset_m: 5.0,
        lateral_offset_m: 0.05,
        closing_rate_m_s: 0.02,
        misalignment_rad: 0.01,
        roll_error_rad: 0.02,
        omega_rel_b_rad_s: [0.001, 0.0, 0.0],
    }
}

fn unit_z_port() -> DockingPort {
    DockingPort::new(
        "chaser-port",
        [0.0, 0.0, 1.2],
        [0.0, 0.0, 1.0],
        [1.0, 0.0, 0.0],
    )
    .expect("valid docking port")
}

/// Plan key test: each criterion individually violated means NO capture,
/// and the step names exactly the perturbed criterion id.
#[test]
fn each_criterion_individually_violated_prevents_capture() {
    let cases: Vec<(&'static str, PortRelativeState)> = vec![
        (
            "axial",
            PortRelativeState {
                axial_offset_m: 20.0,
                ..baseline_port()
            },
        ),
        (
            "axial",
            PortRelativeState {
                axial_offset_m: -1.0,
                ..baseline_port()
            },
        ),
        (
            "lateral",
            PortRelativeState {
                lateral_offset_m: 0.2,
                ..baseline_port()
            },
        ),
        (
            "closing_rate",
            PortRelativeState {
                closing_rate_m_s: 0.1,
                ..baseline_port()
            },
        ),
        (
            "closing_rate",
            PortRelativeState {
                closing_rate_m_s: -0.01,
                ..baseline_port()
            },
        ),
        (
            "misalignment",
            PortRelativeState {
                misalignment_rad: 0.1,
                ..baseline_port()
            },
        ),
        (
            "roll",
            PortRelativeState {
                roll_error_rad: -0.1,
                ..baseline_port()
            },
        ),
        (
            "relative_rate",
            PortRelativeState {
                omega_rel_b_rad_s: [0.02, 0.0, 0.0],
                ..baseline_port()
            },
        ),
    ];
    for (expected_id, port) in cases {
        let mut detector = CaptureDetector::new(baseline_criteria()).expect("valid criteria");
        // Long run: dt 1 s, 20 steps — well past the 5 s hold time.
        for k in 0..20 {
            let step = detector.step(k as f64, &port).expect("step must succeed");
            assert!(
                !step.captured,
                "criterion '{expected_id}': capture must never fire"
            );
            assert!(
                !step.satisfied,
                "criterion '{expected_id}': step must not be satisfied"
            );
            assert_eq!(
                step.violated,
                Some(expected_id),
                "step must name exactly the perturbed criterion"
            );
            assert_eq!(step.hold_entry_t_s, None);
        }
        let summary = detector.summary();
        assert!(!summary.captured);
        assert_eq!(summary.t_capture_s, None);
        assert_eq!(summary.last_violated.as_deref(), Some(expected_id));
    }
}

/// Hold-time exactness: satisfied every step at dt = 1 s from t = 0 with a
/// 5 s hold: t = 0..4 satisfied but not captured, the t = 5 step captures
/// (at-or-above fires on exact equality).
#[test]
fn hold_time_fires_exactly_at_hold_time() {
    let mut detector = CaptureDetector::new(baseline_criteria()).expect("valid criteria");
    let port = baseline_port();
    for k in 0..5 {
        let step = detector.step(k as f64, &port).expect("step");
        assert!(step.satisfied, "t={k}: must be satisfied");
        assert!(!step.captured, "t={k}: hold not yet complete");
        assert_eq!(step.violated, None);
        assert_eq!(step.hold_entry_t_s, Some(0.0));
    }
    let step = detector.step(5.0, &port).expect("step");
    assert!(step.satisfied);
    assert!(step.captured, "t=5: 5.0 - 0.0 >= 5.0 must capture");
    assert_eq!(step.hold_entry_t_s, Some(0.0));
    let summary = detector.summary();
    assert!(summary.captured);
    assert_eq!(summary.t_capture_s, Some(5.0), "capture time exact");
    assert_eq!(summary.hold_entry_t_s, Some(0.0));
}

/// Reset on mid-hold violation: satisfied t = 0..3, violated at t = 4,
/// satisfied t = 5..9: no capture before t = 10; capture exactly at t = 10
/// (entry reset to 5).
#[test]
fn hold_timer_resets_on_mid_hold_violation() {
    let mut detector = CaptureDetector::new(baseline_criteria()).expect("valid criteria");
    let good = baseline_port();
    let bad = PortRelativeState {
        lateral_offset_m: 0.5,
        ..baseline_port()
    };
    for k in 0..4 {
        let step = detector.step(k as f64, &good).expect("step");
        assert!(step.satisfied && !step.captured);
        assert_eq!(step.hold_entry_t_s, Some(0.0));
    }
    let step = detector.step(4.0, &bad).expect("step");
    assert!(!step.satisfied && !step.captured);
    assert_eq!(step.violated, Some("lateral"));
    assert_eq!(step.hold_entry_t_s, None, "violation resets the timer");
    for k in 5..10 {
        let step = detector.step(k as f64, &good).expect("step");
        assert!(step.satisfied, "t={k}: satisfied again");
        assert!(!step.captured, "t={k}: no capture before t=10");
        assert_eq!(step.hold_entry_t_s, Some(5.0), "entry reset to 5");
    }
    let step = detector.step(10.0, &good).expect("step");
    assert!(step.captured, "t=10: 10.0 - 5.0 >= 5.0 must capture");
    assert_eq!(detector.summary().t_capture_s, Some(10.0));
}

/// Latch: after capture, a grossly violated port state still reports
/// captured and the summary is unchanged.
#[test]
fn capture_latches_against_later_violations() {
    let mut detector = CaptureDetector::new(baseline_criteria()).expect("valid criteria");
    let good = baseline_port();
    for k in 0..=5 {
        detector.step(k as f64, &good).expect("step");
    }
    let summary_at_capture = detector.summary();
    assert!(summary_at_capture.captured);
    assert_eq!(summary_at_capture.t_capture_s, Some(5.0));

    let gross = PortRelativeState {
        axial_offset_m: -100.0,
        lateral_offset_m: 50.0,
        closing_rate_m_s: 9.0,
        misalignment_rad: 3.0,
        roll_error_rad: -3.0,
        omega_rel_b_rad_s: [1.0, 1.0, 1.0],
    };
    let step = detector.step(6.0, &gross).expect("step");
    assert!(step.captured, "capture must latch");
    assert!(step.satisfied);
    assert_eq!(step.violated, None, "latched step does not re-evaluate");
    assert_eq!(
        detector.summary(),
        summary_at_capture,
        "summary unchanged after latch"
    );
}

/// Inclusive boundaries: each field exactly AT its limit satisfies the
/// criterion, so the detector captures after the hold.
#[test]
fn limits_are_inclusive() {
    let criteria = baseline_criteria();
    let boundary_states: Vec<(&'static str, PortRelativeState)> = vec![
        (
            "axial exactly max",
            PortRelativeState {
                axial_offset_m: criteria.max_axial_offset_m,
                ..baseline_port()
            },
        ),
        (
            "axial exactly zero",
            PortRelativeState {
                axial_offset_m: 0.0,
                ..baseline_port()
            },
        ),
        (
            "lateral exactly max",
            PortRelativeState {
                lateral_offset_m: criteria.max_lateral_offset_m,
                ..baseline_port()
            },
        ),
        (
            "closing exactly min",
            PortRelativeState {
                closing_rate_m_s: criteria.min_closing_rate_m_s,
                ..baseline_port()
            },
        ),
        (
            "closing exactly max",
            PortRelativeState {
                closing_rate_m_s: criteria.max_closing_rate_m_s,
                ..baseline_port()
            },
        ),
        (
            "misalignment exactly max",
            PortRelativeState {
                misalignment_rad: criteria.max_misalignment_rad,
                ..baseline_port()
            },
        ),
        (
            "roll exactly negative max",
            PortRelativeState {
                roll_error_rad: -criteria.max_roll_error_rad,
                ..baseline_port()
            },
        ),
        (
            "omega norm exactly max",
            PortRelativeState {
                omega_rel_b_rad_s: [criteria.max_relative_rate_rad_s, 0.0, 0.0],
                ..baseline_port()
            },
        ),
    ];
    for (label, port) in boundary_states {
        assert_eq!(
            first_violated(&criteria, &port),
            None,
            "{label}: value exactly at limit must satisfy (inclusive)"
        );
        let mut detector = CaptureDetector::new(criteria.clone()).expect("valid criteria");
        let mut captured = false;
        for k in 0..=5 {
            let step = detector.step(k as f64, &port).expect("step");
            assert!(step.satisfied, "{label}: t={k} must be satisfied");
            captured = step.captured;
        }
        assert!(captured, "{label}: must capture after the hold time");
    }
}

/// Fail-safe: a NaN port field reports the corresponding criterion id
/// violated, never a panic.
#[test]
fn non_finite_port_fields_fail_safe_violated() {
    let criteria = baseline_criteria();
    let nan_axial = PortRelativeState {
        axial_offset_m: f64::NAN,
        ..baseline_port()
    };
    assert_eq!(first_violated(&criteria, &nan_axial), Some("axial"));

    let mut detector = CaptureDetector::new(criteria).expect("valid criteria");
    let step = detector.step(0.0, &nan_axial).expect("step must not error");
    assert!(!step.satisfied && !step.captured);
    assert_eq!(step.violated, Some("axial"));
}

/// Validation rejections: bad closing-rate window, zero hold time,
/// out-of-range misalignment, and an invalid chaser docking port.
#[test]
fn validation_rejects_bad_criteria_and_ports() {
    // Closing-rate window: min at or above max.
    let bad_window = CaptureCriteria {
        min_closing_rate_m_s: 0.05,
        max_closing_rate_m_s: 0.05,
        ..baseline_criteria()
    };
    assert!(matches!(
        bad_window.validate(),
        Err(LeibnizError::Validation(_))
    ));
    assert!(matches!(
        CaptureDetector::new(bad_window),
        Err(LeibnizError::Validation(_))
    ));

    // Zero hold time.
    let zero_hold = CaptureCriteria {
        hold_time_s: 0.0,
        ..baseline_criteria()
    };
    assert!(matches!(
        zero_hold.validate(),
        Err(LeibnizError::Validation(_))
    ));

    // Misalignment at or above pi.
    let wide_misalignment = CaptureCriteria {
        max_misalignment_rad: std::f64::consts::PI,
        ..baseline_criteria()
    };
    assert!(matches!(
        wide_misalignment.validate(),
        Err(LeibnizError::Validation(_))
    ));

    // Non-unit-boresight DockingPort: the port constructor is the
    // validation gate (DockingPort fields are private and DockingPort::new
    // re-runs the same validate() that RpoDockingConfig::validate calls),
    // so an invalid boresight is rejected at construction.
    assert!(matches!(
        DockingPort::new(
            "bad-port",
            [0.0, 0.0, 1.0],
            [0.0, 0.0, 2.0],
            [1.0, 0.0, 0.0]
        ),
        Err(LeibnizError::Validation(_))
    ));

    // RpoDockingConfig::validate re-checks both halves: a valid port with
    // invalid criteria is rejected through the config.
    let config = RpoDockingConfig {
        chaser_port: unit_z_port(),
        criteria: CaptureCriteria {
            hold_time_s: -1.0,
            ..baseline_criteria()
        },
    };
    assert!(matches!(
        config.validate(),
        Err(LeibnizError::Validation(_))
    ));

    // And a fully valid config passes.
    let good = RpoDockingConfig {
        chaser_port: unit_z_port(),
        criteria: baseline_criteria(),
    };
    good.validate().expect("valid config must pass");
}
