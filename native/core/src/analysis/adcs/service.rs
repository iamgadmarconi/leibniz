//! Payload assessment orchestration (M11): one validated request bundling
//! telemetry + payload + metric configs, one service that fans out to the
//! pointing/agility/budget/achieved-access/requirements packages and returns a
//! single aggregate report.
//!
//! House style: `Validatable` gate on the request, `run_observed` wrapper in
//! the service body, `LeibnizError::validation` errors. Units: translational
//! km/km/s, rotational SI (rad, rad/s, N*m); epochs ET seconds past J2000.
//!
//! # FROZEN FSW-to-analysis seam
//!
//! `AocsSimulationResponse.telemetry` (`adcs/simulation/service.rs`) already
//! IS the [`AdcsTelemetryView`] SoA contract — the plan's "telemetry adapter"
//! is satisfied by that field; no conversion layer exists or is needed.
//! Analysis must never import concrete FSW types: the dependency direction is
//! frozen (analysis never depends on the `adcs` FSW module), and the request
//! carries the telemetry view by value.

use crate::{
    analysis::{
        access::{AccessConfig, StateProvider},
        adcs::{
            achieved_access::{AchievedAccessReport, compute_achieved_access},
            agility::{AgilityConfig, AgilityReport, assess_agility},
            budgets::{BudgetReport, WheelBudgetConfig, assess_budgets},
            pointing::{
                PointingConfig, PointingReference, PointingReport, StabilityConfig,
                assess_pointing,
            },
            requirements::{RequirementsReport, evaluate_requirements},
            telemetry::AdcsTelemetryView,
        },
    },
    mission::{fov::FovGeometry, spacecraft::PayloadSpec},
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
        observability::run_observed,
        validation::{Validatable, Validated, require_finite},
    },
};

/// Achieved-access assessment inputs: observer/target providers, the ET time
/// span, the sampling step, and the access root-finding config.
pub struct AccessAssessmentSpec {
    /// Observer (chaser/spacecraft) state provider, J2000 km/km/s.
    pub observer: Box<dyn StateProvider>,
    /// Target state provider, J2000 km/km/s.
    pub target: Box<dyn StateProvider>,
    /// `(start_et, end_et)` in ET seconds past J2000.
    pub time_span_et: (f64, f64),
    /// Coarse sampling step, seconds.
    pub sample_step_s: f64,
    /// Access window refinement configuration.
    pub config: AccessConfig,
}

/// Validated input to [`PayloadAssessmentService::assess`]: the flown
/// telemetry, the payload under assessment, and the optional metric configs
/// (absent config = metric skipped).
pub struct PayloadAssessmentRequest {
    /// Closed-loop AOCS telemetry (relative time base, anchored by
    /// `epoch0_et`).
    pub telemetry: AdcsTelemetryView,
    /// Payload under assessment (boresight/FOV/pointing requirement).
    pub payload: PayloadSpec,
    /// ET epoch (seconds past J2000) of telemetry time zero.
    pub epoch0_et: f64,
    /// Pointing metric selection: `Some(reference)` computes the pointing
    /// report against that error reference; `None` skips the metric (and
    /// the requirements verdicts that depend on it).
    pub pointing: Option<PointingReference>,
    /// Agility (slew/settle) assessment config; `None` skips the metric.
    pub agility: Option<AgilityConfig>,
    /// Wheel budget assessment config; `None` skips the metric.
    pub budgets: Option<WheelBudgetConfig>,
    /// Achieved-access assessment inputs; `None` skips the metric.
    pub access: Option<AccessAssessmentSpec>,
}

impl Validatable for PayloadAssessmentRequest {
    fn validate(self) -> LeibnizResult<Validated<Self>> {
        self.telemetry.validate()?;
        self.payload.validate()?;
        require_finite(self.epoch0_et, "epoch0_et")?;
        if self.payload.pointing().is_some() && self.payload.boresight_b().is_none() {
            return Err(LeibnizError::validation(
                "payload assessment: a declared pointing requirement without a payload \
                 boresight_b is uncheckable (set the boresight on the PayloadSpec)",
            ));
        }
        if self.pointing.is_some() && self.payload.boresight_b().is_none() {
            return Err(LeibnizError::validation(
                "payload assessment: the pointing metric requires the payload to \
                 declare boresight_b (the assessed axis)",
            ));
        }
        if let Some(access) = &self.access {
            // Mirror the `compute_achieved_access` preconditions so failures
            // surface at the request gate.
            if !access.sample_step_s.is_finite() || access.sample_step_s <= 0.0 {
                return Err(LeibnizError::validation(format!(
                    "payload assessment: access sample_step_s must be finite and strictly \
                     positive, got {}",
                    access.sample_step_s,
                )));
            }
            let (start_et, end_et) = access.time_span_et;
            if !start_et.is_finite() || !end_et.is_finite() || start_et >= end_et {
                return Err(LeibnizError::validation(format!(
                    "payload assessment: access time_span_et must be finite and strictly \
                     increasing, got ({start_et}, {end_et})",
                )));
            }
            // Telemetry span in ET (times_s is non-empty after validate()).
            let telemetry_start_et = self.epoch0_et + self.telemetry.times_s[0];
            let telemetry_end_et =
                self.epoch0_et + self.telemetry.times_s[self.telemetry.times_s.len() - 1];
            if start_et < telemetry_start_et || end_et > telemetry_end_et {
                return Err(LeibnizError::validation(format!(
                    "payload assessment: access time_span_et ({start_et}, {end_et}) must lie \
                     within the telemetry epoch span ({telemetry_start_et}, {telemetry_end_et})",
                )));
            }
            if self.payload.boresight_b().is_none() || self.payload.fov().is_none() {
                return Err(LeibnizError::validation(
                    "payload assessment: achieved-access assessment requires the payload to \
                     declare both boresight_b and fov",
                ));
            }
            // Statically checkable tier-construction preconditions (mirror
            // BodyFovConstraint::new and shrink_fov, so failures surface here
            // instead of after the metric fan-out has already started).
            if let Some(fov) = self.payload.fov() {
                if matches!(fov, FovGeometry::Rectangular { .. })
                    && self.payload.reference_b().is_none()
                {
                    return Err(LeibnizError::validation(
                        "payload assessment: achieved-access assessment with a Rectangular \
                         FOV requires the payload to declare reference_b (the along-track \
                         body axis of the sensor frame)",
                    ));
                }
                if let Some(pointing) = self.payload.pointing() {
                    let min_half_angle_rad = match fov {
                        FovGeometry::Circular { half_angle_rad } => half_angle_rad,
                        FovGeometry::Rectangular {
                            cross_track_rad,
                            along_track_rad,
                        } => cross_track_rad.min(along_track_rad),
                    };
                    if pointing.accuracy_rad() >= min_half_angle_rad {
                        return Err(LeibnizError::validation(format!(
                            "payload assessment: the declared pointing accuracy budget \
                             ({} rad) must be strictly below every FOV half-angle \
                             (smallest: {min_half_angle_rad} rad) — the within-budget \
                             access tier shrinks the FOV by the accuracy budget and the \
                             shrunk field of view must stay strictly positive",
                            pointing.accuracy_rad(),
                        )));
                    }
                }
            }
            if !access.config.brent_tol_s.is_finite() || access.config.brent_tol_s <= 0.0 {
                return Err(LeibnizError::validation(format!(
                    "payload assessment: access config brent_tol_s must be finite and \
                     strictly positive, got {} (a degenerate tolerance silently degrades \
                     every window edge to the coarse-sample bracket midpoint)",
                    access.config.brent_tol_s,
                )));
            }
        }
        Ok(Validated::new(self))
    }
}

/// Aggregate payload assessment report; every metric section is present iff
/// its config was supplied (pointing iff the request's pointing selection was
/// supplied; requirements iff the payload declares a pointing requirement AND
/// the pointing metric was computed).
#[derive(Debug, Clone)]
pub struct PayloadAssessmentReport {
    /// Name of the assessed payload.
    pub payload_name: String,
    /// Pointing accuracy/stability metrics.
    pub pointing: Option<PointingReport>,
    /// Slew agility metrics.
    pub agility: Option<AgilityReport>,
    /// Wheel momentum/torque/power budgets.
    pub budgets: Option<BudgetReport>,
    /// Achieved-access assessment.
    pub access: Option<AchievedAccessReport>,
    /// Declared-requirement verdicts.
    pub requirements: Option<RequirementsReport>,
}

/// Orchestration boundary for payload assessment (M11).
pub struct PayloadAssessmentService;

impl PayloadAssessmentService {
    /// Run the full payload assessment: validate the request, then fan out to
    /// the configured metric packages and aggregate the report.
    ///
    /// Metric selection: pointing is computed iff the request supplies a
    /// pointing selection (which requires a payload boresight);
    /// agility/budgets/access run iff their configs are supplied;
    /// requirements verdicts are emitted iff the payload declares a pointing
    /// requirement AND the pointing report was computed.
    pub fn assess(
        request: PayloadAssessmentRequest,
        ctx: &Context<'_>,
    ) -> LeibnizResult<PayloadAssessmentReport> {
        run_observed("adcs.assess_payload", || {
            let PayloadAssessmentRequest {
                telemetry,
                payload,
                epoch0_et,
                pointing,
                agility,
                budgets,
                access,
            } = request.validate()?.into_inner();

            let pointing = match pointing {
                Some(reference) => {
                    // The validate() gate guarantees a boresight whenever the
                    // pointing metric is selected; kept as a guard.
                    let boresight_b = payload.boresight_b().ok_or_else(|| {
                        LeibnizError::validation(
                            "payload assessment: the pointing metric requires the payload \
                             to declare boresight_b (the assessed axis)",
                        )
                    })?;
                    let config = PointingConfig {
                        boresight_b,
                        reference,
                        accuracy_requirement_rad: payload
                            .pointing()
                            .map(|requirement| requirement.accuracy_rad()),
                        stability: payload
                            .pointing()
                            .and_then(|requirement| requirement.stability())
                            .map(|stability| StabilityConfig {
                                window_s: stability.window_s(),
                                max_rate_rms_rad_s: stability.max_rate_rms_rad_s(),
                                max_drift_rad: stability.max_drift_rad(),
                            }),
                    };
                    Some(assess_pointing(&telemetry, &config)?)
                }
                None => None,
            };

            let agility = match &agility {
                Some(config) => Some(assess_agility(&telemetry, config)?),
                None => None,
            };

            let budgets = match &budgets {
                Some(config) => Some(assess_budgets(&telemetry, config)?),
                None => None,
            };

            let access = match access {
                Some(spec) => Some(compute_achieved_access(
                    spec.observer.as_ref(),
                    spec.target.as_ref(),
                    &payload,
                    &telemetry,
                    epoch0_et,
                    spec.time_span_et,
                    spec.sample_step_s,
                    &[],
                    &spec.config,
                    ctx,
                )?),
                None => None,
            };

            let requirements = match (payload.pointing(), pointing.as_ref()) {
                (Some(requirement), Some(report)) => {
                    Some(evaluate_requirements(requirement, report))
                }
                _ => None,
            };

            Ok(PayloadAssessmentReport {
                payload_name: payload.name().to_string(),
                pointing,
                agility,
                budgets,
                access,
                requirements,
            })
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        environment::bodies::BodyRegistry,
        environment::spice::SpiceBackend,
        math::numerics::quaternion::QUAT_IDENTITY,
        mission::fov::FovGeometry,
        mission::spacecraft::PointingRequirement,
        runtime::errors::LeibnizError,
    };

    // -----------------------------------------------------------------------
    // Test doubles
    // -----------------------------------------------------------------------

    /// Minimal SPICE mock: the unit tests below never consult ephemeris.
    struct MockSpice;

    impl SpiceBackend for MockSpice {
        fn load_kernels(&self) -> LeibnizResult<()> {
            Ok(())
        }

        fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
            Ok(format!("IAU_{}", body_name.to_uppercase()))
        }

        fn pxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
            Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        }

        fn sxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
            let mut m = [[0.0f64; 6]; 6];
            for (i, row) in m.iter_mut().enumerate() {
                row[i] = 1.0;
            }
            Ok(m)
        }

        fn spkezr(
            &self,
            _target: &str,
            _et: f64,
            _frame: &str,
            _abcorr: &str,
            _observer: &str,
        ) -> LeibnizResult<[f64; 6]> {
            Ok([0.0; 6])
        }
    }

    /// Trivial constant-state provider (validation never queries it).
    struct FixedProvider;

    impl StateProvider for FixedProvider {
        fn state_at(&self, _epoch_et: f64, _ctx: &Context<'_>) -> LeibnizResult<[f64; 6]> {
            Ok([7000.0, 0.0, 0.0, 0.0, 7.5, 0.0])
        }

        fn time_bounds(&self) -> (f64, f64) {
            (f64::NEG_INFINITY, f64::INFINITY)
        }
    }

    // -----------------------------------------------------------------------
    // Fixtures
    // -----------------------------------------------------------------------

    /// Three-sample identity-attitude telemetry (0, 1, 2 s), no wheels.
    fn telemetry3() -> AdcsTelemetryView {
        AdcsTelemetryView {
            times_s: vec![0.0, 1.0, 2.0],
            q_true_bi: vec![QUAT_IDENTITY; 3],
            q_ref_bi: vec![QUAT_IDENTITY; 3],
            omega_true_b_rad_s: vec![[0.0; 3]; 3],
            ..Default::default()
        }
    }

    fn bare_payload() -> PayloadSpec {
        PayloadSpec::new("imager").expect("payload builds")
    }

    /// Payload with boresight + FOV (valid for achieved-access assessment).
    fn access_capable_payload() -> PayloadSpec {
        bare_payload()
            .with_boresight([1.0, 0.0, 0.0])
            .expect("boresight sets")
            .with_fov(FovGeometry::Circular {
                half_angle_rad: 0.35,
            })
            .expect("fov sets")
    }

    fn request_without_metrics() -> PayloadAssessmentRequest {
        PayloadAssessmentRequest {
            telemetry: telemetry3(),
            payload: bare_payload(),
            epoch0_et: 0.0,
            pointing: None,
            agility: None,
            budgets: None,
            access: None,
        }
    }

    fn access_spec(time_span_et: (f64, f64), sample_step_s: f64) -> AccessAssessmentSpec {
        AccessAssessmentSpec {
            observer: Box::new(FixedProvider),
            target: Box::new(FixedProvider),
            time_span_et,
            sample_step_s,
            config: AccessConfig::default(),
        }
    }

    // -----------------------------------------------------------------------
    // (e) validation gates
    // -----------------------------------------------------------------------

    #[test]
    fn non_finite_epoch_is_rejected() {
        let request = PayloadAssessmentRequest {
            epoch0_et: f64::NAN,
            ..request_without_metrics()
        };
        assert!(matches!(
            request.validate(),
            Err(LeibnizError::Validation(_))
        ));
    }

    #[test]
    fn pointing_requirement_without_boresight_is_rejected() {
        let payload = bare_payload()
            .with_pointing(PointingRequirement::new(0.05).expect("requirement builds"))
            .expect("pointing sets");
        let request = PayloadAssessmentRequest {
            payload,
            ..request_without_metrics()
        };
        assert!(matches!(
            request.validate(),
            Err(LeibnizError::Validation(_))
        ));
    }

    #[test]
    fn access_span_outside_telemetry_span_is_rejected() {
        // Telemetry covers ET [0, 2]; the requested span overruns it.
        let request = PayloadAssessmentRequest {
            payload: access_capable_payload(),
            access: Some(access_spec((0.0, 10.0), 0.5)),
            ..request_without_metrics()
        };
        assert!(matches!(
            request.validate(),
            Err(LeibnizError::Validation(_))
        ));
    }

    #[test]
    fn zero_access_sample_step_is_rejected() {
        let request = PayloadAssessmentRequest {
            payload: access_capable_payload(),
            access: Some(access_spec((0.0, 2.0), 0.0)),
            ..request_without_metrics()
        };
        assert!(matches!(
            request.validate(),
            Err(LeibnizError::Validation(_))
        ));
    }

    #[test]
    fn access_without_payload_fov_is_rejected() {
        let payload = bare_payload()
            .with_boresight([1.0, 0.0, 0.0])
            .expect("boresight sets");
        let request = PayloadAssessmentRequest {
            payload,
            access: Some(access_spec((0.0, 2.0), 0.5)),
            ..request_without_metrics()
        };
        assert!(matches!(
            request.validate(),
            Err(LeibnizError::Validation(_))
        ));
    }

    // -----------------------------------------------------------------------
    // (f) metric selection
    // -----------------------------------------------------------------------

    #[test]
    fn no_boresight_and_no_configs_yield_all_none_sections() {
        let spice = MockSpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);
        let report = PayloadAssessmentService::assess(request_without_metrics(), &ctx)
            .expect("assessment succeeds with every metric skipped");
        assert_eq!(report.payload_name, "imager");
        assert!(report.pointing.is_none(), "no boresight: pointing skipped");
        assert!(report.agility.is_none(), "no config: agility skipped");
        assert!(report.budgets.is_none(), "no config: budgets skipped");
        assert!(report.access.is_none(), "no spec: access skipped");
        assert!(
            report.requirements.is_none(),
            "no pointing requirement declared: requirements skipped",
        );
    }

    /// The pointing metric honors the request selection: a payload WITH a
    /// boresight (and even a declared pointing requirement) yields NO
    /// pointing and NO requirements sections when the selection is absent.
    #[test]
    fn deselected_pointing_metric_is_skipped_even_with_a_boresight() {
        let spice = MockSpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);
        let payload = access_capable_payload()
            .with_pointing(PointingRequirement::new(0.05).expect("requirement builds"))
            .expect("pointing sets");
        let request = PayloadAssessmentRequest {
            payload,
            pointing: None,
            ..request_without_metrics()
        };
        let report = PayloadAssessmentService::assess(request, &ctx)
            .expect("assessment succeeds with the pointing metric deselected");
        assert!(
            report.pointing.is_none(),
            "pointing metric not selected: section must be skipped",
        );
        assert!(
            report.requirements.is_none(),
            "requirements depend on the pointing report: skipped too",
        );
    }

    /// Selecting the pointing metric computes it (default commanded ref).
    #[test]
    fn selected_pointing_metric_is_computed() {
        let spice = MockSpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);
        let request = PayloadAssessmentRequest {
            payload: access_capable_payload(),
            pointing: Some(PointingReference::CommandedAttitude),
            ..request_without_metrics()
        };
        let report = PayloadAssessmentService::assess(request, &ctx)
            .expect("assessment succeeds with the pointing metric selected");
        assert!(
            report.pointing.is_some(),
            "pointing metric selected: section must be present",
        );
    }

    #[test]
    fn selected_pointing_metric_without_boresight_is_rejected() {
        let request = PayloadAssessmentRequest {
            pointing: Some(PointingReference::CommandedAttitude),
            ..request_without_metrics()
        };
        assert!(matches!(
            request.validate(),
            Err(LeibnizError::Validation(_))
        ));
    }

    /// Access + Rectangular FOV without reference_b must fail at the request
    /// gate (BodyFovConstraint::new would reject it mid-assessment).
    #[test]
    fn access_with_rectangular_fov_without_reference_is_rejected_at_the_gate() {
        let payload = bare_payload()
            .with_boresight([1.0, 0.0, 0.0])
            .expect("boresight sets")
            .with_fov(FovGeometry::Rectangular {
                cross_track_rad: 0.3,
                along_track_rad: 0.2,
            })
            .expect("fov sets");
        let request = PayloadAssessmentRequest {
            payload,
            access: Some(access_spec((0.0, 2.0), 0.5)),
            ..request_without_metrics()
        };
        assert!(matches!(
            request.validate(),
            Err(LeibnizError::Validation(_))
        ));
    }

    /// Access + pointing accuracy at/above the FOV half-angle must fail at
    /// the request gate (shrink_fov would reject it mid-assessment, after
    /// the pointing/agility/budget metrics already ran).
    #[test]
    fn access_with_accuracy_consuming_the_fov_is_rejected_at_the_gate() {
        // Circular half-angle 0.35 rad, accuracy 0.4 rad: shrunk FOV <= 0.
        let payload = access_capable_payload()
            .with_pointing(PointingRequirement::new(0.4).expect("requirement builds"))
            .expect("pointing sets");
        let request = PayloadAssessmentRequest {
            payload,
            access: Some(access_spec((0.0, 2.0), 0.5)),
            ..request_without_metrics()
        };
        assert!(matches!(
            request.validate(),
            Err(LeibnizError::Validation(_))
        ));

        // Strictly-below accuracy passes the gate.
        let payload = access_capable_payload()
            .with_pointing(PointingRequirement::new(0.3).expect("requirement builds"))
            .expect("pointing sets");
        let request = PayloadAssessmentRequest {
            payload,
            access: Some(access_spec((0.0, 2.0), 0.5)),
            ..request_without_metrics()
        };
        assert!(request.validate().is_ok(), "accuracy below half-angle passes");
    }

    /// Degenerate Brent tolerances silently degrade every window edge to the
    /// bracket midpoint; the gate must reject them.
    #[test]
    fn access_with_degenerate_brent_tolerance_is_rejected() {
        for bad_tol in [f64::NAN, -1.0e-3, 0.0, f64::INFINITY] {
            let mut spec = access_spec((0.0, 2.0), 0.5);
            spec.config.brent_tol_s = bad_tol;
            let request = PayloadAssessmentRequest {
                payload: access_capable_payload(),
                access: Some(spec),
                ..request_without_metrics()
            };
            assert!(
                matches!(request.validate(), Err(LeibnizError::Validation(_))),
                "brent_tol_s {bad_tol} must be rejected",
            );
        }
    }
}
