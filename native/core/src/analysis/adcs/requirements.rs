//! Requirements verification (M11): declared mission pointing requirements
//! evaluated against assessed pointing performance, producing pass/fail
//! verdicts with margins.
//!
//! Units: all angles rad, rates rad/s (SI rotational convention). A margin is
//! `required - achieved` where defined (positive margin = requirement met with
//! room to spare).

use crate::{analysis::adcs::pointing::PointingReport, mission::spacecraft::PointingRequirement};

/// Pass/fail verdict for a single named requirement.
#[derive(Debug, Clone, PartialEq)]
pub struct RequirementVerdict {
    /// Requirement name (e.g. `"pointing_accuracy"`).
    pub name: String,
    /// Required limit value.
    pub required: f64,
    /// Achieved value from the assessment, when the telemetry supported it.
    pub achieved: Option<f64>,
    /// `required - achieved` when `achieved` is `Some` (positive = met).
    pub margin: Option<f64>,
    /// Whether the requirement is met.
    pub pass: bool,
}

/// Aggregate requirements report.
#[derive(Debug, Clone, PartialEq)]
pub struct RequirementsReport {
    /// One verdict per declared requirement, declaration order.
    pub verdicts: Vec<RequirementVerdict>,
    /// Whether every verdict passed.
    pub all_pass: bool,
}

/// Build a verdict for a limit whose achieved value is an optional
/// worst-window statistic.
///
/// `achieved == None` (no qualifying window in the telemetry) yields
/// `pass == false`: compliance cannot be demonstrated, and margins are
/// undefined.
fn limit_verdict(name: &'static str, required: f64, achieved: Option<f64>) -> RequirementVerdict {
    let margin = achieved.map(|a| required - a);
    let pass = matches!(margin, Some(m) if m >= 0.0);
    RequirementVerdict {
        name: name.to_string(),
        required,
        achieved,
        margin,
        pass,
    }
}

/// Evaluate a declared [`PointingRequirement`] against an assessed
/// [`PointingReport`], producing one verdict per declared limit.
///
/// Verdict order is FROZEN:
/// 1. `pointing_accuracy` — always present; achieved is the worst-case
///    pointing error (`max_rad`), so pass means EVERY sample was compliant
///    (consistent with `assess_pointing`'s `accuracy_pass`);
/// 2. `stability_rate_rms` — only when the requirement declares a stability
///    section with a rate-RMS limit;
/// 3. `stability_drift` — only when the requirement declares a stability
///    section with a drift limit.
pub fn evaluate_requirements(
    requirement: &PointingRequirement,
    pointing: &PointingReport,
) -> RequirementsReport {
    let mut verdicts = vec![limit_verdict(
        "pointing_accuracy",
        requirement.accuracy_rad(),
        Some(pointing.max_rad),
    )];
    if let Some(stability) = requirement.stability() {
        if let Some(max_rate_rms_rad_s) = stability.max_rate_rms_rad_s() {
            verdicts.push(limit_verdict(
                "stability_rate_rms",
                max_rate_rms_rad_s,
                pointing.worst_rate_rms.as_ref().map(|w| w.value),
            ));
        }
        if let Some(max_drift_rad) = stability.max_drift_rad() {
            verdicts.push(limit_verdict(
                "stability_drift",
                max_drift_rad,
                pointing.worst_drift.as_ref().map(|w| w.value),
            ));
        }
    }
    let all_pass = verdicts.iter().all(|verdict| verdict.pass);
    RequirementsReport { verdicts, all_pass }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        analysis::adcs::pointing::WorstWindow, mission::spacecraft::PointingStabilityRequirement,
    };

    /// Hand-built pointing report with the given worst-case error and
    /// optional worst stability windows.
    fn report(
        max_rad: f64,
        worst_rate_rms: Option<WorstWindow>,
        worst_drift: Option<WorstWindow>,
    ) -> PointingReport {
        PointingReport {
            mean_rad: 0.5 * max_rad,
            rms_rad: 0.6 * max_rad,
            max_rad,
            p95_rad: 0.9 * max_rad,
            compliant_fraction: None,
            compliance_intervals_s: Vec::new(),
            worst_rate_rms,
            worst_drift,
            accuracy_pass: None,
            stability_pass: None,
        }
    }

    fn accuracy_requirement(accuracy_rad: f64) -> PointingRequirement {
        PointingRequirement::new(accuracy_rad).expect("requirement builds")
    }

    fn full_requirement() -> PointingRequirement {
        accuracy_requirement(0.01)
            .with_stability(
                PointingStabilityRequirement::new(10.0, Some(1.0e-3), Some(2.0e-3))
                    .expect("stability requirement builds"),
            )
            .expect("requirement with stability builds")
    }

    #[test]
    fn compliant_accuracy_passes_with_positive_margin() {
        let report = evaluate_requirements(&accuracy_requirement(0.01), &report(0.008, None, None));
        assert_eq!(report.verdicts.len(), 1);
        let verdict = &report.verdicts[0];
        assert_eq!(verdict.name, "pointing_accuracy");
        assert_eq!(verdict.required, 0.01);
        assert_eq!(verdict.achieved, Some(0.008));
        assert!(
            verdict.pass,
            "0.008 rad achieved vs 0.01 rad required passes"
        );
        let margin = verdict.margin.expect("margin defined when achieved is");
        assert!(
            (margin - 0.002).abs() <= 1e-15,
            "margin {margin} must equal 0.002 within 1e-15",
        );
        assert!(report.all_pass);
    }

    #[test]
    fn violated_accuracy_fails_and_clears_all_pass() {
        let report = evaluate_requirements(&accuracy_requirement(0.01), &report(0.02, None, None));
        let verdict = &report.verdicts[0];
        assert_eq!(verdict.name, "pointing_accuracy");
        assert!(!verdict.pass);
        assert_eq!(verdict.achieved, Some(0.02));
        let margin = verdict.margin.expect("margin defined when achieved is");
        assert!(margin < 0.0, "violated requirement has negative margin");
        assert!(!report.all_pass);
    }

    #[test]
    fn missing_worst_window_fails_the_stability_verdict() {
        // No qualifying stability window in the telemetry: compliance cannot
        // be demonstrated, so achieved/margin are None and pass is false.
        let report = evaluate_requirements(&full_requirement(), &report(0.008, None, None));
        let rate = &report.verdicts[1];
        assert_eq!(rate.name, "stability_rate_rms");
        assert!(!rate.pass);
        assert_eq!(rate.achieved, None);
        assert_eq!(rate.margin, None);
        assert!(!report.all_pass);
    }

    #[test]
    fn verdict_order_and_names_are_frozen() {
        let pointing = report(
            0.008,
            Some(WorstWindow {
                start_time_s: 0.0,
                value: 5.0e-4,
            }),
            Some(WorstWindow {
                start_time_s: 10.0,
                value: 1.0e-3,
            }),
        );
        let report = evaluate_requirements(&full_requirement(), &pointing);
        let names: Vec<&str> = report
            .verdicts
            .iter()
            .map(|verdict| verdict.name.as_str())
            .collect();
        assert_eq!(
            names,
            vec!["pointing_accuracy", "stability_rate_rms", "stability_drift"],
            "frozen verdict order",
        );
        assert!(report.verdicts.iter().all(|verdict| verdict.pass));
        assert!(report.all_pass);
    }

    #[test]
    fn boundary_margin_zero_passes() {
        // achieved == required: margin exactly 0 is compliant.
        let pointing = report(
            0.01,
            Some(WorstWindow {
                start_time_s: 0.0,
                value: 1.0e-3,
            }),
            None,
        );
        let requirement = accuracy_requirement(0.01)
            .with_stability(
                PointingStabilityRequirement::new(10.0, Some(1.0e-3), None)
                    .expect("stability requirement builds"),
            )
            .expect("requirement with stability builds");
        let report = evaluate_requirements(&requirement, &pointing);
        assert_eq!(report.verdicts.len(), 2);
        assert!(report.verdicts[0].pass, "max_rad == accuracy passes");
        assert_eq!(report.verdicts[1].margin, Some(0.0));
        assert!(report.verdicts[1].pass, "zero margin passes");
        assert!(report.all_pass);
    }
}
