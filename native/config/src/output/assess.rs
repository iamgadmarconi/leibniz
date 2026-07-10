//! Serializable response DTOs for the `assess-payload` operation (owned by
//! the assess-config-transport package): mirror the core
//! [`PayloadAssessmentReport`] into a JSON envelope plus optional ndjson rows.
//!
//! Mirrors the house pattern of `output/adcs.rs`: local `Serialize` mirror
//! DTOs read the core report's public fields; skipped metrics serialize as
//! `null`. Times are simulation-relative seconds (the frozen op convention:
//! the access epoch axis IS simulation time, `epoch0_et = 0`).

use native_core::analysis::{
    access::AccessPass,
    adcs::{
        AchievedAccessReport, AgilityReport, BudgetReport, PayloadAssessmentReport, PointingReport,
        RequirementsReport, WorstWindow,
    },
};
use serde::Serialize;
use serde_json::json;

use crate::{
    error::CliError,
    registry::{OperationOutput, OutputProjection},
};

/// Worst sliding-window statistic (window start + value).
#[derive(Debug, Serialize)]
struct WorstWindowDto {
    /// Window start time, seconds.
    start_time_s: f64,
    /// Worst windowed statistic value (rad/s for rate RMS, rad for drift).
    value: f64,
}

impl WorstWindowDto {
    fn from_core(window: &WorstWindow) -> Self {
        Self {
            start_time_s: window.start_time_s,
            value: window.value,
        }
    }
}

/// Pointing accuracy/stability metrics (`analysis/adcs/pointing.rs`).
#[derive(Debug, Serialize)]
struct PointingDto {
    /// Time-weighted mean pointing error, rad.
    mean_rad: f64,
    /// Time-weighted RMS pointing error, rad.
    rms_rad: f64,
    /// Worst-case pointing error, rad.
    max_rad: f64,
    /// 95th-percentile pointing error, rad.
    p95_rad: f64,
    /// Fraction of time compliant with the accuracy requirement, if set.
    compliant_fraction: Option<f64>,
    /// Whether every sample met the accuracy requirement, if set.
    accuracy_pass: Option<bool>,
    /// Whether the stability limits were met, if assessed.
    stability_pass: Option<bool>,
    /// Worst windowed rate RMS, if stability was assessed.
    worst_rate_rms: Option<WorstWindowDto>,
    /// Worst windowed drift, if stability was assessed.
    worst_drift: Option<WorstWindowDto>,
}

impl PointingDto {
    fn from_core(report: &PointingReport) -> Self {
        Self {
            mean_rad: report.mean_rad,
            rms_rad: report.rms_rad,
            max_rad: report.max_rad,
            p95_rad: report.p95_rad,
            compliant_fraction: report.compliant_fraction,
            accuracy_pass: report.accuracy_pass,
            stability_pass: report.stability_pass,
            worst_rate_rms: report
                .worst_rate_rms
                .as_ref()
                .map(WorstWindowDto::from_core),
            worst_drift: report.worst_drift.as_ref().map(WorstWindowDto::from_core),
        }
    }
}

/// One assessed slew segment.
#[derive(Debug, Serialize)]
struct SlewDto {
    /// Slew (mode transition) start time, seconds.
    start_time_s: f64,
    /// Guidance mode before the transition.
    from_mode: String,
    /// Guidance mode after the transition.
    to_mode: String,
    /// Commanded rotation angle, rad.
    commanded_angle_rad: f64,
    /// Time to settle inside tolerance for the hold duration, seconds.
    settle_time_s: Option<f64>,
    /// Peak body rate during the slew, rad/s.
    peak_rate_rad_s: f64,
}

/// Slew agility metrics (`analysis/adcs/agility.rs`).
#[derive(Debug, Serialize)]
struct AgilityDto {
    /// Worst settle time across slews, seconds.
    max_settle_time_s: Option<f64>,
    /// Mean settle time across settled slews, seconds.
    mean_settle_time_s: Option<f64>,
    /// Per-slew records, chronological.
    slews: Vec<SlewDto>,
}

impl AgilityDto {
    fn from_core(report: &AgilityReport) -> Self {
        Self {
            max_settle_time_s: report.max_settle_time_s,
            mean_settle_time_s: report.mean_settle_time_s,
            slews: report
                .slews
                .iter()
                .map(|slew| SlewDto {
                    start_time_s: slew.start_time_s,
                    from_mode: slew.from_mode.clone(),
                    to_mode: slew.to_mode.clone(),
                    commanded_angle_rad: slew.commanded_angle_rad,
                    settle_time_s: slew.settle_time_s,
                    peak_rate_rad_s: slew.peak_rate_rad_s,
                })
                .collect(),
        }
    }
}

/// Per-wheel momentum/torque/power budget.
#[derive(Debug, Serialize)]
struct WheelBudgetDto {
    /// Peak stored momentum magnitude, N*m*s.
    peak_momentum_nms: f64,
    /// Peak momentum as a fraction of capacity, if a capacity was declared.
    peak_momentum_fraction: Option<f64>,
    /// RMS wheel torque, N*m.
    torque_rms_nm: f64,
    /// Peak wheel torque, N*m.
    torque_peak_nm: f64,
    /// Total time at/above momentum capacity, seconds.
    saturated_time_s: f64,
    /// Number of distinct saturation episodes.
    saturation_events: usize,
    /// Mean electrical power, W, if a power model was configured.
    mean_power_w: Option<f64>,
    /// Peak electrical power, W, if a power model was configured.
    peak_power_w: Option<f64>,
}

/// Desaturation activity summary.
#[derive(Debug, Serialize)]
struct DesatDto {
    /// Number of desaturation events.
    count: usize,
    /// Mean interval between events, seconds (`null` below 2 events).
    mean_interval_s: Option<f64>,
    /// Total momentum removed across events, N*m*s.
    total_delta_momentum_nms: f64,
}

/// Wheel budget metrics (`analysis/adcs/budgets.rs`).
#[derive(Debug, Serialize)]
struct BudgetsDto {
    /// Peak RSS of the wheel momentum vector, N*m*s.
    total_momentum_rss_peak_nms: f64,
    /// Desaturation summary.
    desat: DesatDto,
    /// Per-wheel budgets, wheel declaration order.
    per_wheel: Vec<WheelBudgetDto>,
}

impl BudgetsDto {
    fn from_core(report: &BudgetReport) -> Self {
        Self {
            total_momentum_rss_peak_nms: report.total_momentum_rss_peak_nms,
            desat: DesatDto {
                count: report.desat.count,
                mean_interval_s: report.desat.mean_interval_s,
                total_delta_momentum_nms: report.desat.total_delta_momentum_nms,
            },
            per_wheel: report
                .per_wheel
                .iter()
                .map(|wheel| WheelBudgetDto {
                    peak_momentum_nms: wheel.peak_momentum_nms,
                    peak_momentum_fraction: wheel.peak_momentum_fraction,
                    torque_rms_nm: wheel.torque_rms_nm,
                    torque_peak_nm: wheel.torque_peak_nm,
                    saturated_time_s: wheel.saturated_time_s,
                    saturation_events: wheel.saturation_events,
                    mean_power_w: wheel.mean_power_w,
                    peak_power_w: wheel.peak_power_w,
                })
                .collect(),
        }
    }
}

/// One access window on the simulation-seconds axis.
#[derive(Debug, Serialize)]
struct AccessWindowDto {
    /// Window start, simulation seconds.
    start_s: f64,
    /// Window end, simulation seconds.
    end_s: f64,
    /// Window duration, seconds.
    duration_s: f64,
}

impl AccessWindowDto {
    fn from_core(window: &AccessPass) -> Self {
        Self {
            start_s: window.start_epoch_et(),
            end_s: window.end_epoch_et(),
            duration_s: window.duration_s(),
        }
    }
}

/// Achieved-access metrics (`analysis/adcs/achieved_access.rs`): geometric =
/// ideal (commanded) pointing, achieved = flown attitude, within_budget =
/// flown attitude with the FOV shrunk by the pointing accuracy budget.
#[derive(Debug, Serialize)]
struct AccessDto {
    /// Ideal-pointing access windows.
    geometric: Vec<AccessWindowDto>,
    /// Flown-attitude access windows.
    achieved: Vec<AccessWindowDto>,
    /// Budget-shrunk windows (`null` without a declared pointing requirement).
    within_budget: Option<Vec<AccessWindowDto>>,
    /// Geometric-minus-achieved intervals `[start_s, end_s]`.
    lost_intervals_s: Vec<[f64; 2]>,
    /// Total duration lost to pointing, seconds.
    lost_duration_s: f64,
    /// Achieved / geometric duration ratio (`null` when geometric is empty).
    efficiency: Option<f64>,
}

impl AccessDto {
    fn from_core(report: &AchievedAccessReport) -> Self {
        Self {
            geometric: report
                .geometric
                .iter()
                .map(AccessWindowDto::from_core)
                .collect(),
            achieved: report
                .achieved
                .iter()
                .map(AccessWindowDto::from_core)
                .collect(),
            within_budget: report
                .within_budget
                .as_ref()
                .map(|windows| windows.iter().map(AccessWindowDto::from_core).collect()),
            lost_intervals_s: report
                .lost_intervals_et
                .iter()
                .map(|&(start_s, end_s)| [start_s, end_s])
                .collect(),
            lost_duration_s: report.lost_duration_s,
            efficiency: report.efficiency,
        }
    }
}

/// One requirement verdict.
#[derive(Debug, Serialize)]
struct VerdictDto {
    /// Requirement name (e.g. `"pointing_accuracy"`).
    name: String,
    /// Required limit value.
    required: f64,
    /// Achieved value, when the telemetry supported the assessment.
    achieved: Option<f64>,
    /// `required - achieved` (positive = met with margin).
    margin: Option<f64>,
    /// Whether the requirement is met.
    pass: bool,
}

/// Declared-requirement verdicts (`analysis/adcs/requirements.rs`).
#[derive(Debug, Serialize)]
struct RequirementsDto {
    /// Whether every verdict passed.
    all_pass: bool,
    /// One verdict per declared requirement, declaration order.
    verdicts: Vec<VerdictDto>,
}

impl RequirementsDto {
    fn from_core(report: &RequirementsReport) -> Self {
        Self {
            all_pass: report.all_pass,
            verdicts: report
                .verdicts
                .iter()
                .map(|verdict| VerdictDto {
                    name: verdict.name.clone(),
                    required: verdict.required,
                    achieved: verdict.achieved,
                    margin: verdict.margin,
                    pass: verdict.pass,
                })
                .collect(),
        }
    }
}

/// Full `assess-payload` response body; every skipped metric is `null`.
#[derive(Debug, Serialize)]
struct AssessResponseDto {
    /// Always `true` on success.
    ok: bool,
    /// Operation name (`"assess-payload"`).
    operation: &'static str,
    /// Assessed payload name.
    payload: String,
    /// Pointing metrics, when computed.
    pointing: Option<PointingDto>,
    /// Agility metrics, when computed.
    agility: Option<AgilityDto>,
    /// Wheel budget metrics, when computed.
    budgets: Option<BudgetsDto>,
    /// Achieved-access metrics, when computed.
    access: Option<AccessDto>,
    /// Requirement verdicts, when the pointing metric was selected AND a
    /// pointing requirement was declared.
    requirements: Option<RequirementsDto>,
}

/// Build an [`OperationOutput`] from a core [`PayloadAssessmentReport`].
///
/// The ndjson rows carry one object per access window across the three tiers
/// (`geometric`, `achieved`, `within_budget`), tier-then-time order; without
/// the access metric the output is the single JSON body.
pub fn build_assess_output(
    report: PayloadAssessmentReport,
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    if projection == OutputProjection::NdjsonRows
        && let Some(access) = &report.access
    {
        let tiers: [(&str, Option<&Vec<AccessPass>>); 3] = [
            ("geometric", Some(&access.geometric)),
            ("achieved", Some(&access.achieved)),
            ("within_budget", access.within_budget.as_ref()),
        ];
        let rows = tiers
            .into_iter()
            .filter_map(|(tier, windows)| windows.map(|windows| (tier, windows)))
            .flat_map(|(tier, windows)| {
                windows.iter().enumerate().map(move |(i, window)| {
                    json!({
                        "tier": tier,
                        "i": i,
                        "start_s": window.start_epoch_et(),
                        "end_s": window.end_epoch_et(),
                        "duration_s": window.duration_s(),
                    })
                })
            })
            .collect();
        return Ok(OperationOutput::row_stream(true, rows));
    }

    serde_json::to_value(AssessResponseDto {
        ok: true,
        operation: "assess-payload",
        payload: report.payload_name.clone(),
        pointing: report.pointing.as_ref().map(PointingDto::from_core),
        agility: report.agility.as_ref().map(AgilityDto::from_core),
        budgets: report.budgets.as_ref().map(BudgetsDto::from_core),
        access: report.access.as_ref().map(AccessDto::from_core),
        requirements: report.requirements.as_ref().map(RequirementsDto::from_core),
    })
    .map(OperationOutput::single)
    .map_err(CliError::from)
}
